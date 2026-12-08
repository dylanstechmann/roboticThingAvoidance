class_name MuJoCoBridge
extends Node

## Bridges SoftContactSolverAdapter with lazy @mujoco/mujoco@4.1.0 Web Worker
## (window.__ARENA_SIM_MUJOCO__), optional loopback-only Python HTTP sidecar,
## and calibrated Kelvin-Voigt analytical fallback parameterized by RobotConfig.

signal snapshot_updated(state: Dictionary)
signal backend_changed(backend_mode: String)

const DEFAULT_IDLE_STATUS := "Analytical Fallback Ready (WASM Worker Idle)"
const DEFAULT_WEB_IDLE_STATUS := "MuJoCo 4.1.0 WASM Worker Idle (Lazy)"
const FALLBACK_STATUS := "Analytical Fallback Active"

var adapter: SoftContactSolverAdapter = null
var worker_started: bool = false
var status_message: String = DEFAULT_IDLE_STATUS

var _preferred_backend: String = "analytical_fallback"
var _web_override: int = -1
var _headless_override: int = -1
var _js_callbacks: Array = []
var _js_wired: bool = false
var _web_worker_failed: bool = false
var _sidecar_http: HTTPRequest = null
var _sidecar_busy: bool = false
var _sidecar_epoch: int = 0
var _inflight_sidecar_epoch: int = 0
var _pending_sidecar_req: Dictionary = {}
var _pending_reset_before_step: bool = false
var _worker_bench_id: String = ""
var _tire_overrides: Dictionary = {}


func _init() -> void:
	_preferred_backend = _default_preferred_backend()
	status_message = _idle_status_text()


func _ready() -> void:
	_ensure_adapter()
	_preferred_backend = _default_preferred_backend()
	status_message = _idle_status_text()
	# Note: strictly lazy at boot — NEVER touches window.__ARENA_SIM_MUJOCO__ in _ready().


func _exit_tree() -> void:
	if _js_wired and _is_web_runtime():
		var mj_obj: Variant = _get_web_mujoco_interface()
		if mj_obj != null:
			mj_obj._onSnapshot = null
			mj_obj._onBackendState = null
			mj_obj._onError = null
	_js_callbacks.clear()
	_js_wired = false
	_pending_sidecar_req.clear()
	_pending_reset_before_step = false
	if _sidecar_http != null and is_instance_valid(_sidecar_http):
		_sidecar_http.cancel_request()
		_sidecar_http.queue_free()
	_sidecar_http = null
	_sidecar_busy = false
	_inflight_sidecar_epoch = 0


func _ensure_adapter() -> void:
	if adapter == null:
		adapter = SoftContactSolverAdapter.new()


func setup(cfg: RobotConfig = null) -> void:
	_ensure_adapter()
	if cfg != null:
		adapter.update_robot_params(_json_safe(cfg.to_mujoco_params(_tire_overrides)) as Dictionary)
	worker_started = false
	_worker_bench_id = ""
	_web_worker_failed = false
	_pending_sidecar_req.clear()
	_pending_reset_before_step = false
	_sidecar_busy = false
	_inflight_sidecar_epoch = 0
	_bump_sidecar_epoch()
	if _sidecar_http != null and is_instance_valid(_sidecar_http):
		_sidecar_http.cancel_request()
	adapter.worker_started = false
	adapter.backend_mode = "analytical_fallback"
	_preferred_backend = _default_preferred_backend()
	status_message = _idle_status_text()


func update_robot_config(cfg: RobotConfig) -> void:
	_ensure_adapter()
	if cfg == null:
		return
	adapter.update_robot_params(_json_safe(cfg.to_mujoco_params(_tire_overrides)) as Dictionary)
	snapshot_updated.emit(get_state())


func update_tire_overrides(tire_mass_g: float, tire_ground_mu: float) -> void:
	_ensure_adapter()
	if is_finite(tire_mass_g):
		_tire_overrides["tire_mass_g"] = clampf(tire_mass_g, 60.0, 160.0)
	if is_finite(tire_ground_mu):
		_tire_overrides["tire_ground_mu"] = clampf(tire_ground_mu, 0.35, 0.90)
	adapter.update_tire_overrides(tire_mass_g, tire_ground_mu)
	snapshot_updated.emit(get_state())


func set_backend(mode: String) -> Dictionary:
	_ensure_adapter()
	var norm := SoftContactSolverAdapter.normalize_backend_name(mode)
	if norm.is_empty():
		return {
			"ok": false,
			"error": "unknown_backend_mode",
			"backend": adapter.backend_mode,
		}
	if norm == "analytical_fallback":
		_reset_sidecar_queue()
		_preferred_backend = "analytical_fallback"
		adapter.backend_mode = "analytical_fallback"
		status_message = FALLBACK_STATUS
		backend_changed.emit(adapter.backend_mode)
	elif norm == "local_sidecar":
		if _is_web_runtime() or _is_headless() or not is_inside_tree():
			_reset_sidecar_queue()
			_preferred_backend = "analytical_fallback"
			adapter.backend_mode = "analytical_fallback"
			status_message = "Local sidecar unavailable here - analytical fallback active"
		else:
			_preferred_backend = "local_sidecar"
			adapter.backend_mode = "local_sidecar"
			status_message = "Local Loopback Sidecar Selected (%s)" % adapter.sidecar_url
		backend_changed.emit(adapter.backend_mode)
	elif norm == "wasm_worker":
		_reset_sidecar_queue()
		if not _is_web_runtime():
			_preferred_backend = "analytical_fallback"
			adapter.backend_mode = "analytical_fallback"
			status_message = "Desktop/headless runtime - analytical fallback active"
		elif _web_worker_failed:
			_preferred_backend = "analytical_fallback"
			adapter.backend_mode = "analytical_fallback"
			status_message = FALLBACK_STATUS
		else:
			_preferred_backend = "wasm_worker"
			adapter.backend_mode = "wasm_worker" if worker_started else "analytical_fallback"
			status_message = ("MuJoCo %s WASM Worker Active" % adapter.mujoco_version) if worker_started else ("MuJoCo %s WASM Worker Ready (Lazy)" % adapter.mujoco_version)
		backend_changed.emit(adapter.backend_mode)

	var st := get_state()
	st["ok"] = true
	st["error"] = ""
	snapshot_updated.emit(st)
	return st


func set_sidecar_url(url: String) -> Dictionary:
	_ensure_adapter()
	var res := adapter.set_sidecar_url(url)
	snapshot_updated.emit(get_state())
	return res


func get_sidecar_url() -> String:
	_ensure_adapter()
	return adapter.sidecar_url


func get_bench_ids() -> Array[String]:
	_ensure_adapter()
	return adapter.get_bench_ids()


func get_bench_spec(bench_id: String) -> Dictionary:
	_ensure_adapter()
	return adapter.get_bench_spec(bench_id)


func open_bench(bench_id: String, cfg: RobotConfig = null) -> Dictionary:
	_ensure_adapter()
	_bump_sidecar_epoch()
	_pending_sidecar_req.clear()
	_pending_reset_before_step = false
	var params: Dictionary = (_json_safe(cfg.to_mujoco_params(_tire_overrides)) as Dictionary) if cfg != null else adapter.robot_params
	var load_res := adapter.load_bench(bench_id, params)
	if not bool(load_res.get("ok", false)):
		return load_res

	var target_id := adapter.active_bench_id
	if _is_web_runtime() and _preferred_backend == "wasm_worker" and not _web_worker_failed:
		_wire_web_callbacks()
		var mj_obj: Variant = _get_web_mujoco_interface()
		if _is_web_mujoco_available(mj_obj):
			var xml := adapter.get_bench_mjcf_xml(target_id)
			var spec_json := build_bench_worker_spec_json(target_id)
			var loaded: Variant = mj_obj.loadBench(target_id, xml, spec_json)
			if _js_call_succeeded(loaded):
				worker_started = true
				_worker_bench_id = target_id
				adapter.worker_started = true
				adapter.backend_mode = "wasm_worker"
				_preferred_backend = "wasm_worker"
				status_message = "MuJoCo %s WASM Worker Starting" % adapter.mujoco_version
				backend_changed.emit("wasm_worker")
			else:
				_web_worker_failed = true
				_fallback_to_analytical("Browser WASM unavailable - analytical fallback active")
		else:
			_fallback_to_analytical("Browser WASM unavailable - analytical fallback active")
	elif _can_use_local_sidecar():
		var posted := _request_sidecar_post("/reset", {
			"bench_id": target_id,
			"robot_params": adapter.robot_params,
		})
		if not posted:
			_bump_sidecar_epoch()
			_fallback_to_analytical("Local sidecar unavailable - analytical fallback active")

	var st := get_state()
	st["ok"] = true
	st["error"] = ""
	snapshot_updated.emit(st)
	return st


func step_bench(cmd: Dictionary = {}, substeps: int = 25, reset_first: bool = false) -> Dictionary:
	_ensure_adapter()
	var safe_steps := clampi(substeps, SoftContactSolverAdapter.MIN_STEPS, SoftContactSolverAdapter.MAX_STEPS)
	var target_id := adapter.active_bench_id

	# Validate command finiteness before dispatching anywhere
	var val_res := adapter._validate_and_merge_cmd(cmd)
	if not bool(val_res.get("ok", false)):
		return {
			"ok": false,
			"error": str(val_res.get("error", "non_finite_command")),
			"all_finite": true,
		}
	var merged_cmd: Dictionary = val_res["cmd"]
	merged_cmd["robot_params"] = adapter.robot_params

	if _is_web_runtime() and _preferred_backend == "wasm_worker" and not _web_worker_failed:
		_wire_web_callbacks()
		var mj_obj: Variant = _get_web_mujoco_interface()
		if _is_web_mujoco_available(mj_obj):
			var ready_to_step := true
			if not worker_started or _worker_bench_id != target_id:
				var xml := adapter.get_bench_mjcf_xml(target_id)
				var spec_json := build_bench_worker_spec_json(target_id)
				var loaded: Variant = mj_obj.loadBench(target_id, xml, spec_json)
				if _js_call_succeeded(loaded):
					worker_started = true
					_worker_bench_id = target_id
					adapter.worker_started = true
				else:
					ready_to_step = false
			elif reset_first:
				adapter.reset_bench()
			if ready_to_step:
				var stepped: Variant = mj_obj.stepBench(target_id, JSON.stringify(merged_cmd), safe_steps, reset_first)
				if _js_call_succeeded(stepped):
					var pending := get_state()
					pending["ok"] = true
					pending["error"] = ""
					pending["async_pending"] = true
					return pending
		_web_worker_failed = true
		_fallback_to_analytical(FALLBACK_STATUS)
	elif _can_use_local_sidecar():
		if reset_first:
			adapter.reset_bench()
		var queued_body := _pending_sidecar_req.get("body", {}) as Dictionary
		var eff_reset := reset_first or _pending_reset_before_step or bool(queued_body.get("reset_first", false))
		_bump_sidecar_epoch()
		var posted := _request_sidecar_post("/step", {
			"bench_id": target_id,
			"cmd": merged_cmd,
			"substeps": safe_steps,
			"robot_params": adapter.robot_params,
			"reset_first": eff_reset,
		})
		if posted:
			var sc_st := get_state()
			sc_st["ok"] = true
			sc_st["error"] = ""
			sc_st["async_pending"] = true
			return sc_st
		_bump_sidecar_epoch()
		_fallback_to_analytical("Local sidecar request failed - analytical fallback active")

	var prev_mode := adapter.backend_mode
	adapter.backend_mode = "analytical_fallback"
	if prev_mode != "analytical_fallback":
		backend_changed.emit("analytical_fallback")
	var step_res := adapter.step_analytical(cmd, safe_steps, reset_first)
	var st := get_state()
	st["ok"] = bool(step_res.get("ok", true))
	st["error"] = str(step_res.get("error", ""))
	snapshot_updated.emit(st)
	return st


func reset_bench() -> Dictionary:
	_ensure_adapter()
	_bump_sidecar_epoch()
	_pending_sidecar_req.clear()
	adapter.reset_bench()

	var target_id := adapter.active_bench_id
	if _is_web_runtime() and _preferred_backend == "wasm_worker" and worker_started and not _web_worker_failed:
		var mj_obj: Variant = _get_web_mujoco_interface()
		if mj_obj != null:
			mj_obj.resetBench(target_id, JSON.stringify(adapter.robot_params))
	elif _can_use_local_sidecar():
		var posted := _request_sidecar_post("/reset", {
			"bench_id": target_id,
			"robot_params": adapter.robot_params,
		})
		if not posted:
			_bump_sidecar_epoch()
			_fallback_to_analytical("Local sidecar unavailable - analytical fallback active")

	var st := get_state()
	st["ok"] = true
	st["error"] = ""
	snapshot_updated.emit(st)
	return st


func ingest_external_snapshot(snapshot: Dictionary) -> Dictionary:
	_ensure_adapter()
	var prev_mode := adapter.backend_mode
	var res := adapter.apply_external_snapshot(snapshot)
	if not bool(res.get("ok", false)):
		return res
	worker_started = adapter.worker_started
	if adapter.backend_mode == "wasm_worker":
		_preferred_backend = "wasm_worker"
		status_message = "MuJoCo %s WASM Worker Active" % adapter.mujoco_version
	elif adapter.backend_mode == "local_sidecar":
		_preferred_backend = "local_sidecar"
		status_message = "MuJoCo %s Loopback Sidecar Active" % adapter.mujoco_version
	else:
		_preferred_backend = "analytical_fallback"
		status_message = FALLBACK_STATUS
	if adapter.backend_mode != prev_mode:
		backend_changed.emit(adapter.backend_mode)
	var st := get_state()
	st["ok"] = true
	st["error"] = ""
	snapshot_updated.emit(st)
	return st


func get_state() -> Dictionary:
	_ensure_adapter()
	var st := adapter.get_state_summary()
	st["worker_started"] = worker_started
	st["preferred_backend"] = _preferred_backend
	st["status_message"] = status_message
	return st


func build_bench_worker_spec_json(bench_id: String) -> String:
	_ensure_adapter()
	var spec := adapter.get_bench_spec(bench_id)
	if spec.is_empty():
		return "{}"
	var slim := {
		"id": str(spec.get("id", bench_id)),
		"workpiece_body_name": str(spec.get("workpiece_body_name", "")),
		"hazard_thresholds": spec.get("hazard_thresholds", {}),
		"default_command": spec.get("default_command", {}),
		"robot_params": adapter.robot_params,
		"timestep_s": float(spec.get("timestep_s", 0.002)),
		"substeps_per_tick": int(spec.get("substeps_per_tick", 25)),
	}
	return JSON.stringify(slim)


# ==============================================================================
# Internal Helpers, Lazy Web JavaScriptBridge & Optional Loopback Sidecar HTTP
# ==============================================================================

func _default_preferred_backend() -> String:
	return "wasm_worker" if _is_web_runtime() else "analytical_fallback"


func _idle_status_text() -> String:
	return DEFAULT_WEB_IDLE_STATUS if _is_web_runtime() else DEFAULT_IDLE_STATUS


func _is_web_runtime() -> bool:
	if _web_override == 1:
		return true
	if _web_override == 0:
		return false
	return OS.has_feature("web")


func _set_web_override_for_test(mode: int) -> void:
	_web_override = mode


func _set_headless_override_for_test(mode: int) -> void:
	_headless_override = mode


func _is_headless() -> bool:
	if _headless_override == 1:
		return true
	if _headless_override == 0:
		return false
	return DisplayServer.get_name().to_lower().contains("headless")


func _can_use_local_sidecar() -> bool:
	return (
		not _is_web_runtime()
		and _preferred_backend == "local_sidecar"
		and adapter != null
		and SoftContactSolverAdapter.is_loopback_url(adapter.sidecar_url)
		and not _is_headless()
		and is_inside_tree()
	)


func _bump_sidecar_epoch() -> void:
	_sidecar_epoch += 1


func _reset_sidecar_queue() -> void:
	_bump_sidecar_epoch()
	_pending_sidecar_req.clear()
	_pending_reset_before_step = false


func _fallback_to_analytical(reason_msg: String) -> void:
	if adapter == null:
		return
	worker_started = false
	_worker_bench_id = ""
	adapter.worker_started = false
	_pending_sidecar_req.clear()
	_pending_reset_before_step = false
	_preferred_backend = "analytical_fallback"
	var prev := adapter.backend_mode
	adapter.backend_mode = "analytical_fallback"
	status_message = reason_msg
	if prev != "analytical_fallback":
		backend_changed.emit("analytical_fallback")


func _js_call_succeeded(ret: Variant) -> bool:
	if ret == null:
		return true
	if ret is bool:
		return bool(ret)
	if ret is Dictionary:
		return bool((ret as Dictionary).get("ok", false))
	if ret is JavaScriptObject:
		var ok_prop: Variant = ret.ok
		if ok_prop is bool:
			return bool(ok_prop)
		return true
	return false


func _get_web_mujoco_interface() -> Variant:
	if not _is_web_runtime():
		return null
	var win := JavaScriptBridge.get_interface("window")
	if win == null:
		return null
	return win.__ARENA_SIM_MUJOCO__


func _is_web_mujoco_available(mj_obj: Variant) -> bool:
	if mj_obj == null:
		return false
	if mj_obj is JavaScriptObject:
		var avail: Variant = mj_obj.available
		if typeof(avail) == TYPE_BOOL:
			return bool(avail)
	return true


func _wire_web_callbacks() -> void:
	if _js_wired or not _is_web_runtime():
		return
	var mj_obj: Variant = _get_web_mujoco_interface()
	if mj_obj == null:
		return

	var cb_snapshot := JavaScriptBridge.create_callback(_on_js_snapshot)
	var cb_backend := JavaScriptBridge.create_callback(_on_js_backend_state)
	var cb_error := JavaScriptBridge.create_callback(_on_js_error)
	_js_callbacks.append(cb_snapshot)
	_js_callbacks.append(cb_backend)
	_js_callbacks.append(cb_error)

	mj_obj._onSnapshot = cb_snapshot
	mj_obj._onBackendState = cb_backend
	mj_obj._onError = cb_error
	_js_wired = true


static func _json_safe(v: Variant) -> Variant:
	if v is Vector3:
		var vec3 := v as Vector3
		return [vec3.x, vec3.y, vec3.z]
	if v is Vector2:
		var vec2 := v as Vector2
		return [vec2.x, vec2.y]
	if v is Dictionary:
		var out_d := {}
		for k in (v as Dictionary).keys():
			out_d[str(k)] = _json_safe((v as Dictionary)[k])
		return out_d
	if v is Array:
		var out_a := []
		for item in (v as Array):
			out_a.append(_json_safe(item))
		return out_a
	return v


func _on_js_snapshot(js_args: Array) -> void:
	if js_args.is_empty():
		return
	var raw := str(js_args[0]).strip_edges()
	if raw.is_empty():
		return
	var parser := JSON.new()
	if parser.parse(raw) == OK and parser.data is Dictionary:
		ingest_external_snapshot(parser.data as Dictionary)


func _on_js_backend_state(js_args: Array) -> void:
	_ensure_adapter()
	if js_args.is_empty():
		return
	var mode := SoftContactSolverAdapter.normalize_backend_name(str(js_args[0]))
	if not mode.is_empty():
		var prev := adapter.backend_mode
		adapter.backend_mode = mode
		worker_started = (mode == "wasm_worker")
		adapter.worker_started = worker_started
		if mode != prev:
			backend_changed.emit(mode)
	if js_args.size() > 1:
		var msg := str(js_args[1]).strip_edges()
		if not msg.is_empty():
			status_message = msg
	snapshot_updated.emit(get_state())


func _on_js_error(js_args: Array) -> void:
	_web_worker_failed = true
	var err_text := str(js_args[0]).strip_edges() if js_args.size() > 0 else "worker_error"
	_fallback_to_analytical("WASM fallback (%s)" % err_text)
	snapshot_updated.emit(get_state())


func _request_sidecar_post(endpoint: String, body_dict: Dictionary) -> bool:
	_ensure_adapter()
	if _is_web_runtime() or not is_inside_tree():
		return false
	if not SoftContactSolverAdapter.is_loopback_url(adapter.sidecar_url):
		return false
	if _sidecar_busy:
		var queued_body := body_dict.duplicate(true)
		var prev_queued_body := _pending_sidecar_req.get("body", {}) as Dictionary
		var prev_reset := _pending_reset_before_step or bool(prev_queued_body.get("reset_first", false))
		if endpoint == "/reset":
			_pending_reset_before_step = true
		elif endpoint == "/step":
			if prev_reset or bool(queued_body.get("reset_first", false)):
				queued_body["reset_first"] = true
				_pending_reset_before_step = true
		_pending_sidecar_req = {
			"endpoint": endpoint,
			"body": queued_body,
			"epoch": _sidecar_epoch,
		}
		return true

	return _dispatch_sidecar_http(endpoint, body_dict, _sidecar_epoch)


func _dispatch_sidecar_http(endpoint: String, body_dict: Dictionary, req_epoch: int) -> bool:
	if _is_web_runtime() or not is_inside_tree():
		return false
	if not SoftContactSolverAdapter.is_loopback_url(adapter.sidecar_url):
		return false
	if _sidecar_http == null or not is_instance_valid(_sidecar_http):
		_sidecar_http = HTTPRequest.new()
		_sidecar_http.name = "SidecarHTTPRequest"
		_sidecar_http.timeout = 2.0
		add_child(_sidecar_http)
		_sidecar_http.request_completed.connect(_on_sidecar_http_completed)

	var base := adapter.sidecar_url.trim_suffix("/")
	var full_url := "%s%s" % [base, endpoint]
	if not SoftContactSolverAdapter.is_loopback_url(full_url):
		return false

	var headers := PackedStringArray(["Content-Type: application/json"])
	var payload := JSON.stringify(_json_safe(body_dict))
	var err := _sidecar_http.request(full_url, headers, HTTPClient.METHOD_POST, payload)
	if err == OK:
		_sidecar_busy = true
		_inflight_sidecar_epoch = req_epoch
		_pending_reset_before_step = false
		return true
	return false


func _flush_pending_sidecar_req() -> void:
	if _sidecar_busy or _pending_sidecar_req.is_empty():
		return
	var req := _pending_sidecar_req.duplicate(true)
	_pending_sidecar_req.clear()
	if int(req.get("epoch", -1)) != _sidecar_epoch:
		return
	if not _can_use_local_sidecar():
		return
	var dispatched := _dispatch_sidecar_http(
		str(req.get("endpoint", "/step")),
		req.get("body", {}) as Dictionary,
		int(req.get("epoch", _sidecar_epoch))
	)
	if not dispatched:
		_bump_sidecar_epoch()
		_fallback_to_analytical("Local sidecar request failed - analytical fallback active")
		snapshot_updated.emit(get_state())


func _on_sidecar_http_completed(
	result: int,
	response_code: int,
	_headers: PackedStringArray,
	body: PackedByteArray
) -> void:
	var completed_epoch := _inflight_sidecar_epoch
	_sidecar_busy = false
	_inflight_sidecar_epoch = 0
	if completed_epoch != _sidecar_epoch:
		_flush_pending_sidecar_req()
		return

	if result != HTTPRequest.RESULT_SUCCESS or response_code != 200:
		_pending_sidecar_req.clear()
		_pending_reset_before_step = false
		_fallback_to_analytical("Local sidecar unreachable - analytical fallback active")
		snapshot_updated.emit(get_state())
		return

	var text := body.get_string_from_utf8()
	var parser := JSON.new()
	if parser.parse(text) != OK or not (parser.data is Dictionary):
		_pending_sidecar_req.clear()
		_pending_reset_before_step = false
		_fallback_to_analytical("Local sidecar invalid JSON - analytical fallback active")
		snapshot_updated.emit(get_state())
		return

	var res := ingest_external_snapshot(parser.data as Dictionary)
	if not bool(res.get("ok", false)):
		if not bool(res.get("ignored", false)):
			_pending_sidecar_req.clear()
			_pending_reset_before_step = false
			_fallback_to_analytical("Local sidecar invalid snapshot - analytical fallback active")
			snapshot_updated.emit(get_state())
	_flush_pending_sidecar_req()
