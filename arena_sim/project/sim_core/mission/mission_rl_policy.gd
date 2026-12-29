class_name MissionRlPolicy
extends RefCounted

## Bundled & custom rl-policy/1 (linear) and rl-policy/2 (tanh MLP) loader,
## evaluator, and analytical Jacobian inspector extracted from MissionController.

const OBS_LEN := 18
const OBS_LABELS: Array[String] = [
	"x", "y", "sin", "cos", "v", "w", "lx", "ly", "ang",
	"rem", "ph", "lap", "box", "flg", "t", "obs", "spd", "cd",
]
const POLICY_WEIGHT_COUNT := 38
const RL_POLICY_SCHEMA := "rl-policy/1"
const RL_POLICY_V2_SCHEMA := "rl-policy/2"
const MLP_HIDDEN_MIN := 2
const MLP_HIDDEN_MAX := 64
const SINGLE_PLUSH_RL_PATH := "res://data/rl_single_plush_cem.json"
const COMPACT_8_5_RL_PATH := "res://data/rl_compact_8_5_cem.json"
const MLP_SENSED_PICO2_RL_PATH := "res://data/rl_mlp_sensed_pico2_cem.json"

static var _bundled_policy_cache: Dictionary = {}

var custom_weights: Array[float] = []
var custom_arch: String = "linear"
var custom_hidden_dim: int = 0
var custom_meta: Dictionary = {}

var single_plush_weights: Array[float] = []
var single_plush_meta: Dictionary = {}
var compact_8_5_weights: Array[float] = []
var compact_8_5_meta: Dictionary = {}
var mlp_sensed_pico2_weights: Array[float] = []
var mlp_sensed_pico2_hidden_dim: int = 0
var mlp_sensed_pico2_meta: Dictionary = {}
var rl_v2_weights: Array[float] = []
var rl_v3_weights: Array[float] = []
var loaded_catalog_sha: String = ""


static func is_rl_mode(mode_name: String) -> bool:
	return mode_name in [
		"rl_single_plush_policy",
		"rl_compact_8_5_policy",
		"rl_mlp_sensed_pico2_policy",
		"rl_v2_policy",
		"rl_v3_primary_policy",
		"custom_rl_policy",
	]


static func _is_finite_number(val: Variant) -> bool:
	var t := typeof(val)
	if t != TYPE_FLOAT and t != TYPE_INT:
		return false
	return is_finite(float(val))


static func eval_linear(weights: Array[float], obs: Array[float]) -> Vector2:
	var z_v := float(weights[OBS_LEN])
	var z_w := float(weights[2 * OBS_LEN + 1])
	for i in range(OBS_LEN):
		var o := float(obs[i])
		z_v += float(weights[i]) * o
		z_w += float(weights[OBS_LEN + 1 + i]) * o
	return Vector2(tanh(z_v), tanh(z_w))


static func eval_mlp(weights: Array[float], obs: Array[float], hidden_dim: int) -> Vector2:
	var w1_len := hidden_dim * OBS_LEN
	var b1_off := w1_len
	var w2_off := b1_off + hidden_dim
	var b2_off := w2_off + 2 * hidden_dim
	var z_v := float(weights[b2_off])
	var z_w := float(weights[b2_off + 1])
	for h in range(hidden_dim):
		var acc := float(weights[b1_off + h])
		var row := h * OBS_LEN
		for i in range(OBS_LEN):
			acc += float(weights[row + i]) * float(obs[i])
		var act_h := tanh(acc)
		z_v += float(weights[w2_off + h]) * act_h
		z_w += float(weights[w2_off + hidden_dim + h]) * act_h
	return Vector2(tanh(z_v), tanh(z_w))


static func load_bundled_linear(path: String, fallback_id: String, fallback_label: String) -> Dictionary:
	if _bundled_policy_cache.has(path):
		return _bundled_policy_cache[path] as Dictionary
	if not FileAccess.file_exists(path):
		return {}
	var raw_txt := FileAccess.get_file_as_string(path)
	var parsed: Variant = JSON.parse_string(raw_txt)
	if not (parsed is Dictionary):
		return {}
	var d := parsed as Dictionary
	var raw_w: Variant = d.get("weights", [])
	if not (raw_w is Array) or (raw_w as Array).size() != POLICY_WEIGHT_COUNT:
		return {}
	var parsed_w: Array[float] = []
	for wv in (raw_w as Array):
		if not _is_finite_number(wv):
			return {}
		parsed_w.append(float(wv))
	var jolt_ev_raw: Variant = d.get("jolt_eval_120hz", {})
	var jolt_ev_dict: Dictionary = (jolt_ev_raw as Dictionary).duplicate(true) if (jolt_ev_raw is Dictionary) else {}
	var res := {
		"weights": parsed_w,
		"meta": {
			"policy_id": str(d.get("policy_id", fallback_id)),
			"label": str(d.get("label", fallback_label)),
			"obstacle_preset": str(d.get("obstacle_preset", "single_plush")),
			"training_world_id": str(d.get("training_world_id", "world-ccw-line-sq-adv-align")),
			"robot_config_sha256": str(d.get("robot_config_sha256", "")),
			"catalog_sha256": str(d.get("catalog_sha256", "")),
			"jolt_eval_120hz": jolt_ev_dict,
		},
	}
	_bundled_policy_cache[path] = res
	return res


static func load_bundled_mlp(path: String, fallback_id: String, fallback_label: String) -> Dictionary:
	if _bundled_policy_cache.has(path):
		return _bundled_policy_cache[path] as Dictionary
	if not FileAccess.file_exists(path):
		return {}
	var raw_txt := FileAccess.get_file_as_string(path)
	var parsed: Variant = JSON.parse_string(raw_txt)
	if not (parsed is Dictionary):
		return {}
	var d := parsed as Dictionary
	if str(d.get("schema", "")) != RL_POLICY_V2_SCHEMA or str(d.get("arch", "")) != "mlp":
		return {}
	var hdim := int(d.get("hidden_dim", 0))
	if hdim < MLP_HIDDEN_MIN or hdim > MLP_HIDDEN_MAX:
		return {}
	var expected_len := hdim * (OBS_LEN + 3) + 2
	var raw_w: Variant = d.get("weights", [])
	if not (raw_w is Array) or (raw_w as Array).size() != expected_len:
		return {}
	var parsed_w: Array[float] = []
	for wv in (raw_w as Array):
		if not _is_finite_number(wv):
			return {}
		parsed_w.append(float(wv))
	var jolt_ev_raw: Variant = d.get("jolt_eval_120hz", {})
	var jolt_ev_dict: Dictionary = (jolt_ev_raw as Dictionary).duplicate(true) if (jolt_ev_raw is Dictionary) else {}
	var res := {
		"weights": parsed_w,
		"hidden_dim": hdim,
		"meta": {
			"policy_id": str(d.get("policy_id", fallback_id)),
			"label": str(d.get("label", fallback_label)),
			"schema": RL_POLICY_V2_SCHEMA,
			"arch": "mlp",
			"hidden_dim": hdim,
			"obstacle_preset": str(d.get("obstacle_preset", "single_plush")),
			"training_world_id": str(d.get("training_world_id", "world-ccw-line-sq-adv-align")),
			"robot_config_sha256": str(d.get("robot_config_sha256", "")),
			"catalog_sha256": str(d.get("catalog_sha256", "")),
			"jolt_eval_120hz": jolt_ev_dict,
		},
	}
	_bundled_policy_cache[path] = res
	return res


func load_catalog_policies(catalog: ArenaCatalog) -> void:
	var cat_sha := catalog.get_catalog_sha256() if (catalog != null and catalog.is_valid()) else ""
	if not loaded_catalog_sha.is_empty() and loaded_catalog_sha == cat_sha and not rl_v3_weights.is_empty():
		return
	single_plush_weights.clear()
	single_plush_meta.clear()
	compact_8_5_weights.clear()
	compact_8_5_meta.clear()
	mlp_sensed_pico2_weights.clear()
	mlp_sensed_pico2_hidden_dim = 0
	mlp_sensed_pico2_meta.clear()
	rl_v2_weights.clear()
	rl_v3_weights.clear()
	var sp_loaded := load_bundled_linear(SINGLE_PLUSH_RL_PATH, "rl_single_plush_cem", "Modular CEM (single_plush)")
	if not sp_loaded.is_empty():
		single_plush_weights = sp_loaded["weights"]
		single_plush_meta = sp_loaded["meta"]
	var c85_loaded := load_bundled_linear(COMPACT_8_5_RL_PATH, "rl_compact_8_5_cem", "Modular CEM (Compact 8.5\" Bidir)")
	if not c85_loaded.is_empty():
		compact_8_5_weights = c85_loaded["weights"]
		compact_8_5_meta = c85_loaded["meta"]
	var mlp_loaded := load_bundled_mlp(MLP_SENSED_PICO2_RL_PATH, "rl_mlp_sensed_pico2_cem", "Colab L4 Curriculum MLP-6 (Sensed + Pico 2 + G02)")
	if not mlp_loaded.is_empty():
		mlp_sensed_pico2_weights = mlp_loaded["weights"]
		mlp_sensed_pico2_hidden_dim = int(mlp_loaded.get("hidden_dim", 0))
		mlp_sensed_pico2_meta = mlp_loaded["meta"]
	if catalog == null or not catalog.is_valid():
		return
	var p2 := catalog.get_policy("rl_v2")
	if p2.has("weights") and (p2["weights"] is Array):
		for w in p2["weights"]:
			rl_v2_weights.append(float(w))
	var p3 := catalog.get_policy("rl_v3_primary")
	if p3.has("weights") and (p3["weights"] is Array):
		for w in p3["weights"]:
			rl_v3_weights.append(float(w))
	loaded_catalog_sha = cat_sha


func get_bundled_summary() -> Dictionary:
	return {
		"rl_single_plush": single_plush_meta.duplicate(true),
		"rl_compact_8_5": compact_8_5_meta.duplicate(true),
		"rl_mlp_sensed_pico2": mlp_sensed_pico2_meta.duplicate(true),
		"legacy_2d_jolt_oracle": {
			"rl_v2": {"done": 0, "n": 5, "mean_score": 10.0, "note": "stalls pre-flag WAIT_START in 120 Hz Jolt oracle due to reverse-spin/transfer delta"},
			"rl_v3_primary": {"done": 0, "n": 5, "mean_score": 10.0, "note": "stalls pre-flag WAIT_START in 120 Hz Jolt oracle due to reverse-spin/transfer delta"},
		},
	}


func load_custom_policy_json(json_text: String) -> Dictionary:
	if json_text.length() > SimImportGuards.MAX_IMPORT_BYTES:
		return {"ok": false, "error": "Policy JSON exceeds 10 MiB safety limit"}
	if json_text.strip_edges().is_empty():
		return {"ok": false, "error": "Policy JSON text cannot be empty"}

	var json := JSON.new()
	var parse_err := json.parse(json_text)
	if parse_err != OK:
		return {
			"ok": false,
			"error": "Invalid policy JSON at line %d: %s" % [json.get_error_line(), json.get_error_message()],
		}
	if not (json.data is Dictionary):
		return {"ok": false, "error": "Policy JSON root must be a Dictionary"}
	return load_custom_policy_dict(json.data as Dictionary)


func load_custom_policy_dict(root: Dictionary) -> Dictionary:
	var schema_val: Variant = root.get("schema", "")
	var schema_str := str(schema_val) if (schema_val is String) else ""
	var parsed_arch := "linear"
	var parsed_hidden := 0
	var expected_len := POLICY_WEIGHT_COUNT
	if schema_str == RL_POLICY_SCHEMA:
		parsed_arch = "linear"
		expected_len = POLICY_WEIGHT_COUNT
	elif schema_str == RL_POLICY_V2_SCHEMA:
		var arch_str := str(root.get("arch", "mlp")).strip_edges().to_lower()
		if arch_str == "linear":
			parsed_arch = "linear"
			expected_len = POLICY_WEIGHT_COUNT
		elif arch_str == "mlp":
			parsed_arch = "mlp"
			var h_v: Variant = root.get("hidden_dim", 0)
			if not _is_finite_number(h_v):
				return {"ok": false, "error": "Policy 'hidden_dim' must be an integer in [%d, %d]" % [MLP_HIDDEN_MIN, MLP_HIDDEN_MAX]}
			parsed_hidden = int(h_v)
			if parsed_hidden < MLP_HIDDEN_MIN or parsed_hidden > MLP_HIDDEN_MAX or float(h_v) != float(parsed_hidden):
				return {
					"ok": false,
					"error": "Policy 'hidden_dim' must be an integer in [%d, %d] (got %s)" % [
						MLP_HIDDEN_MIN, MLP_HIDDEN_MAX, SimImportGuards.sanitize_echo_token(str(h_v))
					],
				}
			expected_len = parsed_hidden * (OBS_LEN + 3) + 2
		else:
			return {
				"ok": false,
				"error": "Unsupported rl-policy/2 arch '%s' (expected 'linear' or 'mlp')" % SimImportGuards.sanitize_echo_token(arch_str),
			}
	else:
		return {
			"ok": false,
			"error": "Unexpected policy schema '%s' (expected '%s' or '%s')" % [
				SimImportGuards.sanitize_echo_token(str(schema_val)), RL_POLICY_SCHEMA, RL_POLICY_V2_SCHEMA
			],
		}

	var weights_val: Variant = root.get("weights", null)
	if not (weights_val is Array):
		return {"ok": false, "error": "Policy JSON missing 'weights' array"}
	var raw_weights: Array = weights_val
	if raw_weights.size() != expected_len:
		return {
			"ok": false,
			"error": "Policy 'weights' must have %d entries (got %d)" % [expected_len, raw_weights.size()],
		}

	var parsed_weights: Array[float] = []
	for i in range(raw_weights.size()):
		var w_v: Variant = raw_weights[i]
		var wt := typeof(w_v)
		if wt != TYPE_FLOAT and wt != TYPE_INT:
			return {"ok": false, "error": "Policy weight at index %d must be numeric" % i}
		var wf := float(w_v)
		if is_nan(wf) or is_inf(wf):
			return {"ok": false, "error": "Policy weight at index %d must be finite" % i}
		parsed_weights.append(wf)

	var raw_twid := str(root.get("training_world_id", "")).strip_edges()
	var raw_wid := str(root.get("world_id", "")).strip_edges()
	var resolved_twid := raw_twid if not raw_twid.is_empty() else raw_wid
	var resolved_wid := raw_wid if not raw_wid.is_empty() else raw_twid

	custom_weights = parsed_weights
	custom_arch = parsed_arch
	custom_hidden_dim = parsed_hidden
	var safe_pid := SimImportGuards.sanitize_echo_token(str(root.get("policy_id", "custom_rl")), 160)
	if safe_pid.is_empty():
		safe_pid = "custom_rl"
	var safe_lbl := SimImportGuards.sanitize_echo_token(str(root.get("label", "Custom RL policy")), 240)
	if safe_lbl.is_empty():
		safe_lbl = "Custom RL policy"
	custom_meta = {
		"policy_id": safe_pid,
		"schema": schema_str,
		"arch": parsed_arch,
		"hidden_dim": parsed_hidden,
		"training_world_id": SimImportGuards.sanitize_echo_token(resolved_twid, 128),
		"world_id": SimImportGuards.sanitize_echo_token(resolved_wid, 128),
		"robot_config_sha256": SimImportGuards.sanitize_echo_token(str(root.get("robot_config_sha256", "")), 64),
		"label": safe_lbl,
	}
	return {
		"ok": true,
		"error": "",
		"schema": schema_str,
		"policy_id": custom_meta["policy_id"],
		"world_id": custom_meta["world_id"],
		"robot_config_sha256": custom_meta["robot_config_sha256"],
		"arch": parsed_arch,
		"hidden_dim": parsed_hidden,
	}


func get_custom_policy_meta() -> Dictionary:
	return custom_meta.duplicate(true)


func has_custom_policy() -> bool:
	if custom_arch == "mlp":
		return custom_hidden_dim >= MLP_HIDDEN_MIN and custom_weights.size() == custom_hidden_dim * (OBS_LEN + 3) + 2
	return custom_weights.size() == POLICY_WEIGHT_COUNT


func active_weights(mode_name: String) -> Array[float]:
	if mode_name == "rl_single_plush_policy":
		return single_plush_weights
	if mode_name == "rl_compact_8_5_policy":
		return compact_8_5_weights
	if mode_name == "rl_mlp_sensed_pico2_policy":
		return mlp_sensed_pico2_weights
	if mode_name == "rl_v2_policy":
		return rl_v2_weights
	if mode_name == "rl_v3_primary_policy":
		return rl_v3_weights
	if mode_name == "custom_rl_policy":
		return custom_weights
	return []


func get_active_policy_spec(mode_name: String) -> Dictionary:
	var weights := active_weights(mode_name)
	var arch := "none"
	var hdim := 0
	var pid := ""
	var schema := ""
	if mode_name == "custom_rl_policy":
		arch = custom_arch
		hdim = custom_hidden_dim
		pid = str(custom_meta.get("policy_id", "custom_rl"))
		schema = str(custom_meta.get("schema", RL_POLICY_V2_SCHEMA if arch == "mlp" else RL_POLICY_SCHEMA))
	elif mode_name == "rl_single_plush_policy":
		arch = "linear"
		pid = str(single_plush_meta.get("policy_id", "rl_single_plush_cem"))
		schema = RL_POLICY_SCHEMA
	elif mode_name == "rl_compact_8_5_policy":
		arch = "linear"
		pid = str(compact_8_5_meta.get("policy_id", "rl_compact_8_5_cem"))
		schema = RL_POLICY_SCHEMA
	elif mode_name == "rl_mlp_sensed_pico2_policy":
		arch = "mlp"
		hdim = mlp_sensed_pico2_hidden_dim
		pid = str(mlp_sensed_pico2_meta.get("policy_id", "rl_mlp_sensed_pico2_cem"))
		schema = RL_POLICY_V2_SCHEMA
	elif mode_name == "rl_v2_policy":
		arch = "linear"
		pid = "rl_v2"
		schema = RL_POLICY_SCHEMA
	elif mode_name == "rl_v3_primary_policy":
		arch = "linear"
		pid = "rl_v3_primary"
		schema = RL_POLICY_SCHEMA
	return {
		"is_rl": is_rl_mode(mode_name),
		"schema": schema,
		"arch": arch,
		"hidden_dim": hdim,
		"policy_id": pid,
		"weights": weights,
	}


func evaluate_mode(mode_name: String, obs: Array[float]) -> Dictionary:
	var weights := active_weights(mode_name)
	var mlp_h := 0
	if mode_name == "custom_rl_policy" and custom_arch == "mlp":
		mlp_h = custom_hidden_dim
	elif mode_name == "rl_mlp_sensed_pico2_policy":
		mlp_h = mlp_sensed_pico2_hidden_dim
	if mlp_h >= MLP_HIDDEN_MIN and weights.size() == mlp_h * (OBS_LEN + 3) + 2:
		var act_m := eval_mlp(weights, obs, mlp_h)
		return {"valid": true, "v_cmd": float(act_m.x), "w_cmd": float(act_m.y)}
	if weights.size() == POLICY_WEIGHT_COUNT:
		var act := eval_linear(weights, obs)
		return {"valid": true, "v_cmd": float(act.x), "w_cmd": float(act.y)}
	return {"valid": false, "v_cmd": 0.0, "w_cmd": 0.0}


func build_inspection(mode_name: String, obs: Array[float], last_v_cmd: float, last_w_cmd: float) -> Dictionary:
	var spec := get_active_policy_spec(mode_name)
	var is_rl: bool = bool(spec["is_rl"])
	var arch: String = str(spec["arch"])
	var hdim: int = int(spec["hidden_dim"])
	var pid: String = str(spec["policy_id"])
	var weights: Array[float] = spec["weights"] as Array[float]

	var top_v: Array[Dictionary] = []
	var top_w: Array[Dictionary] = []
	var hidden_acts: Array[float] = []
	if is_rl and arch == "linear" and weights.size() == POLICY_WEIGHT_COUNT:
		var v_items: Array[Dictionary] = []
		var w_items: Array[Dictionary] = []
		for i in range(OBS_LEN):
			var c_v := weights[i] * obs[i]
			var c_w := weights[19 + i] * obs[i]
			v_items.append({"idx": i, "label": OBS_LABELS[i], "contrib": snappedf(c_v, 0.001), "abs_c": absf(c_v)})
			w_items.append({"idx": i, "label": OBS_LABELS[i], "contrib": snappedf(c_w, 0.001), "abs_c": absf(c_w)})
		v_items.sort_custom(func(a: Dictionary, b: Dictionary) -> bool: return float(a["abs_c"]) > float(b["abs_c"]))
		w_items.sort_custom(func(a: Dictionary, b: Dictionary) -> bool: return float(a["abs_c"]) > float(b["abs_c"]))
		for k in range(3):
			top_v.append({"idx": int(v_items[k]["idx"]), "label": str(v_items[k]["label"]), "contrib": float(v_items[k]["contrib"])})
			top_w.append({"idx": int(w_items[k]["idx"]), "label": str(w_items[k]["label"]), "contrib": float(w_items[k]["contrib"])})
	elif is_rl and arch == "mlp" and hdim >= MLP_HIDDEN_MIN and weights.size() == hdim * (OBS_LEN + 3) + 2:
		var w1_len := hdim * OBS_LEN
		var b1_off := w1_len
		var w2_off := b1_off + hdim
		var b2_off := w2_off + 2 * hdim
		var z_v := float(weights[b2_off])
		var z_w := float(weights[b2_off + 1])
		var h_vals: Array[float] = []
		h_vals.resize(hdim)
		for j in range(hdim):
			var acc := float(weights[b1_off + j])
			var row := j * OBS_LEN
			for i in range(OBS_LEN):
				acc += float(weights[row + i]) * float(obs[i])
			var hj := tanh(acc)
			h_vals[j] = hj
			hidden_acts.append(snappedf(hj, 0.001))
			z_v += float(weights[w2_off + j]) * hj
			z_w += float(weights[w2_off + hdim + j]) * hj
		var a_v := tanh(z_v)
		var a_w := tanh(z_w)
		var out_deriv_v := 1.0 - a_v * a_v
		var out_deriv_w := 1.0 - a_w * a_w
		var v_items_m: Array[Dictionary] = []
		var w_items_m: Array[Dictionary] = []
		for i in range(OBS_LEN):
			var sum_v := 0.0
			var sum_w := 0.0
			for j in range(hdim):
				var hj := h_vals[j]
				var dh := 1.0 - hj * hj
				var w1_ji := float(weights[j * OBS_LEN + i])
				sum_v += float(weights[w2_off + j]) * dh * w1_ji
				sum_w += float(weights[w2_off + hdim + j]) * dh * w1_ji
			var c_v_m := out_deriv_v * sum_v * float(obs[i])
			var c_w_m := out_deriv_w * sum_w * float(obs[i])
			v_items_m.append({"idx": i, "label": OBS_LABELS[i], "contrib": snappedf(c_v_m, 0.001), "abs_c": absf(c_v_m)})
			w_items_m.append({"idx": i, "label": OBS_LABELS[i], "contrib": snappedf(c_w_m, 0.001), "abs_c": absf(c_w_m)})
		v_items_m.sort_custom(func(a: Dictionary, b: Dictionary) -> bool: return float(a["abs_c"]) > float(b["abs_c"]))
		w_items_m.sort_custom(func(a: Dictionary, b: Dictionary) -> bool: return float(a["abs_c"]) > float(b["abs_c"]))
		for k in range(3):
			top_v.append({"idx": int(v_items_m[k]["idx"]), "label": str(v_items_m[k]["label"]), "contrib": float(v_items_m[k]["contrib"])})
			top_w.append({"idx": int(w_items_m[k]["idx"]), "label": str(w_items_m[k]["label"]), "contrib": float(w_items_m[k]["contrib"])})

	var rounded_obs: Array[float] = []
	for fv in obs:
		rounded_obs.append(snappedf(fv, 0.001))
	return {
		"controller_mode": mode_name,
		"is_rl_active": is_rl,
		"policy_id": pid,
		"arch": arch,
		"hidden_dim": hdim,
		"labels": OBS_LABELS.duplicate(),
		"obs": rounded_obs,
		"hidden_activations": hidden_acts,
		"v_cmd": snappedf(last_v_cmd, 0.001),
		"w_cmd": snappedf(last_w_cmd, 0.001),
		"top_v_contrib": top_v,
		"top_w_contrib": top_w,
	}
