class_name BrowserCemTrainer
extends RefCounted

## Non-blocking pure-GDScript Cross-Entropy Method (CEM) RL policy trainer
## running on the fast-kinematics / 2.5D surrogate inside the browser/native app.
##
## Strictly enforces disjoint training seeds (0..99; default [0, 1]) separated
## from the held-out evaluation split (100..119) and emits standard rl-policy/1
## (default 38-weight linear projected onto the 8-weight bilateral mirror-symmetric
## subspace) or compact rl-policy/2 (18->4->2 tanh MLP) JSON with honest
## synthetic/unmeasured hobby-project provenance.

const OBS_LEN := MissionController.OBS_LEN
const WEIGHT_COUNT := MissionController.POLICY_WEIGHT_COUNT
const DEFAULT_MLP_HIDDEN_DIM := 4
const STEP_DT_S := 0.05
const MAX_EPISODE_TICKS := 2200
const MAX_GENERATIONS := 20
const MAX_POPULATION := 24
const MAX_TRAIN_SEEDS := 4

const NOISE_DR_PROFILES: Array[String] = ["nominal", "bench_conservative", "harsh_floor"]


static func physics_hz_for_pico2(pico2_enabled: bool) -> int:
	return 200 if pico2_enabled else 80


static func physics_desc_for(physics_hz: int) -> String:
	var hz := 200 if physics_hz >= 200 else 80
	return "%d Hz (%dx substepped %s, 20 Hz control)" % [hz, 10 if hz >= 200 else 4, "pico2" if hz >= 200 else "2.5D"]


static func physics_label_for(physics_hz: int) -> String:
	var hz := 200 if physics_hz >= 200 else 80
	return "%d Hz %s" % [hz, "pico2" if hz >= 200 else "2.5D"]


const PRESETS: Array[Dictionary] = [
	{
		"id": "quick_demo",
		"label": "Quick Demo (4 Gen x 8 · Seeds 0-1)",
		"short_label": "Quick 0-1",
		"generations": 4,
		"pop_size": 8,
		"train_seeds": [0, 1],
		"arch": "linear",
		"hidden_dim": 0,
		"bidirectional": false,
		"noise_dr": false,
	},
	{
		"id": "multi_seed_gen",
		"label": "Multi-Seed Gen (5 Gen x 10 · Seeds 0-3)",
		"short_label": "Multi 0-3",
		"generations": 5,
		"pop_size": 10,
		"train_seeds": [0, 1, 2, 3],
		"arch": "linear",
		"hidden_dim": 0,
		"bidirectional": false,
		"noise_dr": false,
	},
	{
		"id": "deep_generalize",
		"label": "Deep Search (8 Gen x 12 · Seeds 0-3)",
		"short_label": "Deep 0-3",
		"generations": 8,
		"pop_size": 12,
		"train_seeds": [0, 1, 2, 3],
		"arch": "linear",
		"hidden_dim": 0,
		"bidirectional": false,
		"noise_dr": false,
	},
	{
		"id": "bidir_robust",
		"label": "Bidir + Noise DR (4 Gen x 8 · CCW+CW)",
		"short_label": "Bidir+DR",
		"generations": 4,
		"pop_size": 8,
		"train_seeds": [0, 1],
		"arch": "linear",
		"hidden_dim": 0,
		"bidirectional": true,
		"noise_dr": true,
	},
	{
		"id": "mlp4_bidir",
		"label": "Compact MLP 18->4->2 (4 Gen x 8 · CCW+CW)",
		"short_label": "MLP4 Bidir",
		"generations": 4,
		"pop_size": 8,
		"train_seeds": [0, 1],
		"arch": "mlp",
		"hidden_dim": 4,
		"bidirectional": true,
		"noise_dr": true,
	},
	{
		"id": "sensed_pico2_g02",
		"label": "Sensed + Pico2 + G02 ±1\" (4 Gen x 8 · CCW+CW)",
		"short_label": "Sensed+P2+G02",
		"generations": 4,
		"pop_size": 8,
		"train_seeds": [0, 1],
		"arch": "linear",
		"hidden_dim": 0,
		"bidirectional": true,
		"noise_dr": true,
		"sensed_rl_enabled": true,
		"pico2_firmware_loop_enabled": true,
		"g02_tolerance_in": 1.0,
	},
]

# Bilateral mirror-symmetric ego-centric subspace matching train_modular_rl.py:
# - Even ego features contribute ONLY to v_cmd: 4:v, 6:lx, 15:obs, 17:cd (+ 18:bias_v)
# - Odd ego features contribute ONLY to w_cmd: 5:w, 7:ly, 8:ang (with bias_w strictly 0.0)
const V_EVEN_EGO_INDICES: Array[int] = [4, 6, 15, 17]
const W_ODD_EGO_INDICES: Array[int] = [5, 7, 8]
const MLP_EGO_FEATURE_INDICES: Array[int] = [4, 5, 6, 7, 8, 15, 17]
const EGO_FEATURE_INDICES: Array[int] = [4, 5, 6, 7, 8, 9, 15, 16, 17]

var _active: bool = false
var _finished: bool = false
var _cancelled: bool = false
var _catalog: ArenaCatalog = null
var _cfg_snapshot: RobotConfig = null
var _world_id: String = "world-ccw-line-sq-adv-align"
var _train_world_ids: Array[String] = ["world-ccw-line-sq-adv-align"]
var _world_options: Dictionary = {}
var _divider_variant: String = "cad_1x1"
var _wall_thickness_in: float = 1.0
var _obstacle_preset: String = "single_plush"
var _physical_exchange: bool = true
var _start_trigger_mode: String = "flag_raise"
var _sensed_rl_enabled: bool = false
var _pico2_firmware_loop_enabled: bool = false
var _noise_overrides: Dictionary = {}
var _robot_config_sha256: String = ""
var _catalog_sha256: String = ""

var _arch: String = "linear"
var _hidden_dim: int = 0
var _ego_symmetric: bool = true
var _antithetic: bool = true
var _bidirectional: bool = false
var _noise_dr: bool = false
var _noise_profiles: Array[String] = ["nominal"]

var _generations: int = 4
var _pop_size: int = 8
var _train_seeds: Array[int] = [0, 1]
var _eval_schedule: Array[Dictionary] = []
var _master_seed: int = 42
var _rng: RandomNumberGenerator = RandomNumberGenerator.new()

var _active_dims: Array[int] = []
var _mu: Array[float] = []
var _sigma: Array[float] = []
var _population: Array = []
var _fitness_sum: Array[float] = []
var _score_sum: Array[float] = []
var _done_count: Array[int] = []

var _cur_gen: int = 0
var _cur_cand: int = 0
var _cur_eval_idx: int = 0
var _worker_mc: MissionController = null
var _worker_t: float = 0.0
var _worker_ticks: int = 0
var _eval_world_cache: Dictionary = {}

var _best_weights: Array[float] = []
var _best_fitness: float = -INF
var _best_score: float = 0.0
var _best_done_rate: float = 0.0
var _history: Array[Dictionary] = []
var _policy_id: String = ""
var _preset_id: String = "quick_demo"
var _preset_label: String = "Quick Demo (4 Gen x 8 · Seeds 0-1)"


static func list_presets() -> Array[Dictionary]:
	var out: Array[Dictionary] = []
	for p in PRESETS:
		out.append(p.duplicate(true))
	return out


static func get_preset(preset_id: String) -> Dictionary:
	var clean := preset_id.strip_edges().to_lower()
	for p in PRESETS:
		if str(p.get("id", "")) == clean:
			return p.duplicate(true)
	return {}


static func get_active_linear_dims() -> Array[int]:
	var dims: Array[int] = []
	for fi in V_EVEN_EGO_INDICES:
		dims.append(fi)
	dims.append(OBS_LEN)
	for fi in W_ODD_EGO_INDICES:
		dims.append(OBS_LEN + 1 + fi)
	return dims


func _expected_weight_count() -> int:
	if _arch == "mlp":
		return _hidden_dim * (OBS_LEN + 3) + 2
	return WEIGHT_COUNT


func is_active() -> bool:
	return _active


func has_policy() -> bool:
	var expected := _expected_weight_count()
	return expected > 0 and _best_weights.size() == expected


func cancel() -> void:
	_active = false
	_cancelled = true
	_worker_mc = null
	_eval_world_cache.clear()


func start(
	catalog: ArenaCatalog,
	world: RulesetWorld,
	cfg: RobotConfig,
	options: Dictionary = {}
) -> Dictionary:
	if catalog == null or world == null or cfg == null:
		return {"ok": false, "error": "Simulator catalog, world, and robot config are required"}

	var req_preset := str(options.get("preset_id", "")).strip_edges().to_lower()
	var preset_def := get_preset(req_preset) if not req_preset.is_empty() else {}
	if not req_preset.is_empty() and preset_def.is_empty() and req_preset != "custom":
		return {"ok": false, "error": "Unknown browser CEM training preset '%s'" % req_preset}

	var def_gens := int(preset_def.get("generations", 4)) if not preset_def.is_empty() else 4
	var def_pop := int(preset_def.get("pop_size", 8)) if not preset_def.is_empty() else 8
	var def_seeds: Array = (preset_def.get("train_seeds", [0, 1]) as Array) if not preset_def.is_empty() else [0, 1]
	var def_arch := str(preset_def.get("arch", "linear")) if not preset_def.is_empty() else "linear"
	var def_hdim := int(preset_def.get("hidden_dim", 0)) if not preset_def.is_empty() else 0
	var def_bidir := bool(preset_def.get("bidirectional", false)) if not preset_def.is_empty() else false
	var def_noise_dr := bool(preset_def.get("noise_dr", false)) if not preset_def.is_empty() else false

	var req_arch := str(options.get("arch", def_arch)).strip_edges().to_lower()
	if req_arch != "linear" and req_arch != "mlp":
		return {"ok": false, "error": "Unsupported browser CEM arch '%s' (expected 'linear' or 'mlp')" % req_arch}
	var req_hdim := 0
	if req_arch == "mlp":
		var raw_h: Variant = options.get("hidden_dim", def_hdim if def_hdim > 0 else DEFAULT_MLP_HIDDEN_DIM)
		if not ((typeof(raw_h) == TYPE_INT or typeof(raw_h) == TYPE_FLOAT) and is_finite(float(raw_h))):
			return {"ok": false, "error": "MLP hidden_dim must be a finite integer"}
		req_hdim = int(roundf(float(raw_h)))
		if req_hdim < MissionController.MLP_HIDDEN_MIN or req_hdim > MissionController.MLP_HIDDEN_MAX:
			return {
				"ok": false,
				"error": "MLP hidden_dim %d out of supported range [%d, %d]" % [req_hdim, MissionController.MLP_HIDDEN_MIN, MissionController.MLP_HIDDEN_MAX],
			}

	var gens := clampi(int(options.get("generations", def_gens)), 1, MAX_GENERATIONS)
	var pop := clampi(int(options.get("pop_size", def_pop)), 3, MAX_POPULATION)
	var mseed := int(options.get("master_seed", 42))
	var parsed_seeds: Array[int] = []
	var raw_seeds: Variant = options.get("train_seeds", def_seeds)
	if raw_seeds is Array:
		var seed_arr: Array = raw_seeds as Array
		# Validate EVERY supplied seed before deduplicating/capping so a held-out eval
		# seed (100-119) or invalid entry past index MAX_TRAIN_SEEDS cannot silently slip by.
		for idx in range(seed_arr.size()):
			var sv: Variant = seed_arr[idx]
			if not ((typeof(sv) == TYPE_INT or typeof(sv) == TYPE_FLOAT) and is_finite(float(sv))):
				return {"ok": false, "error": "Train seed at index %d must be a finite integer in disjoint range 0-99" % idx}
			var si := int(roundf(float(sv)))
			if si >= 100 and si <= 119:
				return {"ok": false, "error": "Train seed %d overlaps held-out eval split (100-119); use disjoint train seeds 0-99" % si}
			if si < 0 or si >= 100:
				return {"ok": false, "error": "Train seed %d out of disjoint training range (0-99)" % si}
			if not (si in parsed_seeds) and parsed_seeds.size() < MAX_TRAIN_SEEDS:
				parsed_seeds.append(si)
	if parsed_seeds.is_empty():
		parsed_seeds = [0, 1]

	var req_ego_sym := bool(options.get("ego_symmetric", true))
	var req_antithetic := bool(options.get("antithetic", true))
	var req_bidir := bool(options.get("bidirectional", def_bidir))
	var req_noise_dr := bool(options.get("noise_dr", def_noise_dr))

	var train_worlds: Array[String] = [world.world_id]
	var raw_also: Variant = options.get("also_worlds", [])
	if raw_also is Array:
		for aw_v in (raw_also as Array):
			var aw := str(aw_v).strip_edges()
			if aw.is_empty():
				continue
			if not catalog.has_world(aw):
				return {"ok": false, "error": "Unknown also_worlds entry '%s'" % aw}
			if not (aw in train_worlds):
				train_worlds.append(aw)
	if req_bidir:
		var counterpart := _counterpart_world_id(catalog, world.world_id)
		if not counterpart.is_empty() and not (counterpart in train_worlds):
			train_worlds.append(counterpart)
		req_bidir = train_worlds.size() >= 2

	var parsed_profiles: Array[String] = []
	var raw_profs: Variant = options.get("noise_profiles", [])
	if raw_profs is Array and not (raw_profs as Array).is_empty():
		for np_v in (raw_profs as Array):
			var np_s := str(np_v).strip_edges().to_lower()
			if not HardwareNoiseProfile.is_valid_profile(np_s):
				return {"ok": false, "error": "Unknown noise profile '%s' in noise_profiles" % str(np_v)}
			if not (np_s in parsed_profiles):
				parsed_profiles.append(np_s)
	elif req_noise_dr:
		for np_s in NOISE_DR_PROFILES:
			parsed_profiles.append(np_s)
	else:
		parsed_profiles.append("nominal")
	req_noise_dr = parsed_profiles.size() > 1 or (parsed_profiles.size() == 1 and parsed_profiles[0] != "nominal")

	_preset_id = str(preset_def.get("id", "custom")) if not preset_def.is_empty() else "custom"
	_preset_label = str(preset_def.get("label", "Custom (%d Gen x %d · %d seeds)" % [gens, pop, parsed_seeds.size()])) if not preset_def.is_empty() else ("Custom (%d Gen x %d · %d seeds)" % [gens, pop, parsed_seeds.size()])

	_catalog = catalog
	_cfg_snapshot = cfg.clone()
	_world_id = world.world_id
	_train_world_ids = train_worlds
	var preset_g02 := float(preset_def.get("g02_tolerance_in", 0.0)) if not preset_def.is_empty() else 0.0
	var req_g02 := clampf(float(options.get("g02_tolerance_in", maxf(world.g02_tolerance_in, preset_g02))), 0.0, 1.0)
	_world_options = {
		"pit_fixture_enabled": world.pit_fixture_enabled,
		"tire_mass_g": world.tire_mass_g,
		"tire_ground_mu": world.tire_ground_mu,
		"g02_tolerance_in": req_g02,
		"quadrant_reading_mode": world.quadrant_reading_mode,
		"apriltag_mount_variant": world.apriltag_mount_variant,
	}
	_divider_variant = world.divider_variant
	_wall_thickness_in = world.wall_thickness_in
	_obstacle_preset = world.obstacle_preset
	_physical_exchange = bool(options.get("physical_exchange", true))
	var req_trig := str(options.get("start_trigger_mode", "flag_raise")).strip_edges().to_lower()
	_start_trigger_mode = req_trig if req_trig in MissionController.VALID_START_TRIGGER_MODES else "flag_raise"
	var preset_sensed := bool(preset_def.get("sensed_rl_enabled", false)) if not preset_def.is_empty() else false
	var preset_pico2 := bool(preset_def.get("pico2_firmware_loop_enabled", false)) if not preset_def.is_empty() else false
	_sensed_rl_enabled = bool(options.get("sensed_rl_enabled", false)) or preset_sensed
	_pico2_firmware_loop_enabled = bool(options.get("pico2_firmware_loop_enabled", false)) or preset_pico2
	var raw_nov: Variant = options.get("noise_overrides", {})
	_noise_overrides = (raw_nov as Dictionary).duplicate(true) if (raw_nov is Dictionary) else {}
	_robot_config_sha256 = str(options.get("robot_config_sha256", ""))
	_catalog_sha256 = catalog.get_catalog_sha256()

	_arch = req_arch
	_hidden_dim = req_hdim
	_ego_symmetric = req_ego_sym
	_antithetic = req_antithetic
	_bidirectional = req_bidir
	_noise_dr = req_noise_dr
	_noise_profiles = parsed_profiles

	_generations = gens
	_pop_size = pop
	_train_seeds = parsed_seeds
	_eval_schedule.clear()
	for wid in _train_world_ids:
		for s in _train_seeds:
			for np_id in _noise_profiles:
				_eval_schedule.append({
					"world_id": wid,
					"seed": s,
					"noise_profile": np_id,
				})

	_master_seed = mseed
	_rng = RandomNumberGenerator.new()
	_rng.seed = _master_seed

	_init_prior_distribution()
	_best_weights = _mu.duplicate()
	_best_fitness = -INF
	_best_score = 0.0
	_best_done_rate = 0.0
	_history.clear()
	var ptag := _preset_id.replace("multi_seed_gen", "multi").replace("quick_demo", "quick").replace("deep_generalize", "deep")
	var suffix := ""
	if _arch == "mlp":
		suffix += "_mlp%d" % _hidden_dim
	if _bidirectional:
		suffix += "_bidir"
	if _noise_dr:
		suffix += "_ndr"
	_policy_id = "browser_cem_%s_%s_s%d_g%d%s" % [_cfg_snapshot.chassis_id, ptag, _master_seed, _generations, suffix]

	_cur_gen = 0
	_cur_cand = 0
	_cur_eval_idx = 0
	_finished = false
	_cancelled = false
	_active = true
	_eval_world_cache.clear()
	_sample_generation_population()
	_prepare_current_episode()
	return {"ok": true, "state": get_state()}


static func _counterpart_world_id(catalog: ArenaCatalog, wid: String) -> String:
	if catalog == null:
		return ""
	if wid.contains("-ccw-"):
		var cw := wid.replace("-ccw-", "-cw-")
		if catalog.has_world(cw):
			return cw
		if catalog.has_world("world-cw-line-sq-adv-align"):
			return "world-cw-line-sq-adv-align"
	elif wid.contains("-cw-"):
		var ccw := wid.replace("-cw-", "-ccw-")
		if catalog.has_world(ccw):
			return ccw
		if catalog.has_world("world-ccw-line-sq-adv-align"):
			return "world-ccw-line-sq-adv-align"
	return ""


func step_budget(max_ticks: int = 120) -> Dictionary:
	if not _active:
		return {"changed": false, "state": get_state()}
	var budget := maxi(1, max_ticks)
	var changed := false
	while _active and budget > 0:
		if _worker_mc == null:
			_prepare_current_episode()
			if not _active or _worker_mc == null:
				break
		_worker_t += STEP_DT_S
		_worker_ticks += 1
		budget -= 1
		var out := _worker_mc.step({
			"sim_time_s": _worker_t,
			"flag_up": MissionController.compute_auto_flag_up(_worker_t, _start_trigger_mode, 0.60),
		}, STEP_DT_S)
		var ph := str(out.get("phase", ""))
		if ph in ["DONE", "STOPPED"] or _worker_ticks >= MAX_EPISODE_TICKS:
			_finish_current_episode(out)
			changed = true
	return {"changed": changed, "state": get_state()}


func get_state() -> Dictionary:
	var phys_hz := physics_hz_for_pico2(_pico2_firmware_loop_enabled)
	var phys_desc := physics_desc_for(phys_hz)
	var evals_per_cand := maxi(1, _eval_schedule.size())
	var total_evals := _generations * _pop_size * evals_per_cand
	var completed_evals := 0
	if _finished:
		completed_evals = total_evals
	elif _active or _cancelled:
		completed_evals = (
			_cur_gen * _pop_size * evals_per_cand
			+ _cur_cand * evals_per_cand
			+ _cur_eval_idx
		)
	var prog := clampf(float(completed_evals) / float(maxi(1, total_evals)), 0.0, 1.0)
	return {
		"active": _active,
		"finished": _finished,
		"cancelled": _cancelled,
		"has_policy": has_policy(),
		"policy_id": _policy_id,
		"schema": MissionController.RL_POLICY_V2_SCHEMA if _arch == "mlp" else MissionController.RL_POLICY_SCHEMA,
		"arch": _arch,
		"hidden_dim": _hidden_dim,
		"ego_symmetric": _ego_symmetric,
		"antithetic": _antithetic,
		"bidirectional": _bidirectional,
		"train_world_ids": _train_world_ids.duplicate(),
		"noise_dr": _noise_dr,
		"noise_profiles": _noise_profiles.duplicate(),
		"active_weight_count": _active_dims.size(),
		"preset_id": _preset_id,
		"preset_label": _preset_label,
		"available_presets": list_presets(),
		"world_id": _world_id,
		"obstacle_preset": _obstacle_preset,
		"chassis_id": _cfg_snapshot.chassis_id if _cfg_snapshot != null else "",
		"generations": _generations,
		"current_generation": _cur_gen,
		"pop_size": _pop_size,
		"current_candidate": _cur_cand,
		"train_seeds": _train_seeds.duplicate(),
		"eval_seeds": [100, 101, 102, 103, 104],
		"master_seed": _master_seed,
		"completed_evals": completed_evals,
		"total_evals": total_evals,
		"progress_frac": snappedf(prog, 0.001),
		"best_fitness": snappedf(_best_fitness, 0.1) if is_finite(_best_fitness) else 0.0,
		"best_score": snappedf(_best_score, 0.1),
		"best_done_rate": snappedf(_best_done_rate, 0.01),
		"history": _history.duplicate(true),
		"physics_hz": phys_hz,
		"physics_desc": phys_desc,
		"physics_label": physics_label_for(phys_hz),
		"control_hz": 20,
		"sensed_rl_enabled": _sensed_rl_enabled,
		"pico2_firmware_loop_enabled": _pico2_firmware_loop_enabled,
		"g02_tolerance_in": snappedf(float(_world_options.get("g02_tolerance_in", 0.0)), 0.001),
		"provenance": "SYNTHETIC %s BROWSER CEM — disjoint train seeds (0-99), not physical hardware or competition qualification." % phys_desc,
	}


func export_policy_dict() -> Dictionary:
	if not has_policy():
		return {}
	var phys_hz := physics_hz_for_pico2(_pico2_firmware_loop_enabled)
	var phys_desc := physics_desc_for(phys_hz)
	var rounded_w: Array[float] = []
	for w in _best_weights:
		rounded_w.append(snappedf(float(w), 0.0001))
	var schema_str := MissionController.RL_POLICY_V2_SCHEMA if _arch == "mlp" else MissionController.RL_POLICY_SCHEMA
	var method_desc := (
		("cross-entropy method (CEM, %s, 18->%d->2 tanh MLP" % ["antithetic" if _antithetic else "standard", _hidden_dim])
		if _arch == "mlp"
		else ("cross-entropy method (CEM, %s, mirror-symmetric %d-active / 38-weight linear" % ["antithetic" if _antithetic else "standard", _active_dims.size()])
	)
	if _bidirectional:
		method_desc += ", CCW+CW bidir"
	if _noise_dr:
		method_desc += ", noise DR"
	method_desc += ")"
	var out := {
		"schema": schema_str,
		"policy_id": _policy_id,
		"preset_id": _preset_id,
		"label": "Browser CEM (%s, %s, %s, %d gen x %d pop%s, synthetic %s)" % [
			_cfg_snapshot.chassis_id if _cfg_snapshot != null else "robot",
			_obstacle_preset,
			_preset_id,
			_generations,
			_pop_size,
			(", MLP-%d" % _hidden_dim) if _arch == "mlp" else "",
			phys_desc,
		],
		"world_id": _world_id,
		"training_world_id": _world_id,
		"sensed_mode": _sensed_rl_enabled,
		"pico2_loop": _pico2_firmware_loop_enabled,
		"g02_tolerance_in": snappedf(float(_world_options.get("g02_tolerance_in", 0.0)), 0.001),
		"training_world_ids": _train_world_ids.duplicate(),
		"obstacle_preset": _obstacle_preset,
		"catalog_sha256": _catalog_sha256,
		"robot_config_sha256": _robot_config_sha256,
		"obs_len": OBS_LEN,
		"arch": _arch,
		"weight_count": rounded_w.size(),
		"active_weight_count": _active_dims.size(),
		"ego_symmetric": _ego_symmetric,
		"antithetic": _antithetic,
		"bidirectional": _bidirectional,
		"noise_dr": _noise_dr,
		"noise_profiles": _noise_profiles.duplicate(),
		"generations": _generations,
		"population": _pop_size,
		"master_seed": _master_seed,
		"train_seeds": _train_seeds.duplicate(),
		"eval_seeds": [100, 101, 102, 103, 104],
		"best_train_fitness": snappedf(_best_fitness, 0.1) if is_finite(_best_fitness) else 0.0,
		"best_train_score": snappedf(_best_score, 0.1),
		"training_curve": _history.duplicate(true),
		"weights": rounded_w,
		"provenance": {
			"kind": "synthetic_browser_20hz_cem",
			# Frozen schema id predating the 80/200 Hz solver; keep it stable for older exports.
			"project_framing": "AI-assisted digital simulation for personal hobby/learning project — not physically measured or competition-qualified hardware.",
			"sim_backend": "godot_browser_%dhz_substepped_fast_kinematics_surrogate" % phys_hz,
			"training_method": method_desc,
			"physics_hz": phys_hz,
			"control_hz": 20,
			"sim_to_real_disclaimer": "Trained in-browser on fast-kinematics/2.5D surrogate at %s over disjoint train seeds (0-99); verify in 120 Hz 3D Jolt and physical bench trials before hardware use." % phys_desc,
		},
	}
	if _arch == "mlp":
		out["hidden_dim"] = _hidden_dim
	return out


func export_policy_json() -> String:
	var d := export_policy_dict()
	if d.is_empty():
		return ""
	return JSON.stringify(d, "  ") + "\n"


func _init_prior_distribution() -> void:
	var total_w := _expected_weight_count()
	_mu.clear()
	_sigma.clear()
	_active_dims.clear()
	_mu.resize(total_w)
	_sigma.resize(total_w)
	for i in range(total_w):
		_mu[i] = 0.0
		_sigma[i] = 0.0

	if _arch == "mlp":
		var w1_len := _hidden_dim * OBS_LEN
		var b1_off := w1_len
		var w2_off := b1_off + _hidden_dim
		var b2_off := w2_off + 2 * _hidden_dim
		# Warm pure-pursuit prior in 18 -> H -> 2 tanh MLP
		_mu[0 * OBS_LEN + 6] = 0.60
		_mu[0 * OBS_LEN + 15] = 0.25
		_mu[0 * OBS_LEN + 17] = -0.25
		_mu[b1_off + 0] = 0.20
		_mu[w2_off + 0] = 1.60
		_mu[1 * OBS_LEN + 5] = -0.15
		_mu[1 * OBS_LEN + 7] = 0.70
		_mu[1 * OBS_LEN + 8] = 1.30
		_mu[w2_off + _hidden_dim + 1] = 1.80

		for h in range(_hidden_dim):
			var row := h * OBS_LEN
			for i in range(OBS_LEN):
				var w_idx := row + i
				if i in MLP_EGO_FEATURE_INDICES:
					_sigma[w_idx] = 0.35
					_active_dims.append(w_idx)
				elif not _ego_symmetric:
					_sigma[w_idx] = 0.08
					_active_dims.append(w_idx)
		for h in range(_hidden_dim):
			_sigma[b1_off + h] = 0.20
			_active_dims.append(b1_off + h)
		for k in range(2 * _hidden_dim):
			_sigma[w2_off + k] = 0.35
			_active_dims.append(w2_off + k)
		_sigma[b2_off] = 0.20
		_active_dims.append(b2_off)
		if not _ego_symmetric:
			_sigma[b2_off + 1] = 0.08
			_active_dims.append(b2_off + 1)
		return

	# Linear rl-policy/1 warm ego-centric pure-pursuit prior
	_mu[6] = 1.15      # lx -> v_cmd
	_mu[15] = 0.35     # nearest obs -> v_cmd
	_mu[17] = -0.35    # contact cooldown -> slow v_cmd
	_mu[OBS_LEN] = 0.30     # bias_v
	_mu[OBS_LEN + 1 + 5] = -0.20  # w damping -> w_cmd
	_mu[OBS_LEN + 1 + 7] = 1.35   # ly -> w_cmd
	_mu[OBS_LEN + 1 + 8] = 2.65   # ang -> w_cmd

	if _ego_symmetric:
		# Exact bilateral mirror-symmetric subspace (8 active dims, bias_w strictly 0.0):
		# Even ego features -> v_cmd only; odd ego features -> w_cmd only
		for fi in V_EVEN_EGO_INDICES:
			_sigma[fi] = 0.35
			_active_dims.append(fi)
		_sigma[OBS_LEN] = 0.30
		_active_dims.append(OBS_LEN)
		for fi in W_ODD_EGO_INDICES:
			var w_idx := OBS_LEN + 1 + fi
			_sigma[w_idx] = 0.45
			_active_dims.append(w_idx)
	else:
		for fi in EGO_FEATURE_INDICES:
			_sigma[fi] = 0.35
			_sigma[OBS_LEN + 1 + fi] = 0.45
			_active_dims.append(fi)
			_active_dims.append(OBS_LEN + 1 + fi)
		_sigma[OBS_LEN] = 0.30
		_sigma[2 * OBS_LEN + 1] = 0.08
		_active_dims.append(OBS_LEN)
		_active_dims.append(2 * OBS_LEN + 1)


func _sample_generation_population() -> void:
	var total_w := _expected_weight_count()
	_population.clear()
	_fitness_sum.clear()
	_score_sum.clear()
	_done_count.clear()
	for _c in range(_pop_size):
		_fitness_sum.append(0.0)
		_score_sum.append(0.0)
		_done_count.append(0)

	# Slot 0: Elitism slot (current best or prior mean on Gen 0)
	var base: Array[float] = _best_weights if (_best_weights.size() == total_w) else _mu
	var elite_cand: Array[float] = []
	elite_cand.resize(total_w)
	for i in range(total_w):
		elite_cand[i] = base[i]
	_population.append(elite_cand)

	var next_idx := 1
	if _cur_gen > 0 and _pop_size >= 4:
		# Slot 1: Evaluate updated distribution mean directly
		var mean_cand: Array[float] = []
		mean_cand.resize(total_w)
		for i in range(total_w):
			mean_cand[i] = _mu[i]
		_population.append(mean_cand)
		next_idx = 2

	if _antithetic:
		while next_idx + 1 < _pop_size:
			var plus_w: Array[float] = []
			var minus_w: Array[float] = []
			plus_w.resize(total_w)
			minus_w.resize(total_w)
			for i in range(total_w):
				plus_w[i] = _mu[i]
				minus_w[i] = _mu[i]
			for dim in _active_dims:
				var sd := _sigma[dim]
				var eps := _rng.randfn(0.0, sd) if sd > 0.0 else 0.0
				plus_w[dim] = clampf(_mu[dim] + eps, -6.0, 6.0)
				minus_w[dim] = clampf(_mu[dim] - eps, -6.0, 6.0)
			_population.append(plus_w)
			_population.append(minus_w)
			next_idx += 2
		if next_idx < _pop_size:
			var tail_w: Array[float] = []
			tail_w.resize(total_w)
			for i in range(total_w):
				tail_w[i] = _mu[i]
			for dim in _active_dims:
				var sd := _sigma[dim]
				var eps := _rng.randfn(0.0, sd) if sd > 0.0 else 0.0
				tail_w[dim] = clampf(_mu[dim] + eps, -6.0, 6.0)
			_population.append(tail_w)
	else:
		for _c in range(next_idx, _pop_size):
			var w: Array[float] = []
			w.resize(total_w)
			for i in range(total_w):
				w[i] = _mu[i]
			for dim in _active_dims:
				var sd := _sigma[dim]
				var eps := _rng.randfn(0.0, sd) if sd > 0.0 else 0.0
				w[dim] = clampf(_mu[dim] + eps, -6.0, 6.0)
			_population.append(w)


func _prepare_current_episode() -> void:
	if _cur_gen >= _generations:
		_active = false
		_finished = true
		_worker_mc = null
		_eval_world_cache.clear()
		return
	var eval_item: Dictionary = _eval_schedule[_cur_eval_idx] if _cur_eval_idx < _eval_schedule.size() else {"world_id": _world_id, "seed": _train_seeds[0], "noise_profile": "nominal"}
	var cur_world_id := str(eval_item.get("world_id", _world_id))
	var cur_seed := int(eval_item.get("seed", 0))
	var cur_noise_id := str(eval_item.get("noise_profile", "nominal"))
	var cache_key := "%s:%d" % [cur_world_id, cur_seed]
	var w: RulesetWorld = null
	var lay: ArenaLayoutModel = null
	if _eval_world_cache.has(cache_key):
		var cached: Dictionary = _eval_world_cache[cache_key] as Dictionary
		w = cached["world"] as RulesetWorld
		lay = cached["layout"] as ArenaLayoutModel
	else:
		w = RulesetWorld.build(
			_catalog,
			cur_world_id,
			_divider_variant,
			_wall_thickness_in,
			cur_seed,
			_obstacle_preset,
			_world_options
		)
		lay = ArenaLayoutModel.from_world(w)
		_eval_world_cache[cache_key] = {"world": w, "layout": lay}
	if _worker_mc == null:
		_worker_mc = MissionController.new()
	var mc := _worker_mc
	var cand_w: Array[float] = _population[_cur_cand]
	mc._custom_policy_weights = cand_w.duplicate()
	mc._custom_policy_arch = _arch
	mc._custom_policy_hidden_dim = _hidden_dim if _arch == "mlp" else 0
	mc._custom_policy_meta = {
		"policy_id": _policy_id,
		"schema": MissionController.RL_POLICY_V2_SCHEMA if _arch == "mlp" else MissionController.RL_POLICY_SCHEMA,
		"arch": _arch,
		"hidden_dim": _hidden_dim if _arch == "mlp" else 0,
	}
	var reset_opts := {
		"controller_mode": "custom_rl_policy",
		"physical_exchange": _physical_exchange,
		"contact_aware_lanes": true,
		"pit_align_entry": true,
		"sensor_noise": cur_noise_id != "nominal",
		"sensor_seed": cur_seed,
		"catalog": _catalog,
		"sensed_rl_enabled": _sensed_rl_enabled,
		"pico2_firmware_loop_enabled": _pico2_firmware_loop_enabled,
		"start_trigger_mode": _start_trigger_mode,
		"fast_eval_mode": true,
	}
	if cur_noise_id != "nominal" or not _noise_overrides.is_empty():
		reset_opts["hardware_noise"] = HardwareNoiseProfile.sample_realization(cur_noise_id, cur_seed, _noise_overrides)
	mc.reset(w, _cfg_snapshot, lay, reset_opts)
	_worker_t = 0.0
	_worker_ticks = 0


func _finish_current_episode(last_out: Dictionary) -> void:
	var sc: Dictionary = last_out.get("score_breakdown", {})
	var pts := float(sc.get("total_pts", 0))
	var is_done := str(last_out.get("phase", "")) == "DONE"
	var done_bonus := 80.0 if is_done else 0.0
	var speed_bonus := maxf(0.0, 120.0 - _worker_t) * 0.5 if is_done else 0.0
	var odo_bonus := minf(20.0, float(last_out.get("odometry_m", 0.0)))
	var lv_penalty := 35.0 * float(int(sc.get("line_violations", 0)))
	var fit := pts + done_bonus + speed_bonus + odo_bonus - lv_penalty

	_fitness_sum[_cur_cand] += fit
	_score_sum[_cur_cand] += pts
	if is_done:
		_done_count[_cur_cand] += 1

	_cur_eval_idx += 1
	if _cur_eval_idx >= maxi(1, _eval_schedule.size()):
		_cur_eval_idx = 0
		_cur_cand += 1
		if _cur_cand >= _pop_size:
			_finalize_generation()
			_cur_cand = 0
			_cur_gen += 1
			if _cur_gen >= _generations:
				_active = false
				_finished = true
				_worker_mc = null
				_eval_world_cache.clear()
				return
			_sample_generation_population()
	_prepare_current_episode()


func _finalize_generation() -> void:
	var n_evals := float(maxi(1, _eval_schedule.size()))
	var ranked: Array[Dictionary] = []
	for c in range(_pop_size):
		ranked.append({
			"idx": c,
			"fit": _fitness_sum[c] / n_evals,
			"score": _score_sum[c] / n_evals,
			"done_rate": float(_done_count[c]) / n_evals,
		})
	ranked.sort_custom(func(a: Dictionary, b: Dictionary) -> bool: return float(a["fit"]) > float(b["fit"]))

	var top0: Dictionary = ranked[0]
	var gen_best_fit := float(top0["fit"])
	var gen_best_score := float(top0["score"])
	var gen_best_done := float(top0["done_rate"])
	var top_idx := int(top0["idx"])
	if gen_best_fit > _best_fitness:
		_best_fitness = gen_best_fit
		_best_score = gen_best_score
		_best_done_rate = gen_best_done
		_best_weights = (_population[top_idx] as Array[float]).duplicate()

	var elite_k := maxi(2, int(floor(float(_pop_size) / 3.0)))
	elite_k = mini(elite_k, ranked.size())
	var elite_fit_sum := 0.0
	for k in range(elite_k):
		elite_fit_sum += float(ranked[k]["fit"])
	var mean_elite_fit := elite_fit_sum / float(elite_k)

	# Update CEM distribution on active subspace dimensions only
	for dim in _active_dims:
		var mean_d := 0.0
		for k in range(elite_k):
			var w_arr: Array[float] = _population[int(ranked[k]["idx"])]
			mean_d += w_arr[dim]
		mean_d /= float(elite_k)
		var var_d := 0.0
		for k in range(elite_k):
			var w_arr: Array[float] = _population[int(ranked[k]["idx"])]
			var diff := w_arr[dim] - mean_d
			var_d += diff * diff
		var std_d := sqrt(var_d / float(elite_k))
		_mu[dim] = clampf(0.70 * mean_d + 0.30 * _mu[dim], -6.0, 6.0)
		_sigma[dim] = clampf(0.70 * (std_d + 0.03) + 0.30 * _sigma[dim], 0.03, 0.55)

	_history.append({
		"generation": _cur_gen,
		"best_fitness": snappedf(gen_best_fit, 0.1),
		"mean_elite_fitness": snappedf(mean_elite_fit, 0.1),
		"best_score": snappedf(gen_best_score, 0.1),
		"best_done_rate": snappedf(gen_best_done, 0.01),
	})
