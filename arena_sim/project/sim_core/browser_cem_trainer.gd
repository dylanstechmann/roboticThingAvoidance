class_name BrowserCemTrainer
extends RefCounted

## Non-blocking pure-GDScript Cross-Entropy Method (CEM) RL policy trainer
## running on the 20 Hz fast-kinematics surrogate inside the browser/native app.
##
## Strictly enforces disjoint training seeds (0..99; default [0, 1]) separated
## from the held-out evaluation split (100..119) and emits standard rl-policy/1
## JSON with honest synthetic/unmeasured hobby-project provenance.

const OBS_LEN := MissionController.OBS_LEN
const WEIGHT_COUNT := MissionController.POLICY_WEIGHT_COUNT
const STEP_DT_S := 0.05
const MAX_EPISODE_TICKS := 2200
const MAX_GENERATIONS := 20
const MAX_POPULATION := 24
const MAX_TRAIN_SEEDS := 4

const PRESETS: Array[Dictionary] = [
	{
		"id": "quick_demo",
		"label": "Quick Demo (4 Gen x 8 · Seeds 0-1)",
		"short_label": "Quick 0-1",
		"generations": 4,
		"pop_size": 8,
		"train_seeds": [0, 1],
	},
	{
		"id": "multi_seed_gen",
		"label": "Multi-Seed Gen (5 Gen x 10 · Seeds 0-3)",
		"short_label": "Multi 0-3",
		"generations": 5,
		"pop_size": 10,
		"train_seeds": [0, 1, 2, 3],
	},
	{
		"id": "deep_generalize",
		"label": "Deep Search (8 Gen x 12 · Seeds 0-3)",
		"short_label": "Deep 0-3",
		"generations": 8,
		"pop_size": 12,
		"train_seeds": [0, 1, 2, 3],
	},
]

# Ego-centric feature indices (rotation/world-coordinate invariant for CCW+CW transfer):
# 4:v, 5:w, 6:lx, 7:ly, 8:ang, 9:rem, 15:obs, 16:spd, 17:cd
const EGO_FEATURE_INDICES: Array[int] = [4, 5, 6, 7, 8, 9, 15, 16, 17]

var _active: bool = false
var _finished: bool = false
var _cancelled: bool = false
var _catalog: ArenaCatalog = null
var _cfg_snapshot: RobotConfig = null
var _world_id: String = "world-ccw-line-sq-adv-align"
var _divider_variant: String = "cad_1x1"
var _wall_thickness_in: float = 1.0
var _obstacle_preset: String = "single_plush"
var _physical_exchange: bool = true
var _robot_config_sha256: String = ""
var _catalog_sha256: String = ""

var _generations: int = 4
var _pop_size: int = 8
var _train_seeds: Array[int] = [0, 1]
var _master_seed: int = 42
var _rng: RandomNumberGenerator = RandomNumberGenerator.new()

var _mu: Array[float] = []
var _sigma: Array[float] = []
var _population: Array = []
var _fitness_sum: Array[float] = []
var _score_sum: Array[float] = []
var _done_count: Array[int] = []

var _cur_gen: int = 0
var _cur_cand: int = 0
var _cur_seed_idx: int = 0
var _worker_mc: MissionController = null
var _worker_t: float = 0.0
var _worker_ticks: int = 0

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


func is_active() -> bool:
	return _active


func has_policy() -> bool:
	return _best_weights.size() == WEIGHT_COUNT


func cancel() -> void:
	_active = false
	_cancelled = true
	_worker_mc = null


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

	_preset_id = str(preset_def.get("id", "custom")) if not preset_def.is_empty() else "custom"
	_preset_label = str(preset_def.get("label", "Custom (%d Gen x %d · %d seeds)" % [gens, pop, parsed_seeds.size()])) if not preset_def.is_empty() else ("Custom (%d Gen x %d · %d seeds)" % [gens, pop, parsed_seeds.size()])

	_catalog = catalog
	_cfg_snapshot = cfg.clone()
	_world_id = world.world_id
	_divider_variant = world.divider_variant
	_wall_thickness_in = world.wall_thickness_in
	_obstacle_preset = world.obstacle_preset
	_physical_exchange = bool(options.get("physical_exchange", true))
	_robot_config_sha256 = str(options.get("robot_config_sha256", ""))
	_catalog_sha256 = catalog.get_catalog_sha256()

	_generations = gens
	_pop_size = pop
	_train_seeds = parsed_seeds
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
	_policy_id = "browser_cem_%s_%s_s%d_g%d" % [_cfg_snapshot.chassis_id, ptag, _master_seed, _generations]

	_cur_gen = 0
	_cur_cand = 0
	_cur_seed_idx = 0
	_finished = false
	_cancelled = false
	_active = true
	_sample_generation_population()
	_prepare_current_episode()
	return {"ok": true, "state": get_state()}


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
			"flag_up": _worker_t >= 0.60,
		}, STEP_DT_S)
		var ph := str(out.get("phase", ""))
		if ph in ["DONE", "STOPPED"] or _worker_ticks >= MAX_EPISODE_TICKS:
			_finish_current_episode(out)
			changed = true
	return {"changed": changed, "state": get_state()}


func get_state() -> Dictionary:
	var total_evals := _generations * _pop_size * _train_seeds.size()
	var completed_evals := 0
	if _finished:
		completed_evals = total_evals
	elif _active or _cancelled:
		completed_evals = (
			_cur_gen * _pop_size * _train_seeds.size()
			+ _cur_cand * _train_seeds.size()
			+ _cur_seed_idx
		)
	var prog := clampf(float(completed_evals) / float(maxi(1, total_evals)), 0.0, 1.0)
	return {
		"active": _active,
		"finished": _finished,
		"cancelled": _cancelled,
		"has_policy": has_policy(),
		"policy_id": _policy_id,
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
		"provenance": "SYNTHETIC 20 Hz BROWSER CEM — disjoint train seeds (0-99), not physical hardware or competition qualification.",
	}


func export_policy_dict() -> Dictionary:
	if not has_policy():
		return {}
	var rounded_w: Array[float] = []
	for w in _best_weights:
		rounded_w.append(snappedf(float(w), 0.0001))
	return {
		"schema": MissionController.RL_POLICY_SCHEMA,
		"policy_id": _policy_id,
		"preset_id": _preset_id,
		"label": "Browser CEM (%s, %s, %s, %d gen x %d pop, synthetic 20 Hz)" % [
			_cfg_snapshot.chassis_id if _cfg_snapshot != null else "robot",
			_obstacle_preset,
			_preset_id,
			_generations,
			_pop_size,
		],
		"world_id": _world_id,
		"training_world_id": _world_id,
		"obstacle_preset": _obstacle_preset,
		"catalog_sha256": _catalog_sha256,
		"robot_config_sha256": _robot_config_sha256,
		"obs_len": OBS_LEN,
		"ego_symmetric": true,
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
			"project_framing": "AI-assisted digital simulation for personal hobby/learning project — not physically measured or competition-qualified hardware.",
			"sim_backend": "godot_browser_20hz_fast_kinematics_surrogate",
			"training_method": "cross-entropy method (CEM, ego-symmetric 38-weight linear)",
			"sim_to_real_disclaimer": "Trained in-browser on 20 Hz fast-kinematics surrogate over disjoint train seeds (0-99); verify in 120 Hz 3D Jolt and physical bench trials before hardware use.",
		},
	}


func export_policy_json() -> String:
	var d := export_policy_dict()
	if d.is_empty():
		return ""
	return JSON.stringify(d, "  ") + "\n"


func _init_prior_distribution() -> void:
	_mu.clear()
	_sigma.clear()
	_mu.resize(WEIGHT_COUNT)
	_sigma.resize(WEIGHT_COUNT)
	for i in range(WEIGHT_COUNT):
		_mu[i] = 0.0
		_sigma[i] = 0.0
	# Warm ego-centric pure-pursuit prior so even 3-4 browser generations learn smooth lap policies
	_mu[6] = 1.15      # lx -> v_cmd
	_mu[15] = 0.35     # nearest obs -> v_cmd
	_mu[17] = -0.35    # contact cooldown -> slow v_cmd
	_mu[18] = 0.30     # bias_v
	_mu[OBS_LEN + 1 + 5] = -0.20  # w damping -> w_cmd
	_mu[OBS_LEN + 1 + 7] = 1.35   # ly -> w_cmd
	_mu[OBS_LEN + 1 + 8] = 2.65   # ang -> w_cmd

	for fi in EGO_FEATURE_INDICES:
		_sigma[fi] = 0.35
		_sigma[OBS_LEN + 1 + fi] = 0.45
	_sigma[OBS_LEN] = 0.30          # bias_v
	_sigma[2 * OBS_LEN + 1] = 0.08  # small bias_w exploration


func _sample_generation_population() -> void:
	_population.clear()
	_fitness_sum.clear()
	_score_sum.clear()
	_done_count.clear()
	for c in range(_pop_size):
		var w: Array[float] = []
		w.resize(WEIGHT_COUNT)
		if c == 0:
			# Elitism slot: directly evaluate current best (or prior mean on Gen 0)
			var base: Array[float] = _best_weights if (_best_weights.size() == WEIGHT_COUNT) else _mu
			for i in range(WEIGHT_COUNT):
				w[i] = base[i]
		elif c == 1 and _cur_gen > 0:
			# Evaluate updated distribution mean directly
			for i in range(WEIGHT_COUNT):
				w[i] = _mu[i]
		else:
			for i in range(WEIGHT_COUNT):
				var sd := _sigma[i]
				w[i] = clampf(_mu[i] + (_rng.randfn(0.0, sd) if sd > 0.0 else 0.0), -6.0, 6.0)
		_population.append(w)
		_fitness_sum.append(0.0)
		_score_sum.append(0.0)
		_done_count.append(0)


func _prepare_current_episode() -> void:
	if _cur_gen >= _generations:
		_active = false
		_finished = true
		_worker_mc = null
		return
	var cur_seed := _train_seeds[_cur_seed_idx]
	var w := RulesetWorld.build(
		_catalog,
		_world_id,
		_divider_variant,
		_wall_thickness_in,
		cur_seed,
		_obstacle_preset
	)
	var lay := ArenaLayoutModel.from_world(w)
	var mc := MissionController.new()
	var cand_w: Array[float] = _population[_cur_cand]
	mc._custom_policy_weights = cand_w.duplicate()
	mc._custom_policy_arch = "linear"
	mc._custom_policy_hidden_dim = 0
	mc._custom_policy_meta = {"policy_id": _policy_id}
	mc.reset(w, _cfg_snapshot, lay, {
		"controller_mode": "custom_rl_policy",
		"physical_exchange": _physical_exchange,
		"contact_aware_lanes": true,
		"pit_align_entry": true,
		"sensor_noise": false,
		"sensor_seed": cur_seed,
		"catalog": _catalog,
	})
	_worker_mc = mc
	_worker_t = 0.0
	_worker_ticks = 0


func _finish_current_episode(last_out: Dictionary) -> void:
	var sc: Dictionary = last_out.get("score_breakdown", {})
	var pts := float(sc.get("total_pts", 0))
	var is_done := str(last_out.get("phase", "")) == "DONE"
	var done_bonus := 80.0 if is_done else 0.0
	var speed_bonus := maxf(0.0, 120.0 - _worker_t) * 0.5 if is_done else 0.0
	var odo_bonus := minf(20.0, float(last_out.get("odometry_m", 0.0)))
	var fit := pts + done_bonus + speed_bonus + odo_bonus

	_fitness_sum[_cur_cand] += fit
	_score_sum[_cur_cand] += pts
	if is_done:
		_done_count[_cur_cand] += 1
	_worker_mc = null

	_cur_seed_idx += 1
	if _cur_seed_idx >= _train_seeds.size():
		_cur_seed_idx = 0
		_cur_cand += 1
		if _cur_cand >= _pop_size:
			_finalize_generation()
			_cur_cand = 0
			_cur_gen += 1
			if _cur_gen >= _generations:
				_active = false
				_finished = true
				return
			_sample_generation_population()
	_prepare_current_episode()


func _finalize_generation() -> void:
	var n_seeds := float(maxi(1, _train_seeds.size()))
	var ranked: Array[Dictionary] = []
	for c in range(_pop_size):
		ranked.append({
			"idx": c,
			"fit": _fitness_sum[c] / n_seeds,
			"score": _score_sum[c] / n_seeds,
			"done_rate": float(_done_count[c]) / n_seeds,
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

	# Update CEM distribution on active ego dimensions only
	var active_dims: Array[int] = []
	for fi in EGO_FEATURE_INDICES:
		active_dims.append(fi)
		active_dims.append(OBS_LEN + 1 + fi)
	active_dims.append(OBS_LEN)
	active_dims.append(2 * OBS_LEN + 1)

	for dim in active_dims:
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
