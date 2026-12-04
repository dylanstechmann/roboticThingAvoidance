class_name ArenaCatalog
extends RefCounted

const DEFAULT_PATH := "res://data/arena-catalog.json"
const EXPECTED_SCHEMA := "arena-sim/catalog/1"
const EXPECTED_POLICY_WEIGHTS := 38
const REQUIRED_DICT_KEYS: Array[String] = [
	"provenance",
	"source_hashes",
	"field",
	"worlds",
	"obstacles",
	"sensors",
	"scoring",
	"motor_published",
	"policies",
]

var _valid: bool = false
var _error: String = ""
var _sha256: String = ""
var _data: Dictionary = {}


static func load_default() -> ArenaCatalog:
	return load_from_path(DEFAULT_PATH)


static func load_from_path(path: String) -> ArenaCatalog:
	var result := try_load_from_path(path)
	if bool(result.get("ok", false)):
		return result.get("catalog", null) as ArenaCatalog
	return null


static func try_load_from_path(path: String) -> Dictionary:
	if path.strip_edges().is_empty():
		return _err("Catalog path cannot be empty")
	if not FileAccess.file_exists(path):
		return _err("Catalog file not found: %s" % path)

	var raw_bytes := FileAccess.get_file_as_bytes(path)
	var open_err := FileAccess.get_open_error()
	if open_err != OK or raw_bytes.is_empty():
		return _err("Failed to read catalog bytes from %s (err=%d)" % [path, open_err])

	var ctx := HashingContext.new()
	ctx.start(HashingContext.HASH_SHA256)
	ctx.update(raw_bytes)
	var sha256 := ctx.finish().hex_encode()

	var text := raw_bytes.get_string_from_utf8()
	var json := JSON.new()
	var parse_err := json.parse(text)
	if parse_err != OK:
		return _err("Invalid catalog JSON at line %d: %s" % [json.get_error_line(), json.get_error_message()])

	if not (json.data is Dictionary):
		return _err("Catalog JSON root must be an object")

	var root: Dictionary = json.data
	var validation_err := _validate_root(root)
	if not validation_err.is_empty():
		return _err(validation_err)

	var catalog := ArenaCatalog.new()
	catalog._valid = true
	catalog._error = ""
	catalog._sha256 = sha256
	catalog._data = root.duplicate(true)
	return {"ok": true, "catalog": catalog, "error": ""}


static func _err(message: String) -> Dictionary:
	return {"ok": false, "catalog": null, "error": message}


static func _validate_root(root: Dictionary) -> String:
	var schema_val := str(root.get("schema", ""))
	if schema_val != EXPECTED_SCHEMA:
		return "Unexpected catalog schema '%s' (expected '%s')" % [schema_val, EXPECTED_SCHEMA]

	for key in REQUIRED_DICT_KEYS:
		if not root.has(key) or not (root.get(key) is Dictionary):
			return "Catalog missing or non-object key '%s'" % key

	var worlds: Dictionary = root.get("worlds", {})
	if worlds.is_empty():
		return "Catalog 'worlds' dictionary is empty"
	for world_id in worlds.keys():
		if not (worlds[world_id] is Dictionary):
			return "World '%s' entry must be a Dictionary" % str(world_id)

	var scoring: Dictionary = root.get("scoring", {})
	for num_key in ["bonus_s", "auto_stop_s", "hard_cap_s", "exchange_s"]:
		if not scoring.has(num_key):
			return "Catalog 'scoring' missing '%s'" % num_key
		var v: Variant = scoring[num_key]
		if not _is_finite_number(v):
			return "Catalog 'scoring.%s' must be a finite number" % num_key

	var policies: Dictionary = root.get("policies", {})
	for policy_id in policies.keys():
		var p_val: Variant = policies[policy_id]
		if not (p_val is Dictionary):
			return "Policy '%s' must be a Dictionary" % str(policy_id)
		var p_dict: Dictionary = p_val
		var weights_val: Variant = p_dict.get("weights", null)
		if not (weights_val is Array):
			return "Policy '%s' missing weights array" % str(policy_id)
		var weights: Array = weights_val
		if weights.size() != EXPECTED_POLICY_WEIGHTS:
			return "Policy '%s' must have %d weights (got %d)" % [str(policy_id), EXPECTED_POLICY_WEIGHTS, weights.size()]
		for idx in range(weights.size()):
			if not _is_finite_number(weights[idx]):
				return "Policy '%s' has non-finite weight at index %d" % [str(policy_id), idx]

	return ""


static func _is_finite_number(val: Variant) -> bool:
	var t := typeof(val)
	if t != TYPE_FLOAT and t != TYPE_INT:
		return false
	return is_finite(float(val))


func is_valid() -> bool:
	return _valid


func get_error() -> String:
	return _error


func get_schema() -> String:
	return str(_data.get("schema", "")) if _valid else ""


func get_provenance() -> Dictionary:
	return (_data.get("provenance", {}) as Dictionary).duplicate(true) if _valid else {}


func get_source_hashes() -> Dictionary:
	return (_data.get("source_hashes", {}) as Dictionary).duplicate(true) if _valid else {}


func get_field() -> Dictionary:
	return (_data.get("field", {}) as Dictionary).duplicate(true) if _valid else {}


func get_world(world_id: String) -> Dictionary:
	if not _valid:
		return {}
	var worlds: Dictionary = _data.get("worlds", {})
	if not worlds.has(world_id):
		return {}
	return (worlds[world_id] as Dictionary).duplicate(true)


func has_world(world_id: String) -> bool:
	if not _valid:
		return false
	var worlds: Dictionary = _data.get("worlds", {})
	return worlds.has(world_id)


func list_world_ids() -> Array[String]:
	var out: Array[String] = []
	if not _valid:
		return out
	var worlds: Dictionary = _data.get("worlds", {})
	for key in worlds.keys():
		out.append(str(key))
	out.sort()
	return out


func get_default_world_id() -> String:
	if not _valid:
		return ""
	var prov: Dictionary = _data.get("provenance", {})
	return str(prov.get("default_world", ""))


func get_obstacles() -> Dictionary:
	return (_data.get("obstacles", {}) as Dictionary).duplicate(true) if _valid else {}


func get_sensors() -> Dictionary:
	return (_data.get("sensors", {}) as Dictionary).duplicate(true) if _valid else {}


func get_scoring() -> Dictionary:
	return (_data.get("scoring", {}) as Dictionary).duplicate(true) if _valid else {}


func get_motor_published() -> Dictionary:
	return (_data.get("motor_published", {}) as Dictionary).duplicate(true) if _valid else {}


func get_policy(policy_id: String) -> Dictionary:
	if not _valid:
		return {}
	var policies: Dictionary = _data.get("policies", {})
	if not policies.has(policy_id):
		return {}
	return (policies[policy_id] as Dictionary).duplicate(true)


func list_policy_ids() -> Array[String]:
	var out: Array[String] = []
	if not _valid:
		return out
	var policies: Dictionary = _data.get("policies", {})
	for key in policies.keys():
		out.append(str(key))
	out.sort()
	return out


func get_catalog_sha256() -> String:
	return _sha256 if _valid else ""
