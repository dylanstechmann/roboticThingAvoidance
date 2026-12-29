class_name SimImportGuards
extends RefCounted

## Dependency-free leaf constants and string-sanitization helpers shared across
## sim_core importers, runtime facades, and HUD presentation helpers.

const MAX_IMPORT_BYTES := 10 * 1024 * 1024
const MAX_ECHO_TOKEN_LEN := 64


static func sanitize_text(raw: String, max_len: int = MAX_ECHO_TOKEN_LEN, ellipsis: bool = false) -> String:
	if max_len <= 0 or raw.is_empty():
		return ""
	var n := raw.length()
	var start_i := 0
	while start_i < n:
		var cp0 := raw.unicode_at(start_i)
		if cp0 <= 32 or cp0 == 127:
			start_i += 1
		else:
			break
	if start_i >= n:
		return ""
	var end_i := n
	while end_i > start_i:
		var cp1 := raw.unicode_at(end_i - 1)
		if cp1 <= 32 or cp1 == 127:
			end_i -= 1
		else:
			break
	var trimmed_len := end_i - start_i
	var truncated := ellipsis and (trimmed_len > max_len)
	if truncated and max_len < 3:
		return ".".repeat(max_len)
	var take_len := (max_len - 3) if truncated else mini(trimmed_len, max_len)
	var parts := PackedStringArray()
	for i in range(start_i, start_i + take_len):
		var cp := raw.unicode_at(i)
		if cp < 32 or cp == 127:
			parts.append(" ")
		else:
			parts.append(raw[i])
	if truncated:
		return "".join(parts) + "..."
	return "".join(parts).strip_edges()


static func sanitize_echo_token(raw: String, max_len: int = MAX_ECHO_TOKEN_LEN) -> String:
	return sanitize_text(raw, max_len, false)
