class_name RlInspectorPanel
extends Control

## Pure Control._draw() 2D live RL Policy Observation & Action Inspector.
## Visualizes the 18 normalized inputs fed to RL policies, highlights the top-3
## linear weight contributions when active, and renders live (v_cmd, w_cmd) gauges.
## Zero child nodes, zero extra viewports, MOUSE_FILTER_IGNORE.

const COL_BG := Color(0.043, 0.067, 0.102, 0.96)
const COL_PANEL := Color(0.068, 0.098, 0.145, 0.94)
const COL_BORDER := Color(0.16, 0.23, 0.32, 0.92)
const COL_TEXT := Color(0.90, 0.94, 0.98, 0.96)
const COL_MUTED := Color(0.58, 0.67, 0.78, 0.90)
const COL_CYAN := Color(0.133, 0.827, 0.933, 1.0)
const COL_EMERALD := Color(0.063, 0.725, 0.506, 1.0)
const COL_AMBER := Color(0.961, 0.620, 0.043, 1.0)
const COL_VIOLET := Color(0.655, 0.545, 0.980, 1.0)
const COL_ZERO := Color(0.32, 0.40, 0.50, 0.85)

var _info: Dictionary = {}


func _init() -> void:
	name = "RlInspectorPanel"
	custom_minimum_size = Vector2(220.0, 160.0)
	size_flags_horizontal = Control.SIZE_EXPAND_FILL
	mouse_filter = Control.MOUSE_FILTER_IGNORE


func update_inspection(info: Dictionary) -> void:
	_info = info.duplicate(true)
	queue_redraw()


func get_inspection() -> Dictionary:
	return _info.duplicate(true)


func _draw() -> void:
	var w := size.x
	var h := size.y
	if w < 120.0 or h < 96.0:
		return

	var is_rl := bool(_info.get("is_rl_active", false))
	draw_rect(Rect2(Vector2.ZERO, size), COL_BG, true)
	draw_rect(Rect2(Vector2.ZERO, size), COL_CYAN if is_rl else COL_BORDER, false, 1.2)

	var font := ThemeDB.fallback_font
	var hdr_h := 20.0
	draw_rect(Rect2(Vector2(1.0, 1.0), Vector2(w - 2.0, hdr_h)), COL_PANEL, true)
	draw_line(Vector2(1.0, hdr_h + 1.0), Vector2(w - 1.0, hdr_h + 1.0), COL_BORDER, 1.0)

	var pid := str(_info.get("policy_id", ""))
	var arch := str(_info.get("arch", "none"))
	var hdim := int(_info.get("hidden_dim", 0))
	var mode_str := str(_info.get("controller_mode", "classical"))

	var hdr_left := pid if (is_rl and not pid.is_empty()) else ("OBS PREVIEW (%s)" % mode_str)
	var badge_txt := "NON-RL"
	var badge_col := COL_MUTED
	if is_rl:
		if arch == "mlp":
			badge_txt = "MLP H=%d" % hdim
			badge_col = COL_VIOLET
		else:
			badge_txt = "LINEAR 38w"
			badge_col = COL_EMERALD

	if font != null:
		var badge_tw := font.get_string_size(badge_txt, HORIZONTAL_ALIGNMENT_LEFT, -1, 9).x
		var bw := maxf(64.0, badge_tw + 10.0)
		var brect := Rect2(Vector2(w - bw - 5.0, 3.0), Vector2(bw, 14.0))
		var max_hdr_w := maxf(24.0, brect.position.x - 12.0)
		var hdr_disp := _ellipsize_to_width(font, hdr_left, 10, max_hdr_w)
		draw_string(font, Vector2(6.0, 14.0), hdr_disp, HORIZONTAL_ALIGNMENT_LEFT, max_hdr_w, 10, COL_TEXT)
		draw_rect(brect, Color(badge_col.r, badge_col.g, badge_col.b, 0.20), true)
		draw_rect(brect, badge_col, false, 1.0)
		draw_string(font, Vector2(brect.position.x + 4.0, 13.5), badge_txt, HORIZONTAL_ALIGNMENT_LEFT, bw - 6.0, 9, badge_col)

	var body_top := hdr_h + 5.0
	var body_h := maxf(54.0, h - body_top - 5.0)
	var left_w := maxf(116.0, (w - 14.0) * 0.62)
	var left_rect := Rect2(Vector2(5.0, body_top), Vector2(left_w, body_h))
	var right_x := left_rect.end.x + 5.0
	var right_rect := Rect2(Vector2(right_x, body_top), Vector2(maxf(62.0, w - right_x - 5.0), body_h))

	draw_rect(left_rect, COL_PANEL, true)
	draw_rect(left_rect, COL_BORDER, false, 1.0)
	draw_rect(right_rect, COL_PANEL, true)
	draw_rect(right_rect, COL_BORDER, false, 1.0)

	# Build top-feature highlight lookup
	var top_set := {}
	for entry in (_info.get("top_v_contrib", []) as Array):
		if entry is Dictionary:
			top_set[int((entry as Dictionary).get("idx", -1))] = COL_CYAN
	for entry in (_info.get("top_w_contrib", []) as Array):
		if entry is Dictionary:
			var idx_w := int((entry as Dictionary).get("idx", -1))
			if not top_set.has(idx_w):
				top_set[idx_w] = COL_AMBER

	var labels: Array = _info.get("labels", []) as Array
	var obs: Array = _info.get("obs", []) as Array
	var n_feat := mini(18, mini(labels.size(), obs.size()))
	if n_feat == 0:
		n_feat = 18

	# Left pane: 2 columns x 9 rows of signed normalized observation bars
	var cols := 2
	var rows := 9
	var col_w := (left_rect.size.x - 10.0) / float(cols)
	var row_h := (left_rect.size.y - 8.0) / float(rows)
	for i in range(n_feat):
		var ci := i / rows
		var ri := i % rows
		var x0 := left_rect.position.x + 4.0 + float(ci) * (col_w + 2.0)
		var y0 := left_rect.position.y + 4.0 + float(ri) * row_h
		var lbl := str(labels[i]) if i < labels.size() else ("f%d" % i)
		var val := clampf(float(obs[i]), -1.5, 1.5) if i < obs.size() else 0.0
		var hi_col: Color = top_set.get(i, COL_MUTED)
		if font != null:
			draw_string(font, Vector2(x0, y0 + row_h - 3.0), lbl, HORIZONTAL_ALIGNMENT_LEFT, 24.0, 9, hi_col if top_set.has(i) else COL_MUTED)
		var bx := x0 + 25.0
		var bw_bar := maxf(14.0, col_w - 28.0)
		var bh := maxf(4.0, row_h - 4.0)
		var by := y0 + 2.0
		draw_rect(Rect2(Vector2(bx, by), Vector2(bw_bar, bh)), Color(0.03, 0.05, 0.08, 0.92), true)
		var mid_x := bx + bw_bar * 0.5
		draw_line(Vector2(mid_x, by), Vector2(mid_x, by + bh), COL_ZERO, 1.0)
		var frac := clampf(val, -1.0, 1.0) * 0.5
		var bar_col: Color = top_set[i] if top_set.has(i) else (COL_EMERALD if val >= 0.0 else COL_VIOLET)
		if absf(frac) > 0.01:
			var rx0 := mid_x if frac >= 0.0 else (mid_x + bw_bar * frac)
			draw_rect(Rect2(Vector2(rx0, by + 1.0), Vector2(absf(frac) * bw_bar, maxf(2.0, bh - 2.0))), bar_col, true)

	# Right pane: Live (v_cmd, w_cmd) bipolar gauges + top feature attribution
	var v_cmd := clampf(float(_info.get("v_cmd", 0.0)), -1.0, 1.0)
	var w_cmd := clampf(float(_info.get("w_cmd", 0.0)), -1.0, 1.0)
	var gauge_frac := 0.22 if (is_rl and arch == "mlp") else 0.28
	_draw_bipolar_gauge(right_rect, 0, "v_cmd", "%+.2f" % v_cmd, v_cmd, COL_CYAN, font, gauge_frac)
	_draw_bipolar_gauge(right_rect, 1, "w_cmd", "%+.2f" % w_cmd, w_cmd, COL_AMBER, font, gauge_frac)

	# Attribution summary lines in lower section of right pane
	var attr_y := right_rect.position.y + right_rect.size.y * (0.47 if (is_rl and arch == "mlp") else 0.60)
	var aw := right_rect.size.x - 10.0
	if is_rl and arch == "linear":
		if font != null:
			var tv: Array = _info.get("top_v_contrib", []) as Array
			var tw: Array = _info.get("top_w_contrib", []) as Array
			var sv_txt := _format_top_contrib("v:", tv, 2)
			var sw_txt := _format_top_contrib("w:", tw, 2)
			draw_string(font, Vector2(right_rect.position.x + 5.0, attr_y + 10.0), "Top Linear Drivers", HORIZONTAL_ALIGNMENT_LEFT, aw, 9, COL_MUTED)
			draw_string(font, Vector2(right_rect.position.x + 5.0, attr_y + 23.0), sv_txt, HORIZONTAL_ALIGNMENT_LEFT, aw, 9, COL_CYAN)
			draw_string(font, Vector2(right_rect.position.x + 5.0, attr_y + 36.0), sw_txt, HORIZONTAL_ALIGNMENT_LEFT, aw, 9, COL_AMBER)
	elif is_rl and arch == "mlp":
		var hidden_acts: Array = _info.get("hidden_activations", []) as Array
		var strip_rect := Rect2(Vector2(right_rect.position.x + 5.0, attr_y + 2.0), Vector2(aw, 15.0))
		_draw_hidden_activation_strip(strip_rect, hidden_acts, font)
		if font != null:
			var tv_m: Array = _info.get("top_v_contrib", []) as Array
			var tw_m: Array = _info.get("top_w_contrib", []) as Array
			var sv_m_txt := _format_top_contrib("v:", tv_m, 3)
			var sw_m_txt := _format_top_contrib("w:", tw_m, 3)
			draw_string(font, Vector2(right_rect.position.x + 5.0, attr_y + 29.0), "MLP Jac (%dh tanh)" % maxi(hdim, hidden_acts.size()), HORIZONTAL_ALIGNMENT_LEFT, aw, 9, COL_VIOLET)
			draw_string(font, Vector2(right_rect.position.x + 5.0, attr_y + 42.0), sv_m_txt, HORIZONTAL_ALIGNMENT_LEFT, aw, 8, COL_CYAN)
			draw_string(font, Vector2(right_rect.position.x + 5.0, attr_y + 54.0), sw_m_txt, HORIZONTAL_ALIGNMENT_LEFT, aw, 8, COL_AMBER)
	else:
		if font != null:
			draw_string(font, Vector2(right_rect.position.x + 5.0, attr_y + 12.0), "Non-RL active.", HORIZONTAL_ALIGNMENT_LEFT, aw, 9, COL_MUTED)
			draw_string(font, Vector2(right_rect.position.x + 5.0, attr_y + 25.0), "Select RL policy", HORIZONTAL_ALIGNMENT_LEFT, aw, 9, COL_MUTED)
			draw_string(font, Vector2(right_rect.position.x + 5.0, attr_y + 37.0), "for weight trace.", HORIZONTAL_ALIGNMENT_LEFT, aw, 9, COL_MUTED)


func get_attribution_summary() -> Dictionary:
	var is_rl := bool(_info.get("is_rl_active", false))
	var arch := str(_info.get("arch", "none"))
	var tv: Array = _info.get("top_v_contrib", []) as Array
	var tw: Array = _info.get("top_w_contrib", []) as Array
	var hidden_acts: Array = _info.get("hidden_activations", []) as Array
	var max_items := 3 if arch == "mlp" else 2
	return {
		"is_rl_active": is_rl,
		"arch": arch,
		"hidden_count": hidden_acts.size(),
		"has_hidden_strip": is_rl and arch == "mlp" and not hidden_acts.is_empty(),
		"has_jacobian": is_rl and arch == "mlp" and (not tv.is_empty() or not tw.is_empty()),
		"top_v_count": mini(max_items, tv.size()),
		"top_w_count": mini(max_items, tw.size()),
		"top_v_text": _format_top_contrib("v:", tv, max_items),
		"top_w_text": _format_top_contrib("w:", tw, max_items),
	}


func _draw_hidden_activation_strip(strip_rect: Rect2, hidden_acts: Array, font: Font) -> void:
	draw_rect(strip_rect, Color(0.03, 0.05, 0.08, 0.95), true)
	draw_rect(strip_rect, COL_BORDER, false, 1.0)
	var mid_y := strip_rect.position.y + strip_rect.size.y * 0.5
	draw_line(Vector2(strip_rect.position.x, mid_y), Vector2(strip_rect.end.x, mid_y), COL_ZERO, 1.0)
	var n := hidden_acts.size()
	if n <= 0:
		if font != null:
			draw_string(font, Vector2(strip_rect.position.x + 4.0, strip_rect.position.y + 11.0), "h(tanh): -", HORIZONTAL_ALIGNMENT_LEFT, strip_rect.size.x - 8.0, 8, COL_MUTED)
		return
	var pad_x := 2.0
	var cell_w := maxf(4.0, (strip_rect.size.x - 2.0 * pad_x) / float(n))
	var half_h := maxf(2.0, strip_rect.size.y * 0.5 - 2.0)
	for j in range(n):
		var act := clampf(float(hidden_acts[j]), -1.0, 1.0)
		var cx0 := strip_rect.position.x + pad_x + float(j) * cell_w + 1.0
		var bw := maxf(2.0, cell_w - 2.0)
		var bar_h := maxf(1.5, absf(act) * half_h)
		var col := COL_EMERALD if act >= 0.0 else COL_VIOLET
		var by := (mid_y - bar_h) if act >= 0.0 else mid_y
		draw_rect(Rect2(Vector2(cx0, by), Vector2(bw, bar_h)), col, true)


func _draw_bipolar_gauge(area: Rect2, slot: int, title: String, val_txt: String, val: float, col: Color, font: Font, slot_frac: float = 0.28) -> void:
	var pad := 5.0
	var slot_h := area.size.y * slot_frac
	var y0 := area.position.y + 4.0 + float(slot) * slot_h
	var x0 := area.position.x + pad
	var bw := maxf(24.0, area.size.x - 2.0 * pad)
	if font != null:
		draw_string(font, Vector2(x0, y0 + 9.0), title, HORIZONTAL_ALIGNMENT_LEFT, bw * 0.55, 9, COL_MUTED)
		draw_string(font, Vector2(x0 + bw * 0.45, y0 + 9.0), val_txt, HORIZONTAL_ALIGNMENT_RIGHT, bw * 0.55, 9, col)
	var bar_rect := Rect2(Vector2(x0, y0 + 13.0), Vector2(bw, maxf(6.0, slot_h - 16.0)))
	draw_rect(bar_rect, Color(0.03, 0.05, 0.08, 0.95), true)
	draw_rect(bar_rect, COL_BORDER, false, 1.0)
	var mid_x := bar_rect.position.x + bar_rect.size.x * 0.5
	draw_line(Vector2(mid_x, bar_rect.position.y), Vector2(mid_x, bar_rect.end.y), COL_ZERO, 1.0)
	var frac := clampf(val, -1.0, 1.0) * 0.5
	if absf(frac) > 0.01:
		var rx0 := mid_x if frac >= 0.0 else (mid_x + bar_rect.size.x * frac)
		draw_rect(Rect2(Vector2(rx0, bar_rect.position.y + 1.0), Vector2(absf(frac) * bar_rect.size.x, maxf(2.0, bar_rect.size.y - 2.0))), col, true)


static func _ellipsize_to_width(font: Font, text: String, font_size: int, max_w: float) -> String:
	if font == null or text.is_empty() or max_w <= 8.0:
		return text
	if font.get_string_size(text, HORIZONTAL_ALIGNMENT_LEFT, -1, font_size).x <= max_w:
		return text
	var ell := "..."
	var lo := 0
	var hi := text.length()
	while lo < hi:
		var mid := (lo + hi + 1) / 2
		var cand := text.substr(0, mid) + ell
		if font.get_string_size(cand, HORIZONTAL_ALIGNMENT_LEFT, -1, font_size).x <= max_w:
			lo = mid
		else:
			hi = mid - 1
	return text.substr(0, maxi(1, lo)) + ell


static func _format_top_contrib(prefix: String, arr: Array, max_items: int = 2) -> String:
	var parts: Array[String] = []
	for i in range(mini(max_items, arr.size())):
		if arr[i] is Dictionary:
			var d := arr[i] as Dictionary
			parts.append("%s%+.2f" % [str(d.get("label", "")), float(d.get("contrib", 0.0))])
	return prefix + " " + (", ".join(parts) if not parts.is_empty() else "-")
