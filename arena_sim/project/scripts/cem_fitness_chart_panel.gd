class_name CemFitnessChartPanel
extends Control

## Pure Control._draw() 2D live generation-by-generation fitness curve widget for the
## In-Browser fast-surrogate (80 Hz default, 200 Hz pico2; 20 Hz ctrl) CEM RL Policy
## Trainer inside the Save & RL drawer. Plots Best Fitness (emerald), Elite Mean (cyan),
## and the 390/390 max-score reference line (amber dashed) with an honest synthetic
## rate caption derived from structured trainer state.
## Zero child nodes, zero extra viewports, MOUSE_FILTER_IGNORE.

const REF_SCORE_LINE := 390.0

const COL_BG := Color(0.043, 0.067, 0.102, 0.96)
const COL_PANEL := Color(0.068, 0.098, 0.145, 0.94)
const COL_BORDER := Color(0.16, 0.23, 0.32, 0.92)
const COL_GRID := Color(0.18, 0.26, 0.36, 0.55)
const COL_TEXT := Color(0.90, 0.94, 0.98, 0.96)
const COL_MUTED := Color(0.58, 0.67, 0.78, 0.90)
const COL_BEST := Color(0.063, 0.725, 0.506, 1.0)    # #10b981 emerald (shaped fitness)
const COL_ELITE := Color(0.133, 0.827, 0.933, 1.0)   # #22d3ee cyan (elite mean fitness)
const COL_SCORE := Color(0.655, 0.545, 0.980, 1.0)   # #a78bfa violet (raw 0..390 GM2 score)
const COL_REF := Color(0.961, 0.620, 0.043, 0.92)    # #f59e0b amber (390/390 score cap)

var _state: Dictionary = {}


func _init() -> void:
	name = "CemFitnessChartPanel"
	custom_minimum_size = Vector2(220.0, 114.0)
	size_flags_horizontal = Control.SIZE_EXPAND_FILL
	mouse_filter = Control.MOUSE_FILTER_IGNORE


func update_trainer_state(cem_state: Dictionary) -> void:
	_state = cem_state.duplicate(true)
	queue_redraw()


func get_chart_summary() -> Dictionary:
	var hist := _extract_history()
	var n := hist.size()
	var latest_best_fit := 0.0
	var latest_elite := 0.0
	var latest_score := 0.0
	if n > 0:
		var last: Dictionary = hist[n - 1]
		latest_best_fit = float(last.get("best_fitness", 0.0))
		latest_elite = float(last.get("mean_elite_fitness", 0.0))
		latest_score = float(last.get("best_score", 0.0))
	var train_seeds: Array = (_state.get("train_seeds", [0, 1]) as Array).duplicate() if (_state.get("train_seeds", null) is Array) else [0, 1]
	return {
		"point_count": n,
		"active": bool(_state.get("active", false)),
		"finished": bool(_state.get("finished", false)),
		"has_policy": bool(_state.get("has_policy", false)),
		"latest_best_fitness": snappedf(latest_best_fit, 0.1),
		"latest_elite_mean": snappedf(latest_elite, 0.1),
		"latest_best_score": snappedf(latest_score, 0.1),
		"plots_raw_score": true,
		"ref_score_line": REF_SCORE_LINE,
		"train_seeds": train_seeds,
		"caption": _build_caption(train_seeds),
	}


func _extract_history() -> Array[Dictionary]:
	var out: Array[Dictionary] = []
	var raw: Variant = _state.get("history", [])
	if raw is Array:
		for item in (raw as Array):
			if item is Dictionary:
				out.append(item as Dictionary)
	return out


func _build_caption(train_seeds: Array) -> String:
	var parts: PackedStringArray = PackedStringArray()
	for s in train_seeds:
		parts.append(str(int(s)))
	var seed_str := ",".join(parts) if not parts.is_empty() else "0,1"
	var pid := str(_state.get("preset_id", ""))
	var ptag := (" [%s]" % pid) if (not pid.is_empty() and pid != "custom") else ""
	var phys_hz := int(_state.get("physics_hz", 0))
	var phys_label := str(_state.get("physics_label", ""))
	if phys_label.is_empty():
		phys_label = "%d Hz %s" % [phys_hz if phys_hz > 0 else 80, "pico2" if phys_hz >= 200 else "2.5D"]
	var control_hz := int(_state.get("control_hz", 0))
	if control_hz <= 0:
		control_hz = 20
	return "Synthetic %s / %d Hz CEM%s · train [%s] · eval 100-104" % [phys_label, control_hz, ptag, seed_str]


func _draw() -> void:
	var w := size.x
	var h := size.y
	if w < 120.0 or h < 84.0:
		return

	var is_act := bool(_state.get("active", false))
	var is_fin := bool(_state.get("finished", false))
	var border_col := COL_BEST if is_fin else (COL_ELITE if is_act else COL_BORDER)

	draw_rect(Rect2(Vector2.ZERO, size), COL_BG, true)
	draw_rect(Rect2(Vector2.ZERO, size), border_col, false, 1.1)

	var font := ThemeDB.fallback_font
	var hdr_h := 18.0
	draw_rect(Rect2(Vector2(1.0, 1.0), Vector2(w - 2.0, hdr_h)), COL_PANEL, true)
	draw_line(Vector2(1.0, hdr_h + 1.0), Vector2(w - 1.0, hdr_h + 1.0), COL_BORDER, 1.0)

	var hist := _extract_history()
	var n := hist.size()
	var total_gens := maxi(n, int(_state.get("generations", 4)))

	if font != null:
		var title := "CEM FITNESS CURVE"
		if n > 0:
			title = "CEM CURVE · G%d/%d" % [n, total_gens]
		draw_string(font, Vector2(6.0, 13.0), title, HORIZONTAL_ALIGNMENT_LEFT, w * 0.50, 9, COL_TEXT)

		# Inline right-aligned legend: Fit (emerald), Elite (cyan), Score (violet), 390 (amber)
		var lx := w - 172.0
		if lx > w * 0.34:
			draw_rect(Rect2(Vector2(lx, 7.0), Vector2(6.0, 5.0)), COL_BEST, true)
			draw_string(font, Vector2(lx + 8.0, 13.0), "Fit", HORIZONTAL_ALIGNMENT_LEFT, 22.0, 8, COL_BEST)
			draw_rect(Rect2(Vector2(lx + 30.0, 7.0), Vector2(6.0, 5.0)), COL_ELITE, true)
			draw_string(font, Vector2(lx + 38.0, 13.0), "Elite", HORIZONTAL_ALIGNMENT_LEFT, 32.0, 8, COL_ELITE)
			draw_rect(Rect2(Vector2(lx + 70.0, 7.0), Vector2(6.0, 5.0)), COL_SCORE, true)
			draw_string(font, Vector2(lx + 78.0, 13.0), "Score", HORIZONTAL_ALIGNMENT_LEFT, 36.0, 8, COL_SCORE)
			draw_line(Vector2(lx + 114.0, 9.5), Vector2(lx + 122.0, 9.5), COL_REF, 1.6)
			draw_string(font, Vector2(lx + 125.0, 13.0), "390/390", HORIZONTAL_ALIGNMENT_LEFT, 44.0, 8, COL_REF)

	var plot_l := 28.0
	var plot_r := w - 6.0
	var plot_t := hdr_h + 6.0
	var plot_b := h - 26.0
	var plot_w := maxf(40.0, plot_r - plot_l)
	var plot_h := maxf(28.0, plot_b - plot_t)
	var plot_rect := Rect2(Vector2(plot_l, plot_t), Vector2(plot_w, plot_h))

	draw_rect(plot_rect, COL_PANEL, true)
	draw_rect(plot_rect, COL_BORDER, false, 1.0)

	var y_max := 520.0
	for item in hist:
		y_max = maxf(y_max, float(item.get("best_fitness", 0.0)) * 1.18)
		y_max = maxf(y_max, float(item.get("mean_elite_fitness", 0.0)) * 1.18)
	y_max = ceilf(y_max / 40.0) * 40.0

	# Horizontal gridlines (0, 200, y_max)
	for gv in [0.0, 200.0, y_max]:
		var yf := clampf(gv / maxf(1.0, y_max), 0.0, 1.0)
		var py := plot_b - 2.0 - yf * (plot_h - 4.0)
		if gv > 0.0 and gv < y_max:
			draw_line(Vector2(plot_l + 1.0, py), Vector2(plot_r - 1.0, py), COL_GRID, 1.0)
		if font != null:
			draw_string(font, Vector2(3.0, py + 3.0), "%d" % int(roundf(gv)), HORIZONTAL_ALIGNMENT_RIGHT, plot_l - 6.0, 8, COL_MUTED)

	# 390/390 max-score reference line (amber dashed)
	var ref_f := clampf(REF_SCORE_LINE / maxf(1.0, y_max), 0.0, 1.0)
	var ref_y := plot_b - 2.0 - ref_f * (plot_h - 4.0)
	draw_dashed_line(Vector2(plot_l + 2.0, ref_y), Vector2(plot_r - 2.0, ref_y), COL_REF, 1.2, 4.0)
	if font != null:
		draw_string(font, Vector2(3.0, ref_y + 3.0), "390", HORIZONTAL_ALIGNMENT_RIGHT, plot_l - 6.0, 8, COL_REF)

	var x_slots := maxi(2, total_gens)
	var x_pad := 10.0
	var inner_w := maxf(16.0, plot_w - 2.0 * x_pad)

	if n == 0:
		if font != null:
			var hint := "Evolving Gen 1..." if is_act else "Click Train Custom RL to plot live fitness"
			draw_string(font, Vector2(plot_l + 6.0, plot_t + plot_h * 0.56), hint, HORIZONTAL_ALIGNMENT_CENTER, plot_w - 12.0, 9, COL_MUTED)
	else:
		var best_pts := PackedVector2Array()
		var elite_pts := PackedVector2Array()
		var score_pts := PackedVector2Array()
		var label_step := maxi(1, int(ceilf(float(x_slots) / 8.0)))
		for i in range(n):
			var hd: Dictionary = hist[i]
			var xf := float(i) / float(maxi(1, x_slots - 1)) if x_slots > 1 else 0.5
			var px := plot_l + x_pad + xf * inner_w
			var bf := clampf(float(hd.get("best_fitness", 0.0)) / maxf(1.0, y_max), 0.0, 1.0)
			var ef := clampf(float(hd.get("mean_elite_fitness", 0.0)) / maxf(1.0, y_max), 0.0, 1.0)
			var sf := clampf(clampf(float(hd.get("best_score", 0.0)), 0.0, REF_SCORE_LINE) / maxf(1.0, y_max), 0.0, 1.0)
			var py_b := plot_b - 2.0 - bf * (plot_h - 4.0)
			var py_e := plot_b - 2.0 - ef * (plot_h - 4.0)
			var py_s := plot_b - 2.0 - sf * (plot_h - 4.0)
			best_pts.append(Vector2(px, py_b))
			elite_pts.append(Vector2(px, py_e))
			score_pts.append(Vector2(px, py_s))
			draw_line(Vector2(px, plot_t + 1.0), Vector2(px, plot_b - 1.0), Color(COL_GRID.r, COL_GRID.g, COL_GRID.b, 0.25), 1.0)
			var draw_x_lbl := (i == 0) or (i == n - 1) or (i % label_step == 0)
			if font != null and draw_x_lbl:
				draw_string(font, Vector2(px - 10.0, plot_b + 10.0), "G%d" % (i + 1), HORIZONTAL_ALIGNMENT_CENTER, 20.0, 8, COL_MUTED)

		if n >= 2:
			var fill_pts := PackedVector2Array()
			fill_pts.append(Vector2(best_pts[0].x, plot_b - 1.0))
			fill_pts.append_array(best_pts)
			fill_pts.append(Vector2(best_pts[n - 1].x, plot_b - 1.0))
			draw_colored_polygon(fill_pts, Color(COL_BEST.r, COL_BEST.g, COL_BEST.b, 0.14))
			draw_polyline(score_pts, COL_SCORE, 1.8, true)
			draw_polyline(elite_pts, COL_ELITE, 1.4, true)
			draw_polyline(best_pts, COL_BEST, 1.9, true)
		else:
			draw_line(Vector2(plot_l + 2.0, score_pts[0].y), score_pts[0], Color(COL_SCORE.r, COL_SCORE.g, COL_SCORE.b, 0.55), 1.4)
			draw_line(Vector2(plot_l + 2.0, elite_pts[0].y), elite_pts[0], Color(COL_ELITE.r, COL_ELITE.g, COL_ELITE.b, 0.45), 1.2)
			draw_line(Vector2(plot_l + 2.0, best_pts[0].y), best_pts[0], Color(COL_BEST.r, COL_BEST.g, COL_BEST.b, 0.45), 1.4)

		for i in range(n):
			draw_circle(score_pts[i], 2.4, COL_SCORE)
			draw_circle(elite_pts[i], 2.1, COL_ELITE)
			draw_circle(best_pts[i], 2.7, COL_BEST)

		if font != null:
			var last_h: Dictionary = hist[n - 1]
			var readout := "Score %.0f/390 | Fit %.0f" % [
				clampf(float(last_h.get("best_score", 0.0)), 0.0, REF_SCORE_LINE),
				float(last_h.get("best_fitness", 0.0)),
			]
			var pill_w := minf(plot_w - 8.0, 124.0)
			var pill_rect := Rect2(Vector2(plot_r - pill_w - 3.0, plot_t + 2.0), Vector2(pill_w, 12.0))
			draw_rect(pill_rect, Color(COL_BG.r, COL_BG.g, COL_BG.b, 0.90), true)
			draw_rect(pill_rect, Color(COL_BORDER.r, COL_BORDER.g, COL_BORDER.b, 0.78), false, 0.8)
			draw_string(font, Vector2(pill_rect.position.x + 2.0, pill_rect.position.y + 9.0), readout, HORIZONTAL_ALIGNMENT_CENTER, pill_w - 4.0, 8, COL_TEXT)

	# Bottom honest synthetic rate caption (structured state, 80 Hz 2.5D default)
	if font != null:
		var train_seeds: Array = (_state.get("train_seeds", [0, 1]) as Array) if (_state.get("train_seeds", null) is Array) else [0, 1]
		draw_string(font, Vector2(6.0, h - 4.0), _build_caption(train_seeds), HORIZONTAL_ALIGNMENT_LEFT, w - 12.0, 8, COL_MUTED)
