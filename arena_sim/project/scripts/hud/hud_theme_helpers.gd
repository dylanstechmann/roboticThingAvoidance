class_name HudThemeHelpers
extends RefCounted

## Shared palette tokens, theme factory, and UI widget builders for HudController
## and its modular tab/overlay presenters.

const PROVENANCE_NOTICE := (
	"AI-assisted digital simulation for personal hobby/learning project — "
	+ "not a physically measured or competition-qualified robot."
)
const PROVENANCE_NOTICE_COMPACT := "AI-assisted hobby sim — synthetic, not physical hardware."

# High-contrast Pit-Wall Aerospace Engineering Palette
const COL_BG_DARK := Color(0.05, 0.08, 0.12, 0.92)
const COL_BG_CARD := Color(0.09, 0.13, 0.19, 0.94)
const COL_BG_INPUT := Color(0.04, 0.07, 0.11, 0.96)
const COL_BORDER := Color(0.24, 0.35, 0.48, 0.88)
const COL_TEXT := Color(0.94, 0.97, 1.0, 1.0)
const COL_MUTED := Color(0.64, 0.72, 0.81, 1.0)
const COL_EMERALD := Color(0.14, 0.80, 0.46, 1.0)
const COL_AMBER := Color(0.96, 0.66, 0.12, 1.0)
const COL_RED := Color(0.93, 0.26, 0.26, 1.0)
const COL_RED_TEXT := Color(1.0, 0.72, 0.72, 1.0)
const COL_CYAN := Color(0.22, 0.78, 0.98, 1.0)


static func clamp_toast_text(raw: String, max_len: int = 240) -> String:
	return SimImportGuards.sanitize_text(raw, max_len, true)


static func make_section_card(parent: Control, title_text: String) -> VBoxContainer:
	var card := PanelContainer.new()
	card.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	card.add_theme_stylebox_override("panel", make_panel_style(COL_BG_CARD, COL_BORDER, 8, 1, 10, 8))
	parent.add_child(card)
	var vb := VBoxContainer.new()
	vb.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	vb.add_theme_constant_override("separation", 6)
	card.add_child(vb)
	var hdr := make_label(title_text, COL_CYAN, 13)
	hdr.autowrap_mode = TextServer.AUTOWRAP_WORD_SMART
	hdr.custom_minimum_size = Vector2(40.0, 0.0)
	hdr.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	vb.add_child(hdr)
	return vb


static func make_label(txt: String, col: Color, font_px: int) -> Label:
	var lbl := Label.new()
	lbl.text = txt
	lbl.add_theme_color_override("font_color", col)
	lbl.add_theme_font_size_override("font_size", font_px)
	return lbl


static func make_rich_label(node_name: String, min_h: float) -> RichTextLabel:
	var rtl := RichTextLabel.new()
	rtl.name = node_name
	rtl.fit_content = true
	rtl.scroll_active = false
	rtl.selection_enabled = true
	rtl.custom_minimum_size = Vector2(40.0, min_h)
	rtl.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	rtl.add_theme_font_size_override("normal_font_size", 12)
	rtl.add_theme_color_override("default_color", COL_TEXT)
	return rtl


static func add_labeled_option(parent: Control, label_txt: String, opt_name: String) -> OptionButton:
	var hb := HBoxContainer.new()
	hb.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	hb.add_theme_constant_override("separation", 6)
	parent.add_child(hb)
	var lbl := make_label("%s:" % label_txt, COL_MUTED, 12)
	lbl.custom_minimum_size = Vector2(88.0, 0.0)
	hb.add_child(lbl)
	var opt := OptionButton.new()
	opt.name = opt_name
	opt.fit_to_longest_item = false
	opt.clip_text = true
	opt.text_overrun_behavior = TextServer.OVERRUN_TRIM_ELLIPSIS
	opt.custom_minimum_size = Vector2(60.0, 0.0)
	opt.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	opt.focus_mode = Control.FOCUS_NONE
	opt.add_theme_font_size_override("font_size", 12)
	hb.add_child(opt)
	return opt


static func make_spinbox(min_v: float, max_v: float, step_v: float, val_v: float, node_name: String) -> SpinBox:
	var sb := SpinBox.new()
	sb.name = node_name
	sb.min_value = min_v
	sb.max_value = max_v
	sb.step = step_v
	sb.value = val_v
	sb.custom_minimum_size = Vector2(78.0, 26.0)
	return sb


static func add_grid_spin(
	grid: GridContainer,
	label_txt: String,
	min_v: float,
	max_v: float,
	step_v: float,
	val_v: float,
	node_name: String
) -> SpinBox:
	grid.add_child(make_label(label_txt, COL_MUTED, 12))
	var sb := make_spinbox(min_v, max_v, step_v, val_v, node_name)
	sb.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	grid.add_child(sb)
	return sb


static func make_chip_button(text_str: String, node_name: String, accent: Color, filled: bool) -> Button:
	var btn := Button.new()
	btn.name = node_name
	btn.text = text_str
	btn.focus_mode = Control.FOCUS_NONE
	btn.add_theme_font_size_override("font_size", 12)
	style_chip_button(btn, accent, filled)
	return btn


static func style_chip_button(btn: Button, accent: Color, filled: bool) -> void:
	if btn == null:
		return
	var compact := bool(btn.get_meta("chip_compact")) if btn.has_meta("chip_compact") else false
	var style_key := "%s|%s|%s" % [accent.to_html(true), "1" if filled else "0", "1" if compact else "0"]
	if btn.has_meta("chip_style_key") and str(btn.get_meta("chip_style_key")) == style_key:
		return
	btn.set_meta("chip_style_key", style_key)
	btn.set_meta("chip_accent", accent)
	btn.set_meta("chip_filled", filled)
	var pad_x := 6 if compact else 8
	var pad_y := 3 if compact else 4
	var bg := Color(accent.r, accent.g, accent.b, 0.25) if filled else COL_BG_INPUT
	var hover := Color(accent.r, accent.g, accent.b, 0.36)
	btn.add_theme_stylebox_override("normal", make_panel_style(bg, accent, 6, 1, pad_x, pad_y))
	btn.add_theme_stylebox_override("hover", make_panel_style(hover, accent, 6, 1, pad_x, pad_y))
	btn.add_theme_stylebox_override("pressed", make_panel_style(hover, accent, 6, 2, pad_x, pad_y))
	btn.add_theme_color_override("font_color", COL_TEXT)


static func apply_gate_badge_style(panel: PanelContainer, lbl: Label, pass_flag: bool) -> void:
	if panel.has_meta("gate_pass_state") and bool(panel.get_meta("gate_pass_state")) == pass_flag:
		return
	var col := COL_EMERALD if pass_flag else COL_RED
	panel.add_theme_stylebox_override("panel", make_panel_style(COL_BG_CARD, col, 6, 2, 8, 6))
	lbl.add_theme_color_override("font_color", col)
	panel.set_meta("gate_pass_state", pass_flag)


static func make_checkbox_icon(checked: bool, disabled: bool = false) -> ImageTexture:
	var img := Image.create(16, 16, false, Image.FORMAT_RGBA8)
	img.fill(Color(0.0, 0.0, 0.0, 0.0))
	var alpha := 0.50 if disabled else 1.0
	var border_col := Color(COL_CYAN.r, COL_CYAN.g, COL_CYAN.b, alpha) if checked else Color(0.58, 0.66, 0.76, alpha)
	var fill_col := Color(0.09, 0.36, 0.50, alpha) if checked else Color(0.07, 0.10, 0.16, 0.96 * alpha)
	for y in range(1, 15):
		for x in range(1, 15):
			var is_corner := (x == 1 or x == 14) and (y == 1 or y == 14)
			if is_corner:
				continue
			var is_edge := (x == 1 or x == 14 or y == 1 or y == 14)
			img.set_pixel(x, y, border_col if is_edge else fill_col)
	if checked:
		var mark_col := Color(0.97, 0.99, 1.0, alpha)
		var pts: Array[Vector2i] = [
			Vector2i(3, 8), Vector2i(4, 9), Vector2i(5, 10), Vector2i(6, 11),
			Vector2i(4, 8), Vector2i(5, 9), Vector2i(6, 10),
			Vector2i(7, 10), Vector2i(8, 9), Vector2i(9, 8), Vector2i(10, 7), Vector2i(11, 6), Vector2i(12, 5),
			Vector2i(7, 9), Vector2i(8, 8), Vector2i(9, 7), Vector2i(10, 6), Vector2i(11, 5),
		]
		for pt in pts:
			img.set_pixel(pt.x, pt.y, mark_col)
	return ImageTexture.create_from_image(img)


static func build_hud_theme() -> Theme:
	var th := Theme.new()
	var tex_off := make_checkbox_icon(false, false)
	var tex_on := make_checkbox_icon(true, false)
	var tex_off_dis := make_checkbox_icon(false, true)
	var tex_on_dis := make_checkbox_icon(true, true)
	th.set_icon("unchecked", "CheckBox", tex_off)
	th.set_icon("checked", "CheckBox", tex_on)
	th.set_icon("unchecked_disabled", "CheckBox", tex_off_dis)
	th.set_icon("checked_disabled", "CheckBox", tex_on_dis)
	th.set_constant("h_separation", "CheckBox", 6)
	th.set_font_size("font_size", "CheckBox", 12)
	th.set_color("font_color", "CheckBox", COL_TEXT)
	th.set_color("font_hover_color", "CheckBox", Color(1.0, 1.0, 1.0, 1.0))
	th.set_color("font_pressed_color", "CheckBox", COL_TEXT)
	th.set_color("font_hover_pressed_color", "CheckBox", Color(1.0, 1.0, 1.0, 1.0))
	th.set_color("font_focus_color", "CheckBox", COL_TEXT)
	th.set_font_size("font_size", "CheckButton", 12)
	th.set_color("font_color", "CheckButton", COL_TEXT)
	th.set_color("font_hover_color", "CheckButton", Color(1.0, 1.0, 1.0, 1.0))
	th.set_color("font_pressed_color", "CheckButton", COL_TEXT)
	th.set_color("font_hover_pressed_color", "CheckButton", Color(1.0, 1.0, 1.0, 1.0))
	return th


static func make_panel_style(
	bg_col: Color,
	border_col: Color,
	radius: int = 6,
	border_w: int = 1,
	pad_x: int = 8,
	pad_y: int = 6
) -> StyleBoxFlat:
	var sb := StyleBoxFlat.new()
	sb.bg_color = bg_col
	sb.border_color = border_col
	sb.set_border_width_all(border_w)
	sb.set_corner_radius_all(radius)
	sb.content_margin_left = pad_x
	sb.content_margin_right = pad_x
	sb.content_margin_top = pad_y
	sb.content_margin_bottom = pad_y
	return sb


static func select_option_by_id(opt: OptionButton, ids: Array, target_id: String) -> void:
	if opt == null:
		return
	var idx := ids.find(target_id)
	if idx >= 0 and opt.selected != idx:
		opt.select(idx)


static func set_spin_if_diff(sb: SpinBox, target: float) -> void:
	if sb == null:
		return
	if not is_equal_approx(sb.value, target):
		sb.value = target


static func make_drawer_page(parent: Control, id: String, refs: Dictionary) -> VBoxContainer:
	var page := VBoxContainer.new()
	page.name = "DrawerPage_%s" % id
	page.visible = false
	page.size_flags_horizontal = Control.SIZE_EXPAND_FILL
	page.add_theme_constant_override("separation", 8)
	parent.add_child(page)
	var pages: Dictionary = refs.get("drawer_pages", {})
	pages[id] = page
	refs["drawer_pages"] = pages
	return page
