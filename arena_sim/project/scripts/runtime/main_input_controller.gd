class_name MainInputController
extends RefCounted

## Keyboard/hotkey routing, manual teleop + gamepad axis shaping, walk-camera
## movement polling, and Build Mode / orbit pointer input handling for Main.


func collect_manual_teleop_input(main: Node, dt: float) -> Dictionary:
	var v_cmd: float = 0.0
	var w_cmd: float = 0.0
	var hud = main.hud
	var camera_rig = main.camera_rig
	var text_focused: bool = hud != null and bool(hud.is_text_input_focused())
	var walk_mode: bool = camera_rig != null and str(camera_rig.get_mode()) == "walk"

	if not text_focused and not walk_mode:
		var fwd: float = (1.0 if Input.is_action_pressed("move_forward") else 0.0) - (1.0 if Input.is_action_pressed("move_back") else 0.0)
		var turn: float = (1.0 if Input.is_action_pressed("move_left") else 0.0) - (1.0 if Input.is_action_pressed("move_right") else 0.0)
		v_cmd += fwd
		w_cmd += turn
		if Input.is_action_pressed("lift_up"):
			main._manual_lift_target_m = clampf(float(main._manual_lift_target_m) + RobotRig3D.LIFT_SPEED_M_S * dt, 0.0, 0.12)
		if Input.is_action_pressed("lift_down"):
			main._manual_lift_target_m = clampf(float(main._manual_lift_target_m) - RobotRig3D.LIFT_SPEED_M_S * dt, 0.0, 0.12)
		if Input.is_action_pressed("brake_estop"):
			v_cmd = 0.0
			w_cmd = 0.0

		var pads := Input.get_connected_joypads()
		if not pads.is_empty():
			var jid: int = int(pads[0])
			var joy_fwd: float = -Input.get_joy_axis(jid, JOY_AXIS_LEFT_Y)
			var joy_turn: float = -Input.get_joy_axis(jid, JOY_AXIS_RIGHT_X)
			if absf(joy_turn) < 0.05:
				joy_turn = -Input.get_joy_axis(jid, JOY_AXIS_LEFT_X)
			var joy_lift_up: float = Input.get_joy_axis(jid, JOY_AXIS_TRIGGER_RIGHT)
			var joy_lift_dn: float = Input.get_joy_axis(jid, JOY_AXIS_TRIGGER_LEFT)
			var joy_gate: bool = Input.is_joy_button_pressed(jid, JOY_BUTTON_A)
			var joy_estop: bool = Input.is_joy_button_pressed(jid, JOY_BUTTON_B)
			var gp: Dictionary = apply_gamepad_sample(main, joy_fwd, joy_turn, joy_lift_up, joy_lift_dn, joy_gate, joy_estop, 0.16, dt)
			v_cmd += float(gp.get("v_cmd", 0.0))
			w_cmd += float(gp.get("w_cmd", 0.0))
			if bool(gp.get("estop", false)):
				v_cmd = 0.0
				w_cmd = 0.0

	if hud != null and not walk_mode:
		var virt: Dictionary = hud.get_virtual_drive_input()
		v_cmd = clampf(v_cmd + float(virt.get("forward", 0.0)), -1.0, 1.0)
		w_cmd = clampf(w_cmd + float(virt.get("turn", 0.0)), -1.0, 1.0)
		var ldir: int = int(virt.get("lift_dir", 0))
		if ldir != 0:
			main._manual_lift_target_m = clampf(float(main._manual_lift_target_m) + float(ldir) * RobotRig3D.LIFT_SPEED_M_S * dt, 0.0, 0.12)
		if bool(virt.get("gate_toggle", false)):
			main._manual_gate_open = 0.0 if float(main._manual_gate_open) >= 0.5 else 1.0

	return {
		"manual_v": clampf(v_cmd, -1.0, 1.0),
		"manual_w": clampf(w_cmd, -1.0, 1.0),
		"manual_lift_target_m": float(main._manual_lift_target_m),
		"manual_gate_open": float(main._manual_gate_open),
	}


static func shape_gamepad_axis(raw: float, deadzone: float = 0.16) -> float:
	var mag := absf(raw)
	if mag <= deadzone:
		return 0.0
	var norm := clampf((mag - deadzone) / maxf(0.05, 1.0 - deadzone), 0.0, 1.0)
	return norm * signf(raw)


func apply_gamepad_sample(
	main: Node,
	joy_fwd: float,
	joy_turn: float,
	joy_lift_up: float = 0.0,
	joy_lift_down: float = 0.0,
	joy_gate_pressed: bool = false,
	joy_estop: bool = false,
	deadzone: float = 0.16,
	dt: float = 1.0 / 120.0
) -> Dictionary:
	var v_out := shape_gamepad_axis(joy_fwd, deadzone)
	var w_out := shape_gamepad_axis(joy_turn, deadzone)
	var up_sh := shape_gamepad_axis(joy_lift_up, deadzone)
	var dn_sh := shape_gamepad_axis(joy_lift_down, deadzone)
	if up_sh > 0.0 or dn_sh > 0.0:
		main._manual_lift_target_m = clampf(float(main._manual_lift_target_m) + (up_sh - dn_sh) * RobotRig3D.LIFT_SPEED_M_S * dt, 0.0, 0.12)
	if joy_gate_pressed and not bool(main._gamepad_gate_prev):
		main._manual_gate_open = 0.0 if float(main._manual_gate_open) >= 0.5 else 1.0
	main._gamepad_gate_prev = joy_gate_pressed
	if joy_estop:
		v_out = 0.0
		w_out = 0.0
	return {
		"v_cmd": v_out,
		"w_cmd": w_out,
		"lift_target_m": float(main._manual_lift_target_m),
		"gate_open": float(main._manual_gate_open),
		"estop": joy_estop,
	}


func collect_camera_input(main: Node, real_dt: float) -> Dictionary:
	var out: Dictionary = {}
	var camera_rig = main.camera_rig
	if camera_rig == null or str(camera_rig.get_mode()) != "walk":
		return out
	var hud = main.hud
	var text_focused: bool = hud != null and bool(hud.is_text_input_focused())
	var walk_fwd: float = 0.0
	var walk_strafe: float = 0.0
	if not text_focused:
		walk_fwd = (1.0 if Input.is_action_pressed("move_forward") else 0.0) - (1.0 if Input.is_action_pressed("move_back") else 0.0)
		walk_strafe = (1.0 if Input.is_action_pressed("move_right") else 0.0) - (1.0 if Input.is_action_pressed("move_left") else 0.0)
		out["sprint"] = Input.is_action_pressed("sprint")
		out["crouch"] = Input.is_action_pressed("crouch")
	if hud != null:
		var virt: Dictionary = hud.get_virtual_drive_input()
		walk_fwd = clampf(walk_fwd + float(virt.get("forward", 0.0)), -1.0, 1.0)
		walk_strafe = clampf(walk_strafe + float(virt.get("strafe", 0.0)), -1.0, 1.0)
		var ldir: int = int(virt.get("lift_dir", 0))
		if ldir != 0 and str(main._controller_mode) == "manual_teleop":
			main._manual_lift_target_m = clampf(float(main._manual_lift_target_m) + float(ldir) * RobotRig3D.LIFT_SPEED_M_S * real_dt, 0.0, 0.12)
	out["walk_forward"] = walk_fwd
	out["walk_strafe"] = walk_strafe
	return out


func handle_hotkey(main: Node, ke: InputEventKey) -> bool:
	var hud = main.hud
	var camera_rig = main.camera_rig
	var build_mode = main.build_mode
	if ke.keycode == KEY_ESCAPE and hud != null:
		if bool(hud.is_help_modal_visible()):
			hud.set_help_modal_visible(false)
			return true
		if not str(hud.get_active_drawer()).is_empty():
			hud.set_active_drawer("")
			return true
	if ke.keycode == KEY_ESCAPE and bool(main._replay_active):
		main.set_replay_active(false)
		return true
	if ke.keycode == KEY_I and not ke.ctrl_pressed and not ke.meta_pressed and not ke.alt_pressed:
		main.set_pip_fpv_enabled(not bool(main._pip_fpv_enabled))
		if hud != null:
			hud.show_toast("Onboard PiP FPV: %s (press I to toggle)." % ("ON" if bool(main._pip_fpv_enabled) else "OFF"), false)
		return true
	if ke.keycode == KEY_M and not ke.ctrl_pressed and not ke.meta_pressed and not ke.alt_pressed:
		main.set_minimap_enabled(not bool(main._minimap_enabled))
		if hud != null:
			hud.show_toast("2D Tactical Minimap: %s (press M to toggle)." % ("ON" if bool(main._minimap_enabled) else "OFF"), false)
		return true
	if (
		(ke.keycode == KEY_H or ke.keycode == KEY_QUESTION or (ke.keycode == KEY_SLASH and ke.shift_pressed))
		and not ke.ctrl_pressed and not ke.meta_pressed and not ke.alt_pressed
		and hud != null
	):
		hud.toggle_help_modal()
		return true
	if ke.is_action_pressed("camera_1"):
		main.set_camera_mode("orbit")
		return true
	if ke.is_action_pressed("camera_2"):
		main.set_camera_mode("chase")
		return true
	if ke.is_action_pressed("camera_3"):
		main.set_camera_mode("onboard")
		return true
	if ke.is_action_pressed("camera_4"):
		main.set_camera_mode("walk")
		return true
	if (ke.keycode == KEY_0 or ke.keycode == KEY_KP_0 or ke.keycode == KEY_HOME) and not ke.ctrl_pressed and not ke.meta_pressed and not ke.alt_pressed:
		main.reset_camera()
		return true
	if ke.is_action_pressed("toggle_camera") and camera_rig != null and str(camera_rig.get_mode()) == "walk":
		main.toggle_walk_perspective()
		return true
	if ke.is_action_pressed("toggle_build"):
		main.set_build_mode(not (build_mode != null and bool(build_mode.is_active())))
		return true
	if ke.is_action_pressed("toggle_pause"):
		main.set_paused(not bool(main._paused))
		return true
	if ke.keycode == KEY_PERIOD and not ke.ctrl_pressed and not ke.meta_pressed and not ke.alt_pressed:
		main.step_paused_ticks(1 if ke.shift_pressed else 12)
		return true
	if ke.is_action_pressed("toggle_gate") and str(main._controller_mode) == "manual_teleop":
		main._manual_gate_open = 0.0 if float(main._manual_gate_open) >= 0.5 else 1.0
		return true
	if ke.keycode == KEY_K and not ke.ctrl_pressed and not ke.meta_pressed and not ke.alt_pressed:
		if bool(main._replay_active):
			main.fork_replay_live()
			return true
	if ke.keycode == KEY_U and not ke.ctrl_pressed and not ke.meta_pressed and not ke.alt_pressed:
		main.set_audio_enabled(not bool(main._audio_enabled))
		if hud != null:
			hud.show_toast("Telemetry Audio: %s (press U to toggle)." % ("ON" if bool(main._audio_enabled) else "OFF"), false)
		return true
	if build_mode != null and bool(build_mode.is_active()):
		if (ke.ctrl_pressed or ke.meta_pressed) and ((ke.keycode == KEY_Y and not ke.shift_pressed) or (ke.keycode == KEY_Z and ke.shift_pressed)):
			main.redo_build_edit()
			return true
		if ke.keycode == KEY_Z and (ke.ctrl_pressed or ke.meta_pressed) and not ke.shift_pressed:
			main.undo_build_edit()
			return true
		if ke.keycode == KEY_D and (ke.ctrl_pressed or ke.meta_pressed) and not ke.shift_pressed:
			if not str(build_mode.get_selected_id()).is_empty():
				main.duplicate_selected_build_item()
				return true
		if ke.keycode == KEY_TAB and not ke.ctrl_pressed and not ke.meta_pressed and not ke.alt_pressed:
			main.cycle_build_selection(-1 if ke.shift_pressed else 1)
			return true
		if not ke.ctrl_pressed and not ke.meta_pressed and not ke.alt_pressed and not str(build_mode.get_selected_id()).is_empty():
			var step_in: float = 0.1 if ke.shift_pressed else 0.5
			if ke.keycode == KEY_LEFT:
				main.nudge_selected_build_item(-step_in, 0.0)
				return true
			if ke.keycode == KEY_RIGHT:
				main.nudge_selected_build_item(step_in, 0.0)
				return true
			if ke.keycode == KEY_UP:
				main.nudge_selected_build_item(0.0, step_in)
				return true
			if ke.keycode == KEY_DOWN:
				main.nudge_selected_build_item(0.0, -step_in)
				return true
		if ke.keycode == KEY_BRACKETLEFT:
			main.rotate_selected_build_item(-15.0)
			return true
		if ke.keycode == KEY_BRACKETRIGHT or ke.keycode == KEY_R:
			main.rotate_selected_build_item(15.0)
			return true
		if ke.keycode == KEY_DELETE or ke.keycode == KEY_BACKSPACE:
			main.delete_selected_build_item()
			return true
	elif ke.keycode == KEY_R and not ke.ctrl_pressed and not ke.meta_pressed and not ke.alt_pressed:
		main.reset_match()
		return true
	elif ke.keycode == KEY_BRACKETLEFT and not ke.ctrl_pressed and not ke.meta_pressed and not ke.alt_pressed:
		var world_p = main._world
		var wid_p: String = str(world_p.world_id) if world_p != null else "world-ccw-line-sq-adv-align"
		var cur_sp: int = int(world_p.seed) if world_p != null else 100
		var prv_s: int = 119 if (cur_sp <= 100 or cur_sp > 119) else (cur_sp - 1)
		main.set_world(wid_p, prv_s)
		return true
	elif ke.keycode == KEY_BRACKETRIGHT and not ke.ctrl_pressed and not ke.meta_pressed and not ke.alt_pressed:
		var world_n = main._world
		var wid_n: String = str(world_n.world_id) if world_n != null else "world-ccw-line-sq-adv-align"
		var cur_sn: int = int(world_n.seed) if world_n != null else 100
		var nxt_s: int = 100 if (cur_sn < 100 or cur_sn >= 119) else (cur_sn + 1)
		main.set_world(wid_n, nxt_s)
		return true
	elif (ke.keycode == KEY_EQUAL or ke.keycode == KEY_KP_ADD) and not ke.ctrl_pressed and not ke.meta_pressed and not ke.alt_pressed:
		var sp_up: Array[float] = [0.5, 1.0, 2.0, 4.0, 8.0]
		var idx_u: int = 1
		var cur_speed_u: float = float(main._sim_speed)
		for i in range(sp_up.size()):
			if absf(cur_speed_u - sp_up[i]) < 0.05:
				idx_u = i
				break
		main.set_sim_speed(sp_up[mini(idx_u + 1, sp_up.size() - 1)])
		return true
	elif (ke.keycode == KEY_MINUS or ke.keycode == KEY_KP_SUBTRACT) and not ke.ctrl_pressed and not ke.meta_pressed and not ke.alt_pressed:
		var sp_dn: Array[float] = [0.5, 1.0, 2.0, 4.0, 8.0]
		var idx_d: int = 1
		var cur_speed_d: float = float(main._sim_speed)
		for i in range(sp_dn.size()):
			if absf(cur_speed_d - sp_dn[i]) < 0.05:
				idx_d = i
				break
		main.set_sim_speed(sp_dn[maxi(idx_d - 1, 0)])
		return true
	return false


func handle_build_pointer_input(main: Node, event: InputEvent) -> bool:
	var camera_rig = main.camera_rig
	var cam: Camera3D = camera_rig.get_active_camera() if camera_rig != null else null
	if cam == null:
		return false
	var build_mode = main.build_mode
	if event is InputEventMouseButton:
		var mb := event as InputEventMouseButton
		if mb.button_index == MOUSE_BUTTON_LEFT:
			if mb.pressed:
				var res: Dictionary = build_mode.handle_pointer_press(cam, mb.position)
				return bool(res.get("handled", false))
			else:
				build_mode.handle_pointer_release()
				return false
	elif event is InputEventMouseMotion:
		var mm := event as InputEventMouseMotion
		if Input.is_mouse_button_pressed(MOUSE_BUTTON_LEFT):
			return bool(build_mode.handle_pointer_drag(cam, mm.position))
	return false


func handle_camera_pointer_input(main: Node, event: InputEvent) -> void:
	var camera_rig = main.camera_rig
	if camera_rig == null:
		return
	var build_mode = main.build_mode
	if event is InputEventMouseButton:
		var mb := event as InputEventMouseButton
		if mb.button_index == MOUSE_BUTTON_LEFT:
			main._left_drag_active = mb.pressed
		elif mb.button_index == MOUSE_BUTTON_MIDDLE:
			main._middle_drag_active = mb.pressed
		elif mb.button_index == MOUSE_BUTTON_RIGHT:
			main._right_drag_active = mb.pressed
		elif mb.pressed and mb.button_index == MOUSE_BUTTON_WHEEL_UP:
			camera_rig.orbit_zoom(-0.22)
		elif mb.pressed and mb.button_index == MOUSE_BUTTON_WHEEL_DOWN:
			camera_rig.orbit_zoom(0.22)
	elif event is InputEventMouseMotion:
		var mm := event as InputEventMouseMotion
		if bool(main._middle_drag_active) or (bool(main._left_drag_active) and mm.shift_pressed):
			camera_rig.orbit_pan(mm.relative)
		elif bool(main._right_drag_active) or (bool(main._left_drag_active) and not (build_mode != null and bool(build_mode.is_active()))):
			camera_rig.orbit_drag(mm.relative)
	elif event is InputEventScreenDrag:
		var sd := event as InputEventScreenDrag
		camera_rig.orbit_drag(sd.relative)
