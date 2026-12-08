class_name ProceduralAudio
extends Node

const MIX_RATE_HZ: float = 22050.0
const BUFFER_LENGTH_SEC: float = 0.08
const MAX_FRAMES_PER_FILL: int = 2048

var enabled: bool = false
var master_gain: float = 0.28

var _player: AudioStreamPlayer = null
var _stream: AudioStreamGenerator = null
var _playback: AudioStreamGeneratorPlayback = null

var _whine_phase: float = 0.0
var _chime_phase: float = 0.0
var _chime_freq_hz: float = 880.0
var _chime_env: float = 0.0
var _thud_phase: float = 0.0
var _thud_freq_hz: float = 95.0
var _thud_env: float = 0.0
var _noise_state: int = 0x13579BDF

var _duty_mag: float = 0.0
var _wheel_speed_ips: float = 0.0
var _slip_ratio: float = 0.0
var _last_wall_contact: bool = false
var _last_plush_contact: bool = false
var _last_lap_count: int = 0
var _last_flag_raised: bool = false
var _last_generated_peak: float = 0.0
var _frames_generated: int = 0


func _ready() -> void:
	_ensure_player()
	set_enabled(enabled)


func _exit_tree() -> void:
	if _player != null and is_instance_valid(_player):
		_player.stop()
	_playback = null


func _process(_delta: float) -> void:
	if not enabled:
		return
	step_audio()


func _ensure_player() -> void:
	if _player != null and is_instance_valid(_player):
		return
	_stream = AudioStreamGenerator.new()
	_stream.mix_rate = MIX_RATE_HZ
	_stream.buffer_length = BUFFER_LENGTH_SEC
	_player = AudioStreamPlayer.new()
	_player.name = "ProceduralAudioPlayer"
	_player.stream = _stream
	_player.volume_db = -6.0
	add_child(_player)


func is_dummy_driver() -> bool:
	return AudioServer.get_driver_name().to_lower() == "dummy"


func set_enabled(p_enabled: bool) -> void:
	enabled = p_enabled
	_ensure_player()
	if not enabled:
		_duty_mag = 0.0
		_slip_ratio = 0.0
		_thud_env = 0.0
		_chime_env = 0.0
		if _player != null and is_instance_valid(_player):
			_player.stop()
		_playback = null
		return
	if _player != null and is_instance_valid(_player):
		if not _player.playing:
			_player.play()
		var pb := _player.get_stream_playback()
		if pb is AudioStreamGeneratorPlayback:
			_playback = pb as AudioStreamGeneratorPlayback


func toggle() -> bool:
	set_enabled(not enabled)
	return enabled


func update_telemetry(tel: Dictionary) -> void:
	var left_pwm: float = absf(float(tel.get("left_pwm", tel.get("u_l", 0.0))))
	var right_pwm: float = absf(float(tel.get("right_pwm", tel.get("u_r", 0.0))))
	_duty_mag = clampf(0.5 * (left_pwm + right_pwm), 0.0, 1.0)
	var v_ips: float = absf(float(tel.get("speed_ips", tel.get("v_ips", 0.0))))
	_wheel_speed_ips = clampf(v_ips, 0.0, 60.0)
	_slip_ratio = clampf(float(tel.get("slip_ratio", 0.0)), 0.0, 1.0)

	var wall_contact: bool = bool(tel.get("wall_contact", false))
	var plush_contact: bool = bool(tel.get("plush_contact", false))
	var lap_count: int = int(tel.get("lap_count", _last_lap_count))
	var flag_raised: bool = bool(tel.get("flag_raised", _last_flag_raised))

	if enabled:
		if wall_contact and not _last_wall_contact:
			trigger_contact_thud(0.85, 84.0)
		elif plush_contact and not _last_plush_contact:
			trigger_contact_thud(0.55, 118.0)
		if lap_count > _last_lap_count:
			trigger_chime(880.0, 0.45)
		elif flag_raised and not _last_flag_raised:
			trigger_chime(1174.66, 0.55)

	_last_wall_contact = wall_contact
	_last_plush_contact = plush_contact
	_last_lap_count = lap_count
	_last_flag_raised = flag_raised


func trigger_contact_thud(strength: float = 0.7, freq_hz: float = 95.0) -> void:
	if not enabled:
		return
	_thud_env = maxf(_thud_env, clampf(strength, 0.1, 1.0))
	_thud_freq_hz = clampf(freq_hz, 45.0, 220.0)


func trigger_chime(freq_hz: float = 880.0, strength: float = 0.5) -> void:
	if not enabled:
		return
	_chime_env = maxf(_chime_env, clampf(strength, 0.1, 1.0))
	_chime_freq_hz = clampf(freq_hz, 300.0, 2400.0)


func step_audio(force_frames: int = 0) -> int:
	if not enabled:
		return 0
	_ensure_player()
	if _playback == null and _player != null and is_instance_valid(_player):
		if not _player.playing:
			_player.play()
		var pb := _player.get_stream_playback()
		if pb is AudioStreamGeneratorPlayback:
			_playback = pb as AudioStreamGeneratorPlayback
	var available: int = force_frames
	if available <= 0:
		if _playback != null:
			available = mini(_playback.get_frames_available(), MAX_FRAMES_PER_FILL)
		elif is_dummy_driver():
			available = 256
	if available <= 0:
		return 0

	var samples: PackedVector2Array = synthesize_frames(available)
	if _playback != null and not samples.is_empty():
		_playback.push_buffer(samples)
	return samples.size()


func synthesize_frames(frame_count: int) -> PackedVector2Array:
	var count: int = clampi(frame_count, 0, MAX_FRAMES_PER_FILL)
	var buf := PackedVector2Array()
	if count <= 0:
		return buf
	buf.resize(count)
	var peak: float = 0.0
	var whine_freq: float = 180.0 + _duty_mag * 420.0 + _wheel_speed_ips * 6.0
	var whine_inc: float = TAU * whine_freq / MIX_RATE_HZ
	var thud_inc: float = TAU * _thud_freq_hz / MIX_RATE_HZ
	var chime_inc: float = TAU * _chime_freq_hz / MIX_RATE_HZ
	var whine_amp: float = clampf(_duty_mag * 0.22 + _wheel_speed_ips * 0.0025, 0.0, 0.28)
	var scrub_amp: float = clampf(_slip_ratio * 0.24, 0.0, 0.24)

	for i in range(count):
		_whine_phase = fmod(_whine_phase + whine_inc, TAU)
		var pwm_sample: float = (0.7 * sin(_whine_phase) + 0.3 * sin(2.0 * _whine_phase)) * whine_amp

		_noise_state = (_noise_state * 1664525 + 1013904223) & 0x7FFFFFFF
		var white: float = (float(_noise_state) / 1073741824.0) - 1.0
		var scrub_sample: float = white * scrub_amp

		var thud_sample: float = 0.0
		if _thud_env > 0.001:
			_thud_phase = fmod(_thud_phase + thud_inc, TAU)
			thud_sample = sin(_thud_phase) * _thud_env * 0.45
			_thud_env *= 0.9965
		else:
			_thud_env = 0.0

		var chime_sample: float = 0.0
		if _chime_env > 0.001:
			_chime_phase = fmod(_chime_phase + chime_inc, TAU)
			chime_sample = (0.75 * sin(_chime_phase) + 0.25 * sin(1.5 * _chime_phase)) * _chime_env * 0.35
			_chime_env *= 0.9991
		else:
			_chime_env = 0.0

		var mono: float = clampf((pwm_sample + scrub_sample + thud_sample + chime_sample) * master_gain, -0.95, 0.95)
		peak = maxf(peak, absf(mono))
		buf[i] = Vector2(mono, mono)

	_last_generated_peak = peak
	_frames_generated += count
	return buf


func get_state() -> Dictionary:
	return {
		"enabled": enabled,
		"mix_rate_hz": MIX_RATE_HZ,
		"dummy_driver": is_dummy_driver(),
		"frames_generated": _frames_generated,
		"last_peak": snappedf(_last_generated_peak, 0.0001),
		"duty_mag": snappedf(_duty_mag, 0.001),
		"slip_ratio": snappedf(_slip_ratio, 0.001),
	}
