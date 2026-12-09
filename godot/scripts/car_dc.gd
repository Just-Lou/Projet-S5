extends RigidBody3D

@export_range(0.001, 1.0, 0.001) var WHEELBASE := 0.15
# https://www.sunfounder.com/products/sg90-micro-digital-servo#:~:text=The%20maximum%20torque%20of%20the%20clutch%20gear%20digital,wire%2C%20brown%2C%20the%20ground%2C%20and%20red%2C%20the%20power.
@export var MAX_STEERING_SPEED_DEG_PER_SECOND := (60 / 0.14)

@export_range(-5.0, 5.0, 0.01) var SPEED_MPS := 0.5

var PRESET = "soft"
var MAX_STEER_DEG := 45.0
var STOP_DISTANCE := 0.2
var DETECTION_FACTOR := 2.0
var DIST_THRESHOLD := 0.3
var REVERSE_DISTANCE := 0.2
var BUMP_SCALING := 1.0
var AUTO_BUMP_SCALING := false
var SENSOR_OFFSET := 0.2
var ACCEL_FACTOR := 1.0
var PID_WEIGHT_FACTOR := 1.0
var BUMP_START := 1.0
var MAX_STEER_RAD := deg_to_rad(MAX_STEER_DEG)
var MAX_ACCELERATION := 0.733689396 * ACCEL_FACTOR
var MAX_SPEED := sqrt(2.0 * STOP_DISTANCE * MAX_ACCELERATION)
var FILTER_WINDOW := 5
var MOTOR_MPS_PER_PERCENT := 0.00717
var MOTOR_DEADBAND_PERCENT := 10.5
var MAX_MOTOR_PERCENT := 30.0
var FILTER_TYPE := "median"
var SENSOR_LATENCY := 0.25
var REVERSE_LATENCY := 0.25
var REVERSE_ODO_LIMIT := 1.5
var STOP_HOLD_TIME := 0.5
var OBSTACLE_HALF_WIDTH := 0.04
var CAR_HALF_WIDTH := 0.0725
var CAR_LENGTH := 0.25
var AVOID_MARGIN := 0.03
var AVOID_GAIN := 3.4
var AVOID_LENGTH_RATIO := 2.1
var AVOID_MAX_STEER_DEG := 40.0
var AVOID_MAX_STEER_RAD := deg_to_rad(AVOID_MAX_STEER_DEG)
var REJOIN_SPEED_FACTOR := 0.6
var REJOIN_TIME := 2.0
var LINE_STEER_RATE := 428.0
var CURVE_SPEED_FACTOR := 1.0
var CURVE_SLOW_TIME := 1.0
var END_DECEL_FACTOR := 1.0
var AVOID_AMPLITUDE := 0.8
var SEARCH_STEER_DEG := 15.0
var LINE_FOLLOWER_KP := 0.25
var LINE_FOLLOWER_KI := 0.08
var LINE_FOLLOWER_KD := 0.003
var LINE_FOLLOWER_OUTER_WEIGHT := 1.5
var LINE_FOLLOWER_INNER_WEIGHT := 0.5
var LINE_ANALOG := false
var REJOIN_MAX_STEER_DEG := 52.0

var MAX_BUMP_SLOPE := 0.7986
var MAX_DBUMP := 0.7983516030491412
var CURVE_LEN_SCALING := 1.0
var S_LENGTH := 0.68
var S_ADVANCE_RATIO := 0.61
var speed_ratio := 1.0
var ratio_odo := PackedFloat64Array()
var ratio_values := PackedFloat64Array()
var cal_total := 0.0
var cal_values := PackedFloat64Array()
const RAW_DELAY := 0.22
var ratio_candidate := -1.0
var S_RETURN_LEAD := 0.25
var AVOID_LEFT := false
var run_start := -1.0
const DETECTION_MARGIN := 0.03

var STATE_NORMAL := 0
var STATE_WALL_DETECTED := 1
var STATE_AVOID := 2
var STATE_REVERSE := 3
var STATE_GET_BACK_SOFT := 4
var STATE_GET_BACK_FAST := 5
var STATE_START := 6
var STATE_END := 7
var STATE_AVOID_ADAPTIVE := 8
var STATE_PASS := 9
var STATE_GET_BACK_ADAPTIVE := 10
var STATE_SEARCH_LINE := 11
var STATE_AVOID_S := 12
var STATE_GET_BACK_S := 13
var current_state := STATE_START

var current_speed: float = 0.0
var steering_angle := 0.0
var requested_steering := 0.0
var tire_width := 0.027
var distance_x := -1.0
var distance_curve := 0.0
var bump_x := PackedFloat64Array()
var bump_len := PackedFloat64Array()
var reverse_braking := false
var wall_braking := false
var reverse_odo := 0.0
var stop_timer := 0.0
var left_start_line := false
var buffer: Array[float]
var last_raw_distance := -1.0
var last_ultrasonic_seq := -1
var avoid_scale := 0.0
var adaptive_scale := 0.2
var adaptive_bump_scaling := 1.0
var pass_odo := 0.0
var pass_length := 0.0
var rejoin_timer := 0.0
var curve_timer := 0.0
const MIN_LONG_ACCEL := 0.1
const SPEEDUP_JERK := 1.0
const SPEEDUP_GAIN := 5.0
var speedup_accel := 0.0
var return_line_seen := false
var log_file: FileAccess
var log_time := 0.0
var log_frame := 0
var ULTRASONIC_OFFSET := 0.0
var BRAKE_MAX_DECEL := 0.29
var BRAKE_DECEL := 0.20
var MAX_REVERSE_TRAVEL := 0.25
var END_LINE_SENSORS := 4
var end_line_frames := 0
var FWD_MPS_PER_PERCENT := 0.0076
var FWD_DEADBAND_PERCENT := 13.6
var REV_MPS_PER_PERCENT := 0.0068
var REV_DEADBAND_PERCENT := 12.9
var reverse_start_distance := -1.0
var sample_clock := 0.0
var clock := 0.0
var travel_total := 0.0
var travel_times := PackedFloat64Array()
var travel_values := PackedFloat64Array()

@onready var _wheels: Array[WheelMotor] = [
	$Visuals/wheel3 as WheelMotor,
	$Visuals/wheel as WheelMotor,
	$Visuals/wheel2 as WheelMotor,
	$Visuals/wheel4 as WheelMotor,
]
@onready var fsm: FiniteStateMachine = get_tree().root.find_child("NetworkFSM", true, false) as FiniteStateMachine


func move(speed: float) -> void:
	self.SPEED_MPS = speed

## Retourne la vitesse maximale pour que le braquage demandé respecte MAX_ACCELERATION en virage.
func max_turn_speed() -> float:
	var tan_steer := absf(tan(requested_steering))
	if is_zero_approx(tan_steer):
		return INF
	return sqrt(MAX_ACCELERATION * WHEELBASE / tan_steer)

func steer(angle: float, delta: float = 0.0, rate_deg: float = -1.0) -> void:
	var max_angle := deg_to_rad(MAX_STEER_DEG)
	if current_state == STATE_NORMAL and rejoin_timer > 0.0:
		# Reprise de la ligne après contournement : braquage limité pour ne pas secouer la bille.
		max_angle = minf(max_angle, deg_to_rad(REJOIN_MAX_STEER_DEG))
	requested_steering = clampf(angle, -max_angle, max_angle)
	if absf(current_speed) > 0.001:
		max_angle = minf(max_angle, atan(MAX_ACCELERATION * WHEELBASE / (current_speed * current_speed)))
	var target_angle := clampf(angle, -max_angle, max_angle)
	if delta <= 0.0:
		delta = get_physics_process_delta_time()
	if rate_deg < 0.0:
		rate_deg = MAX_STEERING_SPEED_DEG_PER_SECOND
	var max_angle_change := deg_to_rad(rate_deg) * delta
	steering_angle = move_toward(steering_angle, target_angle, max_angle_change)

## Indique si le robot est resté arrêté STOP_HOLD_TIME secondes.
func wait_until_stopped(delta: float) -> bool:
	stop_timer += delta
	if stop_timer < STOP_HOLD_TIME:
		return false
	stop_timer = 0.0
	return true

func line_detected() -> bool:
	# for sensor_value in $LineFollower/sensor_array.line_follower_array:
	for sensor_value in fsm.data_received["line_follower"]:
		if sensor_value != 0:
			return true
	return false

## Indique si au moins END_LINE_SENSORS capteurs voient la ligne depuis 2 images consécutives.
func all_lines_detected() -> bool:
	var count := 0
	for sensor_value in fsm.data_received["line_follower"]:
		if sensor_value != 0:
			count += 1
	if count >= END_LINE_SENSORS:
		end_line_frames += 1
	else:
		end_line_frames = 0
	return end_line_frames >= 2

## Retourne la distance ultrason filtrée sur les FILTER_WINDOW dernières mesures valides, -1.0 si aucune.
func get_ultrasonic_distance() -> float:
	var new_data = fsm.data_received["ultrasonic_distance"]
	var seq := int(fsm.data_received.get("us_seq", -1))
	var is_new: bool = seq != last_ultrasonic_seq if seq >= 0 else new_data != last_raw_distance
	if new_data >= 0.0 and is_new:
		last_raw_distance = new_data
		last_ultrasonic_seq = seq
		buffer.append(new_data - ULTRASONIC_OFFSET)
		record_speed_sample(new_data)
		sample_clock = clock
		if buffer.size() > FILTER_WINDOW:
			buffer.pop_front()
	if buffer.is_empty():
		return -1.0

	var result: float
	match FILTER_TYPE:
		"median":
			var sorted_buffer := buffer.duplicate()
			sorted_buffer.sort()
			var mid := sorted_buffer.size() / 2
			if sorted_buffer.size() % 2 == 0: 
				result = (sorted_buffer[mid - 1] + sorted_buffer[mid]) / 2.0
			else:
				result = sorted_buffer[mid]
		"mean":
			var sum := 0.0
			for value in buffer:
				sum += value
			result = sum / buffer.size()
		_:
			result = buffer.back()
	return result

func bump(x: float) -> float:
	if abs(x) >= 1.0:
		return 0.0
	return exp(-1.0 / (1.0 - x * x))
	
func bump_table(n: int = 2000) -> void:
	bump_x.resize(n + 1)
	bump_len.resize(n + 1)
	bump_x[0] = -BUMP_START
	bump_len[0] = 0.0
	var prev := Vector2(-BUMP_START, bump(-BUMP_START))
	for i in range(1, n + 1):
		var x := -BUMP_START + 2.0 * i / n
		var p := Vector2(x, bump(x))
		bump_x[i] = x
		bump_len[i] = bump_len[i - 1] + prev.distance_to(p)
		prev = p
		
func curve_to_x(l: float) -> float:
	l = clampf(l, 0.0, bump_len[bump_len.size() - 1])
	var i := bump_len.bsearch(l)  # first index with lengths[i] >= s
	if i <= 0:
		return bump_x[0]
	var t := inverse_lerp(bump_len[i - 1], bump_len[i], l)
	return lerpf(bump_x[i - 1], bump_x[i], t)

## Retourne la dérivée exacte de bump(x).
func dbump(x: float) -> float:
	if absf(x) >= 1.0:
		return 0.0
	return ((-2.0 * x) / ((1.0 - x * x) ** 2)) * bump(x)

## Braque selon la dérivée de bump au point x, avec une hauteur relative height (S du mode fast).
func curve_steer_s(x: float, delta: float, invert: bool, height: float) -> void:
	var angle := height * dbump(x) / MAX_DBUMP * MAX_STEER_RAD
	if invert:
		angle = -angle
	# Même vitesse de volant que le suivi de ligne : S moins sec pour la bille (S_LENGTH allongé en conséquence).
	steer(clampf(angle, -MAX_STEER_RAD, MAX_STEER_RAD), delta, LINE_STEER_RATE)

## Retourne la longueur nominale en m d'un S (calibrée sur le robot).
func s_length() -> float:
	return S_LENGTH

func curve_steer(x: float, epsilon: float, delta: float, invert: bool, scaling: float, max_steer: float) -> float:
	var derivative = scaling * (bump(x+epsilon) - bump(x)) / epsilon
	var angle = derivative / MAX_BUMP_SLOPE * max_steer
	if (invert):
		angle = clampf(-angle, -max_steer, max_steer)
	else:
		angle = clampf(angle, -max_steer, max_steer)
	steer(angle, delta)
	return angle

## Calcule la taille et l'amplitude du S adaptatif pour atteindre l'écart visé avant l'obstacle.
func start_adaptive_avoid() -> void:
	var target_offset := OBSTACLE_HALF_WIDTH + CAR_HALF_WIDTH + AVOID_MARGIN
	adaptive_bump_scaling = AVOID_AMPLITUDE
	adaptive_scale = sqrt(target_offset / (AVOID_GAIN * adaptive_bump_scaling))
	var avoid_length := AVOID_LENGTH_RATIO * adaptive_scale
	if PRESET == "fast" or PRESET == "slow":
		avoid_length = S_ADVANCE_RATIO * s_length()
	var gap := avoid_scale - avoid_length
	pass_length = maxf(gap - S_RETURN_LEAD * avoid_length + 2.0 * OBSTACLE_HALF_WIDTH + CAR_LENGTH + AVOID_MARGIN, 0.0)
	print("S adaptatif : distance=%.3f taille=%.3f longueur=%.3f passe=%.3f ecart=%.3f" % [avoid_scale, adaptive_scale, avoid_length, pass_length, target_offset])
	distance_x = -BUMP_START
	distance_curve = 0.0
	pass_odo = 0.0
	rejoin_timer = REJOIN_TIME

## Retourne la vitesse réelle en m/s produite par une vitesse commandée, selon la calibration mesurée de chaque sens.
func real_speed(commanded: float) -> float:
	return calibrated_speed(commanded) * speed_ratio

## Retourne la vitesse réelle selon la calibration mesurée, sans le facteur de batterie.
func calibrated_speed(commanded: float) -> float:
	var percent := absf(speed_to_motor_percent(commanded))
	if commanded >= 0.0:
		return maxf(percent - FWD_DEADBAND_PERCENT, 0.0) * FWD_MPS_PER_PERCENT
	return -maxf(percent - REV_DEADBAND_PERCENT, 0.0) * REV_MPS_PER_PERCENT

## Retourne la distance calibrée (sans facteur de batterie) parcourue jusqu'à age secondes avant maintenant.
func calibrated_odometry_at(age: float) -> float:
	var t0 := clock - age
	for i in range(travel_times.size() - 1, -1, -1):
		if travel_times[i] <= t0:
			return cal_values[i]
	if cal_values.is_empty():
		return 0.0
	return cal_values[0]

## Compare la distance ultrason à l'odométrie calibrée (décalée du retard du capteur) ; speed_ratio n'est retenu que pendant une approche d'obstacle confirmée.
func record_speed_sample(distance: float) -> void:
	var usable := (current_state == STATE_NORMAL or current_state == STATE_WALL_DETECTED or current_state == STATE_REVERSE) \
		and absf(steering_angle) < deg_to_rad(15.0) and distance < 1.2
	if not usable:
		ratio_odo.clear()
		ratio_values.clear()
		ratio_candidate = -1.0
		return
	ratio_odo.append(calibrated_odometry_at(RAW_DELAY))
	ratio_values.append(distance)
	var n := ratio_odo.size()
	if n < 10 or absf(ratio_odo[n - 1] - ratio_odo[0]) < 0.10:
		return
	var mean_o := 0.0
	var mean_d := 0.0
	for i in range(n):
		mean_o += ratio_odo[i]
		mean_d += ratio_values[i]
	mean_o /= n
	mean_d /= n
	var num := 0.0
	var den := 0.0
	for i in range(n):
		num += (ratio_odo[i] - mean_o) * (ratio_values[i] - mean_d)
		den += (ratio_odo[i] - mean_o) * (ratio_odo[i] - mean_o)
	if den > 0.0:
		ratio_candidate = clampf(-num / den, 0.7, 1.2)
		if current_state != STATE_NORMAL:
			speed_ratio = ratio_candidate

## Retourne la distance réelle parcourue pendant un freinage de la vitesse commandée jusqu'à 0 à la décélération donnée.
func real_brake_travel(commanded: float, decel: float) -> float:
	var v := absf(commanded)
	var direction := signf(commanded)
	var travel := 0.0
	var step := 0.005
	while v > 0.005:
		travel += absf(real_speed(direction * v)) * step
		v -= decel * step
	return travel

## Enregistre la distance parcourue depuis le départ pour l'image courante.
func update_travel(delta: float) -> void:
	clock += delta
	travel_total += real_speed(current_speed) * delta
	cal_total += calibrated_speed(current_speed) * delta
	travel_times.append(clock)
	travel_values.append(travel_total)
	cal_values.append(cal_total)
	while travel_times.size() > 1 and travel_times[0] < clock - 2.0:
		travel_times.remove_at(0)
		travel_values.remove_at(0)
		cal_values.remove_at(0)

## Retourne la distance parcourue vers l'avant depuis age secondes.
func travelled_since(age: float) -> float:
	var t0 := clock - age
	for i in range(travel_times.size() - 1, -1, -1):
		if travel_times[i] <= t0:
			return travel_total - travel_values[i]
	if travel_values.is_empty():
		return 0.0
	return travel_total - travel_values[0]

## Retourne la distance actuelle estimée à partir de la mesure filtrée, -1.0 si aucune.
func estimate_distance(filtered: float) -> float:
	if filtered < 0.0:
		return -1.0
	return filtered - travelled_since(clock - sample_clock + SENSOR_LATENCY)

## Retourne le BUMP_SCALING adapté à la distance d'arrêt donnée.
func compute_bump_scaling(stop_distance: float) -> float:
	if stop_distance <= DIST_THRESHOLD:
		return 3.0
	return 0.3 * pow(stop_distance, -1.47)

## Ouvre le fichier CSV de log à côté de l'exécutable.
func open_log() -> void:
	var stamp := Time.get_datetime_string_from_system().replace(":", "-")
	var path := OS.get_executable_path().get_base_dir().path_join("run_%s.csv" % stamp)
	log_file = FileAccess.open(path, FileAccess.WRITE)
	if log_file:
		log_file.store_line("t,state,raw_dist,filt_dist,speed,target_speed,motor_pct,steer_deg,curve_timer,rejoin_timer,s0,s1,s2,s3,s4,est_dist,rtt_ms,proc_ms,speed_ratio,line_pos,PARAMS:STOP=%s;LAT=%s;REVLAT=%s;WIN=%s;MAXPCT=%s;OFFSET=%s;BRAKE=%s;BRAKEMAX=%s;HOLD=%s;REV=%s;FWD=%s/%s;REVCAL=%s/%s" % [STOP_DISTANCE, SENSOR_LATENCY, REVERSE_LATENCY, FILTER_WINDOW, MAX_MOTOR_PERCENT, ULTRASONIC_OFFSET, BRAKE_DECEL, BRAKE_MAX_DECEL, STOP_HOLD_TIME, REVERSE_DISTANCE, FWD_MPS_PER_PERCENT, FWD_DEADBAND_PERCENT, REV_MPS_PER_PERCENT, REV_DEADBAND_PERCENT])

## Retourne l'âge en ms de la commande à laquelle correspond la dernière réponse du pont, -1 si inconnue.
func command_age_ms() -> float:
	var echo := float(fsm.data_received.get("echo", -1.0))
	if echo < 0.0:
		return -1.0
	return Time.get_ticks_msec() - echo

## Écrit une ligne de log pour l'image courante.
func write_log(delta: float, target_speed: float, filtered: float, estimated: float, sensors: PackedByteArray) -> void:
	log_time += delta
	if log_file == null:
		return
	log_file.store_line("%.3f,%d,%.3f,%.3f,%.4f,%.4f,%d,%.1f,%.2f,%.2f,%d,%d,%d,%d,%d,%.3f,%.0f,%.1f,%.3f,%.2f" % [log_time, current_state, float(fsm.data_received["ultrasonic_distance"]), filtered, current_speed, target_speed, speed_to_motor_percent(current_speed), rad_to_deg(steering_angle), curve_timer, rejoin_timer, sensors[0], sensors[1], sensors[2], sensors[3], sensors[4], estimated, command_age_ms(), float(fsm.data_received.get("proc_ms", -1.0)), speed_ratio, -9.0 if is_inf($LineFollower.last_line_position) else $LineFollower.last_line_position])
	log_frame += 1
	if log_frame % 30 == 0:
		log_file.flush()

## Retourne le pourcentage moteur qui donne la vitesse réelle demandée en m/s.
func speed_to_motor_percent(speed: float) -> int:
	if absf(speed) < 0.005:
		return 0
	var percent := absf(speed) / MOTOR_MPS_PER_PERCENT + MOTOR_DEADBAND_PERCENT
	return int(signf(speed) * roundf(minf(percent, MAX_MOTOR_PERCENT)))

func _ready() -> void:
	var arguments = {}
	for argument in OS.get_cmdline_user_args():
		if argument.contains("="):
			var key_value = argument.split("=")
			arguments[key_value[0].trim_prefix("--")] = key_value[1]
	PRESET = arguments["PRESET"]
	MAX_STEER_DEG = float(arguments["MAX_STEERING_DEGREES"])
	STOP_DISTANCE = float(arguments["STOP_DISTANCE"])
	DETECTION_FACTOR = float(arguments["DETECTION_FACTOR"])
	DIST_THRESHOLD = float(arguments["DISTANCE_THRESHOLD"])
	REVERSE_DISTANCE = float(arguments["REVERSE_DISTANCE"])
	BUMP_SCALING = float(arguments["BUMP_SCALING"])
	SENSOR_OFFSET = float(arguments["SENSOR_OFFSET"])
	ACCEL_FACTOR = float(arguments["ACCEL_FACTOR"])
	PID_WEIGHT_FACTOR = float(arguments["PID_WEIGHT_FACTOR"])
	BUMP_START = float(arguments["BUMP_START_OFFSET"])
	FILTER_TYPE = arguments["FILTER_TYPE"]
	FILTER_WINDOW = int(arguments["FILTER_WINDOW"])
	MOTOR_MPS_PER_PERCENT = float(arguments["MOTOR_MPS_PER_PERCENT"])
	MOTOR_DEADBAND_PERCENT = float(arguments["MOTOR_DEADBAND_PERCENT"])
	MAX_MOTOR_PERCENT = float(arguments["MAX_MOTOR_PERCENT"])
	SENSOR_LATENCY = float(arguments["SENSOR_LATENCY"])
	REVERSE_LATENCY = float(arguments["REVERSE_LATENCY"])
	STOP_HOLD_TIME = float(arguments["STOP_HOLD_TIME"])
	OBSTACLE_HALF_WIDTH = float(arguments["OBSTACLE_HALF_WIDTH"])
	CAR_HALF_WIDTH = float(arguments["CAR_HALF_WIDTH"])
	CAR_LENGTH = float(arguments["CAR_LENGTH"])
	AVOID_MARGIN = float(arguments["AVOID_MARGIN"])
	AVOID_GAIN = float(arguments["AVOID_GAIN"])
	AVOID_LENGTH_RATIO = float(arguments["AVOID_LENGTH_RATIO"])
	AVOID_MAX_STEER_DEG = float(arguments["AVOID_MAX_STEERING_DEGREES"])
	REJOIN_SPEED_FACTOR = float(arguments["REJOIN_SPEED_FACTOR"])
	REJOIN_TIME = float(arguments["REJOIN_TIME"])
	LINE_STEER_RATE = float(arguments["LINE_STEER_RATE"])
	CURVE_SPEED_FACTOR = float(arguments["CURVE_SPEED_FACTOR"])
	CURVE_SLOW_TIME = float(arguments["CURVE_SLOW_TIME"])
	END_DECEL_FACTOR = float(arguments["END_DECEL_FACTOR"])
	AVOID_AMPLITUDE = float(arguments["AVOID_AMPLITUDE"])
	SEARCH_STEER_DEG = float(arguments["SEARCH_STEER_DEG"])
	ULTRASONIC_OFFSET = float(arguments.get("ULTRASONIC_OFFSET", "0.0"))
	BRAKE_MAX_DECEL = float(arguments.get("BRAKE_MAX_DECEL", "0.29"))
	BRAKE_DECEL = float(arguments.get("BRAKE_DECEL", "0.20"))
	MAX_REVERSE_TRAVEL = float(arguments.get("MAX_REVERSE_TRAVEL", "0.25"))
	END_LINE_SENSORS = int(arguments.get("END_LINE_SENSORS", "4"))
	CURVE_LEN_SCALING = float(arguments.get("CURVE_LEN_SCALING", "1.0"))
	S_LENGTH = float(arguments.get("S_LENGTH", "0.68"))
	S_ADVANCE_RATIO = float(arguments.get("S_ADVANCE_RATIO", "0.61"))
	S_RETURN_LEAD = float(arguments.get("S_RETURN_LEAD", "0.25"))
	AVOID_LEFT = arguments.get("AVOID_LEFT", "false") == "true"
	FWD_MPS_PER_PERCENT = float(arguments.get("FWD_MPS_PER_PERCENT", "0.0076"))
	FWD_DEADBAND_PERCENT = float(arguments.get("FWD_DEADBAND_PERCENT", "13.6"))
	REV_MPS_PER_PERCENT = float(arguments.get("REV_MPS_PER_PERCENT", "0.0068"))
	REV_DEADBAND_PERCENT = float(arguments.get("REV_DEADBAND_PERCENT", "12.9"))
	LINE_FOLLOWER_KP = float(arguments.get("LINE_FOLLOWER_KP", "0.25"))
	LINE_FOLLOWER_KI = float(arguments.get("LINE_FOLLOWER_KI", "0.1"))
	LINE_FOLLOWER_KD = float(arguments.get("LINE_FOLLOWER_KD", "0.002"))
	LINE_FOLLOWER_OUTER_WEIGHT = float(arguments.get("LINE_FOLLOWER_OUTER_WEIGHT", "2.5"))
	LINE_FOLLOWER_INNER_WEIGHT = float(arguments.get("LINE_FOLLOWER_INNER_WEIGHT", "0.5"))
	LINE_ANALOG = arguments.get("LINE_ANALOG", "false") == "true"
	REJOIN_MAX_STEER_DEG = float(arguments.get("REJOIN_MAX_STEER_DEG", "52"))

	AUTO_BUMP_SCALING = arguments["AUTO_BUMP_SCALING"] == "true"
	if AUTO_BUMP_SCALING:
		BUMP_SCALING = compute_bump_scaling(STOP_DISTANCE)
	else:
		BUMP_SCALING = float(arguments["BUMP_SCALING"])
	
	MAX_STEER_RAD = deg_to_rad(MAX_STEER_DEG)
	AVOID_MAX_STEER_RAD = deg_to_rad(AVOID_MAX_STEER_DEG)
	MAX_ACCELERATION = 0.733689396 * ACCEL_FACTOR
	MAX_SPEED = MOTOR_MPS_PER_PERCENT * (MAX_MOTOR_PERCENT - MOTOR_DEADBAND_PERCENT)
	
	bump_table()
	open_log()

func _physics_process(delta: float) -> void:
	var sensors: PackedByteArray = fsm.data_received["line_follower"]
	var target_speed := clampf(SPEED_MPS, -MAX_SPEED, MAX_SPEED)
	update_travel(delta)
	var ultrasonic_distance = get_ultrasonic_distance()
	var estimated_distance := estimate_distance(ultrasonic_distance)

	if current_state == STATE_NORMAL:
		if not all_lines_detected():
			left_start_line = true
		elif left_start_line:
			current_state = STATE_END
			var run_time := clock - run_start
			print("DUREE DU PARCOURS : %.2f s" % run_time)
			if log_file:
				log_file.store_line("# DUREE_PARCOURS=%.2f" % run_time)
				log_file.flush()

	match current_state:
		STATE_START:
			target_speed = 0.0
			if all_lines_detected():
				left_start_line = false
				run_start = clock
				current_state = STATE_NORMAL

		STATE_END:
			target_speed = 0.0
			steer(0.0, delta)

		STATE_NORMAL:
			$LineFollower.update_line_following(sensors, delta)
			if left_start_line and (sensors[0] != 0 or sensors[4] != 0):
				curve_timer = CURVE_SLOW_TIME
			if target_speed > 0.0 and estimated_distance >= 0.0:
				var room := estimated_distance - STOP_DISTANCE
				var brake_dist := current_speed * current_speed / (2.0 * BRAKE_DECEL)
				if room <= brake_dist + DETECTION_MARGIN:
					current_state = STATE_WALL_DETECTED
					if ratio_candidate > 0.0:
						speed_ratio = ratio_candidate

		STATE_WALL_DETECTED:
			$LineFollower.update_line_following(sensors, delta)
			if ultrasonic_distance < 0.0 and not wall_braking:
				current_state = STATE_NORMAL
			else:
				var stopping_room := maxf(estimated_distance - STOP_DISTANCE, 0.0)
				if wall_braking or stopping_room <= current_speed * current_speed / (2.0 * BRAKE_MAX_DECEL):
					wall_braking = true
					target_speed = 0.0
					if absf(current_speed) < 0.01 and wait_until_stopped(delta):
						wall_braking = false
						reverse_odo = 0.0
						reverse_start_distance = estimated_distance
						current_state = STATE_REVERSE
				else:
					target_speed = minf(maxf(SPEED_MPS, 0.0), sqrt(2.0 * BRAKE_DECEL * stopping_room))

		STATE_AVOID:
			target_speed = maxf(SPEED_MPS, 0.0)
			if (current_speed > 0):
				distance_curve += current_speed * delta
			distance_x = curve_to_x((distance_curve-SENSOR_OFFSET)*BUMP_START/(maxf(STOP_DISTANCE, DIST_THRESHOLD)))
			curve_steer(distance_x, 0.0001, delta, false, BUMP_SCALING, MAX_STEER_RAD)
			if distance_x >= BUMP_START:
				match PRESET:
					"safe":
						current_state = STATE_GET_BACK_SOFT
					"normal":
						current_state = STATE_GET_BACK_SOFT
					"fast":
						current_state = STATE_GET_BACK_FAST
				distance_x = -BUMP_START
				distance_curve = 0.0
				
		STATE_REVERSE:
			if line_detected():
				$LineFollower.update_line_following(sensors, delta, -1.0)
			else:
				steer(0.0, delta)
			reverse_odo += absf(real_speed(current_speed)) * delta
			var brake_dist := real_brake_travel(current_speed, MAX_ACCELERATION)
			var reverse_done: bool
			var reverse_target := minf(REVERSE_DISTANCE, MAX_REVERSE_TRAVEL)
			if estimated_distance >= 0.0 and reverse_start_distance >= 0.0:
				reverse_done = estimated_distance - reverse_start_distance + brake_dist >= reverse_target
			else:
				reverse_done = reverse_odo + brake_dist >= reverse_target
			if reverse_braking or reverse_done:
				reverse_braking = true
				target_speed = 0.0
				if is_zero_approx(current_speed) and wait_until_stopped(delta):
					reverse_braking = false
					avoid_scale = estimated_distance if estimated_distance >= 0.0 else STOP_DISTANCE + REVERSE_DISTANCE
					if PRESET == "fast" or PRESET == "slow":
						start_adaptive_avoid()
						distance_curve = -BUMP_START
						current_state = STATE_AVOID_S
					else:
						current_state = STATE_AVOID
			else:
				target_speed = minf(-SPEED_MPS, 0.0)
		
		STATE_GET_BACK_SOFT:
			target_speed = maxf(SPEED_MPS, 0.0)
			if (current_speed > 0):
				distance_curve += current_speed * delta
			distance_x = curve_to_x((distance_curve-SENSOR_OFFSET)*BUMP_START/(maxf(STOP_DISTANCE, DIST_THRESHOLD)))
			curve_steer(distance_x, 0.0001, delta, true, BUMP_SCALING, MAX_STEER_RAD)
			if distance_x >= BUMP_START or line_detected():
				current_state = STATE_NORMAL
				steer(0, delta)
				distance_x = -BUMP_START
				distance_curve = 0.0
			
		STATE_AVOID_ADAPTIVE:
			target_speed = maxf(SPEED_MPS, 0.0)
			if current_speed > 0:
				distance_curve += current_speed * delta
			distance_x = curve_to_x(distance_curve * BUMP_START / adaptive_scale)
			curve_steer(distance_x, 0.0001, delta, false, adaptive_bump_scaling, AVOID_MAX_STEER_RAD)
			if distance_x >= BUMP_START:
				distance_x = -BUMP_START
				distance_curve = 0.0
				pass_odo = 0.0
				rejoin_timer = REJOIN_TIME
				current_state = STATE_PASS

		STATE_PASS:
			target_speed = maxf(SPEED_MPS, 0.0)
			steer(0.0, delta, LINE_STEER_RATE)
			if PRESET == "fast" or PRESET == "slow":
				pass_odo += absf(real_speed(current_speed)) * delta
			else:
				pass_odo += absf(current_speed) * delta
			if pass_odo >= pass_length:
				if PRESET == "fast" or PRESET == "slow":
					distance_curve = -BUMP_START
					current_state = STATE_GET_BACK_S
				else:
					current_state = STATE_GET_BACK_ADAPTIVE

		STATE_AVOID_S:
			target_speed = maxf(SPEED_MPS, 0.0)
			if current_speed < 0.95 * REJOIN_SPEED_FACTOR * MAX_SPEED:
				steer(0.0, delta)
			else:
				distance_curve += absf(real_speed(current_speed)) * delta * 2.0 * BUMP_START / s_length()
				curve_steer_s(distance_curve, delta, AVOID_LEFT, BUMP_SCALING)
			if distance_curve >= BUMP_START:
				pass_odo = 0.0
				rejoin_timer = REJOIN_TIME
				current_state = STATE_PASS

		STATE_GET_BACK_S:
			target_speed = maxf(SPEED_MPS, 0.0)
			distance_curve += absf(real_speed(current_speed)) * delta * 2.0 * BUMP_START / s_length()
			curve_steer_s(distance_curve, delta, not AVOID_LEFT, BUMP_SCALING)
			# Passe la main quand la ligne atteint le centre de la barre (côté opposé au contournement),
			# quand elle disparaît après avoir été vue (entre deux capteurs : recherche douce), ou à la fin du S.
			var line_centered: bool = sensors[2] != 0 or (sensors[1] != 0 or sensors[0] != 0 if AVOID_LEFT else sensors[3] != 0 or sensors[4] != 0)
			var line_passed := return_line_seen and not line_detected()
			if line_detected():
				return_line_seen = true
			if line_centered or line_passed or distance_curve >= BUMP_START:
				current_state = STATE_NORMAL if line_detected() else STATE_SEARCH_LINE
				$LineFollower.reset_state()
				distance_curve = -BUMP_START
				return_line_seen = false

		STATE_GET_BACK_ADAPTIVE:
			target_speed = maxf(SPEED_MPS, 0.0)
			if current_speed > 0:
				distance_curve += current_speed * delta
			distance_x = curve_to_x(distance_curve * BUMP_START / adaptive_scale)
			curve_steer(distance_x, 0.0001, delta, true, adaptive_bump_scaling, AVOID_MAX_STEER_RAD)
			if line_detected():
				current_state = STATE_NORMAL
				steer(0, delta)
				distance_x = -BUMP_START
				distance_curve = 0.0
			elif distance_x >= BUMP_START:
				current_state = STATE_SEARCH_LINE
				distance_x = -BUMP_START
				distance_curve = 0.0

		STATE_SEARCH_LINE:
			target_speed = maxf(SPEED_MPS, 0.0)
			# Cherche la ligne du côté opposé au contournement.
			steer(deg_to_rad(SEARCH_STEER_DEG) if AVOID_LEFT else -deg_to_rad(SEARCH_STEER_DEG), delta)
			if line_detected():
				current_state = STATE_NORMAL
				$LineFollower.reset_state()

		STATE_GET_BACK_FAST:
			target_speed = maxf(SPEED_MPS, 0.0)
			steer(-asin(WHEELBASE / (STOP_DISTANCE - tire_width / 2.0)), delta)
			if line_detected():
				current_state = STATE_NORMAL
				

	if curve_timer > 0.0:
		target_speed = clampf(target_speed, -CURVE_SPEED_FACTOR * MAX_SPEED, CURVE_SPEED_FACTOR * MAX_SPEED)
		curve_timer -= delta
	if rejoin_timer > 0.0:
		target_speed = clampf(target_speed, -REJOIN_SPEED_FACTOR * MAX_SPEED, REJOIN_SPEED_FACTOR * MAX_SPEED)
		if current_state == STATE_NORMAL:
			rejoin_timer -= delta
	target_speed = clampf(target_speed, -MAX_SPEED, MAX_SPEED)
	target_speed = clampf(target_speed, -max_turn_speed(), max_turn_speed())
	# Budget d'accélération partagé (bille) : en virage, l'accélération latérale réduit celle disponible pour freiner/accélérer.
	var lateral_accel := current_speed * current_speed * absf(tan(steering_angle)) / WHEELBASE
	var accel_limit := maxf(sqrt(maxf(MAX_ACCELERATION * MAX_ACCELERATION - lateral_accel * lateral_accel, 0.0)), MIN_LONG_ACCEL)
	if current_state == STATE_END:
		accel_limit *= END_DECEL_FACTOR
	elif current_state == STATE_WALL_DETECTED and target_speed < current_speed:
		accel_limit = maxf(accel_limit, BRAKE_MAX_DECEL)
	if current_state == STATE_NORMAL and target_speed > current_speed and current_speed >= 0.0:
		# Accélération progressive (bille) : la poussée monte de SPEEDUP_JERK m/s³ au lieu d'arriver d'un coup ; le freinage reste immédiat.
		var wanted_accel := minf(SPEEDUP_GAIN * (target_speed - current_speed), accel_limit)
		speedup_accel = minf(speedup_accel + SPEEDUP_JERK * delta, wanted_accel)
		current_speed = minf(current_speed + speedup_accel * delta, target_speed)
	else:
		speedup_accel = 0.0
		current_speed = move_toward(current_speed, target_speed, accel_limit * delta)

	for wheel in _wheels:
		wheel.set_angular_speed(current_speed / wheel.radius)

	if is_instance_valid(fsm):
		fsm.data_to_send["wheel_speed"] = speed_to_motor_percent(current_speed)
		fsm.data_to_send["steering_deg"] = rad_to_deg(steering_angle)
		fsm.data_to_send["t"] = Time.get_ticks_msec()

	write_log(delta, target_speed, ultrasonic_distance, estimated_distance, sensors)


	var turn_rate := current_speed * tan(steering_angle) / WHEELBASE
