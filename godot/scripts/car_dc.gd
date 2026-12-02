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
var STOP_TOLERANCE := 0.015
var MARBLE_ARM := 0.08

const REQUIRED_PARAMETERS := [
	"PRESET",
	"MAX_STEERING_DEGREES",
	"STOP_DISTANCE",
	"DETECTION_FACTOR",
	"DISTANCE_THRESHOLD",
	"REVERSE_DISTANCE",
	"BUMP_SCALING",
	"AUTO_BUMP_SCALING",
	"SENSOR_OFFSET",
	"ACCEL_FACTOR",
	"PID_WEIGHT_FACTOR",
	"BUMP_START_OFFSET",
	"FILTER_TYPE",
	"FILTER_WINDOW",
	"SENSOR_LATENCY",
	"REVERSE_LATENCY",
	"STOP_HOLD_TIME",
	"MARBLE_ARM",
	"MOTOR_MPS_PER_PERCENT",
	"MOTOR_DEADBAND_PERCENT",
	"MAX_MOTOR_PERCENT",
]

var MAX_BUMP_SLOPE := 0.7986

var STATE_NORMAL := 0
var STATE_WALL_DETECTED := 1
var STATE_AVOID := 2
var STATE_REVERSE := 3
var STATE_GET_BACK_SOFT := 4
var STATE_GET_BACK_FAST := 5
var STATE_START := 6
var STATE_END := 7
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
var stop_reference := -1.0
var left_start_line := false
var buffer: Array[float]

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

func steer(angle: float, delta: float = 0.0) -> void:
	var max_angle := deg_to_rad(MAX_STEER_DEG)
	requested_steering = clampf(angle, -max_angle, max_angle)
	if absf(current_speed) > 0.001:
		max_angle = minf(max_angle, atan(MAX_ACCELERATION * WHEELBASE / (current_speed * current_speed)))
	var target_angle := clampf(angle, -max_angle, max_angle)
	if delta <= 0.0:
		delta = get_physics_process_delta_time()
	var max_steer_rate := deg_to_rad(MAX_STEERING_SPEED_DEG_PER_SECOND)
	if absf(current_speed) > 0.001:
		var sec2 := 1.0 + tan(steering_angle) * tan(steering_angle)
		max_steer_rate = minf(max_steer_rate, MAX_ACCELERATION * WHEELBASE / (MARBLE_ARM * absf(current_speed) * sec2))
	var max_angle_change := max_steer_rate * delta
	steering_angle = move_toward(steering_angle, target_angle, max_angle_change)

## Indique si le robot est resté immobile STOP_HOLD_TIME secondes, l'ultrason ne devant pas varier de plus de STOP_TOLERANCE.
func wait_until_stopped(distance: float, delta: float) -> bool:
	if stop_timer == 0.0 or (distance >= 0.0 and stop_reference >= 0.0 and absf(distance - stop_reference) > STOP_TOLERANCE):
		stop_timer = 0.0
		stop_reference = distance
	stop_timer += delta
	if stop_timer < STOP_HOLD_TIME:
		return false
	stop_timer = 0.0
	stop_reference = -1.0
	return true

func line_detected() -> bool:
	# for sensor_value in $LineFollower/sensor_array.line_follower_array:
	for sensor_value in fsm.data_received["line_follower"]:
		if sensor_value != 0:
			return true
	return false

## Indique si tous les capteurs de ligne voient la ligne.
func all_lines_detected() -> bool:
	for sensor_value in fsm.data_received["line_follower"]:
		if sensor_value == 0:
			return false
	return true

## Retourne la distance ultrason filtrée sur les FILTER_WINDOW dernières mesures valides, -1.0 si aucune.
func get_ultrasonic_distance() -> float:
	var new_data = fsm.data_received["ultrasonic_distance"]
	if new_data >= 0.0:
		buffer.append(new_data)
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

func curve_steer(x: float, epsilon: float, delta: float, invert: bool) -> float:
	var derivative = BUMP_SCALING * (bump(x+epsilon) - bump(x)) / epsilon
	var angle = derivative / MAX_BUMP_SLOPE * MAX_STEER_RAD
	if (invert):
		angle = clampf(-angle, -MAX_STEER_RAD, MAX_STEER_RAD)
	else:
		angle = clampf(angle, -MAX_STEER_RAD, MAX_STEER_RAD)
	steer(angle, delta)
	return angle

## Retourne le BUMP_SCALING adapté à la distance d'arrêt donnée.
func compute_bump_scaling(stop_distance: float) -> float:
	if stop_distance <= DIST_THRESHOLD:
		return 3.0
	return 0.3 * pow(stop_distance, -1.47)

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
	var missing := REQUIRED_PARAMETERS.filter(func(key): return not arguments.has(key))
	if not missing.is_empty():
		printerr("Paramètres manquants dans parameters.txt : ", ", ".join(PackedStringArray(missing)))
		set_physics_process(false)
		get_tree().quit(1)
		return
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
	MARBLE_ARM = float(arguments["MARBLE_ARM"])
	AUTO_BUMP_SCALING = arguments["AUTO_BUMP_SCALING"] == "true"
	if AUTO_BUMP_SCALING:
		BUMP_SCALING = compute_bump_scaling(STOP_DISTANCE)
	else:
		BUMP_SCALING = float(arguments["BUMP_SCALING"])
	
	MAX_STEER_RAD = deg_to_rad(MAX_STEER_DEG)
	MAX_ACCELERATION = 0.733689396 * ACCEL_FACTOR
	MAX_SPEED = minf(sqrt(2.0 * STOP_DISTANCE * MAX_ACCELERATION), MOTOR_MPS_PER_PERCENT * (MAX_MOTOR_PERCENT - MOTOR_DEADBAND_PERCENT))
	
	bump_table()

func _physics_process(delta: float) -> void:
	var sensors: PackedByteArray = fsm.data_received["line_follower"]
	var target_speed := clampf(SPEED_MPS, -MAX_SPEED, MAX_SPEED)
	var ultrasonic_distance = get_ultrasonic_distance()

	if current_state == STATE_NORMAL:
		if not all_lines_detected():
			left_start_line = true
		elif left_start_line:
			current_state = STATE_END

	match current_state:
		STATE_START:
			target_speed = 0.0
			if all_lines_detected():
				left_start_line = false
				current_state = STATE_NORMAL

		STATE_END:
			target_speed = 0.0
			steer(0.0, delta)

		STATE_NORMAL:
			if line_detected():
				$LineFollower.update_line_following(sensors, delta)
			if target_speed > 0.0 and ultrasonic_distance >= 0.0 and ultrasonic_distance <= DETECTION_FACTOR * STOP_DISTANCE:
				current_state = STATE_WALL_DETECTED

		STATE_WALL_DETECTED:
			if line_detected():
				$LineFollower.update_line_following(sensors, delta)
			if ultrasonic_distance < 0.0 and not wall_braking:
				current_state = STATE_NORMAL
			else:
				var stopping_room := maxf(ultrasonic_distance - STOP_DISTANCE - absf(current_speed) * SENSOR_LATENCY, 0.0)
				if wall_braking or stopping_room <= 0.01:
					wall_braking = true
					target_speed = 0.0
					if absf(current_speed) < 0.01 and wait_until_stopped(ultrasonic_distance, delta):
						wall_braking = false
						reverse_odo = 0.0
						current_state = STATE_REVERSE
				else:
					target_speed = minf(maxf(SPEED_MPS, 0.0), sqrt(2.0 * MAX_ACCELERATION * stopping_room))

		STATE_AVOID:
			target_speed = maxf(SPEED_MPS, 0.0)
			if (current_speed > 0):
				distance_curve += current_speed * delta
			distance_x = curve_to_x((distance_curve-SENSOR_OFFSET)*BUMP_START/(maxf(STOP_DISTANCE, DIST_THRESHOLD)))
			curve_steer(distance_x, 0.0001, delta, false)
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
			reverse_odo += absf(current_speed) * delta
			var brake_dist: float = current_speed * current_speed / (2.0 * MAX_ACCELERATION)
			var reverse_done: bool
			if ultrasonic_distance >= 0.0:
				reverse_done = ultrasonic_distance + absf(current_speed) * REVERSE_LATENCY + brake_dist >= STOP_DISTANCE + REVERSE_DISTANCE
			else:
				reverse_done = reverse_odo + brake_dist >= REVERSE_DISTANCE
			if reverse_odo + brake_dist >= REVERSE_ODO_LIMIT * REVERSE_DISTANCE:
				reverse_done = true
			if reverse_braking or reverse_done:
				reverse_braking = true
				target_speed = 0.0
				if is_zero_approx(current_speed) and wait_until_stopped(ultrasonic_distance, delta):
					reverse_braking = false
					current_state = STATE_AVOID
			else:
				target_speed = minf(-SPEED_MPS, 0.0)
		
		STATE_GET_BACK_SOFT:
			target_speed = maxf(SPEED_MPS, 0.0)
			if (current_speed > 0):
				distance_curve += current_speed * delta
			distance_x = curve_to_x((distance_curve-SENSOR_OFFSET)*BUMP_START/(maxf(STOP_DISTANCE, DIST_THRESHOLD)))
			curve_steer(distance_x, 0.0001, delta, true)
			if distance_x >= BUMP_START or line_detected():
				current_state = STATE_NORMAL
				steer(0, delta)
				distance_x = -BUMP_START
				distance_curve = 0.0
			
		STATE_GET_BACK_FAST:
			target_speed = maxf(SPEED_MPS, 0.0)
			steer(-asin(WHEELBASE / (STOP_DISTANCE - tire_width / 2.0)), delta)
			if line_detected():
				current_state = STATE_NORMAL
				

	target_speed = clampf(target_speed, -MAX_SPEED, MAX_SPEED)
	target_speed = clampf(target_speed, -max_turn_speed(), max_turn_speed())
	current_speed = move_toward(current_speed, target_speed, MAX_ACCELERATION * delta)

	for wheel in _wheels:
		wheel.set_angular_speed(current_speed / wheel.radius)

	if is_instance_valid(fsm):
		fsm.data_to_send["wheel_speed"] = speed_to_motor_percent(current_speed)
		fsm.data_to_send["steering_deg"] = rad_to_deg(steering_angle)


	var turn_rate := current_speed * tan(steering_angle) / WHEELBASE
