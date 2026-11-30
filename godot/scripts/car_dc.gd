extends RigidBody3D

@export_range(0.001, 1.0, 0.001) var WHEELBASE := 0.15
@export_range(1.0, 90.0, 1.0) var MAX_STEER_DEG := 35.0
var MAX_STEER_RAD = deg_to_rad(MAX_STEER_DEG)
# https://www.sunfounder.com/products/sg90-micro-digital-servo#:~:text=The%20maximum%20torque%20of%20the%20clutch%20gear%20digital,wire%2C%20brown%2C%20the%20ground%2C%20and%20red%2C%20the%20power.
@export var MAX_STEERING_SPEED_DEG_PER_SECOND := (60 / 0.14)

@export_range(-5.0, 5.0, 0.01) var SPEED_MPS := 0.5
@export var STOP_DISTANCE = 0.2
@export var MAX_ACCELERATION = 0.733689396

@onready var MAX_SPEED = sqrt(2.0 * STOP_DISTANCE * MAX_ACCELERATION)

var MAX_BUMP_SLOPE := 0.7986

var STATE_NORMAL := 0
var STATE_WALL_DETECTED := 1
var STATE_AVOID := 2
var STATE_GET_BACK := 3
var current_state := STATE_NORMAL

var current_speed: float = 0.0
var steering_angle := 0.0
var distance := -1.0
var tire_width := 0.027
var d_rest := 0.0

@onready var _wheels: Array[WheelMotor] = [
	$Visuals/wheel3 as WheelMotor,
	$Visuals/wheel as WheelMotor,
	$Visuals/wheel2 as WheelMotor,
	$Visuals/wheel4 as WheelMotor,
]
@onready var fsm: FiniteStateMachine = get_tree().root.find_child("NetworkFSM", true, false) as FiniteStateMachine


func move(speed: float) -> void:
	self.SPEED_MPS = speed


func steer(angle: float, delta: float = 0.0) -> void:
	var max_angle := deg_to_rad(MAX_STEER_DEG)
	var target_angle := clampf(angle, -max_angle, max_angle)
	if delta <= 0.0:
		delta = get_physics_process_delta_time()
	var max_angle_change := deg_to_rad(MAX_STEERING_SPEED_DEG_PER_SECOND) * delta
	steering_angle = move_toward(steering_angle, target_angle, max_angle_change)


func line_detected() -> bool:
	# for sensor_value in $LineFollower/sensor_array.line_follower_array:
	for sensor_value in fsm.data_received["line_follower"]:
		if sensor_value != 0:
			return true
	return false


func bump(x: float) -> float:
	if abs(x) >= 1.0:
		return 0.0
	return exp(-1.0 / (1.0 - x * x))


func curve_steer(x: float, epsilon: float, delta: float) -> float:
	var derivative = (bump(x+epsilon) - bump(x)) / epsilon
	var angle = derivative / MAX_BUMP_SLOPE * MAX_STEER_RAD
	angle = clampf(angle, -MAX_STEER_RAD, MAX_STEER_RAD)
	steer(angle, delta)
	return angle


func _physics_process(delta: float) -> void:
	var sensors: PackedByteArray = fsm.data_received["line_follower"]
	var target_speed := clampf(SPEED_MPS, -MAX_SPEED, MAX_SPEED)
	var forward: Vector3 = -$Visuals.global_basis.z
	forward.y = 0.0
	forward = forward.normalized()
	var actual_forward_speed := linear_velocity.dot(forward)

	match current_state:
		STATE_NORMAL:
			if line_detected():
				$LineFollower.update_line_following(sensors, delta)
			if target_speed > 0.0 and fsm.data_received["ultrasonic_distance"] >= 0.0 and fsm.data_received["ultrasonic_distance"] <= 2.0 * STOP_DISTANCE:
				current_state = STATE_WALL_DETECTED

		STATE_WALL_DETECTED:
			if fsm.data_received["ultrasonic_distance"] < 0.0:
				current_state = STATE_NORMAL
			else:
				var stopping_room := maxf(fsm.data_received["ultrasonic_distance"] - STOP_DISTANCE, 0.0)
				if absf(actual_forward_speed) < 0.01:
					current_state = STATE_AVOID
					d_rest = 0.0
					current_speed = 0.0
					target_speed = 0.0
				elif stopping_room <= 0.01:
					target_speed = 0.0
				else:
					target_speed = minf(maxf(SPEED_MPS, 0.0), sqrt(2.0 * MAX_ACCELERATION * stopping_room))


		STATE_AVOID:
			target_speed = maxf(SPEED_MPS, 0.0)
			distance += 0.5 * delta
			curve_steer(distance, 0.0001, delta)
			if distance >= 1.0:
				current_state = STATE_NORMAL
		STATE_GET_BACK:
			target_speed = maxf(SPEED_MPS, 0.0)
			steer(-asin(WHEELBASE / (STOP_DISTANCE - tire_width / 2.0)), delta)
			if line_detected():
				current_state = STATE_NORMAL

	current_speed = move_toward(current_speed, target_speed, MAX_ACCELERATION * delta)

	for wheel in _wheels:
		wheel.set_angular_speed(current_speed / wheel.radius)

	if is_instance_valid(fsm):
		var wheel_speed_command := 0
		if MAX_SPEED > 0.0:
			wheel_speed_command = roundi(clampf(current_speed / MAX_SPEED, -1.0, 1.0) * 100.0)
		fsm.data_to_send["wheel_speed"] = wheel_speed_command
		fsm.data_to_send["steering_deg"] = rad_to_deg(steering_angle)


	linear_velocity.x = forward.x * current_speed
	linear_velocity.z = forward.z * current_speed
	var turn_rate := current_speed * tan(steering_angle) / WHEELBASE
	angular_velocity = Vector3.UP * turn_rate
