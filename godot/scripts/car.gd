extends VehicleBody3D

@export var MAX_STEER_DEG = 45
var MAX_STEER_RAD = deg_to_rad(MAX_STEER_DEG)
@export var ENGINE_POWER = 300
@export var COAST_BRAKE = 1.0


@export var MAX_ACCELERATION_STRAIGHT = 0.733689396
@export var MAX_ACCELERATION_TURN = 0.1
@export var MIN_TURN_RADIUS = 0.12
@export var WHEELBASE = 0.15

var forward_motion_enabled := true


func get_turn_radius() -> float:
	var steering_angle := absf(steering)
	if is_zero_approx(steering_angle):
		return INF
	return maxf(WHEELBASE / tan(steering_angle), MIN_TURN_RADIUS)

func get_max_acceleration_straight() -> float:
	return MAX_ACCELERATION_STRAIGHT

func get_max_acceleration_turn(turn_radius: float) -> float:
	if turn_radius >= INF:
		return MAX_ACCELERATION_STRAIGHT
	var radius_factor := clampf(turn_radius / MIN_TURN_RADIUS, 0.0, 1.0)
	return MAX_ACCELERATION_TURN * radius_factor

func get_max_acceleration() -> float:
	return get_max_acceleration_turn(get_turn_radius())

func move_forward() -> void:
	forward_motion_enabled = true

func stop_car() -> void:
	forward_motion_enabled = false

func steer(angle: float) -> void:
	steering = clampf(angle, -MAX_STEER_RAD, MAX_STEER_RAD)

func line_detected() -> bool:
	for sensor_value in $LineFollower/sensor_array.line_follower_array:
		if sensor_value != 0:
			return true
	return false

func steer_from_sensors() -> void:
	var sensors: PackedByteArray = $LineFollower/sensor_array.line_follower_array

	if sensors[0] == 1 and sensors[4] == 0:
		steer(-MAX_STEER_RAD)
	elif sensors[1] == 1 and sensors[3] == 0:
		steer(-MAX_STEER_RAD / 2.0)
	elif sensors[4] == 1 and sensors[0] == 0:
		steer(MAX_STEER_RAD)
	elif sensors[3] == 1 and sensors[1] == 0:
		steer(MAX_STEER_RAD / 2.0)
	elif sensors[2] == 1:
		if steering != 0.0:
			steer(0.0) 
		pass
		



# ======================================== a ========================================

func _ready() -> void:
	#continuous_cd = true
	pass

# Called every frame. 'delta' is the elapsed time since the previous frame.
func _process(delta: float) -> void:
	pass

func _physics_process(delta: float) -> void:
	steer_from_sensors()
	var acceleration_limit := get_max_acceleration()

	if forward_motion_enabled and line_detected():
		engine_force = minf(ENGINE_POWER, mass * acceleration_limit)
	# else:
	# 	engine_force = 0.0
	# 	brake = COAST_BRAKE
