extends VehicleBody3D

@export var MAX_STEER_DEG = 45
var MAX_STEER_RAD = deg_to_rad(MAX_STEER_DEG)
# https://www.sunfounder.com/products/sg90-micro-digital-servo#:~:text=The%20maximum%20torque%20of%20the%20clutch%20gear%20digital,wire%2C%20brown%2C%20the%20ground%2C%20and%20red%2C%20the%20power.
@export var MAX_STEERING_SPEED_DEG_PER_SECOND := (60 / 0.14)
@export var ENGINE_POWER = 300
@export var COAST_BRAKE = 1.0


@export var MAX_ACCELERATION_STRAIGHT = 0.733689396
@export var MAX_ACCELERATION_TURN = 0.1
@export var MIN_TURN_RADIUS = 0.12
@export var WHEELBASE = 0.15
@export var STOP_DISTANCE = 0.2
var MAX_SPEED :float
var MAX_BUMP_SLOPE := 0.7986

var forward_motion_enabled := true

var STATE_NORMAL := 0
var STATE_WALL_DETECTED := 1
var STATE_AVOID := 2
var STATE_GET_BACK := 3
var current_state := STATE_NORMAL

var current_speed :float
var tire_width := 0.027
var distance := -1.0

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

func steer(angle: float, delta: float) -> void:
	var target_angle := clampf(angle, -MAX_STEER_RAD, MAX_STEER_RAD)
	var max_angle_change := deg_to_rad(MAX_STEERING_SPEED_DEG_PER_SECOND) * delta
	steering = move_toward(steering, target_angle, max_angle_change)

func line_detected() -> bool:
	for sensor_value in $LineFollower/sensor_array.line_follower_array:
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
	print(angle)
	angle = clampf(angle, -MAX_STEER_RAD, MAX_STEER_RAD)
	steer(angle, delta)
	return angle
	

# ======================================== a ========================================

func _ready() -> void:
	#continuous_cd = true
	MAX_SPEED = sqrt(2.0 * STOP_DISTANCE * MAX_ACCELERATION_STRAIGHT)

# Called every frame. 'delta' is the elapsed time since the previous frame.
func _process(delta: float) -> void:
	pass

func _physics_process(delta: float) -> void:
	var sensors: PackedByteArray = $LineFollower/sensor_array.line_follower_array
	var acceleration_limit := get_max_acceleration()
	
	match current_state:
		STATE_NORMAL:
			if line_detected():
				$LineFollower.update_line_following(sensors, delta)
				engine_force = minf(ENGINE_POWER, mass * acceleration_limit)
				if $UltrasoundSensor.distance != -1 and $UltrasoundSensor.distance <= 2 * STOP_DISTANCE:
					current_state = STATE_WALL_DETECTED
		STATE_WALL_DETECTED:
			var d_rest : float = $UltrasoundSensor.distance - STOP_DISTANCE
			if d_rest <= 0.01 or current_speed < 0.01:
				engine_force = 0
				brake = mass * MAX_ACCELERATION_STRAIGHT * get_physics_process_delta_time() / 4.0  # 4 roues
				current_state = STATE_AVOID
			else:
				var a := minf(current_speed**2 / (2.0 * d_rest), MAX_ACCELERATION_STRAIGHT)
				engine_force = -mass * a
		STATE_AVOID:
			'''
			brake = 0
			engine_force = -minf(ENGINE_POWER, mass * acceleration_limit/4)
			await get_tree().create_timer(1.5).timeout
			engine_force = minf(ENGINE_POWER, mass * acceleration_limit/4)
			await get_tree().create_timer(0.75).timeout
			engine_force = 0
			brake = COAST_BRAKE
			steer(asin(WHEELBASE/(STOP_DISTANCE - tire_width/2)), delta)
			engine_force = minf(ENGINE_POWER, mass * acceleration_limit/2)
			brake = 0
			await get_tree().create_timer(0.04).timeout
			current_state = STATE_GET_BACK
			'''
			brake = 0
			distance += 0.5 * delta
			curve_steer(distance, 0.0001, delta)
			engine_force = minf(ENGINE_POWER, 2 * mass * acceleration_limit / 3)
			if distance >= 1:
				current_state = STATE_NORMAL
		STATE_GET_BACK:
			steer(-asin(WHEELBASE/(STOP_DISTANCE - tire_width/2)), delta)
			engine_force = minf(ENGINE_POWER, mass * acceleration_limit/2)
			if line_detected():
				current_state = STATE_NORMAL
	
	
	# if forward_motion_enabled and line_detected():
			# $LineFollower.update_line_following(sensors, delta)
			# engine_force = minf(ENGINE_POWER, mass * acceleration_limit)
	# else:
	# 	engine_force = 0.0
	# 	brake = COAST_BRAKE
	
func _integrate_forces(state: PhysicsDirectBodyState3D) -> void:
	state.linear_velocity = state.linear_velocity.limit_length(MAX_SPEED)
	current_speed = state.linear_velocity.length()
