extends VehicleBody3D

@export var MAX_STEER = 0.9
@export var ENGINE_POWER = 1000
@export var COAST_BRAKE = 1.0


@export var MAX_ACCELERATION_STRAIGHT = 0.7
@export var MAX_ACCELERATION_TURN = 1.0
@export var MIN_TURN_RADIUS = 0.12
@export var WHEELBASE = 0.15

func _ready() -> void:
	#continuous_cd = true
	pass

# Called every frame. 'delta' is the elapsed time since the previous frame.
func _process(delta: float) -> void:
	pass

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

func _physics_process(delta: float) -> void:
	steering = move_toward(steering, Input.get_axis("ui_right", "ui_left") * MAX_STEER, delta * 10)
	var throttle := Input.get_axis("ui_down", "ui_up")
	var acceleration_limit := get_max_acceleration()
	var drive_force := throttle * minf(ENGINE_POWER, mass * acceleration_limit)
	engine_force = drive_force
	brake = COAST_BRAKE if is_zero_approx(throttle) else 0.0
