extends Node3D

@onready var car: Node = get_parent()

var kp := 0.25
var ki := 0.08
var kd := 0.003

var integral := 0.0
var previous_error := 0.0
var last_output := 0.0
const MAX_INTEGRAL := 2.0

# Called when the node enters the scene tree for the first time.
func _ready() -> void:
	pass # Replace with function body.

# Called every frame. 'delta' is the elapsed time since the previous frame.
func _process(delta: float) -> void:
	pass


## Braque selon l'écart à la ligne ; direction = -1.0 en marche arrière.
func update_line_following(sensors: PackedByteArray, delta: float, direction: float = 1.0) -> void:
	var line_detected := false
	for sensor in sensors:
		if sensor:
			line_detected = true
			break

	var output := last_output
	if line_detected:
		var error := _compute_error(sensors)
		integral = clampf(integral + error * delta, -MAX_INTEGRAL, MAX_INTEGRAL)
		var derivative := 0.0
		if delta > 0.0:
			derivative = (error - previous_error) / delta
		output = kp * error + ki * integral + kd * derivative
		previous_error = error
		last_output = output

	car.steer(direction * output, 0.0, car.LINE_STEER_RATE)


func _compute_error(sensors: PackedByteArray) -> float:
	var weights = [-2.5, -0.5, 0.0, 0.5, 2.5]

	var sum := 0.0
	var count := 0.0

	for i in range(5):
		if sensors[i]:
			sum += weights[i]
			count += 1.0

	if count == 0:
		# Ligne perdue
		return previous_error

	return sum / count
