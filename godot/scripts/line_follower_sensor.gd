extends Node3D

@onready var car: Node = get_parent()

var kp := 0.35
var ki := 0.0
var kd := 0.003

var integral := 0.0
var previous_error := 0.0

# Called when the node enters the scene tree for the first time.
func _ready() -> void:
	pass # Replace with function body.

# Called every frame. 'delta' is the elapsed time since the previous frame.
func _process(delta: float) -> void:
	pass


## Braque selon l'écart à la ligne ; direction = -1.0 en marche arrière.
func update_line_following(sensors: PackedByteArray, delta: float, direction: float = 1.0) -> void:
	var error := _compute_error(sensors)

	integral += error * delta
	var derivative := (error - previous_error) / delta
	var output := kp * error + ki * integral + kd * derivative
	previous_error = error

	car.steer(direction * output, 0.0, car.LINE_STEER_RATE)


func _compute_error(sensors: PackedByteArray) -> float:
	var inner: float = car.LINE_INNER_WEIGHT
	var weights = [-2.5, -inner, 0.0, inner, 2.5]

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
