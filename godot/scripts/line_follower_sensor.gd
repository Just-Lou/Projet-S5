extends Node3D

@onready var car: Node = get_parent()

var integral := 0.0
var previous_error := 0.0
var filtered_error := 0.0
var last_output := 0.0
var last_raw_error := 0.0
var last_seen_outer := false
const LOST_ERROR_STEP := 1.0
const MAX_INTEGRAL := 2.0
const ERROR_TIME_CONSTANT := 0.08

# Called when the node enters the scene tree for the first time.
func _ready() -> void:
	pass # Replace with function body.

# Called every frame. 'delta' is the elapsed time since the previous frame.
func _process(delta: float) -> void:
	pass


## Braque selon l'écart à la ligne. Aucun capteur : si le dernier vu était au centre (ligne entre deux capteurs), garde l'écart ; si c'était un capteur extérieur, suppose la ligne juste au-delà ; direction = -1.0 en marche arrière.
func update_line_following(sensors: PackedByteArray, delta: float, direction: float = 1.0) -> void:
	var line_detected := false
	for sensor in sensors:
		if sensor:
			line_detected = true
			break

	var output := last_output
	var raw_error := 0.0
	var has_error := true
	if line_detected:
		raw_error = _compute_error(sensors)
		last_raw_error = raw_error
		last_seen_outer = sensors[0] or sensors[4]
	elif not last_seen_outer:
		raw_error = last_raw_error
	elif not is_zero_approx(last_raw_error):
		var limit: float = car.LINE_FOLLOWER_OUTER_WEIGHT + LOST_ERROR_STEP
		raw_error = clampf(last_raw_error + signf(last_raw_error) * LOST_ERROR_STEP, -limit, limit)
	else:
		has_error = false
	if has_error:
		var derivative := 0.0
		if delta > 0.0:
			var alpha := delta / (ERROR_TIME_CONSTANT + delta)
			filtered_error += alpha * (raw_error - filtered_error)
			integral = clampf(integral + filtered_error * delta, -MAX_INTEGRAL, MAX_INTEGRAL)
			derivative = (filtered_error - previous_error) / delta
		output = car.LINE_FOLLOWER_KP * filtered_error + car.LINE_FOLLOWER_KI * integral + car.LINE_FOLLOWER_KD * derivative
		previous_error = filtered_error
		last_output = output

	car.steer(direction * output, 0.0, car.LINE_STEER_RATE)


## Remet le suivi à zéro (reprise de la ligne après le contournement).
func reset_state() -> void:
	integral = 0.0
	previous_error = 0.0
	filtered_error = 0.0
	last_output = 0.0
	last_raw_error = 0.0
	last_seen_outer = false


func _compute_error(sensors: PackedByteArray) -> float:
	var weights = [-car.LINE_FOLLOWER_OUTER_WEIGHT, -car.LINE_FOLLOWER_INNER_WEIGHT, 0.0, car.LINE_FOLLOWER_INNER_WEIGHT, car.LINE_FOLLOWER_OUTER_WEIGHT]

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
