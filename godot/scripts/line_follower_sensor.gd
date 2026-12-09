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
const ANALOG_FLOOR := 0.25
const ANALOG_LOST_THRESHOLD := 0.4
const ANALOG_PEAK := 0.5
var last_line_position := INF

# Called when the node enters the scene tree for the first time.
func _ready() -> void:
	pass # Replace with function body.

# Called every frame. 'delta' is the elapsed time since the previous frame.
func _process(delta: float) -> void:
	pass


## Braque selon l'écart à la ligne (position analogique si LINE_ANALOG). Aucun capteur : si le dernier vu était au centre (ligne entre deux capteurs), garde l'écart ; si c'était un capteur extérieur, suppose la ligne juste au-delà ; direction = -1.0 en marche arrière.
func update_line_following(sensors: PackedByteArray, delta: float, direction: float = 1.0) -> void:
	var line_detected := false
	var seen_error := 0.0
	var seen_outer := false
	# Hybride : le numérique décide si la ligne est vue et si elle est sortie par l'extérieur ;
	# l'analogique (si activé et valide) ne fait qu'affiner la position.
	var line_pos := _analog_position()
	var digital_seen := false
	for sensor in sensors:
		if sensor:
			digital_seen = true
			break
	if digital_seen:
		line_detected = true
		seen_outer = sensors[0] or sensors[4]
		# Capteur extérieur allumé (virage) : on garde le numérique, plus sûr ; sinon la position analogique.
		seen_error = _compute_error(sensors) if seen_outer or is_inf(line_pos) else _position_to_error(line_pos)
	elif not last_seen_outer and not is_inf(line_pos):
		# Ligne passée entre deux capteurs : l'analogique la voit encore.
		line_detected = true
		seen_error = _position_to_error(line_pos)
	last_line_position = line_pos

	var output := last_output
	var raw_error := 0.0
	var has_error := true
	if line_detected:
		raw_error = seen_error
		last_raw_error = raw_error
		last_seen_outer = seen_outer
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


## Indique si le suivi analogique est activé et que le pont envoie la noirceur des capteurs.
func _analog_enabled() -> bool:
	return car.LINE_ANALOG and car.fsm.data_received.has("line_darkness")


## Retourne la position continue de la ligne, de -2 (capteur 0) à 2 (capteur 4), ou INF si aucune ligne.
func _analog_position() -> float:
	if not _analog_enabled():
		return INF
	var darkness: Array = car.fsm.data_received["line_darkness"]
	var total := 0.0
	var weighted := 0.0
	var peak := 0.0
	for i in range(5):
		peak = maxf(peak, float(darkness[i]))
		var d := maxf(float(darkness[i]) - ANALOG_FLOOR, 0.0) / (1.0 - ANALOG_FLOOR)
		total += d
		weighted += (i - 2) * d
	# Une vraie ligne noircit franchement au moins un capteur : sinon c'est du bruit du sol.
	if total < ANALOG_LOST_THRESHOLD or peak < ANALOG_PEAK:
		return INF
	return weighted / total


## Convertit une position (en capteurs) en écart : linéaire jusqu'au capteur intermédiaire (INNER), puis jusqu'à l'extérieur (OUTER).
func _position_to_error(pos: float) -> float:
	var a := absf(pos)
	var inner: float = car.LINE_FOLLOWER_INNER_WEIGHT
	var outer: float = car.LINE_FOLLOWER_OUTER_WEIGHT
	var e := a * inner if a <= 1.0 else inner + (minf(a, 2.0) - 1.0) * (outer - inner)
	return signf(pos) * e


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
