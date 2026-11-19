extends Node3D

# Last measured distance in meters. -1 if nothing detected.
var distance: float = -1.0

@onready var ray: RayCast3D = $RayCast3D

# Called every physics step.
func _physics_process(_delta: float) -> void:
	if ray.is_colliding():
		distance = ray.global_position.distance_to(ray.get_collision_point())
	else:
		distance = -1.0
	# print(distance)
