class_name WheelMotor
extends Node3D

@export_range(0.001, 1.0, 0.001) var radius:= 0.039

var angular_speed_rad_s := 0.0


func set_angular_speed(speed_rad_s: float) -> void:
	angular_speed_rad_s = speed_rad_s


func _physics_process(delta: float) -> void:
	rotate_object_local(Vector3.RIGHT, angular_speed_rad_s * delta)
