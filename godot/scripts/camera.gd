extends Node

@export var cameras: Array[Camera3D]=[]
var current_idx = 0
# Called when the node enters the scene tree for the first time.
func _ready() -> void:
	pass # Replace with function body.


# Called every frame. 'delta' is the elapsed time since the previous frame.
func _process(delta: float) -> void:
	pass
	
func update_cam():
	for i in range(cameras.size()):
		cameras[i].current = (i == current_idx)	


func _on_pressed() -> void:
	current_idx = (current_idx+1)% cameras.size()
	update_cam()
