extends Area3D


@export var line_follower_array: PackedByteArray = [0,0,0,0,0]

# Called when the node enters the scene tree for the first time.
func _ready():
	pass # Replace with function body.

# Called every frame. 'delta' is the elapsed time since the previous frame.
func _process(delta):
	pass

func _on_body_shape_entered(body_rid, body, body_shape_index, local_shape_index):	
	if _body_has_black_material(body) :
		line_follower_array[local_shape_index] = 1
	# print(line_follower_array)


func _on_body_shape_exited(body_rid, body, body_shape_index, local_shape_index):
	if _body_has_black_material(body):
		line_follower_array[local_shape_index] = 0


func _on_area_exited(area: Area3D) -> void:
	pass # Replace with function body.

func _body_has_black_material(body: Node) -> bool:
	var parent := body.get_parent()
	if parent == null:
		return false

	for node in parent.find_children("*", "MeshInstance3D", true, false):
		var mesh_instance := node as MeshInstance3D
		if mesh_instance.mesh == null:
			continue

		for surface_index in range(mesh_instance.mesh.get_surface_count()):
			var material := mesh_instance.get_active_material(surface_index)
			if material is StandardMaterial3D:
				var color: Color = material.albedo_color
				if color.r < 0.1 and color.g < 0.1 and color.b < 0.1:
					return true

	return false
