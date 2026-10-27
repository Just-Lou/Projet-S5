extends VehicleBody3D

@export var MAX_STEER = 0.9
@export var ENGINE_POWER = 100
@export var WHEEL_FRICTION_SLIP = 10.0

@onready var wheels: Array[VehicleWheel3D] = [
	$VehicleWheel3D_BR,
	$VehicleWheel3D_BL,
	$VehicleWheel3D_FR,
	$VehicleWheel3D_FL,
]
@onready var wheel_visuals: Array[Node3D] = [
	$VehicleWheel3D_BR/wheel3,
	$VehicleWheel3D_BL/wheel,
	$VehicleWheel3D_FR/wheel2,
	$VehicleWheel3D_FL/wheel4,
]


# Called when the node enters the scene tree for the first time.
func _ready() -> void:
	pass

# Called every frame. 'delta' is the elapsed time since the previous frame.
func _process(delta: float) -> void:
	pass

func _physics_process(delta: float) -> void:
	steering = move_toward(steering, Input.get_axis("ui_right", "ui_left") * MAX_STEER, delta * 10)
	engine_force = Input.get_axis("ui_down", "ui_up") * ENGINE_POWER
	
	
	
	for index in wheels.size():
		var wheel := wheels[index]
		var wheel_visual := wheel_visuals[index]
		wheel_visual.global_position = wheel.get_contact_point() + wheel.get_contact_normal() * wheel.wheel_radius
