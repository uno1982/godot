# Run from a project using PhysX with --headless --script <path to this file>.
extends SceneTree

var failed := false


func _initialize() -> void:
	run.call_deferred()


func check(condition: bool, message: String) -> void:
	if not condition:
		push_error(message)
		failed = true


func add_collider(node: CollisionObject3D, layer: int, count: int = 1) -> void:
	node.collision_layer = layer
	node.collision_mask = 0
	for i in count:
		var shape := CollisionShape3D.new()
		shape.shape = SphereShape3D.new()
		node.add_child(shape)
	root.add_child(node)


func run() -> void:
	var space := root.world_3d.space
	var body := RigidBody3D.new()
	body.gravity_scale = 0
	add_collider(body, 1, 2)
	var area := Area3D.new()
	add_collider(area, 2)
	var distant := StaticBody3D.new()
	distant.position.x = 10
	add_collider(distant, 1)
	add_collider(AnimatableBody3D.new(), 4)
	# Exercise multiple callback batches and a partial final batch.
	for i in 130:
		add_collider(StaticBody3D.new(), 8)
	await physics_frame
	await physics_frame
	var ids := PhysX.sphere_overlap_ids(space, Vector3.ZERO, 2.0)
	check(ids.size() == 132 and not ids.has(distant.get_instance_id()), "Wrong body count")
	check(ids.count(body.get_instance_id()) == 1, "Compound returned twice")
	var areas := PhysX.sphere_overlap_ids(space, Vector3.ZERO, 2.0, 2, true)
	check(areas.size() == 1 and areas.has(area.get_instance_id()), "Area filter")
	check(PhysX.sphere_overlap_ids(space, Vector3.ZERO, 2.0, 0).is_empty(), "Zero mask")
	var dynamic := PhysX.sphere_overlap_ids(space, Vector3.ZERO, 2.0, 15, true, true)
	check(dynamic.size() == 1 and dynamic.has(body.get_instance_id()), "Dynamic filter")
	quit(int(failed))
