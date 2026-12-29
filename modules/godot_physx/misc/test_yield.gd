# Run from a project using PhysX with --headless --script <path to this file>.
extends SceneTree

var failed := false


func _initialize() -> void:
	run.call_deferred()


func check(condition: bool, message: String) -> void:
	if not condition:
		push_error(message)
		failed = true


func ball(x: float, y: float, speed: float, yielding: bool) -> RigidBody3D:
	var body := RigidBody3D.new()
	body.position = Vector3(x, y, 0)
	body.gravity_scale = 0.0
	body.linear_damp_mode = RigidBody3D.DAMP_MODE_REPLACE
	body.linear_velocity = Vector3(speed, 0, 0)
	var shape := CollisionShape3D.new()
	shape.shape = SphereShape3D.new()
	body.add_child(shape)
	check(not PhysX.body_is_yielding(body.get_rid()), "Unexpected default")
	PhysX.body_set_yielding(body.get_rid(), yielding)
	root.add_child(body)
	return body


func run() -> void:
	var normal := ball(-1.5, 0, 4, false)
	var debris := ball(0, 0, 0, true)
	var peer := ball(-1.5, 3, 4, true)
	var other := ball(0, 3, 0, true)
	var restored := ball(-1.5, 6, 4, false)
	var target := ball(0, 6, 0, true)
	PhysX.body_set_yielding(target.get_rid(), false)
	# Recreate the actor before contact.
	root.remove_child(debris)
	root.add_child(debris)
	check(PhysX.body_is_yielding(debris.get_rid()), "Lost setting on space change")
	check(not PhysX.body_is_yielding(target.get_rid()), "Could not disable yielding")
	for step in 24:
		await physics_frame
	check(absf(normal.linear_velocity.x - 4.0) < 0.05, "Debris pushed back")
	check(debris.linear_velocity.x > 3.5, "Debris did not yield")
	check(peer.linear_velocity.x < 3.5 and other.linear_velocity.x > 0.5, "Peers did not interact")
	check(restored.linear_velocity.x < 3.5 and target.linear_velocity.x > 0.5, "Disable failed")
	quit(int(failed))
