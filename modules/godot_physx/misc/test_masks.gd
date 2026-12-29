extends SceneTree
## Run with --headless --script in a 3D project. No assets required.

const SPEED := 4.0
const EPSILON := 0.05

func _initialize() -> void:
	Engine.physics_ticks_per_second = 60
	_run.call_deferred()


func _body(layer: int, mask: int, position: Vector3, fixed: bool) -> PhysicsBody3D:
	var body: PhysicsBody3D
	if fixed:
		body = StaticBody3D.new()
	else:
		var rigid := RigidBody3D.new()
		rigid.gravity_scale = 0.0
		rigid.linear_damp_mode = RigidBody3D.DAMP_MODE_REPLACE
		body = rigid
	body.position = position
	body.collision_layer = layer
	body.collision_mask = mask
	var collider := CollisionShape3D.new()
	collider.shape = SphereShape3D.new()
	body.add_child(collider)
	root.add_child(body)
	return body


func _run() -> void:
	var cases: Array[Dictionary] = []
	for kind in ["rigid", "static", "moving", "mask", "layer", "fast", "oblique", "excepted"]:
		for mode in 4:
			var y := 4.0 * cases.size()
			var mask_a := 2 if mode & 1 else 0
			var mask_b := 1 if mode & 2 else 0
			var start := Vector3(-2.2 if kind == "fast" else -1.5, y, 0)
			var a := _body(1, mask_a, start, false) as RigidBody3D
			var b := _body(2, mask_b, Vector3(0, y + (0.35 if kind == "oblique" else 0.0), 0),
					kind == "static")
			var speed := 48.0 if kind == "fast" else SPEED
			a.linear_velocity = Vector3.RIGHT * speed
			match kind:
				"moving":
					a.freeze_mode = RigidBody3D.FREEZE_MODE_KINEMATIC
					a.freeze = true
				"fast":
					a.continuous_cd = true
				"mask":
					a.collision_mask = 2 - mask_a
					b.collision_mask = 1 - mask_b
				"layer":
					a.collision_layer = 4
					b.collision_layer = 8
				"excepted":
					a.add_collision_exception_with(b)
			cases.append({"a": a, "b": b, "kind": kind, "mode": mode, "speed": speed})

	for tick in 22:
		await physics_frame
		for c in cases:
			if c.kind == "moving":
				c.a.position.x += SPEED / 60.0
			if tick == 3 and c.kind == "mask":
				c.a.collision_mask = 2 if c.mode & 1 else 0
				c.b.collision_mask = 1 if c.mode & 2 else 0
			if tick == 3 and c.kind == "layer":
				c.a.collision_layer = 1
				c.b.collision_layer = 2

	var failed := false
	for c in cases:
		# Compare which bodies respond. Solvers may differ in the exact impulse.
		var a_reacts: bool = (c.mode & 1) != 0 and c.kind != "excepted"
		var b_reacts: bool = (c.mode & 2) != 0 and c.kind != "excepted"
		var a_bad: bool = c.kind != "moving" and (
				absf(c.a.linear_velocity.x - c.speed) > EPSILON) != a_reacts
		var b_bad: bool = c.kind != "static" and (absf(c.b.linear_velocity.x) > EPSILON) != b_reacts
		if a_bad or b_bad:
			push_error("Unexpected response for %s, mask bits %d" % [c.kind, c.mode])
			failed = true
	quit(1 if failed else 0)
