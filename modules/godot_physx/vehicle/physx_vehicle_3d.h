/**************************************************************************/
/*  physx_vehicle_3d.h                                                    */
/**************************************************************************/
/*                         This file is part of:                          */
/*                             GODOT ENGINE                               */
/*                        https://godotengine.org                         */
/**************************************************************************/
/* Copyright (c) 2014-present Godot Engine contributors (see AUTHORS.md). */
/* Copyright (c) 2007-2014 Juan Linietsky, Ariel Manzur.                  */
/*                                                                        */
/* Permission is hereby granted, free of charge, to any person obtaining  */
/* a copy of this software and associated documentation files (the        */
/* "Software"), to deal in the Software without restriction, including    */
/* without limitation the rights to use, copy, modify, merge, publish,    */
/* distribute, sublicense, and/or sell copies of the Software, and to     */
/* permit persons to whom the Software is furnished to do so, subject to  */
/* the following conditions:                                              */
/*                                                                        */
/* The above copyright notice and this permission notice shall be         */
/* included in all copies or substantial portions of the Software.        */
/*                                                                        */
/* THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND,        */
/* EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF     */
/* MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. */
/* IN NO EVENT SHALL THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY   */
/* CLAIM, DAMAGES OR OTHER LIABILITY, WHETHER IN AN ACTION OF CONTRACT,   */
/* TORT OR OTHERWISE, ARISING FROM, OUT OF OR IN CONNECTION WITH THE      */
/* SOFTWARE OR THE USE OR OTHER DEALINGS IN THE SOFTWARE.                 */
/**************************************************************************/

#pragma once

#include "physx_vehicle_base_3d.h"
#include "physx_vehicle_engine_settings.h"

#include "core/math/vector3.h"
#include "core/templates/local_vector.h"
#include "scene/resources/curve.h"

class PhysXVehicleWheel3D;

// A real, PhysX-specific 4-wheel vehicle -- offers PxVehicle2 capability
// stock VehicleBody3D/VehicleWheel3D structurally can't (real engine torque
// response, Ackermann steering correction, a real slip-based tire friction
// curve), alongside (not replacing) this module's VehicleBody3D support.
// Wraps the same Vehicle4W/configure_vehicle4w() composition
// GodotPhysXVehicleProbe proved out headlessly (vehicle/godot_physx_vehicle4w.h)
// -- shared directly, not duplicated, since that layer is pure PxVehicle2
// composition with no project-specific behavior in it (unlike
// PhysXDestructible3D's probe, whose damage/fracture logic is genuinely
// node-specific and was deliberately duplicated instead).
//
// Node structure mirrors VehicleBody3D/VehicleWheel3D exactly, for a direct
// 1:1 comparison: a body node with a real CollisionShape3D (BoxShape3D only)
// child for the chassis, and exactly 4 PhysXVehicleWheel3D children for the
// wheels -- each wheel's own `position` is the suspension attachment
// hardpoint, so a MeshInstance3D child under it lines up with the real
// physics automatically instead of needing hand-guessed offsets (an earlier,
// flat-scalar-properties version of this node needed exactly that, and the
// offsets were wrong -- see the demo's own commit history).
//
// Owns its own PxRigidDynamic directly (via configure_vehicle4w), not a
// GodotPhysXBody3D -- PxVehicle2's own PxVehiclePhysXActorEndComponent writes
// wheel-shape local poses and rigid-body momentum straight onto the actor
// every tick, which needs raw actor/shape pointers, not the generic
// PhysicsServer3D RID abstraction.
class PhysXVehicle3D : public PhysXVehicleBase3D {
	GDCLASS(PhysXVehicle3D, PhysXVehicleBase3D);

	friend class PhysXVehicleWheel3D;
	LocalVector<PhysXVehicleWheel3D *> wheels;

public:
	// Engine drive: how the engine's torque is shared between the traction wheels. OPEN: evenly, whatever each wheel
	// does. LIMITED_SLIP: torque moves away from a wheel spinning faster than its partner (limited_slip_*).
	enum Differential {
		DIFFERENTIAL_OPEN,
		DIFFERENTIAL_LIMITED_SLIP,
	};

protected:
	static void _bind_methods();
	void _notification(int p_what);
	void _validate_property(PropertyInfo &p_property) const;

	physx::PxRigidDynamic *_chassis_actor() const override;
	// Any exported-property setter, or a child PhysXVehicleWheel3D's own
	// property setter, calls this if the vehicle is already built (editing in
	// the Inspector while Playing) -- full rebuild, same "simple; optimize
	// later" convention GodotPhysXBody3D's own shape/mode-change path already
	// uses. No-op if not yet built.
	void _rebuild_if_live() override;
	uint32_t _tire_count() const override { return 4; }
	physx::PxReal *_tire_friction(uint32_t p_tire) override;
	void _reset_wheel_motion() override;
	void _set_wheel_query_self(GodotPhysXBody3D *p_body) override;
	void _set_simulation_gravity(const physx::PxVec3 &p_gravity) override;
	void _mass_changed() override;

public:
	void set_max_engine_torque(real_t p_v);
	real_t get_max_engine_torque() const { return max_engine_torque; }

	PHYSX_VEHICLE_ENGINE_DECLARE()
	void set_differential(Differential p_differential);
	Differential get_differential() const { return differential; }
	void set_limited_slip_front_bias(real_t p_v);
	real_t get_limited_slip_front_bias() const { return limited_slip_front_bias; }
	void set_limited_slip_front_target(real_t p_v);
	real_t get_limited_slip_front_target() const { return limited_slip_front_target; }
	void set_limited_slip_rear_bias(real_t p_v);
	real_t get_limited_slip_rear_bias() const { return limited_slip_rear_bias; }
	void set_limited_slip_rear_target(real_t p_v);
	real_t get_limited_slip_rear_target() const { return limited_slip_rear_target; }
	void set_limited_slip_center_bias(real_t p_v);
	real_t get_limited_slip_center_bias() const { return limited_slip_center_bias; }
	void set_limited_slip_center_target(real_t p_v);
	real_t get_limited_slip_center_target() const { return limited_slip_center_target; }
	void set_limited_slip_rate(real_t p_v);
	real_t get_limited_slip_rate() const { return limited_slip_rate; }
	void set_max_brake_torque(real_t p_v);
	real_t get_max_brake_torque() const { return max_brake_torque; }
	void set_max_steer_angle(real_t p_v);
	real_t get_max_steer_angle() const { return max_steer_angle; }
	void set_ackermann_strength(real_t p_v);
	real_t get_ackermann_strength() const { return ackermann_strength; }
	void set_front_anti_roll_stiffness(real_t p_v);
	real_t get_front_anti_roll_stiffness() const { return front_anti_roll_stiffness; }
	void set_rear_anti_roll_stiffness(real_t p_v);
	real_t get_rear_anti_roll_stiffness() const { return rear_anti_roll_stiffness; }
	// Where the tires push the chassis: 0 at the suspension mount (default), 1 at the contact patch.
	void set_tire_force_point(real_t p_v);
	real_t get_tire_force_point() const { return tire_force_point; }

	// Runtime control inputs, same convention as PxVehicleCommandState: throttle/
	// brake in [0,1], steer in [-1,1]. Set every tick from script, same pattern
	// as VehicleBody3D.engine_force/brake/steering -- different units (PxVehicle2's
	// own normalized commands, not a raw force/raw angle), since that's what the
	// underlying SDK actually takes.
	void set_throttle(real_t p_v) { throttle = p_v; }
	real_t get_throttle() const { return throttle; }
	void set_brake(real_t p_v) { brake = p_v; }
	real_t get_brake() const { return brake; }
	// The rear wheel(s) only, on top of brake: a parking brake, or a slide.
	void set_handbrake(real_t p_v) { handbrake = p_v; }
	real_t get_handbrake() const { return handbrake; }
	void set_steer(real_t p_v) { steer = p_v; }
	real_t get_steer() const { return steer; }
	// Direct-drive has no gearbox, just a fixed forward/neutral/reverse
	// multiplier on throttle response (PxVehicleDirectDriveTransmissionCommandState) --
	// this is that switch, not a raw property on Vehicle4WConfig, since it's
	// a per-tick control input like throttle/brake/steer, not a build-time
	// tuning value.
	void set_reverse(bool p_v) { reverse = p_v; }
	bool is_reverse() const { return reverse; }

	real_t get_forward_speed() const override;

	// Diagnostics -- see GodotPhysXVehicleProbe's own identical methods for
	// what these mean. wheel index here matches this node's own `wheels`
	// child-registration order (NOT the FL/FR/RL/RR canonical order the
	// underlying Vehicle4W uses internally).
	real_t get_wheel_jounce(int p_wheel) const override;
	real_t get_wheel_separation(int p_wheel) const override;

	PackedStringArray get_configuration_warnings() const override;

	PhysXVehicle3D();
	~PhysXVehicle3D();

private:
	real_t max_engine_torque = 700.0f;
	Differential differential = DIFFERENTIAL_OPEN;
	real_t limited_slip_front_bias = 1.3f;
	real_t limited_slip_front_target = 1.29f;
	real_t limited_slip_rear_bias = 1.3f;
	real_t limited_slip_rear_target = 1.29f;
	real_t limited_slip_center_bias = 1.3f;
	real_t limited_slip_center_target = 1.29f;
	real_t limited_slip_rate = 10.0f;
	real_t max_brake_torque = 6000.0f;
	real_t max_steer_angle = 0.6f;
	real_t ackermann_strength = 1.0f;
	real_t front_anti_roll_stiffness = 0.0f;
	real_t rear_anti_roll_stiffness = 0.0f;
	real_t tire_force_point = 0.0f;

	real_t throttle = 0.0f;
	real_t brake = 0.0f;
	real_t handbrake = 0.0f;
	real_t steer = 0.0f;
	bool reverse = false;

	// Opaque pointer to the real PxVehicle2 composition (kept out of this
	// header so nothing outside physx_vehicle_3d.cpp needs vehicle/PxVehicleAPI.h).
	struct Impl;
	Impl *impl = nullptr;

	bool _build();
	void _destroy();
};

VARIANT_ENUM_CAST(PhysXVehicle3D::Drivetrain);
VARIANT_ENUM_CAST(PhysXVehicle3D::Differential);
