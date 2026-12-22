/**************************************************************************/
/*  physx_motorcycle_3d.h                                                 */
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

class PhysXVehicleWheel3D;

// A real, PhysX-specific 2-wheel vehicle (motorcycle-style: one front
// steering wheel, one rear driven wheel) -- offers the same real PxVehicle2
// per-wheel suspension/tire/drivetrain composition PhysXVehicle3D offers for
// 4 wheels, ported to Vehicle2W (vehicle/godot_physx_vehicle2w.h) since
// PhysXVehicle3D's own Vehicle4W composition hard-requires exactly 2
// steering + 2 non-steering wheels and can't represent a 2-wheel vehicle at
// all.
//
// PxVehicle2 provides no balancing mechanism for a 2-wheel vehicle (unlike
// Jolt's dedicated MotorcycleController, confirmed by reading the whole
// vehicle/ SDK header tree -- zero Motorcycle/Lean/Balance-related types
// anywhere in it) -- staying upright is left entirely to script: this node
// exposes apply_torque_impulse()/set_angular_velocity() plus the orientation
// readouts (get_up/get_forward/get_angular_velocity/get_roll_angle) a
// script-side lean controller needs, the same API surface
// GodotPhysXMotorcycleProbe proved a working velocity-blend lean controller
// against headlessly (see vehicle/godot_physx_motorcycle_probe.h and
// test/cpu/motorcycle_probe_test.gd in the demo repo for why a direct
// torque-impulse PD controller was tried first and found to diverge).
//
// Node structure mirrors PhysXVehicle3D: a body node with a real
// CollisionShape3D (BoxShape3D) child for the chassis, and exactly 2
// PhysXVehicleWheel3D children -- the same wheel class PhysXVehicle3D uses,
// shared rather than duplicated (see that class's own doc comment for why: a
// motorcycle's fixed front-steers/rear-drives roles are already exactly what
// use_as_steering/use_as_traction express, so a dedicated wheel class would
// have added nothing). Exactly one wheel must have use_as_steering=true
// (the front) and exactly one use_as_traction=true (the rear, matching a
// real motorcycle's RWD convention -- Vehicle2W's drivetrain is fixed
// rear-only regardless of use_as_traction's value on either wheel, so that
// flag is read for the front/rear classification only, not to select which
// wheel actually receives engine torque).
//
// Owns its own PxRigidDynamic directly (via configure_vehicle2w), not a
// GodotPhysXBody3D -- same reasoning as PhysXVehicle3D's own doc comment.
class PhysXMotorcycle3D : public PhysXVehicleBase3D {
	GDCLASS(PhysXMotorcycle3D, PhysXVehicleBase3D);

	friend class PhysXVehicleWheel3D;
	LocalVector<PhysXVehicleWheel3D *> wheels;

protected:
	static void _bind_methods();
	void _notification(int p_what);
	void _validate_property(PropertyInfo &p_property) const;

	physx::PxRigidDynamic *_chassis_actor() const override;
	void _rebuild_if_live() override;
	uint32_t _tire_count() const override { return 2; }
	physx::PxReal *_tire_friction(uint32_t p_tire) override;
	void _reset_wheel_motion() override;
	void _set_wheel_query_self(GodotPhysXBody3D *p_body) override;
	void _set_simulation_gravity(const physx::PxVec3 &p_gravity) override;

public:
	void set_max_engine_torque(real_t p_v);
	real_t get_max_engine_torque() const { return max_engine_torque; }
	// The engine drive, as PhysXVehicle3D's (no differential: one driven wheel), with a sport bike's defaults.
	PHYSX_VEHICLE_ENGINE_DECLARE()
	void set_max_brake_torque(real_t p_v);
	real_t get_max_brake_torque() const { return max_brake_torque; }
	void set_max_steer_angle(real_t p_v);
	real_t get_max_steer_angle() const { return max_steer_angle; }

	// Runtime control inputs, same convention as PhysXVehicle3D.
	void set_throttle(real_t p_v) { throttle = p_v; }
	real_t get_throttle() const { return throttle; }
	void set_brake(real_t p_v) { brake = p_v; }
	real_t get_brake() const { return brake; }
	// The rear wheel(s) only, on top of brake: a parking brake, or a slide.
	void set_handbrake(real_t p_v) { handbrake = p_v; }
	real_t get_handbrake() const { return handbrake; }
	void set_steer(real_t p_v) { steer = p_v; }
	real_t get_steer() const { return steer; }
	void set_reverse(bool p_v) { reverse = p_v; }
	bool is_reverse() const { return reverse; }

	real_t get_forward_speed() const override;

	// Lean-control API -- see this class's own doc comment. A script-side
	// controller (e.g. a lean_controller.gd attached to this node) reads the
	// orientation getters (get_up/get_forward from PhysXVehicleBase3D) and calls
	// apply_torque_impulse()/set_angular_velocity() every physics tick to keep
	// the bike upright.
	void apply_force_at_local_position(const Vector3 &p_force, const Vector3 &p_local_position);
	real_t get_roll_angle() const;

	real_t get_wheel_jounce(int p_wheel) const override;
	real_t get_wheel_separation(int p_wheel) const override;
	// Ground-truth diagnostic: the raw PxVehicle2 tire lateral force PhysX
	// itself computed for a wheel this tick (world-space, dotted with the
	// body's current right vector) -- lets a script check whether the SDK's
	// own tire model is behind a "wrong way" slide independent of any
	// script-side controller logic.
	real_t get_wheel_lateral_force(int p_wheel) const;
	real_t get_wheel_lateral_speed(int p_wheel) const;
	Vector3 get_wheel_lateral_direction(int p_wheel) const;
	Vector3 get_wheel_lateral_force_vector(int p_wheel) const;
	Vector3 get_wheel_lateral_velocity(int p_wheel) const;
	real_t get_wheel_camber_angle(int p_wheel) const;

	PackedStringArray get_configuration_warnings() const override;

	PhysXMotorcycle3D();
	~PhysXMotorcycle3D();

private:
	real_t max_engine_torque = 250.0f;
	real_t max_brake_torque = 1200.0f;
	real_t max_steer_angle = 0.5f;

	real_t throttle = 0.0f;
	real_t brake = 0.0f;
	real_t handbrake = 0.0f;
	real_t steer = 0.0f;
	bool reverse = false;

	// Opaque pointer to the real Vehicle2W composition (kept out of this
	// header so nothing outside physx_motorcycle_3d.cpp needs
	// vehicle/PxVehicleAPI.h).
	struct Impl;
	Impl *impl = nullptr;

	bool _build();
	void _destroy();
};

VARIANT_ENUM_CAST(PhysXMotorcycle3D::Drivetrain);
