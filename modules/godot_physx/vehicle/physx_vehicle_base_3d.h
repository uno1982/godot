/**************************************************************************/
/*  physx_vehicle_base_3d.h                                               */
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

// What PhysXVehicle3D, PhysXMotorcycle3D and PhysXTank3D share: the chassis as
// a body (mass, center of mass, sleeping, collision layers, contact material),
// RigidBody3D-style control (forces, torques and impulses in world space, a
// force's position being an offset from the chassis origin in world axes, as
// RigidBody3D's; velocities; a teleport that keeps the vehicle, no rebuild), a
// live tire grip multiplier, the readouts, and the vehicle's identity in the
// physics server: get_rid() names a body standing for the chassis (see
// GodotPhysXBody3D::set_vehicle_actor), which raycasts and CharacterBody3D
// motion report as the collider, exclude lists take, collision exceptions pair
// with, and Area3D reports (its gravity and wind reach the vehicle through it).
//
// Abstract: each vehicle builds its own PxVehicle2 composition and reaches it
// for this class through the hooks below. A vehicle calls _control_built()
// once its chassis actor is in the scene (stores the tires' own friction for
// tire_grip, binds the identity), _control_unbind() before the actor goes,
// _refresh_environment() before each step and _cache_chassis() after it.
//
// With physics/3d/run_on_separate_thread the PhysX scene steps on its own thread,
// so the chassis actor is touched only where it may be (see
// GodotPhysXServer3D::run_on_physics_thread()): writes are queued in order for
// that thread, building and freeing wait for it, and the getters read the actor
// live in physics process and otherwise the state cached at the end of it
// (_cache_chassis()), as RigidBody3D's do.

#include "../objects/godot_physx_body_3d.h"

#include "core/math/transform_3d.h"
#include "core/variant/typed_array.h"
#include "scene/3d/node_3d.h"
#include "scene/resources/physics_material.h"

#include <PxPhysicsAPI.h>

class PhysXVehicleBase3D : public Node3D {
	GDCLASS(PhysXVehicleBase3D, Node3D);

public:
	enum CenterOfMassMode {
		CENTER_OF_MASS_MODE_AUTO,
		CENTER_OF_MASS_MODE_CUSTOM,
	};

	// The RID a collision exception takes: a PhysicsBody3D's, or a PhysX vehicle's identity.
	static RID exception_rid(Node *p_node);

protected:
	static void _bind_methods();
	void _validate_property(PropertyInfo &p_property) const;

	// The car's; the motorcycle and the tank set their own.
	real_t mass = 1500.0f;
	Vector3 moment_of_inertia = Vector3(2000.0f, 2200.0f, 1000.0f);
	CenterOfMassMode center_of_mass_mode = CENTER_OF_MASS_MODE_AUTO;
	Vector3 center_of_mass;
	bool can_sleep = true;
	uint32_t collision_layer = 1;
	uint32_t collision_mask = 1;
	Ref<PhysicsMaterial> physics_material_override;
	// The space's sleep settings, read when the vehicle is built.
	physx::PxReal sleep_threshold = 0.0f;
	physx::PxReal time_before_sleep = 0.0f;

	// The vehicle's side. The chassis actor, or null while not built.
	virtual physx::PxRigidDynamic *_chassis_actor() const = 0;
	// Rebuilds the vehicle with its settings, if it is in the world.
	virtual void _rebuild_if_live() = 0;
	// The tires, and the friction the tire model scales each one's grip by (read every step).
	virtual uint32_t _tire_count() const = 0;
	virtual physx::PxReal *_tire_friction(uint32_t p_tire) = 0;
	// teleport() without keep_velocity: the wheels stop spinning, no tire stays "stuck"
	// from before, and an engine drops to idle.
	virtual void _reset_wheel_motion() = 0;
	// The body the wheels' ground raycasts skip (the vehicle's own identity), or null.
	virtual void _set_wheel_query_self(GodotPhysXBody3D *p_body) = 0;
	virtual void _set_simulation_gravity(const physx::PxVec3 &p_gravity) = 0;
	virtual void _mass_changed() {}

	void _control_built();
	void _control_unbind();
	// Before each step: gravity from the space or the areas the vehicle is in, and their wind as a force.
	void _refresh_environment();
	void _chassis_material(real_t &r_friction, real_t &r_bounce) const;

	// The chassis state as of the end of the last physics process, for the getters outside it.
	void _cache_chassis();
	physx::PxTransform _chassis_pose() const;
	physx::PxVec3 _chassis_linear_velocity() const;
	physx::PxVec3 _chassis_angular_velocity() const;
	bool _chassis_sleeping() const;

public:
	void set_mass(real_t p_mass);
	real_t get_mass() const { return mass; }
	void set_moment_of_inertia(const Vector3 &p_moi);
	Vector3 get_moment_of_inertia() const { return moment_of_inertia; }
	void set_center_of_mass_mode(CenterOfMassMode p_mode);
	CenterOfMassMode get_center_of_mass_mode() const { return center_of_mass_mode; }
	void set_center_of_mass(const Vector3 &p_center_of_mass);
	const Vector3 &get_center_of_mass() const { return center_of_mass; }
	void set_can_sleep(bool p_can_sleep);
	bool is_able_to_sleep() const { return can_sleep; }
	bool is_sleeping() const;

	void set_collision_layer(uint32_t p_layer);
	uint32_t get_collision_layer() const { return collision_layer; }
	void set_collision_mask(uint32_t p_mask);
	uint32_t get_collision_mask() const { return collision_mask; }

	// The chassis box's contact material (friction / rough / bounce / absorbent); null = friction 0.5, bounce 0.1.
	// Edited live in place, no rebuild. The wheels' grip is the tire model's, not this.
	void set_physics_material_override(const Ref<PhysicsMaterial> &p_material);
	Ref<PhysicsMaterial> get_physics_material_override() const { return physics_material_override; }

	void apply_central_force(const Vector3 &p_force);
	void apply_force(const Vector3 &p_force, const Vector3 &p_position = Vector3());
	void apply_torque(const Vector3 &p_torque);
	void apply_central_impulse(const Vector3 &p_impulse);
	void apply_impulse(const Vector3 &p_impulse, const Vector3 &p_position = Vector3());
	void apply_torque_impulse(const Vector3 &p_impulse);
	void set_linear_velocity(const Vector3 &p_velocity);
	Vector3 get_linear_velocity() const;
	void set_angular_velocity(const Vector3 &p_velocity);
	Vector3 get_angular_velocity() const;
	void teleport(const Transform3D &p_transform, bool p_keep_velocity = false);

	// Live multiplier on the tires' friction (terrain grip); the base values are the tires' own,
	// stored when the vehicle is built.
	void set_tire_grip(real_t p_grip);
	real_t get_tire_grip() const { return tire_grip; }

	RID get_rid() const;
	void add_collision_exception_with(Node *p_node);
	void remove_collision_exception_with(Node *p_node);
	TypedArray<Node> get_collision_exceptions() const;

	// World-space axes of the chassis: forward is its local +Z, as VehicleBody3D (Vector3.MODEL_FRONT).
	Vector3 get_forward() const;
	Vector3 get_up() const;
	Vector3 get_actor_position() const;
	// Speed along the vehicle's forward axis (negative backing up).
	virtual real_t get_forward_speed() const = 0;
	// Per wheel, in the vehicle's own wheel order (its wheel children's order).
	virtual real_t get_wheel_jounce(int p_wheel) const = 0;
	virtual real_t get_wheel_separation(int p_wheel) const = 0;

	~PhysXVehicleBase3D();

private:
	mutable RID proxy_rid; // the identity body, created on first use
	GodotPhysXBody3D *_proxy_body() const;
	real_t tire_grip = 1.0;
	float tire_base_friction[32] = {};
	void _apply_tire_grip();
	void _chassis_material_changed();

	physx::PxTransform chassis_pose = physx::PxTransform(physx::PxIdentity);
	physx::PxVec3 chassis_linear_velocity = physx::PxVec3(0.0f);
	physx::PxVec3 chassis_angular_velocity = physx::PxVec3(0.0f);
	bool chassis_sleeping = false;
};

VARIANT_ENUM_CAST(PhysXVehicleBase3D::CenterOfMassMode);
