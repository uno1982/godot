/**************************************************************************/
/*  physx_vehicle_base_3d.cpp                                             */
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

#include "physx_vehicle_base_3d.h"

#include "../godot_physx_conversions.h"
#include "../godot_physx_project_settings.h"
#include "../godot_physx_server_3d.h"
#include "../objects/godot_physx_material.h"
#include "../spaces/godot_physx_space_3d.h"

#include "core/object/callable_mp.h"
#include "core/object/class_db.h"
#include "scene/3d/physics/physics_body_3d.h"
#include "scene/resources/3d/world_3d.h"

using namespace physx;

RID PhysXVehicleBase3D::exception_rid(Node *p_node) {
	if (PhysicsBody3D *body = Object::cast_to<PhysicsBody3D>(p_node)) {
		return body->get_rid();
	}
	if (PhysXVehicleBase3D *vehicle = Object::cast_to<PhysXVehicleBase3D>(p_node)) {
		return vehicle->get_rid();
	}
	return RID();
}

PhysXVehicleBase3D::~PhysXVehicleBase3D() {
	GodotPhysXServer3D *server = GodotPhysXServer3D::get_singleton();
	if (server != nullptr && proxy_rid.is_valid()) {
		server->free_rid(proxy_rid);
	}
	proxy_rid = RID();
}

// Chassis state.

void PhysXVehicleBase3D::_cache_chassis() {
	if (PxRigidDynamic *b = _chassis_actor()) {
		chassis_pose = b->getGlobalPose();
		chassis_linear_velocity = b->getLinearVelocity();
		chassis_angular_velocity = b->getAngularVelocity();
		chassis_sleeping = b->isSleeping();
	}
}

PxTransform PhysXVehicleBase3D::_chassis_pose() const {
	PxRigidDynamic *b = _chassis_actor();
	return b != nullptr && GodotPhysXServer3D::can_touch_scene() ? b->getGlobalPose() : chassis_pose;
}

PxVec3 PhysXVehicleBase3D::_chassis_linear_velocity() const {
	PxRigidDynamic *b = _chassis_actor();
	return b != nullptr && GodotPhysXServer3D::can_touch_scene() ? b->getLinearVelocity() : chassis_linear_velocity;
}

PxVec3 PhysXVehicleBase3D::_chassis_angular_velocity() const {
	PxRigidDynamic *b = _chassis_actor();
	return b != nullptr && GodotPhysXServer3D::can_touch_scene() ? b->getAngularVelocity() : chassis_angular_velocity;
}

bool PhysXVehicleBase3D::_chassis_sleeping() const {
	PxRigidDynamic *b = _chassis_actor();
	return b != nullptr && GodotPhysXServer3D::can_touch_scene() ? b->isSleeping() : chassis_sleeping;
}

// Body properties.

void PhysXVehicleBase3D::set_mass(real_t p_mass) {
	mass = p_mass;
	_mass_changed();
	_rebuild_if_live();
}

void PhysXVehicleBase3D::set_moment_of_inertia(const Vector3 &p_moi) {
	moment_of_inertia = p_moi;
	_rebuild_if_live();
}

void PhysXVehicleBase3D::set_center_of_mass_mode(CenterOfMassMode p_mode) {
	if (center_of_mass_mode == p_mode) {
		return;
	}
	center_of_mass_mode = p_mode;
	if (center_of_mass_mode == CENTER_OF_MASS_MODE_AUTO) {
		// As RigidBody3D: the custom value goes, so it isn't saved (set on load, it would fail in Auto mode).
		center_of_mass = Vector3();
	}
	notify_property_list_changed();
	_rebuild_if_live();
}

void PhysXVehicleBase3D::set_center_of_mass(const Vector3 &p_center_of_mass) {
	if (center_of_mass == p_center_of_mass) {
		return;
	}
	ERR_FAIL_COND(center_of_mass_mode != CENTER_OF_MASS_MODE_CUSTOM);
	center_of_mass = p_center_of_mass;
	_rebuild_if_live();
}

void PhysXVehicleBase3D::set_can_sleep(bool p_can_sleep) {
	if (can_sleep == p_can_sleep) {
		return;
	}
	can_sleep = p_can_sleep;
	if (PxRigidDynamic *body = _chassis_actor()) {
		const PxReal threshold = can_sleep && GodotPhysXProjectSettings::allow_sleep ? sleep_threshold : 0.0f;
		const PxReal wake_counter = time_before_sleep;
		GodotPhysXServer3D::run_on_physics_thread([=]() {
			body->setSleepThreshold(threshold);
			body->setWakeCounter(wake_counter);
			if (!p_can_sleep) {
				body->wakeUp();
			}
		});
	}
}

bool PhysXVehicleBase3D::is_sleeping() const {
	return _chassis_actor() != nullptr && _chassis_sleeping();
}

void PhysXVehicleBase3D::set_collision_layer(uint32_t p_layer) {
	collision_layer = p_layer;
	_rebuild_if_live();
}

void PhysXVehicleBase3D::set_collision_mask(uint32_t p_mask) {
	collision_mask = p_mask;
	_rebuild_if_live();
}

void PhysXVehicleBase3D::set_physics_material_override(const Ref<PhysicsMaterial> &p_material) {
	if (physics_material_override == p_material) {
		return;
	}
	if (physics_material_override.is_valid()) {
		physics_material_override->disconnect_changed(callable_mp(this, &PhysXVehicleBase3D::_chassis_material_changed));
	}
	physics_material_override = p_material;
	if (physics_material_override.is_valid()) {
		physics_material_override->connect_changed(callable_mp(this, &PhysXVehicleBase3D::_chassis_material_changed));
	}
	_chassis_material_changed();
}

void PhysXVehicleBase3D::_chassis_material(real_t &r_friction, real_t &r_bounce) const {
	if (physics_material_override.is_valid()) {
		r_friction = physics_material_override->computed_friction();
		r_bounce = physics_material_override->computed_bounce();
	} else {
		r_friction = 0.5;
		r_bounce = 0.1;
	}
}

// The chassis material is the vehicle's own (see configure_*()), so it is edited in place -- no rebuild.
void PhysXVehicleBase3D::_chassis_material_changed() {
	PxRigidActor *actor = _chassis_actor();
	if (actor == nullptr) {
		return; // the next build reads it
	}
	real_t friction, bounce;
	_chassis_material(friction, bounce);
	GodotPhysXServer3D::run_on_physics_thread([=]() {
		godot_physx_apply_material_to_simulation_shapes(actor, friction, bounce);
		// A material change doesn't wake the actor: one resting on its roof would keep sleeping on the old grip.
		PxRigidDynamic *body = actor->is<PxRigidDynamic>();
		if (body && body->getScene()) {
			body->wakeUp();
		}
	});
}

// Control.

void PhysXVehicleBase3D::apply_central_force(const Vector3 &p_force) {
	if (PxRigidDynamic *b = _chassis_actor()) {
		GodotPhysXServer3D::run_on_physics_thread([=]() { b->addForce(to_px(p_force), PxForceMode::eFORCE); });
	}
}

void PhysXVehicleBase3D::apply_force(const Vector3 &p_force, const Vector3 &p_position) {
	if (PxRigidDynamic *b = _chassis_actor()) {
		GodotPhysXServer3D::run_on_physics_thread([=]() { PxRigidBodyExt::addForceAtPos(*b, to_px(p_force), b->getGlobalPose().p + to_px(p_position), PxForceMode::eFORCE); });
	}
}

void PhysXVehicleBase3D::apply_torque(const Vector3 &p_torque) {
	if (PxRigidDynamic *b = _chassis_actor()) {
		GodotPhysXServer3D::run_on_physics_thread([=]() { b->addTorque(to_px(p_torque), PxForceMode::eFORCE); });
	}
}

void PhysXVehicleBase3D::apply_central_impulse(const Vector3 &p_impulse) {
	if (PxRigidDynamic *b = _chassis_actor()) {
		GodotPhysXServer3D::run_on_physics_thread([=]() { b->addForce(to_px(p_impulse), PxForceMode::eIMPULSE); });
	}
}

void PhysXVehicleBase3D::apply_impulse(const Vector3 &p_impulse, const Vector3 &p_position) {
	if (PxRigidDynamic *b = _chassis_actor()) {
		GodotPhysXServer3D::run_on_physics_thread([=]() { PxRigidBodyExt::addForceAtPos(*b, to_px(p_impulse), b->getGlobalPose().p + to_px(p_position), PxForceMode::eIMPULSE); });
	}
}

void PhysXVehicleBase3D::apply_torque_impulse(const Vector3 &p_impulse) {
	if (PxRigidDynamic *b = _chassis_actor()) {
		GodotPhysXServer3D::run_on_physics_thread([=]() { b->addTorque(to_px(p_impulse), PxForceMode::eIMPULSE); });
	}
}

void PhysXVehicleBase3D::set_linear_velocity(const Vector3 &p_velocity) {
	if (PxRigidDynamic *b = _chassis_actor()) {
		chassis_linear_velocity = to_px(p_velocity);
		GodotPhysXServer3D::run_on_physics_thread([=]() { b->setLinearVelocity(to_px(p_velocity)); });
	}
}

Vector3 PhysXVehicleBase3D::get_linear_velocity() const {
	// The chassis actor's own velocity, not the vehicle state's copy (that one is
	// refreshed only when the vehicle steps, so a velocity just set or an impulse
	// just applied would read back a step late).
	return _chassis_actor() != nullptr ? to_godot(_chassis_linear_velocity()) : Vector3();
}

void PhysXVehicleBase3D::set_angular_velocity(const Vector3 &p_velocity) {
	if (PxRigidDynamic *b = _chassis_actor()) {
		chassis_angular_velocity = to_px(p_velocity);
		GodotPhysXServer3D::run_on_physics_thread([=]() { b->setAngularVelocity(to_px(p_velocity)); });
	}
}

Vector3 PhysXVehicleBase3D::get_angular_velocity() const {
	return _chassis_actor() != nullptr ? to_godot(_chassis_angular_velocity()) : Vector3();
}

void PhysXVehicleBase3D::teleport(const Transform3D &p_transform, bool p_keep_velocity) {
	PxRigidDynamic *b = _chassis_actor();
	if (b == nullptr) {
		set_global_transform(p_transform);
		return;
	}
	// The chassis moves in place: same actor, wheels and settings, nothing rebuilt.
	const PxTransform pose = to_px(p_transform);
	GodotPhysXServer3D::run_on_physics_thread([=]() {
		b->setGlobalPose(pose);
		if (!p_keep_velocity) {
			b->setLinearVelocity(PxVec3(0.0f));
			b->setAngularVelocity(PxVec3(0.0f));
		}
		b->wakeUp();
	});
	chassis_pose = pose;
	if (!p_keep_velocity) {
		chassis_linear_velocity = PxVec3(0.0f);
		chassis_angular_velocity = PxVec3(0.0f);
		_reset_wheel_motion();
	}
	set_global_transform(to_godot(pose));
}

void PhysXVehicleBase3D::set_tire_grip(real_t p_grip) {
	tire_grip = MAX(p_grip, (real_t)0.0);
	_apply_tire_grip();
}

void PhysXVehicleBase3D::_apply_tire_grip() {
	if (_chassis_actor() == nullptr) {
		return;
	}
	// The road friction the tire model scales each tire's grip by -- read every step, so
	// this takes effect at once (the wheels' tire_* properties rebuild the vehicle).
	for (uint32_t i = 0; i < _tire_count() && i < 32; i++) {
		*_tire_friction(i) = tire_base_friction[i] * (float)tire_grip;
	}
}

// Identity.

GodotPhysXBody3D *PhysXVehicleBase3D::_proxy_body() const {
	GodotPhysXServer3D *server = GodotPhysXServer3D::get_singleton();
	if (server == nullptr) {
		return nullptr;
	}
	if (!proxy_rid.is_valid()) {
		proxy_rid = server->body_create();
		server->body_attach_object_instance_id(proxy_rid, get_instance_id());
	}
	return server->get_body(proxy_rid);
}

void PhysXVehicleBase3D::_control_built() {
	for (uint32_t i = 0; i < _tire_count() && i < 32; i++) {
		tire_base_friction[i] = *_tire_friction(i);
	}
	_apply_tire_grip();
	if (GodotPhysXBody3D *body = _proxy_body()) {
		body->set_collision_layer(collision_layer);
		body->set_collision_mask(collision_mask);
		GodotPhysXServer3D *server = GodotPhysXServer3D::get_singleton();
		body->set_vehicle_actor(_chassis_actor(), is_inside_world() ? server->get_space(get_world_3d()->get_space()) : nullptr);
		_set_wheel_query_self(body);
	}
}

void PhysXVehicleBase3D::_control_unbind() {
	if (GodotPhysXBody3D *body = proxy_rid.is_valid() ? _proxy_body() : nullptr) {
		body->set_vehicle_actor(nullptr);
	}
	_set_wheel_query_self(nullptr);
}

void PhysXVehicleBase3D::_refresh_environment() {
	GodotPhysXServer3D *server = GodotPhysXServer3D::get_singleton();
	GodotPhysXSpace3D *space = server != nullptr && is_inside_world() ? server->get_space(get_world_3d()->get_space()) : nullptr;
	if (space == nullptr) {
		return;
	}
	Vector3 gravity = space->get_gravity();
	Vector3 wind;
	if (const GodotPhysXBody3D *body = proxy_rid.is_valid() ? server->get_body(proxy_rid) : nullptr) {
		body->get_area_forces(gravity, wind);
	}
	_set_simulation_gravity(to_px(gravity));
	if (!wind.is_zero_approx()) {
		if (PxRigidDynamic *b = _chassis_actor()) {
			b->addForce(to_px(wind), PxForceMode::eFORCE, false);
		}
	}
}

RID PhysXVehicleBase3D::get_rid() const {
	_proxy_body();
	return proxy_rid;
}

void PhysXVehicleBase3D::add_collision_exception_with(Node *p_node) {
	const RID other = exception_rid(p_node);
	ERR_FAIL_COND_MSG(!other.is_valid(), "Collision exception only works with a PhysicsBody3D or a PhysX vehicle.");
	if (GodotPhysXBody3D *body = _proxy_body()) {
		GodotPhysXServer3D::run_on_physics_thread([=]() { body->add_collision_exception(other); });
	}
}

void PhysXVehicleBase3D::remove_collision_exception_with(Node *p_node) {
	const RID other = exception_rid(p_node);
	ERR_FAIL_COND_MSG(!other.is_valid(), "Collision exception only works with a PhysicsBody3D or a PhysX vehicle.");
	if (GodotPhysXBody3D *body = _proxy_body()) {
		GodotPhysXServer3D::run_on_physics_thread([=]() { body->remove_collision_exception(other); });
	}
}

TypedArray<Node> PhysXVehicleBase3D::get_collision_exceptions() const {
	TypedArray<Node> out;
	GodotPhysXServer3D *server = GodotPhysXServer3D::get_singleton();
	const GodotPhysXBody3D *body = _proxy_body();
	if (body == nullptr) {
		return out;
	}
	LocalVector<RID> exceptions;
	GodotPhysXServer3D::run_on_physics_thread([&]() {
		for (const RID &rid : body->get_collision_exceptions()) {
			exceptions.push_back(rid);
		}
	},
			true);
	for (const RID &rid : exceptions) {
		const GodotPhysXBody3D *other = server->get_body(rid);
		if (Node *node = other ? Object::cast_to<Node>(ObjectDB::get_instance(other->get_instance_id())) : nullptr) {
			out.push_back(node);
		}
	}
	return out;
}

// Readouts.

Vector3 PhysXVehicleBase3D::get_forward() const {
	if (_chassis_actor() == nullptr) {
		return get_global_transform().basis.get_column(2).normalized();
	}
	return to_godot(_chassis_pose().q.getBasisVector2());
}

Vector3 PhysXVehicleBase3D::get_up() const {
	if (_chassis_actor() == nullptr) {
		return Vector3(0, 1, 0);
	}
	return to_godot(_chassis_pose().q.getBasisVector1());
}

Vector3 PhysXVehicleBase3D::get_actor_position() const {
	if (_chassis_actor() == nullptr) {
		return Vector3();
	}
	return to_godot(_chassis_pose().p);
}

void PhysXVehicleBase3D::_validate_property(PropertyInfo &p_property) const {
	if (center_of_mass_mode != CENTER_OF_MASS_MODE_CUSTOM && p_property.name == "center_of_mass") {
		p_property.usage = PROPERTY_USAGE_NO_EDITOR;
	}
}

void PhysXVehicleBase3D::_bind_methods() {
	BIND_ENUM_CONSTANT(CENTER_OF_MASS_MODE_AUTO);
	BIND_ENUM_CONSTANT(CENTER_OF_MASS_MODE_CUSTOM);

	ClassDB::bind_method(D_METHOD("set_mass", "mass"), &PhysXVehicleBase3D::set_mass);
	ClassDB::bind_method(D_METHOD("get_mass"), &PhysXVehicleBase3D::get_mass);
	ClassDB::bind_method(D_METHOD("set_moment_of_inertia", "moi"), &PhysXVehicleBase3D::set_moment_of_inertia);
	ClassDB::bind_method(D_METHOD("get_moment_of_inertia"), &PhysXVehicleBase3D::get_moment_of_inertia);
	ClassDB::bind_method(D_METHOD("set_center_of_mass_mode", "mode"), &PhysXVehicleBase3D::set_center_of_mass_mode);
	ClassDB::bind_method(D_METHOD("get_center_of_mass_mode"), &PhysXVehicleBase3D::get_center_of_mass_mode);
	ClassDB::bind_method(D_METHOD("set_center_of_mass", "center_of_mass"), &PhysXVehicleBase3D::set_center_of_mass);
	ClassDB::bind_method(D_METHOD("get_center_of_mass"), &PhysXVehicleBase3D::get_center_of_mass);
	ClassDB::bind_method(D_METHOD("set_can_sleep", "able_to_sleep"), &PhysXVehicleBase3D::set_can_sleep);
	ClassDB::bind_method(D_METHOD("is_able_to_sleep"), &PhysXVehicleBase3D::is_able_to_sleep);
	ClassDB::bind_method(D_METHOD("is_sleeping"), &PhysXVehicleBase3D::is_sleeping);
	ClassDB::bind_method(D_METHOD("set_collision_layer", "layer"), &PhysXVehicleBase3D::set_collision_layer);
	ClassDB::bind_method(D_METHOD("get_collision_layer"), &PhysXVehicleBase3D::get_collision_layer);
	ClassDB::bind_method(D_METHOD("set_collision_mask", "mask"), &PhysXVehicleBase3D::set_collision_mask);
	ClassDB::bind_method(D_METHOD("get_collision_mask"), &PhysXVehicleBase3D::get_collision_mask);
	ClassDB::bind_method(D_METHOD("set_physics_material_override", "physics_material_override"), &PhysXVehicleBase3D::set_physics_material_override);
	ClassDB::bind_method(D_METHOD("get_physics_material_override"), &PhysXVehicleBase3D::get_physics_material_override);
	ClassDB::bind_method(D_METHOD("set_tire_grip", "grip"), &PhysXVehicleBase3D::set_tire_grip);
	ClassDB::bind_method(D_METHOD("get_tire_grip"), &PhysXVehicleBase3D::get_tire_grip);

	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "mass", PROPERTY_HINT_RANGE, "1,10000,1,or_greater"), "set_mass", "get_mass");
	ADD_PROPERTY(PropertyInfo(Variant::VECTOR3, "moment_of_inertia"), "set_moment_of_inertia", "get_moment_of_inertia");
	ADD_PROPERTY(PropertyInfo(Variant::INT, "center_of_mass_mode", PROPERTY_HINT_ENUM, "Auto,Custom"), "set_center_of_mass_mode", "get_center_of_mass_mode");
	ADD_PROPERTY(PropertyInfo(Variant::VECTOR3, "center_of_mass", PROPERTY_HINT_RANGE, "-10,10,0.01,or_less,or_greater,suffix:m"), "set_center_of_mass", "get_center_of_mass");
	ADD_PROPERTY(PropertyInfo(Variant::BOOL, "can_sleep"), "set_can_sleep", "is_able_to_sleep");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "tire_grip", PROPERTY_HINT_RANGE, "0,4,0.01,or_greater"), "set_tire_grip", "get_tire_grip");
	ADD_PROPERTY(PropertyInfo(Variant::INT, "collision_layer", PROPERTY_HINT_LAYERS_3D_PHYSICS), "set_collision_layer", "get_collision_layer");
	ADD_PROPERTY(PropertyInfo(Variant::INT, "collision_mask", PROPERTY_HINT_LAYERS_3D_PHYSICS), "set_collision_mask", "get_collision_mask");
	ADD_PROPERTY(PropertyInfo(Variant::OBJECT, "physics_material_override", PROPERTY_HINT_RESOURCE_TYPE, PhysicsMaterial::get_class_static()), "set_physics_material_override", "get_physics_material_override");

	ClassDB::bind_method(D_METHOD("apply_central_force", "force"), &PhysXVehicleBase3D::apply_central_force);
	ClassDB::bind_method(D_METHOD("apply_force", "force", "position"), &PhysXVehicleBase3D::apply_force, DEFVAL(Vector3()));
	ClassDB::bind_method(D_METHOD("apply_torque", "torque"), &PhysXVehicleBase3D::apply_torque);
	ClassDB::bind_method(D_METHOD("apply_central_impulse", "impulse"), &PhysXVehicleBase3D::apply_central_impulse);
	ClassDB::bind_method(D_METHOD("apply_impulse", "impulse", "position"), &PhysXVehicleBase3D::apply_impulse, DEFVAL(Vector3()));
	ClassDB::bind_method(D_METHOD("apply_torque_impulse", "impulse"), &PhysXVehicleBase3D::apply_torque_impulse);
	ClassDB::bind_method(D_METHOD("set_linear_velocity", "velocity"), &PhysXVehicleBase3D::set_linear_velocity);
	ClassDB::bind_method(D_METHOD("get_linear_velocity"), &PhysXVehicleBase3D::get_linear_velocity);
	ClassDB::bind_method(D_METHOD("set_angular_velocity", "velocity"), &PhysXVehicleBase3D::set_angular_velocity);
	ClassDB::bind_method(D_METHOD("get_angular_velocity"), &PhysXVehicleBase3D::get_angular_velocity);
	ClassDB::bind_method(D_METHOD("teleport", "transform", "keep_velocity"), &PhysXVehicleBase3D::teleport, DEFVAL(false));

	ClassDB::bind_method(D_METHOD("get_rid"), &PhysXVehicleBase3D::get_rid);
	ClassDB::bind_method(D_METHOD("add_collision_exception_with", "body"), &PhysXVehicleBase3D::add_collision_exception_with);
	ClassDB::bind_method(D_METHOD("remove_collision_exception_with", "body"), &PhysXVehicleBase3D::remove_collision_exception_with);
	ClassDB::bind_method(D_METHOD("get_collision_exceptions"), &PhysXVehicleBase3D::get_collision_exceptions);

	ClassDB::bind_method(D_METHOD("get_forward"), &PhysXVehicleBase3D::get_forward);
	ClassDB::bind_method(D_METHOD("get_up"), &PhysXVehicleBase3D::get_up);
	ClassDB::bind_method(D_METHOD("get_actor_position"), &PhysXVehicleBase3D::get_actor_position);
	ClassDB::bind_method(D_METHOD("get_forward_speed"), &PhysXVehicleBase3D::get_forward_speed);
	ClassDB::bind_method(D_METHOD("get_wheel_jounce", "wheel"), &PhysXVehicleBase3D::get_wheel_jounce);
	ClassDB::bind_method(D_METHOD("get_wheel_separation", "wheel"), &PhysXVehicleBase3D::get_wheel_separation);
}
