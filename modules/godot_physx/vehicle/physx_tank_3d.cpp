/**************************************************************************/
/*  physx_tank_3d.cpp                                                     */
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

#include "physx_tank_3d.h"

#include "../godot_physx_conversions.h"
#include "../godot_physx_project_settings.h"
#include "../godot_physx_server_3d.h"
#include "../spaces/godot_physx_space_3d.h"
#include "godot_physx_vehicle_track.h"
#include "physx_vehicle_wheel_3d.h"

#include "core/config/engine.h"
#include "core/object/callable_mp.h"
#include "core/object/class_db.h"
#include "scene/3d/physics/collision_shape_3d.h"
#include "scene/resources/3d/box_shape_3d.h"
#include "scene/resources/3d/world_3d.h"

struct PhysXTank3D::Impl {
	VehicleTrack vehicle;
	PxVehiclePhysXSimulationContext simulationContext;
	PxScene *scene = nullptr;
	PxReal sleep_threshold = 0.0f;
	PxReal time_before_sleep = 0.0f;
	bool built = false;
};

PhysXTank3D::PhysXTank3D() {
	impl = memnew(Impl);
}

PhysXTank3D::~PhysXTank3D() {
	_destroy();
	_control_free();
	memdelete(impl);
}

bool PhysXTank3D::_build() {
	if (impl->built) {
		return true;
	}
	// Same editor-vs-play guard as PhysXVehicle3D/PhysXMotorcycle3D -- see
	// either class's own comment for why.
	if (Engine::get_singleton()->is_editor_hint()) {
		return false;
	}
	if (!is_inside_world() || get_world_3d().is_null()) {
		return false;
	}
	if (wheels.size() < 2 || wheels.size() > VehicleTrack::MAX_WHEELS) {
		return false;
	}

	CollisionShape3D *chassis_shape_node = nullptr;
	for (int i = 0; i < get_child_count(); i++) {
		chassis_shape_node = Object::cast_to<CollisionShape3D>(get_child(i));
		if (chassis_shape_node) {
			break;
		}
	}
	if (!chassis_shape_node || chassis_shape_node->get_shape().is_null()) {
		return false;
	}
	Ref<BoxShape3D> box_shape = chassis_shape_node->get_shape();
	if (box_shape.is_null()) {
		ERR_PRINT("PhysXTank3D: chassis CollisionShape3D must use a BoxShape3D.");
		return false;
	}

	GodotPhysXServer3D *server = GodotPhysXServer3D::get_singleton();
	if (!server) {
		return false;
	}
	GodotPhysXSpace3D *space = server->get_space(get_world_3d()->get_space());
	if (!space) {
		return false;
	}
	PxPhysics *physics = space->get_px_physics();
	PxScene *scene = space->get_px_scene();
	if (!physics || !scene) {
		return false;
	}

	VehicleTrackConfig cfg;
	cfg.mass = mass;
	cfg.moment_of_inertia = moment_of_inertia;
	cfg.chassis_half_extents = box_shape->get_size() * 0.5;
	cfg.chassis_box_center_local = chassis_shape_node->get_position();
	cfg.chassis_com_local = center_of_mass_mode == CENTER_OF_MASS_MODE_CUSTOM ? center_of_mass : chassis_shape_node->get_position();
	cfg.max_engine_torque = max_engine_torque;
	cfg.max_brake_torque = max_brake_torque;
	cfg.collision_layer = collision_layer;
	cfg.collision_mask = collision_mask;
	{
		real_t friction, bounce;
		_chassis_material(friction, bounce);
		cfg.chassis_friction = (float)friction;
		cfg.chassis_bounce = (float)bounce;
	}

	// Unlike PhysXMotorcycle3D's front/rear reordering, wheels are used in
	// their natural child-registration order directly -- configure_vehicle_track()
	// infers each wheel's track side from its own local X position, so there's
	// no canonical slot order to reorder into (see this class's own doc
	// comment for why).
	cfg.wheels.resize(wheels.size());
	for (uint32_t i = 0; i < wheels.size(); i++) {
		PhysXVehicleWheel3D *w = wheels[i];
		VehicleTrackWheelConfig &wc = cfg.wheels[i];
		// The rest pose, not the node's current (simulated) one -- see get_rest_transform().
		wc.position = w->get_rest_transform().origin;
		wc.basis = w->get_rest_transform().basis;
		wc.radius = w->get_radius();
		wc.half_width = w->get_half_width();
		wc.wheel_mass = w->get_wheel_mass();
		wc.wheel_moment_of_inertia = w->get_wheel_moment_of_inertia();
		wc.damping_rate = w->get_damping_rate();
		wc.suspension_travel = w->get_suspension_travel();
		wc.suspension_stiffness = w->get_suspension_stiffness();
		wc.suspension_damping = w->get_suspension_damping();
		wc.tire_lateral_stiffness = w->get_tire_lateral_stiffness();
		wc.tire_longitudinal_stiffness = w->get_tire_longitudinal_stiffness();
		wc.tire_camber_stiffness = w->get_tire_camber_stiffness();
		wc.tire_friction = w->get_tire_friction();
		wc.tire_rest_grip = w->get_tire_rest_grip();
		wc.tire_slide_grip = w->get_tire_slide_grip();
	}

	impl->sleep_threshold = (PxReal)space->get_sleep_energy_threshold();
	impl->time_before_sleep = (PxReal)space->get_time_before_sleep();
	const PxTransform pose = to_px(get_global_transform());
	// Made and added where the scene may be touched, and waited for (see GodotPhysXServer3D::run_on_physics_thread()).
	GodotPhysXServer3D::run_on_physics_thread([&]() {
		if (!configure_vehicle_track(impl->vehicle, cfg, *physics, *scene, to_px(space->get_gravity()), impl->simulationContext)) {
			return;
		}
		VehicleTrack &v = impl->vehicle;
		v.physxActor.rigidBody->setGlobalPose(pose);
		PxRigidDynamic *dynamic_body = v.physxActor.rigidBody->is<PxRigidDynamic>();
		ERR_FAIL_NULL(dynamic_body);
		dynamic_body->setSleepThreshold(can_sleep && GodotPhysXProjectSettings::allow_sleep ? impl->sleep_threshold : 0.0f);
		dynamic_body->setWakeCounter(impl->time_before_sleep);
		scene->addActor(*v.physxActor.rigidBody);
		v.physxActor.rigidBody->setName("PhysXTank3D");

		impl->scene = scene;
		impl->built = true;
		_control_built();
		_cache_chassis();
	},
			true);
	return impl->built;
}

PHYSX_VEHICLE_CONTROL_DEFINE(PhysXTank3D, impl->vehicle.numWheels)

void PhysXTank3D::_destroy() {
	if (impl->built) {
		GodotPhysXServer3D::run_on_physics_thread([&]() {
			_control_unbind();
			if (impl->scene) {
				impl->scene->removeActor(*impl->vehicle.physxActor.rigidBody);
			}
			impl->vehicle.destroy();
		},
				true);
		impl->built = false;
		impl->scene = nullptr;
	}
}

void PhysXTank3D::_rebuild_if_live() {
	if (!is_inside_world() || rebuild_scheduled) {
		return;
	}
	rebuild_scheduled = true;
	callable_mp(this, &PhysXTank3D::_do_deferred_rebuild).call_deferred();
}

void PhysXTank3D::_do_deferred_rebuild() {
	rebuild_scheduled = false;
	if (!is_inside_world()) {
		return;
	}
	_destroy();
	set_physics_process_internal(_build());
}

void PhysXTank3D::_notification(int p_what) {
	switch (p_what) {
		case NOTIFICATION_ENTER_WORLD: {
			// Same coalescing as _rebuild_if_live() -- see rebuild_scheduled's
			// own doc comment. The tank's own ENTER_WORLD fires before its
			// wheel children's ENTER_TREE (Godot propagates tree/world
			// notifications top-down), so building synchronously here would
			// always run with wheels.size() == 0 and immediately fail anyway;
			// deferring lets it run once, after every already-present wheel
			// child has finished registering itself.
			_rebuild_if_live();
		} break;
		case NOTIFICATION_EXIT_WORLD: {
			set_physics_process_internal(false);
			_destroy();
		} break;
		case NOTIFICATION_INTERNAL_PHYSICS_PROCESS: {
			if (!impl->built) {
				break;
			}
			VehicleTrack &v = impl->vehicle;
			v.setDriverInput((PxReal)left_ratio, (PxReal)right_ratio, (PxReal)brake);
			// The space's gravity, which can change while running.
			if (GodotPhysXSpace3D *space = GodotPhysXServer3D::get_singleton()->get_space(get_world_3d()->get_space())) {
				impl->simulationContext.gravity = to_px(space->get_gravity());
			}
			v.step((PxReal)get_physics_process_delta_time(), impl->simulationContext);
			// Same CoM-vs-actor-origin frame notes as PhysXVehicle3D/
			// PhysXMotorcycle3D's own identical code -- see PhysXVehicle3D's
			// comment for the SDK source citations that confirmed this.
			set_global_transform(to_godot(v.physxActor.rigidBody->getGlobalPose()));
			const PxTransform cmass_local_pose = v.physxActor.rigidBody->getCMassLocalPose();
			for (uint32_t i = 0; i < wheels.size(); i++) {
				wheels[i]->_set_simulated_transform(to_godot(cmass_local_pose * v.wheelLocalPoses[i].localPose));
			}
			_cache_chassis();
		} break;
	}
}

Vector3 PhysXTank3D::get_linear_velocity() const {
	// The chassis actor's own velocity, not the vehicle state's copy (that one is
	// refreshed only when the vehicle steps, so a velocity just set or an impulse
	// just applied would read back a step late).
	return _control_body() != nullptr ? to_godot(_chassis_linear_velocity()) : Vector3();
}

real_t PhysXTank3D::get_forward_speed() const {
	if (!impl->built) {
		return 0.0;
	}
	// frame.getLngAxis() is a fixed LOCAL-frame constant, not a world-space
	// direction -- rotate it into world space by the actor's current
	// orientation first (see PhysXVehicle3D::get_forward_speed()'s own
	// comment for the real bug this was found from).
	const PxTransform actor_pose = _chassis_pose();
	const PxVec3 fwd = actor_pose.q.rotate(impl->vehicle.frame.getLngAxis());
	return (real_t)impl->vehicle.rigidBodyState.linearVelocity.dot(fwd);
}

Vector3 PhysXTank3D::get_up() const {
	if (!impl->built) {
		return Vector3(0, 1, 0);
	}
	const PxTransform actor_pose = _chassis_pose();
	return to_godot(actor_pose.q.getBasisVector1());
}

Vector3 PhysXTank3D::get_forward() const {
	// Local +Z, as VehicleBody3D (Vector3.MODEL_FRONT).
	if (!impl->built) {
		return get_global_transform().basis.get_column(2).normalized();
	}
	const PxTransform actor_pose = _chassis_pose();
	return to_godot(actor_pose.q.getBasisVector2());
}

real_t PhysXTank3D::get_wheel_jounce(int p_wheel) const {
	if (!impl->built) {
		return 0.0;
	}
	ERR_FAIL_INDEX_V((uint32_t)p_wheel, wheels.size(), 0.0);
	return (real_t)impl->vehicle.suspensionStates[p_wheel].jounce;
}

real_t PhysXTank3D::get_wheel_separation(int p_wheel) const {
	if (!impl->built) {
		return 0.0;
	}
	ERR_FAIL_INDEX_V((uint32_t)p_wheel, wheels.size(), 0.0);
	return (real_t)impl->vehicle.suspensionStates[p_wheel].separation;
}

Vector3 PhysXTank3D::get_actor_position() const {
	if (!impl->built) {
		return Vector3();
	}
	return to_godot(_chassis_pose().p);
}

PackedStringArray PhysXTank3D::get_configuration_warnings() const {
	PackedStringArray warnings = Node3D::get_configuration_warnings();
	bool has_box_shape = false;
	for (int i = 0; i < get_child_count(); i++) {
		CollisionShape3D *cs = Object::cast_to<CollisionShape3D>(get_child(i));
		if (cs && cs->get_shape().is_valid() && Object::cast_to<BoxShape3D>(cs->get_shape().ptr())) {
			has_box_shape = true;
			break;
		}
	}
	if (!has_box_shape) {
		warnings.push_back(RTR("PhysXTank3D needs a CollisionShape3D child with a BoxShape3D for its hull."));
	}
	if (wheels.size() < 2) {
		warnings.push_back(RTR("PhysXTank3D needs at least 2 PhysXVehicleWheel3D children."));
	} else if (wheels.size() > VehicleTrack::MAX_WHEELS) {
		warnings.push_back(vformat(RTR("PhysXTank3D supports at most %d PhysXVehicleWheel3D children (has %d)."), (int)VehicleTrack::MAX_WHEELS, (int)wheels.size()));
	} else {
		int nb_left = 0, nb_right = 0, nb_centerline = 0;
		for (uint32_t i = 0; i < wheels.size(); i++) {
			real_t x = wheels[i]->get_rest_transform().origin.x;
			if (Math::is_zero_approx(x)) {
				nb_centerline++;
			} else if (x > 0.0) { // the driver's left is +X
				nb_left++;
			} else {
				nb_right++;
			}
		}
		if (nb_centerline > 0) {
			warnings.push_back(vformat(RTR("%d wheel(s) sit exactly on the centerline (local X = 0) -- PhysXTank3D can't tell which track they belong to."), nb_centerline));
		}
		if (nb_left == 0 || nb_right == 0) {
			warnings.push_back(RTR("PhysXTank3D needs at least 1 wheel on each side (negative and positive local X)."));
		}
	}
	return warnings;
}

void PhysXTank3D::_validate_property(PropertyInfo &p_property) const {
	if (center_of_mass_mode != CENTER_OF_MASS_MODE_CUSTOM && p_property.name == "center_of_mass") {
		p_property.usage = PROPERTY_USAGE_NO_EDITOR;
	}
}

#define PHYSX_TANK_SETTER(m_name, m_field) \
	void PhysXTank3D::set_##m_name(real_t p_v) { \
		m_field = p_v; \
		_rebuild_if_live(); \
	}

void PhysXTank3D::set_mass(real_t p_mass) {
	mass = p_mass;
	_rebuild_if_live();
}
void PhysXTank3D::set_moment_of_inertia(const Vector3 &p_moi) {
	moment_of_inertia = p_moi;
	_rebuild_if_live();
}
void PhysXTank3D::set_center_of_mass_mode(CenterOfMassMode p_mode) {
	if (center_of_mass_mode == p_mode) {
		return;
	}
	center_of_mass_mode = p_mode;
	notify_property_list_changed();
	_rebuild_if_live();
}
void PhysXTank3D::set_center_of_mass(const Vector3 &p_center_of_mass) {
	if (center_of_mass == p_center_of_mass) {
		return;
	}
	ERR_FAIL_COND(center_of_mass_mode != CENTER_OF_MASS_MODE_CUSTOM);
	center_of_mass = p_center_of_mass;
	_rebuild_if_live();
}
void PhysXTank3D::set_can_sleep(bool p_can_sleep) {
	if (can_sleep == p_can_sleep) {
		return;
	}
	can_sleep = p_can_sleep;
	if (impl->built) {
		PxRigidDynamic *body = impl->vehicle.physxActor.rigidBody->is<PxRigidDynamic>();
		ERR_FAIL_NULL(body);
		const PxReal threshold = can_sleep && GodotPhysXProjectSettings::allow_sleep ? impl->sleep_threshold : 0.0f;
		const PxReal wake_counter = impl->time_before_sleep;
		GodotPhysXServer3D::run_on_physics_thread([=]() {
			body->setSleepThreshold(threshold);
			body->setWakeCounter(wake_counter);
			if (!p_can_sleep) {
				body->wakeUp();
			}
		});
	}
}

bool PhysXTank3D::is_sleeping() const {
	return impl->built && _chassis_sleeping();
}
PHYSX_TANK_SETTER(max_engine_torque, max_engine_torque)
PHYSX_TANK_SETTER(max_brake_torque, max_brake_torque)

#undef PHYSX_TANK_SETTER

void PhysXTank3D::set_collision_layer(uint32_t p_layer) {
	collision_layer = p_layer;
	_rebuild_if_live();
}
void PhysXTank3D::set_collision_mask(uint32_t p_mask) {
	collision_mask = p_mask;
	_rebuild_if_live();
}

void PhysXTank3D::set_physics_material_override(const Ref<PhysicsMaterial> &p_material) {
	if (physics_material_override == p_material) {
		return;
	}
	if (physics_material_override.is_valid()) {
		physics_material_override->disconnect_changed(callable_mp(this, &PhysXTank3D::_chassis_material_changed));
	}
	physics_material_override = p_material;
	if (physics_material_override.is_valid()) {
		physics_material_override->connect_changed(callable_mp(this, &PhysXTank3D::_chassis_material_changed));
	}
	_chassis_material_changed();
}

void PhysXTank3D::_chassis_material(real_t &r_friction, real_t &r_bounce) const {
	if (physics_material_override.is_valid()) {
		r_friction = physics_material_override->computed_friction();
		r_bounce = physics_material_override->computed_bounce();
	} else {
		r_friction = 0.5;
		r_bounce = 0.1;
	}
}

// The chassis material is the vehicle's own (see configure_*()), so it is edited in place -- no rebuild.
void PhysXTank3D::_chassis_material_changed() {
	if (!impl->built) {
		return; // the next build reads it
	}
	real_t friction, bounce;
	_chassis_material(friction, bounce);
	PxRigidActor *actor = impl->vehicle.physxActor.rigidBody;
	GodotPhysXServer3D::run_on_physics_thread([=]() {
		godot_physx_apply_material_to_simulation_shapes(actor, friction, bounce);
		// A material change doesn't wake the actor: one resting on its roof would keep sleeping on the old grip.
		PxRigidDynamic *body = actor ? actor->is<PxRigidDynamic>() : nullptr;
		if (body && body->getScene()) {
			body->wakeUp();
		}
	});
}

void PhysXTank3D::_bind_methods() {
	BIND_ENUM_CONSTANT(CENTER_OF_MASS_MODE_AUTO);
	BIND_ENUM_CONSTANT(CENTER_OF_MASS_MODE_CUSTOM);

	ClassDB::bind_method(D_METHOD("set_mass", "mass"), &PhysXTank3D::set_mass);
	ClassDB::bind_method(D_METHOD("get_mass"), &PhysXTank3D::get_mass);
	ClassDB::bind_method(D_METHOD("set_moment_of_inertia", "moi"), &PhysXTank3D::set_moment_of_inertia);
	ClassDB::bind_method(D_METHOD("get_moment_of_inertia"), &PhysXTank3D::get_moment_of_inertia);
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "mass", PROPERTY_HINT_RANGE, "1,20000,1,or_greater"), "set_mass", "get_mass");
	ADD_PROPERTY(PropertyInfo(Variant::VECTOR3, "moment_of_inertia"), "set_moment_of_inertia", "get_moment_of_inertia");
	ClassDB::bind_method(D_METHOD("set_center_of_mass_mode", "mode"), &PhysXTank3D::set_center_of_mass_mode);
	ClassDB::bind_method(D_METHOD("get_center_of_mass_mode"), &PhysXTank3D::get_center_of_mass_mode);
	ClassDB::bind_method(D_METHOD("set_center_of_mass", "center_of_mass"), &PhysXTank3D::set_center_of_mass);
	ClassDB::bind_method(D_METHOD("get_center_of_mass"), &PhysXTank3D::get_center_of_mass);
	ADD_PROPERTY(PropertyInfo(Variant::INT, "center_of_mass_mode", PROPERTY_HINT_ENUM, "Auto,Custom"), "set_center_of_mass_mode", "get_center_of_mass_mode");
	ADD_PROPERTY(PropertyInfo(Variant::VECTOR3, "center_of_mass", PROPERTY_HINT_RANGE, "-10,10,0.01,or_less,or_greater,suffix:m"), "set_center_of_mass", "get_center_of_mass");
	ClassDB::bind_method(D_METHOD("set_can_sleep", "able_to_sleep"), &PhysXTank3D::set_can_sleep);
	ClassDB::bind_method(D_METHOD("is_able_to_sleep"), &PhysXTank3D::is_able_to_sleep);
	ClassDB::bind_method(D_METHOD("is_sleeping"), &PhysXTank3D::is_sleeping);
	ADD_PROPERTY(PropertyInfo(Variant::BOOL, "can_sleep"), "set_can_sleep", "is_able_to_sleep");

	ClassDB::bind_method(D_METHOD("set_max_engine_torque", "value"), &PhysXTank3D::set_max_engine_torque);
	ClassDB::bind_method(D_METHOD("get_max_engine_torque"), &PhysXTank3D::get_max_engine_torque);
	ClassDB::bind_method(D_METHOD("set_max_brake_torque", "value"), &PhysXTank3D::set_max_brake_torque);
	ClassDB::bind_method(D_METHOD("get_max_brake_torque"), &PhysXTank3D::get_max_brake_torque);
	ADD_GROUP("Drivetrain", "");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "max_engine_torque", PROPERTY_HINT_RANGE, "0,20000,10,or_greater"), "set_max_engine_torque", "get_max_engine_torque");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "max_brake_torque", PROPERTY_HINT_RANGE, "0,40000,10,or_greater"), "set_max_brake_torque", "get_max_brake_torque");

	ClassDB::bind_method(D_METHOD("set_left_ratio", "value"), &PhysXTank3D::set_left_ratio);
	ClassDB::bind_method(D_METHOD("get_left_ratio"), &PhysXTank3D::get_left_ratio);
	ClassDB::bind_method(D_METHOD("set_right_ratio", "value"), &PhysXTank3D::set_right_ratio);
	ClassDB::bind_method(D_METHOD("get_right_ratio"), &PhysXTank3D::get_right_ratio);
	ClassDB::bind_method(D_METHOD("set_brake", "value"), &PhysXTank3D::set_brake);
	ClassDB::bind_method(D_METHOD("get_brake"), &PhysXTank3D::get_brake);
	ADD_GROUP("Controls", "");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "left_ratio", PROPERTY_HINT_RANGE, "-1,1,0.01"), "set_left_ratio", "get_left_ratio");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "right_ratio", PROPERTY_HINT_RANGE, "-1,1,0.01"), "set_right_ratio", "get_right_ratio");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "brake", PROPERTY_HINT_RANGE, "0,1,0.01"), "set_brake", "get_brake");
	ADD_GROUP("", "");
	PHYSX_VEHICLE_CONTROL_BIND(PhysXTank3D)

	ClassDB::bind_method(D_METHOD("set_collision_layer", "layer"), &PhysXTank3D::set_collision_layer);
	ClassDB::bind_method(D_METHOD("get_collision_layer"), &PhysXTank3D::get_collision_layer);
	ClassDB::bind_method(D_METHOD("set_collision_mask", "mask"), &PhysXTank3D::set_collision_mask);
	ClassDB::bind_method(D_METHOD("get_collision_mask"), &PhysXTank3D::get_collision_mask);
	ADD_PROPERTY(PropertyInfo(Variant::INT, "collision_layer", PROPERTY_HINT_LAYERS_3D_PHYSICS), "set_collision_layer", "get_collision_layer");
	ADD_PROPERTY(PropertyInfo(Variant::INT, "collision_mask", PROPERTY_HINT_LAYERS_3D_PHYSICS), "set_collision_mask", "get_collision_mask");
	ClassDB::bind_method(D_METHOD("set_physics_material_override", "physics_material_override"), &PhysXTank3D::set_physics_material_override);
	ClassDB::bind_method(D_METHOD("get_physics_material_override"), &PhysXTank3D::get_physics_material_override);
	ADD_PROPERTY(PropertyInfo(Variant::OBJECT, "physics_material_override", PROPERTY_HINT_RESOURCE_TYPE, PhysicsMaterial::get_class_static()), "set_physics_material_override", "get_physics_material_override");

	ClassDB::bind_method(D_METHOD("get_linear_velocity"), &PhysXTank3D::get_linear_velocity);
	ClassDB::bind_method(D_METHOD("get_forward_speed"), &PhysXTank3D::get_forward_speed);
	ClassDB::bind_method(D_METHOD("get_up"), &PhysXTank3D::get_up);
	ClassDB::bind_method(D_METHOD("get_forward"), &PhysXTank3D::get_forward);
	ClassDB::bind_method(D_METHOD("get_wheel_jounce", "wheel"), &PhysXTank3D::get_wheel_jounce);
	ClassDB::bind_method(D_METHOD("get_wheel_separation", "wheel"), &PhysXTank3D::get_wheel_separation);
	ClassDB::bind_method(D_METHOD("get_actor_position"), &PhysXTank3D::get_actor_position);
}
