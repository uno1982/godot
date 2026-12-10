/**************************************************************************/
/*  physx_buoyancy_3d.cpp                                                 */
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

#include "physx_buoyancy_3d.h"

#include "physx_boat_3d.h"
#include "physx_water_body_3d.h"
#include "physx_water_wake_3d.h"

#include "core/config/engine.h"
#include "core/object/class_db.h"
#include "scene/3d/physics/collision_shape_3d.h"
#include "scene/3d/physics/rigid_body_3d.h"
#include "scene/resources/3d/capsule_shape_3d.h"
#include "scene/resources/3d/cylinder_shape_3d.h"
#include "scene/resources/3d/shape_3d.h"
#include "scene/resources/3d/sphere_shape_3d.h"
#include "scene/resources/mesh.h"

void PhysXBuoyancy3D::_bind_methods() {
	ClassDB::bind_method(D_METHOD("set_water_surface_path", "path"), &PhysXBuoyancy3D::set_water_surface_path);
	ClassDB::bind_method(D_METHOD("get_water_surface_path"), &PhysXBuoyancy3D::get_water_surface_path);
	ClassDB::bind_method(D_METHOD("set_sample_points", "points"), &PhysXBuoyancy3D::set_sample_points);
	ClassDB::bind_method(D_METHOD("get_sample_points"), &PhysXBuoyancy3D::get_sample_points);
	ClassDB::bind_method(D_METHOD("set_hull_area", "area"), &PhysXBuoyancy3D::set_hull_area);
	ClassDB::bind_method(D_METHOD("get_hull_area"), &PhysXBuoyancy3D::get_hull_area);
	ClassDB::bind_method(D_METHOD("set_hull_height", "height"), &PhysXBuoyancy3D::set_hull_height);
	ClassDB::bind_method(D_METHOD("get_hull_height"), &PhysXBuoyancy3D::get_hull_height);
	ClassDB::bind_method(D_METHOD("set_draft", "draft"), &PhysXBuoyancy3D::set_draft);
	ClassDB::bind_method(D_METHOD("get_draft"), &PhysXBuoyancy3D::get_draft);
	ClassDB::bind_method(D_METHOD("set_water_density", "density"), &PhysXBuoyancy3D::set_water_density);
	ClassDB::bind_method(D_METHOD("get_water_density"), &PhysXBuoyancy3D::get_water_density);
	ClassDB::bind_method(D_METHOD("set_linear_drag", "drag"), &PhysXBuoyancy3D::set_linear_drag);
	ClassDB::bind_method(D_METHOD("get_linear_drag"), &PhysXBuoyancy3D::get_linear_drag);
	ClassDB::bind_method(D_METHOD("set_angular_drag", "drag"), &PhysXBuoyancy3D::set_angular_drag);
	ClassDB::bind_method(D_METHOD("get_angular_drag"), &PhysXBuoyancy3D::get_angular_drag);
	ClassDB::bind_method(D_METHOD("set_disturb_water", "enabled"), &PhysXBuoyancy3D::set_disturb_water);
	ClassDB::bind_method(D_METHOD("get_disturb_water"), &PhysXBuoyancy3D::get_disturb_water);
	ClassDB::bind_method(D_METHOD("set_ripple_radius", "radius"), &PhysXBuoyancy3D::set_ripple_radius);
	ClassDB::bind_method(D_METHOD("get_ripple_radius"), &PhysXBuoyancy3D::get_ripple_radius);
	ClassDB::bind_method(D_METHOD("set_ripple_rest_strength", "strength"), &PhysXBuoyancy3D::set_ripple_rest_strength);
	ClassDB::bind_method(D_METHOD("get_ripple_rest_strength"), &PhysXBuoyancy3D::get_ripple_rest_strength);
	ClassDB::bind_method(D_METHOD("set_ripple_reference_speed", "speed"), &PhysXBuoyancy3D::set_ripple_reference_speed);
	ClassDB::bind_method(D_METHOD("get_ripple_reference_speed"), &PhysXBuoyancy3D::get_ripple_reference_speed);
	ClassDB::bind_method(D_METHOD("get_submerged_fraction"), &PhysXBuoyancy3D::get_submerged_fraction);
	ClassDB::bind_method(D_METHOD("get_point_depths"), &PhysXBuoyancy3D::get_point_depths);
	ClassDB::bind_method(D_METHOD("get_effective_sample_points"), &PhysXBuoyancy3D::get_effective_sample_points);
	ClassDB::bind_method(D_METHOD("get_water_height", "world_pos"), &PhysXBuoyancy3D::get_water_height);
	ClassDB::bind_method(D_METHOD("get_water_velocity", "world_pos"), &PhysXBuoyancy3D::get_water_velocity);

	ADD_PROPERTY(PropertyInfo(Variant::NODE_PATH, "water_surface_path", PROPERTY_HINT_NODE_PATH_VALID_TYPES, "PhysXWaterBody3D"), "set_water_surface_path", "get_water_surface_path");
	ADD_GROUP("Hull", "");
	ADD_PROPERTY(PropertyInfo(Variant::PACKED_VECTOR3_ARRAY, "sample_points"), "set_sample_points", "get_sample_points");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "hull_area", PROPERTY_HINT_RANGE, "0,100,0.01,or_greater,suffix:m²"), "set_hull_area", "get_hull_area");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "hull_height", PROPERTY_HINT_RANGE, "0,10,0.01,or_greater,suffix:m"), "set_hull_height", "get_hull_height");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "draft", PROPERTY_HINT_RANGE, "0,10,0.01,or_greater,suffix:m"), "set_draft", "get_draft");
	ADD_GROUP("Water", "");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "water_density", PROPERTY_HINT_RANGE, "1,2000,1,or_greater,suffix:kg/m³"), "set_water_density", "get_water_density");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "linear_drag", PROPERTY_HINT_RANGE, "0,1000,0.1,or_greater"), "set_linear_drag", "get_linear_drag");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "angular_drag", PROPERTY_HINT_RANGE, "0,1000,0.1,or_greater"), "set_angular_drag", "get_angular_drag");
	ADD_GROUP("Ripples", "");
	ADD_PROPERTY(PropertyInfo(Variant::BOOL, "disturb_water"), "set_disturb_water", "get_disturb_water");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "ripple_radius", PROPERTY_HINT_RANGE, "0,20,0.01,or_greater,suffix:m"), "set_ripple_radius", "get_ripple_radius");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "ripple_rest_strength", PROPERTY_HINT_RANGE, "0,1,0.01"), "set_ripple_rest_strength", "get_ripple_rest_strength");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "ripple_reference_speed", PROPERTY_HINT_RANGE, "0.01,50,0.01,or_greater,suffix:m/s"), "set_ripple_reference_speed", "get_ripple_reference_speed");
}

RigidBody3D *PhysXBuoyancy3D::get_body() const {
	return Object::cast_to<RigidBody3D>(get_parent());
}

PhysXWaterBody3D *PhysXBuoyancy3D::get_water_surface() const {
	PhysXWaterBody3D *water = ObjectDB::get_instance<PhysXWaterBody3D>(water_id);
	if (water == nullptr && water_surface_path.is_empty()) {
		// No water set: the one it's in (it may enter the tree after this node, or come and go).
		water = PhysXWaterBody3D::find_for(this);
		water_id = water != nullptr ? water->get_instance_id() : ObjectID();
	}
	return water;
}

float PhysXBuoyancy3D::get_water_height(const Vector3 &p_world_pos) const {
	PhysXWaterBody3D *water = get_water_surface();
	return water != nullptr ? water->sample_height_excluding_wake(p_world_pos, wake_id) : -Math::INF;
}

Vector3 PhysXBuoyancy3D::get_water_velocity(const Vector3 &p_world_pos) const {
	PhysXWaterBody3D *water = get_water_surface();
	return water != nullptr ? water->sample_velocity(p_world_pos) : Vector3();
}

void PhysXBuoyancy3D::_resolve() {
	PhysXWaterBody3D *water = water_surface_path.is_empty() ? nullptr : Object::cast_to<PhysXWaterBody3D>(get_node_or_null(water_surface_path));
	water_id = water != nullptr ? water->get_instance_id() : ObjectID();
	_find_wake();

	// Hull bounds from the body's collision shapes, in the body's space.
	AABB bounds;
	bool have_bounds = false;
	bool is_boat = wake_id.is_valid();
	int shape_count = 0;
	CollisionShape3D *only_shape = nullptr; // when shape_count is 1
	RigidBody3D *body = get_body();
	if (body != nullptr) {
		for (int i = 0; i < body->get_child_count(); i++) {
			is_boat = is_boat || Object::cast_to<PhysXBoat3D>(body->get_child(i)) != nullptr;
			CollisionShape3D *cs = Object::cast_to<CollisionShape3D>(body->get_child(i));
			if (cs == nullptr || cs->is_disabled() || cs->get_shape().is_null()) {
				continue;
			}
			shape_count++;
			only_shape = cs;
			Ref<ArrayMesh> debug = cs->get_shape()->get_debug_mesh();
			if (debug.is_null()) {
				continue;
			}
			const AABB box = cs->get_transform().xform(debug->get_aabb());
			bounds = have_bounds ? bounds.merge(box) : box;
			have_bounds = true;
		}
	}
	if (!have_bounds) {
		bounds = AABB(Vector3(-0.5, -0.5, -0.5), Vector3(1, 1, 1));
	}

	points = sample_points;
	round_radius = 0.0f;
	block = Vector3();
	round_sphere = false;
	float round_volume = 0.0f;
	if (points.is_empty() && shape_count == 1 && !is_boat) {
		// A ball, or a log or a barrel (not a boat's hull, which has to right itself), may roll: no side of it is the
		// bottom for long. Its points are along its axis, and the water pushes below each, whichever way it's turned.
		const Ref<Shape3D> shape = only_shape->get_shape();
		const Ref<SphereShape3D> sphere = shape;
		const Ref<CapsuleShape3D> capsule = shape;
		const Ref<CylinderShape3D> cylinder = shape;
		if (sphere.is_valid()) {
			round_radius = sphere->get_radius();
			round_sphere = true;
			round_volume = 4.0f / 3.0f * Math::PI * round_radius * round_radius * round_radius;
			points.push_back(only_shape->get_transform().origin);
		} else if (capsule.is_valid() || (cylinder.is_valid() && cylinder->get_height() >= cylinder->get_radius() * 2.0f)) {
			round_radius = capsule.is_valid() ? capsule->get_radius() : cylinder->get_radius();
			const float round_length = capsule.is_valid() ? capsule->get_height() : cylinder->get_height();
			// (A capsule holds less than a cylinder as long: its ends are half balls.)
			round_volume = Math::PI * round_radius * round_radius * (capsule.is_valid() ? round_length - round_radius * 2.0f / 3.0f : round_length);
			for (int l = -1; l <= 1; l++) {
				points.push_back(only_shape->get_transform().xform(Vector3(0, round_length * 0.35f * l, 0)));
			}
		}
	}
	if (points.is_empty() && !is_boat) {
		// A crate, or anything else that may end up on its side or upside down: blocks that fill it, each pushed up from
		// its own lowest side. Two each way, three along the longest one when it's much longer.
		AABB box = bounds;
		if (hull_height > 0.0f) {
			box.size.y = hull_height;
		}
		const int longest = box.size.max_axis_index();
		int count[3] = { 2, 2, 2 };
		if (box.size[longest] > 1.5f * MAX(box.size[(longest + 1) % 3], box.size[(longest + 2) % 3])) {
			count[longest] = 3;
		}
		block = box.size * 0.5f / Vector3(count[0], count[1], count[2]);
		for (int x = 0; x < count[0]; x++) {
			for (int y = 0; y < count[1]; y++) {
				for (int z = 0; z < count[2]; z++) {
					points.push_back(box.position + block * Vector3(x * 2 + 1, y * 2 + 1, z * 2 + 1));
				}
			}
		}
	}
	if (points.is_empty()) {
		// A boat's hull: the bottom of its bounds, inset a little, three along the long axis and two across -- enough to
		// pitch and roll.
		const bool long_z = bounds.size.z >= bounds.size.x;
		const Vector3 inset = bounds.size * 0.15f;
		const float y = bounds.position.y;
		for (int l = 0; l < 3; l++) {
			for (int a = 0; a < 2; a++) {
				const float tl = l / 2.0f;
				const float ta = (float)a;
				const float x = long_z ? Math::lerp(bounds.position.x + inset.x, bounds.get_end().x - inset.x, ta) : Math::lerp(bounds.position.x + inset.x, bounds.get_end().x - inset.x, tl);
				const float z = long_z ? Math::lerp(bounds.position.z + inset.z, bounds.get_end().z - inset.z, tl) : Math::lerp(bounds.position.z + inset.z, bounds.get_end().z - inset.z, ta);
				points.push_back(Vector3(x, y, z));
			}
		}
	}
	// A hull isn't a box: about three quarters of its bounding footprint.
	area = hull_area > 0.0f ? hull_area : MAX(bounds.size.x * bounds.size.z * 0.75f, 0.01f);
	height = hull_height > 0.0f ? hull_height : MAX(bounds.size.y, 0.01f);
	if (round_radius > 0.0f) {
		// The shape is known: all of it under water holds back its own volume.
		height = hull_height > 0.0f ? hull_height : MAX(round_radius * 2.0f, 0.01f);
		area = hull_area > 0.0f ? hull_area : MAX(round_volume / height, 0.0001f);
	}
	radius = ripple_radius > 0.0f ? ripple_radius : MAX(Math::sqrt(bounds.size.x * bounds.size.z) * 0.5f, 0.1f);
	// Longer than it is wide: the water is pressed along it, not in a circle.
	half_axis = Vector3();
	half_width = MIN(bounds.size.x, bounds.size.z) * 0.5f;
	const float half_length = MAX(bounds.size.x, bounds.size.z) * 0.5f;
	if (ripple_radius <= 0.0f && half_length > half_width * 1.5f) {
		half_axis = (bounds.size.z > bounds.size.x ? Vector3(0, 0, 1) : Vector3(1, 0, 0)) * (half_length - half_width);
	}
	point_depths.resize(points.size());
	point_depths.fill(-Math::INF);
}

// Every tick: a wake can be added or removed at any time.
void PhysXBuoyancy3D::_find_wake() {
	wake_id = ObjectID();
	const Node *parent = get_parent();
	if (parent == nullptr) {
		return;
	}
	for (int i = 0; i < parent->get_child_count(); i++) {
		if (Object::cast_to<PhysXWaterWake3D>(parent->get_child(i)) != nullptr) {
			wake_id = parent->get_child(i)->get_instance_id();
		}
	}
}

// How much of the hull's volume is under water (0..1) when the water reaches p_t (0..1) of the way up it.
float PhysXBuoyancy3D::_displaced_fraction(float p_t) const {
	if (!(round_radius > 0.0f)) {
		return p_t; // straight sides
	}
	// Round underneath: the first bit of depth holds back little water, so a light ball still sits in it, not on it.
	if (round_sphere) {
		return p_t * p_t * (3.0f - 2.0f * p_t);
	}
	const float c = 1.0f - 2.0f * p_t;
	return (Math::acos(c) - c * Math::sqrt(MAX(1.0f - c * c, 0.0f))) / (float)Math::PI;
}

// With a draft set, the density at which the water holds p_mass up when the hull is that deep.
float PhysXBuoyancy3D::_effective_density(float p_mass) const {
	if (!(draft > 0.0f)) {
		return water_density;
	}
	const float t = CLAMP(draft / height, 0.01f, 1.0f);
	return p_mass / MAX(area * height * _displaced_fraction(t), 0.000001f);
}

void PhysXBuoyancy3D::_physics_step() {
	_find_wake();
	RigidBody3D *body = get_body();
	PhysXWaterBody3D *water = get_water_surface();
	if (body == nullptr || water == nullptr || points.is_empty()) {
		submerged_fraction = 0.0f;
		return;
	}
	const Transform3D xf = body->get_global_transform();
	const float g = body->get_gravity().length();
	const Vector3 up = body->get_gravity().length_squared() > 0.0f ? -body->get_gravity().normalized() : Vector3(0, 1, 0);
	const Vector3 lin = body->get_linear_velocity();
	const Vector3 ang = body->get_angular_velocity();
	const float a = area / points.size();
	const float density = _effective_density(body->get_mass());
	// How far the lowest side is below each point, and how deep that has to be for all of the point's share to be under.
	float below = round_radius;
	float full = height;
	if (block != Vector3()) {
		below = Math::abs(up.dot(xf.basis.get_column(0))) * block.x + Math::abs(up.dot(xf.basis.get_column(1))) * block.y + Math::abs(up.dot(xf.basis.get_column(2))) * block.z;
		full = MAX(below * 2.0f, 0.001f);
	}
	float used = 0.0f;
	for (int i = 0; i < points.size(); i++) {
		const Vector3 at = xf.xform(points[i]);
		const Vector3 wp = at - up * below;
		const float depth = water->sample_height_excluding_wake(wp, wake_id) - wp.y;
		point_depths.set(i, depth);
		if (!(depth > 0.0f)) {
			continue;
		}
		const float t = MIN(depth / full, 1.0f); // how far up its share the water reaches
		used += t;
		// (A round body is pushed and dragged at its axis: the water can't grip it to roll it. A block is pushed at its middle.)
		const Vector3 offset = at - xf.origin;
		// Through the water: a current carries the body along.
		const Vector3 v = lin + ang.cross(offset) - water->sample_velocity(wp);
		// Archimedes for this point's share of the footprint, plus drag on
		// the part that's in the water.
		const Vector3 lift = up * (density * g * a * height * _displaced_fraction(t));
		const Vector3 drag = v * (-linear_drag * a * t);
		if (block != Vector3()) {
			// Level with the body's center: gripped below it, a crate pulled along would trip over its own drag.
			body->apply_force(lift, offset);
			body->apply_force(drag, offset - up * offset.dot(up));
		} else {
			body->apply_force(lift + drag, offset);
		}
	}
	submerged_fraction = used / points.size();
	if (submerged_fraction > 0.0f) {
		body->apply_torque(-ang * (angular_drag * submerged_fraction));
	}

	if (disturb_water) {
		// Only near the surface, harder the faster it moves -- a still
		// floater only dimples the water.
		const float above = xf.origin.y - water->sample_height_excluding_wake(xf.origin, wake_id);
		float proximity = CLAMP(1.0f - above / radius, 0.0f, 1.0f);
		if (round_radius > 0.0f) {
			// As wide as it is at the waterline (full from half under): a light ball is mostly above the water, and
			// still pushes a wake.
			proximity = 0.0f;
			for (int i = 0; i < points.size(); i++) {
				const float c = 1.0f - CLAMP(point_depths[i] / round_radius, 0.0f, 1.0f);
				proximity += Math::sqrt(1.0f - c * c) / points.size();
			}
		}
		if (proximity > 0.0f) {
			const float speed_frac = lin.length() / ripple_reference_speed;
			const float strength = CLAMP(ripple_rest_strength + (1.0f - ripple_rest_strength) * speed_frac, ripple_rest_strength, 1.0f) * proximity;
			if (half_axis == Vector3()) {
				water->submit_sphere((int)(uint64_t)get_instance_id(), xf.origin, radius, strength);
			} else {
				const Vector3 axis = xf.basis.xform(half_axis);
				water->submit_long_body((int)(uint64_t)get_instance_id(), xf.origin, Vector2(axis.x, axis.z), half_width, radius, strength);
			}
		} else {
			water->clear_sphere((int)(uint64_t)get_instance_id());
		}
	}
}

void PhysXBuoyancy3D::_notification(int p_what) {
	switch (p_what) {
		case NOTIFICATION_READY: {
			_resolve();
			if (!Engine::get_singleton()->is_editor_hint()) {
				set_physics_process_internal(true);
			}
		} break;
		case NOTIFICATION_INTERNAL_PHYSICS_PROCESS: {
			_physics_step();
		} break;
		case NOTIFICATION_EXIT_TREE: {
			PhysXWaterBody3D *water = get_water_surface();
			if (water != nullptr) {
				water->clear_sphere((int)(uint64_t)get_instance_id());
			}
		} break;
	}
}

void PhysXBuoyancy3D::set_water_surface_path(const NodePath &p_path) {
	water_surface_path = p_path;
	if (is_inside_tree()) {
		_resolve();
	}
	update_configuration_warnings();
}

void PhysXBuoyancy3D::set_sample_points(const PackedVector3Array &p_points) {
	sample_points = p_points;
	if (is_inside_tree()) {
		_resolve();
	}
}

void PhysXBuoyancy3D::set_hull_area(float p_area) {
	hull_area = MAX(p_area, 0.0f);
	if (is_inside_tree()) {
		_resolve();
	}
}

void PhysXBuoyancy3D::set_hull_height(float p_height) {
	hull_height = MAX(p_height, 0.0f);
	if (is_inside_tree()) {
		_resolve();
	}
}

void PhysXBuoyancy3D::set_disturb_water(bool p_enabled) {
	disturb_water = p_enabled;
	PhysXWaterBody3D *water = get_water_surface();
	if (!disturb_water && water != nullptr) {
		water->clear_sphere((int)(uint64_t)get_instance_id());
	}
}

void PhysXBuoyancy3D::set_ripple_radius(float p_radius) {
	ripple_radius = MAX(p_radius, 0.0f);
	if (is_inside_tree()) {
		_resolve();
	}
}

PackedStringArray PhysXBuoyancy3D::get_configuration_warnings() const {
	PackedStringArray warnings = Node3D::get_configuration_warnings();
	if (Object::cast_to<RigidBody3D>(get_parent()) == nullptr) {
		warnings.push_back(RTR("PhysXBuoyancy3D only floats a RigidBody3D: make it a child of one."));
	}
	if (water_surface_path.is_empty() && is_inside_tree() && PhysXWaterBody3D::find_for(this) == nullptr) {
		warnings.push_back(RTR("No water to float on: add a PhysXWaterSurface3D or a PhysXFlowingWater3D to the scene, or set water_surface_path."));
	}
	return warnings;
}
