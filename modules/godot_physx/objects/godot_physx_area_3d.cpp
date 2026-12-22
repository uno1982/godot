/**************************************************************************/
/*  godot_physx_area_3d.cpp                                               */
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

#include "godot_physx_area_3d.h"

#include "../godot_physx_conversions.h"
#include "../shapes/godot_physx_shape_3d.h"
#include "../spaces/godot_physx_space_3d.h"
#include "godot_physx_body_3d.h"

#include "core/math/math_funcs.h"
#include "core/variant/variant.h"

#include <PxPhysicsAPI.h>

using namespace physx;

GodotPhysXArea3D::GodotPhysXArea3D() {}

GodotPhysXArea3D::~GodotPhysXArea3D() {
	for (const ShapeRef &sr : shapes) {
		if (sr.shape) {
			sr.shape->remove_owner(this);
		}
	}
	_destroy_actor();
}

void GodotPhysXArea3D::_destroy_actor() {
	if (!px_actor) {
		return;
	}
	_release_all_pairs();
	if (space && space->get_px_scene()) {
		space->get_px_scene()->removeActor(*px_actor);
		space->count_actor_removed();
	}
	px_actor->release();
	px_actor = nullptr;
	px_shapes.clear(); // released with the actor
	poll_bounds_dirty = true;
}

// A new (unattached) trigger shape for entry `p_idx`, or nullptr. The caller attaches + releases it.
PxShape *GodotPhysXArea3D::_create_px_shape(uint32_t p_idx) {
	const ShapeRef &sr = shapes[p_idx];
	if (sr.disabled || !sr.shape || !sr.shape->is_valid() || !space || !space->get_px_physics()) {
		return nullptr;
	}
	const GodotPhysXShape3D::ScaledGeometry sg = sr.shape->scaled_geometry(built_scale * sr.xform.basis.get_scale());
	PxShapeFlags flags = PxShapeFlag::eSCENE_QUERY_SHAPE;
	if (shapes_are_triggers) {
		flags |= PxShapeFlag::eTRIGGER_SHAPE;
	}
	PxShape *px_shape = space->get_px_physics()->createShape(sg.geom.any(), *space->get_default_material(), true, flags);
	if (!px_shape) {
		return nullptr;
	}
	px_shape->setLocalPose(to_px(sr.xform) * sg.local_pose);
	px_shape->userData = reinterpret_cast<void *>(static_cast<uintptr_t>(p_idx));
	PxFilterData fd;
	fd.word0 = collision_layer;
	fd.word1 = collision_mask;
	px_shape->setSimulationFilterData(fd);
	px_shape->setQueryFilterData(fd);
	return px_shape;
}

// Entry `p_idx` on the LIVE actor: same geometry type → setGeometry + setLocalPose (overlaps stay, a resized hurtbox
// just resizes); otherwise the old trigger shape is detached (its overlaps taken back) and a new one attached.
// False = no live actor.
bool GodotPhysXArea3D::_edit_shape_in_place(uint32_t p_idx) {
	if (!px_actor || !space || !space->get_px_scene()) {
		return false;
	}
	poll_bounds_dirty = true;
	if (px_shapes.size() < shapes.size()) {
		const uint32_t old_size = px_shapes.size();
		px_shapes.resize(shapes.size());
		for (uint32_t i = old_size; i < px_shapes.size(); i++) {
			px_shapes[i] = nullptr;
		}
	}
	const ShapeRef &sr = shapes[p_idx];
	const bool want = !sr.disabled && sr.shape && sr.shape->is_valid();
	PxShape *old = px_shapes[p_idx];
	if (want && old) {
		const GodotPhysXShape3D::ScaledGeometry sg = sr.shape->scaled_geometry(built_scale * sr.xform.basis.get_scale());
		if (sg.geom.getType() == old->getGeometry().getType()) {
			old->setGeometry(sg.geom.any());
			old->setLocalPose(to_px(sr.xform) * sg.local_pose);
			return true;
		}
	}
	if (old) {
		_release_area_shape_pairs((int)p_idx);
		px_actor->detachShape(*old);
		px_shapes[p_idx] = nullptr;
	}
	if (want) {
		if (PxShape *s = _create_px_shape(p_idx)) {
			px_actor->attachShape(*s);
			s->release();
			px_shapes[p_idx] = s;
		}
	}
	return true;
}

void GodotPhysXArea3D::_release_area_shape_pairs(int p_area_shape) {
	LocalVector<OverlapKey> keys;
	LocalVector<GodotPhysXBody3D *> bodies;
	for (const KeyValue<OverlapKey, ActivePair> &E : active_pairs) {
		if ((int)(E.key.shape_pair & 0xFFFF) == p_area_shape) {
			keys.push_back(E.key);
			bodies.push_back(E.value.body);
		}
	}
	for (uint32_t i = 0; i < keys.size(); i++) {
		HashMap<OverlapKey, ActivePair, OverlapKeyHasher>::Iterator it = active_pairs.find(keys[i]);
		const int n = it ? it->value.count : 0;
		for (int j = 0; j < n; j++) {
			report_body_overlap(bodies[i], (int)(keys[i].shape_pair >> 16), p_area_shape, false);
		}
	}
}

void GodotPhysXArea3D::body_shape_gone(GodotPhysXBody3D *p_body, int p_body_shape) {
	if (!p_body || active_pairs.is_empty()) {
		return;
	}
	LocalVector<OverlapKey> keys;
	for (const KeyValue<OverlapKey, ActivePair> &E : active_pairs) {
		if (E.value.body == p_body && (int)(E.key.shape_pair >> 16) == p_body_shape) {
			keys.push_back(E.key);
		}
	}
	for (const OverlapKey &k : keys) {
		HashMap<OverlapKey, ActivePair, OverlapKeyHasher>::Iterator it = active_pairs.find(k);
		const int n = it ? it->value.count : 0;
		for (int i = 0; i < n; i++) {
			report_body_overlap(p_body, p_body_shape, (int)(k.shape_pair & 0xFFFF), false);
		}
	}
}

void GodotPhysXArea3D::_build_actor() {
	_destroy_actor();
	if (!space) {
		return;
	}
	PxPhysics *physics = space->get_px_physics();
	PxScene *scene = space->get_px_scene();
	ERR_FAIL_NULL(physics);
	ERR_FAIL_NULL(scene);
	ERR_FAIL_NULL(space->get_default_material());

	// Kinematic, not static: PhysX never pairs two static actors, so a static area could never see a StaticBody3D (Godot
	// Physics and Jolt do), and an area that moves every step (a hitbox) is a static the static pruner keeps
	// rebuilding. The scene keeps kinematic-static / kinematic-kinematic pairs for the filter shader, which lets only
	// an area's triggers through.
	PxRigidDynamic *dyn = physics->createRigidDynamic(to_px(area_transform));
	ERR_FAIL_NULL(dyn);
	dyn->setRigidBodyFlag(PxRigidBodyFlag::eKINEMATIC, true);
	dyn->setActorFlag(PxActorFlag::eDISABLE_GRAVITY, true);
	dyn->setName(ACTOR_NAME);
	px_actor = dyn;
	shapes_are_triggers = _wants_triggers();
	px_actor->userData = this;
	built_scale = area_transform.basis.get_scale();

	px_shapes.resize(shapes.size());
	for (uint32_t i = 0; i < shapes.size(); i++) {
		px_shapes[i] = nullptr;
		if (PxShape *px_shape = _create_px_shape(i)) {
			px_actor->attachShape(*px_shape);
			px_shape->release();
			px_shapes[i] = px_shape;
		}
	}

	_apply_filter_data();
	scene->addActor(*px_actor);
	space->count_actor_added();
}

void GodotPhysXArea3D::_apply_filter_data() {
	if (!px_actor) {
		return;
	}
	PxFilterData fd;
	fd.word0 = collision_layer;
	fd.word1 = collision_mask;
	fd.word2 = 0;
	fd.word3 = 0;

	const PxU32 nb = px_actor->getNbShapes();
	LocalVector<PxShape *> all;
	all.resize(nb);
	px_actor->getShapes(all.ptr(), nb);
	for (PxU32 i = 0; i < nb; i++) {
		all[i]->setSimulationFilterData(fd);
		all[i]->setQueryFilterData(fd);
	}
}

void GodotPhysXArea3D::set_space(GodotPhysXSpace3D *p_space) {
	if (space == p_space) {
		return;
	}
	_destroy_actor();
	if (space) {
		space->unregister_area(this);
	}
	space = p_space;
	if (space) {
		space->register_area(this);
		_build_actor();
	}
}

void GodotPhysXArea3D::set_monitor_callback(const Callable &p_callback) {
	monitor_callback = p_callback;
	if (monitor_callback.is_null()) {
		pending.clear(); // (Area3D forgets its bodies itself when monitoring goes off)
	}
	_refresh_role();
}

void GodotPhysXArea3D::set_area_monitor_callback(const Callable &p_callback) {
	area_monitor_callback = p_callback;
	if (area_monitor_callback.is_null()) {
		pending_areas.clear();
	}
	_refresh_role();
}

// After a callback or an override changed: the space's lists of areas to call back / to apply, and whether the
// shapes are triggers. Turning triggers off forgets the overlapping bodies (nothing reports them any more); turning
// them on lets PhysX find the bodies already inside as new pairs on the next step, so a monitor sees them enter.
void GodotPhysXArea3D::_refresh_role() {
	if (space) {
		space->update_area_role(this);
	}
	const bool want = _wants_triggers();
	if (want == shapes_are_triggers || !px_actor) {
		shapes_are_triggers = want; // (no actor: the shapes are made with it)
		return;
	}
	shapes_are_triggers = want;
	if (!want) {
		_release_all_pairs();
	}
	for (PxShape *s : px_shapes) {
		if (s) {
			s->setFlag(PxShapeFlag::eTRIGGER_SHAPE, want);
		}
	}
}

// Shape edits update the live trigger actor in place; only removing a shape that isn't the last (later indices
// shift) or no actor yet builds it anew.
void GodotPhysXArea3D::add_shape(GodotPhysXShape3D *p_shape, const Transform3D &p_xform, bool p_disabled) {
	ShapeRef sr;
	sr.shape = p_shape;
	sr.xform = p_xform;
	sr.disabled = p_disabled;
	shapes.push_back(sr);
	if (p_shape) {
		p_shape->add_owner(this);
	}
	if (space && !_edit_shape_in_place(shapes.size() - 1)) {
		_build_actor();
	}
}

void GodotPhysXArea3D::set_shape(int p_idx, GodotPhysXShape3D *p_shape) {
	ERR_FAIL_INDEX(p_idx, (int)shapes.size());
	if (shapes[p_idx].shape == p_shape) {
		return;
	}
	if (shapes[p_idx].shape) {
		shapes[p_idx].shape->remove_owner(this);
	}
	shapes[p_idx].shape = p_shape;
	if (p_shape) {
		p_shape->add_owner(this);
	}
	if (space && !_edit_shape_in_place(p_idx)) {
		_build_actor();
	}
}

void GodotPhysXArea3D::set_shape_transform(int p_idx, const Transform3D &p_xform) {
	ERR_FAIL_INDEX(p_idx, (int)shapes.size());
	shapes[p_idx].xform = p_xform;
	if (space && !_edit_shape_in_place(p_idx)) {
		_build_actor();
	}
}

void GodotPhysXArea3D::set_shape_disabled(int p_idx, bool p_disabled) {
	ERR_FAIL_INDEX(p_idx, (int)shapes.size());
	if (shapes[p_idx].disabled == p_disabled) {
		return;
	}
	shapes[p_idx].disabled = p_disabled;
	if (space && !_edit_shape_in_place(p_idx)) {
		_build_actor();
	}
}

void GodotPhysXArea3D::remove_shape(int p_idx) {
	ERR_FAIL_INDEX(p_idx, (int)shapes.size());
	if (shapes[p_idx].shape) {
		shapes[p_idx].shape->remove_owner(this);
	}
	if (space && px_actor && p_idx == (int)shapes.size() - 1) {
		shapes[p_idx].disabled = true; // the last one: detach it in place
		_edit_shape_in_place(p_idx);
		shapes.remove_at(p_idx);
		px_shapes.resize(MIN(px_shapes.size(), shapes.size()));
		return;
	}
	shapes.remove_at(p_idx);
	if (space) {
		_build_actor();
	}
}

void GodotPhysXArea3D::clear_shapes() {
	for (const ShapeRef &sr : shapes) {
		if (sr.shape) {
			sr.shape->remove_owner(this);
		}
	}
	shapes.clear();
	if (space) {
		_build_actor();
	}
}

void GodotPhysXArea3D::shape_freed(GodotPhysXShape3D *p_shape) {
	bool removed = false;
	for (int i = (int)shapes.size() - 1; i >= 0; i--) {
		if (shapes[i].shape == p_shape) {
			p_shape->remove_owner(this);
			shapes.remove_at(i);
			removed = true;
		}
	}
	if (removed && space) {
		_build_actor();
	}
}

const GodotPhysXArea3D::ShapeRef *GodotPhysXArea3D::get_shape_ref(int p_idx) const {
	ERR_FAIL_INDEX_V(p_idx, (int)shapes.size(), nullptr);
	return &shapes[p_idx];
}

void GodotPhysXArea3D::set_transform(const Transform3D &p_transform) {
	area_transform = p_transform;
	if (px_actor) {
		if (!area_transform.basis.get_scale().is_equal_approx(built_scale)) {
			// scale changed -- the shapes take it in place (PhysX poses carry no scale)
			built_scale = area_transform.basis.get_scale();
			for (uint32_t i = 0; i < shapes.size(); i++) {
				if (!_edit_shape_in_place(i)) {
					_build_actor();
					return;
				}
			}
		}
		px_actor->setGlobalPose(to_px(area_transform));
	}
}

void GodotPhysXArea3D::set_collision_layer(uint32_t p_layer) {
	collision_layer = p_layer;
	_apply_filter_data();
}

void GodotPhysXArea3D::set_collision_mask(uint32_t p_mask) {
	collision_mask = p_mask;
	_apply_filter_data();
}

void GodotPhysXArea3D::report_body_overlap(GodotPhysXBody3D *p_body, int p_body_shape, int p_area_shape, bool p_entered) {
	if (!p_body) {
		return;
	}

	OverlapKey key;
	key.body_rid = p_body->get_self();
	key.shape_pair = ((uint32_t)p_body_shape << 16) | ((uint32_t)p_area_shape & 0xFFFF);
	if (p_entered) {
		ActivePair &ap = active_pairs[key];
		ap.body = p_body;
		ap.count++;
	} else {
		HashMap<OverlapKey, ActivePair, OverlapKeyHasher>::Iterator ait = active_pairs.find(key);
		if (!ait) {
			return; // already taken back (the old actor's pair, released at its rebuild)
		}
		if (--ait->value.count <= 0) {
			active_pairs.remove(ait);
		}
	}

	// Track the set of overlapping bodies (refcounted by shape pair) so the space
	// can apply gravity/damp/wind overrides even when no monitor callback is set.
	if (p_entered) {
		if (++overlapping_bodies[p_body] == 1 && space) {
			space->area_forces_changed();
		}
	} else {
		HashMap<GodotPhysXBody3D *, uint32_t>::Iterator it = overlapping_bodies.find(p_body);
		if (it) {
			if (it->value <= 1) {
				overlapping_bodies.remove(it);
				if (space) {
					space->area_forces_changed();
				}
			} else {
				it->value--;
			}
		}
	}

	if (monitor_callback.is_null()) {
		return;
	}
	OverlapState &st = pending[key];
	st.instance_id = p_body->get_instance_id();
	st.delta += p_entered ? 1 : -1;
}

bool GodotPhysXArea3D::refresh_poll_bounds() {
	// Unchanged while the actor stays where they were read and its shapes weren't edited (_build_actor and
	// _edit_shape_in_place mark them dirty): re-reading every shape's world bounds of thousands of resting areas each
	// step was most of the polling's cost.
	if (px_actor && !poll_bounds_dirty && px_actor->getGlobalPose() == poll_pose) {
		return false;
	}
	poll_aabb_valid = false;
	poll_shapes.clear();
	poll_shape_aabbs.clear();
	if (!px_actor) {
		poll_bounds_dirty = true;
		return true;
	}
	poll_bounds_dirty = false;
	poll_pose = px_actor->getGlobalPose();
	const PxU32 nb = px_actor->getNbShapes();
	poll_shapes.resize(nb);
	poll_shape_aabbs.resize(nb);
	if (nb == 0) {
		return true;
	}
	px_actor->getShapes(poll_shapes.ptr(), nb);
	for (PxU32 i = 0; i < nb; i++) {
		const PxBounds3 b = PxShapeExt::getWorldBounds(*poll_shapes[i], *px_actor, 1.01f);
		const AABB a(to_godot(b.minimum), to_godot(b.maximum - b.minimum));
		poll_shape_aabbs[i] = a;
		poll_aabb = poll_aabb_valid ? poll_aabb.merge(a) : a;
		poll_aabb_valid = true;
	}
	return true;
}

void GodotPhysXArea3D::poll_area_overlap(GodotPhysXArea3D *p_other) {
	if (!p_other || area_monitor_callback.is_null()) {
		return;
	}
	PxRigidActor *other_actor = p_other->get_px_actor();
	if (!px_actor || !other_actor) {
		return;
	}
	// Same bidirectional layer/mask convention as godot_physx_filter_shader()
	// applies to every other collision pair in this module.
	const bool collide = (collision_layer & p_other->get_collision_mask()) || (p_other->get_collision_layer() & collision_mask);
	if (!collide) {
		return;
	}

	// Exact tests only where the world bounds (refreshed once per step by the space) meet: the actor's first, then
	// each shape pair's. (Testing every shape pair of every monitoring x monitorable area each step was the cost:
	// 28 rock-wake areas of ~80 shapes each x 111 monitorable areas = 30+ ms a step.)
	const bool bounds_meet = poll_aabb_valid && p_other->poll_aabb_valid && poll_aabb.intersects(p_other->poll_aabb);
	if (!bounds_meet) {
		// Apart, and nothing touching from before to report leaving: nothing to do (most pairs, every step).
		const RID other = p_other->get_self();
		bool was_touching = false;
		for (const AreaOverlapKey &key : touching_areas) {
			if (key.other_area_rid == other) {
				was_touching = true;
				break;
			}
		}
		if (!was_touching) {
			return;
		}
	}
	HashSet<AreaOverlapKey, AreaOverlapKeyHasher> touching_now;
	if (bounds_meet) {
		const PxTransform self_pose = px_actor->getGlobalPose();
		const PxTransform other_pose = other_actor->getGlobalPose();
		const AABB &other_aabb = p_other->poll_aabb;
		for (uint32_t i = 0; i < poll_shapes.size(); i++) {
			PxShape *ss = poll_shapes[i];
			if (!ss || !poll_shape_aabbs[i].intersects(other_aabb)) {
				continue;
			}
			const PxTransform self_shape_pose = self_pose * ss->getLocalPose();
			const int self_idx = (int)reinterpret_cast<uintptr_t>(ss->userData);
			for (uint32_t j = 0; j < p_other->poll_shapes.size(); j++) {
				PxShape *os = p_other->poll_shapes[j];
				if (!os || !poll_shape_aabbs[i].intersects(p_other->poll_shape_aabbs[j])) {
					continue;
				}
				const PxTransform other_shape_pose = other_pose * os->getLocalPose();
				if (!PxGeometryQuery::overlap(ss->getGeometry(), self_shape_pose, os->getGeometry(), other_shape_pose)) {
					continue;
				}
				const int other_idx = (int)reinterpret_cast<uintptr_t>(os->userData);
				AreaOverlapKey key;
				key.other_area_rid = p_other->get_self();
				key.shape_pair = ((uint32_t)other_idx << 16) | ((uint32_t)self_idx & 0xFFFF);
				touching_now.insert(key);
			}
		}
	}

	// touching_areas holds state for EVERY other area this one polls against,
	// not just p_other -- only add/remove p_other's own keys below, never
	// blanket-replace the set (this area may be polled against several other
	// areas in the same step's _detect_area_overlaps() pass).
	const RID other_rid = p_other->get_self();

	// New pairs since the last poll of this specific p_other -> enter.
	for (const AreaOverlapKey &key : touching_now) {
		if (!touching_areas.has(key)) {
			AreaOverlapState &st = pending_areas[key];
			st.instance_id = p_other->get_instance_id();
			st.delta += 1;
		}
	}
	// This other area's pairs that stopped touching -> exit.
	LocalVector<AreaOverlapKey> stale;
	for (const AreaOverlapKey &key : touching_areas) {
		if (key.other_area_rid != other_rid) {
			continue; // belongs to a different p_other -- not this poll's concern
		}
		if (!touching_now.has(key)) {
			AreaOverlapState &st = pending_areas[key];
			st.instance_id = p_other->get_instance_id();
			st.delta -= 1;
			stale.push_back(key);
		}
	}
	for (const AreaOverlapKey &key : stale) {
		touching_areas.erase(key);
	}
	for (const AreaOverlapKey &key : touching_now) {
		touching_areas.insert(key);
	}
}

void GodotPhysXArea3D::area_removed(GodotPhysXArea3D *p_other) {
	if (!p_other) {
		return;
	}
	const RID other_rid = p_other->get_self();
	LocalVector<AreaOverlapKey> stale;
	for (const AreaOverlapKey &key : touching_areas) {
		if (key.other_area_rid == other_rid) {
			stale.push_back(key);
		}
	}
	for (const AreaOverlapKey &key : stale) {
		touching_areas.erase(key);
	}
}

void GodotPhysXArea3D::set_param(PhysicsServer3D::AreaParameter p_param, const Variant &p_value) {
	switch (p_param) {
		case PhysicsServer3D::AREA_PARAM_GRAVITY_OVERRIDE_MODE:
			gravity_override_mode = (PhysicsServer3D::AreaSpaceOverrideMode)(int)p_value;
			break;
		case PhysicsServer3D::AREA_PARAM_GRAVITY:
			gravity = p_value;
			break;
		case PhysicsServer3D::AREA_PARAM_GRAVITY_VECTOR:
			gravity_vector = p_value;
			break;
		case PhysicsServer3D::AREA_PARAM_GRAVITY_IS_POINT:
			gravity_is_point = p_value;
			break;
		case PhysicsServer3D::AREA_PARAM_GRAVITY_POINT_UNIT_DISTANCE:
			gravity_point_unit_distance = p_value;
			break;
		case PhysicsServer3D::AREA_PARAM_LINEAR_DAMP_OVERRIDE_MODE:
			linear_damp_override_mode = (PhysicsServer3D::AreaSpaceOverrideMode)(int)p_value;
			break;
		case PhysicsServer3D::AREA_PARAM_LINEAR_DAMP:
			linear_damp = p_value;
			break;
		case PhysicsServer3D::AREA_PARAM_ANGULAR_DAMP_OVERRIDE_MODE:
			angular_damp_override_mode = (PhysicsServer3D::AreaSpaceOverrideMode)(int)p_value;
			break;
		case PhysicsServer3D::AREA_PARAM_ANGULAR_DAMP:
			angular_damp = p_value;
			break;
		case PhysicsServer3D::AREA_PARAM_PRIORITY:
			priority = p_value;
			break;
		case PhysicsServer3D::AREA_PARAM_WIND_FORCE_MAGNITUDE:
			wind_force_magnitude = p_value;
			break;
		case PhysicsServer3D::AREA_PARAM_WIND_SOURCE:
			wind_source = p_value;
			break;
		case PhysicsServer3D::AREA_PARAM_WIND_DIRECTION:
			wind_direction = p_value;
			break;
		case PhysicsServer3D::AREA_PARAM_WIND_ATTENUATION_FACTOR:
			wind_attenuation_factor = p_value;
			break;
		default:
			break;
	}
	if (has_force_override() != (space && space->is_override_area(this))) {
		_refresh_role();
	}
	if (space) {
		space->area_forces_changed(); // (the priority or a mode may have changed)
	}
	// A new gravity or wind wakes the bodies inside (as on Jolt): resting ones get no area force while asleep.
	switch (p_param) {
		case PhysicsServer3D::AREA_PARAM_LINEAR_DAMP_OVERRIDE_MODE:
		case PhysicsServer3D::AREA_PARAM_LINEAR_DAMP:
		case PhysicsServer3D::AREA_PARAM_ANGULAR_DAMP_OVERRIDE_MODE:
		case PhysicsServer3D::AREA_PARAM_ANGULAR_DAMP:
			break;
		default:
			for (const KeyValue<GodotPhysXBody3D *, uint32_t> &E : overlapping_bodies) {
				E.key->set_sleep_state(false);
			}
			break;
	}
}

Variant GodotPhysXArea3D::get_param(PhysicsServer3D::AreaParameter p_param) const {
	switch (p_param) {
		case PhysicsServer3D::AREA_PARAM_GRAVITY_OVERRIDE_MODE:
			return gravity_override_mode;
		case PhysicsServer3D::AREA_PARAM_GRAVITY:
			return gravity;
		case PhysicsServer3D::AREA_PARAM_GRAVITY_VECTOR:
			return gravity_vector;
		case PhysicsServer3D::AREA_PARAM_GRAVITY_IS_POINT:
			return gravity_is_point;
		case PhysicsServer3D::AREA_PARAM_GRAVITY_POINT_UNIT_DISTANCE:
			return gravity_point_unit_distance;
		case PhysicsServer3D::AREA_PARAM_LINEAR_DAMP_OVERRIDE_MODE:
			return linear_damp_override_mode;
		case PhysicsServer3D::AREA_PARAM_LINEAR_DAMP:
			return linear_damp;
		case PhysicsServer3D::AREA_PARAM_ANGULAR_DAMP_OVERRIDE_MODE:
			return angular_damp_override_mode;
		case PhysicsServer3D::AREA_PARAM_ANGULAR_DAMP:
			return angular_damp;
		case PhysicsServer3D::AREA_PARAM_PRIORITY:
			return priority;
		case PhysicsServer3D::AREA_PARAM_WIND_FORCE_MAGNITUDE:
			return wind_force_magnitude;
		case PhysicsServer3D::AREA_PARAM_WIND_SOURCE:
			return wind_source;
		case PhysicsServer3D::AREA_PARAM_WIND_DIRECTION:
			return wind_direction;
		case PhysicsServer3D::AREA_PARAM_WIND_ATTENUATION_FACTOR:
			return wind_attenuation_factor;
		default:
			return Variant();
	}
}

Vector3 GodotPhysXArea3D::gravity_at(const Vector3 &p_position) const {
	if (!gravity_is_point) {
		return gravity_vector * gravity;
	}
	const Vector3 point = area_transform.xform(gravity_vector);
	const Vector3 to_point = point - p_position;
	const real_t dist_sq = MAX(to_point.length_squared(), (real_t)CMP_EPSILON);
	const Vector3 dir = to_point / Math::sqrt(dist_sq);
	if (gravity_point_unit_distance <= 0.0) {
		return dir * gravity;
	}
	const real_t unit_sq = gravity_point_unit_distance * gravity_point_unit_distance;
	return dir * (gravity * unit_sq / dist_sq);
}

Vector3 GodotPhysXArea3D::wind_at(const Vector3 &p_position) const {
	if (wind_force_magnitude == 0.0 || wind_direction.length_squared() < CMP_EPSILON) {
		return Vector3();
	}
	const Vector3 dir = wind_direction.normalized();
	real_t attenuation = 1.0;
	if (wind_attenuation_factor != 0.0) {
		const real_t along = MAX((p_position - wind_source).dot(dir), (real_t)1.0);
		attenuation = Math::pow(along, -wind_attenuation_factor);
	}
	return dir * (wind_force_magnitude * attenuation);
}

void GodotPhysXArea3D::call_queries() {
	if (!monitor_callback.is_null() && !pending.is_empty()) {
		Variant args[5];
		const Variant *argp[5] = { &args[0], &args[1], &args[2], &args[3], &args[4] };

		for (const KeyValue<OverlapKey, OverlapState> &E : pending) {
			if (E.value.delta == 0) {
				continue;
			}
			args[0] = E.value.delta > 0 ? PhysicsServer3D::AREA_BODY_ADDED : PhysicsServer3D::AREA_BODY_REMOVED;
			args[1] = E.key.body_rid;
			args[2] = E.value.instance_id;
			args[3] = (int)(E.key.shape_pair >> 16); // body shape
			args[4] = (int)(E.key.shape_pair & 0xFFFF); // area shape

			Callable::CallError ce;
			Variant ret;
			monitor_callback.callp(argp, 5, ret, ce);
		}
		pending.clear();
	}

	if (!area_monitor_callback.is_null() && !pending_areas.is_empty()) {
		Variant args[5];
		const Variant *argp[5] = { &args[0], &args[1], &args[2], &args[3], &args[4] };

		for (const KeyValue<AreaOverlapKey, AreaOverlapState> &E : pending_areas) {
			if (E.value.delta == 0) {
				continue;
			}
			args[0] = E.value.delta > 0 ? PhysicsServer3D::AREA_BODY_ADDED : PhysicsServer3D::AREA_BODY_REMOVED;
			args[1] = E.key.other_area_rid;
			args[2] = E.value.instance_id;
			args[3] = (int)(E.key.shape_pair >> 16); // other area's shape
			args[4] = (int)(E.key.shape_pair & 0xFFFF); // this area's shape

			Callable::CallError ce;
			Variant ret;
			area_monitor_callback.callp(argp, 5, ret, ce);
		}
		pending_areas.clear();
	}
}

void GodotPhysXArea3D::body_actor_gone(GodotPhysXBody3D *p_body) {
	if (!p_body || active_pairs.is_empty()) {
		return;
	}
	LocalVector<OverlapKey> keys;
	for (const KeyValue<OverlapKey, ActivePair> &E : active_pairs) {
		if (E.value.body == p_body) {
			keys.push_back(E.key);
		}
	}
	for (const OverlapKey &k : keys) {
		HashMap<OverlapKey, ActivePair, OverlapKeyHasher>::Iterator it = active_pairs.find(k);
		const int n = it ? it->value.count : 0;
		for (int i = 0; i < n; i++) {
			report_body_overlap(p_body, (int)(k.shape_pair >> 16), (int)(k.shape_pair & 0xFFFF), false);
		}
	}
}

void GodotPhysXArea3D::_release_all_pairs() {
	LocalVector<GodotPhysXBody3D *> bodies;
	for (const KeyValue<OverlapKey, ActivePair> &E : active_pairs) {
		if (E.value.body && bodies.find(E.value.body) < 0) {
			bodies.push_back(E.value.body);
		}
	}
	for (GodotPhysXBody3D *b : bodies) {
		body_actor_gone(b);
	}
}

void GodotPhysXArea3D::shape_changed(GodotPhysXShape3D *p_shape) {
	if (!space) {
		return;
	}
	for (uint32_t i = 0; i < shapes.size(); i++) {
		if (shapes[i].shape == p_shape && !_edit_shape_in_place(i)) {
			_build_actor();
			return;
		}
	}
}
