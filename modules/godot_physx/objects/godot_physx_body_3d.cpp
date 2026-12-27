/**************************************************************************/
/*  godot_physx_body_3d.cpp                                               */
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

#include "godot_physx_body_3d.h"

#include "../godot_physx_conversions.h"
#include "../godot_physx_project_settings.h"
#include "../joints/godot_physx_joint_3d.h"
#include "../shapes/godot_physx_shape_3d.h"
#include "../spaces/godot_physx_direct_state_3d.h"
#include "../spaces/godot_physx_space_3d.h"
#include "godot_physx_material.h"

#include <PxPhysicsAPI.h>

using namespace physx;

GodotPhysXBody3D::GodotPhysXBody3D() {}

GodotPhysXBody3D::~GodotPhysXBody3D() {
	set_vehicle_actor(nullptr);
	// Copy: joint->body_removed() mutates our `joints` set.
	LocalVector<GodotPhysXJoint3D *> js;
	for (GodotPhysXJoint3D *j : joints) {
		js.push_back(j);
	}
	for (GodotPhysXJoint3D *j : js) {
		j->body_removed(this);
	}
	joints.clear();

	for (const ShapeRef &sr : shapes) {
		if (sr.shape) {
			sr.shape->remove_owner(this);
		}
	}
	_destroy_actor();
	if (px_material) {
		// (not released here: its handle must not be reused before a GPU scene has synced the removal)
		GodotPhysXSpace3D::defer_material_release(px_material);
		px_material = nullptr;
	}
	if (direct_state) {
		memdelete(direct_state);
	}
}

PxMaterial *GodotPhysXBody3D::_get_material() {
	if (!px_material && space && space->get_px_physics()) {
		px_material = space->get_px_physics()->createMaterial(
				(PxReal)Math::abs(friction), (PxReal)Math::abs(friction), (PxReal)CLAMP(bounce, (real_t)0.0, (real_t)1.0));
		if (px_material) {
			godot_physx_apply_material(px_material, friction, bounce);
		}
	}
	return px_material ? px_material : (space ? space->get_default_material() : nullptr);
}

bool GodotPhysXBody3D::_is_dynamic() const {
	return mode == PhysicsServer3D::BODY_MODE_RIGID || mode == PhysicsServer3D::BODY_MODE_RIGID_LINEAR;
}

void GodotPhysXBody3D::_destroy_actor() {
	if (!px_actor) {
		return;
	}
	if (space) {
		space->body_actor_gone(this); // the areas it overlaps take their pairs back (an exit unless it re-enters)
	}
	if (space && space->get_px_scene()) {
		space->get_px_scene()->removeActor(*px_actor);
		space->count_actor_removed();
	}
	px_actor->release();
	px_actor = nullptr;
	px_shapes.clear(); // released with the actor
}

// Whether shape `p_idx` gets a PhysX shape on the current actor.
bool GodotPhysXBody3D::_shape_wanted(uint32_t p_idx) const {
	const ShapeRef &sr = shapes[p_idx];
	if (sr.disabled || !sr.shape || !sr.shape->is_valid()) {
		return false;
	}
	const bool non_kinematic_dynamic = _is_dynamic() && mode != PhysicsServer3D::BODY_MODE_KINEMATIC;
	return !(sr.shape->is_static_only() && non_kinematic_dynamic);
}

bool GodotPhysXBody3D::_has_static_only_shape() const {
	for (const ShapeRef &sr : shapes) {
		if (!sr.disabled && sr.shape && sr.shape->is_valid() && sr.shape->is_static_only()) {
			return true;
		}
	}
	return false;
}

// A new (unattached) PhysX shape for entry `p_idx`, or nullptr. The caller attaches + releases it.
PxShape *GodotPhysXBody3D::_create_px_shape(uint32_t p_idx) {
	if (!_shape_wanted(p_idx)) {
		return nullptr;
	}
	PxPhysics *physics = space ? space->get_px_physics() : nullptr;
	PxMaterial *material = _get_material();
	if (!physics || !material) {
		return nullptr;
	}
	const ShapeRef &sr = shapes[p_idx];
	const GodotPhysXShape3D::ScaledGeometry sg = sr.shape->scaled_geometry(built_scale * sr.xform.basis.get_scale());
	PxShape *px_shape = physics->createShape(sg.geom.any(), *material, true);
	if (!px_shape) {
		ERR_PRINT_ONCE(vformat("PhysX: createShape failed for geometry type %d.", (int)sg.geom.getType()));
		return nullptr;
	}
	px_shape->setLocalPose(to_px(sr.xform) * sg.local_pose);
	// Store the Godot shape index so queries can report body_shape.
	px_shape->userData = reinterpret_cast<void *>(static_cast<uintptr_t>(p_idx));
	const PxFilterData fd = _filter_data();
	px_shape->setSimulationFilterData(fd);
	px_shape->setQueryFilterData(fd);
	return px_shape;
}

// Bring entry `p_idx`'s PhysX shape up to date on the LIVE actor: same geometry type → setGeometry + setLocalPose
// (the actor, its joints, contacts and area overlaps all stay); otherwise the old one is detached (the areas it was in
// take that pair back -- PhysX reports a detached shape's trigger pairs as removed) and a new one attached. False =
// no live actor (the caller builds one).
bool GodotPhysXBody3D::_edit_shape_in_place(uint32_t p_idx) {
	if (!px_actor || !space || !space->get_px_scene()) {
		return false;
	}
	if (px_shapes.size() < shapes.size()) {
		const uint32_t old_size = px_shapes.size();
		px_shapes.resize(shapes.size());
		for (uint32_t i = old_size; i < px_shapes.size(); i++) {
			px_shapes[i] = nullptr;
		}
	}
	PxShape *old = px_shapes[p_idx];
	const bool want = _shape_wanted(p_idx);
	if (want && old) {
		const ShapeRef &sr = shapes[p_idx];
		const GodotPhysXShape3D::ScaledGeometry sg = sr.shape->scaled_geometry(built_scale * sr.xform.basis.get_scale());
		if (sg.geom.getType() == old->getGeometry().getType()) {
			old->setGeometry(sg.geom.any());
			old->setLocalPose(to_px(sr.xform) * sg.local_pose);
			return true;
		}
	}
	if (old) {
		space->body_shape_gone(this, (int)p_idx);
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

// After in-place shape edits: separation rays, mass + inertia from the new shapes, and a wake (like Jolt: a body
// whose shape changed is re-checked against what it rests on).
void GodotPhysXBody3D::_shapes_edited() {
	if (!px_actor || !space) {
		return;
	}
	const bool non_kinematic_dynamic = _is_dynamic() && mode != PhysicsServer3D::BODY_MODE_KINEMATIC;
	bool has_separation_ray = false;
	for (const ShapeRef &sr : shapes) {
		if (!sr.disabled && sr.shape && sr.shape->is_separation_ray()) {
			has_separation_ray = true;
		}
	}
	space->set_body_separation_rays(this, has_separation_ray && non_kinematic_dynamic);
	if (PxRigidDynamic *dyn = px_actor->is<PxRigidDynamic>()) {
		if (non_kinematic_dynamic) {
			_update_mass_properties();
			if (dyn->getScene()) {
				dyn->wakeUp();
			}
		}
	}
}

void GodotPhysXBody3D::_build_actor() {
	_destroy_actor();

	if (!space) {
		return;
	}
	PxPhysics *physics = space->get_px_physics();
	PxScene *scene = space->get_px_scene();
	PxMaterial *material = _get_material();
	ERR_FAIL_NULL(physics);
	ERR_FAIL_NULL(scene);
	ERR_FAIL_NULL(material);

	const PxTransform pose = to_px(body_transform);

	if (_is_dynamic()) {
		PxRigidDynamic *dyn = physics->createRigidDynamic(pose);
		ERR_FAIL_NULL(dyn);
		px_actor = dyn;
		if (mode == PhysicsServer3D::BODY_MODE_KINEMATIC) {
			dyn->setRigidBodyFlag(PxRigidBodyFlag::eKINEMATIC, true);
		}
		dyn->setLinearVelocity(to_px(linear_velocity));
		dyn->setAngularVelocity(to_px(angular_velocity));
	} else if (mode == PhysicsServer3D::BODY_MODE_KINEMATIC) {
		PxRigidDynamic *dyn = physics->createRigidDynamic(pose);
		ERR_FAIL_NULL(dyn);
		dyn->setRigidBodyFlag(PxRigidBodyFlag::eKINEMATIC, true);
		px_actor = dyn;
	} else { // BODY_MODE_STATIC
		px_actor = physics->createRigidStatic(pose);
		ERR_FAIL_NULL(px_actor);
	}

	px_actor->userData = this;

	const bool non_kinematic_dynamic = _is_dynamic() && mode != PhysicsServer3D::BODY_MODE_KINEMATIC;

	// PhysX actor poses carry no scale, so the node's scale is baked into each
	// shape's geometry here (combined with any per-shape transform scale).
	built_scale = body_transform.basis.get_scale();

	// Separation rays have no PhysX shape; the space casts them each step.
	bool has_separation_ray = false;
	px_shapes.resize(shapes.size());
	for (uint32_t shape_idx = 0; shape_idx < shapes.size(); shape_idx++) {
		const ShapeRef &sr = shapes[shape_idx];
		px_shapes[shape_idx] = nullptr;
		if (!sr.disabled && sr.shape && sr.shape->is_separation_ray()) {
			has_separation_ray = true;
		}
		if (!sr.disabled && sr.shape && sr.shape->is_valid() && sr.shape->is_static_only() && non_kinematic_dynamic) {
			ERR_PRINT_ONCE("PhysX: concave (trimesh) and height-map shapes are only supported on static and kinematic bodies; shape skipped.");
		}
		if (PxShape *px_shape = _create_px_shape(shape_idx)) {
			px_actor->attachShape(*px_shape);
			px_shape->release();
			px_shapes[shape_idx] = px_shape;
		}
	}

	space->set_body_separation_rays(this, has_separation_ray && non_kinematic_dynamic);
	_apply_dynamic_flags();

	_apply_damping();
	_apply_axis_lock();
	_apply_solver_iterations();

	scene->addActor(*px_actor);
	space->count_actor_added();
	_gravity_scale_changed();

	// The actor pointer changed; any joints referencing this body must be
	// recreated against the new actor.
	for (GodotPhysXJoint3D *j : joints) {
		j->rebuild();
	}
}

// The dynamic actor's mode-dependent state: mass + inertia, gravity, sleep (non-kinematic), CCD, depenetration and
// speed caps.
void GodotPhysXBody3D::_apply_dynamic_flags() {
	PxRigidDynamic *dyn = px_actor ? px_actor->is<PxRigidDynamic>() : nullptr;
	if (!dyn || !space) {
		return;
	}
	if (mode != PhysicsServer3D::BODY_MODE_KINEMATIC) {
		// setMassAndUpdateInertia takes an absolute mass, matching Godot's
		// RigidBody3D.mass semantics -- updateMassAndInertia's argument is a
		// *density*, which silently gave the wrong mass for any shape whose
		// volume isn't ~1 m^3 (it only looked right for unit-sized shapes,
		// where mass and density are numerically the same). The optional
		// massLocalPose folds a custom center-of-mass target directly into
		// this same shape-based computation (a real parallel-axis-correct
		// inertia around that point) -- NOT a separate setCMassLocalPose()
		// call after the fact, which would leave the inertia tensor
		// computed for the OLD (shape-centroid) pivot silently attached to
		// the NEW one. That mismatch is a real, physically-inconsistent
		// bug this code briefly had: a first attempt exactly that
		// (post-hoc setCMassLocalPose) was verified, via a real rollover
		// repro, to make an unstable vehicle chassis MORE chaotic, not
		// less -- rotational dynamics with a mismatched inertia/pivot
		// pair are wrong, not just imprecise.
		_update_mass_properties();
		dyn->setActorFlag(PxActorFlag::eDISABLE_GRAVITY, gravity_scale == 0.0 || omit_force_integration);
		dyn->setSleepThreshold((PxReal)space->get_sleep_energy_threshold());
		dyn->setWakeCounter((PxReal)space->get_time_before_sleep());
		if (!can_sleep || !GodotPhysXProjectSettings::allow_sleep) {
			// Keep it awake by making the energy threshold unreachable.
			dyn->setSleepThreshold(0.0f);
		}
	}
	// continuous_cd → SPECULATIVE CCD: works without the scene's CCD flag + a CCD pair flag in the filter shader
	// (sweep CCD needs both, so the flag alone did nothing), and is the cheaper kind.
	if (ccd) {
		dyn->setRigidBodyFlag(PxRigidBodyFlag::eENABLE_SPECULATIVE_CCD, true);
	}
	// overlapping bodies separate at most this fast (the SDK default is unbounded: they popped apart in one step)
	if (GodotPhysXProjectSettings::max_depenetration_velocity > 0.0) {
		dyn->setMaxDepenetrationVelocity((PxReal)GodotPhysXProjectSettings::max_depenetration_velocity);
	}
	// Speed caps, as Jolt's (see the project settings).
	dyn->setMaxLinearVelocity((PxReal)CLAMP(GodotPhysXProjectSettings::max_linear_velocity, 0.0f, 1.0e15f));
	dyn->setMaxAngularVelocity((PxReal)CLAMP(GodotPhysXProjectSettings::max_angular_velocity, 0.0f, 1.0e15f));
}

void GodotPhysXBody3D::set_space(GodotPhysXSpace3D *p_space) {
	if (space == p_space) {
		return;
	}
	// A body asleep when it leaves a space comes back asleep (as on Godot Physics and Jolt): the actor is rebuilt on
	// the way back, and a new actor starts awake, so 2,500 resting props put back at once all woke and settled again.
	// Out of a space, `sleeping` keeps the state (body_set_state can change it meanwhile).
	if (PxRigidDynamic *dyn = px_actor ? px_actor->is<PxRigidDynamic>() : nullptr) {
		if (dyn->getScene() && mode != PhysicsServer3D::BODY_MODE_KINEMATIC) {
			sleeping = dyn->isSleeping();
		}
	}
	_destroy_actor();
	if (space) {
		space->body_removed_from_areas(this);
		space->unregister_body(this);
	}
	space = p_space;
	if (space) {
		space->register_body(this);
		area_linear_damp = space->get_default_linear_damp();
		area_angular_damp = space->get_default_angular_damp();
		if (reports_contacts()) {
			space->set_body_contact_reporting(this, true);
		}
		if (omit_force_integration) {
			space->set_body_force_integrator(this, true);
		}
		if (has_constant_forces()) {
			space->set_body_constant_forces(this, true);
		}
		_build_actor();
		update_motor_driven();
		if (sleeping && can_sleep && GodotPhysXProjectSettings::allow_sleep) {
			set_sleep_state(true);
		}
	}
}

void GodotPhysXBody3D::update_motor_driven() {
	if (!space) {
		return;
	}
	bool driven = false;
	for (const GodotPhysXJoint3D *j : joints) {
		if (j->has_running_motor()) {
			driven = true;
			break;
		}
	}
	space->set_body_motor_driven(this, driven);
}

void GodotPhysXBody3D::keep_awake() {
	// Every step, not only once asleep: as the wake counter runs down PhysX damps a slow body toward rest.
	PxRigidDynamic *dyn = px_actor ? px_actor->is<PxRigidDynamic>() : nullptr;
	if (dyn && dyn->getScene() && !(dyn->getRigidBodyFlags() & PxRigidBodyFlag::eKINEMATIC)) {
		dyn->wakeUp();
	}
}

void GodotPhysXBody3D::set_mode(PhysicsServer3D::BodyMode p_mode) {
	if (mode == p_mode) {
		return;
	}
	const PhysicsServer3D::BodyMode old_mode = mode;
	mode = p_mode;
	if (!space) {
		return;
	}
	// Rigid <-> kinematic <-> rigid-linear: the same PxRigidDynamic, flipped in place (a freeze / unfreeze no longer
	// rebuilds the actor + its joints). Static <-> anything, or a trimesh / height field (skipped on a rigid body), rebuilds.
	PxRigidDynamic *dyn = px_actor ? px_actor->is<PxRigidDynamic>() : nullptr;
	if (!dyn || !dyn->getScene() || old_mode == PhysicsServer3D::BODY_MODE_STATIC || p_mode == PhysicsServer3D::BODY_MODE_STATIC || _has_static_only_shape()) {
		_build_actor();
		return;
	}
	const bool kinematic = p_mode == PhysicsServer3D::BODY_MODE_KINEMATIC;
	dyn->setRigidBodyFlag(PxRigidBodyFlag::eKINEMATIC, kinematic);
	_apply_dynamic_flags();
	_apply_axis_lock();
	_apply_damping();
	bool has_separation_ray = false;
	for (const ShapeRef &sr : shapes) {
		if (!sr.disabled && sr.shape && sr.shape->is_separation_ray()) {
			has_separation_ray = true;
		}
	}
	space->set_body_separation_rays(this, has_separation_ray && !kinematic);
	if (!kinematic) {
		dyn->setLinearVelocity(to_px(linear_velocity));
		dyn->setAngularVelocity(to_px(angular_velocity));
		dyn->wakeUp();
	} else {
		dyn->setKinematicTarget(to_px(body_transform));
	}
	_gravity_scale_changed();
	// A joint made while one side was kinematic (or dynamic) keeps solving it that way after the flip -- a pair
	// unfrozen in place barely moved -- so the body's joints are re-made (cheap; the actor itself stays).
	for (GodotPhysXJoint3D *j : joints) {
		j->rebuild();
	}
}

// Shape edits update the live actor in place (_edit_shape_in_place); only removing a shape that isn't the last
// (every later index shifts) or the actor not existing yet builds it anew.
void GodotPhysXBody3D::add_shape(GodotPhysXShape3D *p_shape, const Transform3D &p_xform, bool p_disabled) {
	ShapeRef sr;
	sr.shape = p_shape;
	sr.xform = p_xform;
	sr.disabled = p_disabled;
	shapes.push_back(sr);
	if (p_shape) {
		p_shape->add_owner(this);
	}
	if (space) {
		if (_edit_shape_in_place(shapes.size() - 1)) {
			_shapes_edited();
		} else {
			_build_actor();
		}
	}
}

void GodotPhysXBody3D::set_shape(int p_idx, GodotPhysXShape3D *p_shape) {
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
	if (space) {
		if (_edit_shape_in_place(p_idx)) {
			_shapes_edited();
		} else {
			_build_actor();
		}
	}
}

void GodotPhysXBody3D::set_shape_transform(int p_idx, const Transform3D &p_xform) {
	ERR_FAIL_INDEX(p_idx, (int)shapes.size());
	shapes[p_idx].xform = p_xform;
	if (space) {
		if (_edit_shape_in_place(p_idx)) {
			_shapes_edited();
		} else {
			_build_actor();
		}
	}
}

void GodotPhysXBody3D::set_shape_disabled(int p_idx, bool p_disabled) {
	ERR_FAIL_INDEX(p_idx, (int)shapes.size());
	if (shapes[p_idx].disabled == p_disabled) {
		return;
	}
	shapes[p_idx].disabled = p_disabled;
	if (space) {
		if (_edit_shape_in_place(p_idx)) {
			_shapes_edited();
		} else {
			_build_actor();
		}
	}
}

void GodotPhysXBody3D::remove_shape(int p_idx) {
	ERR_FAIL_INDEX(p_idx, (int)shapes.size());
	if (shapes[p_idx].shape) {
		shapes[p_idx].shape->remove_owner(this);
	}
	if (space && px_actor && p_idx == (int)shapes.size() - 1) {
		shapes[p_idx].disabled = true; // the last one: detach it in place
		_edit_shape_in_place(p_idx);
		shapes.remove_at(p_idx);
		px_shapes.resize(MIN(px_shapes.size(), shapes.size()));
		_shapes_edited();
		return;
	}
	shapes.remove_at(p_idx);
	if (space) {
		_build_actor();
	}
}

void GodotPhysXBody3D::clear_shapes() {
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

void GodotPhysXBody3D::shape_freed(GodotPhysXShape3D *p_shape) {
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

const GodotPhysXBody3D::ShapeRef *GodotPhysXBody3D::get_shape_ref(int p_idx) const {
	ERR_FAIL_INDEX_V(p_idx, (int)shapes.size(), nullptr);
	return &shapes[p_idx];
}

void GodotPhysXBody3D::shape_changed(GodotPhysXShape3D *p_shape) {
	if (!space) {
		return;
	}
	bool used = false;
	for (uint32_t i = 0; i < shapes.size(); i++) {
		if (shapes[i].shape != p_shape) {
			continue;
		}
		used = true;
		if (!_edit_shape_in_place(i)) {
			_build_actor();
			return;
		}
	}
	if (used) {
		_shapes_edited();
	}
}

void GodotPhysXBody3D::set_param(PhysicsServer3D::BodyParameter p_param, const Variant &p_value) {
	switch (p_param) {
		case PhysicsServer3D::BODY_PARAM_MASS:
			mass = p_value;
			break;
		case PhysicsServer3D::BODY_PARAM_GRAVITY_SCALE:
			gravity_scale = p_value;
			break;
		case PhysicsServer3D::BODY_PARAM_BOUNCE:
			bounce = p_value;
			break;
		case PhysicsServer3D::BODY_PARAM_FRICTION:
			friction = p_value;
			break;
		case PhysicsServer3D::BODY_PARAM_LINEAR_DAMP:
			linear_damp = p_value;
			break;
		case PhysicsServer3D::BODY_PARAM_ANGULAR_DAMP:
			angular_damp = p_value;
			break;
		case PhysicsServer3D::BODY_PARAM_LINEAR_DAMP_MODE:
			linear_damp_mode = (PhysicsServer3D::BodyDampMode)(int)p_value;
			_apply_damping();
			break;
		case PhysicsServer3D::BODY_PARAM_ANGULAR_DAMP_MODE:
			angular_damp_mode = (PhysicsServer3D::BodyDampMode)(int)p_value;
			_apply_damping();
			break;
		case PhysicsServer3D::BODY_PARAM_CENTER_OF_MASS:
			// RigidBody3D only sends this when center_of_mass_mode is CUSTOM
			// -- there's no separate mode param, so receiving one at all is
			// the signal (see the header comment on has_custom_center_of_mass).
			// Going back to AUTO arrives as body_reset_mass_properties().
			has_custom_center_of_mass = true;
			center_of_mass = p_value;
			break;
		case PhysicsServer3D::BODY_PARAM_INERTIA:
			inertia = p_value;
			break;
		default:
			break;
	}

	if (px_material && (p_param == PhysicsServer3D::BODY_PARAM_FRICTION || p_param == PhysicsServer3D::BODY_PARAM_BOUNCE)) {
		godot_physx_apply_material(px_material, friction, bounce);
	}

	if (space && px_actor) {
		if (p_param == PhysicsServer3D::BODY_PARAM_LINEAR_DAMP || p_param == PhysicsServer3D::BODY_PARAM_ANGULAR_DAMP) {
			_apply_damping();
		}
		if (PxRigidDynamic *dyn = px_actor->is<PxRigidDynamic>()) {
			if (p_param == PhysicsServer3D::BODY_PARAM_MASS || p_param == PhysicsServer3D::BODY_PARAM_CENTER_OF_MASS || p_param == PhysicsServer3D::BODY_PARAM_INERTIA) {
				// Recompute mass+inertia around the (new) target -- not a bare
				// setCMassLocalPose (see the comment in _build_actor).
				_update_mass_properties();
			}
			if (p_param == PhysicsServer3D::BODY_PARAM_GRAVITY_SCALE) {
				dyn->setActorFlag(PxActorFlag::eDISABLE_GRAVITY, gravity_scale == 0.0 || omit_force_integration);
			}
		}
	}
	if (p_param == PhysicsServer3D::BODY_PARAM_GRAVITY_SCALE) {
		_gravity_scale_changed();
	}
}

// PhysX gravity is on / off per actor: a scale other than 0 or 1 gets the rest from the space each step.
void GodotPhysXBody3D::_gravity_scale_changed() {
	if (!space) {
		return;
	}
	const bool scaled = px_actor && mode != PhysicsServer3D::BODY_MODE_KINEMATIC && mode != PhysicsServer3D::BODY_MODE_STATIC &&
			!omit_force_integration && gravity_scale != 0.0 && gravity_scale != 1.0;
	space->set_body_gravity_scaled(this, scaled);
}

void GodotPhysXBody3D::apply_gravity_delta(const Vector3 &p_force) {
	if (!px_actor || p_force.is_zero_approx() || !px_actor->getScene()) {
		return;
	}
	PxRigidDynamic *dyn = px_actor->is<PxRigidDynamic>();
	if (!dyn || dyn->isSleeping()) {
		return;
	}
	dyn->addForce(to_px(p_force), PxForceMode::eFORCE, false);
}

Variant GodotPhysXBody3D::get_param(PhysicsServer3D::BodyParameter p_param) const {
	switch (p_param) {
		case PhysicsServer3D::BODY_PARAM_MASS:
			return mass;
		case PhysicsServer3D::BODY_PARAM_GRAVITY_SCALE:
			return gravity_scale;
		case PhysicsServer3D::BODY_PARAM_BOUNCE:
			return bounce;
		case PhysicsServer3D::BODY_PARAM_FRICTION:
			return friction;
		case PhysicsServer3D::BODY_PARAM_LINEAR_DAMP:
			return linear_damp;
		case PhysicsServer3D::BODY_PARAM_ANGULAR_DAMP:
			return angular_damp;
		case PhysicsServer3D::BODY_PARAM_LINEAR_DAMP_MODE:
			return linear_damp_mode;
		case PhysicsServer3D::BODY_PARAM_ANGULAR_DAMP_MODE:
			return angular_damp_mode;
		case PhysicsServer3D::BODY_PARAM_CENTER_OF_MASS:
			return center_of_mass;
		case PhysicsServer3D::BODY_PARAM_INERTIA:
			return inertia;
		default:
			return 0.0;
	}
}

void GodotPhysXBody3D::set_state(PhysicsServer3D::BodyState p_state, const Variant &p_value) {
	switch (p_state) {
		case PhysicsServer3D::BODY_STATE_TRANSFORM: {
			body_transform = p_value;
			if (px_actor) {
				if (!body_transform.basis.get_scale().is_equal_approx(built_scale)) {
					// Scale changed -- the shapes take it in place (PhysX poses carry no scale).
					built_scale = body_transform.basis.get_scale();
					for (uint32_t i = 0; i < shapes.size(); i++) {
						if (!_edit_shape_in_place(i)) {
							_build_actor();
							break;
						}
					}
					_shapes_edited();
				}
				const PxTransform pose = to_px(body_transform);
				if (PxRigidDynamic *dyn = px_actor->is<PxRigidDynamic>()) {
					if (mode == PhysicsServer3D::BODY_MODE_KINEMATIC) {
						dyn->setKinematicTarget(pose);
					} else {
						dyn->setGlobalPose(pose);
					}
				} else {
					px_actor->setGlobalPose(pose);
				}
			}
		} break;
		case PhysicsServer3D::BODY_STATE_LINEAR_VELOCITY: {
			set_linear_velocity(p_value);
		} break;
		case PhysicsServer3D::BODY_STATE_ANGULAR_VELOCITY: {
			set_angular_velocity(p_value);
		} break;
		case PhysicsServer3D::BODY_STATE_SLEEPING: {
			set_sleep_state(p_value);
		} break;
		case PhysicsServer3D::BODY_STATE_CAN_SLEEP: {
			can_sleep = p_value;
			if (space && px_actor) {
				if (PxRigidDynamic *dyn = px_actor->is<PxRigidDynamic>()) {
					dyn->setSleepThreshold(can_sleep ? (PxReal)space->get_sleep_energy_threshold() : 0.0f);
					if (!can_sleep) {
						dyn->wakeUp();
					}
				}
			}
		} break;
	}
}

Variant GodotPhysXBody3D::get_state(PhysicsServer3D::BodyState p_state) const {
	switch (p_state) {
		case PhysicsServer3D::BODY_STATE_TRANSFORM:
			return body_transform;
		case PhysicsServer3D::BODY_STATE_LINEAR_VELOCITY:
			return get_linear_velocity();
		case PhysicsServer3D::BODY_STATE_ANGULAR_VELOCITY:
			return get_angular_velocity();
		case PhysicsServer3D::BODY_STATE_SLEEPING:
			return is_sleeping();
		case PhysicsServer3D::BODY_STATE_CAN_SLEEP:
			return can_sleep;
	}
	return Variant();
}

void GodotPhysXBody3D::set_ccd(bool p_enable) {
	ccd = p_enable;
	if (px_actor) {
		if (PxRigidDynamic *dyn = px_actor->is<PxRigidDynamic>()) {
			dyn->setRigidBodyFlag(PxRigidBodyFlag::eENABLE_SPECULATIVE_CCD, p_enable);
		}
	}
}

PxFilterData GodotPhysXBody3D::_filter_data() const {
	// word0/word1: Godot collision layer/mask. word2: flags read by the scene
	// filter shader -- this body wants contact reports, or has collision
	// exceptions (its pairs go to the filter callback). word3 marks a body.
	PxFilterData fd;
	fd.word0 = collision_layer;
	fd.word1 = collision_mask;
	fd.word2 = (reports_contacts() ? FILTER_REPORTS_CONTACTS : 0u) | (collision_exceptions.is_empty() ? 0u : FILTER_HAS_EXCEPTIONS);
	fd.word3 = FILTER_BODY_MARKER;
	return fd;
}

void GodotPhysXBody3D::_apply_filter_data() {
	PxRigidActor *actor = _state_actor();
	if (!actor) {
		return;
	}
	const PxFilterData fd = _filter_data();

	const PxU32 nb = actor->getNbShapes();
	LocalVector<PxShape *> all;
	all.resize(nb);
	actor->getShapes(all.ptr(), nb);
	for (PxU32 i = 0; i < nb; i++) {
		all[i]->setSimulationFilterData(fd);
		all[i]->setQueryFilterData(fd);
	}
}

real_t GodotPhysXBody3D::get_total_linear_damp() const {
	if (omit_force_integration) {
		return 0.0;
	}
	const real_t total = linear_damp_mode == PhysicsServer3D::BODY_DAMP_MODE_REPLACE ? linear_damp : area_linear_damp + linear_damp;
	return MAX(total, (real_t)0.0);
}

real_t GodotPhysXBody3D::get_total_angular_damp() const {
	if (omit_force_integration) {
		return 0.0;
	}
	const real_t total = angular_damp_mode == PhysicsServer3D::BODY_DAMP_MODE_REPLACE ? angular_damp : area_angular_damp + angular_damp;
	return MAX(total, (real_t)0.0);
}

void GodotPhysXBody3D::set_area_damping(real_t p_linear, real_t p_angular) {
	if (p_linear == area_linear_damp && p_angular == area_angular_damp) {
		return;
	}
	area_linear_damp = p_linear;
	area_angular_damp = p_angular;
	_apply_damping();
}

void GodotPhysXBody3D::_apply_damping() {
	if (!px_actor) {
		return;
	}
	if (PxRigidBody *rb = px_actor->is<PxRigidBody>()) {
		// A body integrating its own forces must not also be damped by the
		// solver (get_total_*_damp() are 0 then).
		rb->setLinearDamping((PxReal)get_total_linear_damp());
		rb->setAngularDamping((PxReal)get_total_angular_damp());
	}
}

void GodotPhysXBody3D::set_omit_force_integration(bool p_enable) {
	if (omit_force_integration == p_enable) {
		return;
	}
	omit_force_integration = p_enable;
	if (px_actor) {
		if (PxRigidDynamic *dyn = px_actor->is<PxRigidDynamic>()) {
			dyn->setActorFlag(PxActorFlag::eDISABLE_GRAVITY, gravity_scale == 0.0 || p_enable);
		}
		_apply_damping();
	}
	if (space) {
		space->set_body_force_integrator(this, p_enable);
	}
	_gravity_scale_changed();
}

void GodotPhysXBody3D::set_force_integration_callback(const Callable &p_callable, const Variant &p_udata) {
	fi_callback = p_callable;
	fi_userdata = p_udata;
}

void GodotPhysXBody3D::call_force_integration() {
	if (!omit_force_integration || !fi_callback.is_valid()) {
		return;
	}
	GodotPhysXDirectBodyState3D *state = get_direct_state();
	Variant s = state;
	Variant ret;
	Callable::CallError ce;
	if (fi_userdata.get_type() != Variant::NIL) {
		const Variant *args[2] = { &s, &fi_userdata };
		fi_callback.callp(args, 2, ret, ce);
	} else {
		const Variant *args[1] = { &s };
		fi_callback.callp(args, 1, ret, ce);
	}
}

void GodotPhysXBody3D::_apply_axis_lock() {
	if (!px_actor) {
		return;
	}
	PxRigidDynamic *dyn = px_actor->is<PxRigidDynamic>();
	if (!dyn) {
		return;
	}
	// PxRigidDynamicLockFlag bits match PhysicsServer3D::BodyAxis 1:1.
	uint32_t lock = axis_lock;
	if (mode == PhysicsServer3D::BODY_MODE_RIGID_LINEAR) {
		lock |= PhysicsServer3D::BODY_AXIS_ANGULAR_X |
				PhysicsServer3D::BODY_AXIS_ANGULAR_Y |
				PhysicsServer3D::BODY_AXIS_ANGULAR_Z;
	}
	dyn->setRigidDynamicLockFlags(PxRigidDynamicLockFlags((PxU8)(lock & 0x3Fu)));
}

void GodotPhysXBody3D::set_axis_lock(PhysicsServer3D::BodyAxis p_axis, bool p_lock) {
	if (p_lock) {
		axis_lock |= p_axis;
	} else {
		axis_lock &= ~(uint32_t)p_axis;
	}
	_apply_axis_lock();
}

void GodotPhysXBody3D::set_collision_layer(uint32_t p_layer) {
	collision_layer = p_layer;
	_apply_filter_data();
}

void GodotPhysXBody3D::set_collision_mask(uint32_t p_mask) {
	collision_mask = p_mask;
	_apply_filter_data();
}

void GodotPhysXBody3D::add_collision_exception(RID p_body) {
	if (p_body == self || collision_exceptions.has(p_body)) {
		return;
	}
	collision_exceptions.insert(p_body);
	_collision_exceptions_changed();
}

void GodotPhysXBody3D::remove_collision_exception(RID p_body) {
	if (collision_exceptions.erase(p_body)) {
		_collision_exceptions_changed();
	}
}

void GodotPhysXBody3D::_collision_exceptions_changed() {
	_apply_filter_data();
	// Pairs already touching keep their old filter result until re-filtered.
	PxRigidActor *actor = _state_actor();
	if (actor && actor->getScene()) {
		actor->getScene()->resetFiltering(*actor);
	}
}

void GodotPhysXBody3D::set_max_contacts_reported(int p_amount) {
	const bool was_reporting = reports_contacts();
	max_contacts_reported = MAX(p_amount, 0);
	contacts.reserve(max_contacts_reported);
	if (was_reporting != reports_contacts() && space) {
		space->set_body_contact_reporting(this, reports_contacts());
		// The filter shader keys contact notifications off word2, and existing
		// contact pairs are only re-filtered on touch changes -- rebuild so the
		// new setting takes effect immediately.
		_build_actor();
	}
}

void GodotPhysXBody3D::add_contact(const Contact &p_contact) {
	if ((int)contacts.size() >= max_contacts_reported) {
		return;
	}
	contacts.push_back(p_contact);
}

Vector3 GodotPhysXBody3D::get_linear_velocity() const {
	if (PxRigidActor *actor = _state_actor()) {
		if (PxRigidDynamic *dyn = actor->is<PxRigidDynamic>()) {
			return to_godot(dyn->getLinearVelocity());
		}
	}
	return linear_velocity;
}

Vector3 GodotPhysXBody3D::get_angular_velocity() const {
	if (PxRigidActor *actor = _state_actor()) {
		if (PxRigidDynamic *dyn = actor->is<PxRigidDynamic>()) {
			return to_godot(dyn->getAngularVelocity());
		}
	}
	return angular_velocity;
}

void GodotPhysXBody3D::set_linear_velocity(const Vector3 &p_v) {
	linear_velocity = p_v;
	if (px_actor) {
		if (PxRigidDynamic *dyn = px_actor->is<PxRigidDynamic>()) {
			if (mode != PhysicsServer3D::BODY_MODE_KINEMATIC) {
				dyn->setLinearVelocity(to_px(p_v));
			}
		}
	}
}

void GodotPhysXBody3D::set_angular_velocity(const Vector3 &p_v) {
	angular_velocity = p_v;
	if (px_actor) {
		if (PxRigidDynamic *dyn = px_actor->is<PxRigidDynamic>()) {
			if (mode != PhysicsServer3D::BODY_MODE_KINEMATIC) {
				dyn->setAngularVelocity(to_px(p_v));
			}
		}
	}
}

bool GodotPhysXBody3D::is_sleeping() const {
	if (px_actor) {
		if (PxRigidDynamic *dyn = px_actor->is<PxRigidDynamic>()) {
			return dyn->isSleeping();
		}
	}
	return sleeping;
}

void GodotPhysXBody3D::set_sleep_state(bool p_sleep) {
	sleeping = p_sleep;
	if (px_actor) {
		if (PxRigidDynamic *dyn = px_actor->is<PxRigidDynamic>()) {
			if (mode != PhysicsServer3D::BODY_MODE_KINEMATIC && dyn->getScene()) {
				if (p_sleep) {
					dyn->putToSleep();
				} else {
					dyn->wakeUp();
				}
			}
		}
	}
}

void GodotPhysXBody3D::apply_impulse(const Vector3 &p_impulse, const Vector3 &p_position) {
	if (px_actor) {
		if (PxRigidDynamic *dyn = px_actor->is<PxRigidDynamic>()) {
			// PhysicsDirectBodyState3D::apply_impulse's contract: p_position is
			// the OFFSET from the body origin, in global-aligned axes (see its
			// doc) -- not an absolute position, and not a local-frame one
			// either. Neither PxRigidBodyExt overload matches that directly:
			// addForceAtLocalPos wants pos in the actor's LOCAL frame (wrong at
			// any real rotation -- confirmed as the actual cause of a real
			// repro: VehicleBody3D, stock backend-agnostic Godot code driving
			// wheel suspension/friction purely through this call, tumbled
			// violently mid-turn on this backend at settings that ran clean on
			// Jolt, the same generic scene code, same repro, backend swapped).
			// addForceAtPos wants pos as an ABSOLUTE world position, not an
			// offset -- passing the bare offset there instead (a first, also
			// wrong attempt) put the effective application point near world
			// origin regardless of where the body actually was, an even larger
			// error. The actual fix: convert the offset to the absolute world
			// position addForceAtPos wants by adding the body's current origin.
			const PxVec3 world_pos = dyn->getGlobalPose().p + to_px(p_position);
			PxRigidBodyExt::addForceAtPos(*dyn, to_px(p_impulse), world_pos, PxForceMode::eIMPULSE);
		}
	}
}

void GodotPhysXBody3D::apply_central_impulse(const Vector3 &p_impulse) {
	if (px_actor) {
		if (PxRigidDynamic *dyn = px_actor->is<PxRigidDynamic>()) {
			dyn->addForce(to_px(p_impulse), PxForceMode::eIMPULSE);
		}
	}
}

void GodotPhysXBody3D::apply_torque_impulse(const Vector3 &p_impulse) {
	if (px_actor) {
		if (PxRigidDynamic *dyn = px_actor->is<PxRigidDynamic>()) {
			dyn->addTorque(to_px(p_impulse), PxForceMode::eIMPULSE);
		}
	}
}

void GodotPhysXBody3D::apply_central_force(const Vector3 &p_force) {
	if (px_actor) {
		if (PxRigidDynamic *dyn = px_actor->is<PxRigidDynamic>()) {
			dyn->addForce(to_px(p_force), PxForceMode::eFORCE);
		}
	}
}

void GodotPhysXBody3D::apply_force(const Vector3 &p_force, const Vector3 &p_position) {
	if (px_actor) {
		if (PxRigidDynamic *dyn = px_actor->is<PxRigidDynamic>()) {
			// Same offset-position convention fix as apply_impulse() above:
			// p_position is an offset from the body origin in global-aligned
			// axes, and PxRigidBodyExt::addForceAtPos wants an absolute world
			// position, so convert by adding the body's current origin.
			const PxVec3 world_pos = dyn->getGlobalPose().p + to_px(p_position);
			PxRigidBodyExt::addForceAtPos(*dyn, to_px(p_force), world_pos, PxForceMode::eFORCE);
		}
	}
}

void GodotPhysXBody3D::_apply_solver_iterations() {
	if (!px_actor) {
		return;
	}
	PxRigidDynamic *dyn = px_actor->is<PxRigidDynamic>();
	if (!dyn) {
		return;
	}
	if (joints.is_empty()) {
		dyn->setSolverIterationCounts(SOLVER_ITERS_DEFAULT_POS, SOLVER_ITERS_DEFAULT_VEL);
	} else {
		dyn->setSolverIterationCounts((PxU32)GodotPhysXProjectSettings::jointed_position_iterations, (PxU32)GodotPhysXProjectSettings::jointed_velocity_iterations);
	}
}

void GodotPhysXBody3D::apply_torque(const Vector3 &p_torque) {
	if (px_actor) {
		if (PxRigidDynamic *dyn = px_actor->is<PxRigidDynamic>()) {
			dyn->addTorque(to_px(p_torque), PxForceMode::eFORCE);
		}
	}
}

void GodotPhysXBody3D::_update_mass_properties() {
	if (!px_actor || mode == PhysicsServer3D::BODY_MODE_KINEMATIC) {
		return;
	}
	PxRigidDynamic *dyn = px_actor->is<PxRigidDynamic>();
	if (!dyn) {
		return;
	}
	const PxVec3 com_pose = to_px(center_of_mass);
	PxRigidBodyExt::setMassAndUpdateInertia(*dyn, mass > 0.0 ? (PxReal)mass : 1.0f, has_custom_center_of_mass ? &com_pose : nullptr);

	if (inertia.x <= 0.0 && inertia.y <= 0.0 && inertia.z <= 0.0) {
		return;
	}
	// Custom inertia, same rule as Jolt: each axis given (> 0) replaces that
	// axis's diagonal and clears its products of inertia; the rest stay as
	// computed from the shapes. PhysX keeps the tensor diagonalized in a
	// rotated mass frame, so rebuild the full tensor in the body's axes,
	// override, and diagonalize it again.
	const PxTransform mass_frame = dyn->getCMassLocalPose();
	const PxMat33 rot(mass_frame.q);
	PxMat33 tensor = rot * PxMat33::createDiagonal(dyn->getMassSpaceInertiaTensor()) * rot.getTranspose();
	for (int i = 0; i < 3; i++) {
		if (inertia[i] <= 0.0) {
			continue;
		}
		for (int j = 0; j < 3; j++) {
			tensor(i, j) = 0.0f;
			tensor(j, i) = 0.0f;
		}
		tensor(i, i) = (PxReal)inertia[i];
	}
	PxQuat new_rot;
	const PxVec3 diagonal = PxMassProperties::getMassSpaceInertia(tensor, new_rot);
	dyn->setCMassLocalPose(PxTransform(mass_frame.p, new_rot));
	dyn->setMassSpaceInertiaTensor(diagonal);
}

void GodotPhysXBody3D::reset_mass_properties() {
	has_custom_center_of_mass = false;
	center_of_mass = Vector3();
	inertia = Vector3();
	_update_mass_properties();
}

void GodotPhysXBody3D::_constant_forces_changed() {
	if (space) {
		space->set_body_constant_forces(this, has_constant_forces());
	}
	// Same as the other backends: a new constant force wakes the body.
	if (px_actor && _is_dynamic() && px_actor->getScene()) {
		if (PxRigidDynamic *dyn = px_actor->is<PxRigidDynamic>()) {
			dyn->wakeUp();
		}
	}
}

void GodotPhysXBody3D::add_constant_central_force(const Vector3 &p_force) {
	if (p_force.is_zero_approx()) {
		return;
	}
	constant_force += p_force;
	_constant_forces_changed();
}

void GodotPhysXBody3D::add_constant_force(const Vector3 &p_force, const Vector3 &p_position) {
	if (p_force.is_zero_approx()) {
		return;
	}
	// p_position is an offset from the body origin in world axes (the same
	// convention as apply_force), so the lever arm is taken from the COM.
	constant_force += p_force;
	constant_torque += (p_position - get_center_of_mass_relative()).cross(p_force);
	_constant_forces_changed();
}

void GodotPhysXBody3D::add_constant_torque(const Vector3 &p_torque) {
	if (p_torque.is_zero_approx()) {
		return;
	}
	constant_torque += p_torque;
	_constant_forces_changed();
}

void GodotPhysXBody3D::set_constant_force(const Vector3 &p_force) {
	if (constant_force == p_force) {
		return;
	}
	constant_force = p_force;
	_constant_forces_changed();
}

void GodotPhysXBody3D::set_constant_torque(const Vector3 &p_torque) {
	if (constant_torque == p_torque) {
		return;
	}
	constant_torque = p_torque;
	_constant_forces_changed();
}

void GodotPhysXBody3D::apply_constant_forces() {
	if (!px_actor || omit_force_integration || !_is_dynamic() || !px_actor->getScene()) {
		return;
	}
	PxRigidDynamic *dyn = px_actor->is<PxRigidDynamic>();
	// A sleeping body stays asleep until something wakes it, as on the other
	// backends -- hence no autowake.
	if (!dyn || dyn->isSleeping()) {
		return;
	}
	dyn->addForce(to_px(constant_force), PxForceMode::eFORCE, false);
	dyn->addTorque(to_px(constant_torque), PxForceMode::eFORCE, false);
}

void GodotPhysXBody3D::set_axis_velocity(const Vector3 &p_axis_velocity) {
	const Vector3 axis = p_axis_velocity.normalized();
	Vector3 v = get_linear_velocity();
	v -= axis * axis.dot(v);
	v += p_axis_velocity;
	set_linear_velocity(v);
}

Vector3 GodotPhysXBody3D::get_center_of_mass_local() const {
	if (px_actor) {
		if (const PxRigidBody *rb = px_actor->is<PxRigidBody>()) {
			return to_godot(rb->getCMassLocalPose().p);
		}
	}
	return has_custom_center_of_mass ? center_of_mass : Vector3();
}

Vector3 GodotPhysXBody3D::get_center_of_mass_relative() const {
	if (px_actor) {
		if (const PxRigidBody *rb = px_actor->is<PxRigidBody>()) {
			return to_godot(rb->getGlobalPose().q.rotate(rb->getCMassLocalPose().p));
		}
	}
	return body_transform.basis.xform(get_center_of_mass_local());
}

Basis GodotPhysXBody3D::get_principal_inertia_axes() const {
	if (px_actor && _is_dynamic()) {
		if (const PxRigidBody *rb = px_actor->is<PxRigidBody>()) {
			return Basis(to_godot(rb->getGlobalPose().q * rb->getCMassLocalPose().q));
		}
	}
	return Basis();
}

Vector3 GodotPhysXBody3D::get_inverse_inertia() const {
	if (px_actor && _is_dynamic()) {
		if (const PxRigidBody *rb = px_actor->is<PxRigidBody>()) {
			return to_godot(rb->getMassSpaceInvInertiaTensor());
		}
	}
	return Vector3();
}

Vector3 GodotPhysXBody3D::get_velocity_at_position(const Vector3 &p_position) const {
	// Kinematic bodies included: PhysX derives their velocity from the last
	// kinematic target, which is what a CharacterBody3D standing on a moving
	// platform needs.
	// The center of mass from the actor's own pose: during a contact report body_transform is still last step's.
	const PxRigidActor *actor = _state_actor();
	const PxRigidBody *rb = actor ? actor->is<PxRigidBody>() : nullptr;
	const Vector3 com = rb ? to_godot(actor->getGlobalPose().transform(rb->getCMassLocalPose().p)) : body_transform.origin + get_center_of_mass_relative();
	return get_linear_velocity() + get_angular_velocity().cross(p_position - com);
}

PxRigidActor *GodotPhysXBody3D::_state_actor() const {
	return px_actor ? px_actor : vehicle_actor;
}

void GodotPhysXBody3D::set_vehicle_actor(PxRigidDynamic *p_actor, GodotPhysXSpace3D *p_space) {
	if (vehicle_actor && vehicle_actor->userData == this) {
		vehicle_actor->userData = nullptr;
	}
	if (vehicle_actor && vehicle_space) {
		vehicle_space->vehicle_proxy_gone(this); // the areas it was in see it leave
	}
	vehicle_actor = p_actor;
	vehicle_space = p_actor ? p_space : nullptr;
	set_area_forces(false);
	if (vehicle_actor) {
		vehicle_actor->userData = this;
		_apply_filter_data();
		pull_transform_from_px();
	}
}

void GodotPhysXBody3D::pull_transform_from_px() {
	PxRigidActor *actor = _state_actor();
	if (!actor) {
		return;
	}
	body_transform = to_godot(actor->getGlobalPose());
	if (PxRigidDynamic *dyn = actor->is<PxRigidDynamic>()) {
		linear_velocity = to_godot(dyn->getLinearVelocity());
		angular_velocity = to_godot(dyn->getAngularVelocity());
		sleeping = dyn->isSleeping();
	}
}

void GodotPhysXBody3D::call_queries() {
	if (body_state_callback.is_valid()) {
		GodotPhysXDirectBodyState3D *state = get_direct_state();
		Variant v = state;
		body_state_callback.call(v);
	}
}

GodotPhysXDirectBodyState3D *GodotPhysXBody3D::get_direct_state() {
	if (!direct_state) {
		direct_state = memnew(GodotPhysXDirectBodyState3D);
		direct_state->body = this;
	}
	return direct_state;
}
