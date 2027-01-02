/**************************************************************************/
/*  godot_physx_server_3d.cpp                                             */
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

#include "godot_physx_server_3d.h"

#include "godot_physx_conversions.h"
#include "godot_physx_project_settings.h"
#include "joints/godot_physx_joint_3d.h"
#include "objects/godot_physx_area_3d.h"
#include "objects/godot_physx_body_3d.h"
#include "objects/godot_physx_cloth_3d.h"
#include "objects/godot_physx_particle_fluid_3d.h"
#include "objects/godot_physx_soft_body_3d.h"
#include "shapes/godot_physx_shape_3d.h"
#include "spaces/godot_physx_direct_state_3d.h"
#include "spaces/godot_physx_space_3d.h"

#include "core/error/error_macros.h"
#include "core/os/os.h"
#include "core/string/print_string.h"
#include "core/string/ustring.h"
#include "core/variant/variant.h"

#include <PxPhysicsAPI.h>

#include <cstring>

using namespace physx;

namespace {

PxDefaultAllocator px_allocator;

class GodotPxErrorCallback : public PxErrorCallback {
public:
	// Set when PhysX reports it couldn't load the GPU module (PhysXGpu_64.dll /
	// libPhysXGpu_64.so) -- so the CPU-fallback warning can name the real cause
	// (a library missing next to an exported game) instead of blaming the GPU.
	bool gpu_module_load_failed = false;

	virtual void reportError(PxErrorCode::Enum p_code, const char *p_message, const char *p_file, int p_line) override {
		if (p_message && strstr(p_message, "PhysXGpu") && strstr(p_message, "load")) {
			gpu_module_load_failed = true;
		}
		const String msg = vformat("PhysX: %s (%s:%d)", p_message, p_file, p_line);
		if (p_code & (PxErrorCode::eABORT | PxErrorCode::eINTERNAL_ERROR | PxErrorCode::eINVALID_OPERATION | PxErrorCode::eINVALID_PARAMETER | PxErrorCode::eOUT_OF_MEMORY)) {
			ERR_PRINT(msg);
		} else {
			WARN_PRINT(msg);
		}
	}
};

GodotPxErrorCallback px_error_callback;

} //namespace

GodotPhysXServer3D *GodotPhysXServer3D::singleton = nullptr;

// The module's nodes call these extensions straight on this server, not through PhysicsServer3DWrapMT: one called
// from outside physics process is queued for the physics thread, as a PhysicsServer3D call would be.
#define QUEUE_UNLESS_SAFE(m_call) \
	if (!can_touch_scene()) { \
		run_on_physics_thread([=]() { m_call; }); \
		return; \
	}

GodotPhysXServer3D::GodotPhysXServer3D() {
	singleton = this;
}

GodotPhysXServer3D::~GodotPhysXServer3D() {
	if (singleton == this) {
		singleton = nullptr;
	}
}

/* SHAPE API */

RID GodotPhysXServer3D::_shape_create(PS3DE::ShapeType p_type) {
	GodotPhysXShape3D *shape = memnew(GodotPhysXShape3D);
	shape->set_type(p_type);
	RID rid = shape_owner.make_rid(shape);
	shape->set_self(rid);
	return rid;
}

RID GodotPhysXServer3D::world_boundary_shape_create() {
	return _shape_create(PS3DE::SHAPE_WORLD_BOUNDARY);
}

RID GodotPhysXServer3D::sphere_shape_create() {
	return _shape_create(PS3DE::SHAPE_SPHERE);
}

RID GodotPhysXServer3D::box_shape_create() {
	return _shape_create(PS3DE::SHAPE_BOX);
}

RID GodotPhysXServer3D::capsule_shape_create() {
	return _shape_create(PS3DE::SHAPE_CAPSULE);
}

RID GodotPhysXServer3D::convex_polygon_shape_create() {
	return _shape_create(PS3DE::SHAPE_CONVEX_POLYGON);
}

RID GodotPhysXServer3D::concave_polygon_shape_create() {
	return _shape_create(PS3DE::SHAPE_CONCAVE_POLYGON);
}

RID GodotPhysXServer3D::cylinder_shape_create() {
	return _shape_create(PS3DE::SHAPE_CYLINDER);
}

RID GodotPhysXServer3D::separation_ray_shape_create() {
	return _shape_create(PS3DE::SHAPE_SEPARATION_RAY);
}

RID GodotPhysXServer3D::heightmap_shape_create() {
	return _shape_create(PS3DE::SHAPE_HEIGHTMAP);
}

RID GodotPhysXServer3D::custom_shape_create() {
	return _shape_create(PS3DE::SHAPE_CUSTOM);
}

void GodotPhysXServer3D::shape_set_data(RID p_shape, const Variant &p_data) {
	GodotPhysXShape3D *shape = shape_owner.get_or_null(p_shape);
	ERR_FAIL_NULL(shape);
	if (!shape->set_data(p_data)) {
		return;
	}

	// Update the bodies + areas using this shape (in place: see GodotPhysXBody3D::_edit_shape_in_place).
	LocalVector<GodotPhysXBody3D *> bodies;
	for (const KeyValue<GodotPhysXBody3D *, int> &E : shape->get_body_owners()) {
		bodies.push_back(E.key);
	}
	for (GodotPhysXBody3D *body : bodies) {
		body->shape_changed(shape);
	}
	LocalVector<GodotPhysXArea3D *> areas;
	for (const KeyValue<GodotPhysXArea3D *, int> &E : shape->get_area_owners()) {
		areas.push_back(E.key);
	}
	for (GodotPhysXArea3D *area : areas) {
		area->shape_changed(shape);
	}
}

void GodotPhysXServer3D::shape_set_margin(RID p_shape, real_t p_margin) {
	GodotPhysXShape3D *shape = shape_owner.get_or_null(p_shape);
	ERR_FAIL_NULL(shape);
	shape->set_margin(p_margin);
}

real_t GodotPhysXServer3D::shape_get_margin(RID p_shape) const {
	GodotPhysXShape3D *shape = shape_owner.get_or_null(p_shape);
	ERR_FAIL_NULL_V(shape, 0.0);
	return shape->get_margin();
}

void GodotPhysXServer3D::shape_set_custom_solver_bias(RID p_shape, real_t p_bias) {
	ERR_FAIL_NULL(shape_owner.get_or_null(p_shape));
	if (!Math::is_zero_approx(p_bias)) {
		WARN_PRINT("Custom solver bias for shapes is not supported by PhysX. Any such value will be ignored.");
	}
}

PS3DE::ShapeType GodotPhysXServer3D::shape_get_type(RID p_shape) const {
	GodotPhysXShape3D *shape = shape_owner.get_or_null(p_shape);
	ERR_FAIL_NULL_V(shape, PS3DE::SHAPE_CUSTOM);
	return shape->get_type();
}

Variant GodotPhysXServer3D::shape_get_data(RID p_shape) const {
	GodotPhysXShape3D *shape = shape_owner.get_or_null(p_shape);
	ERR_FAIL_NULL_V(shape, Variant());
	return shape->get_data();
}

/* SPACE API */

RID GodotPhysXServer3D::space_create() {
	ERR_FAIL_NULL_V(px_physics, RID());
	GodotPhysXSpace3D *space = memnew(GodotPhysXSpace3D(px_physics, px_dispatcher, px_cuda));
	RID rid = space_owner.make_rid(space);
	space->set_self(rid);
	return rid;
}

void GodotPhysXServer3D::space_set_active(RID p_space, bool p_active) {
	GodotPhysXSpace3D *space = space_owner.get_or_null(p_space);
	ERR_FAIL_NULL(space);
	if (p_active) {
		active_spaces.insert(space);
	} else {
		active_spaces.erase(space);
	}
}

bool GodotPhysXServer3D::space_is_active(RID p_space) const {
	GodotPhysXSpace3D *space = space_owner.get_or_null(p_space);
	ERR_FAIL_NULL_V(space, false);
	return active_spaces.has(space);
}

void GodotPhysXServer3D::space_set_param(RID p_space, PS3DE::SpaceParameter p_param, real_t p_value) {
	GodotPhysXSpace3D *space = space_owner.get_or_null(p_space);
	ERR_FAIL_NULL(space);
	space->set_param(p_param, p_value);
}

real_t GodotPhysXServer3D::space_get_param(RID p_space, PS3DE::SpaceParameter p_param) const {
	GodotPhysXSpace3D *space = space_owner.get_or_null(p_space);
	ERR_FAIL_NULL_V(space, 0.0);
	return space->get_param(p_param);
}

void GodotPhysXServer3D::space_set_debug_contacts(RID p_space, int p_max_contacts) {
	GodotPhysXSpace3D *space = space_owner.get_or_null(p_space);
	ERR_FAIL_NULL(space);
	space->set_max_debug_contacts(p_max_contacts);
}

PackedVector3Array GodotPhysXServer3D::space_get_contacts(RID p_space) const {
	GodotPhysXSpace3D *space = space_owner.get_or_null(p_space);
	ERR_FAIL_NULL_V(space, PackedVector3Array());
	return space->get_debug_contacts();
}

int GodotPhysXServer3D::space_get_contact_count(RID p_space) const {
	GodotPhysXSpace3D *space = space_owner.get_or_null(p_space);
	ERR_FAIL_NULL_V(space, 0);
	return space->get_debug_contact_count();
}

PhysicsDirectSpaceState3D *GodotPhysXServer3D::space_get_direct_state(RID p_space) {
	GodotPhysXSpace3D *space = space_owner.get_or_null(p_space);
	ERR_FAIL_NULL_V(space, nullptr);
	return space->get_direct_state();
}

/* AREA API */

RID GodotPhysXServer3D::area_create() {
	GodotPhysXArea3D *area = memnew(GodotPhysXArea3D);
	RID rid = area_owner.make_rid(area);
	area->set_self(rid);
	return rid;
}

void GodotPhysXServer3D::area_set_space(RID p_area, RID p_space) {
	GodotPhysXArea3D *area = area_owner.get_or_null(p_area);
	ERR_FAIL_NULL(area);
	area->set_space(space_owner.get_or_null(p_space));
}

RID GodotPhysXServer3D::area_get_space(RID p_area) const {
	GodotPhysXArea3D *area = area_owner.get_or_null(p_area);
	ERR_FAIL_NULL_V(area, RID());
	GodotPhysXSpace3D *space = area->get_space();
	return space ? space->get_self() : RID();
}

void GodotPhysXServer3D::area_add_shape(RID p_area, RID p_shape, const Transform3D &p_transform, bool p_disabled) {
	GodotPhysXArea3D *area = area_owner.get_or_null(p_area);
	ERR_FAIL_NULL(area);
	GodotPhysXShape3D *shape = shape_owner.get_or_null(p_shape);
	ERR_FAIL_NULL(shape);
	area->add_shape(shape, p_transform, p_disabled);
}

void GodotPhysXServer3D::area_set_shape(RID p_area, int p_shape_idx, RID p_shape) {
	GodotPhysXArea3D *area = area_owner.get_or_null(p_area);
	ERR_FAIL_NULL(area);
	area->set_shape(p_shape_idx, shape_owner.get_or_null(p_shape));
}

void GodotPhysXServer3D::area_set_shape_transform(RID p_area, int p_shape_idx, const Transform3D &p_transform) {
	GodotPhysXArea3D *area = area_owner.get_or_null(p_area);
	ERR_FAIL_NULL(area);
	area->set_shape_transform(p_shape_idx, p_transform);
}

int GodotPhysXServer3D::area_get_shape_count(RID p_area) const {
	GodotPhysXArea3D *area = area_owner.get_or_null(p_area);
	ERR_FAIL_NULL_V(area, 0);
	return area->get_shape_count();
}

RID GodotPhysXServer3D::area_get_shape(RID p_area, int p_shape_idx) const {
	GodotPhysXArea3D *area = area_owner.get_or_null(p_area);
	ERR_FAIL_NULL_V(area, RID());
	const GodotPhysXArea3D::ShapeRef *sr = area->get_shape_ref(p_shape_idx);
	return (sr && sr->shape) ? sr->shape->get_self() : RID();
}

Transform3D GodotPhysXServer3D::area_get_shape_transform(RID p_area, int p_shape_idx) const {
	GodotPhysXArea3D *area = area_owner.get_or_null(p_area);
	ERR_FAIL_NULL_V(area, Transform3D());
	const GodotPhysXArea3D::ShapeRef *sr = area->get_shape_ref(p_shape_idx);
	return sr ? sr->xform : Transform3D();
}

void GodotPhysXServer3D::area_remove_shape(RID p_area, int p_shape_idx) {
	GodotPhysXArea3D *area = area_owner.get_or_null(p_area);
	ERR_FAIL_NULL(area);
	area->remove_shape(p_shape_idx);
}

void GodotPhysXServer3D::area_clear_shapes(RID p_area) {
	GodotPhysXArea3D *area = area_owner.get_or_null(p_area);
	ERR_FAIL_NULL(area);
	area->clear_shapes();
}

void GodotPhysXServer3D::area_set_shape_disabled(RID p_area, int p_shape_idx, bool p_disabled) {
	GodotPhysXArea3D *area = area_owner.get_or_null(p_area);
	ERR_FAIL_NULL(area);
	area->set_shape_disabled(p_shape_idx, p_disabled);
}

void GodotPhysXServer3D::area_attach_object_instance_id(RID p_area, ObjectID p_id) {
	GodotPhysXArea3D *area = area_owner.get_or_null(p_area);
	ERR_FAIL_NULL(area);
	area->set_instance_id(p_id);
}

ObjectID GodotPhysXServer3D::area_get_object_instance_id(RID p_area) const {
	GodotPhysXArea3D *area = area_owner.get_or_null(p_area);
	ERR_FAIL_NULL_V(area, ObjectID());
	return area->get_instance_id();
}

void GodotPhysXServer3D::area_set_transform(RID p_area, const Transform3D &p_transform) {
	GodotPhysXArea3D *area = area_owner.get_or_null(p_area);
	ERR_FAIL_NULL(area);
	area->set_transform(p_transform);
}

Transform3D GodotPhysXServer3D::area_get_transform(RID p_area) const {
	GodotPhysXArea3D *area = area_owner.get_or_null(p_area);
	ERR_FAIL_NULL_V(area, Transform3D());
	return area->get_transform();
}

void GodotPhysXServer3D::area_set_collision_layer(RID p_area, uint32_t p_layer) {
	GodotPhysXArea3D *area = area_owner.get_or_null(p_area);
	ERR_FAIL_NULL(area);
	area->set_collision_layer(p_layer);
}

uint32_t GodotPhysXServer3D::area_get_collision_layer(RID p_area) const {
	GodotPhysXArea3D *area = area_owner.get_or_null(p_area);
	ERR_FAIL_NULL_V(area, 0);
	return area->get_collision_layer();
}

void GodotPhysXServer3D::area_set_collision_mask(RID p_area, uint32_t p_mask) {
	GodotPhysXArea3D *area = area_owner.get_or_null(p_area);
	ERR_FAIL_NULL(area);
	area->set_collision_mask(p_mask);
}

uint32_t GodotPhysXServer3D::area_get_collision_mask(RID p_area) const {
	GodotPhysXArea3D *area = area_owner.get_or_null(p_area);
	ERR_FAIL_NULL_V(area, 0);
	return area->get_collision_mask();
}

void GodotPhysXServer3D::area_set_monitorable(RID p_area, bool p_monitorable) {
	GodotPhysXArea3D *area = area_owner.get_or_null(p_area);
	ERR_FAIL_NULL(area);
	area->set_monitorable(p_monitorable);
}

void GodotPhysXServer3D::area_set_ray_pickable(RID p_area, bool p_enable) {
	GodotPhysXArea3D *area = area_owner.get_or_null(p_area);
	ERR_FAIL_NULL(area);
	area->set_ray_pickable(p_enable);
}

void GodotPhysXServer3D::area_set_monitor_callback(RID p_area, const Callable &p_callback) {
	GodotPhysXArea3D *area = area_owner.get_or_null(p_area);
	ERR_FAIL_NULL(area);
	area->set_monitor_callback(p_callback);
}

void GodotPhysXServer3D::area_set_area_monitor_callback(RID p_area, const Callable &p_callback) {
	GodotPhysXArea3D *area = area_owner.get_or_null(p_area);
	ERR_FAIL_NULL(area);
	area->set_area_monitor_callback(p_callback);
}

void GodotPhysXServer3D::area_set_param(RID p_area, PS3DE::AreaParameter p_param, const Variant &p_value) {
	// The scene tree writes default gravity to the space RID, which doubles as
	// the space's default area.
	GodotPhysXSpace3D *space = space_owner.get_or_null(p_area);
	if (space) {
		if (p_param == PS3DE::AREA_PARAM_GRAVITY) {
			space->set_gravity_magnitude(p_value);
		} else if (p_param == PS3DE::AREA_PARAM_GRAVITY_VECTOR) {
			space->set_gravity_direction(p_value);
		} else if (p_param == PS3DE::AREA_PARAM_LINEAR_DAMP) {
			space->set_default_damping(p_value, space->get_default_angular_damp());
		} else if (p_param == PS3DE::AREA_PARAM_ANGULAR_DAMP) {
			space->set_default_damping(space->get_default_linear_damp(), p_value);
		}
		return;
	}
	GodotPhysXArea3D *area = area_owner.get_or_null(p_area);
	ERR_FAIL_NULL(area);
	area->set_param(p_param, p_value);
}

Variant GodotPhysXServer3D::area_get_param(RID p_area, PS3DE::AreaParameter p_param) const {
	GodotPhysXSpace3D *space = space_owner.get_or_null(p_area);
	if (space) {
		if (p_param == PS3DE::AREA_PARAM_GRAVITY) {
			return space->get_gravity().length();
		} else if (p_param == PS3DE::AREA_PARAM_GRAVITY_VECTOR) {
			return space->get_gravity().normalized();
		} else if (p_param == PS3DE::AREA_PARAM_LINEAR_DAMP) {
			return space->get_default_linear_damp();
		} else if (p_param == PS3DE::AREA_PARAM_ANGULAR_DAMP) {
			return space->get_default_angular_damp();
		}
		return Variant();
	}
	GodotPhysXArea3D *area = area_owner.get_or_null(p_area);
	ERR_FAIL_NULL_V(area, Variant());
	return area->get_param(p_param);
}

/* BODY API */

RID GodotPhysXServer3D::body_create() {
	GodotPhysXBody3D *body = memnew(GodotPhysXBody3D);
	RID rid = body_owner.make_rid(body);
	body->set_self(rid);
	return rid;
}

void GodotPhysXServer3D::body_set_space(RID p_body, RID p_space) {
	GodotPhysXBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(body);
	body->set_space(p_space.is_valid() ? space_owner.get_or_null(p_space) : nullptr);
}

RID GodotPhysXServer3D::body_get_space(RID p_body) const {
	GodotPhysXBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL_V(body, RID());
	GodotPhysXSpace3D *space = body->get_space();
	return space ? space->get_self() : RID();
}

void GodotPhysXServer3D::body_set_mode(RID p_body, PS3DE::BodyMode p_mode) {
	GodotPhysXBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(body);
	body->set_mode(p_mode);
}

PS3DE::BodyMode GodotPhysXServer3D::body_get_mode(RID p_body) const {
	GodotPhysXBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL_V(body, PS3DE::BODY_MODE_STATIC);
	return body->get_mode();
}

void GodotPhysXServer3D::body_add_shape(RID p_body, RID p_shape, const Transform3D &p_transform, bool p_disabled) {
	GodotPhysXBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(body);
	GodotPhysXShape3D *shape = shape_owner.get_or_null(p_shape);
	ERR_FAIL_NULL(shape);
	body->add_shape(shape, p_transform, p_disabled);
}

void GodotPhysXServer3D::body_set_shape(RID p_body, int p_shape_idx, RID p_shape) {
	GodotPhysXBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(body);
	body->set_shape(p_shape_idx, shape_owner.get_or_null(p_shape));
}

void GodotPhysXServer3D::body_set_shape_transform(RID p_body, int p_shape_idx, const Transform3D &p_transform) {
	GodotPhysXBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(body);
	body->set_shape_transform(p_shape_idx, p_transform);
}

int GodotPhysXServer3D::body_get_shape_count(RID p_body) const {
	GodotPhysXBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL_V(body, 0);
	return body->get_shape_count();
}

RID GodotPhysXServer3D::body_get_shape(RID p_body, int p_shape_idx) const {
	GodotPhysXBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL_V(body, RID());
	const GodotPhysXBody3D::ShapeRef *sr = body->get_shape_ref(p_shape_idx);
	return (sr && sr->shape) ? sr->shape->get_self() : RID();
}

Transform3D GodotPhysXServer3D::body_get_shape_transform(RID p_body, int p_shape_idx) const {
	GodotPhysXBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL_V(body, Transform3D());
	const GodotPhysXBody3D::ShapeRef *sr = body->get_shape_ref(p_shape_idx);
	return sr ? sr->xform : Transform3D();
}

void GodotPhysXServer3D::body_remove_shape(RID p_body, int p_shape_idx) {
	GodotPhysXBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(body);
	body->remove_shape(p_shape_idx);
}

void GodotPhysXServer3D::body_clear_shapes(RID p_body) {
	GodotPhysXBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(body);
	body->clear_shapes();
}

void GodotPhysXServer3D::body_set_shape_disabled(RID p_body, int p_shape_idx, bool p_disabled) {
	GodotPhysXBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(body);
	body->set_shape_disabled(p_shape_idx, p_disabled);
}

void GodotPhysXServer3D::body_attach_object_instance_id(RID p_body, ObjectID p_id) {
	if (GodotPhysXBody3D *body = body_owner.get_or_null(p_body)) {
		body->set_instance_id(p_id);
		return;
	}
	// The stock SoftBody3D node attaches its id through this call too.
	if (GodotPhysXSoftBody3D *soft_body = soft_body_owner.get_or_null(p_body)) {
		soft_body->set_instance_id(p_id);
		return;
	}
	ERR_FAIL_MSG("PhysX: body_attach_object_instance_id on an invalid RID.");
}

ObjectID GodotPhysXServer3D::body_get_object_instance_id(RID p_body) const {
	if (GodotPhysXBody3D *body = body_owner.get_or_null(p_body)) {
		return body->get_instance_id();
	}
	if (GodotPhysXSoftBody3D *soft_body = soft_body_owner.get_or_null(p_body)) {
		return soft_body->get_instance_id();
	}
	ERR_FAIL_V_MSG(ObjectID(), "PhysX: body_get_object_instance_id on an invalid RID.");
}

void GodotPhysXServer3D::body_set_collision_layer(RID p_body, uint32_t p_layer) {
	GodotPhysXBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(body);
	body->set_collision_layer(p_layer);
}

uint32_t GodotPhysXServer3D::body_get_collision_layer(RID p_body) const {
	GodotPhysXBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL_V(body, 0);
	return body->get_collision_layer();
}

void GodotPhysXServer3D::body_set_collision_mask(RID p_body, uint32_t p_mask) {
	GodotPhysXBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(body);
	body->set_collision_mask(p_mask);
}

uint32_t GodotPhysXServer3D::body_get_collision_mask(RID p_body) const {
	GodotPhysXBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL_V(body, 0);
	return body->get_collision_mask();
}

void GodotPhysXServer3D::body_set_collision_priority(RID p_body, real_t p_priority) {
	GodotPhysXBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(body);
	body->set_collision_priority(p_priority);
}

real_t GodotPhysXServer3D::body_get_collision_priority(RID p_body) const {
	GodotPhysXBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL_V(body, 0.0);
	return body->get_collision_priority();
}

void GodotPhysXServer3D::body_set_user_flags(RID p_body, uint32_t p_flags) {
	WARN_PRINT("Body user flags are not supported by PhysX. Any such value will be ignored.");
}

void GodotPhysXServer3D::body_set_contacts_reported_depth_threshold(RID p_body, real_t p_threshold) {
	WARN_PRINT("Per-body contact depth threshold is not supported by PhysX. Any such value will be ignored.");
}

void GodotPhysXServer3D::body_set_enable_continuous_collision_detection(RID p_body, bool p_enable) {
	GodotPhysXBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(body);
	body->set_ccd(p_enable);
}

bool GodotPhysXServer3D::body_is_continuous_collision_detection_enabled(RID p_body) const {
	GodotPhysXBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL_V(body, false);
	return body->is_ccd_enabled();
}

void GodotPhysXServer3D::body_set_ray_pickable(RID p_body, bool p_enable) {
	GodotPhysXBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(body);
	body->set_ray_pickable(p_enable);
}

void GodotPhysXServer3D::body_set_param(RID p_body, PS3DE::BodyParameter p_param, const Variant &p_value) {
	GodotPhysXBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(body);
	body->set_param(p_param, p_value);
}

Variant GodotPhysXServer3D::body_get_param(RID p_body, PS3DE::BodyParameter p_param) const {
	GodotPhysXBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL_V(body, Variant());
	return body->get_param(p_param);
}

void GodotPhysXServer3D::body_set_state(RID p_body, PS3DE::BodyState p_state, const Variant &p_variant) {
	GodotPhysXBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(body);
	body->set_state(p_state, p_variant);
}

Variant GodotPhysXServer3D::body_get_state(RID p_body, PS3DE::BodyState p_state) const {
	GodotPhysXBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL_V(body, Variant());
	return body->get_state(p_state);
}

void GodotPhysXServer3D::body_apply_central_impulse(RID p_body, const Vector3 &p_impulse) {
	GodotPhysXBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(body);
	body->apply_central_impulse(p_impulse);
}

void GodotPhysXServer3D::body_apply_impulse(RID p_body, const Vector3 &p_impulse, const Vector3 &p_position) {
	GodotPhysXBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(body);
	body->apply_impulse(p_impulse, p_position);
}

void GodotPhysXServer3D::body_apply_torque_impulse(RID p_body, const Vector3 &p_impulse) {
	GodotPhysXBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(body);
	body->apply_torque_impulse(p_impulse);
}

void GodotPhysXServer3D::body_apply_central_force(RID p_body, const Vector3 &p_force) {
	GodotPhysXBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(body);
	body->apply_central_force(p_force);
}

void GodotPhysXServer3D::body_apply_force(RID p_body, const Vector3 &p_force, const Vector3 &p_position) {
	GodotPhysXBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(body);
	body->apply_force(p_force, p_position);
}

void GodotPhysXServer3D::body_apply_torque(RID p_body, const Vector3 &p_torque) {
	GodotPhysXBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(body);
	body->apply_torque(p_torque);
}

void GodotPhysXServer3D::body_add_constant_central_force(RID p_body, const Vector3 &p_force) {
	GodotPhysXBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(body);
	body->add_constant_central_force(p_force);
}

void GodotPhysXServer3D::body_add_constant_force(RID p_body, const Vector3 &p_force, const Vector3 &p_position) {
	GodotPhysXBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(body);
	body->add_constant_force(p_force, p_position);
}

void GodotPhysXServer3D::body_add_constant_torque(RID p_body, const Vector3 &p_torque) {
	GodotPhysXBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(body);
	body->add_constant_torque(p_torque);
}

void GodotPhysXServer3D::body_set_constant_force(RID p_body, const Vector3 &p_force) {
	GodotPhysXBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(body);
	body->set_constant_force(p_force);
}

Vector3 GodotPhysXServer3D::body_get_constant_force(RID p_body) const {
	const GodotPhysXBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL_V(body, Vector3());
	return body->get_constant_force();
}

void GodotPhysXServer3D::body_set_constant_torque(RID p_body, const Vector3 &p_torque) {
	GodotPhysXBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(body);
	body->set_constant_torque(p_torque);
}

Vector3 GodotPhysXServer3D::body_get_constant_torque(RID p_body) const {
	const GodotPhysXBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL_V(body, Vector3());
	return body->get_constant_torque();
}

void GodotPhysXServer3D::body_set_axis_velocity(RID p_body, const Vector3 &p_axis_velocity) {
	GodotPhysXBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(body);
	body->set_axis_velocity(p_axis_velocity);
}

void GodotPhysXServer3D::body_reset_mass_properties(RID p_body) {
	GodotPhysXBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(body);
	body->reset_mass_properties();
}

void GodotPhysXServer3D::body_set_axis_lock(RID p_body, PS3DE::BodyAxis p_axis, bool p_lock) {
	GodotPhysXBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(body);
	body->set_axis_lock(p_axis, p_lock);
}

bool GodotPhysXServer3D::body_is_axis_locked(RID p_body, PS3DE::BodyAxis p_axis) const {
	GodotPhysXBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL_V(body, false);
	return body->is_axis_locked(p_axis);
}

void GodotPhysXServer3D::body_set_max_contacts_reported(RID p_body, int p_contacts) {
	GodotPhysXBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(body);
	body->set_max_contacts_reported(p_contacts);
}

int GodotPhysXServer3D::body_get_max_contacts_reported(RID p_body) const {
	GodotPhysXBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL_V(body, 0);
	return body->get_max_contacts_reported();
}

void GodotPhysXServer3D::body_set_omit_force_integration(RID p_body, bool p_omit) {
	GodotPhysXBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(body);
	body->set_omit_force_integration(p_omit);
}

bool GodotPhysXServer3D::body_is_omitting_force_integration(RID p_body) const {
	GodotPhysXBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL_V(body, false);
	return body->is_omitting_force_integration();
}

void GodotPhysXServer3D::body_set_state_sync_callback(RID p_body, const Callable &p_callable) {
	if (p_body == dispatch_body) {
		p_callable.call(); // a run_on_physics_thread() call, now on the physics thread
		return;
	}
	GodotPhysXBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(body);
	body->set_state_sync_callback(p_callable);
}

void GodotPhysXServer3D::body_set_force_integration_callback(RID p_body, const Callable &p_callable, const Variant &p_udata) {
	GodotPhysXBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(body);
	body->set_force_integration_callback(p_callable, p_udata);
}

PhysicsDirectBodyState3D *GodotPhysXServer3D::body_get_direct_state(RID p_body) {
	GodotPhysXBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL_V(body, nullptr);
	return body->get_direct_state();
}

bool GodotPhysXServer3D::body_test_motion(RID p_body, const PS3DT::MotionParameters &p_parameters, PS3DT::MotionResult *r_result) {
	GodotPhysXBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL_V(body, false);
	GodotPhysXSpace3D *space = body->get_space();
	ERR_FAIL_NULL_V(space, false);
	return space->test_body_motion(body, p_parameters, r_result);
}

/* JOINT API */

#define GET_JOINT(m_var, m_rid, m_ret) \
	GodotPhysXJoint3D *m_var = joint_owner.get_or_null(m_rid); \
	ERR_FAIL_NULL_V(m_var, m_ret)
#define GET_JOINT_VOID(m_var, m_rid) \
	GodotPhysXJoint3D *m_var = joint_owner.get_or_null(m_rid); \
	ERR_FAIL_NULL(m_var)

RID GodotPhysXServer3D::joint_create() {
	GodotPhysXJoint3D *joint = memnew(GodotPhysXJoint3D);
	RID rid = joint_owner.make_rid(joint);
	joint->set_self(rid);
	return rid;
}

void GodotPhysXServer3D::joint_clear(RID p_joint) {
	GET_JOINT_VOID(joint, p_joint);
	joint->clear();
}

PS3DE::JointType GodotPhysXServer3D::joint_get_type(RID p_joint) const {
	GET_JOINT(joint, p_joint, PS3DE::JOINT_TYPE_MAX);
	return joint->get_type();
}

void GodotPhysXServer3D::joint_set_solver_priority(RID p_joint, int p_priority) {
	GET_JOINT_VOID(joint, p_joint);
	joint->set_solver_priority(p_priority);
}

int GodotPhysXServer3D::joint_get_solver_priority(RID p_joint) const {
	GET_JOINT(joint, p_joint, 0);
	return joint->get_solver_priority();
}

void GodotPhysXServer3D::joint_disable_collisions_between_bodies(RID p_joint, bool p_disable) {
	GET_JOINT_VOID(joint, p_joint);
	joint->set_collisions_disabled(p_disable);
}

bool GodotPhysXServer3D::joint_is_disabled_collisions_between_bodies(RID p_joint) const {
	GET_JOINT(joint, p_joint, true);
	return joint->are_collisions_disabled();
}

void GodotPhysXServer3D::joint_make_pin(RID p_joint, RID p_body_A, const Vector3 &p_local_A, RID p_body_B, const Vector3 &p_local_B) {
	GET_JOINT_VOID(joint, p_joint);
	joint->make_pin(body_owner.get_or_null(p_body_A), p_local_A, body_owner.get_or_null(p_body_B), p_local_B);
}

void GodotPhysXServer3D::pin_joint_set_param(RID p_joint, PS3DE::PinJointParam p_param, real_t p_value) {
	// Bullet-era bias / damping / impulse clamp -- unsupported here, as in
	// Jolt; a warning only when set away from the default (joint nodes and
	// PhysicalBone3D send the defaults every time).
	const real_t def = p_param == PS3DE::PIN_JOINT_DAMPING ? 1.0 : (p_param == PS3DE::PIN_JOINT_IMPULSE_CLAMP ? 0.0 : 0.3);
	if (!Math::is_equal_approx(p_value, def)) {
		WARN_PRINT_ONCE("PhysX: pin joint parameters are not supported and will be ignored.");
	}
}
real_t GodotPhysXServer3D::pin_joint_get_param(RID p_joint, PS3DE::PinJointParam p_param) const {
	return 0.0;
}

void GodotPhysXServer3D::pin_joint_set_local_a(RID p_joint, const Vector3 &p_A) {
	GET_JOINT_VOID(joint, p_joint);
	joint->set_pin_local_a(p_A);
}
Vector3 GodotPhysXServer3D::pin_joint_get_local_a(RID p_joint) const {
	GET_JOINT(joint, p_joint, Vector3());
	return joint->get_pin_local_a();
}
void GodotPhysXServer3D::pin_joint_set_local_b(RID p_joint, const Vector3 &p_B) {
	GET_JOINT_VOID(joint, p_joint);
	joint->set_pin_local_b(p_B);
}
Vector3 GodotPhysXServer3D::pin_joint_get_local_b(RID p_joint) const {
	GET_JOINT(joint, p_joint, Vector3());
	return joint->get_pin_local_b();
}

void GodotPhysXServer3D::joint_make_hinge(RID p_joint, RID p_body_A, const Transform3D &p_hinge_A, RID p_body_B, const Transform3D &p_hinge_B) {
	GET_JOINT_VOID(joint, p_joint);
	joint->make_hinge(body_owner.get_or_null(p_body_A), p_hinge_A, body_owner.get_or_null(p_body_B), p_hinge_B);
}

void GodotPhysXServer3D::joint_make_hinge_simple(RID p_joint, RID p_body_A, const Vector3 &p_pivot_A, const Vector3 &p_axis_A, RID p_body_B, const Vector3 &p_pivot_B, const Vector3 &p_axis_B) {
	// Build hinge frames whose Z axis is the hinge axis.
	auto frame_from = [](const Vector3 &p_pivot, const Vector3 &p_axis) {
		Vector3 z = p_axis.normalized();
		Vector3 x = (Math::abs(z.x) < 0.9) ? Vector3(1, 0, 0) : Vector3(0, 1, 0);
		x = (x - z * x.dot(z)).normalized();
		Vector3 y = z.cross(x);
		Basis b;
		b.set_column(0, x);
		b.set_column(1, y);
		b.set_column(2, z);
		return Transform3D(b, p_pivot);
	};
	joint_make_hinge(p_joint, p_body_A, frame_from(p_pivot_A, p_axis_A), p_body_B, frame_from(p_pivot_B, p_axis_B));
}

void GodotPhysXServer3D::hinge_joint_set_param(RID p_joint, PS3DE::HingeJointParam p_param, real_t p_value) {
	GET_JOINT_VOID(joint, p_joint);
	joint->set_hinge_param(p_param, p_value);
}
real_t GodotPhysXServer3D::hinge_joint_get_param(RID p_joint, PS3DE::HingeJointParam p_param) const {
	GET_JOINT(joint, p_joint, 0.0);
	return joint->get_hinge_param(p_param);
}
void GodotPhysXServer3D::hinge_joint_set_flag(RID p_joint, PS3DE::HingeJointFlag p_flag, bool p_enabled) {
	GET_JOINT_VOID(joint, p_joint);
	joint->set_hinge_flag(p_flag, p_enabled);
}
bool GodotPhysXServer3D::hinge_joint_get_flag(RID p_joint, PS3DE::HingeJointFlag p_flag) const {
	GET_JOINT(joint, p_joint, false);
	return joint->get_hinge_flag(p_flag);
}

void GodotPhysXServer3D::joint_make_slider(RID p_joint, RID p_body_A, const Transform3D &p_local_frame_A, RID p_body_B, const Transform3D &p_local_frame_B) {
	GET_JOINT_VOID(joint, p_joint);
	joint->make_slider(body_owner.get_or_null(p_body_A), p_local_frame_A, body_owner.get_or_null(p_body_B), p_local_frame_B);
}
void GodotPhysXServer3D::slider_joint_set_param(RID p_joint, PS3DE::SliderJointParam p_param, real_t p_value) {
	GET_JOINT_VOID(joint, p_joint);
	joint->set_slider_param(p_param, p_value);
}
real_t GodotPhysXServer3D::slider_joint_get_param(RID p_joint, PS3DE::SliderJointParam p_param) const {
	GET_JOINT(joint, p_joint, 0.0);
	return joint->get_slider_param(p_param);
}

void GodotPhysXServer3D::joint_make_cone_twist(RID p_joint, RID p_body_A, const Transform3D &p_local_frame_A, RID p_body_B, const Transform3D &p_local_frame_B) {
	GET_JOINT_VOID(joint, p_joint);
	joint->make_cone_twist(body_owner.get_or_null(p_body_A), p_local_frame_A, body_owner.get_or_null(p_body_B), p_local_frame_B);
}
void GodotPhysXServer3D::cone_twist_joint_set_param(RID p_joint, PS3DE::ConeTwistJointParam p_param, real_t p_value) {
	GET_JOINT_VOID(joint, p_joint);
	joint->set_cone_twist_param(p_param, p_value);
}
real_t GodotPhysXServer3D::cone_twist_joint_get_param(RID p_joint, PS3DE::ConeTwistJointParam p_param) const {
	GET_JOINT(joint, p_joint, 0.0);
	return joint->get_cone_twist_param(p_param);
}

void GodotPhysXServer3D::joint_make_generic_6dof(RID p_joint, RID p_body_A, const Transform3D &p_local_frame_A, RID p_body_B, const Transform3D &p_local_frame_B) {
	GET_JOINT_VOID(joint, p_joint);
	joint->make_6dof(body_owner.get_or_null(p_body_A), p_local_frame_A, body_owner.get_or_null(p_body_B), p_local_frame_B);
}
void GodotPhysXServer3D::generic_6dof_joint_set_param(RID p_joint, Vector3::Axis p_axis, PS3DE::G6DOFJointAxisParam p_param, real_t p_value) {
	GET_JOINT_VOID(joint, p_joint);
	joint->set_6dof_param(p_axis, p_param, p_value);
}
real_t GodotPhysXServer3D::generic_6dof_joint_get_param(RID p_joint, Vector3::Axis p_axis, PS3DE::G6DOFJointAxisParam p_param) const {
	GET_JOINT(joint, p_joint, 0.0);
	return joint->get_6dof_param(p_axis, p_param);
}
void GodotPhysXServer3D::generic_6dof_joint_set_flag(RID p_joint, Vector3::Axis p_axis, PS3DE::G6DOFJointAxisFlag p_flag, bool p_enable) {
	GET_JOINT_VOID(joint, p_joint);
	joint->set_6dof_flag(p_axis, p_flag, p_enable);
}
bool GodotPhysXServer3D::generic_6dof_joint_get_flag(RID p_joint, Vector3::Axis p_axis, PS3DE::G6DOFJointAxisFlag p_flag) const {
	GET_JOINT(joint, p_joint, false);
	return joint->get_6dof_flag(p_axis, p_flag);
}
void GodotPhysXServer3D::generic_6dof_joint_set_angular_target_rotation(RID p_joint, const Quaternion &p_target_rotation) {
	GET_JOINT_VOID(joint, p_joint);
	ERR_FAIL_COND(joint->get_type() != PS3DE::JOINT_TYPE_6DOF);
	joint->set_angular_target_rotation(p_target_rotation);
}
Quaternion GodotPhysXServer3D::generic_6dof_joint_get_angular_target_rotation(RID p_joint) const {
	GET_JOINT(joint, p_joint, Quaternion());
	ERR_FAIL_COND_V(joint->get_type() != PS3DE::JOINT_TYPE_6DOF, Quaternion());
	return joint->get_angular_target_rotation();
}

/* PARTICLE FLUID */

RID GodotPhysXServer3D::particle_fluid_create() {
	GodotPhysXParticleFluid3D *fluid = memnew(GodotPhysXParticleFluid3D);
	RID rid = fluid_owner.make_rid(fluid);
	fluid->set_self(rid);
	return rid;
}

void GodotPhysXServer3D::particle_fluid_set_space(RID p_fluid, RID p_space) {
	QUEUE_UNLESS_SAFE(particle_fluid_set_space(p_fluid, p_space))
	GodotPhysXParticleFluid3D *fluid = fluid_owner.get_or_null(p_fluid);
	ERR_FAIL_NULL(fluid);
	GodotPhysXSpace3D *space = space_owner.get_or_null(p_space);
	fluid->set_space(space);
}

void GodotPhysXServer3D::particle_fluid_set_param(RID p_fluid, int p_param, real_t p_value) {
	QUEUE_UNLESS_SAFE(particle_fluid_set_param(p_fluid, p_param, p_value))
	GodotPhysXParticleFluid3D *fluid = fluid_owner.get_or_null(p_fluid);
	ERR_FAIL_NULL(fluid);
	ERR_FAIL_INDEX(p_param, GodotPhysXParticleFluid3D::PARAM_MAX);
	fluid->set_param((GodotPhysXParticleFluid3D::Param)p_param, p_value);
}

void GodotPhysXServer3D::particle_fluid_set_granular(RID p_fluid, bool p_enabled, real_t p_friction) {
	QUEUE_UNLESS_SAFE(particle_fluid_set_granular(p_fluid, p_enabled, p_friction))
	GodotPhysXParticleFluid3D *fluid = fluid_owner.get_or_null(p_fluid);
	ERR_FAIL_NULL(fluid);
	fluid->set_granular(p_enabled, p_friction);
}

void GodotPhysXServer3D::particle_fluid_set_capacity(RID p_fluid, int p_max) {
	QUEUE_UNLESS_SAFE(particle_fluid_set_capacity(p_fluid, p_max))
	GodotPhysXParticleFluid3D *fluid = fluid_owner.get_or_null(p_fluid);
	ERR_FAIL_NULL(fluid);
	fluid->set_capacity(p_max > 0 ? (uint32_t)p_max : 1);
}

void GodotPhysXServer3D::particle_fluid_set_particles(RID p_fluid, const Vector<Vector3> &p_positions, const Vector3 &p_initial_velocity) {
	QUEUE_UNLESS_SAFE(particle_fluid_set_particles(p_fluid, p_positions, p_initial_velocity))
	GodotPhysXParticleFluid3D *fluid = fluid_owner.get_or_null(p_fluid);
	ERR_FAIL_NULL(fluid);
	fluid->set_particles(p_positions, p_initial_velocity);
}

void GodotPhysXServer3D::particle_fluid_emit(RID p_fluid, const Vector<Vector3> &p_positions, const Vector3 &p_velocity) {
	QUEUE_UNLESS_SAFE(particle_fluid_emit(p_fluid, p_positions, p_velocity))
	GodotPhysXParticleFluid3D *fluid = fluid_owner.get_or_null(p_fluid);
	ERR_FAIL_NULL(fluid);
	fluid->emit(p_positions, p_velocity);
}

void GodotPhysXServer3D::particle_fluid_clear(RID p_fluid) {
	QUEUE_UNLESS_SAFE(particle_fluid_clear(p_fluid))
	GodotPhysXParticleFluid3D *fluid = fluid_owner.get_or_null(p_fluid);
	ERR_FAIL_NULL(fluid);
	fluid->clear();
}

void GodotPhysXServer3D::particle_fluid_set_foam(RID p_fluid, bool p_enabled, int p_capacity, real_t p_lifetime, real_t p_threshold, real_t p_buoyancy, real_t p_size) {
	QUEUE_UNLESS_SAFE(particle_fluid_set_foam(p_fluid, p_enabled, p_capacity, p_lifetime, p_threshold, p_buoyancy, p_size))
	GodotPhysXParticleFluid3D *fluid = fluid_owner.get_or_null(p_fluid);
	ERR_FAIL_NULL(fluid);
	fluid->set_foam_capacity(p_capacity > 0 ? (uint32_t)p_capacity : 1);
	fluid->set_foam_lifetime(p_lifetime);
	fluid->set_foam_threshold(p_threshold);
	fluid->set_foam_buoyancy(p_buoyancy);
	fluid->set_foam_size(p_size);
	fluid->set_foam_enabled(p_enabled);
}

Vector<Vector3> GodotPhysXServer3D::particle_fluid_get_foam_positions(RID p_fluid) const {
	GodotPhysXParticleFluid3D *fluid = fluid_owner.get_or_null(p_fluid);
	ERR_FAIL_NULL_V(fluid, Vector<Vector3>());
	return fluid->copy_foam_positions();
}

int GodotPhysXServer3D::particle_fluid_get_foam_count(RID p_fluid) const {
	GodotPhysXParticleFluid3D *fluid = fluid_owner.get_or_null(p_fluid);
	ERR_FAIL_NULL_V(fluid, 0);
	return (int)fluid->get_foam_count();
}

void GodotPhysXServer3D::particle_fluid_set_surface_mesh(RID p_fluid, bool p_enabled) {
	QUEUE_UNLESS_SAFE(particle_fluid_set_surface_mesh(p_fluid, p_enabled))
	GodotPhysXParticleFluid3D *fluid = fluid_owner.get_or_null(p_fluid);
	ERR_FAIL_NULL(fluid);
	fluid->set_surface_mesh_enabled(p_enabled);
}

void GodotPhysXServer3D::particle_fluid_set_surface_anisotropy(RID p_fluid, bool p_enabled) {
	QUEUE_UNLESS_SAFE(particle_fluid_set_surface_anisotropy(p_fluid, p_enabled))
	GodotPhysXParticleFluid3D *fluid = fluid_owner.get_or_null(p_fluid);
	ERR_FAIL_NULL(fluid);
	fluid->set_surface_anisotropy_enabled(p_enabled);
}

int GodotPhysXServer3D::particle_fluid_get_surface_mesh(RID p_fluid, PackedVector3Array &r_vertices, PackedVector3Array &r_normals, PackedInt32Array &r_indices, uint32_t &r_version) const {
	GodotPhysXParticleFluid3D *fluid = fluid_owner.get_or_null(p_fluid);
	ERR_FAIL_NULL_V(fluid, 0);
	LocalVector<Vector3> v, n;
	LocalVector<int32_t> idx;
	const uint32_t tris = fluid->copy_surface_mesh(v, n, idx, r_version);
	if (tris == UINT32_MAX) {
		return -1; // unchanged; caller keeps its current mesh
	}
	r_vertices.resize(v.size());
	r_normals.resize(n.size());
	r_indices.resize(idx.size());
	if (v.size() > 0) {
		memcpy(r_vertices.ptrw(), v.ptr(), v.size() * sizeof(Vector3));
	}
	if (n.size() > 0) {
		memcpy(r_normals.ptrw(), n.ptr(), n.size() * sizeof(Vector3));
	}
	if (idx.size() > 0) {
		memcpy(r_indices.ptrw(), idx.ptr(), idx.size() * sizeof(int32_t));
	}
	return (int)tris;
}

int GodotPhysXServer3D::particle_fluid_get_foam_mesh(RID p_fluid, PackedVector3Array &r_vertices, PackedVector3Array &r_normals, PackedInt32Array &r_indices, uint32_t &r_version) const {
	GodotPhysXParticleFluid3D *fluid = fluid_owner.get_or_null(p_fluid);
	ERR_FAIL_NULL_V(fluid, 0);
	LocalVector<Vector3> v, n;
	LocalVector<int32_t> idx;
	const uint32_t tris = fluid->copy_foam_mesh(v, n, idx, r_version);
	if (tris == UINT32_MAX) {
		return -1;
	}
	r_vertices.resize(v.size());
	r_normals.resize(n.size());
	r_indices.resize(idx.size());
	if (v.size() > 0) {
		memcpy(r_vertices.ptrw(), v.ptr(), v.size() * sizeof(Vector3));
	}
	if (n.size() > 0) {
		memcpy(r_normals.ptrw(), n.ptr(), n.size() * sizeof(Vector3));
	}
	if (idx.size() > 0) {
		memcpy(r_indices.ptrw(), idx.ptr(), idx.size() * sizeof(int32_t));
	}
	return (int)tris;
}

Vector<Vector3> GodotPhysXServer3D::particle_fluid_get_positions(RID p_fluid) const {
	GodotPhysXParticleFluid3D *fluid = fluid_owner.get_or_null(p_fluid);
	ERR_FAIL_NULL_V(fluid, Vector<Vector3>());
	return fluid->copy_positions();
}

int GodotPhysXServer3D::particle_fluid_get_particle_count(RID p_fluid) const {
	GodotPhysXParticleFluid3D *fluid = fluid_owner.get_or_null(p_fluid);
	ERR_FAIL_NULL_V(fluid, 0);
	return (int)fluid->get_particle_count();
}

real_t GodotPhysXServer3D::particle_fluid_get_submersion(RID p_fluid, const AABB &p_world_aabb) const {
	GodotPhysXParticleFluid3D *fluid = fluid_owner.get_or_null(p_fluid);
	ERR_FAIL_NULL_V(fluid, 0.0);
	return fluid->get_submersion(p_world_aabb);
}

/* GPU CLOTH */

RID GodotPhysXServer3D::cloth_create() {
	if (!px_cuda) {
		return RID(); // no CUDA -> the node uses its CPU fallback
	}
	GodotPhysXCloth3D *cloth = memnew(GodotPhysXCloth3D);
	RID rid = cloth_owner.make_rid(cloth);
	cloth->set_self(rid);
	return rid;
}

void GodotPhysXServer3D::cloth_set_space(RID p_cloth, RID p_space) {
	QUEUE_UNLESS_SAFE(cloth_set_space(p_cloth, p_space))
	GodotPhysXCloth3D *cloth = cloth_owner.get_or_null(p_cloth);
	ERR_FAIL_NULL(cloth);
	cloth->set_space(space_owner.get_or_null(p_space));
}

void GodotPhysXServer3D::cloth_set_params(RID p_cloth, real_t p_thickness, real_t p_density, real_t p_stretch, real_t p_bend, real_t p_damping, real_t p_friction, uint32_t p_collision_mask) {
	QUEUE_UNLESS_SAFE(cloth_set_params(p_cloth, p_thickness, p_density, p_stretch, p_bend, p_damping, p_friction, p_collision_mask))
	GodotPhysXCloth3D *cloth = cloth_owner.get_or_null(p_cloth);
	ERR_FAIL_NULL(cloth);
	cloth->set_params(p_thickness, p_density, p_stretch, p_bend, p_damping, p_friction, p_collision_mask);
}

void GodotPhysXServer3D::cloth_set_max_speed(RID p_cloth, real_t p_max_speed) {
	QUEUE_UNLESS_SAFE(cloth_set_max_speed(p_cloth, p_max_speed))
	GodotPhysXCloth3D *cloth = cloth_owner.get_or_null(p_cloth);
	ERR_FAIL_NULL(cloth);
	cloth->set_max_speed(p_max_speed);
}

void GodotPhysXServer3D::cloth_set_iterations(RID p_cloth, int p_iterations) {
	QUEUE_UNLESS_SAFE(cloth_set_iterations(p_cloth, p_iterations))
	GodotPhysXCloth3D *cloth = cloth_owner.get_or_null(p_cloth);
	ERR_FAIL_NULL(cloth);
	cloth->set_iterations(p_iterations);
}

void GodotPhysXServer3D::cloth_build(RID p_cloth, const Vector<Vector3> &p_positions, const Vector<int32_t> &p_indices, const Transform3D &p_xform) {
	QUEUE_UNLESS_SAFE(cloth_build(p_cloth, p_positions, p_indices, p_xform))
	GodotPhysXCloth3D *cloth = cloth_owner.get_or_null(p_cloth);
	ERR_FAIL_NULL(cloth);
	cloth->build(p_positions, p_indices, p_xform);
}

void GodotPhysXServer3D::cloth_reset(RID p_cloth, const Vector<Vector3> &p_positions) {
	QUEUE_UNLESS_SAFE(cloth_reset(p_cloth, p_positions))
	GodotPhysXCloth3D *cloth = cloth_owner.get_or_null(p_cloth);
	ERR_FAIL_NULL(cloth);
	cloth->reset(p_positions);
}

void GodotPhysXServer3D::cloth_set_simulating(RID p_cloth, bool p_simulating) {
	QUEUE_UNLESS_SAFE(cloth_set_simulating(p_cloth, p_simulating))
	GodotPhysXCloth3D *cloth = cloth_owner.get_or_null(p_cloth);
	ERR_FAIL_NULL(cloth);
	cloth->set_simulating(p_simulating);
}

void GodotPhysXServer3D::cloth_set_pinned(RID p_cloth, const Vector<int32_t> &p_pinned) {
	QUEUE_UNLESS_SAFE(cloth_set_pinned(p_cloth, p_pinned))
	GodotPhysXCloth3D *cloth = cloth_owner.get_or_null(p_cloth);
	ERR_FAIL_NULL(cloth);
	cloth->set_pinned(p_pinned);
}

void GodotPhysXServer3D::cloth_set_pin_targets(RID p_cloth, const Vector<Vector3> &p_world_targets) {
	QUEUE_UNLESS_SAFE(cloth_set_pin_targets(p_cloth, p_world_targets))
	GodotPhysXCloth3D *cloth = cloth_owner.get_or_null(p_cloth);
	ERR_FAIL_NULL(cloth);
	cloth->set_pin_targets(p_world_targets);
}

void GodotPhysXServer3D::cloth_apply_wind(RID p_cloth, const Vector3 &p_wind, real_t p_drag, real_t p_lift, real_t p_dt) {
	QUEUE_UNLESS_SAFE(cloth_apply_wind(p_cloth, p_wind, p_drag, p_lift, p_dt))
	GodotPhysXCloth3D *cloth = cloth_owner.get_or_null(p_cloth);
	ERR_FAIL_NULL(cloth);
	cloth->apply_wind(p_wind, p_drag, p_lift, p_dt);
}

bool GodotPhysXServer3D::cloth_is_ready(RID p_cloth) const {
	GodotPhysXCloth3D *cloth = cloth_owner.get_or_null(p_cloth);
	return cloth && cloth->is_ready();
}

int GodotPhysXServer3D::cloth_get_mesh(RID p_cloth, PackedVector3Array &r_positions, PackedInt32Array &r_indices, uint32_t &r_version) const {
	GodotPhysXCloth3D *cloth = cloth_owner.get_or_null(p_cloth);
	ERR_FAIL_NULL_V(cloth, 0);
	LocalVector<Vector3> p;
	LocalVector<int32_t> idx;
	const uint32_t tris = cloth->copy_mesh(p, idx, r_version);
	if (tris == UINT32_MAX) {
		return -1;
	}
	r_positions.resize(p.size());
	r_indices.resize(idx.size());
	if (p.size() > 0) {
		memcpy(r_positions.ptrw(), p.ptr(), p.size() * sizeof(Vector3));
	}
	if (idx.size() > 0) {
		memcpy(r_indices.ptrw(), idx.ptr(), idx.size() * sizeof(int32_t));
	}
	return (int)tris;
}

/* SOFT BODY */

#define GET_SOFT_BODY(m_ret) \
	GodotPhysXSoftBody3D *soft_body = soft_body_owner.get_or_null(p_body); \
	ERR_FAIL_NULL_V(soft_body, m_ret);
#define GET_SOFT_BODY_V() \
	GodotPhysXSoftBody3D *soft_body = soft_body_owner.get_or_null(p_body); \
	ERR_FAIL_NULL(soft_body);

RID GodotPhysXServer3D::soft_body_create() {
	GodotPhysXSoftBody3D *soft_body = memnew(GodotPhysXSoftBody3D);
	RID rid = soft_body_owner.make_rid(soft_body);
	soft_body->set_self(rid);
	return rid;
}

void GodotPhysXServer3D::soft_body_update_rendering_server(RID p_body, RequiredParam<PhysicsServer3DRenderingServerHandler> rp_rendering_server_handler) {
	GET_SOFT_BODY_V();
	EXTRACT_PARAM_OR_FAIL(p_rendering_server_handler, rp_rendering_server_handler);
	soft_body->update_rendering_server(p_rendering_server_handler);
}

void GodotPhysXServer3D::soft_body_set_space(RID p_body, RID p_space) {
	GET_SOFT_BODY_V();
	soft_body->set_space(space_owner.get_or_null(p_space));
}

RID GodotPhysXServer3D::soft_body_get_space(RID p_body) const {
	GET_SOFT_BODY(RID());
	GodotPhysXSpace3D *space = soft_body->get_space();
	return space ? space->get_self() : RID();
}

void GodotPhysXServer3D::soft_body_set_mesh(RID p_body, RID p_mesh) {
	GET_SOFT_BODY_V();
	soft_body->set_mesh(p_mesh);
}

AABB GodotPhysXServer3D::soft_body_get_bounds(RID p_body) const {
	GET_SOFT_BODY(AABB());
	return soft_body->get_bounds();
}

void GodotPhysXServer3D::soft_body_set_collision_layer(RID p_body, uint32_t p_layer) {
	GET_SOFT_BODY_V();
	soft_body->set_collision_layer(p_layer);
}

uint32_t GodotPhysXServer3D::soft_body_get_collision_layer(RID p_body) const {
	GET_SOFT_BODY(0);
	return soft_body->get_collision_layer();
}

void GodotPhysXServer3D::soft_body_set_collision_mask(RID p_body, uint32_t p_mask) {
	GET_SOFT_BODY_V();
	soft_body->set_collision_mask(p_mask);
}

uint32_t GodotPhysXServer3D::soft_body_get_collision_mask(RID p_body) const {
	GET_SOFT_BODY(0);
	return soft_body->get_collision_mask();
}

void GodotPhysXServer3D::body_add_collision_exception(RID p_body, RID p_body_b) {
	GodotPhysXBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(body);
	body->add_collision_exception(p_body_b);
}

void GodotPhysXServer3D::body_remove_collision_exception(RID p_body, RID p_body_b) {
	GodotPhysXBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(body);
	body->remove_collision_exception(p_body_b);
}

void GodotPhysXServer3D::body_get_collision_exceptions(RID p_body, List<RID> *p_exceptions) {
	GodotPhysXBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(body);
	for (const RID &e : body->get_collision_exceptions()) {
		p_exceptions->push_back(e);
	}
}

void GodotPhysXServer3D::soft_body_add_collision_exception(RID p_body, RID p_body_b) {
	GET_SOFT_BODY_V();
	soft_body->add_collision_exception(p_body_b);
}

void GodotPhysXServer3D::soft_body_remove_collision_exception(RID p_body, RID p_body_b) {
	GET_SOFT_BODY_V();
	soft_body->remove_collision_exception(p_body_b);
}

void GodotPhysXServer3D::soft_body_get_collision_exceptions(RID p_body, List<RID> *p_exceptions) {
	GET_SOFT_BODY_V();
	for (const RID &e : soft_body->get_collision_exceptions()) {
		p_exceptions->push_back(e);
	}
}

void GodotPhysXServer3D::soft_body_set_state(RID p_body, PS3DE::BodyState p_state, const Variant &p_variant) {
	GET_SOFT_BODY_V();
	if (p_state == PS3DE::BODY_STATE_TRANSFORM) {
		soft_body->set_transform(p_variant);
	} else if (p_state == PS3DE::BODY_STATE_SLEEPING) {
		soft_body->set_sleeping(p_variant);
	} else if (p_state == PS3DE::BODY_STATE_CAN_SLEEP) {
		soft_body->set_sleep_allowed(p_variant);
	}
	// Linear/angular velocity have no meaning for a vertex cloud here.
}

Variant GodotPhysXServer3D::soft_body_get_state(RID p_body, PS3DE::BodyState p_state) const {
	GET_SOFT_BODY(Variant());
	switch (p_state) {
		case PS3DE::BODY_STATE_TRANSFORM: {
			// Origin at the current bounds center; basis stays identity (the sim
			// runs in world space, like every other backend's soft body).
			return Transform3D(Basis(), soft_body->get_bounds().get_center());
		}
		case PS3DE::BODY_STATE_LINEAR_VELOCITY:
		case PS3DE::BODY_STATE_ANGULAR_VELOCITY:
			return Vector3();
		case PS3DE::BODY_STATE_SLEEPING:
			return soft_body->is_sleeping();
		case PS3DE::BODY_STATE_CAN_SLEEP:
			return soft_body->is_sleep_allowed();
	}
	return Variant();
}

void GodotPhysXServer3D::soft_body_set_transform(RID p_body, const Transform3D &p_transform) {
	GET_SOFT_BODY_V();
	soft_body->set_transform(p_transform);
}

void GodotPhysXServer3D::soft_body_set_ray_pickable(RID p_body, bool p_enable) {
	GET_SOFT_BODY_V();
	soft_body->set_ray_pickable(p_enable);
}

void GodotPhysXServer3D::soft_body_set_simulation_precision(RID p_body, int p_simulation_precision) {
	GET_SOFT_BODY_V();
	soft_body->set_simulation_precision(p_simulation_precision);
}

int GodotPhysXServer3D::soft_body_get_simulation_precision(RID p_body) const {
	GET_SOFT_BODY(0);
	return soft_body->get_simulation_precision();
}

void GodotPhysXServer3D::soft_body_set_total_mass(RID p_body, real_t p_total_mass) {
	GET_SOFT_BODY_V();
	soft_body->set_total_mass(p_total_mass);
}

real_t GodotPhysXServer3D::soft_body_get_total_mass(RID p_body) const {
	GET_SOFT_BODY(0);
	return soft_body->get_total_mass();
}

void GodotPhysXServer3D::soft_body_set_linear_stiffness(RID p_body, real_t p_stiffness) {
	GET_SOFT_BODY_V();
	soft_body->set_linear_stiffness(p_stiffness);
}

real_t GodotPhysXServer3D::soft_body_get_linear_stiffness(RID p_body) const {
	GET_SOFT_BODY(0);
	return soft_body->get_linear_stiffness();
}

void GodotPhysXServer3D::soft_body_set_shrinking_factor(RID p_body, real_t p_shrinking_factor) {
	GET_SOFT_BODY_V();
	soft_body->set_shrinking_factor(p_shrinking_factor);
}

real_t GodotPhysXServer3D::soft_body_get_shrinking_factor(RID p_body) const {
	GET_SOFT_BODY(0);
	return soft_body->get_shrinking_factor();
}

void GodotPhysXServer3D::soft_body_set_pressure_coefficient(RID p_body, real_t p_pressure_coefficient) {
	GET_SOFT_BODY_V();
	soft_body->set_pressure_coefficient(p_pressure_coefficient);
}

real_t GodotPhysXServer3D::soft_body_get_pressure_coefficient(RID p_body) const {
	GET_SOFT_BODY(0);
	return soft_body->get_pressure_coefficient();
}

void GodotPhysXServer3D::soft_body_set_damping_coefficient(RID p_body, real_t p_damping_coefficient) {
	GET_SOFT_BODY_V();
	soft_body->set_damping_coefficient(p_damping_coefficient);
}

real_t GodotPhysXServer3D::soft_body_get_damping_coefficient(RID p_body) const {
	GET_SOFT_BODY(0);
	return soft_body->get_damping_coefficient();
}

void GodotPhysXServer3D::soft_body_set_drag_coefficient(RID p_body, real_t p_drag_coefficient) {
	GET_SOFT_BODY_V();
	soft_body->set_drag_coefficient(p_drag_coefficient);
}

real_t GodotPhysXServer3D::soft_body_get_drag_coefficient(RID p_body) const {
	GET_SOFT_BODY(0);
	return soft_body->get_drag_coefficient();
}

void GodotPhysXServer3D::soft_body_move_point(RID p_body, int p_point_index, const Vector3 &p_global_position) {
	GET_SOFT_BODY_V();
	soft_body->move_point(p_point_index, p_global_position);
}

Vector3 GodotPhysXServer3D::soft_body_get_point_global_position(RID p_body, int p_point_index) const {
	GET_SOFT_BODY(Vector3());
	return soft_body->get_point_global_position(p_point_index);
}

void GodotPhysXServer3D::soft_body_remove_all_pinned_points(RID p_body) {
	GET_SOFT_BODY_V();
	soft_body->unpin_all();
}

void GodotPhysXServer3D::soft_body_pin_point(RID p_body, int p_point_index, bool p_pin) {
	GET_SOFT_BODY_V();
	soft_body->pin_point(p_point_index, p_pin);
}

bool GodotPhysXServer3D::soft_body_is_point_pinned(RID p_body, int p_point_index) const {
	GET_SOFT_BODY(false);
	return soft_body->is_point_pinned(p_point_index);
}

void GodotPhysXServer3D::soft_body_apply_point_impulse(RID p_body, int p_point_index, const Vector3 &p_impulse) {
	GET_SOFT_BODY_V();
	soft_body->apply_point_impulse(p_point_index, p_impulse);
}

void GodotPhysXServer3D::soft_body_apply_point_force(RID p_body, int p_point_index, const Vector3 &p_force) {
	GET_SOFT_BODY_V();
	const double dt = soft_body->get_space() ? soft_body->get_space()->get_last_step() : 0.0;
	soft_body->apply_point_force(p_point_index, p_force, dt);
}

void GodotPhysXServer3D::soft_body_apply_central_impulse(RID p_body, const Vector3 &p_impulse) {
	GET_SOFT_BODY_V();
	soft_body->apply_central_impulse(p_impulse);
}

void GodotPhysXServer3D::soft_body_apply_central_force(RID p_body, const Vector3 &p_force) {
	GET_SOFT_BODY_V();
	const double dt = soft_body->get_space() ? soft_body->get_space()->get_last_step() : 0.0;
	soft_body->apply_central_force(p_force, dt);
}

#undef GET_SOFT_BODY
#undef GET_SOFT_BODY_V

/* MISC */

void GodotPhysXServer3D::free_rid(RID p_rid) {
	QUEUE_UNLESS_SAFE(free_rid(p_rid)) // (a node freeing its fluid, cloth or vehicle identity directly)
	if (GodotPhysXShape3D *shape = shape_owner.get_or_null(p_rid)) {
		// Whoever still uses it drops it (they kept a dangling pointer before).
		LocalVector<GodotPhysXBody3D *> bodies;
		for (const KeyValue<GodotPhysXBody3D *, int> &E : shape->get_body_owners()) {
			bodies.push_back(E.key);
		}
		for (GodotPhysXBody3D *body : bodies) {
			body->shape_freed(shape);
		}
		LocalVector<GodotPhysXArea3D *> areas;
		for (const KeyValue<GodotPhysXArea3D *, int> &E : shape->get_area_owners()) {
			areas.push_back(E.key);
		}
		for (GodotPhysXArea3D *area : areas) {
			area->shape_freed(shape);
		}
		shape_owner.free(p_rid);
		memdelete(shape);
	} else if (GodotPhysXBody3D *body = body_owner.get_or_null(p_rid)) {
		body->set_space(nullptr);
		body_owner.free(p_rid);
		memdelete(body);
	} else if (GodotPhysXJoint3D *joint = joint_owner.get_or_null(p_rid)) {
		joint->clear();
		joint_owner.free(p_rid);
		memdelete(joint);
	} else if (GodotPhysXParticleFluid3D *fluid = fluid_owner.get_or_null(p_rid)) {
		fluid->set_space(nullptr);
		fluid_owner.free(p_rid);
		memdelete(fluid);
	} else if (GodotPhysXCloth3D *cloth = cloth_owner.get_or_null(p_rid)) {
		cloth->set_space(nullptr);
		cloth_owner.free(p_rid);
		memdelete(cloth);
	} else if (GodotPhysXSoftBody3D *soft_body = soft_body_owner.get_or_null(p_rid)) {
		soft_body->set_space(nullptr);
		soft_body_owner.free(p_rid);
		memdelete(soft_body);
	} else if (GodotPhysXArea3D *area = area_owner.get_or_null(p_rid)) {
		area->set_space(nullptr);
		area_owner.free(p_rid);
		memdelete(area);
	} else if (GodotPhysXSpace3D *space = space_owner.get_or_null(p_rid)) {
		// What's still in it leaves first (as on Godot Physics), or it would keep pointing at the freed space.
		space->detach_all();
		active_spaces.erase(space);
		space_owner.free(p_rid);
		memdelete(space);
	} else {
		ERR_FAIL_MSG("PhysX: attempted to free invalid RID.");
	}
}

String GodotPhysXServer3D::get_gpu_device_name() const {
#ifdef GODOT_PHYSX_GPU
	if (px_cuda) {
		return String(px_cuda->getDeviceName());
	}
#endif
	return String();
}

void GodotPhysXServer3D::set_active(bool p_active) {
	active = p_active;
}

void GodotPhysXServer3D::init() {
	PhysicsServer3DDummy::init();
	server_thread = Thread::get_caller_id(); // the physics thread with run_on_separate_thread, else the main one

	GodotPhysXProjectSettings::read_settings();

	px_foundation = PxCreateFoundation(PX_PHYSICS_VERSION, px_allocator, px_error_callback);
	ERR_FAIL_NULL_MSG(px_foundation, "PhysX: PxCreateFoundation failed.");

	px_physics = PxCreatePhysics(PX_PHYSICS_VERSION, *px_foundation, PxTolerancesScale(), false, nullptr);
	ERR_FAIL_NULL_MSG(px_physics, "PhysX: PxCreatePhysics failed.");

#ifdef GODOT_PHYSX_GPU
	if (!GodotPhysXProjectSettings::gpu_dynamics) {
		print_verbose("PhysX: gpu_dynamics is off -> CPU simulation.");
	} else if (!GodotPhysXProjectSettings::enhanced_determinism) {
		PxCudaContextManagerDesc cuda_desc;
		px_cuda = PxCreateCudaContextManager(*px_foundation, cuda_desc, PxGetProfilerCallback());
		if (px_cuda && !px_cuda->contextIsValid()) {
			px_cuda->release();
			px_cuda = nullptr;
		}
		if (px_cuda) {
			print_line(vformat("PhysX: CUDA context ready on device '%s' -> GPU dynamics available.", px_cuda->getDeviceName()));
		} else if (px_error_callback.gpu_module_load_failed) {
#ifdef WINDOWS_ENABLED
			WARN_PRINT("PhysX: PhysXGpu_64.dll was not found next to the executable; falling back to CPU simulation. Ship it with the game (see the module README, \"Exporting a game\").");
#else
			WARN_PRINT("PhysX: libPhysXGpu_64.so was not found next to the executable; falling back to CPU simulation. Ship it with the game (see the module README, \"Exporting a game\").");
#endif
		} else {
			WARN_PRINT("PhysX: no usable CUDA device; falling back to CPU simulation.");
		}
	} else {
		print_verbose("PhysX: enhanced_determinism is set -> GPU dynamics disabled (the GPU solver is not deterministic).");
	}
#endif

	// Size the PhysX CPU task pool. The CPU solver scales with worker count, so
	// give it most of the machine (leaving a core for the main thread + render).
	// With GPU dynamics the CPU mostly waits on the GPU each step, so extra
	// workers only add coordination overhead below very large scene sizes -- keep
	// that pool small. Both cases are backed by benchmarks;
	// physics/physx_3d/simulation/cpu_worker_threads overrides (0 = auto).
	const int cpu_count = OS::get_singleton()->get_processor_count();
	uint32_t worker_threads;
	if (GodotPhysXProjectSettings::cpu_worker_threads > 0) {
		worker_threads = (uint32_t)GodotPhysXProjectSettings::cpu_worker_threads;
	} else {
		worker_threads = px_cuda
				? (uint32_t)CLAMP(cpu_count / 4, 2, 4)
				: (uint32_t)CLAMP(cpu_count - 1, 1, 16);
	}
	px_dispatcher = PxDefaultCpuDispatcherCreate(worker_threads);
	ERR_FAIL_NULL_MSG(px_dispatcher, "PhysX: PxDefaultCpuDispatcherCreate failed.");
	print_verbose(vformat("PhysX: CPU dispatcher using %d worker threads (of %d)%s.",
			worker_threads, cpu_count, px_cuda ? " [GPU path]" : ""));

	print_verbose(vformat("PhysX %d.%d.%d initialized%s.",
			PX_PHYSICS_VERSION_MAJOR, PX_PHYSICS_VERSION_MINOR, PX_PHYSICS_VERSION_BUGFIX,
			px_cuda ? " [GPU]" : ""));

	dispatch_body = body_create();
}

void GodotPhysXServer3D::step(real_t p_step) {
	if (!active) {
		return;
	}
	active_objects = 0;
	for (GodotPhysXSpace3D *space : active_spaces) {
		space->step(p_step);
		if (PxScene *scene = space->get_px_scene()) {
			PxU32 nb_active = 0;
			scene->getActiveActors(nb_active);
			active_objects += (int)nb_active;
		}
	}
}

void GodotPhysXServer3D::sync() {
	syncing = true; // the physics thread is parked until end_sync()
}

void GodotPhysXServer3D::end_sync() {
	syncing = false;
}

void GodotPhysXServer3D::flush_queries() {
	GodotPhysXSoftBody3D::build_pending();
	if (!active) {
		return;
	}
	flushing_queries = true;
	for (GodotPhysXSpace3D *space : active_spaces) {
		space->call_queries();
	}
	flushing_queries = false;
}

bool GodotPhysXServer3D::begin_background_job() {
	// Counted before the check, so finish() can't miss a job that starts as it begins.
	background_jobs.increment();
	if (finishing.is_set()) {
		background_jobs.decrement();
		return false;
	}
	return true;
}

void GodotPhysXServer3D::finish() {
	// A background job stops at its next check, but a Blast stage already running can't be interrupted.
	finishing.set();
	const uint64_t give_up = OS::get_singleton()->get_ticks_msec() + 120000;
	while (background_jobs.get() > 0 && OS::get_singleton()->get_ticks_msec() < give_up) {
		OS::get_singleton()->delay_usec(2000);
	}
	if (background_jobs.get() > 0) {
		ERR_PRINT("PhysX: a background job (a Blast fracture) was still running after 2 minutes; shutting down anyway.");
	}
	if (dispatch_body.is_valid()) {
		free_rid(dispatch_body);
		dispatch_body = RID();
	}
	GodotPhysXSpace3D::flush_material_releases(); // (bodies freed since the last step)
	if (px_cuda) {
		px_cuda->release();
		px_cuda = nullptr;
	}
	if (px_dispatcher) {
		px_dispatcher->release();
		px_dispatcher = nullptr;
	}
	if (px_physics) {
		px_physics->release();
		px_physics = nullptr;
	}
	if (px_foundation) {
		px_foundation->release();
		px_foundation = nullptr;
	}
	PhysicsServer3DDummy::finish();
}

int GodotPhysXServer3D::get_process_info(PS3DE::ProcessInfo p_info) {
	if (p_info == PS3DE::INFO_ACTIVE_OBJECTS) {
		return active_objects;
	}
	return 0;
}
