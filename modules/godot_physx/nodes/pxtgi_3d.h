/**************************************************************************/
/*  pxtgi_3d.h                                                            */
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

#include "physx_gi_effect.h"

#include "core/templates/hash_map.h"
#include "core/templates/hash_set.h"
#include "core/templates/local_vector.h"
#include "core/variant/typed_array.h"
#include "scene/3d/node_3d.h"
#include "scene/resources/3d/shape_3d.h"
#include "scene/resources/environment.h"
#include "scene/resources/immediate_mesh.h"

// PXTGI (experimental): the module's own per-pixel global illumination, traced on screen and then against the physics
// shapes, delivered through Forward+'s stock GI path. With SDFGI enabled, every surface shader reads Godot's per-pixel
// GI buffer and multiplies it by its albedo. PhysXGIEffect writes that buffer before the opaque pass; while a visible
// PXTGI3D is in the tree, Godot's own GI step (which would overwrite it) runs a do-nothing shader with the same binding
// layout instead, and SDFGI is kept to its cheapest settings (it is only the switch that makes surfaces read the
// buffer). Hidden or gone, Godot's pipelines and the environment's own SDFGI settings are restored.
class CollisionShape3D;
class MeshInstance3D;

class PXTGI3D : public Node3D {
	GDCLASS(PXTGI3D, Node3D);

	static int users;
	// Where every node's primitives and geometry versions come from: the GPU side has one set of buffers and uploads
	// only when the version it's handed differs from the last, so two nodes (two editor tabs, one leaving the world)
	// counting each from 0 could hand it the same number for different data, and keep the other scene's buffers.
	static uint64_t versions;

	float intensity = 1.0f;
	float max_distance = 8.0f;
	float world_ray_distance = 30.0f;
	int debug = 0;
	int debug_view = 0;
	Vector2 debug_point = Vector2(0.5f, 0.5f);
	// The debug views' overlay (an internal child, drawn over everything): the last few frames' rays, or the cells.
	MeshInstance3D *debug_mesh = nullptr; // in the editor
	Ref<ImmediateMesh> debug_lines;
	RID debug_canvas_item; // in a running game: drawn on the viewport's canvas, away from exposure and glow
	LocalVector<PhysXGIEffect::DebugRay> debug_ray_history;
	uint64_t debug_serial = 0;
	uint32_t history_serial = 0;
	bool cache_reset = false;
	bool multi_bounce = true;
	int rays_per_texel = 4;
	float light_update_speed = 1.0f;
	int emissive_candidates = 6;
	int reflection_mode = 2;
	float reflection_cutoff = 0.5f;
	float reflection_distance = 60.0f;
	ObjectID attached_world;

	// The collision shapes found in the scene (rescanned now and then), each with its body's albedo and emission;
	// and emissive meshes outside any body, which stand in as their bounding box (mesh_proxy).
	struct ShapeEntry {
		ObjectID shape_node;
		Color albedo;
		Color emission;
		// Where on the shape the glow is (in its own frame): its mesh's glowing surface's box, a little grown. A hit
		// outside it doesn't glow (a pot's thin light strip lights only its band, not the pot). Unset: all of it.
		bool glow_region_set = false;
		AABB glow_region;
		float glow_strength = 1.0f; // how much of that (or of the shape) glows: a hit there gives off this much of the glow
		bool mesh_proxy = false;
		int glow_part = -1; // a mesh proxy for one part of its mesh's glow (its box in local_bounds); -1: the whole mesh
		bool fixed = false; // a static body's shape (not animatable): a reflection probe's capture of it stays true
		ObjectID shape_resource; // a collision shape's Shape3D when found: another one means finding the shapes again
		// Hulls and meshes: their type (4, 5), where their geometry starts in the geometry buffer, their local bounds.
		int geometry_type = 0;
		uint64_t geometry_key = 0; // its block in geometry_blocks
		int geometry_a = 0;
		int geometry_b = 0;
		AABB local_bounds;
		// Where the shape sits on its body and what it is (type, extents), read from its node when last checked: the
		// shapes of a body PhysX moved are placed from the body's own pose, without the scene tree.
		bool posed = false;
		Transform3D in_body;
		float type = 0.0f;
		Vector3 extents;
		int traced = -1; // a skinned mesh traced as its triangles (its index in traced_meshes), not a collision shape
	};
	// A skinned mesh that asked to be traced (a "pxtgi_traced" true in its metadata: a character seen in a mirror): its
	// coarsest LOD with enough triangles, skinned every frame on the CPU into world space, its tree built once at rest
	// and refit to the pose. Each triangle carries its color (its surface's albedo, by its texture where the material has
	// one), so a mirror shows the character's own shape and colors.
	struct TracedMesh {
		ObjectID mesh;
		ObjectID mesh_resource;
		LocalVector<Vector3> rest; // the vertices the triangles use, in the mesh's space
		LocalVector<int> bones; // influences per vertex, as many as weights: skin bind indices
		LocalVector<float> weights;
		int influences = 4;
		LocalVector<int> corners; // three per triangle, in the tree's leaf order: indices into rest
		Vector<float> nodes; // the tree (8 floats a node), refit every frame
		Vector<float> triangles; // 12 floats a triangle: three corners, each w its color channel plus 1 (0: none)
		AABB bounds; // world space, this frame's
		int at = 0; // where its tree starts in dynamic_geometry (floats)
		int budget = 0; // the triangles it was built for
	};
	LocalVector<TracedMesh> traced_meshes;
	HashMap<ObjectID, TracedMesh> traced_built; // by mesh instance: kept across rescans (building one reads the mesh)
	HashSet<ObjectID> traced_nodes; // the meshes traced since the last rescan: their flag changing means finding them again
	Vector<float> dynamic_geometry; // the traced meshes' trees and triangles, after the static geometry
	uint64_t dynamic_version = 0;
	bool _build_traced(MeshInstance3D *p_mesh, TracedMesh &r_traced);
	bool _skin_traced(TracedMesh &r_traced, float *r_nodes, float *r_triangles);
	// Hull planes, or a mesh's tree and triangles, built once per shape resource.
	struct GeometryBlock {
		int type = 0;
		Vector<float> planes; // hull: normal, offset
		Vector<float> nodes; // mesh: its tree (8 floats a node; indices relative to the mesh)
		Vector<float> triangles; // mesh: 12 floats a triangle (three corners, padded)
		AABB bounds;
		bool cut = false; // mesh: its body's glass is left out
	};
	HashMap<uint64_t, GeometryBlock> geometry_blocks; // by its shape's instance id, or that and the glass left out
	Vector<float> geometry;
	uint64_t geometry_version = 0;
	HashMap<uint64_t, Vector2i> geometry_placed; // where each block is in geometry: ShapeEntry's geometry_a, geometry_b
	LocalVector<uint64_t> glass_wholes; // the blocks, whole, of the meshes with glass

	const GeometryBlock *_geometry_for(const CollisionShape3D *p_node, uint64_t &r_key, bool p_whole = false);
	LocalVector<ShapeEntry> shapes;
	LocalVector<ObjectID> suns; // every DirectionalLight3D: the brightest one drawn on surfaces is the sun, chosen each frame
	Ref<Environment> environment; // the one whose SDFGI is the switch, given its own settings back on leaving
	uint32_t last_hash = 0; // what was published last: a change means the GI has to converge again
	// What gives off light (which lights and emitters, how bright; not where, as moving lamps change it every frame):
	// a change lets the radiance cache follow quickly for a while.
	uint32_t last_sources_hash = 0;
	int fresh_frames = 0;
	LocalVector<ObjectID> omnis;
	LocalVector<ObjectID> spots;
	LocalVector<ObjectID> probes; // ReflectionProbes: where they override the GI, it isn't traced
	uint32_t shape_signature = 0; // the shapes found by the last rescan: a change means rebuilding the tree

	// The nodes the GI keeps track of (lights, reflection probes, the collision shapes of bodies, meshes outside any
	// body): found by one walk of the scene when PXTGI starts, then kept up to date from the scene tree's node_added and
	// node_removed, so finding the shapes again never walks the whole scene.
	HashSet<ObjectID> tracked;
	ObjectID tracked_root; // the node they were found under (the edited scene in the editor); none: walk again
	bool tracked_changed = true; // a tracked node came or went (or a look or shape changed): find the shapes again
	int frames_since_rescan = 0;
	// Each tracked shape's and mesh's look (albedo, emission), worked out once and then a slice of them each frame
	// (all in about a second), so a changed material reaches the GI without a pause.
	HashMap<ObjectID, Pair<Color, Color>> looks;
	HashMap<ObjectID, uint32_t> glass_of; // a triangle mesh shape's body's see-through surfaces (glass_signature)
	LocalVector<ObjectID> look_order;
	uint32_t look_cursor = 0;
	HashMap<ObjectID, int> entry_of; // a shape node's index in shapes
	uint32_t verify_cursor = 0;

	void _track_all(Node *p_root);
	void _node_added(Node *p_node);
	void _node_removed(Node *p_node);
	Node *_scan_root() const;
	Pair<Color, Color> _look_of(Node *p_node) const;
	void _restyle_slice(LocalVector<int> &r_changed);

	// Each shape's GPU record and world bounds (in shape order), kept between frames: only what moved is rewritten,
	// and the tree is refit rather than rebuilt.
	LocalVector<float> entry_floats;
	LocalVector<AABB> entry_bounds;
	LocalVector<uint8_t> entry_valid;
	HashMap<ObjectID, LocalVector<int>> body_entries; // a physics body's shapes, by its node
	// The poses of the PhysX bodies awake in the physics steps since the last frame, by their nodes: read during
	// physics process, where the space may be read even with physics on its own thread. Without PhysX: the bodies whose
	// node moved since the last frame.
	HashMap<ObjectID, Transform3D> moved_poses;
	HashMap<ObjectID, Transform3D> body_poses; // without PhysX: each body's pose last frame, to find those that moved
	LocalVector<int> proxy_entries; // emissive meshes outside any body: checked every frame
	// Whether the shapes include triangle meshes (found at the last rescan), and whether the tree was last built for
	// them: leaves of one shape, the meshes walked in the same loop as the shapes (Snapshot::mesh_walk).
	bool mesh_shapes = false;
	bool tree_mesh_walk = false;
	LocalVector<int> emissive_entries; // shapes that give off light: sampled directly
	struct Emissive {
		int entry = 0; // its shape
		ObjectID mesh; // unset: the shape's own box
		int surface = -1;
		AABB bounds; // in the mesh's space
		Vector3 facing; // its area-weighted mean normal there (its length: how much of it faces that way)
		float strength = 1.0f; // how much of the box's surface glows
	};
	LocalVector<Emissive> emissives; // found at the last rescan
	HashSet<int> chosen_emissives; // those sampled directly last frame (indices in emissives): a head start this one
	void _find_emissives();
	MeshInstance3D *_emissive_mesh(int p_index, int &r_surface) const;
	bool _emissive_frame(const Emissive &p_emissive, Transform3D &r_to_world, AABB &r_local) const;
	Vector3 _emissive_facing(const Emissive &p_emissive) const;
	LocalVector<float> ordered_floats; // the records in the tree's leaf order
	LocalVector<float> tree_nodes;
	LocalVector<int> leaf_order; // leaf slot -> shape
	LocalVector<int> entry_slot; // shape -> leaf slot (-1: not in the tree)
	Vector<float> published_primitives;
	Vector<float> published_nodes;
	int published_count = 0;
	uint64_t primitives_version = 0;
	int moves_since_build = 0;

	void _rescan();
	bool _shape_frame(int p_index, Transform3D &r_to_world, float &r_type, Vector3 &r_extents) const;
	void _pack_entry(int p_index, const Transform3D &p_to_world, float p_type, const Vector3 &p_extents, float *r_out, AABB &r_bounds) const;
	bool _write_entry(int p_index, float *r_out, AABB &r_bounds) const;
	bool _refresh_entry(int p_index, float *r_out, AABB &r_bounds);
	bool _entry_frame(int p_index, Transform3D &r_to_world, AABB &r_local) const;
	bool _shape_present(int p_index) const;
	void _update_primitives(PhysXGIEffect::Snapshot &r_snapshot);

	static void _install();
	static void _uninstall();

public:
	static void free_shared();

private:
	bool active = false; // in the world and visible: delivering the GI
	void _activate();
	void _deactivate();
	void _attach();
	void _detach();
	void _publish();
	void _draw_debug();
	void _clear_debug();

protected:
	void _notification(int p_what);
	static void _bind_methods();

public:
	PackedStringArray get_configuration_warnings() const override;

	void set_intensity(float p_value) { intensity = MAX(p_value, 0.0f); }
	float get_intensity() const { return intensity; }
	void set_max_distance(float p_value) { max_distance = MAX(p_value, 0.1f); }
	float get_max_distance() const { return max_distance; }
	void set_world_ray_distance(float p_value) { world_ray_distance = MAX(p_value, 0.1f); }
	float get_world_ray_distance() const { return world_ray_distance; }
	void set_rays_per_texel(int p_value) { rays_per_texel = CLAMP(p_value, 1, 4); }
	int get_rays_per_texel() const { return rays_per_texel; }
	void set_light_update_speed(float p_value) { light_update_speed = CLAMP(p_value, 0.5f, 4.0f); }
	float get_light_update_speed() const { return light_update_speed; }
	void set_emissive_candidates(int p_value) { emissive_candidates = CLAMP(p_value, 1, 16); }
	int get_emissive_candidates() const { return emissive_candidates; }
	void set_multi_bounce(bool p_value) { multi_bounce = p_value; }
	bool get_multi_bounce() const { return multi_bounce; }
	void set_reflection_mode(int p_value) {
		reflection_mode = CLAMP(p_value, 0, 3);
		update_configuration_warnings();
	}
	int get_reflection_mode() const { return reflection_mode; }
	void set_reflection_roughness_cutoff(float p_value) { reflection_cutoff = CLAMP(p_value, 0.0f, 1.0f); }
	float get_reflection_roughness_cutoff() const { return reflection_cutoff; }
	void set_reflection_distance(float p_value) { reflection_distance = MAX(p_value, 0.1f); }
	float get_reflection_distance() const { return reflection_distance; }
	void set_debug(int p_value) { debug = p_value; }
	int get_debug() const { return debug; }
	void set_debug_view(int p_value);
	int get_debug_view() const { return debug_view; }
	void set_debug_point(const Vector2 &p_point) { debug_point = p_point.clamp(Vector2(), Vector2(1, 1)); }
	Vector2 get_debug_point() const { return debug_point; }
	TypedArray<Dictionary> get_debug_rays() const;
	void reset_history(bool p_cache = false);
	Dictionary get_debug_stats() const;
};
