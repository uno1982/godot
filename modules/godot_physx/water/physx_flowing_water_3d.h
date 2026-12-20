/**************************************************************************/
/*  physx_flowing_water_3d.h                                              */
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

#include "physx_water_body_3d.h"
#include "shallow_water_solver.h"
#include "water_solver.h"

#include "core/templates/hash_map.h"
#include "core/templates/local_vector.h"

class HeightMapShape3D;
class ImageTexture;
class MeshInstance3D;
class ShaderMaterial;
class Texture2DRD;

// Water that flows over terrain which may change while it runs: a square grid of cells, each with the ground's height
// and a depth of water over it, stepped on the GPU every physics tick (shallow_water.glsl: the shallow water equations
// with a staggered grid, after Chentanez and Mueller 2010). The ground comes from a HeightMapShape3D (re-read whenever
// the shape changes, so digging into it is just editing its map_data) or from set_terrain_heights(). Water comes from
// the starting fill up to water_level, from sources and drains, and from the grid's edges. One surface per column: no
// water under overhangs or in caves.
class PhysXFlowingWater3D : public PhysXWaterBody3D {
	GDCLASS(PhysXFlowingWater3D, PhysXWaterBody3D);

public:
	enum EdgeMode {
		EDGE_MODE_WALL,
		EDGE_MODE_WATER_LEVEL,
		EDGE_MODE_OPEN,
	};

protected:
	virtual MeshInstance3D *_get_surface_mesh() const override { return mesh_instance; }
	static void _bind_methods();
	void _notification(int p_what);

private:
	ShallowWaterSolver solver;

	int grid_resolution = 256;
	float cell_size = 0.5f;
	NodePath terrain;
	uint32_t terrain_collision_mask = 1;
	float water_level = 0.0f;
	bool fill_on_start = true;
	EdgeMode edge_mode = EDGE_MODE_WALL;
	float friction = 0.01f;
	float damping = 0.02f;
	float wet_ground_dry_time = 12.0f;
	float foam_amount = 0.3f;
	float foam_lifetime = 4.0f;
	double water_time = 0.0; // the material's clock (water_time): not TIME, which keeps the editor redrawing
	int substeps = 4;
	bool cpu_readback = true;
	Ref<ShaderMaterial> water_material;
	Ref<ShaderMaterial> default_material; // used while water_material is unset
	Ref<ShaderMaterial> active_material; // water_material, else default_material

	// The grid: its center (world x, z) and the ground at each cell's center (row-major by z then x).
	Vector2 grid_center;
	PackedFloat32Array bed;
	bool bed_from_script = false;
	PackedFloat32Array start_depth;
	PackedFloat32Array start_velocity; // x, z per cell, from baked_state (empty: still)
	Ref<Image> baked_state;
	bool editor_simulating = false;
	ObjectID terrain_shape;
	bool built = false;
	bool bed_dirty = false;
	// Built on the first physics step instead of on entering the world: the ground comes from collision, and the
	// scene's static bodies after this node aren't in the physics space yet.
	bool build_pending = false;
	float pending_fill = -1e30f;

	struct Source {
		Vector2 cell; // center, in cells
		float radius = 0.0f; // cells
		float rate = 0.0f; // m3/s (negative drains)
		int cells = 0; // cells it covers
		bool once = false; // add_water(): this tick only
	};
	HashMap<int, Source> sources;
	int next_source = 1;
	mutable int ground_hits = -1; // cells whose ray found static ground in the last collision sampling (-1: not sampled)
	LocalVector<ObjectID> source_nodes; // PhysXWaterSource3D nodes feeding this water, read every step
	LocalVector<Source> one_shots;

	// The last readback, decoded when a query wants it.
	mutable Vector<float> depth_cache;
	mutable Vector<Vector2> velocity_cache;
	mutable uint64_t cache_serial = 0;

	MeshInstance3D *mesh_instance = nullptr;
	Ref<Texture2DRD> state_texture;
	Ref<Texture2DRD> wet_texture;
	Ref<Texture2DRD> foam_texture;
	Ref<ImageTexture> preview_texture;
	bool texture_bound = false;

	// Wind waves: the FFT ocean's wind spectrum (PhysXWaterSurface3D's) on a tile of wind_tile_size repeated over the
	// water; the material tilts its light by their slopes.
	WaterSolver wind_solver;
	float wind_speed = 6.0f;
	Vector2 wind_direction = Vector2(1, 0.4);
	float wind_fetch = 100000.0f; // m of water the wind has blown over
	float wind_tile_size = 16.0f;
	Ref<Texture2DRD> wind_texture;
	bool wind_bound = false;
	int wind_editor_steps = 0; // in the editor the waves are drawn still: stepped only until they exist
	void _build_wind();
	void _step_wind(double p_delta);
	void _bind_wind();

	// Ripples from bodies in the water (submit_sphere()): a finer window of cells around the camera, carried by the
	// current (flowing_ripple.glsl); the material tilts its light by their slopes.
	bool body_ripples = true;
	float body_ripple_window = 48.0f; // m across
	float body_ripple_cell_size = 0.1f;
	float body_ripple_amplitude = 0.7f; // the lake demo's tuned values (lake.tscn)
	float body_ripple_damping = 1.2f;
	bool body_ripple_dispersion = true;
	struct RippleBody {
		Vector4 sphere; // world x, z, radius, strength
		Vector2 half_axis; // world xz: from its center to near its end (a long body), or zero (a round one)
	};
	HashMap<int, RippleBody> ripple_bodies; // by owner
	LocalVector<WakeHull> wake_hulls; // submitted since the last step
	Vector2i ripple_window_cell; // the window's cell (0, 0), in ripple cells from the world origin
	bool ripple_window_placed = false;
	Ref<Texture2DRD> ripple_texture;
	int _ripple_cells() const;
	void _step_ripples(double p_delta);
	// Where the windows (ripples, caustics) are centered: ahead of the camera, or the grid's center without one.
	Vector2 _window_center(float p_size) const;

	// Caustics (flowing_caustics_map.glsl): the light the surface gathers onto what's under it, a light-space map over a
	// window around the camera, as PhysXWaterSurface3D's. Receivers' ShaderMaterials are kept up to date with it.
	bool caustics_enabled = false; // off by default, as on PhysXWaterSurface3D: a draw pass every tick
	Vector3 caustics_sun_direction = Vector3(-0.35f, -1.0f, -0.25f);
	float caustics_reference_depth = 2.5f;
	float caustics_window = 48.0f; // m across
	Ref<Texture2DRD> caustics_texture;
	Vector<Ref<ShaderMaterial>> caustics_receivers;
	void _build_caustics();
	void _render_caustics();

	HeightMapShape3D *_terrain_shape() const;
	void _on_terrain_changed();
	void _sample_terrain();
	bool _terrain_from_collision() const;
	void _sample_collision(float *r_bed) const;
	void _fill_start_depth();
	void _update_bounds();
	static constexpr real_t TERRAIN_RAY_REACH = 1000.0; // how far above and below the node the ground is looked for
	void _rebuild();
	void _build_solver();
	void _apply_material();
	void _bind_textures();
	void _update_material();
	void _update_preview();
	void _physics_step(double p_delta);
	Source _make_source(const Vector3 &p_position, float p_radius, float p_rate, bool p_once) const;
	void _refresh_cache() const;
	bool _cell_at(const Vector3 &p_world, int &r_x0, int &r_z0, float &r_fx, float &r_fz) const;
	float _bilinear(const float *p_grid, const Vector3 &p_world) const;

public:
	void set_grid_resolution(int p_resolution);
	int get_grid_resolution() const { return grid_resolution; }
	void set_cell_size(float p_size);
	float get_cell_size() const { return cell_size; }
	void set_terrain(const NodePath &p_path);
	NodePath get_terrain() const { return terrain; }
	void set_terrain_collision_mask(uint32_t p_mask);
	uint32_t get_terrain_collision_mask() const { return terrain_collision_mask; }
	void set_water_level(float p_level);
	float get_water_level() const { return water_level; }
	void set_fill_on_start(bool p_fill);
	bool get_fill_on_start() const { return fill_on_start; }
	void set_edge_mode(EdgeMode p_mode) { edge_mode = p_mode; }
	EdgeMode get_edge_mode() const { return edge_mode; }
	void set_friction(float p_friction) { friction = MAX(p_friction, 0.0f); }
	float get_friction() const { return friction; }
	void set_damping(float p_damping) { damping = MAX(p_damping, 0.0f); }
	float get_damping() const { return damping; }
	// Ground the water has left stays wet (drawn darker by the material) and dries over this many seconds.
	void set_wet_ground_dry_time(float p_seconds) { wet_ground_dry_time = MAX(p_seconds, 0.01f); }
	float get_wet_ground_dry_time() const { return wet_ground_dry_time; }
	// Foam forms where the water churns (shear, currents meeting, rapids), at this rate, and is carried along by the
	// water, fading over foam_lifetime seconds.
	void set_foam_amount(float p_amount) { foam_amount = MAX(p_amount, 0.0f); }
	float get_foam_amount() const { return foam_amount; }
	void set_foam_lifetime(float p_seconds) { foam_lifetime = MAX(p_seconds, 0.01f); }
	float get_foam_lifetime() const { return foam_lifetime; }
	void set_wind_speed(float p_speed);
	float get_wind_speed() const { return wind_speed; }
	void set_wind_direction(const Vector2 &p_direction);
	Vector2 get_wind_direction() const { return wind_direction; }
	void set_wind_fetch(float p_fetch);
	float get_wind_fetch() const { return wind_fetch; }
	void set_wind_tile_size(float p_size);
	float get_wind_tile_size() const { return wind_tile_size; }
	// The water starts from this instead of water_level: a capture_state() image (r depth, g and b velocity along X
	// and Z per cell), as the editor's Bake button saves it.
	void set_baked_state(const Ref<Image> &p_state);
	Ref<Image> get_baked_state() const { return baked_state; }
	// The water now (the last readback, a frame or two old), as baked_state takes it; null before it simulates.
	Ref<Image> capture_state() const;
	// In the editor: run the water (sources, terrain) as it would in the game, to see it settle and bake it.
	void set_editor_simulating(bool p_simulating);
	bool is_editor_simulating() const { return editor_simulating; }

	// Bodies in the water (PhysXBuoyancy3D) make ripples on it, carried along by the current, in a window
	// body_ripple_window meters across around the camera, body_ripple_cell_size apart.
	void set_body_ripples(bool p_enabled);
	bool get_body_ripples() const { return body_ripples; }
	void set_body_ripple_window(float p_size);
	float get_body_ripple_window() const { return body_ripple_window; }
	void set_body_ripple_cell_size(float p_size);
	float get_body_ripple_cell_size() const { return body_ripple_cell_size; }
	// How deep the dimple under a body is, times its radius; the ripples spread from it as the body moves.
	void set_body_ripple_amplitude(float p_amplitude) { body_ripple_amplitude = MAX(p_amplitude, 0.0f); }
	float get_body_ripple_amplitude() const { return body_ripple_amplitude; }
	// How fast the ripples die out (per second).
	void set_body_ripple_damping(float p_damping) { body_ripple_damping = MAX(p_damping, 0.0f); }
	float get_body_ripple_damping() const { return body_ripple_damping; }
	// Each wave length at its own speed, as on real water (long ones faster), so a boat leaves a V behind it at any
	// speed. Off: all at the speed of the longest.
	void set_body_ripple_dispersion(bool p_enabled) { body_ripple_dispersion = p_enabled; }
	bool get_body_ripple_dispersion() const { return body_ripple_dispersion; }
	// A boat's wake (PhysXWaterWake3D) is made in the ripples, so it follows the current, the depth and the banks.
	bool makes_wakes() const override { return body_ripples; }
	void submit_wake(const WakeHull &p_hull) override;
	// Caustics: see PhysXWaterSurface3D's. Receivers sample get_caustics_texture() (R the light, G whether their sunlight
	// came through water, B the surface's height above get_caustics_origin()) at their world position projected onto
	// the light-space basis.
	void set_caustics_enabled(bool p_enabled);
	bool get_caustics_enabled() const { return caustics_enabled; }
	void set_caustics_sun_direction(const Vector3 &p_direction) { caustics_sun_direction = p_direction; }
	Vector3 get_caustics_sun_direction() const { return caustics_sun_direction; }
	void set_caustics_reference_depth(float p_depth) { caustics_reference_depth = CLAMP(p_depth, 0.05f, 20.0f); }
	float get_caustics_reference_depth() const { return caustics_reference_depth; }
	void set_caustics_window(float p_size);
	float get_caustics_window() const { return caustics_window; }
	Ref<Texture2D> get_caustics_texture() const;
	Vector3 get_caustics_light_right() const { return solver.get_caustics_light_right(); }
	Vector3 get_caustics_light_up() const { return solver.get_caustics_light_up(); }
	Vector3 get_caustics_origin() const { return solver.get_caustics_origin(); }
	float get_caustics_half_extent() const { return solver.get_caustics_half_extent(); }
	// A material kept up to date with the caustics every tick (caustics_tex, caustics_origin, caustics_light_right,
	// caustics_light_up, caustics_sun_direction, caustics_half_extent): the window follows the camera.
	void add_caustics_receiver(const Ref<ShaderMaterial> &p_material);
	void remove_caustics_receiver(const Ref<ShaderMaterial> &p_material);

	void submit_sphere(int p_owner, Vector3 p_world_pos, float p_radius, float p_strength = 1.0f) override;
	void clear_sphere(int p_owner) override;
	void submit_long_body(int p_owner, const Vector3 &p_world_pos, const Vector2 &p_half_axis, float p_half_width, float p_radius, float p_strength) override;

	PackedStringArray get_configuration_warnings() const override;
	void set_cpu_readback(bool p_enabled) { cpu_readback = p_enabled; }
	bool get_cpu_readback() const { return cpu_readback; }
	void set_substeps(int p_substeps) { substeps = CLAMP(p_substeps, 1, 32); }
	int get_substeps() const { return substeps; }
	void set_water_material(const Ref<ShaderMaterial> &p_material);
	Ref<ShaderMaterial> get_water_material() const { return water_material; }

	// The ground under every cell, world heights, grid_resolution squared (row-major by z then x); replaces terrain
	// until terrain is set again. Each cell keeps its water.
	void set_terrain_heights(const PackedFloat32Array &p_heights);
	PackedFloat32Array get_terrain_heights() const { return bed; }
	// Reads the terrain shape again (it's re-read by itself when the shape emits changed).
	void refresh_terrain();

	// The group every PhysXFlowingWater3D in the tree is in (a function: a static StringName is made before the
	// string table is).
	static StringName group_name() { return SNAME("_physx_flowing_water"); }
	// PhysXWaterSource3D registers itself here.
	void attach_source_node(Node3D *p_source);
	void detach_source_node(Node3D *p_source);
	int add_source(const Vector3 &p_position, float p_radius, float p_rate);
	void set_source_rate(int p_id, float p_rate);
	void remove_source(int p_id);
	void add_water(const Vector3 &p_position, float p_radius, float p_depth);
	// Raises the water everywhere to at least p_level (cells already higher keep theirs).
	void fill(float p_level);

	// -INF over dry ground (no water to float on).
	float sample_height(Vector3 p_world_pos) const override;
	float sample_depth(const Vector3 &p_world_position) const;
	Vector3 sample_velocity(Vector3 p_world_pos) const override;
	bool is_wet(Vector3 p_world_pos) const override;
	float get_total_volume() const;
	static constexpr float WET_DEPTH = 0.01f; // m: shallower is dry ground (is_wet(), sample_height())
	bool covers(Vector3 p_world_pos) const override;
	Vector2 get_grid_center() const { return grid_center; }
	float get_grid_size() const { return grid_resolution * cell_size; }
	bool is_simulating() const { return solver.is_available() && built; }
	// The water on the GPU, for other materials (a terrain tinting itself under the water): r surface height, g depth,
	// b and a velocity. Null until the water simulates; then the same texture for the node's life.
	Ref<Texture2D> get_state_texture() const;

	PhysXFlowingWater3D();
	~PhysXFlowingWater3D();
};

VARIANT_ENUM_CAST(PhysXFlowingWater3D::EdgeMode);
