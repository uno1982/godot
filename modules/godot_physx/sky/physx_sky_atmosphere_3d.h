/**************************************************************************/
/*  physx_sky_atmosphere_3d.h                                             */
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

#include "scene/3d/node_3d.h"
#include "scene/resources/material.h"
#include "scene/resources/shader.h"
#include "scene/resources/sky.h"
#include "scene/resources/texture_rd.h"

#include <atomic>

class PhysXAerialPerspectiveEffect;
class PhysXCloudSceneEffect;
class PhysXCloudShadowEffect;

class DirectionalLight3D;
class Light3D;
class WorldEnvironment;
class Camera3D;
class Viewport;

// A physically based sky and atmosphere (the method of Hillaire 2020, as in Unreal's SkyAtmosphere): small lookup
// tables -- the atmosphere's transmittance, its multiple scattering, and the whole sky seen from the camera -- are
// computed on the GPU, and the sky is drawn by a sky shader that samples them. It follows its sun (a
// DirectionalLight3D): sunsets, twilight and night come from the sun's direction, and the sun light's color can be
// driven by the atmosphere it shines through. The sky goes into a WorldEnvironment's environment, so Godot's ambient
// light and reflections come from it too. Distances are in kilometers, scattering coefficients per kilometer; the
// node's height is sea level (the ground of the planet).
class PhysXSkyAtmosphere3D : public Node3D {
	GDCLASS(PhysXSkyAtmosphere3D, Node3D);

public:
	// The GPU side, shared with the render thread (which outlives a frame of the node).
	struct GPU;

	enum CloudType {
		CLOUD_TYPE_CUSTOM,
		CLOUD_TYPE_CUMULUS,
		CLOUD_TYPE_STRATOCUMULUS,
		CLOUD_TYPE_STRATUS,
		CLOUD_TYPE_ALTOCUMULUS,
		CLOUD_TYPE_ALTOSTRATUS,
		CLOUD_TYPE_CUMULONIMBUS,
		CLOUD_TYPE_MAX,
	};

	// The cheap layer high above everything else.
	enum CirrusType {
		CIRRUS_TYPE_CIRRUS, // thin streaks along the wind
		CIRRUS_TYPE_CIRROCUMULUS, // small puffs in rows (a mackerel sky)
		CIRRUS_TYPE_CIRROSTRATUS, // a thin veil, with a halo around the sun and the moon
	};

private:
	NodePath sun_path;
	NodePath environment_path;
	bool drive_sun_color = true;
	float sun_energy = -1.0f; // < 0: the sun light's own energy

	float planet_radius = 6360.0f; // km
	float atmosphere_height = 60.0f; // km
	Color rayleigh_color = Color(0.175287f, 0.409607f, 1.0f); // times rayleigh_scale: Earth's
	float rayleigh_scale = 0.0331f; // 1/km
	float rayleigh_scale_height = 8.0f; // km
	Color mie_color = Color(1, 1, 1);
	float mie_scale = 0.003996f; // 1/km
	Color mie_absorption_color = Color(1, 1, 1);
	float mie_absorption_scale = 0.000444f; // 1/km
	float mie_anisotropy = 0.8f;
	float mie_scale_height = 1.2f; // km
	Color ozone_color = Color(0.345561f, 1.0f, 0.045189f); // times ozone_scale: Earth's
	float ozone_scale = 0.001881f; // 1/km
	Color ground_albedo = Color(0.4f, 0.4f, 0.4f);
	float multi_scattering = 1.0f;
	// The air between the viewer and what it sees (Unreal's aerial perspective): geometry and the clouds sink into it.
	float aerial_perspective_distance_scale = 1.0f; // 0: none
	float aerial_perspective_start_depth = 0.1f; // km

	float sky_intensity = 4.0f; // physically the sky is a few % of the sunlit ground; this reads as Godot's default look
	float sun_disk_size = 0.545f; // degrees, apparent diameter
	float sun_disk_intensity = 1.0f;
	// The halo around the sun, painted into the sky as Godot's procedural sky paints one (sun_angle_max, sun_curve).
	float sun_halo_size = 20.0f; // degrees from the sun's center
	float sun_halo_intensity = 1.0f;
	float sun_halo_curve = 0.15f;

	// Time of day: where the sun (and moon) stand, from the date, the hour and the latitude.
	bool drive_sun_direction = false;
	float time_of_day = 12.0f; // hours
	float day_length = 0.0f; // real minutes per day while running; 0: the clock stands still
	float latitude = 45.0f; // degrees
	int day_of_year = 172; // 1..365 (172: the June solstice)
	float north_heading = 0.0f; // degrees: north is -Z turned this much around +Y

	// Night.
	NodePath moon_path;
	float moon_phase = 0.5f; // 0 new, 0.5 full
	float moon_energy = 0.08f;
	Color moon_tint = Color(0.7f, 0.8f, 1.0f); // moonlight looks bluish to dark-adapted eyes
	float moon_disk_size = 0.52f; // degrees
	float moon_disk_intensity = 1.0f;
	float moon_glow = 1.0f;
	Ref<Texture2D> moon_texture; // optional: the moon's face (equirectangular, longitude 0 facing the viewer)
	float star_intensity = 1.0f;
	Color night_sky_color = Color(0.0008f, 0.0012f, 0.003f);

	// The cheap cloud layer (in the sky shader).
	bool clouds_enabled = false;
	float cloud_coverage = 0.45f;
	float cloud_altitude = 2.0f; // km
	float cloud_scale = 6.0f; // km
	float cloud_opacity = 1.0f;
	Vector2 wind = Vector2(10, 4); // m/s, over x and z
	float cloud_fade_distance = 40.0f; // km
	Color cloud_color = Color(1, 1, 1);
	Vector2 cloud_offset; // km drifted so far

	// Volumetric clouds (ray marched each frame, composited by the sky shader).
	bool volumetric_clouds = false;
	float cloud_thickness = 2.5f; // km
	float cloud_density = 1.0f;
	float volumetric_resolution = 0.5f; // of the view, each way
	Ref<Texture2DRD> clouds_texture;
	Projection last_cloud_vp;
	Size2i last_cloud_size;
	uint32_t cloud_frame = 0;
	bool cloud_shadows = false;
	CloudType cloud_type = CLOUD_TYPE_CUSTOM;
	float cloud_bottom_softness = 0.08f; // fraction of the layer the clouds rise over from the bottom
	float cloud_top_roundness = 0.55f; // where (fraction) they start narrowing toward the top
	float cloud_anvil = 0.0f;
	float cloud_erosion = 0.35f;
	float cloud_stretch = 1.0f;
	float cloud_bottom_density = 0.0f;
	float cloud_multiple_scattering = 0.25f; // light scattered more than once inside the clouds (octaves)
	float cloud_shape_scale = 1.0f;
	CirrusType cirrus_type = CIRRUS_TYPE_CIRRUS;
	float cirrus_coverage = 0.0f;
	float cirrus_altitude = 9.0f; // km
	float cirrus_opacity = 1.0f;
	float cirrus_scale = 1.0f;
	float cirrus_halo = 1.0f;
	float cloud_shadow_strength = 0.65f;
	// The clouds' optical depth toward the key light over the camera (read back from the shadow map a frame or two
	// late) and the camera's height above sea level (km): geometry's own shadows fade with the cloud over the camera.
	std::atomic<float> camera_cloud_depth{ 0.0f };
	float camera_altitude_km = 0.0f;
	Ref<PhysXCloudShadowEffect> shadow_effect;
	ObjectID shadow_world; // where the shadow effect is installed
	bool cloud_depth_aware = false;
	bool last_depth_aware = false; // what the cloud histories were made with
	uint32_t scene_epoch = 0; // bumped when the scene pass starts again: its history is stale
	Ref<PhysXCloudSceneEffect> scene_effect;
	ObjectID scene_world; // where the scene effect is installed
	void _uninstall_scene_clouds();
	void _uninstall_shadows();
	Ref<PhysXAerialPerspectiveEffect> aerial_effect;
	ObjectID aerial_world; // where the aerial perspective effect is installed
	void _update_aerial();
	void _uninstall_aerial();

public:
	// A light's energy before the cloud over the camera dims it (what PhysXLightShafts3D measures the sky against),
	// or its own energy when no sky dims it. Main thread.
	static float get_clear_sky_energy(const Light3D *p_light);

private:
	static HashMap<ObjectID, float> clear_sky_energy;

private:
	Ref<Sky> sky;
	Ref<ShaderMaterial> material;
	Ref<Shader> shader;
	Ref<Texture2DRD> transmittance_texture, sky_view_texture;
	GPU *gpu = nullptr;
	bool params_dirty = true;
	Vector3 last_sun;
	Vector3 last_moon;
	float last_view_height = -1.0f;
	RID applied_environment; // the environment we put our sky into
	uint32_t revision = 0;

	DirectionalLight3D *_get_sun() const;
	DirectionalLight3D *_get_moon() const;
	void _celestial(Vector3 &r_to_sun, Vector3 &r_to_moon, Basis &r_stars) const;
	// A light the node drives, as the user left it (put back before the scene is saved, on leaving the tree, or when
	// driving stops), and what the node last set (a different value means the user changed it since).
	struct DrivenLight {
		ObjectID id;
		Transform3D transform;
		Color color = Color(1, 1, 1);
		float energy = 1.0f;
		float shadow_opacity = 1.0f;
		bool visible = true;
		bool aimed = false; // its direction driven: physics interpolation switched off
		Node::PhysicsInterpolationMode interpolation = Node::PHYSICS_INTERPOLATION_MODE_INHERIT;
		Color set_color;
		float set_energy = -1.0f;
		float set_shadow_opacity = -1.0f;
	};
	DrivenLight driven[2]; // sun, moon
	DrivenLight &_capture(DirectionalLight3D *p_light, int p_slot);
	void _restore_lights();
	void _aim_light(DirectionalLight3D *p_light, int p_slot, const Vector3 &p_toward);
	static float _cloud_shadow_fade(const Vector3 &p_to_sun, const Vector3 &p_to_moon, bool p_moon);
	WorldEnvironment *_get_world_environment() const;
	void _apply_environment();
	void _release_environment();
	void _update(bool p_force);
	void _drive_lights(const Vector3 &p_to_sun, const Vector3 &p_to_moon, float p_view_height);
	void _mark_dirty();
	void _update_clouds();
	Camera3D *_view_camera(Viewport **r_viewport = nullptr) const;

protected:
	void _notification(int p_what);
	static void _camera_shadow_read(const PackedByteArray &p_data, uint64_t p_node);
	void _validate_property(PropertyInfo &p_property) const;
	static void _bind_methods();

public:
	void set_sun_path(const NodePath &p_path);
	NodePath get_sun_path() const { return sun_path; }
	void set_environment_path(const NodePath &p_path);
	NodePath get_environment_path() const { return environment_path; }
	void set_drive_sun_color(bool p_enable);
	bool is_driving_sun_color() const { return drive_sun_color; }
	void set_sun_energy(float p_energy);
	float get_sun_energy() const { return sun_energy; }

	void set_planet_radius(float p_km);
	float get_planet_radius() const { return planet_radius; }
	void set_atmosphere_height(float p_km);
	float get_atmosphere_height() const { return atmosphere_height; }
	void set_rayleigh_color(const Color &p_color);
	Color get_rayleigh_color() const { return rayleigh_color; }
	void set_rayleigh_scale(float p_scale);
	float get_rayleigh_scale() const { return rayleigh_scale; }
	void set_rayleigh_scale_height(float p_km);
	float get_rayleigh_scale_height() const { return rayleigh_scale_height; }
	void set_mie_color(const Color &p_color);
	Color get_mie_color() const { return mie_color; }
	void set_mie_scale(float p_scale);
	float get_mie_scale() const { return mie_scale; }
	void set_mie_absorption_color(const Color &p_color);
	Color get_mie_absorption_color() const { return mie_absorption_color; }
	void set_mie_absorption_scale(float p_scale);
	float get_mie_absorption_scale() const { return mie_absorption_scale; }
	void set_mie_anisotropy(float p_g);
	float get_mie_anisotropy() const { return mie_anisotropy; }
	void set_mie_scale_height(float p_km);
	float get_mie_scale_height() const { return mie_scale_height; }
	void set_ozone_color(const Color &p_color);
	Color get_ozone_color() const { return ozone_color; }
	void set_ozone_scale(float p_scale);
	float get_ozone_scale() const { return ozone_scale; }
	void set_ground_albedo(const Color &p_color);
	Color get_ground_albedo() const { return ground_albedo; }
	void set_multi_scattering(float p_factor);
	float get_multi_scattering() const { return multi_scattering; }
	void set_aerial_perspective_distance_scale(float p_scale);
	float get_aerial_perspective_distance_scale() const { return aerial_perspective_distance_scale; }
	void set_aerial_perspective_start_depth(float p_km);
	float get_aerial_perspective_start_depth() const { return aerial_perspective_start_depth; }

	void set_sky_intensity(float p_intensity);
	float get_sky_intensity() const { return sky_intensity; }
	void set_sun_disk_size(float p_degrees);
	float get_sun_disk_size() const { return sun_disk_size; }
	void set_sun_disk_intensity(float p_intensity);
	float get_sun_disk_intensity() const { return sun_disk_intensity; }
	void set_sun_halo_size(float p_degrees);
	float get_sun_halo_size() const { return sun_halo_size; }
	void set_sun_halo_intensity(float p_intensity);
	float get_sun_halo_intensity() const { return sun_halo_intensity; }
	void set_sun_halo_curve(float p_curve);
	float get_sun_halo_curve() const { return sun_halo_curve; }

	void set_drive_sun_direction(bool p_enable);
	bool is_driving_sun_direction() const { return drive_sun_direction; }
	void set_time_of_day(float p_hours);
	float get_time_of_day() const { return time_of_day; }
	void set_day_length(float p_minutes);
	float get_day_length() const { return day_length; }
	void set_latitude(float p_degrees);
	float get_latitude() const { return latitude; }
	void set_day_of_year(int p_day);
	int get_day_of_year() const { return day_of_year; }
	void set_north_heading(float p_degrees);
	float get_north_heading() const { return north_heading; }

	void set_moon_path(const NodePath &p_path);
	NodePath get_moon_path() const { return moon_path; }
	void set_moon_phase(float p_phase);
	float get_moon_phase() const { return moon_phase; }
	void set_moon_energy(float p_energy);
	float get_moon_energy() const { return moon_energy; }
	void set_moon_tint(const Color &p_color);
	Color get_moon_tint() const { return moon_tint; }
	void set_moon_disk_size(float p_degrees);
	float get_moon_disk_size() const { return moon_disk_size; }
	void set_moon_disk_intensity(float p_intensity);
	float get_moon_disk_intensity() const { return moon_disk_intensity; }
	void set_moon_glow(float p_glow);
	float get_moon_glow() const { return moon_glow; }
	void set_moon_texture(const Ref<Texture2D> &p_texture);
	Ref<Texture2D> get_moon_texture() const { return moon_texture; }
	void set_star_intensity(float p_intensity);
	float get_star_intensity() const { return star_intensity; }
	void set_night_sky_color(const Color &p_color);
	Color get_night_sky_color() const { return night_sky_color; }

	void set_clouds_enabled(bool p_enable);
	bool is_clouds_enabled() const { return clouds_enabled; }
	void set_cloud_coverage(float p_coverage);
	float get_cloud_coverage() const { return cloud_coverage; }
	void set_cloud_altitude(float p_km);
	float get_cloud_altitude() const { return cloud_altitude; }
	void set_cloud_scale(float p_km);
	float get_cloud_scale() const { return cloud_scale; }
	void set_cloud_opacity(float p_opacity);
	float get_cloud_opacity() const { return cloud_opacity; }
	void set_wind(const Vector2 &p_wind);
	Vector2 get_wind() const { return wind; }
	void set_cloud_fade_distance(float p_km);
	float get_cloud_fade_distance() const { return cloud_fade_distance; }
	void set_cloud_color(const Color &p_color);
	Color get_cloud_color() const { return cloud_color; }

	void set_volumetric_clouds(bool p_enable);
	bool is_volumetric_clouds() const { return volumetric_clouds; }
	void set_cloud_thickness(float p_km);
	float get_cloud_thickness() const { return cloud_thickness; }
	void set_cloud_density(float p_density);
	float get_cloud_density() const { return cloud_density; }
	void set_cloud_type(CloudType p_type);
	CloudType get_cloud_type() const { return cloud_type; }
	void set_cloud_bottom_softness(float p_v);
	float get_cloud_bottom_softness() const { return cloud_bottom_softness; }
	void set_cloud_top_roundness(float p_v);
	float get_cloud_top_roundness() const { return cloud_top_roundness; }
	void set_cloud_anvil(float p_v);
	float get_cloud_anvil() const { return cloud_anvil; }
	void set_cloud_erosion(float p_v);
	float get_cloud_erosion() const { return cloud_erosion; }
	void set_cloud_stretch(float p_v);
	float get_cloud_stretch() const { return cloud_stretch; }
	void set_cloud_bottom_density(float p_v);
	float get_cloud_bottom_density() const { return cloud_bottom_density; }
	void set_cloud_multiple_scattering(float p_v);
	float get_cloud_multiple_scattering() const { return cloud_multiple_scattering; }
	void set_cloud_shape_scale(float p_v);
	float get_cloud_shape_scale() const { return cloud_shape_scale; }
	void set_cirrus_type(CirrusType p_type);
	CirrusType get_cirrus_type() const { return cirrus_type; }
	void set_cirrus_coverage(float p_v);
	float get_cirrus_coverage() const { return cirrus_coverage; }
	void set_cirrus_opacity(float p_value);
	float get_cirrus_opacity() const { return cirrus_opacity; }
	void set_cirrus_scale(float p_value);
	float get_cirrus_scale() const { return cirrus_scale; }
	void set_cirrus_halo(float p_value);
	float get_cirrus_halo() const { return cirrus_halo; }
	void set_cirrus_altitude(float p_km);
	float get_cirrus_altitude() const { return cirrus_altitude; }
	void set_cloud_shadows(bool p_enable);
	bool is_cloud_shadows() const { return cloud_shadows; }
	void set_cloud_shadow_strength(float p_strength);
	float get_cloud_shadow_strength() const { return cloud_shadow_strength; }
	void set_volumetric_resolution(float p_scale);
	float get_volumetric_resolution() const { return volumetric_resolution; }
	void set_cloud_depth_aware(bool p_enable);
	bool is_cloud_depth_aware() const { return cloud_depth_aware; }

	// Where the sun is (toward it): the sun light's direction, or with drive_sun_direction the time of day's.
	Vector3 get_sun_direction() const;

	// Fraction of sunlight (per channel) that reaches a point p_altitude_km above sea level from the sun's direction:
	// the sun light's color. Worked out on the CPU, no GPU readback.
	Color get_sun_transmittance(const Vector3 &p_to_sun, float p_altitude_km = 0.0f) const;
	Ref<Sky> get_sky() const { return sky; }

	PackedStringArray get_configuration_warnings() const override;

	PhysXSkyAtmosphere3D();
	~PhysXSkyAtmosphere3D();
};

VARIANT_ENUM_CAST(PhysXSkyAtmosphere3D::CloudType);
VARIANT_ENUM_CAST(PhysXSkyAtmosphere3D::CirrusType);
