/**************************************************************************/
/*  godot_physx_project_settings.h                                        */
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

class GodotPhysXProjectSettings {
public:
	// physics/physx_3d/simulation/enhanced_determinism
	//
	// Sets PxSceneFlag::eENABLE_ENHANCED_DETERMINISM: the CPU simulation then
	// produces identical results across runs on the same binary/platform,
	// independent of the CPU worker count and API call order (it is NOT
	// cross-platform deterministic). Has a performance cost.
	//
	// GPU dynamics is never deterministic, so enabling this forces the CPU
	// solver even when a CUDA device is available.
	inline static bool enhanced_determinism = false;

	// physics/physx_3d/simulation/gpu_dynamics
	//
	// When false, no CUDA context is made: rigid bodies and joints run on the
	// CPU solver, as on a machine without CUDA. Worth it when the GPU is busy
	// with other work (fetchResults waits on it every step) or the scene has
	// few awake bodies. GPU-build only.
	inline static bool gpu_dynamics = true;

	// physics/physx_3d/simulation/solver_type
	//
	// 0 = PGS (Projected Gauss-Seidel, default) -- PhysX's classic solver.
	// 1 = TGS (Temporal Gauss-Seidel) -- steadier for joint chains under
	// sustained external forces (wind, thrusters), but can be looser on joints
	// in large mixed rigid-body scenes.
	inline static int solver_type = 0;

	// physics/physx_3d/simulation/allow_sleep
	//
	// When false, no rigid body ever sleeps (equivalent to RigidBody3D.can_sleep
	// off on every body). Useful for debugging and for setups that need every
	// body integrated every step.
	inline static bool allow_sleep = true;

	// physics/physx_3d/simulation/stabilization
	//
	// PxSceneFlag::eENABLE_STABILIZATION. Damps low-mass stacked/piled bodies
	// toward rest so they settle and can sleep instead of jittering; the same
	// mechanism Unity and Unreal call "stabilization". Turn it off if it causes
	// visible positional drift on very light bodies.
	inline static bool stabilization = true;

	// physics/physx_3d/simulation/cpu_worker_threads
	//
	// 0 = auto (most of the machine for the CPU solver, a small pool for the
	// GPU path). A fixed value is useful for reproducible profiling.
	inline static int cpu_worker_threads = 0;

	// physics/physx_3d/simulation/max_depenetration_velocity
	// How fast (m/s) overlapping dynamic bodies are pushed apart at most. PhysX's default is unbounded -- bodies that
	// start overlapping (spawns, crowds, a capsule growing) pop apart in one step. 0 = unbounded, the default: a cap
	// lets stacks and piles sink into each other and slump (a tall wall of loose boxes no longer holds).
	inline static float max_depenetration_velocity = 0.0f;

	// physics/physx_3d/simulation/max_linear_velocity, max_angular_velocity
	// How fast a body may move (m/s) and spin (rad/s; degrees per second in the editor). Jolt's defaults, 500 m/s and
	// 2700 deg/s, so a project switched from Jolt moves the same (PhysX's own are unbounded and 100 rad/s).
	inline static float max_linear_velocity = 500.0f;
	inline static float max_angular_velocity = 47.1238898f;

	// physics/physx_3d/simulation/jointed_position_iterations, jointed_velocity_iterations
	// Solver iterations of a body with joints (ragdoll bones, hinged props). Bodies without joints stay at 4 / 1. On the
	// GPU path the highest count of any body applies to the whole scene. Read once at start.
	inline static int jointed_position_iterations = 8;
	inline static int jointed_velocity_iterations = 2;

	// physics/physx_3d/soft_body/mode
	//
	// Backend for the stock SoftBody3D node. 0 = Auto (GPU PxDeformableVolume
	// when the mesh tetrahedralizes and CUDA is present, else the CPU XPBD
	// solver -- decided per body), 1 = force CPU, 2 = force GPU. A per-body
	// override is available as node metadata "physx_soft_mode" = "cpu"/"gpu".
	inline static int soft_body_mode = 0;

	// physics/physx_3d/soft_body/cpu_solid (read when a body is built, not kept here)
	//
	// Fill soft bodies on the CPU solver with tetrahedra, so they keep their
	// shape as GPU ones do, instead of a hollow skin as Jolt's. Per-body override:
	// node metadata "physx_soft_solid" = true/false.

	// physics/physx_3d/soft_body/weld_seams (read when a body is built, not kept here)
	//
	// Join vertices that a rounding error keeps apart (the edges of a subdivided
	// BoxMesh) in hollow CPU soft bodies too; GPU and solid ones always do. Off:
	// only equal positions are joined, as Godot's Jolt soft bodies do, and such a
	// body splits along its seams.

	static void register_settings();
	static void read_settings();
};
