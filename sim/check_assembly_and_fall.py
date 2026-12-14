#!/usr/bin/env python3
"""
Autonomous Self-Balancing Robot - Phase 2 / Milestone 2.1
Verification Script: Mechanical Property Audit & Gate 2.5.1 Passive Fall Time Validation
Author: Ahamed Raafiq
"""

import os
import sys
import numpy as np
import mujoco

XML_PATH = os.path.expanduser("~/self_balancing_robot/sim/robot_sbr.xml")
RENDER_OUT = os.path.expanduser("~/self_balancing_robot/sim/robot_sbr_render.png")
TRAJ_OUT = os.path.expanduser("~/self_balancing_robot/data/sim_trajectories/passive_fall_validation.csv")

def quat_to_pitch_deg(q):
    """Extract pitch angle (degrees) from MuJoCo quaternion [w, x, y, z] (Y-axis tilt)."""
    w, x, y, z = q
    sin_pitch = 2.0 * (w * y - z * x)
    sin_pitch = np.clip(sin_pitch, -1.0, 1.0)
    return np.degrees(np.arcsin(sin_pitch))

def main():
    print("=" * 80)
    print("PHASE 2 / MILESTONE 2.1: DIGITAL TWIN AUDIT & PASSIVE FALL VALIDATION")
    print("=" * 80)

    if not os.path.exists(XML_PATH):
        print(f"[-] ERROR: XML model not found at {XML_PATH}")
        sys.exit(1)

    model = mujoco.MjModel.from_xml_path(XML_PATH)
    data = mujoco.MjData(model)

    # -------------------------------------------------------------------------
    # 1. Physical Parameter & Inertia Matrix Audit
    # -------------------------------------------------------------------------
    total_mass = float(model.body_subtreemass[0])
    chassis_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "chassis")
    chassis_mass = float(model.body_mass[chassis_id])
    chassis_inertia = model.body_inertia[chassis_id]

    print(f"\n[1] PHYSICAL ASSEMBLY AUDIT:")
    print(f"    - Subtree Total Mass      : {total_mass:.4f} kg  (Expected: 0.7000 kg)")
    print(f"    - Isolated Chassis Mass   : {chassis_mass:.4f} kg  (Expected: 0.6000 kg)")
    print(f"    - Chassis Principle I_diag: [{chassis_inertia[0]:.6f}, {chassis_inertia[1]:.6f}, {chassis_inertia[2]:.6f}] kg*m^2")
    print(f"      (Target: Ixx=0.002340, Iyy=0.001771, Izz=0.000871)")
    print(f"    - Physics Integration dt  : {model.opt.timestep*1000:.3f} ms ({1.0/model.opt.timestep:.0f} Hz)")

    assert abs(total_mass - 0.7000) < 1e-3, "Total mass deviation exceeds tolerance!"
    assert abs(chassis_mass - 0.6000) < 1e-3, "Chassis mass deviation exceeds tolerance!"

    # -------------------------------------------------------------------------
    # 2. Render Initial Offscreen Visual Scene (NVIDIA EGL)
    # -------------------------------------------------------------------------
    data.qpos[0:3] = [0.0, 0.0, 0.099417]
    data.qpos[3:7] = [1.0, 0.0, 0.0, 0.0]
    data.qpos[7:] = 0.0
    mujoco.mj_forward(model, data)

    try:
        renderer = mujoco.Renderer(model, height=480, width=640)
        renderer.update_scene(data, camera="tracking_cam")
        img = renderer.render()
        import matplotlib.pyplot as plt
        plt.imsave(RENDER_OUT, img)
        print(f"\n[2] VISUAL PIPELINE: Initial assembly rendered successfully to:\n    -> {RENDER_OUT}")
        renderer.close()
    except Exception as e:
        print(f"\n[2] VISUAL PIPELINE WARNING: Offscreen render skipped ({e})")

    # -------------------------------------------------------------------------
    # 3. Gate 2.5.1: Passive Fall Time Constant Audit (Open-Loop Dynamics)
    # -------------------------------------------------------------------------
    print(f"\n[3] EXECUTING GATE 2.5.1: PASSIVE FALL OPEN-LOOP DYNAMICS AUDIT...")
    a43_theory = 63.553256
    omega_n_theory = np.sqrt(a43_theory)
    tau_fall_theory = 1.0 / omega_n_theory

    # Initial perturbation: theta_0 = +1.0 deg
    theta_0_deg = 1.0
    theta_0_rad = np.radians(theta_0_deg)

    # Position CoG so wheels touch the ground without initial impact
    Rw = 0.0335
    l_arm = 0.065917
    x_cog0 = l_arm * np.sin(theta_0_rad)
    z_cog0 = Rw + l_arm * np.cos(theta_0_rad)

    half_th = theta_0_rad / 2.0
    data.qpos[0:3] = [x_cog0, 0.0, z_cog0]
    data.qpos[3:7] = [np.cos(half_th), 0.0, np.sin(half_th), 0.0]
    data.qpos[7:] = 0.0
    data.qvel[:] = 0.0
    data.ctrl[:] = 0.0  # Actuators unpowered (Zero torque)
    mujoco.mj_forward(model, data)

    sim_time = 0.350  # 350 ms simulation
    dt = model.opt.timestep
    n_steps = int(sim_time / dt)

    t_history = []
    th_sim_deg = []
    th_theory_deg = []

    for step in range(n_steps):
        t = step * dt
        q = data.qpos[3:7]
        current_th_deg = quat_to_pitch_deg(q)

        # Theoretical linearized solution: theta(t) = theta_0 * cosh(omega_n * t)
        theory_deg = theta_0_deg * np.cosh(omega_n_theory * t)

        t_history.append(t)
        th_sim_deg.append(current_th_deg)
        th_theory_deg.append(theory_deg)

        mujoco.mj_step(model, data)

    t_arr = np.array(t_history)
    sim_arr = np.array(th_sim_deg)
    theory_arr = np.array(th_theory_deg)

    # Save trajectory to disk
    os.makedirs(os.path.dirname(TRAJ_OUT), exist_ok=True)
    np.savetxt(TRAJ_OUT, np.column_stack([t_arr, sim_arr, theory_arr]),
               delimiter=",", header="time_s,sim_pitch_deg,theory_pitch_deg", comments="")

    # Evaluate fit across linear range (1.0 deg to 8.0 deg)
    valid_idx = np.where((theory_arr >= 1.0) & (theory_arr <= 8.0))[0]
    errors_pct = np.abs(sim_arr[valid_idx] - theory_arr[valid_idx]) / theory_arr[valid_idx] * 100.0
    max_error_pct = np.max(errors_pct)
    mean_error_pct = np.mean(errors_pct)

    # Find time to reach e * theta_0 = 2.718 deg (definition of 1 time constant)
    e_theta = theta_0_deg * np.e
    idx_tau = np.where(sim_arr >= e_theta)[0]
    sim_tau_ms = t_arr[idx_tau[0]] * 1000.0 if len(idx_tau) > 0 else 0.0

    print(f"    - Theoretical Natural Freq (omega_n): {omega_n_theory:.4f} rad/s")
    print(f"    - Theoretical Time Constant (tau)   : {tau_fall_theory*1000.0:.2f} ms")
    print(f"    - Simulated Time to Reach e*theta_0 : {sim_tau_ms:.2f} ms")
    print(f"    - Mean Linear Discrepancy (1°-8°)   : {mean_error_pct:.2f} %")
    print(f"    - Peak Linear Discrepancy (1°-8°)   : {max_error_pct:.2f} %")

    # Acceptance criterion: <= 3.0% discrepancy
    if max_error_pct <= 3.0:
        print("\n" + "=" * 80)
        print(">>> GATE 2.5.1 PASSED: DIGITAL TWIN PHYSICS MATCH LAGRANGIAN DYNAMICS <<<")
        print("=" * 80)
    else:
        print("\n" + "=" * 80)
        print(f"[-] GATE 2.5.1 FAILED: Peak error {max_error_pct:.2f}% exceeds 3.0% limit.")
        print("=" * 80)
        sys.exit(1)

if __name__ == "__main__":
    main()