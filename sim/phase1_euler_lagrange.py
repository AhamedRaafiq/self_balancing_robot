#!/usr/bin/env python3
"""
==============================================================================
  Phase 1 — Step 1.2: Euler-Lagrange Non-Linear Dynamic Modeling
  Self-Balancing Robot | Ahamed Raafiq | ROS 2 Jazzy + ESP-IDF v6.0.2
==============================================================================
  Symbolic derivation and numerical evaluation of the non-linear equations
  of motion using Lagrangian Mechanics.
==============================================================================
"""

import json
import os
import sympy as sp
import numpy as np

def run_symbolic_derivation():
    print("=" * 72)
    print("  PHASE 1 — STEP 1.2: EULER-LAGRANGE DYNAMIC MODELING")
    print("  Self-Balancing Robot | Ahamed Raafiq")
    print("=" * 72)

    # 1. Define Symbolic Variables
    t = sp.Symbol('t')
    x = sp.Function('x')(t)
    theta = sp.Function('theta')(t)
    
    # First and second derivatives
    dx = x.diff(t)
    ddx = dx.diff(t)
    dtheta = theta.diff(t)
    ddtheta = dtheta.diff(t)

    # Physical parameters (symbols)
    m, M, l, g, R_w, I_p, I_axle, tau = sp.symbols('m M l g R_w I_p I_axle tau')

    # 2. Kinetic & Potential Energies
    # Wheel translational + rotational kinetic energy
    M_eff = m + M + (I_axle / R_w**2)
    J_axle = I_p + m * l**2

    T = sp.Rational(1, 2) * M_eff * dx**2 + m * l * dx * dtheta * sp.cos(theta) + sp.Rational(1, 2) * J_axle * dtheta**2
    V = m * g * l * sp.cos(theta)

    # Lagrangian
    L = T - V

    # 3. Euler-Lagrange Equations
    # d/dt(dL/d(dx)) - dL/dx = tau / R_w
    dL_ddx = L.diff(dx)
    ddt_dL_ddx = dL_ddx.diff(t)
    dL_dx = L.diff(x)
    eq_x = sp.simplify(ddt_dL_ddx - dL_dx - (tau / R_w))

    # d/dt(dL/d(dtheta)) - dL/dtheta = -tau
    dL_ddtheta = L.diff(dtheta)
    ddt_dL_ddtheta = dL_ddtheta.diff(t)
    dL_dtheta = L.diff(theta)
    eq_theta = sp.simplify(ddt_dL_ddtheta - dL_dtheta - (-tau))

    print("\n[Task 1.2.4] DERIVED NON-LINEAR EQUATIONS OF MOTION:")
    print("-" * 72)
    print(f"  Eq 1 (Horizontal): {eq_x} = 0")
    print(f"  Eq 2 (Pitch):      {eq_theta} = 0")

    # 4. Load Step 1.1 parameters and evaluate Mass Matrix M(q) at theta = 0
    param_path = os.path.expanduser('~/self_balancing_robot/sim/phase1_parameters.json')
    with open(param_path, 'r') as f:
        params = json.load(f)

    p_comp = params['composite']
    p_mass = params['mass']
    p_in_wheels = params['inertia_wheels']

    m_val = p_comp['m_body_kg']
    M_val = p_mass['m_wheels_total_kg']
    l_val = p_comp['l_m']
    g_val = 9.80665
    R_w_val = p_comp['R_w_m']
    I_p_val = p_comp['I_pitch_COM_kgm2']
    I_axle_val = p_in_wheels['I_axle_total_kgm2']

    # Mass matrix entries at theta = 0
    m11 = m_val + M_val + (I_axle_val / (R_w_val**2))
    m12 = m_val * l_val
    m21 = m_val * l_val
    m22 = I_p_val + m_val * (l_val**2)

    M_mat = np.array([[m11, m12], [m21, m22]])
    det_M = np.linalg.det(M_mat)

    print("\n[NUMERICAL EVALUATION OF MASS MATRIX M(q=0)]:")
    print("-" * 72)
    print(f"  M11 (Eff. mass)       = {m11:.6f} kg")
    print(f"  M12 = M21 (Coupling)  = {m12:.6f} kg·m")
    print(f"  M22 (Axle inertia)    = {m22:.6f} kg·m²")
    print(f"  Determinant Δ = det(M) = {det_M:.8f} kg²·m²")

    # Inverse mass matrix
    M_inv = np.linalg.inv(M_mat)
    print("\n[INVERSE MASS MATRIX M⁻¹]:")
    print(f"  [{M_inv[0,0]:10.4f}  {M_inv[0,1]:10.4f}]")
    print(f"  [{M_inv[1,0]:10.4f}  {M_inv[1,1]:10.4f}]")
    print("=" * 72)

    # Save dynamics data for Step 1.3
    dynamics_out = {
        "M11": float(m11),
        "M12": float(m12),
        "M22": float(m22),
        "det_M": float(det_M),
        "M_inv": M_inv.tolist(),
        "g": g_val
    }
    with open(os.path.expanduser('~/self_balancing_robot/sim/phase1_dynamics.json'), 'w') as f:
        json.dump(dynamics_out, f, indent=2)
    print("  ✅ Step 1.2 Dynamics saved to: ~/self_balancing_robot/sim/phase1_dynamics.json\n")

if __name__ == "__main__":
    run_symbolic_derivation()
