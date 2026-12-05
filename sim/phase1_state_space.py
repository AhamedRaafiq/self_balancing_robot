#!/usr/bin/env python3
"""
==============================================================================
  Phase 1 — Step 1.3: State-Space Linearization & Matrix Extraction
  Self-Balancing Robot | Ahamed Raafiq | ROS 2 Jazzy + ESP-IDF v6.0.2
==============================================================================
  Computes continuous and discrete (500 Hz) State-Space matrices (A, B, C, D)
  from the physical parameters and Lagrangian dynamics.
==============================================================================
"""

import json
import os
import numpy as np
from scipy import signal

def extract_state_space():
    print("=" * 72)
    print("  PHASE 1 — STEP 1.3: STATE-SPACE LINEARIZATION & MATRIX EXTRACTION")
    print("  Self-Balancing Robot | Ahamed Raafiq")
    print("=" * 72)

    # 1. Load parameters from Step 1.1 and dynamics from Step 1.2
    param_path = os.path.expanduser('~/self_balancing_robot/sim/phase1_parameters.json')
    dynamics_path = os.path.expanduser('~/self_balancing_robot/sim/phase1_dynamics.json')

    with open(param_path, 'r') as f:
        params = json.load(f)
    with open(dynamics_path, 'r') as f:
        dynamics = json.load(f)

    m = params['composite']['m_body_kg']
    l = params['composite']['l_m']
    R_w = params['composite']['R_w_m']
    g = dynamics['g']
    M_inv = np.array(dynamics['M_inv'])

    mu11 = M_inv[0, 0]
    mu12 = M_inv[0, 1]
    mu21 = M_inv[1, 0]
    mu22 = M_inv[1, 1]

    # 2. Continuous State-Space Matrix A (4x4)
    # x_dot = [x_dot, x_ddot, theta_dot, theta_ddot]^T
    a23 = mu12 * m * g * l
    a43 = mu22 * m * g * l

    A_c = np.array([
        [0.0, 1.0, 0.0, 0.0],
        [0.0, 0.0, a23, 0.0],
        [0.0, 0.0, 0.0, 1.0],
        [0.0, 0.0, a43, 0.0]
    ])

    # 3. Continuous State-Space Matrix B (4x1)
    b2 = (mu11 / R_w) - mu12
    b4 = (mu21 / R_w) - mu22

    B_c = np.array([
        [0.0],
        [b2],
        [0.0],
        [b4]
    ])

    # 4. Matrices C (4x4) and D (4x1)
    C_c = np.eye(4)
    D_c = np.zeros((4, 1))

    # 5. Discrete State-Space at 500 Hz (Ts = 0.002 s) for ESP32 FreeRTOS Loop
    Ts = 0.002  # [s] 500 Hz
    sys_c = signal.StateSpace(A_c, B_c, C_c, D_c)
    sys_d = sys_c.to_discrete(Ts, method='zoh')

    A_d = sys_d.A
    B_d = sys_d.B

    # Print Clean Engineering Output
    print("\n[CONTINUOUS-TIME STATE-SPACE MATRICES (A_c, B_c)]:")
    print("-" * 72)
    print("  Matrix A (System Matrix, 4x4):")
    for row in A_c:
        print(f"    [{row[0]:12.6f}  {row[1]:12.6f}  {row[2]:12.6f}  {row[3]:12.6f}]")

    print("\n  Matrix B (Input Matrix, 4x1):")
    for row in B_c:
        print(f"    [{row[0]:12.6f}]")

    print("\n  Matrix C (Output Matrix = I_4x4): Full State Feedback")
    print("  Matrix D (Feedforward Matrix = 0_4x1)")

    print(f"\n[DISCRETE-TIME STATE-SPACE MATRICES (500 Hz, Ts = {Ts*1000:.1f} ms)]:")
    print("-" * 72)
    print("  Matrix A_d (4x4):")
    for row in A_d:
        print(f"    [{row[0]:12.6f}  {row[1]:12.6f}  {row[2]:12.6f}  {row[3]:12.6f}]")

    print("\n  Matrix B_d (4x1):")
    for row in B_d:
        print(f"    [{row[0]:12.6f}]")
    print("=" * 72)

    # Save matrices to JSON
    ss_out = {
        "A_continuous": A_c.tolist(),
        "B_continuous": B_c.tolist(),
        "C_continuous": C_c.tolist(),
        "D_continuous": D_c.tolist(),
        "Ts_seconds": Ts,
        "A_discrete": A_d.tolist(),
        "B_discrete": B_d.tolist(),
        "a23": float(a23),
        "a43": float(a43),
        "b2": float(b2),
        "b4": float(b4)
    }
    with open(os.path.expanduser('~/self_balancing_robot/sim/phase1_state_space.json'), 'w') as f:
        json.dump(ss_out, f, indent=2)
    print("  ✅ Step 1.3 State-Space saved to: ~/self_balancing_robot/sim/phase1_state_space.json\n")

if __name__ == "__main__":
    extract_state_space()

