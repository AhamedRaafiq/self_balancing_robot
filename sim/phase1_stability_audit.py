#!/usr/bin/env python3
"""
==============================================================================
  Phase 1 — Step 1.4: System Stability, Controllability & Observability
  Self-Balancing Robot | Ahamed Raafiq | ROS 2 Jazzy + ESP-IDF v6.0.2
==============================================================================
  Audits open-loop poles, computes toppling time constants, and evaluates
  Kalman Controllability / Observability matrices.
==============================================================================
"""

import json
import os
import numpy as np
import scipy.linalg as la

def run_stability_audit():
    print("=" * 72)
    print("  PHASE 1 — STEP 1.4: STABILITY, CONTROLLABILITY & OBSERVABILITY")
    print("  Self-Balancing Robot | Ahamed Raafiq")
    print("=" * 72)

    # 1. Load state-space matrices from Step 1.3
    ss_path = os.path.expanduser('~/self_balancing_robot/sim/phase1_state_space.json')
    with open(ss_path, 'r') as f:
        ss_data = json.load(f)

    A_c = np.array(ss_data['A_continuous'])
    B_c = np.array(ss_data['B_continuous'])
    C_c = np.array(ss_data['C_continuous'])
    Ts  = ss_data['Ts_seconds']

    # 2. Task 1.4.1: Open-Loop Eigenvalues & Time Constants
    eigenvalues = la.eigvals(A_c)
    unstable_poles = [p.real for p in eigenvalues if p.real > 1e-4]
    
    if len(unstable_poles) > 0:
        lambda_unstable = max(unstable_poles)
        tau_fall = 1.0 / lambda_unstable
        omega_n = lambda_unstable
    else:
        lambda_unstable = 0.0
        tau_fall = np.inf
        omega_n = 0.0

    print("\n[Task 1.4.1] OPEN-LOOP EIGENVALUES & NATURAL DYNAMICS:")
    print("-" * 72)
    for i, pole in enumerate(eigenvalues):
        stability_str = "UNSTABLE (RHP)" if pole.real > 1e-4 else ("STABLE (LHP)" if pole.real < -1e-4 else "MARGINAL (Origin)")
        print(f"  Pole λ_{i+1}: {pole.real:+10.4f} + {pole.imag:+.4f}j rad/s  -->  {stability_str}")

    print(f"\n  Natural falling frequency (ω_n)    = {omega_n:.4f} rad/s")
    print(f"  Critical reaction window (τ_fall)  = {tau_fall*1000:.2f} ms")
    print(f"  ESP32 FreeRTOS control period (Ts) = {Ts*1000:.2f} ms (500 Hz)")
    print(f"  Temporal control headroom ratio    = {tau_fall / Ts:.1f}x cycles per time constant")

    # 3. Task 1.4.2: Kalman Controllability Test
    # C_matrix = [B, AB, A^2 B, A^3 B]
    n = A_c.shape[0]
    C_mat = np.zeros((n, n))
    for i in range(n):
        C_mat[:, i] = np.linalg.matrix_power(A_c, i).dot(B_c).flatten()

    rank_C = np.linalg.matrix_rank(C_mat)
    cond_C = np.linalg.cond(C_mat)
    det_C = np.linalg.det(C_mat)

    print("\n[Task 1.4.2] KALMAN CONTROLLABILITY AUDIT:")
    print("-" * 72)
    print("  Controllability Matrix C = [B, AB, A²B, A³B]:")
    for row in C_mat:
        print(f"    [{row[0]:14.4f}  {row[1]:14.4f}  {row[2]:14.4f}  {row[3]:14.4f}]")
    print(f"\n  System Order (n)             = {n}")
    print(f"  Controllability Rank (rank C)= {rank_C}")
    print(f"  Matrix Determinant det(C)    = {det_C:.6e}")
    print(f"  Condition Number cond(C)     = {cond_C:.4e}")
    if rank_C == n:
        print("  ✅ VERIFIED: System is 100% STATE CONTROLLABLE.")
    else:
        print("  ❌ ERROR: System is NOT fully controllable.")

    # 4. Task 1.4.3: Kalman Observability Test
    # O_matrix = [C; CA; CA^2; CA^3]
    O_mat = np.zeros((n * C_c.shape[0], n))
    for i in range(n):
        O_mat[i*C_c.shape[0]:(i+1)*C_c.shape[0], :] = C_c.dot(np.linalg.matrix_power(A_c, i))

    rank_O = np.linalg.matrix_rank(O_mat)

    print("\n[Task 1.4.3] KALMAN OBSERVABILITY AUDIT:")
    print("-" * 72)
    print(f"  Observability Matrix Rank (rank O) = {rank_O} / {n}")
    if rank_O == n:
        print("  ✅ VERIFIED: System is 100% STATE OBSERVABLE (IMU + Encoders sufficient).")
    else:
        print("  ❌ ERROR: System has unobservable hidden states.")
    print("=" * 72)

    # Save stability audit to JSON
    audit_out = {
        "eigenvalues_real": [float(p.real) for p in eigenvalues],
        "eigenvalues_imag": [float(p.imag) for p in eigenvalues],
        "lambda_unstable": float(lambda_unstable),
        "tau_fall_ms": float(tau_fall * 1000.0),
        "rank_controllability": int(rank_C),
        "rank_observability": int(rank_O),
        "is_controllable": bool(rank_C == n),
        "is_observable": bool(rank_O == n)
    }
    with open(os.path.expanduser('~/self_balancing_robot/sim/phase1_stability.json'), 'w') as f:
        json.dump(audit_out, f, indent=2)
    print("  ✅ Step 1.4 Audit saved to: ~/self_balancing_robot/sim/phase1_stability.json\n")

if __name__ == "__main__":
    run_stability_audit()

