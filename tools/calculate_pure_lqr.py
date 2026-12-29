import numpy as np
import scipy.linalg
import scipy.signal

# 900g Robot Parameters (v3 - 2S Li-ion / 21.3:1 gearboxes)
m_c = 0.8000
m_w = 0.1000
m_total = 0.9000
R_w = 0.0335
l = 0.069188
I_p = 0.0030550
I_w = 0.5 * m_w * (R_w**2)
g = 9.80665

G = 21.3
eta = 0.70
R_a = 10.0
Kt = 0.0140
V_batt = 7.4

K_tau_to_V = (R_a / (2.0 * eta * G * Kt))
Torque_to_Duty = (K_tau_to_V / V_batt) * 100.0

# Linearized Continuous State-Space
M = m_total + (2.0 * I_w / (R_w**2))
det_E = (M * (I_p + m_c * (l**2))) - ((m_c * l)**2)

a23 = -(m_c**2) * (l**2) * g / det_E
a43 = (M * m_c * g * l) / det_E
b2 = ((I_p + m_c * (l**2)) / R_w + m_c * l) / det_E
b4 = -(m_c * l / R_w + M) / det_E

A_c = np.array([
    [0.0, 1.0, 0.0, 0.0],
    [0.0, 0.0, a23, 0.0],
    [0.0, 0.0, 0.0, 1.0],
    [0.0, 0.0, a43, 0.0]
], dtype=np.float64)

B_c = np.array([
    [0.0],
    [b2],
    [0.0],
    [b4]
], dtype=np.float64)

# Discretization at Ts = 2.0 ms (500 Hz)
Ts = 0.002
sys_disc = scipy.signal.cont2discrete((A_c, B_c, np.eye(4), np.zeros((4, 1))), Ts, method="zoh")
A_d, B_d = sys_disc[0], sys_disc[1]

# Hardware LQR Tuning Weights:
# Dominant pitch and gyro rate regulation, mild position anchoring
Q = np.diag([0.02, 0.15, 30.0, 1.50])
R = np.array([[2.00]])

P = scipy.linalg.solve_discrete_are(A_d, B_d, Q, R)
K = np.linalg.inv(R + B_d.T @ P @ B_d) @ (B_d.T @ P @ A_d)

K_x = float(K[0, 0])
K_v = float(K[0, 1])
K_theta = float(K[0, 2])
K_theta_dot = float(K[0, 3])

print("=" * 60)
print(f"DISCRETE DARE LQR GAINS (500 Hz):")
print(f"  K_x         = {K_x:+.6f} N*m/m")
print(f"  K_v         = {K_v:+.6f} N*m/(m/s)")
print(f"  K_theta     = {K_theta:+.6f} N*m/rad")
print(f"  K_theta_dot = {K_theta_dot:+.6f} N*m/(rad/s)")
print(f"  Torque->Duty= {Torque_to_Duty:.2f} %/(N*m)")
print("=" * 60)
