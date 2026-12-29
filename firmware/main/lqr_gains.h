#pragma once

// Discrete DARE LQR Gains (Ts = 2.0 ms / 500 Hz, Mass = 0.900 kg, Gear Ratio = 21.3:1)
#define LQR_K_X                     (-0.056245f) // N*m / m
#define LQR_K_V                     (-0.265282f) // N*m / (m/s)
#define LQR_K_THETA                 (-2.738086f) // N*m / rad
#define LQR_K_THETA_DOT             (-0.521224f) // N*m / (rad/s)
#define LQR_TORQUE_TO_DUTY_FACTOR   (323.6925f)  // % Duty / (N*m)
#define MAX_LQR_DUTY_PCT            40.0f
