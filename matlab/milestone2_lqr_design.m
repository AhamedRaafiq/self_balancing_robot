%% ========================================================================
%  SELF-BALANCING ROBOT: MATLAB LQR DESIGN & ROBUSTNESS ANALYZER
%  Run this script in Windows MATLAB for Milestone 2 (Phase 6)
%% ========================================================================
clear; clc; close all;

%% 🎛️ 1. USER TUNING & HARDWARE CONFIGURATION DASHBOARD (EDIT HERE)
BODY_MASS_KG              = 0.6000;  % Body mass without wheels [kg]
WHEEL_PAIR_MASS_KG        = 0.1000;  % Both wheels mass (2 x 50g) [kg]
WHEEL_RADIUS_M            = 0.0335;  % 67mm diameter / 2 [m]
COG_HEIGHT_FROM_GROUND_M  = 0.0900;  % CoG height from floor (90mm) [m]
WHEEL_TRACK_WIDTH_M       = 0.1450;  % Track width (145mm) [m]
BODY_PITCH_INERTIA_KGM2   = 0.0018;  % Pitch inertia about CoG [kg*m^2]
GRAVITY_MPS2              = 9.80665; % Gravity [m/s^2]

% LQR Weights (Match or refine Python weights)
Q_POS                     = 5.0;
Q_VEL                     = 3.0;
Q_THETA                   = 85.0;
Q_THETADOT                = 12.0;
R_EFFORT                  = 0.25;

%% ⚙️ 2. STATE-SPACE MODELING
m = BODY_MASS_KG;
M = WHEEL_PAIR_MASS_KG;
R_w = WHEEL_RADIUS_M;
l = COG_HEIGHT_FROM_GROUND_M - R_w; % 0.0565 m (56.5 mm)
I_p = BODY_PITCH_INERTIA_KGM2;
g = GRAVITY_MPS2;

denom = I_p * (M + m) + M * m * (l^2);

A = [0, 1, 0, 0;
     0, 0, -(m^2 * g * l^2)/denom, 0;
     0, 0, 0, 1;
     0, 0, (m * g * l * (M + m))/denom, 0];

B = [0;
     (I_p + m * l^2)/denom;
     0;
     -(m * l)/denom];

C = eye(4);
D = zeros(4, 1);

%% 🧮 3. COMPUTE OPTIMAL LQR GAINS & STABILITY MARGINS
Q = diag([Q_POS, Q_VEL, Q_THETA, Q_THETADOT]);
R = R_EFFORT;

[K, S, E] = lqr(A, B, Q, R);

fprintf('\n========================================\n');
fprintf(' MATLAB LQR OPTIMAL GAINS:\n');
fprintf(' K_pos      = %10.6f\n', K(1));
fprintf(' K_vel      = %10.6f\n', K(2));
fprintf(' K_theta    = %10.6f\n', K(3));
fprintf(' K_thetadot = %10.6f\n', K(4));
fprintf('========================================\n');

%% 📈 4. PLOT INITIAL PUSH RECOVERY & GAIN/PHASE MARGINS
sys_cl = ss(A - B*K, B, C, D);

% Simulate recovery from a 10-degree initial tilt
x0 = [0; 0; deg2rad(10); 0];
figure('Name', 'LQR Push Recovery Simulation');
initial(sys_cl, x0, 4);
grid on;
title('Closed-Loop Recovery from 10^\circ Pitch Disturbance');

% Open-loop stability margins at the plant input
figure('Name', 'LQR Gain and Phase Margins');
loop_transfer = ss(A, B, K, 0);
margin(loop_transfer);
grid on;

%% 💾 5. EXPORT GAINS TO SHARED DATA FOLDER FOR UBUNTU
out_file = fullfile('..', 'data', 'matlab_gains.csv');
writematrix(K, out_file);
fprintf('[+] Exported K matrix to: %s\n', out_file);
