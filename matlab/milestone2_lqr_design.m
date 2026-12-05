% ====================================================================
%  MATLAB CROSS-VERIFICATION SCRIPT — PHASE 1 SYSTEM DYNAMICS
%  Self-Balancing Robot | Ahamed Raafiq
% ====================================================================
clear; clc; close all;

A = [0.0 1.0 0.0 0.0;
     0.0 0.0 -1.4873356435733094 0.0;
     0.0 0.0 0.0 1.0;
     0.0 0.0 103.85344580836954 0.0];

B = [0.0; 18.997385190073025; 0.0; -445.94242878084833];

Q = diag([5.0, 3.0, 85.0, 12.0]);
R = 0.25;

[K, S, E] = lqr(A, B, Q, R);

disp('=== Computed LQR Gains (MATLAB) ===');
disp(K);
disp('=== Closed-Loop Eigenvalues (MATLAB) ===');
disp(E);
