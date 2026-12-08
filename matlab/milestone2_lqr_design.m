%% =========================================================================
%% Autonomous Self-Balancing Robot - Milestone 2: Discrete LQR Gain Design
%% Redesign v2: Relative Rotor Coupling & Discrete Synthesis (Ts = 2 ms)
%% =========================================================================
clear; clc; close all;

%% 1. Parameter Dashboard
m_total = 0.7000;    % kg (total assembly mass)
m_w_tot = 0.1000;    % kg (both wheels)
m_body  = 0.6000;    % kg (chassis body)
R_w     = 0.0335;    % m (wheel radius)
h_cog_tot = 0.0900;  % m (measured assembly CoG from ground)

% Body CoG distance from axle
h_cog_body = (m_total * h_cog_tot - m_w_tot * R_w) / m_body;
l = h_cog_body - R_w; % 0.065917 m

% Body Pitch Inertia
h = 0.1800; d = 0.0550;
I_p = (1/12) * m_body * (h^2 + d^2); % kg*m^2
I_w_tot = 2 * (0.5 * (m_w_tot/2) * R_w^2);

% Motor electromechanics & Rotor Inertia
G = 21.3;
eta_g = 0.70;
I_rotor_single = 2.0e-6; % kg*m^2 (nominal prior, subject to SysID)
J_r = 2 * (G^2) * I_rotor_single; % kg*m^2
g = 9.80665;
Ts = 0.002; % 500 Hz

%% 2. Mass Matrix & State-Space Extraction
M11 = m_body + m_w_tot + (I_w_tot + J_r) / (R_w^2);
M12 = m_body * l - (J_r / R_w);
M22 = I_p + m_body * (l^2) + J_r;
M_mat = [M11, M12; M12, M22];
M_inv = inv(M_mat);

mgl = m_body * g * l;

% Continuous state space: x = [x; x_dot; theta; theta_dot]
A_c = [0, 1, 0, 0;
       0, 0, M_inv(1,2)*mgl, 0;
       0, 0, 0, 1;
       0, 0, M_inv(2,2)*mgl, 0];

B_c = [0;
       (M_inv(1,1)/R_w) - M_inv(1,2);
       0;
       (M_inv(2,1)/R_w) - M_inv(2,2)];

C_sens = [1 0 0 0; 0 0 1 0; 0 0 0 1];
D_sens = zeros(3,1);

sys_c = ss(A_c, B_c, C_sens, D_sens);
sys_d = c2d(sys_c, Ts, 'zoh');
A_d = sys_d.A;
B_d = sys_d.B;

%% 3. Bryson's Rule Discrete LQR Design (dlqr)
x_max     = 0.10;
x_dot_max = 0.50;
th_max    = deg2rad(5.0);
th_d_max  = 1.50;
tau_max   = 0.25;

Q = diag([1/(x_max^2), 1/(x_dot_max^2), 1/(th_max^2), 1/(th_d_max^2)]);
R = 1 / (tau_max^2);

[K, S, e_cl] = dlqr(A_d, B_d, Q, R);

fprintf('=====================================================\n');
fprintf(' MATLAB DISCRETE LQR GAIN SYNTHESIS (Ts = 2 ms)\n');
fprintf('=====================================================\n');
fprintf('K_x         = %10.6f N*m/m\n', K(1));
fprintf('K_x_dot     = %10.6f N*m/(m/s)\n', K(2));
fprintf('K_theta     = %10.6f N*m/rad\n', K(3));
fprintf('K_theta_dot = %10.6f N*m/(rad/s)\n', K(4));
fprintf('\nDiscrete Closed-Loop Pole Magnitudes |z|:\n');
for i = 1:length(e_cl)
    fprintf('  Pole %d: |z| = %8.6f  (z = %.4f + %.4fj)\n', i, abs(e_cl(i)), real(e_cl(i)), imag(e_cl(i)));
end
fprintf('=====================================================\n');
