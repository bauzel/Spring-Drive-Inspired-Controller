%% CONTROL SYSTEMS PROJECT: SEİKO Spring Drive-Inspired Electromagnetic Speed Regulator
clear; clc; close all;


script_dir = fileparts(mfilename('fullpath'));
if isempty(script_dir)
    script_dir = pwd;
end
fig_dir = fullfile(script_dir, 'figures');
if ~isfolder(fig_dir)
    mkdir(fig_dir);
end

%% 1. PLANT MODEL, STATE-SPACE, EIGENVALUES & TRANSFER FUNCTIONS (Req. 1)
p.J  = 0.01;   % Rotor moment of inertia [kg*m^2]
p.b  = 0.1;    % Viscous friction coefficient [N*m*s/rad]
p.Kt = 0.01;   % Electromagnetic brake torque constant [N*m/A]
p.Ke = 0.01;   % Back-EMF constant [V*s/rad]
p.R  = 1.0;    % Brake coil resistance [Ohm]
p.L  = 0.5;    % Brake coil inductance [H]

A  = [-p.b/p.J, -p.Kt/p.J;
       p.Ke/p.L, -p.R/p.L];
B  = [0; -1/p.L];
Bd = [1/p.J; 0];
C  = [1, 0];
D  = 0;

sys_ss = ss(A, B, C, D);
Gp = tf(sys_ss);
Gd = tf(ss(A, Bd, C, D));

eig_A   = eig(A);
dc_gain = dcgain(Gp);

fprintf('================ 1. OPEN-LOOP PLANT ANALYSIS ================\n');
disp('State Matrix A:'); disp(A);
fprintf('Eigenvalues (Poles): %.4f, %.4f (Asymptotically Stable, Overdamped)\n', eig_A(1), eig_A(2));
fprintf('Open-Loop DC Gain:   %.4f (rad/s)/V\n\n', dc_gain);

%% 2. ROOT LOCUS PI CONTROLLER DESIGN (Req. 2)
zc   = 2.0;
p.Kp = 25.0;
p.Ki = p.Kp * zc;

C_rl   = pid(p.Kp, p.Ki);
L_base = tf([1 zc], [1 0]) * Gp;
T_rl   = feedback(C_rl * Gp, 1);
U_rl   = feedback(C_rl, Gp);

cl_poles = pole(T_rl);
[~, zeta_rl] = damp(T_rl);
[~, pm_rl]   = margin(C_rl * Gp);

fig1 = figure('Name', 'Fig 1: Root Locus', 'Color', 'w', 'Position', [100 100 650 420]);
rlocus(L_base); hold on;
sgrid([0.6 0.8], []);
plot(real(cl_poles), imag(cl_poles), 'rp', 'MarkerSize', 10, 'MarkerFaceColor', 'r');
xlim([-12 1]); ylim([-10 10]); grid on;
title('Root Locus of PI-Controlled Electromagnetic Regulator (z_c = 2)');
legend('Root Locus', 'Selected Closed-Loop Poles (K_p = 25, \zeta = 0.707)', 'Location', 'northwest');
print(fig1, fullfile(fig_dir, 'fig1_root_locus.png'), '-dpng', '-r300');

%% 3 & 5. STEP RESPONSE, CONTROL EFFORT & ACTUATOR SATURATION (Req. 3 & 5)
p.umin = -15.0;
p.umax =  15.0;

opts   = odeset('RelTol', 1e-6, 'AbsTol', 1e-8);
tspan  = [0 2.5];
x0     = [0; 0; 0];
r_step = @(t) 1.0;
d_zero = @(t) 0.0;

[t_unsat, x_unsat] = ode45(@(t,x) cl_ode(t, x, p, r_step, d_zero, false), tspan, x0, opts);
[t_sat,   x_sat]   = ode45(@(t,x) cl_ode(t, x, p, r_step, d_zero, true),  tspan, x0, opts);

u_unsat = p.Kp * (1 - x_unsat(:,1)) + p.Ki * x_unsat(:,3);
u_sat   = min(max(p.Kp * (1 - x_sat(:,1)) + p.Ki * x_sat(:,3), p.umin), p.umax);

info_unsat = stepinfo(x_unsat(:,1), t_unsat, 1);
info_sat   = stepinfo(x_sat(:,1),   t_sat,   1);

fig2 = figure('Name', 'Fig 2: Saturation Analysis', 'Color', 'w', 'Position', [150 100 680 500]);
subplot(2,1,1);
plot(t_unsat, x_unsat(:,1), 'b-', 'LineWidth', 1.8); hold on;
plot(t_sat,   x_sat(:,1),   'r--', 'LineWidth', 1.8);
yline(1.0, 'k:', 'Reference'); grid on;
title('Closed-Loop Unit Step Response: Unsaturated vs. Saturated');
ylabel('\Delta\omega (rad/s)');
legend('Unsaturated (Linear)', 'Saturated (\pm15 V)', 'Location', 'southeast');

subplot(2,1,2);
plot(t_unsat, u_unsat, 'b-', 'LineWidth', 1.6); hold on;
plot(t_sat,   u_sat,   'r--', 'LineWidth', 1.8);
yline(p.umax, 'k--', 'Upper Bound (+15 V)');
yline(p.umin, 'k--', 'Lower Bound (-15 V)');
grid on; ylim([-18 30]);
title('Plant Control Input u(t) = -\Delta v_c(t) with Actuator Bounds');
xlabel('Time (s)'); ylabel('Control Voltage u(t) [V]');
legend('Unsaturated u(t)', 'Saturated u(t)', 'Location', 'northeast');
print(fig2, fullfile(fig_dir, 'fig2_saturation_step.png'), '-dpng', '-r300');

%% 4. EXTERNAL MAGNETIC DISTURBANCE TEST (Req. 4)
r_zero = @(t) 0.0;
d_step = @(t) 0.05 * (t >= 0.5);

[t_d, x_d] = ode45(@(t,x) cl_ode(t, x, p, r_zero, d_step, true), [0 3.0], x0, opts);
u_d = min(max(p.Kp * (0 - x_d(:,1)) + p.Ki * x_d(:,3), p.umin), p.umax);

fig3 = figure('Name', 'Fig 3: Disturbance Rejection', 'Color', 'w', 'Position', [200 100 680 500]);
subplot(2,1,1);
plot(t_d, x_d(:,1), 'b-', 'LineWidth', 1.8); hold on;
xline(0.5, 'k--', 'Disturbance Onset'); grid on;
title('Speed Deviation under External Magnetic Torque (d = +0.05 N\cdotm @ t = 0.5 s)');
ylabel('\Delta\omega (rad/s)');

subplot(2,1,2);
plot(t_d, -u_d, 'm-', 'LineWidth', 1.8); hold on;
xline(0.5, 'k--'); grid on;
title('Electromagnetic Brake Voltage Response (\Delta v_c = -u)');
xlabel('Time (s)'); ylabel('\Delta v_c [V]');
print(fig3, fullfile(fig_dir, 'fig3_disturbance.png'), '-dpng', '-r300');

%% 6. COMPARISON CONTROLLER: MATLAB PID TUNER (Req. 6)
[C_tune, ~] = pidtune(Gp, 'PI');
T_tune = feedback(C_tune * Gp, 1);
U_tune = feedback(C_tune, Gp);

info_tune = stepinfo(T_tune);
[~, zeta_tune] = damp(T_tune);
[~, pm_tune]   = margin(C_tune * Gp);

t_cmp = 0:0.005:2.5;
[y_rl_c, ~]   = step(T_rl, t_cmp);   [u_rl_c, ~]   = step(U_rl, t_cmp);
[y_tune_c, ~] = step(T_tune, t_cmp); [u_tune_c, ~] = step(U_tune, t_cmp);

fig4 = figure('Name', 'Fig 4: PID Tuner Comparison', 'Color', 'w', 'Position', [250 100 680 500]);
subplot(2,1,1);
plot(t_cmp, y_rl_c,   'b-',  'LineWidth', 1.8); hold on;
plot(t_cmp, y_tune_c, 'g--', 'LineWidth', 1.8);
yline(1.0, 'k:'); grid on;
title('Controller Comparison: Root Locus PI vs. MATLAB PID Tuner');
ylabel('\Delta\omega (rad/s)');
legend(sprintf('Root Locus PI (K_p=%.1f, K_i=%.1f)', C_rl.Kp, C_rl.Ki), ...
       sprintf('PID Tuner PI (K_p=%.2f, K_i=%.2f)', C_tune.Kp, C_tune.Ki), 'Location', 'southeast');

subplot(2,1,2);
plot(t_cmp, u_rl_c,   'b-',  'LineWidth', 1.8); hold on;
plot(t_cmp, u_tune_c, 'g--', 'LineWidth', 1.8);
grid on;
title('Control Effort Comparison (Linear)');
xlabel('Time (s)'); ylabel('u(t) [V]');
legend('Root Locus PI', 'PID Tuner PI', 'Location', 'northeast');
print(fig4, fullfile(fig_dir, 'fig4_pidtuner_comparison.png'), '-dpng', '-r300');

%% OPTIONAL NUMERICAL EXERCISE: FORWARD EULER vs. ODE45
opts_ref = odeset('RelTol', 1e-8, 'AbsTol', 1e-10);
[t_ode, x_ode] = ode45(@(t,x) cl_ode(t, x, p, r_step, d_zero, false), [0 2.5], x0, opts_ref);
[t_e1,  x_e1]  = forward_euler(@(t,x) cl_ode(t, x, p, r_step, d_zero, false), 0.05,  2.5, x0);
[t_e2,  x_e2]  = forward_euler(@(t,x) cl_ode(t, x, p, r_step, d_zero, false), 0.005, 2.5, x0);

err_e1 = max(abs(x_e1(:,1) - interp1(t_ode, x_ode(:,1), t_e1)));
err_e2 = max(abs(x_e2(:,1) - interp1(t_ode, x_ode(:,1), t_e2)));

fig5 = figure('Name', 'Fig 5: Forward Euler', 'Color', 'w', 'Position', [300 100 650 400]);
plot(t_ode, x_ode(:,1), 'k-',   'LineWidth', 2.0); hold on;
plot(t_e1,  x_e1(:,1),  'r--o', 'LineWidth', 1.2, 'MarkerSize', 3);
plot(t_e2,  x_e2(:,1),  'b:',   'LineWidth', 2.0);
grid on;
title('Closed-Loop Numerical Integration: Forward Euler vs. ode45 (h_{max} = 0.2 s)');
xlabel('Time (s)'); ylabel('\Delta\omega (rad/s)');
legend('ode45 (Reference)', ...
       sprintf('Forward Euler (h = 0.050 s, Max Err = %.4f)', err_e1), ...
       sprintf('Forward Euler (h = 0.005 s, Max Err = %.4f)', err_e2), 'Location', 'southeast');
print(fig5, fullfile(fig_dir, 'fig5_forward_euler.png'), '-dpng', '-r300');

%% SUMMARY TABLE IN COMMAND WINDOW
fprintf('================ PERFORMANCE SUMMARY TABLE ================\n');
fprintf('%-22s | %-9s | %-9s | %-8s | %-6s | %-8s\n', 'Controller', 'Rise (s)', 'Settl.(s)', 'OS (%)', 'zeta', 'u_max(V)');
fprintf('--------------------------------------------------------------------------\n');
fprintf('%-22s | %9.3f | %9.3f | %8.2f | %6.3f | %8.2f\n', 'Root Locus PI (Linear)', info_unsat.RiseTime, info_unsat.SettlingTime, info_unsat.Overshoot, min(zeta_rl), max(u_unsat));
fprintf('%-22s | %9.3f | %9.3f | %8.2f | %6s | %8.2f\n', 'Root Locus PI (Sat)',    info_sat.RiseTime,   info_sat.SettlingTime,   info_sat.Overshoot,   'N/A',         max(u_sat));
fprintf('%-22s | %9.3f | %9.3f | %8.2f | %6.3f | %8.2f\n', 'MATLAB PID Tuner PI',    info_tune.RiseTime,  info_tune.SettlingTime,  info_tune.Overshoot,  min(zeta_tune), max(abs(u_tune_c)));
fprintf('--------------------------------------------------------------------------\n');
fprintf('Disturbance Peak Dev.: %.4f rad/s | Steady-State Dev.: %.4f rad/s | d_vc_ss: %+.2f V\n', max(abs(x_d(:,1))), x_d(end,1), -u_d(end));
fprintf('Forward Euler Errors : h=0.05s -> %.4f rad/s | h=0.005s -> %.4f rad/s\n', err_e1, err_e2);
fprintf('All 5 figures exported to: %s\n', fig_dir);

%% LOCAL FUNCTIONS
function dx = cl_ode(t, x, p, r_fun, d_fun, use_sat)
    w = x(1); i_c = x(2); int_e = x(3);
    e = r_fun(t) - w;
    u = p.Kp * e + p.Ki * int_e;
    if use_sat
        u = min(max(u, p.umin), p.umax);
    end
    d = d_fun(t);
    dw = (-p.b*w - p.Kt*i_c + d) / p.J;
    di = (p.Ke*w - p.R*i_c - u) / p.L;
    dx = [dw; di; e];
end

function [t, x] = forward_euler(f, h, T_end, x0)
    t = (0:h:T_end)';
    N = length(t);
    x = zeros(N, length(x0));
    x(1,:) = x0';
    for k = 1:N-1
        x(k+1,:) = x(k,:) + h * f(t(k), x(k,:)')';
    end
end

