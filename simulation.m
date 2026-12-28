function demo_live_spring_drive()
%% BONUS DEMO: High-FPS Live Spring Drive Electromagnetic Speed Regulator
% Optimized for MATLAB HG2 (No legend redraws, no per-frame TeX parsing, 25 FPS real-time)
close all;

% 1. System & Controller Parameters (identical to main.m)
p.J = 0.01; p.b = 0.1; p.Kt = 0.01; p.Ke = 0.01; p.R = 1.0; p.L = 0.5;
p.Kp = 25.0; p.Ki = 50.0;
p.vc0 = 15.0; p.umin = -15.0; p.umax = 15.0;

dt = 0.005;            % Forward Euler step (stable: h < 0.2 s)
steps_per_frame = 8;   % 8 * 0.005 s = 0.04 s per frame (25 FPS = 1x real-time)
omega_nom = 2*pi / 10; % Visual nominal dial speed (1 rev / 10 s)

% Simulation States
x = [0; 0; 0]; % [d_omega; d_i; int_e]
theta_ref  = 0;
theta_rot  = 0;
t_sim      = 0;
frame_cnt  = 0;
pi_on      = true;
const_dist = false;
pulse_end  = -1;

% Fixed-Axis Rolling Buffer (last 6 seconds at 25 FPS = 150 points)
N_buf  = 150;
t_rel  = linspace(-6, 0, N_buf);
w_buf  = zeros(1, N_buf);
vc_buf = p.vc0 * ones(1, N_buf);

% 2. Build Figure Window
fig = figure('Name', 'Live Spring Drive Electromagnetic Brake Simulator', ...
    'Color', 'w', 'Position', [80 80 1080 560], ...
    'CloseRequestFcn', @onClose);

% Left Panel: Watch Dial & Brake Coil
ax_dial = subplot(2, 2, [1 3]);
hold(ax_dial, 'on'); axis(ax_dial, 'equal'); axis(ax_dial, 'off');
set(ax_dial, 'XLim', [-1.35 1.35], 'YLim', [-1.48 1.35], ...
    'XLimMode', 'manual', 'YLimMode', 'manual');
title(ax_dial, 'Spring Drive Dial & Electromagnetic Brake', ...
    'FontSize', 12, 'FontWeight', 'bold', 'Interpreter', 'none');

% Static dummy lines ONLY for legend (prevents legend redraws on every frame!)
d1 = plot(ax_dial, nan, nan, 'k--', 'LineWidth', 2.0);
d2 = plot(ax_dial, nan, nan, 'b-',  'LineWidth', 3.0);
d3 = plot(ax_dial, nan, nan, 'r-',  'LineWidth', 6.0);
legend(ax_dial, [d1, d2, d3], {'Quartz Ref.', 'Mechanical Rotor', 'EM Brake Coil'}, ...
    'Location', 'northoutside', 'Orientation', 'horizontal', 'AutoUpdate', 'off');

% Static Dial Geometry
ang = linspace(0, 2*pi, 64);
h_coil = plot(ax_dial, 1.12*cos(ang), 1.12*sin(ang), 'LineWidth', 11, 'Color', [0.65 0.65 0.65]);
plot(ax_dial, cos(ang), sin(ang), 'k', 'LineWidth', 1.5);
for k = 0:11
    a = k * pi/6;
    line(ax_dial, [0.88*cos(a) cos(a)], [0.88*sin(a) sin(a)], 'Color', 'k', 'LineWidth', 1.2);
end

% Animated Hands (line is lighter than plot)
h_ref = line(ax_dial, [0 0], [0 0.85], 'Color', 'k', 'LineStyle', '--', 'LineWidth', 2.0);
h_rot = line(ax_dial, [0 0], [0 0.78], 'Color', 'b', 'LineStyle', '-',  'LineWidth', 3.2);
plot(ax_dial, 0, 0, 'ko', 'MarkerFaceColor', 'k', 'MarkerSize', 7);

% Plain text readout (Interpreter = 'none' avoids TeX layout lag)
h_txt = text(ax_dial, 0, -1.33, 'dw: +0.000 rad/s | Brake vc:  15.0 V | Phase: +0.0 deg', ...
    'HorizontalAlignment', 'center', 'FontSize', 9.5, 'FontWeight', 'bold', ...
    'FontName', 'FixedWidth', 'Interpreter', 'none');

% Right-Top Panel: Speed Deviation
ax_w = subplot(2, 2, 2);
hold(ax_w, 'on'); grid(ax_w, 'on');
set(ax_w, 'XLim', [-6 0], 'YLim', [-0.5 2.0], 'XLimMode', 'manual', 'YLimMode', 'manual');
line(ax_w, [-6 0], [0 0], 'Color', [0.3 0.3 0.3], 'LineStyle', '--');
h_w = line(ax_w, t_rel, w_buf, 'Color', 'b', 'LineWidth', 1.8);
title(ax_w, 'Angular Speed Deviation dw(t)', 'Interpreter', 'none');
ylabel(ax_w, 'rad/s', 'Interpreter', 'none');

% Right-Bottom Panel: Brake Voltage
ax_vc = subplot(2, 2, 4);
hold(ax_vc, 'on'); grid(ax_vc, 'on');
set(ax_vc, 'XLim', [-6 0], 'YLim', [-2 33], 'XLimMode', 'manual', 'YLimMode', 'manual');
line(ax_vc, [-6 0], [15 15], 'Color', [0.4 0.4 0.4], 'LineStyle', ':');
line(ax_vc, [-6 0], [30 30], 'Color', 'r', 'LineStyle', '--');
line(ax_vc, [-6 0], [0  0],  'Color', 'b', 'LineStyle', '--');
h_vc = line(ax_vc, t_rel, vc_buf, 'Color', 'r', 'LineWidth', 1.8);
title(ax_vc, 'Brake Coil Voltage vc(t)  [Nominal: 15 V | Bounds: 0 - 30 V]', 'Interpreter', 'none');
xlabel(ax_vc, 'Time Relative to Now (s)', 'Interpreter', 'none');
ylabel(ax_vc, 'Voltage [V]', 'Interpreter', 'none');

% Interactive Buttons
uicontrol(fig, 'Style', 'togglebutton', 'Value', 1, 'String', 'PI Controller: ON', ...
    'Units', 'normalized', 'Position', [0.05 0.02 0.17 0.055], 'FontSize', 9, ...
    'BackgroundColor', [0.8 0.95 0.8], 'Callback', @togglePI);

uicontrol(fig, 'Style', 'togglebutton', 'String', 'Const. Dist. (+0.05 N*m)', ...
    'Units', 'normalized', 'Position', [0.24 0.02 0.21 0.055], 'FontSize', 9, ...
    'Callback', @toggleDist);

uicontrol(fig, 'Style', 'pushbutton', 'String', 'Magnetic Impulse (1 s)', ...
    'Units', 'normalized', 'Position', [0.47 0.02 0.20 0.055], 'FontSize', 9, ...
    'BackgroundColor', [1 0.85 0.85], 'Callback', @triggerPulse);

uicontrol(fig, 'Style', 'pushbutton', 'String', 'Sync / Reset Phase', ...
    'Units', 'normalized', 'Position', [0.69 0.02 0.16 0.055], 'FontSize', 9, ...
    'Callback', @resetPhase);

% 3. Start Non-Blocking Real-Time Timer (25 FPS)
tmr = timer('ExecutionMode', 'fixedRate', ...
            'BusyMode', 'drop', ...
            'Period', 0.04, ...
            'TimerFcn', @stepSim);
start(tmr);

    %% --- NESTED CALLBACKS ---
    function stepSim(~, ~)
        if ~isvalid(fig), return; end

        % Advance Physics (Forward Euler)
        for k = 1:steps_per_frame
            d_now = 0;
            if const_dist, d_now = d_now + 0.05; end
            if t_sim < pulse_end, d_now = d_now + 0.18; end

            w = x(1); i_c = x(2); int_e = x(3);
            e = -w;

            if pi_on
                u = min(max(p.Kp * e + p.Ki * int_e, p.umin), p.umax);
                d_int = e;
            else
                u = 0;
                d_int = 0;
                x(3) = 0;
            end

            dw = (-p.b*w - p.Kt*i_c + d_now) / p.J;
            di = (p.Ke*w - p.R*i_c - u) / p.L;
            x = x + dt * [dw; di; d_int];

            theta_ref = theta_ref + omega_nom * dt;
            theta_rot = theta_rot + (omega_nom + x(1)) * dt;
            t_sim = t_sim + dt;
        end

        vc = p.vc0 - u;

        % Shift Buffers
        w_buf(1:end-1)  = w_buf(2:end);  w_buf(end)  = x(1);
        vc_buf(1:end-1) = vc_buf(2:end); vc_buf(end) = vc;

        % Update Dial Hands
        a_ref = pi/2 - theta_ref;
        a_rot = pi/2 - theta_rot;
        h_ref.XData = [0 0.85*cos(a_ref)];
        h_ref.YData = [0 0.85*sin(a_ref)];
        h_rot.XData = [0 0.78*cos(a_rot)];
        h_rot.YData = [0 0.78*sin(a_rot)];

        % Update Brake Coil Color
        if vc >= 15
            inten = min((vc - 15) / 15, 1);
            h_coil.Color = [0.65 + 0.35*inten, 0.65*(1-inten), 0.65*(1-inten)];
        else
            inten = min((15 - vc) / 15, 1);
            h_coil.Color = [0.65*(1-inten), 0.65*(1-0.2*inten), 0.65 + 0.35*inten];
        end

        % Update Plots
        h_w.YData  = w_buf;
        h_vc.YData = vc_buf;

        % Update Text Readout at 5 Hz (every 5th frame)
        frame_cnt = frame_cnt + 1;
        if mod(frame_cnt, 5) == 0
            phase_deg = rad2deg(theta_rot - theta_ref);
            h_txt.String = sprintf('dw: %+.3f rad/s | Brake vc: %5.1f V | Phase: %+.1f deg', ...
                x(1), vc, phase_deg);
        end
    end

    function togglePI(src, ~)
        pi_on = logical(src.Value);
        if pi_on
            src.String = 'PI Controller: ON';
            src.BackgroundColor = [0.8 0.95 0.8];
        else
            src.String = 'PI Controller: OFF';
            src.BackgroundColor = [0.95 0.85 0.6];
        end
    end

    function toggleDist(src, ~)
        const_dist = logical(src.Value);
    end

    function triggerPulse(~, ~)
        pulse_end = t_sim + 1.0;
    end

    function resetPhase(~, ~)
        theta_rot = theta_ref;
    end

    function onClose(~, ~)
        if exist('tmr', 'var') && isvalid(tmr)
            stop(tmr);
            delete(tmr);
        end
        delete(fig);
    end
end


