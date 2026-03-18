% Build Inverted Pendulum PID Simulink Block Diagram
% Creates and simulates a closed-loop Simulink model programmatically.
%
% Control law:  u = Kp*theta + Kd*theta_dot  (positive feedback of angle)
% This is required for the inverted pendulum: when theta > 0, push cart
% forward (u > 0) to generate a restoring torque.

clear; clc;

%% System Parameters
M = 1.0;   % cart mass (kg)
m = 0.2;   % pendulum mass (kg)
L = 0.5;   % pendulum length (m)
g = 9.81;  % gravity (m/s^2)
b = 0.1;   % cart friction

%% PID Gains (matching inverted_pendulum_pid.m)
Kp = 100;
Ki = 1;
Kd = 20;
N  = 100;   % derivative filter coefficient

%% Linearised State-Space Plant
% States: [x; x_dot; theta; theta_dot]
% Outputs: [x; theta]
A = [0,       1,          0,                   0;
     0,      -b/M,       -m*g/M,               0;
     0,       0,          0,                   1;
     0,       b/(M*L),   (M+m)*g/(M*L),        0];
B = [0;  1/M;  0;  -1/(M*L)];
C = [1, 0, 0, 0;
     0, 0, 1, 0];    % outputs: x, theta
D = [0; 0];
x0 = [0; 0; 0.1; 0]; % initial: pendulum nudged 0.1 rad

%% Build Simulink Model
mdl = 'inverted_pendulum_simulink';
if bdIsLoaded(mdl), close_system(mdl, 0); end
new_system(mdl);
open_system(mdl);

% ---- Blocks ----
% Reference (theta_ref = 0)
add_block('simulink/Sources/Constant', [mdl '/theta_ref'], ...
    'Value', '0', ...
    'Position', [40, 178, 80, 202]);

% Sum: e = ref + theta  (positive feedback — needed for unstable plant)
add_block('simulink/Math Operations/Sum', [mdl '/Sum'], ...
    'Inputs', '++', ...
    'Position', [125, 172, 155, 208]);

% PID Controller
add_block('simulink/Continuous/PID Controller', [mdl '/PID'], ...
    'P', num2str(Kp), 'I', num2str(Ki), 'D', num2str(Kd), 'N', num2str(N), ...
    'Position', [200, 165, 320, 215]);

% Saturation (actuator limits ±50 N)
add_block('simulink/Discontinuities/Saturation', [mdl '/Saturation'], ...
    'UpperLimit', '50', 'LowerLimit', '-50', ...
    'Position', [365, 172, 415, 208]);

% Plant: linearised state-space
add_block('simulink/Continuous/State-Space', [mdl '/Plant'], ...
    'A', mat2str(A, 6), ...
    'B', mat2str(B, 6), ...
    'C', mat2str(C, 6), ...
    'D', mat2str(D, 6), ...
    'X0', mat2str(x0), ...
    'Position', [460, 162, 575, 218]);

% Demux → split x and theta outputs
add_block('simulink/Signal Routing/Demux', [mdl '/Demux'], ...
    'Outputs', '2', ...
    'Position', [615, 168, 620, 212]);

% Scopes
add_block('simulink/Sinks/Scope', [mdl '/Scope_theta'], ...
    'Position', [665, 168, 700, 193]);
add_block('simulink/Sinks/Scope', [mdl '/Scope_x'], ...
    'Position', [665, 203, 700, 228]);

% To Workspace blocks for post-processing
add_block('simulink/Sinks/To Workspace', [mdl '/theta_out'], ...
    'VariableName', 'theta_sim', 'MaxDataPoints', 'inf', 'SaveFormat', 'Array', ...
    'Position', [665, 235, 730, 255]);
add_block('simulink/Sinks/To Workspace', [mdl '/x_out'], ...
    'VariableName', 'x_sim', 'MaxDataPoints', 'inf', 'SaveFormat', 'Array', ...
    'Position', [665, 260, 730, 280]);

% ---- Connections ----
add_line(mdl, 'theta_ref/1',  'Sum/1',         'autorouting', 'on');
add_line(mdl, 'Sum/1',        'PID/1',          'autorouting', 'on');
add_line(mdl, 'PID/1',        'Saturation/1',   'autorouting', 'on');
add_line(mdl, 'Saturation/1', 'Plant/1',        'autorouting', 'on');
add_line(mdl, 'Plant/1',      'Demux/1',        'autorouting', 'on');
add_line(mdl, 'Demux/1',      'Scope_x/1',      'autorouting', 'on');
add_line(mdl, 'Demux/2',      'Scope_theta/1',  'autorouting', 'on');
add_line(mdl, 'Demux/1',      'x_out/1',        'autorouting', 'on');
add_line(mdl, 'Demux/2',      'theta_out/1',    'autorouting', 'on');

% Feedback: theta → Sum input 2
add_line(mdl, 'Demux/2', 'Sum/2', 'autorouting', 'on');

% ---- Simulation Settings ----
set_param(mdl, 'StopTime', '5', 'Solver', 'ode45', 'RelTol', '1e-6');

% ---- Save ----
save_path = fullfile('C:\Users\mattp\pendulum_PID', 'inverted_pendulum_simulink.slx');
save_system(mdl, save_path);
fprintf('Model saved: %s\n', save_path);

% ---- Simulate ----
fprintf('Running simulation...\n');
out = sim(mdl);

% ---- Plot Results ----
t = out.tout;
theta = out.theta_sim;
x     = out.x_sim;

figure('Name', 'Simulink PID Results', 'Position', [100 100 800 500]);

subplot(2,1,1);
plot(t, rad2deg(theta), 'b', 'LineWidth', 1.5);
yline(0, 'r--'); grid on;
xlabel('Time (s)'); ylabel('Angle (deg)');
title('Pendulum Angle \theta (Simulink)');

subplot(2,1,2);
plot(t, x, 'b', 'LineWidth', 1.5);
yline(0, 'r--'); grid on;
xlabel('Time (s)'); ylabel('Position (m)');
title('Cart Position x (Simulink)');

sgtitle(sprintf('Inverted Pendulum PID — Kp=%d, Ki=%d, Kd=%d', Kp, Ki, Kd));
tail_idx = t >= (t(end) - 0.5);
fprintf('Done. Settling angle RMS (final 0.5s): %.4f deg\n', ...
    rad2deg(rms(theta(tail_idx))));
