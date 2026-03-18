
% Inverted Pendulum PID Controller
% Cart-pole system: controls pendulum angle (theta) via horizontal cart force
%
% State vector: [x; x_dot; theta; theta_dot]
%   x     - cart position (m)
%   theta - pendulum angle from vertical (rad), 0 = upright

clear; clc; close all;

%% System Parameters
M   = 1.0;    % cart mass (kg)
m   = 0.2;    % pendulum mass (kg)
L   = 0.5;    % pendulum length to CoM (m)
g   = 9.81;   % gravity (m/s^2)
b   = 0.1;    % cart friction coefficient

%% PID Gains (tuned for stability)
% Linearised model: theta_ddot = (g*(M+m)*theta - u) / (M*L)
% Need Kp > g*(M+m) = 11.77 N/rad for proportional stabilisation
Kp  =  100;
Ki  =    1;
Kd  =   20;

%% Simulation Settings
t_span  = [0, 5];             % simulation time (s)
x0      = [0; 0; 0.1; 0];    % initial state: pendulum nudged 0.1 rad (~5.7 deg)
dt      = 0.001;              % fixed time step for integrator (s)

%% Run Simulation
t       = t_span(1):dt:t_span(2);
N       = length(t);
X       = zeros(4, N);
U       = zeros(1, N);
X(:,1)  = x0;

integral_err = 0;
prev_err     = x0(3);   % theta

for k = 1:N-1
    theta     = X(3, k);
    theta_dot = X(4, k);

    % PID on pendulum angle (setpoint = 0)
    % When theta > 0 (pendulum tilts right), push cart right (u > 0)
    % so u = Kp*theta + Kd*theta_dot, which reduces theta_ddot
    err            = theta;
    integral_err   = integral_err + err * dt;
    derivative_err = theta_dot;

    u = Kp*err + Ki*integral_err + Kd*derivative_err;
    u = max(min(u, 50), -50);   % actuator saturation ±50 N

    U(k)      = u;
    X(:, k+1) = X(:, k) + dt * pendulum_dynamics(X(:, k), u, M, m, L, g, b);
end
U(N) = U(N-1);

%% Plotting
figure('Name', 'Inverted Pendulum PID', 'Position', [100 100 900 700]);

subplot(3,2,1);
plot(t, rad2deg(X(3,:)), 'b', 'LineWidth', 1.5);
yline(0, 'r--'); grid on;
xlabel('Time (s)'); ylabel('Angle (deg)');
title('Pendulum Angle \theta'); ylim([-20 20]);

subplot(3,2,2);
plot(t, rad2deg(X(4,:)), 'b', 'LineWidth', 1.5);
yline(0, 'r--'); grid on;
xlabel('Time (s)'); ylabel('Angular Velocity (deg/s)');
title('Pendulum Angular Velocity');

subplot(3,2,3);
plot(t, X(1,:), 'b', 'LineWidth', 1.5);
yline(0, 'r--'); grid on;
xlabel('Time (s)'); ylabel('Position (m)');
title('Cart Position x');

subplot(3,2,4);
plot(t, X(2,:), 'b', 'LineWidth', 1.5);
yline(0, 'r--'); grid on;
xlabel('Time (s)'); ylabel('Velocity (m/s)');
title('Cart Velocity');

subplot(3,2,5);
plot(t, U, 'r', 'LineWidth', 1.5);
yline(50, 'k:'); yline(-50, 'k:'); grid on;
xlabel('Time (s)'); ylabel('Force (N)');
title('Control Input u (dotted = saturation limits)');

subplot(3,2,6);
theta_sim = X(3,:);
cart_x    = X(1,:);
% Animate last snapshot as a static diagram
hold on; grid on;
idx = round(linspace(1, N, 300));
for i = idx
    cla;
    cx = cart_x(i);
    th = theta_sim(i);
    px = cx + L*sin(th);
    py = L*cos(th);
    rectangle('Position', [cx-0.15, -0.05, 0.3, 0.1], 'Curvature', 0.2, ...
              'FaceColor', [0.3 0.6 1]);
    plot([cx px], [0 py], 'k-', 'LineWidth', 2);
    plot(px, py, 'ro', 'MarkerSize', 10, 'MarkerFaceColor', 'r');
    xlim([-2 2]); ylim([-0.1 0.8]);
    xlabel('x (m)'); title(sprintf('Pendulum t = %.2f s', t(i)));
    drawnow limitrate;
end
title('Pendulum Final Position');

sgtitle(sprintf('Inverted Pendulum PID  (Kp=%.0f, Ki=%.0f, Kd=%.0f)', Kp, Ki, Kd));

fprintf('Simulation complete.\n');
fprintf('Settling angle (final 0.5s RMS): %.4f deg\n', ...
    rad2deg(rms(X(3, end-round(0.5/dt):end))));

%% Nonlinear Dynamics Function
function dX = pendulum_dynamics(X, u, M, m, L, g, b)
    x_dot     = X(2);
    theta     = X(3);
    theta_dot = X(4);

    sin_th = sin(theta);
    cos_th = cos(theta);
    denom  = M + m - m * cos_th^2;

    x_ddot     = (u - b*x_dot + m*L*theta_dot^2*sin_th - m*g*sin_th*cos_th) / denom;
    theta_ddot = (g*sin_th*(M+m) - cos_th*(u - b*x_dot + m*L*theta_dot^2*sin_th)) ...
                 / (L * denom);

    dX = [x_dot; x_ddot; theta_dot; theta_ddot];
end
