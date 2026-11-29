
%%  LAB 2 – Torsional Spring-Mass-Damper System
%  Preparation Script (Tasks 1.1 – 1.4)

clc; clear; close all;

% Set LaTeX as the default interpreter to correctly render \varphi and \omega symbols
set(groot, 'defaultTextInterpreter', 'latex');
set(groot, 'defaultLegendInterpreter', 'latex');
set(groot, 'defaultAxesTickLabelInterpreter', 'latex');


%%  1.1 & 1.4 SYSTEM PARAMETERS & MATRIX INITIALIZATION

% Given system parameters
J1 = 2e-3;   J2 = 0.4e-3;   J3 = 0.3e-3;  % Moments of inertia [kgm^2]
d1 = 8e-3;   d2 = 7.5e-3;   d3 = 7.5e-3;  % Damping coefficients [Nm*s/rad]
k12 = 1.5;   k23 = 1.5;                   % Torsional spring constants [Nm/rad]

% Correctly ordered State-Space Matrices for x = [phi1; phi2; phi3; w1; w2; w3]
A = [     0            0            0            1            0            0;
          0            0            0            0            1            0;
          0            0            0            0            0            1;
      -k12/J1       k12/J1          0         -d1/J1          0            0;
       k12/J2  -(k12+k23)/J2     k23/J2          0         -d2/J2          0;
          0         k23/J3      -k23/J3          0            0         -d3/J3 ];

B = [0; 0; 0; 1/J1; 0; 0]; % Input torque on Mass 1
C = [0 0 1 0 0 0];          % Output y = phi3
D = 0;

sys = ss(A, B, C, D);

% Disturbance Matrix F for z = [T_z1; T_z2; T_z3]
F = [ 0      0      0;
      0      0      0;
      0      0      0;
      1/J1   0      0;
      0      1/J2   0;
      0      0      1/J3 ];


%%  1.2 STRUCTURAL PROPERTIES ANALYSIS


fprintf('1.2 STRUCTURAL PROPERTIES ANALYSIS\n');


% a) Stability Analysis
system_poles = eig(A);
fprintf('\nEigenvalues of matrix A:\n');
disp(system_poles);

% b) Controllability and Observability
Co = ctrb(A, B);
Ob = obsv(A, C);

fprintf('Rank of Controllability Matrix (Co): %d (Full Rank = 6)\n', rank(Co));
fprintf('Rank of Observability Matrix (Ob):   %d (Full Rank = 6)\n', rank(Ob));


%%  1.3(a) INITIAL CONDITION RESPONSES SIMULATION & PLOTS

t = 0:0.001:1;             % Simulation time duration with high resolution
u_zero = zeros(size(t));   % No input torque applied

% Simulate Case 1: phi1(0) = 0.05 rad
x0_1 = [0.05; 0; 0; 0; 0; 0];
[~, ~, x1] = lsim(sys, u_zero, t, x0_1);

% Simulate Case 2: phi2(0) = 0.05 rad
x0_2 = [0; 0.05; 0; 0; 0; 0];
[~, ~, x2] = lsim(sys, u_zero, t, x0_2);

% Simulate Case 3: phi3(0) = 0.05 rad
x0_3 = [0; 0; 0.05; 0; 0; 0];
[~, ~, x3] = lsim(sys, u_zero, t, x0_3);

cases_x = {x1, x2, x3};
titles_phi = {'Initial Condition Response - Case 1 ($\varphi_1(0) = 0.05$ rad)', ...
              'Initial Condition Response - Case 2 ($\varphi_2(0) = 0.05$ rad)', ...
              'Initial Condition Response - Case 3 ($\varphi_3(0) = 0.05$ rad)'};

for i = 1:3
    figure('Name', sprintf('1.3(a) Initial Condition Case %d', i), 'NumberTitle', 'off');
    
    % Subplot 1: Displacements
    subplot(2,1,1);
    plot(t, cases_x{i}(:, 1:3), 'LineWidth', 1.5);
    xlabel('Time $t$ [s]'); ylabel('Angular Displacement $\varphi_i$ [rad]');
    legend('$\varphi_1$', '$\varphi_2$', '$\varphi_3$', 'Location', 'northeast');
    title(titles_phi{i});
    grid on;
    
    % Subplot 2: Velocities
    subplot(2,1,2);
    plot(t, cases_x{i}(:, 4:6), 'LineWidth', 1.5);
    xlabel('Time $t$ [s]'); ylabel('Angular Speed $\omega_i$ [rad/s]');
    legend('$\omega_1$', '$\omega_2$', '$\omega_3$', 'Location', 'northeast');
    title(sprintf('Angular Velocities - Case %d', i), 'Interpreter', 'none');
    grid on;
end


%%  1.3(b) STEP RESPONSE TO INPUT u = 10 Nm


u_step = 10 * ones(size(t)); % Step input u = 10 Nm
x0_zero = zeros(6,1);
[~, ~, x_step] = lsim(sys, u_step, t, x0_zero);

figure('Name', '1.3(b) Step Input Response', 'NumberTitle', 'off');

% Subplot 1: Displacements
subplot(2,1,1);
plot(t, x_step(:, 1:3), 'LineWidth', 1.5);
xlabel('Time $t$ [s]'); ylabel('Angular Displacement $\varphi_i$ [rad]');
legend('$\varphi_1$', '$\varphi_2$', '$\varphi_3$', 'Location', 'southeast');
title('Angular Displacements - Step Input $u = 10$ Nm');
grid on;

% Subplot 2: Velocities
subplot(2,1,2);
plot(t, x_step(:, 4:6), 'LineWidth', 1.5);
xlabel('Time $t$ [s]'); ylabel('Angular Speed $\omega_i$ [rad/s]');
legend('$\omega_1$', '$\omega_2$', '$\omega_3$', 'Location', 'northeast');
title('Angular Velocities - Step Input u = 10 Nm', 'Interpreter', 'none');
grid on;



%%  1.4(b) DISTURBANCE RESPONSES VIA EXISTING SIMULINK FILE


modelName = 'TSMD_Plant'; % Name of your saved .slx file
t_end = 0.7;
t_steps = (0:0.00001:t_end)';

if exist(modelName, 'file') ~= 4
    error('Simulink file "%s.slx" not found in current directory.', modelName);
end

% Load system metadata parameters to inject structural properties programmatically
load_system(modelName);

% Programmatically instruct the Simulink Inport blocks to enforce matrix sizing constraints
set_param([modelName '/u'], 'PortDimensions', '1');
set_param([modelName '/z'], 'PortDimensions', '3');

% CASE 1: Tz2 = 1 Nm acting on Mass 2 (u=0, Tz1=0, Tz3=0) ---
fprintf('\nSimulating Disturbance Case 1 via %s.slx...\n', modelName);

% Setup structure matrices for time-series inputs
u_t = [t_steps, zeros(length(t_steps), 1)]; % time, scalar control input u

% Disturbance mapping matrix: columns represent [Tz1, Tz2, Tz3]
z_t = [t_steps, zeros(length(t_steps), 1), ones(length(t_steps), 1), zeros(length(t_steps), 1)]; % Tz2 = 1

% Execute simulation run mapping parameters to workspace structures
sim_out1 = sim(modelName, 'StartTime', '0', 'StopTime', num2str(t_end), ...
                         'LoadExternalInput', 'on', 'ExternalInput', 'u_t, z_t');
                     
t_sim1 = sim_out1.x_sim.Time;
x_sim1 = sim_out1.x_sim.Data;

figure('Name', '1.4(b) Disturbance Case 1', 'NumberTitle', 'off');
subplot(2,1,1);
plot(t_sim1, x_sim1(:,1:3), 'LineWidth', 1.5);
xlabel('Time $t$ [s]'); ylabel('Angular Displacement $\varphi_i$ [rad]');
legend('$\varphi_1$', '$\varphi_2$', '$\varphi_3$', 'Location', 'northeast');
title('State Response to Disturbance $T_{z2} = 1$ Nm (Mass 2)');
grid on;

subplot(2,1,2);
plot(t_sim1, x_sim1(:,4:6), 'LineWidth', 1.5);
xlabel('Time $t$ [s]'); ylabel('Angular Speed $\omega_i$ [rad/s]');
legend('$\omega_1$', '$\omega_2$', '$\omega_3$', 'Location', 'northeast');
title('Angular Velocities - Disturbance Case 1', 'Interpreter', 'none');
grid on;

% CASE 2: Tz3 = 1 Nm acting on Mass 3 (u=0, Tz1=0, Tz2=0) 
fprintf('Simulating Disturbance Case 2 via %s.slx...\n', modelName);

% Disturbance mapping matrix: columns represent [Tz1, Tz2, Tz3]
z_t = [t_steps, zeros(length(t_steps), 1), zeros(length(t_steps), 1), ones(length(t_steps), 1)]; % Tz3 = 1

% Execute alternative scenario run mapping parameters
sim_out2 = sim(modelName, 'StartTime', '0', 'StopTime', num2str(t_end), ...
                         'LoadExternalInput', 'on', 'ExternalInput', 'u_t, z_t');

t_sim2 = sim_out2.x_sim.Time;
x_sim2 = sim_out2.x_sim.Data;

figure('Name', '1.4(b) Disturbance Case 2', 'NumberTitle', 'off');
subplot(2,1,1);
plot(t_sim2, x_sim2(:,1:3), 'LineWidth', 1.5);
xlabel('Time $t$ [s]'); ylabel('Angular Displacement $\varphi_i$ [rad]');
legend('$\varphi_1$', '$\varphi_2$', '$\varphi_3$', 'Location', 'northeast');
title('State Response to Disturbance $T_{z3} = 1$ Nm (Mass 3)');
grid on;

subplot(2,1,2);
plot(t_sim2, x_sim2(:,4:6), 'LineWidth', 1.5);
xlabel('Time $t$ [s]'); ylabel('Angular Speed $\omega_i$ [rad/s]');
legend('$\omega_1$', '$\omega_2$', '$\omega_3$', 'Location', 'northeast');
title('Angular Velocities - Disturbance Case 2', 'Interpreter', 'none');
grid on;

% Save changed properties back to disk and close metadata links
save_system(modelName);

fprintf('\nAll preparation tasks simulated and analyzed successfully.\n');