
%%  LAB 2 – Torsional Spring-Mass-Damper System


clc; clear; close all;

% Enforce professional LaTeX font rendering globally for all generated plots
set(groot, 'defaultTextInterpreter', 'latex');
set(groot, 'defaultLegendInterpreter', 'latex');
set(groot, 'defaultAxesTickLabelInterpreter', 'latex');


%%  WORKSPACE DATA INITIALIZATION (Task 1.1 / 1.4 Variables)

% Mechanical Plant Parameters
J1 = 2e-3;   J2 = 0.4e-3;   J3 = 0.3e-3;  % Moments of inertia [kgm^2]
d1 = 8e-3;   d2 = 7.5e-3;   d3 = 7.5e-3;  % Frictional damping coefficients [Nm*s/rad]
k12 = 1.5;   k23 = 1.5;                   % Torsional spring constants [Nm/rad]

% Open-Loop State Space Matrices
A = [     0            0            0            1            0            0;
          0            0            0            0            1            0;
          0            0            0            0            0            1;
      -k12/J1       k12/J1          0         -d1/J1          0            0;
       k12/J2  -(k12+k23)/J2     k23/J2          0         -d2/J2          0;
          0         k23/J3      -k23/J3          0            0         -d3/J3 ];

B = [0; 0; 0; 1/J1; 0; 0]; 
C = [0 0 1 0 0 0];          
D = 0;

F = [ 0      0      0;
      0      0      0;
      0      0      0;
      1/J1   0      0;
      0      1/J2   0;
      0      0      1/J3 ];


%% TASK 2.2: CONTROLLER SYNTHESIS & PERFORMANCE METRICS

fprintf('TASK 2.2: CONTROLLER SYNTHESIS & PERFORMANCE METRICS\n');

% STEP 1: KALMAN CONTROLLABILITY CRITERION
Co = ctrb(A, B);                          % Build controllability matrix [B AB A^2B ... A^5B]
rank_Co = rank(Co);                        % Count linearly independent columns
n = size(A, 1);                            % System order = 6

fprintf('\n--- Kalman Controllability Check ---\n');
fprintf('System order n = %d\n', n);
fprintf('Rank of Controllability Matrix: %d\n', rank_Co);

if rank_Co == n
    fprintf('Result: FULLY CONTROLLABLE - Pole placement is possible.\n\n');
else
    error('System is NOT controllable! Cannot place poles. Rank = %d (need %d)', rank_Co, n);
end

% STEP 2: KALMAN OBSERVABILITY CRITERION
Ob = obsv(A, C);                           % Build observability matrix [C; CA; CA^2; ... CA^5]
rank_Ob = rank(Ob);

fprintf('--- Kalman Observability Check ---\n');
fprintf('Rank of Observability Matrix: %d\n', rank_Ob);

if rank_Ob == n
    fprintf('Result: FULLY OBSERVABLE - State estimation is possible.\n\n');
else
    fprintf('WARNING: System is NOT fully observable. Rank = %d (need %d)\n\n', rank_Ob, n);
end

% STEP 3: POLE PLACEMENT
desired_poles = [-10, -10.01, -50, -50.01, -50.02, -50.03];  

K = place(A, B, desired_poles);            

% STEP 4: PREFILTER GAIN 
V = -inv(C * inv(A - B*K) * B);

% STEP 5: PERFORMANCE METRICS

% Find the dominant closed-loop poles (those closest to the imaginary axis)
real_parts = real(desired_poles);
p_dom = max(real_parts); % Returns -10 (closest to 0)

% 1. Settling Time Calculation (2% Criterion)
% For a dominant real pole: T_s = 4 / |p_dom|
T_s = 4 / abs(p_dom);

% 2. Damping Ratio and Overshoot
% Look at the dominant pole profile. If there's no imaginary component, it's critically damped.
if all(imag(desired_poles(real_parts == p_dom)) == 0)
    zeta = 1.0;
    overshoot = 0.0;
else
    % Alternative general formulation for complex poles (included for absolute code robustness)
    p_comp = desired_poles(1); 
    zeta = cos(atan2(imag(p_comp), -real(p_comp)));
    overshoot = exp((-zeta * pi) / sqrt(1 - zeta^2)) * 100;
end

% Print Calculated Controller Specifications to the Command Window
fprintf('Calculated State Feedback Matrix K:\n'); disp(K);
fprintf('Calculated Prefilter Gain Factor V: %f\n\n', V);
fprintf('System Performance Report (Dominant Pole Based) \n');
fprintf('-----------------------------------\n');
fprintf('Dominant Closed-Loop Pole:    %.1f\n', p_dom);
fprintf('Settling Time (2%% criterion):  %.2f seconds\n', T_s);
fprintf('Damping Ratio (\\zeta):         %.1f (Critically Damped)\n', zeta);
fprintf('Overshoot (M_p):              %.1f%%\n\n', overshoot);

%% TASK 2.3: AUTOMATED SIMULINK SCENARIOS LOOP

modelName = 'TSMD_Plant1';
t_end     = 1.0;
t_dt      = 0.0001;
t_steps   = (0:t_dt:t_end)';

% Verify model file exists
if exist(modelName, 'file') ~= 4
    error('Simulink model "%s.slx" not found in current folder.', modelName);
end

% Load model and fix sample time warning on From Workspace blocks
load_system(modelName);
set_param([modelName '/From Workspace'],  'SampleTime', num2str(t_dt));
set_param([modelName '/From Workspace1'], 'SampleTime', num2str(t_dt));
save_system(modelName);

% ── INPUT PROFILES ────────────────────────────────────────────────────────
w_profiles = zeros(length(t_steps), 5);
z_profiles = zeros(length(t_steps), 3, 5);

% Scenario (1): Reference step w = 50 rad, no disturbances
w_profiles(:, 1) = 50;

% Scenario (2): Disturbance Tz1 = 1 Nm on Mass 1
z_profiles(:, 1, 2) = 1;

% Scenario (3): Disturbance Tz2 = 1 Nm on Mass 2
z_profiles(:, 2, 3) = 1;

% Scenario (4): Disturbance Tz3 = 1 Nm on Mass 3
z_profiles(:, 3, 4) = 1;

% Scenario (5): Combined Tz2 = 0.5 Nm and Tz3 = 1 Nm
z_profiles(:, 2, 5) = 0.5;
z_profiles(:, 3, 5) = 1.0;

% Plot titles
case_titles = { ...
    'Scenario (1): Reference Step Input $w = 50$ rad (No Disturbances)', ...
    'Scenario (2): Disturbance Step Input $T_{z1} = 1$ Nm (Mass 1 Drive)', ...
    'Scenario (3): Disturbance Step Input $T_{z2} = 1$ Nm (Mass 2)', ...
    'Scenario (4): Disturbance Step Input $T_{z3} = 1$ Nm (Mass 3)', ...
    'Scenario (5): Combined Steps $T_{z2} = 0.5$ Nm \& $T_{z3} = 1$ Nm'};

%% EXECUTION LOOP & 3-SUBPLOT GRAPH GENERATION

for i = 1:5
    fprintf('Simulating Scenario %d...\n', i);

    % Build timeseries objects (read by From Workspace blocks by name)
    w_t = timeseries(w_profiles(:, i),    t_steps);
    z_t = timeseries(z_profiles(:, :, i), t_steps);

    % Run simulation
    sim_out = sim(modelName, ...
        'StartTime', '0', ...
        'StopTime',  num2str(t_end), ...
        'MaxStep',   num2str(t_dt));

    % Extract results
    t_sim = sim_out.x_sim.Time;
    x_sim = sim_out.x_sim.Data;
    u_sim = sim_out.u_sim.Data;

    % ── 3-SUBPLOT FIGURE 
    figure('Name', sprintf('Scenario %d', i), ...
           'NumberTitle', 'off', 'Position', [150, 50, 800, 850]);

    % Subplot 1: Angular Displacements
    subplot(3,1,1);
    plot(t_sim, x_sim(:,1:3), 'LineWidth', 1.5);
    ylabel('Displacement $\varphi_i$ [rad]');
    xlim([0 t_end]);
    legend('$\varphi_1$ (Mass 1)', '$\varphi_2$ (Mass 2)', ...
           '$\varphi_3$ (Mass 3)', 'Location', 'best');
    title(case_titles{i});
    grid on;

    % Subplot 2: Angular Velocities
    subplot(3,1,2);
    plot(t_sim, x_sim(:,4:6), 'LineWidth', 1.5);
    ylabel('Velocity $\omega_i$ [rad/s]');
    xlim([0 t_end]);
    legend('$\omega_1$ (Mass 1)', '$\omega_2$ (Mass 2)', ...
           '$\omega_3$ (Mass 3)', 'Location', 'best');
    title('System State Angular Velocities Transient Response');
    grid on;

    % Subplot 3: Control Signal
    subplot(3,1,3);
    plot(t_sim, u_sim, 'r', 'LineWidth', 1.5);
    xlabel('Time $t$ [s]');
    ylabel('Control Effort $u(t)$ [Nm]');
    xlim([0 t_end]);
    legend('$u(t)$ Motor Torque', 'Location', 'best');
    title('Actuating Control Effort Signal Output Profile');
    grid on;
end

save_system(modelName);
fprintf('\nAll state feedback control simulations completed successfully.\n');



