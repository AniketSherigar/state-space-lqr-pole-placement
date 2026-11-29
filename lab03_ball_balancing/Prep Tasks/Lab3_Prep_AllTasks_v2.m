%% ====================================================================
%  Lab3_Prep_AllTasks.m
%  Full preparation script for Lab 3 - Ball Balancing (Tasks 2.1 - 2.4)
% ====================================================================

clear; clc; close all;
modelName = 'BallBalancingPlant';


%% TASK 2.1(a): Identify PT2 servo motor parameters from step response

final_value = 30;        % steady-state crank angle [deg]
peak_value  = 33.1202;   % first overshoot peak [deg]
t_peak      = 0.27;      % time of first peak [s]
t_rise      = 0.207;     % Rise time 
overshoot = (peak_value - final_value) / final_value;
ln_os = log(overshoot);
zeta  = sqrt(ln_os^2 / (pi^2 + ln_os^2));
omega_n = pi / (t_peak*sqrt(1-zeta^2));
T0 = 1/omega_n;
KM = 1;
fprintf('--- Task 2.1(a): Servo motor PT2 parameters ---\n');
fprintf('Overshoot         : %.4f (%.2f %%)\n', overshoot, overshoot*100);
fprintf('Damping ratio zeta: %.4f\n', zeta);
fprintf('Natural freq wn   : %.4f rad/s\n', omega_n);
fprintf('Time constant T0  : %.4f s\n', T0);
fprintf('Static gain KM    : %.4f\n\n', KM);


%% TASK 2.1(b): Determine ball-beam coupling gain KB

g = 9.81;
alpha_deg = 15;
beta_deg  = 3.5;
beta_rad  = deg2rad(beta_deg);
a_ball = (5/7)*g*sin(beta_rad);   % pure rolling sphere on incline
KB = a_ball / alpha_deg;          % [m/(s^2*deg)]
fprintf('--- Task 2.1(b): Ball-beam coupling gain ---\n');
fprintf('Ball acceleration a_ball : %.5f m/s^2\n', a_ball);
fprintf('Coupling gain KB         : %.6f m/(s^2*deg)\n\n', KB);


%% TASK 2.2: Load the (already built/saved) Simulink plant model

fprintf('--- Task 2.2: Simulink plant model ---\n');
if ~isfile([modelName '.slx'])
    error(['Simulink model "%s.slx" not found. Place it in the current ' ...
           'folder or add its folder to the MATLAB path.'], modelName);
end
load_system(modelName);
fprintf('Model "%s" loaded.\n\n', modelName);


%% TASK 2.3(a): Second-order ODE of the servo motor (symbolic)

syms KM_s T0_s zeta_s KB_s alpha_ref_s alpha_s alpha_dot_s real
alpha_ddot_expr = (1/T0_s^2)*(KM_s*alpha_ref_s - alpha_s - 2*zeta_s*T0_s*alpha_dot_s);
disp('--- Task 2.3(a): Servo 2nd-order ODE (symbolic) ---');
disp(alpha_ddot_expr);


%% TASK 2.3(b): State-space model (symbolic derivation)

syms x1 x2 x3 x4 u real
x1_dot = x2;
x2_dot = KB_s*x3;
x3_dot = x4;
x4_dot = -(1/T0_s^2)*x3 - (2*zeta_s/T0_s)*x4 + (KM_s/T0_s^2)*u;
A_sym = jacobian([x1_dot; x2_dot; x3_dot; x4_dot], [x1, x2, x3, x4]);
B_sym = jacobian([x1_dot; x2_dot; x3_dot; x4_dot], u);
C_sym = [1 0 0 0];
D_sym = 0;
disp('--- Task 2.3(b): Symbolic state-space matrices ---');
disp('A ='); disp(A_sym);
disp('B ='); disp(B_sym);
disp('C ='); disp(C_sym);
disp('D ='); disp(D_sym);
fprintf('\n');


%% TASK 2.4(a): Numeric state-space model of the plant

A = double(subs(A_sym, [KB_s, KM_s, T0_s, zeta_s], [KB, KM, T0, zeta]));
B = double(subs(B_sym, [KB_s, KM_s, T0_s, zeta_s], [KB, KM, T0, zeta]));
C = [1 0 0 0];
D = 0;
n = size(A,1);
sys_ol = ss(A,B,C,D);
disp('--- Task 2.4(a): Numeric open-loop state-space model ---');
sys_ol


%% TASK 2.4(b): Eigenvalues and stability (CORRECTED)

eig_A = eig(A);
fprintf('\n--- Task 2.4(b): Eigenvalues & stability ---\n');
disp('Eigenvalues:'); disp(eig_A);

tol = 1e-6;
real_parts = real(eig_A);

if any(real_parts > tol)
    disp('System is UNSTABLE (at least one eigenvalue with positive real part).');
else
    on_axis_idx = find(abs(real_parts) <= tol);
    on_axis_vals = eig_A(on_axis_idx);
    [unique_vals, ~, ic] = unique(round(on_axis_vals, 6));
    multiplicities = accumarray(ic, 1);

    if any(multiplicities > 1)
        fprintf('System is UNSTABLE: repeated eigenvalue(s) on the imaginary axis found.\n');
        for k = 1:length(unique_vals)
            if multiplicities(k) > 1
                fprintf('  Eigenvalue %.4f (mult. %d) causes unbounded (ramp-type) growth.\n', ...
                         real(unique_vals(k)), multiplicities(k));
            end
        end
    elseif ~isempty(on_axis_idx)
        disp('System is marginally stable (simple, non-repeated pole(s) on imaginary axis).');
    else
        disp('System is asymptotically stable.');
    end
end


%% TASK 2.4(c): Controllability and observability

Qc = ctrb(A,B);
rank_Qc = rank(Qc);
fprintf('\n--- Task 2.4(c): Controllability & observability ---\n');
fprintf('Controllability matrix rank: %d (need %d)\n', rank_Qc, n);
disp(rank_Qc == n);
Qo = obsv(A,C);
rank_Qo = rank(Qo);
fprintf('Observability matrix rank: %d (need %d)\n', rank_Qo, n);
disp(rank_Qo == n);


%% TASK 2.4(d): Run the Simulink model for a step 0 -> 10 deg

fprintf('\n--- Task 2.4(d): Running Simulink model for step response ---\n');
t_sim = (0:0.001:1)';
alpha_ref_signal = 10*ones(size(t_sim)); 
simin = [t_sim, alpha_ref_signal];

dist_alpha_in = [t_sim, zeros(size(t_sim))];
dist_vB_in    = [t_sim, zeros(size(t_sim))];
dist_pB_in    = [t_sim, zeros(size(t_sim))];
set_param(modelName, 'StopTime', num2str(t_sim(end)));
set_param(modelName, 'ReturnWorkspaceOutputs', 'on');
simOut = sim(modelName);

pB_ws_data     = simOut.get('pB_ws');
vB_ws_data     = simOut.get('vB_ws');
alpha_ws_data  = simOut.get('alpha_ws');
valpha_ws_data = simOut.get('valpha_ws');

t_out           = pB_ws_data.time;
pB_out_data     = pB_ws_data.signals.values;
vB_out_data     = vB_ws_data.signals.values;
alpha_out_data  = alpha_ws_data.signals.values;
valpha_out_data = valpha_ws_data.signals.values;


%% Plot state responses in separate figures (Task 2.4d requirement)


figure('Name','x1 - Ball position');
plot(t_out, pB_out_data, 'b-', 'LineWidth', 1.5); grid on;
xlabel('Time [s]'); ylabel('Ball position p_B [m]');
title('State response x_1(t): Ball position');
legend('p_B(t)', 'Location','best'); xlim([0 t_sim(end)]);

figure('Name','x2 - Ball velocity');
plot(t_out, vB_out_data, 'r-', 'LineWidth', 1.5); grid on;
xlabel('Time [s]'); ylabel('Ball velocity v_B [m/s]');
title('State response x_2(t): Ball velocity');
legend('v_B(t)', 'Location','best'); xlim([0 t_sim(end)]);

figure('Name','x3 - Crank angle');
plot(t_out, alpha_out_data, 'g-', 'LineWidth', 1.5); grid on;
xlabel('Time [s]'); ylabel('Crank angle \alpha [deg]');
title('State response x_3(t): Crank angle');
legend('\alpha(t)', 'Location','best'); xlim([0 t_sim(end)]);

figure('Name','x4 - Crank angular velocity');
plot(t_out, valpha_out_data, 'm-', 'LineWidth', 1.5); grid on;
xlabel('Time [s]'); ylabel('Crank angular velocity v_\alpha [deg/s]');
title('State response x_4(t): Crank angular velocity');
legend('v_\alpha(t)', 'Location','best'); xlim([0 t_sim(end)]);

figure('Name','Input signal');
plot(t_sim, alpha_ref_signal, 'm-', 'LineWidth', 1.5); grid on;
xlabel('Time [s]'); ylabel('Reference crank angle \alpha_{ref} [deg]');
title('Input signal u(t) = \alpha_{ref}(t)');
legend('\alpha_{ref}(t)', 'Location','best'); xlim([0 t_sim(end)]); ylim([0 12]);


%% SUMMARY

fprintf('\n=========== SUMMARY ===========\n');
fprintf('KM = %.4f, zeta = %.4f, T0 = %.4f s, KB = %.6f m/(s^2*deg)\n', KM, zeta, T0, KB);
fprintf('Open-loop eigenvalues: '); disp(eig_A.');
fprintf('Controllable: %d, Observable: %d\n', rank_Qc==n, rank_Qo==n);