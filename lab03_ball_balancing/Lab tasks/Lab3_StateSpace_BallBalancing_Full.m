%% ====================================================================
%  Lab3_StateSpace_BallBalancing_Full.m
%  Complete Lab 3 script: Plant model, Simulink simulation, and
%  Integral State Feedback Control Design (Pole Placement + LQR)

clear; clc; close all;

modelName = 'BallBalancingPlantLab';   % must match your saved .slx filename


%% SECTION 1: State-space model of the plant  [Task 2.3 / 2.4]

KB   = 0.0285;    % ball-beam coupling gain [m/(s^2*deg)]
KM   = 1;         % servo static gain
zeta = 0.5845;    % servo damping ratio
T0   = 0.0765;    % servo time constant [s]

A = [0  1  0                0;
     0  0  KB               0;
     0  0  0                1;
     0  0  -1/(T0^2)  -2*zeta/T0];

b = [0; 0; 0; KM/(T0^2)];
c = [1 0 0 0];
d = 0;

sys = ss(A,b,c,d);

fprintf('--- Eigenvalues of the open-loop plant ---\n');
eigen = eig(sys)

fprintf('--- Controllability / Observability ---\n');
fprintf('rank(ctrb) = %d (need 4)\n', rank(ctrb(sys)));
fprintf('rank(obsv) = %d (need 4)\n', rank(obsv(sys)));


%% ---- Default gains so Section 2's open-loop-style test can run ----
if ~exist('k1','var'), k1 = 0; end
if ~exist('k2','var'), k2 = 0; end
if ~exist('k3','var'), k3 = 0; end
if ~exist('k4','var'), k4 = 0; end
if ~exist('KP','var'), KP = 1; end
if ~exist('KI','var'), KI = 0; end


%% SECTION 2: Simulink model of the plant  [Task 2.2 / 2.4(d)]

close all;
if ~isfile([modelName '.slx'])
    error('Simulink model "%s.slx" not found in current folder.', modelName);
end
load_system(modelName);

t_sim = (0:0.001:2)';

alpha_ref = 10;
simin = [t_sim, alpha_ref*ones(size(t_sim))];

dist_alpha_in = [t_sim, zeros(size(t_sim))];
dist_vB_in    = [t_sim, zeros(size(t_sim))];
dist_pB_in    = [t_sim, zeros(size(t_sim))];

set_param(modelName, 'StopTime', num2str(t_sim(end)));
out = sim(modelName);

t         = out.alpha_ws.time;
alpha     = out.alpha_ws.signals.values;
vel_alpha = out.valpha_ws.signals.values;
pos_b     = out.pB_ws.signals.values;
vel_b     = out.vB_ws.signals.values;

figure;
subplot(4,1,1);
plot(t,pos_b,'LineWidth',1.3); title('x_1 state response - ball position');
xlabel('Time [s]'); ylabel('x_1 - ball position [m]');

subplot(4,1,2);
plot(t,vel_b,'LineWidth',1.3); title('x_2 state response - ball velocity');
xlabel('Time [s]'); ylabel('x_2 - ball velocity [m/s]');

subplot(4,1,3);
plot(t,alpha,'LineWidth',1.3); hold on;
plot(t,alpha_ref*ones(size(t)),'LineWidth',1.3);
title('x_3 state response - crank angle');
xlabel('Time [s]'); ylabel('x_3 - crank angle [deg]');
legend('Crank angle','Reference crank angle','Location','best');

subplot(4,1,4);
plot(t,vel_alpha,'LineWidth',1.3); title('x_4 state response - crank angular velocity');
xlabel('Time [s]'); ylabel('x_4 - crank angular velocity [deg/s]');


%% SECTION 3: Integral State Feedback - Augmented System  [Lab Tasks]

close all;
zero_col = [0 0 0 0]';
A_t = [A zero_col;
       -c 0];
b_t = [b; 0];
c_t = [c 0];

fprintf('--- Augmented system controllability ---\n');
fprintf('rank(ctrb(A_t,b_t)) = %d (need 5)\n\n', rank(ctrb(A_t,b_t)));


%% 3a) Pole Placement - real poles, no oscillation (98%% criterion)

poles_real = [-1 -1.01 -5 -5.01 -5.02]';
k_t = place(A_t,b_t,poles_real);

KI = -k_t(5);
KP = 1;
k1 = k_t(1)-KP*c(1);
k2 = k_t(2)-KP*c(2);
k3 = k_t(3)-KP*c(3);
k4 = k_t(4)-KP*c(4);

fprintf('--- Pole placement (real poles, no oscillation) ---\n');
fprintf('KI = %.4f, KP = %.4f\n', KI, KP);
fprintf('k1 = %.4f, k2 = %.4f, k3 = %.4f, k4 = %.4f\n\n', k1, k2, k3, k4);

t_sim = (0:0.05:60)';
w = 0.2;
simin = [t_sim, w*ones(size(t_sim))];

dist_alpha_in = [t_sim, zeros(size(t_sim))];
dist_alpha_in(t_sim >= 15, 2) = 1;

dist_vB_in = [t_sim, zeros(size(t_sim))];
dist_vB_in(t_sim >= 30, 2) = 0.1;

dist_pB_in = [t_sim, zeros(size(t_sim))];
dist_pB_in(t_sim >= 45, 2) = 0.05;

set_param(modelName, 'StopTime', num2str(t_sim(end)));
out = sim(modelName);

t         = out.alpha_ws.time;
alpha     = out.alpha_ws.signals.values;
vel_alpha = out.valpha_ws.signals.values;
pos_b     = out.pB_ws.signals.values;
vel_b     = out.vB_ws.signals.values;

figure;
subplot(3,2,1); plot(t,pos_b,'LineWidth',1.3); title('x_1 - ball position'); xlabel('Time [s]'); ylabel('x_1 [m]');
subplot(3,2,2); plot(t,vel_b,'LineWidth',1.3); title('x_2 - ball velocity'); xlabel('Time [s]'); ylabel('x_2 [m/s]');
subplot(3,2,3); plot(t,alpha,'LineWidth',1.3); title('x_3 - crank angle'); xlabel('Time [s]'); ylabel('x_3 [deg]');
subplot(3,2,4); plot(t,vel_alpha,'LineWidth',1.3); title('x_4 - crank angular velocity'); xlabel('Time [s]'); ylabel('x_4 [deg/s]');
subplot(3,2,5); plot(t_sim,w*ones(size(t_sim)),'LineWidth',1.3); title('Reference ball position w'); xlabel('Time [s]'); ylabel('w [m]');
sgtitle('Pole Placement - Real Poles (No Oscillation)');


%% 3b) Pole Placement - complex dominant poles (with oscillation)

close all;
dompole1 = -1 + 1j*1.04;
dompole2 = -1 - 1j*1.04;
poles_complex = [dompole1 dompole2 -5 -5.01 -5.02]';

k_t = place(A_t,b_t,poles_complex);
KI = -k_t(5);
KP = 1;
k1 = k_t(1)-KP*c(1);
k2 = k_t(2)-KP*c(2);
k3 = k_t(3)-KP*c(3);
k4 = k_t(4)-KP*c(4);

fprintf('--- Pole placement (complex dominant poles, oscillatory) ---\n');
fprintf('KI = %.4f, KP = %.4f\n', KI, KP);
fprintf('k1 = %.4f, k2 = %.4f, k3 = %.4f, k4 = %.4f\n\n', k1, k2, k3, k4);

out = sim(modelName);
t         = out.alpha_ws.time;
alpha     = out.alpha_ws.signals.values;
vel_alpha = out.valpha_ws.signals.values;
pos_b     = out.pB_ws.signals.values;
vel_b     = out.vB_ws.signals.values;

figure;
subplot(3,2,1); plot(t,pos_b,'LineWidth',1.3); title('x_1 - ball position'); xlabel('Time [s]'); ylabel('x_1 [m]');
subplot(3,2,2); plot(t,vel_b,'LineWidth',1.3); title('x_2 - ball velocity'); xlabel('Time [s]'); ylabel('x_2 [m/s]');
subplot(3,2,3); plot(t,alpha,'LineWidth',1.3); title('x_3 - crank angle'); xlabel('Time [s]'); ylabel('x_3 [deg]');
subplot(3,2,4); plot(t,vel_alpha,'LineWidth',1.3); title('x_4 - crank angular velocity'); xlabel('Time [s]'); ylabel('x_4 [deg/s]');
subplot(3,2,5); plot(t_sim,w*ones(size(t_sim)),'LineWidth',1.3); title('Reference ball position w'); xlabel('Time [s]'); ylabel('w [m]');
sgtitle('Pole Placement - Complex Dominant Poles (Oscillatory)');


%% SECTION 4: LQR Optimal State Feedback Design

close all;


%% 4a) LQR with high integral weight (Q(5,5)=1000), R=1

Q = diag([1, 1, 0.1, 0.01, 1000]);
R = 1;

[k_opt,P,cl_poles] = lqr(A_t,b_t,Q,R);
fprintf('--- LQR design: Q(5,5)=1000, R=1 ---\n');
disp('Riccati solution P:'); disp(P);
disp('Closed-loop poles:'); disp(cl_poles);

KI = -k_opt(5);
KP = 1;
k1 = k_opt(1)-KP*c(1);
k2 = k_opt(2)-KP*c(2);
k3 = k_opt(3)-KP*c(3);
k4 = k_opt(4)-KP*c(4);
fprintf('KI = %.4f, KP = %.4f\n', KI, KP);
fprintf('k1 = %.4f, k2 = %.4f, k3 = %.4f, k4 = %.4f\n\n', k1, k2, k3, k4);

out = sim(modelName);
t         = out.alpha_ws.time;
alpha     = out.alpha_ws.signals.values;
vel_alpha = out.valpha_ws.signals.values;
pos_b     = out.pB_ws.signals.values;
vel_b     = out.vB_ws.signals.values;

figure;
subplot(3,2,1); plot(t,pos_b,'LineWidth',1.3); title('x_1 - ball position'); xlabel('Time [s]'); ylabel('x_1 [m]');
subplot(3,2,2); plot(t,vel_b,'LineWidth',1.3); title('x_2 - ball velocity'); xlabel('Time [s]'); ylabel('x_2 [m/s]');
subplot(3,2,3); plot(t,alpha,'LineWidth',1.3); title('x_3 - crank angle'); xlabel('Time [s]'); ylabel('x_3 [deg]');
subplot(3,2,4); plot(t,vel_alpha,'LineWidth',1.3); title('x_4 - crank angular velocity'); xlabel('Time [s]'); ylabel('x_4 [deg/s]');
subplot(3,2,5); plot(t_sim,w*ones(size(t_sim)),'LineWidth',1.3); title('Reference ball position w'); xlabel('Time [s]'); ylabel('w [m]');
sgtitle('LQR: Q(5,5)=1000, R=1');


%% 4b) LQR with reduced integral weight (Q(5,5)=100), R=1

close all;
Q = diag([1, 1, 0.1, 0.01, 50]);
R = 1;

[k_opt,P,cl_poles] = lqr(A_t,b_t,Q,R);
fprintf('--- LQR design: Q(5,5)=100, R=1 ---\n');
disp('Riccati solution P:'); disp(P);
disp('Closed-loop poles:'); disp(cl_poles);

KI = -k_opt(5);
KP = 1;
k1 = k_opt(1)-KP*c(1);
k2 = k_opt(2)-KP*c(2);
k3 = k_opt(3)-KP*c(3);
k4 = k_opt(4)-KP*c(4);
fprintf('KI = %.4f, KP = %.4f\n', KI, KP);
fprintf('k1 = %.4f, k2 = %.4f, k3 = %.4f, k4 = %.4f\n\n', k1, k2, k3, k4);

out = sim(modelName);
t         = out.alpha_ws.time;
alpha     = out.alpha_ws.signals.values;
vel_alpha = out.valpha_ws.signals.values;
pos_b     = out.pB_ws.signals.values;
vel_b     = out.vB_ws.signals.values;

figure;
subplot(3,2,1); plot(t,pos_b,'LineWidth',1.3); title('x_1 - ball position'); xlabel('Time [s]'); ylabel('x_1 [m]');
subplot(3,2,2); plot(t,vel_b,'LineWidth',1.3); title('x_2 - ball velocity'); xlabel('Time [s]'); ylabel('x_2 [m/s]');
subplot(3,2,3); plot(t,alpha,'LineWidth',1.3); title('x_3 - crank angle'); xlabel('Time [s]'); ylabel('x_3 [deg]');
subplot(3,2,4); plot(t,vel_alpha,'LineWidth',1.3); title('x_4 - crank angular velocity'); xlabel('Time [s]'); ylabel('x_4 [deg/s]');
subplot(3,2,5); plot(t_sim,w*ones(size(t_sim)),'LineWidth',1.3); title('Reference ball position w'); xlabel('Time [s]'); ylabel('w [m]');
sgtitle('LQR: Q(5,5)=100, R=1');


%% 4c) LQR with R=60 (heavier control-effort penalty), no disturbances

close all;
Q = diag([1, 1, 0.1, 0.01, 1000]);
R = 60;

[k_opt,P,cl_poles] = lqr(A_t,b_t,Q,R);
fprintf('--- LQR design: Q(5,5)=1000, R=60 ---\n');
disp('Riccati solution P:'); disp(P);
disp('Closed-loop poles:'); disp(cl_poles);

KI = -k_opt(5);
KP = 1;
k1 = k_opt(1)-KP*c(1);
k2 = k_opt(2)-KP*c(2);
k3 = k_opt(3)-KP*c(3);
k4 = k_opt(4)-KP*c(4);
fprintf('KI = %.4f, KP = %.4f\n', KI, KP);
fprintf('k1 = %.4f, k2 = %.4f, k3 = %.4f, k4 = %.4f\n\n', k1, k2, k3, k4);

dist_alpha_in = [t_sim, zeros(size(t_sim))];
dist_vB_in    = [t_sim, zeros(size(t_sim))];
dist_pB_in    = [t_sim, zeros(size(t_sim))];

out = sim(modelName);
t         = out.alpha_ws.time;
alpha     = out.alpha_ws.signals.values;
vel_alpha = out.valpha_ws.signals.values;
pos_b     = out.pB_ws.signals.values;
vel_b     = out.vB_ws.signals.values;

figure;
subplot(3,2,1); plot(t,pos_b,'LineWidth',1.3); title('x_1 - ball position'); xlabel('Time [s]'); ylabel('x_1 [m]');
subplot(3,2,2); plot(t,vel_b,'LineWidth',1.3); title('x_2 - ball velocity'); xlabel('Time [s]'); ylabel('x_2 [m/s]');
subplot(3,2,3); plot(t,alpha,'LineWidth',1.3); title('x_3 - crank angle'); xlabel('Time [s]'); ylabel('x_3 [deg]');
subplot(3,2,4); plot(t,vel_alpha,'LineWidth',1.3); title('x_4 - crank angular velocity'); xlabel('Time [s]'); ylabel('x_4 [deg/s]');
subplot(3,2,5); plot(t_sim,w*ones(size(t_sim)),'LineWidth',1.3); title('Reference ball position w'); xlabel('Time [s]'); ylabel('w [m]');
sgtitle('LQR: Q(5,5)=1000, R=60 (no disturbance)');


%% SUMMARY

fprintf('\n=========== SUMMARY ===========\n');
fprintf('Plant parameters: KB=%.4f, KM=%.4f, zeta=%.4f, T0=%.4f\n', KB, KM, zeta, T0);
fprintf('Open-loop eigenvalues: '); disp(eigen.');
fprintf('Augmented system controllable: %d\n', rank(ctrb(A_t,b_t))==5);