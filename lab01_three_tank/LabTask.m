
clc; clear; close all;

%% (a) Implement State-Space Model in MATLAB

k1=0.002; k12=0.077; k2=0.004; k23=0.081; k3=0.006; kin=0.034;

A = [-(k1+k12),        k12,              0;
      k12,    -(k12+k23+k2),           k23;
      0,               k23,       -(k23+k3)];

B = [kin; 0; 0];
C = [0, 0, 1];
D = 0;

sys_tank = ss(A, B, C, D);
disp('--- (a) State-Space Model ---');
disp('A ='); disp(A)
disp('b ='); disp(B)
disp('c^T ='); disp(C)


%% (b) Eigenvalues & Stability

lambda = eig(A);
disp('--- (b) Eigenvalues ---'); disp(lambda)
if all(real(lambda) < 0)
    disp('System is STABLE: all eigenvalues have negative real parts.')
else
    disp('System is UNSTABLE.')
end
lambda_min = min(abs(real(lambda)));
T99 = -log(0.01) / lambda_min;
fprintf('Estimated 99%% settling time T99 = %.1f s\n', T99)


%% (c) Unforced Response — x0 = (60%, 50%, 40%)^T

t_sim  = 0:1:1200;
u_zero = zeros(size(t_sim));
x0_c   = [60; 50; 40];
[~, T_c, X_c] = lsim(sys_tank, u_zero, t_sim, x0_c);

figure;
plot(T_c, X_c(:,1), 'b-',  'LineWidth', 1.5); hold on;
plot(T_c, X_c(:,2), 'r--', 'LineWidth', 1.5);
plot(T_c, X_c(:,3), 'g-.', 'LineWidth', 1.5);
title('(c) Unforced Response: x_0 = (60%, 50%, 40%)^T');
xlabel('Time (s)'); ylabel('Tank Level (%)');
legend('h_1 (Tank 1)','h_2 (Tank 2)','h_3 (Tank 3)','Location','east');
grid on;


%% (d) Unforced Response — x0 = (0%, 0%, 40%)^T

x0_d = [0; 0; 40];
[~, T_d, X_d] = lsim(sys_tank, u_zero, t_sim, x0_d);

figure;
plot(T_d, X_d(:,1), 'b-',  'LineWidth', 1.5); hold on;
plot(T_d, X_d(:,2), 'r--', 'LineWidth', 1.5);
plot(T_d, X_d(:,3), 'g-.', 'LineWidth', 1.5);
title('(d) Unforced Response: x_0 = (0%, 0%, 40%)^T');
xlabel('Time (s)'); ylabel('Tank Level (%)');
legend('h_1 (Tank 1)','h_2 (Tank 2)','h_3 (Tank 3)','Location','east');
grid on;

%% (e) 3D State Trajectories

figure;
plot3(X_c(:,1),X_c(:,2),X_c(:,3),'b-', 'LineWidth',1.5); hold on;
plot3(X_d(:,1),X_d(:,2),X_d(:,3),'r--','LineWidth',1.5);
plot3(X_c(1,1),X_c(1,2),X_c(1,3),'bs','MarkerSize',10,'MarkerFaceColor','b');
plot3(X_d(1,1),X_d(1,2),X_d(1,3),'rs','MarkerSize',10,'MarkerFaceColor','r');
plot3(0,0,0,'ko','MarkerSize',10,'MarkerFaceColor','k');
title('(e) 3D State Trajectories — Unforced Responses');
xlabel('h_1 [%]'); ylabel('h_2 [%]'); zlabel('h_3 [%]');
legend('Trajectory (c): x_0=(60,50,40)%','Trajectory (d): x_0=(0,0,40)%',...
       'Start (c)','Start (d)','Equilibrium (origin)','Location','best');
grid on; view(45,30);

%% (f) Simulink — State-Space with Disturbances

kz1=0.06; kz2=0.06;
F = [kz1,0; 0,kz2; 0,0];

% Step signals
t_grid = (0:1:10000)';

% u(t): 0 at t<0 (starts at 0), 10% from t=0, 25% from t=2000
u_val = zeros(size(t_grid));
u_val(t_grid >= 0)    = 0.10;
u_val(t_grid >= 2000) = 0.25;
u_sig = timeseries(u_val, t_grid);

% z1(t): 0 until t=4000, then -2%
z1_val = zeros(size(t_grid));
z1_val(t_grid >= 4000) = -0.02;

% z2(t): 0 until t=6000, then -5%
z2_val = zeros(size(t_grid));
z2_val(t_grid >= 6000) = -0.05;

z_sig = timeseries([z1_val, z2_val], t_grid);

% Run simulation
simOut_f = sim('ThreeTank_f', 'StopTime', '10000');

% Extract results
t  = simOut_f.x_out.Time;
x  = simOut_f.x_out.Data;   % Nx3 — all 3 states

% Reconstruct signals for plotting
u_plot  = resample(u_sig,  t).Data;
z_data  = resample(z_sig,  t).Data;
z1_plot = z_data(:,1);
z2_plot = z_data(:,2);

% Plot
figure('Color','w','Position',[100 100 1100 500]);
plot(t, x(:,1)*100, 'b',   'LineWidth',1.8); hold on;
plot(t, x(:,2)*100, 'r',   'LineWidth',1.8);
plot(t, x(:,3)*100, 'g',   'LineWidth',1.8);
plot(t, u_plot*100, 'k',   'LineWidth',2.0);
plot(t, z1_plot*100,'m--', 'LineWidth',1.5);
plot(t, z2_plot*100,'c--', 'LineWidth',1.5);
xline(2000,'--k','u: 10%->25%','LabelVerticalAlignment','bottom');
xline(4000,'--m','z_1 leak',   'LabelVerticalAlignment','bottom');
xline(6000,'--c','z_2 leak',   'LabelVerticalAlignment','bottom');
ylabel('Level / Signal (%)'); xlabel('Time (s)');
title('(f) State Responses with Input u(t) and Disturbances z(t)');
legend('x_1=h_1','x_2=h_2','x_3=h_3','u(t)','z_1(t)','z_2(t)','Location','east');
grid on; xlim([0 10000]);

%% (g) Modified System: Second Pump u2 -> Tank 3

kin2 = 0.034;
B2   = [kin,0; 0,0; 0,kin2];    % 3x2
D2   = [0, 0];                  % 1x2

disp('--- (g) Modified State-Space Model ---');
disp('A (unchanged):');          disp(A)
disp('B extended (3x2):');       disp(B2)
disp('C (unchanged):');          disp(C)
disp('D (1x2):');                disp(D2)
disp('Eigenvalues (unchanged):');disp(eig(A))


%% (h) Simulate Modified System & Plot

% u1(t): 5% from t=0, 10% from t=2000
u1_val = zeros(size(t_grid));
u1_val(t_grid >= 0)    = 0.05;
u1_val(t_grid >= 2000) = 0.10;

% u2(t): 5% from t=0, 15% from t=2000
u2_val = zeros(size(t_grid));
u2_val(t_grid >= 0)    = 0.05;
u2_val(t_grid >= 2000) = 0.15;

u_sig2 = timeseries([u1_val, u2_val], t_grid);
z_sig2 = timeseries([z1_val, z2_val], t_grid);   % same disturbances

% Run simulation
simOut_h = sim('ThreeTank_h', 'StopTime', '10000');

t2  = simOut_h.x_out.Time;
x2  = simOut_h.x_out.Data;   % Nx3

u_data2  = resample(u_sig2, t2).Data;
z_data2  = resample(z_sig2, t2).Data;
u1_plot  = u_data2(:,1);
u2_plot  = u_data2(:,2);
z1_p2    = z_data2(:,1);
z2_p2    = z_data2(:,2);

figure('Color','w','Position',[100 100 1100 500]);
plot(t2, x2(:,1)*100, 'b',   'LineWidth',1.8); hold on;
plot(t2, x2(:,2)*100, 'r',   'LineWidth',1.8);
plot(t2, x2(:,3)*100, 'g',   'LineWidth',1.8);
plot(t2, u1_plot*100, 'k',   'LineWidth',2.0);
plot(t2, u2_plot*100, 'k--', 'LineWidth',2.0);
plot(t2, z1_p2*100,   'm--', 'LineWidth',1.5);
plot(t2, z2_p2*100,   'c--', 'LineWidth',1.5);
xline(2000,'--k','u: (5,5)->(10,15)%', 'LabelVerticalAlignment','bottom');
xline(4000,'--m','z_1 leak',           'LabelVerticalAlignment','bottom');
xline(6000,'--c','z_2 leak',           'LabelVerticalAlignment','bottom');
ylabel('Level / Signal (%)'); xlabel('Time (s)');
title('(h) Modified 3-Tank System — 2 Pump Inputs + Disturbances');
legend('x_1=h_1','x_2=h_2','x_3=h_3',...
       'u_1(t) pump->tank1','u_2(t) pump->tank3',...
       'z_1(t) leak tank1', 'z_2(t) leak tank2','Location','east');
grid on; xlim([0 10000]);
