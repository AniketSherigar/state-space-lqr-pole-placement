% Parameters
R1 = 4; R2 = 4; R3 = 4;
C1 = 1; C2 = 1; C3 = 1;

% System Matrix A
A = [ -(1/(R1*C1) + 1/(R2*C1)),   1/(R2*C1),                    0;
       1/(R2*C2),                 -(1/(R2*C2) + 1/(R3*C2)),   1/(R3*C2);
       0,                          1/(R3*C3),                 -1/(R3*C3) ];

% Input Vector b
b = [ 1/(R1*C1); 0; 0 ];

% Output Vector c^T
c = [0, 0, 1];

% Direct transmission d
d = 0;

% Create state-space model
sys = ss(A, b, c, d)

% Compute eigenvalues
lambda = eig(A)

% Plot pole-zero map
figure;
pzmap(sys)
title('Pole-Zero Map of 3-Level RC Network')
grid on

% Time vector
t = 0:0.1:100;

% Step input ue = 1
u = ones(size(t));

% Initial condition (zero for step response)
x0 = [0; 0; 0];

% Simulate using lsim
[Y, T, X] = lsim(sys, u, t, x0);

% Plot
figure;
plot(T, X(:,1), 'b-',  'LineWidth', 1.5); hold on;
plot(T, X(:,2), 'r--', 'LineWidth', 1.5);
plot(T, X(:,3), 'g-.', 'LineWidth', 1.5);
plot(T, u,      'm:',  'LineWidth', 1.5);

% Labels and formatting
title('Step Response of 3-Level RC Network');
xlabel('Time t (s)');
ylabel('Voltage (V)');
legend('u_1 (State 1)', 'u_2 (State 2)', 'u_3 (State 3)', 'u_e (Input)');
grid on;

%% (e): Unforced Response x0 = (0.5, 0, 0)^T
u_zero = zeros(size(t));
x0_e = [0.5; 0; 0];

[~, T, X_e] = lsim(sys, u_zero, t, x0_e);

figure;
plot(T, X_e(:,1), 'b-',  'LineWidth', 1.5); hold on;
plot(T, X_e(:,2), 'r--', 'LineWidth', 1.5);
plot(T, X_e(:,3), 'g-.', 'LineWidth', 1.5);
title('Unforced Response: x_0 = (0.5, 0, 0)^T');
xlabel('Time t (s)');
ylabel('Voltage (V)');
legend('u_1 (State 1)', 'u_2 (State 2)', 'u_3 (State 3)');
grid on;

%% (f): Unforced Response x0 = (0, 0.5, 0)^T
x0_f = [0; 0.5; 0];

[~, T, X_f] = lsim(sys, u_zero, t, x0_f);

figure;
plot(T, X_f(:,1), 'b-',  'LineWidth', 1.5); hold on;
plot(T, X_f(:,2), 'r--', 'LineWidth', 1.5);
plot(T, X_f(:,3), 'g-.', 'LineWidth', 1.5);
title('Unforced Response: x_0 = (0, 0.5, 0)^T');
xlabel('Time t (s)');
ylabel('Voltage (V)');
legend('u_1 (State 1)', 'u_2 (State 2)', 'u_3 (State 3)');
grid on;

%% (g): Unforced Response x0 = (0, 0, 0.5)^T
x0_g = [0; 0; 0.5];

[~, T, X_g] = lsim(sys, u_zero, t, x0_g);

figure;
plot(T, X_g(:,1), 'b-',  'LineWidth', 1.5); hold on;
plot(T, X_g(:,2), 'r--', 'LineWidth', 1.5);
plot(T, X_g(:,3), 'g-.', 'LineWidth', 1.5);
title('Unforced Response: x_0 = (0, 0, 0.5)^T');
xlabel('Time t (s)');
ylabel('Voltage (V)');
legend('u_1 (State 1)', 'u_2 (State 2)', 'u_3 (State 3)');
grid on;