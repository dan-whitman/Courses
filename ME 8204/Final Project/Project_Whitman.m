%%%%% ME 8204 Term Project
% Daniel Whitman
% QBot and QArm control script

%%%%% ABOUT
% This script is for the ME 8204 term project. It contains all the code for
% modeling and control.

%%
%%%%% configuration
clear, close all;
% clc;

addpath('utils'); % adding directories

%%
%%%%% model parameters
h0 = 0.1714;
l0 = 0.1786; l1 = 0.138; l2 = 0.126; l3 = 0.124; l4 = 0.132; % (m)
l1c = 0.04; l2c = 0.086; l3c = 0.074; l4c = 0.062; % (m)
e4 = 0.01; lq = 0.575; lc = 0.05; lb = 0.393; dw = 0.0889; % (m)

dimsr = [h0 l0 l1 l2 l3 l4 e4 lq];
dimsc = [lc l1c l2c l3c l4c lb dw];

dims = [dimsr dimsc];

mq = 16.783; m1 = 0.199; m2 = 0.1655; m3 = 0.1356; m4 = 0.2928; % (kg)
Izq = 0.6061; % (kg*m^2)
I1 = 10^-6 * [96.68 117.33 57.45]; % (kg*m^2)
I2 = 10^-6 * [72.28 330.7 324.98]; % (kg*m^2)
I3 = 10^-6 * [34.84 187.96 202.15]; % (kg*m^2)
I4 = 10^-6 * [319.16 383.51 283.06]; % (kg*m^2)

g = 9.8; % (m/s^2)
b = 0.02*ones(1,7); % friction coeff vector
b(1:2) = 0.1*ones(1,2);

mr = [mq m1 m2 m3 m4];
Ir = [Izq I1 I2 I3 I4];
mIbg = [mr Ir b g];

t0 = 0; t1 = 15; t2 = 15; t3 = 20; t4 = 15; te = 5; % time for each phase
times = [t0 t1 t2 t3 t4];

tol = 0.01; % tolerance to determine validity of solutions (IK and AV)
dt = 0.1; % time step for planning and control

tt = t0:dt:t1+t2+t3+t4+te; % creating simulation time vector

%%
%%%%% motion simulation
% initializing path variables
[qs, c] = TPinit(dims, times, tol);

% path variables
qdes = zeros(7, length(tt)); qddes = zeros(7, length(tt)); qdddes = zeros(7, length(tt)); % desired

q0 = [qs(:,1)]; qd0 = zeros(7,1); % dynamic
z0 = [q0;qd0];

% dynamic simulation
[t, z] = ode45(@(t, z)Dynsolns(t, z, mIbg, dims, times, qs, c, tol), tt, z0);

% finding simulated results
qdyn = z(:,1:7)'; qddyn = z(:,8:end)'; % q and qd (from ode45)
qdddyn = zeros(7,length(tt));
taudyn = zeros(8,length(tt));

% finding control forces and desired paths
for i = 1:length(tt)
    [zdd, tau, q, qd, qdd] = Dynsolns(tt(i), z(i,:)', mIbg, dims, times, qs, c, tol);
    qdddyn(:,i) = zdd(8:end); % accelerations
    taudyn(:,i) = tau; % forces

    % [q, qd, qdd] = TPsolns(dims, tt(i), times, qs, c, tol);
    qdes(:,i) = q; qddes(:,i) = qd; qdddes(:,i) = qdd; % desired states
end

qe = qdes-qdyn; qde = qddes-qddyn; qdde = qdddes-qdddyn; % calculating errors

%%
%%%%% calculating final trajectories
posEEt = zeros(3, length(tt)); posEEdyn = zeros(3, length(tt));
for i = 1:length(tt)
    % desired path
    TUet = TUemat(dims, [qdes(1:2,i); qdes(3:end,i)]);
    posEEt(:,i) = TUet(1:3,4);

    % simulated path
    TUedyn = TUemat(dims, [qdyn(1:2,i); qdyn(3:end,i)]);
    posEEdyn(:,i) = TUedyn(1:3,4);
end

%%
%%%%% plotting trajectories
qbdes = qdes(1:2,:); qbddes = qddes(1:2,:); qbdddes = qdddes(1:2,:); % bot solutions
qades = qdes(3:end,:); qaddes = qddes(3:end,:); qadddes = qdddes(3:end,:); % arm solutions

qbdyn = qdyn(1:2,:); qbddyn = qddyn(1:2,:); qbdddyn = qdddyn(1:2,:); % bot simulations
qadyn = qdyn(3:end,:); qaddyn = qddyn(3:end,:); qadddyn = qdddyn(3:end,:); % arm simulations

% qb solutions (position)
figure(1)
subplot(3,1,1);
plot(tt, qbdes, '--'); hold on; grid on;
ax = gca; ax.ColorOrderIndex = 1;
plot(tt, qbdyn, '-');
xlabel('$time\ (s)$', 'Interpreter', 'latex'); ylabel('$x_i\ (m)$', 'Interpreter', 'latex');
xlim([0,tt(end)]); ylim([min(min(qbdes))-0.5 max(max(qbdes))+0.5]);
title('QBot COM Position versus Time');
legend({'$x_d$', '$y_d$', '$x$', '$y$'}, 'Location', 'bestoutside', 'Interpreter', 'latex');
hold off;

% qb solutions (velocity)
subplot(3,1,2);
plot(tt, qbddes, '--'); hold on; grid on;
ax = gca; ax.ColorOrderIndex = 1;
plot(tt, qbddyn, '-');
xlabel('$time\ (s)$', 'Interpreter', 'latex'); ylabel('$\dot x_i\ (m/s)$', 'Interpreter', 'latex');
xlim([0,tt(end)]); ylim([min(min(qbddes))-0.05 max(max(qbddes))+0.05]);
title('QBot COM Velocity versus Time');
legend({'$\dot x_d$', '$\dot y_d$',' $\dot x$', '$\dot y$'}, 'Location', 'bestoutside', 'Interpreter', 'latex');
hold off;

% qb solutions (acceleration)
subplot(3,1,3);
plot(tt, qbdddes, '--'); hold on; grid on;
ax = gca; ax.ColorOrderIndex = 1;
plot(tt, qbdddyn, '-');
xlabel('$time\ (s)$', 'Interpreter', 'latex'); ylabel('$\ddot x_i\ (m/s^2)$', 'Interpreter', 'latex');
xlim([0,tt(end)]); ylim([min(min(qbdddes))-0.01 max(max(qbdddes))+0.01]);
title('QBot COM Acceleration versus Time');
legend({'$\ddot x_d$', '$\ddot y_d$', '$\ddot x$', '$\ddot y$'}, 'Location', 'bestoutside', 'Interpreter', 'latex');
hold off;

% qa solutions (position)
figure(2)
subplot(3,1,1);
plot(tt, qades, '--'); hold on; grid on;
ax = gca; ax.ColorOrderIndex = 1;
plot(tt, qadyn, '-');
xlabel('$time\ (s)$', 'Interpreter', 'latex'); ylabel('$\theta_i\ (rad)$', 'Interpreter', 'latex');
xlim([0,tt(end)]); ylim([-pi pi]);
title('Joint Angles versus Time');
legend({'$\phi_d$', '$\theta_{1_d}$', '$\theta_{2_d}$', '$\theta_{3_d}$', '$\theta_{4_d}$', ...
    '$\phi$', '$\theta_1$', '$\theta_2$', '$\theta_3$', '$\theta_4$'}, 'Location', 'bestoutside', 'Interpreter', 'latex');
hold off;

% qa solutions (velocity)
subplot(3,1,2);
plot(tt, qaddes, '--'); hold on; grid on;
ax = gca; ax.ColorOrderIndex = 1;
plot(tt, qaddyn, '-');
xlabel('$time\ (s)$', 'Interpreter', 'latex'); ylabel('$\dot\theta_i\ (rad/s)$', 'Interpreter', 'latex');
xlim([0,tt(end)]); ylim([min(min(qaddes))-0.1 max(max(qaddes))+0.1]);
title('Joint Velocities versus Time');
legend({'$\dot\phi_d$', '$\dot\theta_{1_d}$', '$\dot\theta_{2_d}$', '$\dot\theta_{3_d}$', '$\dot\theta_{4_d}$', ...
    '$\dot\phi$', '$\dot\theta_1$', '$\dot\theta_2$', '$\dot\theta_3$', '$\dot\theta_4$'}, 'Location', 'bestoutside', 'Interpreter', 'latex');
hold off;

% qa solutions (acceleration)
subplot(3,1,3);
plot(tt, qadddes, '--'); hold on; grid on;
ax = gca; ax.ColorOrderIndex = 1;
plot(tt, qadddyn, '-');
xlabel('$time\ (s)$', 'Interpreter', 'latex'); ylabel('$\ddot\theta_i\ (rad/s^2)$', 'Interpreter', 'latex');
xlim([0,tt(end)]); ylim([min(min(qadddes))-0.05 max(max(qadddes))+0.05]);
title('Joint Accelerations versus Time');
legend({'$\ddot\phi_d$', '$\ddot\theta_{1_d}$', '$\ddot\theta_{2_d}$', '$\ddot\theta_{3_d}$', '$\ddot\theta_{4_d}$', ...
    '$\ddot\phi$', '$\ddot\theta_1$', '$\ddot\theta_2$', '$\ddot\theta_3$', '$\ddot\theta_4$'}, 'Location', 'bestoutside', 'Interpreter', 'latex');
hold off;

% 3D trajectories
figure(3)
colormap turbo
surf([posEEt(1,:);posEEt(1,:)], [posEEt(2,:);posEEt(2,:)], [posEEt(3,:);posEEt(3,:)], ...
    'FaceColor', 'no', 'EdgeColor', 'red', 'LineWidth', 2,'LineStyle', ':'); hold on; grid on;
surf([qbdes(1,:);qbdes(1,:)], [qbdes(2,:);qbdes(2,:)], [h0*ones(1,length(qbdes));h0*ones(1,length(qbdes))], ...
    'FaceColor', 'no', 'EdgeColor', 'blue', 'LineWidth', 2,'LineStyle', ':');
surf([posEEdyn(1,:);posEEdyn(1,:)], [posEEdyn(2,:);posEEdyn(2,:)], [posEEdyn(3,:);posEEdyn(3,:)], ...
    'FaceColor', 'no', 'EdgeColor', 'red', 'LineWidth', 2,'LineStyle', '-'); hold on; grid on;
surf([qbdyn(1,:);qbdyn(1,:)], [qbdyn(2,:);qbdyn(2,:)], [h0*ones(1,length(qbdyn));h0*ones(1,length(qbdyn))], ...
    'FaceColor', 'no', 'EdgeColor', 'blue', 'LineWidth', 2,'LineStyle', '-');
xlabel('$x\ (m)$', 'Interpreter', 'latex'); ylabel('$y\ (m)$', 'Interpreter', 'latex'); zlabel('$z\ (m)$', 'Interpreter', 'latex');
axis equal
xlim([-3.5 -1.5]); ylim([-1.5 0.5]);
title('3D Trajectories');
legend({'Desired (EE)', 'Desired (QBot)', 'Simulated (EE)', 'Simulated (QBot)'}, 'Location', 'bestoutside');
hold off;

% control force solutions
figure(4)
plot(tt, taudyn(1:6,:), '-'); hold on; grid on;
xlabel('$time\ (s)$', 'Interpreter', 'latex'); ylabel('$\tau_i\ (N\cdot m)$', 'Interpreter', 'latex');
xlim([0,tt(end)]); ylim([min(min(taudyn))-0.1 max(max(taudyn))+0.1]);
title('Joint Torques versus Time');
legend({'$\tau_R$', '$\tau_L$', '$\tau_1$', '$\tau_2$', '$\tau_3$', '$\tau_4$', '$f_b$', '$\tau_\phi$'}, 'Location', 'bestoutside', 'Interpreter', 'latex');
hold off;

% state errors (position)
figure(5)
subplot(3,1,1);
plot(tt, qe, '-'); hold on; grid on;
xlabel('$time\ (s)$', 'Interpreter', 'latex'); ylabel('$e_i$', 'Interpreter', 'latex');
xlim([0,tt(end)]); ylim([min(min(qe))-0.1 max(max(qe)+0.1)]);
title('State Position Errors versus Time');
legend({'$x_e$', '$y_e$', '$\phi_e$', '$\theta_{1_e}$', '$\theta_{2_e}$', '$\theta_{3_e}$', '$\theta_{4_e}$'}, 'Location', 'bestoutside', 'Interpreter', 'latex');
hold off;

% state errors (velocity)
subplot(3,1,2);
plot(tt, qde, '--'); hold on; grid on;
xlabel('$time\ (s)$', 'Interpreter', 'latex'); ylabel('$\dot e_i$', 'Interpreter', 'latex');
xlim([0,tt(end)]); ylim([min(min(qde))-0.05 max(max(qde))+0.05]);
title('State Velocity Errors versus Time');
legend({'$\dot x_e$', '$\dot y_e$', '$\dot\phi_e$', '$\dot\theta_{1_e}$', '$\dot\theta_{2_e}$', ...
    '$\dot\theta_{3_e}$', '$\dot\theta_{4_e}$'}, 'Location', 'bestoutside', 'Interpreter', 'latex');
hold off;

% state erros (acceleration)
subplot(3,1,3);
plot(tt, qdde, '--'); hold on; grid on;
xlabel('$time\ (s)$', 'Interpreter', 'latex'); ylabel('$\ddot e_i$', 'Interpreter', 'latex');
xlim([0,tt(end)]); ylim([min(min(qdde))-0.05 max(max(qdde))+0.05]);
title('State Acceleration Errors versus Time');
legend({'$\ddot x_e$', '$\ddot y_e$', '$\ddot\phi_e$', '$\ddot\theta_{1_e}$', '$\ddot\theta_{2_e}$', ...
    '$\ddot\theta_{3_e}$', '$\ddot\theta_{4_e}$'}, 'Location', 'bestoutside', 'Interpreter', 'latex');
hold off;

% EE trajectory (x)
figure(6)
subplot(3,1,1)
plot(tt, posEEt(1,:), '--'); hold on; grid on;
plot(tt, posEEdyn(1,:), '-');
xlabel('$time\ (s)$', 'Interpreter', 'latex'); ylabel('$x\ (m)$', 'Interpreter', 'latex');
xlim([0,tt(end)]); ylim([min(posEEdyn(1,:))-0.1 max(posEEdyn(1,:))+0.1]);
title('End Effector Trajectory versus Time', 'x');
legend({'$x_{e_d}$', '$x_e$'}, 'Location', 'bestoutside', 'Interpreter', 'latex');
hold off;

% EE trajectory (y)
subplot(3,1,2)
plot(tt, posEEt(2,:), '--'); hold on; grid on;
plot(tt, posEEdyn(2,:), '-');
xlabel('$time\ (s)$', 'Interpreter', 'latex'); ylabel('$y\ (m)$', 'Interpreter', 'latex');
xlim([0,tt(end)]); ylim([min(posEEdyn(2,:))-0.1 max(posEEdyn(2,:))+0.1]);
title('End Effector Trajectory versus Time', 'y');
legend({'$y_{e_d}$', '$y_e$'}, 'Location', 'bestoutside', 'Interpreter', 'latex');
hold off;

% EE trajectory (z)
subplot(3,1,3)
plot(tt, posEEt(3,:), '--'); hold on; grid on;
plot(tt, posEEdyn(3,:), '-');
xlabel('$time\ (s)$', 'Interpreter', 'latex'); ylabel('$z\ (m)$', 'Interpreter', 'latex');
xlim([0,tt(end)]); ylim([min(posEEdyn(3,:))-0.1 max(posEEdyn(3,:))+0.1]);
title('End Effector Trajectory versus Time', 'z');
legend({'$z_{e_d}$', '$z_e$'}, 'Location', 'bestoutside', 'Interpreter', 'latex');
hold off;

