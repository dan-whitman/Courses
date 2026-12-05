%%%%% ME 8204 Term Project
% Daniel Whitman
% QBot and QArm symbolic script

%%%%% ABOUT
% This script is the symbolic portion of the ME 8204 term project.
% It contains all the symbolic code generation for modeling and control.

%%
%%%%% configuration
clear, close all;
% clc;

addpath('utils'); % adding directories

%%
%%%%% symbolic variables
% constants
syms h0 l0 l1 l2 l3 l4 e4 lq real % given dimensions
syms lc l1c l2c l3c l4c lb dw real % COM dimensions
syms g mq m1 m2 m3 m4 real % mass values
syms Izq Ix1 Iy1 Iz1 Ix2 Iy2 Iz2 Ix3 Iy3 Iz3 Ix4 Iy4 Iz4 real % intertial values
syms fx fy taup tau1 tau2 tau3 tau4 lambda real % force values
syms bx by bp b1 b2 b3 b4 real % friction values
Pi = sym(pi);

dimsrs = [h0 l0 l1 l2 l3 l4 e4 lq]; % symbolic dimsr vector
dimscs = [lc l1c l2c l3c l4c lb dw]; % symbolic dimsc vector

dimss = [dimsrs dimscs]; % total dims vector

fs = [fx fy taup tau1 tau2 tau3 tau4]; % symbolic force vector
bs = [bx; by; bp; b1; b2; b3; b4]; % symbolic friction vector

ms = [mq m1 m2 m3 m4]; % symbolic mass vector
Is = [Izq Ix1 Iy1 Iz1 Ix2 Iy2 Iz2 Ix3 Iy3 Iz3 Ix4 Iy4 Iz4]; % symbolic inertia vector

% total mass vector
mIbgs = [ms Is bs' g];

% joint variables
syms x y phi th1 th2 th3 th4 real % position
syms xd yd phid th1d th2d th3d th4d real % velocity
syms xdd ydd phidd th1dd th2dd th3dd th4dd real % acceleration
syms th d a alpha % DH table variables

q = [x; y; phi; th1; th2; th3; th4]; % generalized coordinate vector
qd = [xd; yd; phid; th1d; th2d; th3d; th4d]; % generalized velocity vector
qdd = [xdd; ydd; phidd; th1dd; th2dd; th3dd; th4dd]; % generalized acceleration vector

%%
%%%%% kinematics
% DH table (arm, Q -> e)
th(1) = Pi; d(1) = 0; a(1) = l0; alpha(1) = 0; % Q -> 0
th(2) = th1; d(2) = l1; a(2) = 0; alpha(2) = Pi/2; % 0 -> 1
th(3) = th2; d(3) = 0; a(3) = l2; alpha(3) = 0; % 1 -> 2
th(4) = th3; d(4) = 0; a(4) = l3; alpha(4) = 0; % 2 -> 3
th(5) = th4; d(5) = 0; a(5) = 0; alpha(5) = Pi/2; % 3 -> 4
th(6) = 0; d(6) = l4; a(6) = 0; alpha(6) = 0; % 4 -> e

Tlist = cell(length(th),1); TQlist = cell(length(th),1);
TUlist = cell(length(TQlist)+1,1); TUclist = cell(length(q)-2,1);

% creating individual joint transformations
for i = 1:length(Tlist)
    Tlist{i} = DHmat(th(i), d(i), a(i), alpha(i));
end

% calculating all TQi
for i = 1:length(TQlist)
    if i == 1, TQlist{i} = Tlist{i}; % TQ0
    else % TQi = TQ,i-1 * Ti-1,i 
        TQlist{i} = simplify(TQlist{i-1} * Tlist{i}); % simplify parallel joints
    end
    % TQlist{i} % printing results
end
% subs(TQlist{end}, {th1 th2 th3 th4}, {0 pi/2 -pi/2 pi/2}) % sanity check (match pose on drawing)

% calculating all TUi
% manual TUQ
TUlist{1} = [cos(phi) -sin(phi) 0 x;
             sin(phi) cos(phi) 0 y;
             0        0        1 h0;
             0        0        0 1;];
for i = 2:length(TUlist)
    TUlist{i} = simplify(TUlist{1}*TQlist{i-1}); % TUi = TUQ * TQi
    % TUlist{i} % printing results
end
% subs(TUlist{end}, {phi th1 th2 th3 th4}, {0 0 pi/2 -pi/2 pi/2}) % sanity check (match pose on drawing)

% generating mfile
% matlabFunction(TUlist{end}, 'File', 'utils\TUemat.m', 'Vars', {dimss, q});

%%
%%%%% inverse kinematics
syms nx ny nz ox oy ax ay az px py pz reals

% EE matrix
TE = [nx ox ax px;
      ny oy ay py;
      nz 0  az pz;
      0  0  0  1];

TU1 = TUlist{3};
% T1e = simplify((TQlist{2})^-1 * TQlist{end}) % printing forward EE matrix
% TEp = simplify((TU1)^-1 * TE) % pritning desired EE matrix

%%
%%%%% jacobian, velocity, and acceleration problems
% position part
% rx = x - l0*cos(phi) - cos(phi+th1)*(l3*cos(th2+th3) + l2*cos(th2) + l4*sin(th2+th3+th4));
% ry = y - l0*sin(phi) - sin(phi+th1)*(l3*cos(th2+th3) + l2*cos(th2) + l4*sin(th2+th3+th4));
% rz = h0 + l1 + l3*sin(th2+th3) + l2*sin(th2) - l4*cos(th2+th3+th4);
% 
% TUlist{end}(1:3,4) = [rx; ry; rz]; % EE position

Jr = jacobian(TUlist{end}(1:3,4), q); % position Jacobian
Jr = Jr(:,3:end); Jr = simplify(Jr); % ignoring x and y

% rotation part
JwU = sym(zeros(3,length(q)));
RUe = TUlist{end}(1:3,1:3); % for conversion to EE reference

for i = 3:length(q) % start third column of JwU (phi)
    qc = char(q(i));
    if qc(1) == 't' || qc(1) == 'p' % if a rotational joint
        JwU(:,i) = TUlist{i-2}(1:3,3); % use zi-2
    end
end
Jw = transpose(RUe)*JwU; % swap to end effector reference
Jw = Jw(:,3:end); Jw = simplify(Jw); % ignore x and y

% total Jacobian
J = [Jr; Jw];

% generating mfile
% matlabFunction(J, 'File', 'utils\Jmat.m', 'Vars', {dimss, q(3:end)});

% calculate Jd
Jd = sym(zeros(6,length(q)-2));
for i = 3:length(q)
    Jtmp = diff(J,q(i)); % finding each component
    Jd = Jd + Jtmp*qd(i); % summing results
end

% generate mfile
% matlabFunction(Jd, 'File', 'utils\Jdmat.m', 'Vars', {dimss, q(3:end), qd(3:end)});

%%
%%%%% dynamics
% calculating all TUic
TUclist{1} = TUlist{1}; % QBot COM same as reference frame
TUclist{2} = simplify(TUlist{2} * DHmat(th1, l1c, 0, Pi/2)); % TUc1 = TU0*T0c1
TUclist{3} = simplify(TUlist{3} * DHmat(th2, 0, l2c, 0)); % TUc2 = TU1*T1c2
TUclist{4} = simplify(TUlist{4} * DHmat(th3, 0, l3c, 0)); % TUc3 = TU2*T2c3
TUclist{5} = simplify(TUlist{6} * DHmat(0, l4c, 0, 0)); % TUc4 = TU4*T4c4

% printing results
for i = 1:length(TUclist)
    % TUclist{i}
end

% finding energies
Ims = cell(length(TUclist),1); % symbolic inertia matrices
Ims{1} = [0 0 0; 0 0 0; 0 0 Izq]; % QBot
Ims{2} = [Ix1 0 0; 0 Iy1 0; 0 0 Iz1]; % link 1
Ims{3} = [Ix2 0 0; 0 Iy2 0; 0 0 Iz2]; % link 2
Ims{4} = [Ix3 0 0; 0 Iy3 0; 0 0 Iz3]; % link 3
Ims{5} = [Ix4 0 0; 0 Iy4 0; 0 0 Iz4]; % link 4

% potential energy (V)
V = 0;
for i = 1:length(TUclist)
    V = V + simplify(ms(i)*[0 0 g]*TUclist{i}(1:3,4));
end
% V % printing result

% translational kinetic energy (Kr)
Kr = 0;
for i = 1:length(TUclist)
    rcid = jacobian(TUclist{i}(1:3,4),q)*qd;
    Kr = Kr + 1/2*ms(i)*transpose(rcid)*rcid;
end
% Kr % printing result

% rotational kinetic energy (Kw)
Kw = 0;
for i = 1:length(TUclist)
    wci = simplify(transpose(TUclist{i}(1:3,1:3))*JwU(:,1:i+2)*qd(1:i+2));
    Kw = Kw + 1/2*transpose(wci)*Ims{i}*wci;
end
% Kw % printing result

% finding equations of motion
L = Kr+Kw-V;
Phi = [-sin(phi) cos(phi) -lc 0 0 0 0]; % constraint
for i = 1:length(q)
    eqn = diff(diff(L,qd(i)),qd(i))*qdd(i) + diff(diff(L,qd(i)),q(i))*qd(i) - diff(L,q(i)) + Phi(i)*lambda;

    % fprintf('%s = ',char(fs(i))), disp(simplify(eqn)) % printing each equation
end
% fprintf('0 = '), disp(simplify(Phi*qdd+jacobian(Phi*qd,q)*qd)) % constraint equation

% solution form
K = Kr+Kw;

M = simplify(jacobian(transpose(jacobian(K,qd)),qd)); % mass/intertia matrix
C = simplify(jacobian(transpose(jacobian(K,qd)),q)*qd - transpose(jacobian(K,q))) + bs.*qd; % coriolis and centrifugal forces
G = transpose(jacobian(V,q)); % gravity forces

% printing results
% M
% C
% G

% generate mfile
% matlabFunction([M, C, G], 'File', 'utils\Dynvals.m', 'Vars', {mIbgs, dimss, q, qd});