clear

syms h0 l0 l1 l2 l3 l4 e4 lq real % given dimensions
syms lc l1c l2c l3c l4c lb dw real % COM dimensions
syms g mq m1 m2 m3 m4 real % mass values
syms Izq Ix1 Iy1 Iz1 Ix2 Iy2 Iz2 Ix3 Iy3 Iz3 Ix4 Iy4 Iz4 real % intertial values
syms fx fy taup tau1 tau2 tau3 tau4 lambda real % force values
syms bx by bp b1 b2 b3 b4 real % friction values
Pi = sym(pi);

syms x y phi th1 th2 th3 th4 real % position
syms xd yd phid th1d th2d th3d th4d real % velocity
syms xdd ydd phidd th1dd th2dd th3dd th4dd real % acceleration
syms th d a alpha % DH table variables

syms xc yc

TUC = [cos(phi) -sin(phi) 0 xc;
       sin(phi) cos(phi) 0 yc;
       0 0 1 0;
       0 0 0 1];

TCQ = [1 0 0 lc;
       0 1 0 0;
       0 0 1 0;
       0 0 0 1];

TUQ = simplify(TUC*TCQ)