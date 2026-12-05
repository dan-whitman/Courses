function [u, tau] = Controlvec(t, mIbg, dims, q, qd, qdes, qddes, qdddes)
    %%%%% extracting variables and constants
    zind = [1 2 4 5 6 7]; % index for controllable states
    
    z = q(zind); zdes = qdes(zind); % controllable states
    zd = qd(zind); zddes = qddes(zind);
    zdddes = qdddes(zind);

    phi = q(3);

    lc = dims(9); lb = dims(14); dw = dims(15);

    %%%%% controller form
    % system values
    [MT, CT, GT] = Systemvals(mIbg, dims, q, qd);
    f = MT\(-CT-GT);

    % errors
    e = z-zdes;
    ed = zd-zddes;

    %%%%% no control
    % u = zeros(6,1);

    %%%%% PD controller
    % kp = 25; kd = 15; % control gains
    % 
    % u = -kp*e - kd*ed;

    %%%%% feedback linearization controller
    % zeta = 0.7; wn = 1; % control gains
    % 
    % u = zdddes - f - 2*zeta*wn*ed - wn^2*e;

    %%%%% sliding mode control
    lambda = 10; eta = 5; eps = 0.05; delta = 0.2; gamma = 1; % control gains

    S = ed + lambda*e; % surfaces
    F = delta*abs(f); % error function

    if eps == 0, sgnS = sign(S); else, sgnS = tanh(S/eps); end % tanh approximation

    u = zdddes - gamma*f - lambda*ed - (eta+F).*sgnS;

    %%%%% finding actual torques
    tauc = MT*u;

    ux = tauc(1); uy = tauc(2);
    fb = ux*cos(phi)+uy*sin(phi);
    % tauph = -lc*(-ux*sin(phi)+uy*cos(phi));
    tauph = lc*(-ux*sin(phi)+uy*cos(phi));

    taur = dw/4*(fb + 2*tauph/lb);
    taul = dw/4*(fb - 2*tauph/lb);

    tauc(1) = taur; tauc(2) = taul;

    tau = [tauc; fb; tauph]; % actual control forces
end