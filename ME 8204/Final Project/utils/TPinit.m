function [qs, c] = TPinit(dims, times, tol)
    %%%%% ABOUT
    % provides the desired states qi for the trajectory, as well as the
    % trajectory planning coefficients for each phase (quintics/cubics)
    %
    % should be run at the beginning of the Simulink program so that this does
    % not need to be repeatedly calculated every time
    
    %%%%% defining constants
    xc = -2; yc = 0; % (m) center of circle
    rc = 0.06; % (m) radius of circle
    d = 0.01; % (m) clearance distance for circle edge from robot edge

    h0 = dims(1);
    l0 = dims(2); l1 = dims(3); l2 = dims(4); l3 = dims(5); l4 = dims(6);
    e4 = dims(7); lq = dims(8); lc = dims(9);
    
    %%%%% path planning (STATES)
    % state 0
    x0 = -3; y0 = -1; % COM position
    x0e = x0-l3-l4-l0; y0e = y0; z0e = h0+l1+l2; % EE position
    
    qb0 = [x0; y0];
    TE0 = [0 0 -1 x0e;
            0 1 0 y0e;
            1 0 0 z0e;
            0 0 0 1];
    
    qa0 = IKsolns(dims, qb0, TE0, tol); % solving for IK solutions
    q0 = [qb0; qa0]; % combining configuration
    
    % state 1
    x1 = xc+rc+(lq/2)-lc+d; y1 = yc; % COM position
    x1e = x1-l3-l4-l0; y1e = y1; z1e = h0+l1+l2; % EE position
    
    qb1 = [x1; y1];
    TE1 = [0 0 -1 x1e;
            0 1 0 y1e;
            1 0 0 z1e;
            0 0 0 1];
    
    qa1 = IKsolns(dims, qb1, TE1, tol); % solving for IK solutions
    q1 = [qb1; qa1]; % combining configuration
    
    % state 2
    x2 = x1; y2 = y1; % COM position
    x2e = xc+rc; y2e = yc; z2e = 4*e4; % EE position
    
    qb2 = [x2; y2];
    TE2 = [-1 0 0 x2e;
            0 1 0 y2e;
            0 0 -1 z2e;
            0 0 0 1];
    
    qa2 = IKsolns(dims, qb2, TE2, tol); % solving for IK solutions
    q2 = [qb2; qa2]; % combining configuration

    % returning solutions
    qc = [xc; yc; rc; z2e; 0; 0; 0];
    qs = [q0 q1 q2 qc];

    %%%%% path planning (TRAJECTORIES)
    t0 = times(1); t1 = times(2); t2 = times(3); t3 = times(4); t4 = times(5); % time for each phase

    % phase 1 (0 -> 1)
    x01 = [x0 0 0]; xf1 = [x1 0 0]; % BCs
    y01 = [y0 0]; yf1 = [y1 0];

    cx1 = TPcoeff(t0, t0+t1, x01, xf1, 5); % solving for polynomial (x)
    cy1 = TPcoeff(x0, x1, y01, yf1, 3); % solving for polynomial (y)
    
    % phase 2 (1 -> 2)
    q02 = zeros(5,3); qf2 = zeros(5,3); % BCs
    q02(:,1) = qa1; qf2(:,1) = qa2;

    cq2 = zeros(6,5);
    for i = 1:length(cq2(1,:))
        cq2(:,i) = TPcoeff(t0+t1, t0+t1+t2, q02(i,:), qf2(i,:), 5); % solving for polynomial (qi)
    end

    % phase 3 (2 -> 2, circle)
    th03 = [0 0 0]; thf3 = [2*pi 0 0]; % BCs

    cth3 = TPcoeff(t0+t1+t2, t0+t1+t2+t3, th03, thf3, 5); % solving for polynomial (theta)

    % phase 4 (2 -> 1)
    q04 = zeros(5,3); qf4 = zeros(5,3); % BCs
    q04(:,1) = qa2; qf4(:,1) = qa1;

    cq4 = zeros(6,5);
    for i = 1:length(cq4(1,:))
        cq4(:,i) = TPcoeff(t0+t1+t2+t3, t0+t1+t2+t3+t4, q04(i,:), qf4(i,:), 5); % solving for polynomial (qi)
    end

    % returing solutions
    c = [cx1 cy1 cq2 cth3 cq4];
end