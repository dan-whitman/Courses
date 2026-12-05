function [zd, tau, qdes, qddes, qdddes] = Dynsolns(t, z, mIbg, dims, times, qs, c, tol)
    %%%%% extracting variables and constants
    q = z(1:7); qd = z(8:end);

    xd = qd(1); yd = qd(2);
    phi = q(3); phid = qd(3);

    lc = dims(9);
    
    % t % printing t for debugging
    
    %%%%% finding control values
    [qdes, qddes, qdddes] = TPsolns(dims, t, times, qs, c, tol); % desired trajectory

    [~, tau] = Controlvec(t, mIbg, dims, q, qd, qdes, qddes, qdddes);

    %%%%% stepping forward dynamically
    % system values
    vals = Dynvals(mIbg, dims, q, qd);
    M = vals(:,1:7); C = vals(:,8); G = vals(:,9);

    % constraints
    Phi = [-sin(phi) cos(phi) -lc 0 0 0 0];
    Phidqd = -xd*cos(phi)*phid-yd*sin(phi)*phid;

    MD = [M Phi'; Phi 0];
    FD = [C+G; Phidqd];

    tauth = tau(3:6);
    
    fb = tau(7); tauph = tau(8);
    TD = [fb*cos(phi); fb*sin(phi); tauph; tauth; 0];

    SD = MD\(-FD+TD);

    qdd = SD(1:end-1); % new accelerations

    %%%%% returning results
    zd = [qd;qdd];
end