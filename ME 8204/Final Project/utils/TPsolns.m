function [q, qd, qdd] = TPsolns(dims, t, times, qs, c, tol)
    %%%%% extracting coefficients and constants
    t0 = times(1); t1 = times(2); t2 = times(3); t3 = times(4); t4 = times(5); % time for each phase
    x0 = qs(1,1); x1 = qs(1,2); x2 = qs(1,3);
    y0 = qs(2,1); y1 = qs(2,2); y2 = qs(2,3);
    qa0 = qs(3:end,1); qa1 = qs(3:end,2); qa2 = qs(3:end,3);

    xc = qs(1,end); yc = qs(2,end); rc = qs(3,end); zc = qs(4,end);% circle dimensions

    cx1 = c(:,1); cy1 = c(:,2); % phase 1
    cq2 = c(:,3:7); % phase 2
    cth3 = c(:,8); % phase 3
    cq4 = c(:,9:13); % phase 4

    %%%%% determining what phase to follow
    if t < t0+t1 % if in phase 1
        [x, xd, xdd, xddd] = TPmap(cx1, t, t0); % solving for x, xd, xdd

        y = cy1(1)*x^3 + cy1(2)*x^2 + cy1(3)*x + cy1(4); % solving for y
        yd = (3*cy1(1)*x^2 + 2*cy1(2)*x + cy1(3))*xd; % solving for yd
        ydd = (6*cy1(1)*x + 2*cy1(2))*xd^2 + (3*cy1(1)*x^2 + 2*cy1(2)*x + cy1(3))*xdd; % solving for ydd
        yddd = 6*cy1(1)*xd^3 + 3*(6*cy1(1)*x + 2*cy1(2))*xd*xdd + (3*cy1(1)*x^2 + 2*cy1(2)*x + cy1(3))*xddd; % solving for yddd

        % solving for joint trajectories
        qa = qa0; qad = zeros(5,1); qadd = zeros(5,1); % solving for qi, qid, qidd
        qa(1) = atan2(yd,xd); % solving for phi
        if (yd*sin(qa(1)) + xd*cos(qa(1))) ~= 0
            qad(1) = (ydd*cos(qa(1)) - xdd*sin(qa(1))) / (yd*sin(qa(1)) + xd*cos(qa(1))); % solving for phid
            qadd(1) = (yddd*cos(qa(1)) - xddd*sin(qa(1)) - 2*ydd*sin(qa(1))*qad(1) - 2*xdd*cos(qa(1))*qad(1) - yd*cos(qa(1))*qad(1)^2 + xd*sin(qa(1))*qad(1)^2) ...
            / (yd*sin(qa(1)) + xd*cos(qa(1))); % solving for phidd
        else
            qad(1) = 0; qadd(1) = 0;
        end

    elseif t < t0+t1+t2 % if in phase 2
        x = x1; xd = 0; xdd = 0; % solving for x, xd, xdd
        y = y1; yd = 0; ydd = 0; % solving for y, yd, ydd
    
        qa = qa1; qad = zeros(5,1); qadd = zeros(5,1);
        for i = 1:length(cq2(1,:))
            [qa(i), qad(i), qadd(i), ~] = TPmap(cq2(:,i), t, t0+t1); % solving for qi, qid, qidd
        end

    elseif t < t0+t1+t2+t3 % if in phase 3
        x = x2; xd = 0; xdd = 0; % solving for x, xd, xdd
        y = y2; yd = 0; ydd = 0; % solving for y, yd, ydd

        [th3, thd3, thdd3, ~] = TPmap(cth3, t, t0+t1+t2);
    
        xe = xc + rc*cos(th3); xde = -rc*sin(th3)*thd3; xdde = -rc*cos(th3)*thd3^2 - rc*sin(th3)*thdd3; % solving for xe
        ye = yc + rc*sin(th3); yde = rc*cos(th3)*thd3; ydde = -rc*sin(th3)*thd3^2 + rc*cos(th3)*thdd3; % solving for ye
        ze = zc; zde = 0; zdde = 0; % solving for ze
        
        % EE matrix
        TE = [-1 0 0 xe;
            0 1 0 ye;
            0 0 -1 ze;
            0 0 0 1];

        qa = IKsolns(dims, [x; y], TE, tol); % IK solution

        Vc = [xde; yde; zde; 0; 0; 0];
        Ac = [xdde; ydde; zdde; 0; 0; 0];

        [qad, qadd] = AVsolns(dims, Vc, Ac, [xd; yd], [xdd; ydd], qa, tol); % AV solution

    elseif t <= t0+t1+t2+t3+t4 % if in phase 4
        x = x2; xd = 0; xdd = 0; % solving for x, xd, xdd
        y = y2; yd = 0; ydd = 0; % solving for y, yd, ydd

        qa = qa2; qad = zeros(5,1); qadd = zeros(5,1);
        for i = 1:length(cq4(1,:))
            [qa(i), qad(i), qadd(i), ~] = TPmap(cq4(:,i), t, t0+t1+t2+t3); % solving for qi, qid, qidd
        end    

    else % if past phase 4
        x = x1; xd = 0; xdd = 0; % solving for x, xd, xdd
        y = y1; yd = 0; ydd = 0; % solving for y, yd, ydd

        qa = qa1; qad = zeros(5,1); qadd = zeros(5,1); % solving for qi, qid, qidd
    end

    %%%%% combining solutions at t
    q = [x;y;qa]; qd = [xd;yd;qad]; qdd = [xdd;ydd;qadd];
end