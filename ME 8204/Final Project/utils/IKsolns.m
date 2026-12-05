function qa = IKsolns(dims, qb, TE, tol)
    %%%%% ABOUT
    % qa = all 4 IK solutions as a matrix [q1 q2 q3 q4]
    % w/ qi = (phi th1 th2 th3 th4)^T 
    % only returns VALID solutions, so may not be 4 cols
    %
    % qb = QBot position (x y)^T
    % TE = desired end affector position
    % tol = tolerance for comparison of solution to TE

    %%%%% defining constants
    h0 = dims(1);
    l0 = dims(2); l1 = dims(3); l2 = dims(4); l3 = dims(5); l4 = dims(6);

    % joint constraints (th1; th2; th3; th4)
    thmax = [5*pi/8; pi; 0; 3*pi/4];
    thmin = [-pi/2; -pi/4; -3*pi/4; 0];

    %%%%% extracting values
    x = qb(1); y = qb(2);
    
    px = TE(1,end); py = TE(2,end); pz = TE(3,end);
    C234 = -TE(3,3); S234 = TE(3,1);
    Cp1 = TE(2,2); Sp1 = -TE(1,2);

    %%%%% solving IK solutions
    % solving for th1
    S1 = (Cp1*(py-y) + Sp1*(x-px)) / l0; % add check to see if S1 > 1
    C1 = [sqrt(1-S1^2) sqrt(1-S1^2) -sqrt(1-S1^2) -sqrt(1-S1^2)];

    th1 = atan2(S1,C1);

    % solving for th3
    A = pz - l1 - h0 + l4*C234;
    B = Cp1*(x-px) + Sp1*(y-py) - l0*C1 - l4*S234;

    C3 = (A^2 + B.^2 - l3^2 - l2^2) / (2*l3*l2);

    th3 = (-1).^((1:length(C3))+1).*acos(C3);

    valindex = th3 == real(th3); % only taking real solutions
    C1 = C1(valindex); th1 = th1(valindex);
    B = B(valindex);
    th3 = th3(valindex); C3 = C3(valindex);

    S3 = sin(th3);

    % solving for th2
    C2 = (B.*(l3*C3+l2) + A*(l3*S3)) ./ (2*l3*l2*C3 + l3^2 + l2^2);
    S2 = (B.*(-l3*S3) + A*(l3*C3+l2)) ./ (2*l3*l2*C3 + l3^2 + l2^2);

    th2 = atan2(S2,C2);

    % solving for th4
    th4 = rem(atan2(S234, C234)-th2-th3, pi); % clamping between -pi -- pi

    % solving for phi
    phi = rem(atan2(Sp1,Cp1)-th1, pi); % clamping between -pi -- pi

    %%%%% combining solutions
    qa = [phi; th1; th2; th3; th4];

    %%%%% testing solutions
    solindex = true(1, length(qa(1,:)));
    for i = 1:length(qa(1,:))
        % compare result to desired position
        TUen = TUemat(dims, [qb; qa(:,i)]); % calculate forward solution
        if any(any(abs(TUen(1:3,4) - TE(1:3,4)) >= tol)), solindex(i) = false; end % comparing to TE

        % check joint constraints
        if any(qa(2:end,i) > thmax | qa(2:end,i) < thmin), solindex(i) = false; end
    end
    qa = qa(:,solindex); % only using valid solutions
end