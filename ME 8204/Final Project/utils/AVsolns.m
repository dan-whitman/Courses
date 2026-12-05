function [qad, qadd] = AVsolns(dims, Vc, Ac, qbd, qbdd, qa, tol)
    %%%%% defining constants
    % joint constraints (th1; th2; th3; th4)
    Vmax = [pi/2; pi/2; pi/2; pi/2];
    Vmin = -Vmax;

    Amax = [pi/3; pi/3; pi/3; pi/3];
    Amin = -Amax;

    %%%%% finding QBot velocity and acceleration
    Vb = [qbd(1); qbd(2); 0; 0; 0; 0];
    Ab = [qbdd(1); qbdd(2); 0; 0; 0; 0];

    %%%%% finding Jacobian
    J = Jmat(dims, qa);

    %%%%% solving for joint veclocities
    qad = (J'*J) \ J' * (Vc-Vb);

    %%%%% solving for joint accelerations
    Jd = Jdmat(dims, qa, qad);
    
    % finding solution
    qadd = (J'*J) \ J' * (Ac - Ab - Jd*qad);

    %%%%% checking solutions
    Vcn = Vb + J*qad;
    Acn = Ab + Jd*qad + J*qadd;

    if any(abs(Vc(1:3) - Vcn(1:3))) > tol, end
    if any(abs(Ac(1:3) - Acn(1:3))) > tol, end
end