function c = TPcoeff(t0, tf, x0, xf, order)
    %%%%% extracting constants
    x = [x0 xf]'; % BCs
    dt = tf - t0; % time range

    %%%%% solving for coefficients
    if order == 5
        A = [0 0 0 0 0 1;
             0 0 0 0 1 0;
             0 0 0 2 0 0;
             dt^5 dt^4 dt^3 dt^2 dt 1;
             5*dt^4 4*dt^3 3*dt^2 2*dt 1 0;
             20*dt^3 12*dt^2 6*dt 2 0 0];
        
        c = A\x;

    elseif order == 3
        A = [t0^3 t0^2 t0 1;
             3*t0^2 2*t0 1 0;
             tf^3 tf^2 tf 1;
             3*tf^2 2*tf 1 0];

        c = A\x; c = [c;0;0];
    end
end