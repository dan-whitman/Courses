function [x, xd, xdd, xddd] = TPmap(c, t, t0)
    %%%%% solving for trajectory
    dt = t - t0;
    
    x = c(1)*dt.^5 + c(2)*dt.^4 + c(3)*dt.^3 + c(4)*dt.^2 + c(5)*dt + c(6);
    xd = 5*c(1)*dt.^4 + 4*c(2)*dt.^3 + 3*c(3)*dt.^2 + 2*c(4)*dt + c(5);
    xdd = 20*c(1)*dt.^3 + 12*c(2)*dt.^2 + 6*c(3)*dt + 2*c(4);
    xddd = 60*c(1)*dt.^2 + 24*c(2)*dt + 6*c(3);
end