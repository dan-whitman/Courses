function [MT, CT, GT] = Systemvals(mIbg, dims, q, qd)
    %%%%% extracting variables and constants
    xd = qd(1); yd = qd(2);
    phi = q(3); phid = qd(3);

    lc = dims(9);

    %%%%% finding original M, C, and G
    vals = Dynvals(mIbg, dims, q, qd);
    M = vals(:,1:7); C = vals(:,8); G = vals(:,9);

    %%%%% separating by row
    Mx = M(1,:);
    My = M(2,:);
    Mph = M(3,:);
    Mth = M(4:end,:);

    Cx = C(1);
    Cy = C(2);
    Cph = C(3);
    Cth = C(4:end);

    Gx = G(1);
    Gy = G(2);
    Gph = G(3);
    Gth = G(4:end);

    %%%%% removing lambda
    Ax = -sin(phi)/lc; Ay = -cos(phi)/lc;

    Mxt = Mx + Ax*Mph;
    Myt = My - Ay*Mph;

    Cxt = Cx + Ax*Cph;
    Cyt = Cy - Ay*Cph;

    Gxt = Gx + Ax*Gph;
    Gyt = Gy - Ay*Gph;

    %%%%% separating by column
    Mxtx = Mxt(:,1);
    Mxty = Mxt(:,2);
    Mxtph = Mxt(:,3);
    Mxtth = Mxt(:,4:end);

    Mytx = Myt(:,1);
    Myty = Myt(:,2);
    Mytph = Myt(:,3);
    Mytth = Myt(:,4:end);

    Mthx = Mth(:,1);
    Mthy = Mth(:,2);
    Mthph = Mth(:,3);
    Mthth = Mth(:,4:end);

    %%%%% removing phidd
    Cxy = -(xd*cos(phi)*phid + yd*sin(phi)*phid) / lc;

    MTxx = Mxtx + Ax*Mxtph;
    MTxy = Mxty - Ay*Mxtph;
    MTyx = Mytx + Ax*Mytph;
    MTyy = Myty - Ay*Mytph;
    MTthx = Mthx + Ax*Mthph;
    MTthy = Mthy - Ay*Mthph;

    CTx = Cxt + Cxy*Mxtph;
    CTy = Cyt + Cxy*Mytph;
    CTth = Cth + Cxy*Mthph;

    %%%%% constructing new matrix and vectors
    MT = [MTxx MTxy Mxtth;
          MTyx MTyy Mytth;
          MTthx MTthy Mthth];

    CT = [CTx; CTy; CTth];

    GT = [Gxt; Gyt; Gth];
end