function constraints = pcbfHoldCone(xM,yM,curvatureM)
%pcbfHoldCone Enforce the quadratic lower bound throughout one hold.
% xM and yM are affine endpoint margins including weighted slack in m.
% curvatureM is M*h^2/2 in m. The auxiliary variable is local to this hold.
    arguments
        xM (1,1)
        yM (1,1)
        curvatureM (1,1) double {mustBeNonnegative,mustBeFinite}
    end
    if curvatureM==0
        constraints = [xM>=0,yM>=0];
        return
    end
    auxM = sdpvar(1);
    constraints = [auxM>=0,auxM>=curvatureM-xM-yM,cone([xM-yM;auxM],xM+yM)];
end
