function constraints = pcbfHoldCone(xM,yM,curvatureM)
%pcbfHoldCone Enforce the rectangular projection row on an entire arc.
% Each endpoint margin is the projected center separation plus the
% common slack minus both rectangle supports, in metres.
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
