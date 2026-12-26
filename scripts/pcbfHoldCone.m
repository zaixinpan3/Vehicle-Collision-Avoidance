function constraints = pcbfHoldCone(xM,yM,curvatureM)
%pcbfHoldCone Enforce the projection inequality for one target corner.
% Each endpoint margin in metres includes the segment slack, the ego
% support and this corner's projected offset at that endpoint.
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
