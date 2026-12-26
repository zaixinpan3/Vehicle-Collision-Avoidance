function constraints = pcbfHoldCone(xM,yM,curvatureM,savingM,extraCurvatureM)
%pcbfHoldCone Enforce the projection inequality throughout one arc.
% Both endpoints include the common slack minus the disk and ego
% supports in metres. The savings and curvature use the same normal.
    arguments
        xM (1,1)
        yM (1,1)
        curvatureM (1,1) double {mustBeNonnegative,mustBeFinite}
        savingM (1,2) double {mustBeNonnegative,mustBeFinite} = [0,0]
        extraCurvatureM (1,1) double {mustBeReal,mustBeFinite} = 0
    end
    assert(curvatureM+extraCurvatureM>=0,'pcbf:curvature', ...
        'The rectangle interpolation coefficient must be nonnegative.');
    % Compare both quadratics on the entire arc, including signed differences.
    constraints = [];
    if extraCurvatureM<=sum(sqrt(savingM))^2
        mix = 1;
    elseif all(savingM==0)
        mix = 0;
    else
        mix = sdpvar(1);
        constraints = [mix>=0,mix<=1];
    end
    xM = xM+mix*savingM(1);
    yM = yM+mix*savingM(2);
    boundM = curvatureM+mix*extraCurvatureM;
    if isa(boundM,'double') && boundM==0
        constraints = [xM>=0,yM>=0];
        return
    end
    auxM = sdpvar(1);
    constraints = [constraints,auxM>=0,auxM>=boundM-xM-yM,cone([xM-yM;auxM],xM+yM)];
end
