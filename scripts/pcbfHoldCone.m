function constraints = pcbfHoldCone(xM,yM,curvatureM,savingM,extraCurvatureM)
%pcbfHoldCone Enforce the quadratic lower bound throughout one hold.
% xM and yM include the disk support and common distance threshold in m. The optional
% savings and curvature increment in m refer to the same normal and hold.
    arguments
        xM (1,1)
        yM (1,1)
        curvatureM (1,1) double {mustBeNonnegative,mustBeFinite}
        savingM (1,2) double {mustBeNonnegative,mustBeFinite} = [0,0]
        extraCurvatureM (1,1) double {mustBeNonnegative,mustBeFinite} = 0
    end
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
    if curvatureM==0 && (extraCurvatureM==0 || all(savingM==0))
        constraints = [xM>=0,yM>=0];
        return
    end
    auxM = sdpvar(1);
    constraints = [constraints,auxM>=0,auxM>=boundM-xM-yM,cone([xM-yM;auxM],xM+yM)];
end
