function [clearanceM,lossM] = pcbfHoldClearance(leftM,rightM,supportM,curvatureM)
%pcbfHoldClearance Minimum of the scalar interpolation bound in metres.
% Both endpoints use the same normal. curvatureM is M*h^2/2 in metres.
    arguments
        leftM double {mustBeReal,mustBeFinite}
        rightM double {mustBeReal,mustBeFinite}
        supportM (1,1) double {mustBeReal,mustBeFinite}
        curvatureM (1,1) double {mustBeNonnegative,mustBeFinite}
    end
    lossM = max(0,curvatureM-abs(rightM-leftM));
    if curvatureM>0
        lossM = 0.25*lossM.*(lossM/curvatureM);
    end
    clearanceM = min(leftM,rightM)-supportM-lossM;
end
