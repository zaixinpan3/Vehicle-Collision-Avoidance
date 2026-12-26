function [clearanceM,lossM] = pcbfHoldClearance(leftM,rightM,supportM,curvatureM, ...
        savingM,extraCurvatureM)
%pcbfHoldClearance Offline geometry comparison in metres.
% supportM includes the target disk. The savings and signed curvature
% difference are fixed for the hold. Loss is relative to the lower endpoint.
    arguments
        leftM double {mustBeReal,mustBeFinite}
        rightM double {mustBeReal,mustBeFinite}
        supportM (1,1) double {mustBeReal,mustBeFinite}
        curvatureM (1,1) double {mustBeNonnegative,mustBeFinite}
        savingM (1,2) double {mustBeNonnegative,mustBeFinite} = [0,0]
        extraCurvatureM (1,1) double {mustBeReal,mustBeFinite} = 0
    end
    if any(savingM) || extraCurvatureM<0
        clearanceM = leftM-pcbfProjectionRequirement(rightM-leftM,supportM, ...
            curvatureM,savingM,extraCurvatureM);
    else
        % The disk test is symmetric in the two projections.
        clearanceM = min(leftM,rightM)-pcbfProjectionRequirement( ...
            abs(rightM-leftM),supportM,curvatureM);
    end
    if nargout>1
        endpointM = min(leftM+savingM(1),rightM+savingM(2));
        lossM = max(0,endpointM-supportM-clearanceM);
    end
end
