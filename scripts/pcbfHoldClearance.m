function [clearanceM,lossM] = pcbfHoldClearance(leftM,rightM,supportM,curvatureM)
%pcbfHoldClearance Offline rectangular projection comparison in metres.
% Supply a common support or the two endpoint sums of rectangle supports.
    arguments
        leftM double {mustBeReal,mustBeFinite}
        rightM double {mustBeReal,mustBeFinite}
        supportM (1,:) double {mustBeReal,mustBeFinite}
        curvatureM (1,1) double {mustBeNonnegative,mustBeFinite}
    end
    assert(ismember(numel(supportM),[1,2]),'pcbf:footprint', ...
        'Supply one common support or two endpoint supports in metres.');
    [peakM,lossM] = pcbfProjectionRequirement(supportM(1)-leftM,supportM(end)-rightM,curvatureM);
    clearanceM = -peakM;
end
