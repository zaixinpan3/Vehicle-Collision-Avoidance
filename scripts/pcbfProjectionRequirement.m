function [peakM,lossM] = pcbfProjectionRequirement(leftM,rightM,curvatureM)
%pcbfProjectionRequirement Peak of a quadratic with given endpoint values.
% All quantities are in metres. The arc parameter s runs from zero to one.
% The quadratic is the chord plus curvatureM*s*(1-s).
    arguments
        leftM double {mustBeReal,mustBeFinite}
        rightM double {mustBeReal,mustBeFinite}
        curvatureM (1,1) double {mustBeNonnegative,mustBeFinite}
    end
    peakM = max(leftM,rightM);
    lossM = zeros(size(peakM));
    if curvatureM>0
        excessM = max(0,curvatureM-abs(rightM-leftM));
        lossM = 0.25*excessM.*(excessM/curvatureM);
        peakM = peakM+lossM;
    end
    assert(all(isfinite(peakM),'all'),'pcbf:projection','Nonfinite projection bound.');
end
