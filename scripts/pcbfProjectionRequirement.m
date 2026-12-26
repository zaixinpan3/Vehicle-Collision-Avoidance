function [peakM,lossM] = pcbfProjectionRequirement(leftM,rightM,curvatureM)
%pcbfProjectionRequirement Elementwise peaks for the given endpoint values.
% All quantities are in metres. The arc parameter s runs from zero to one.
% The quadratic is the chord plus curvatureM*s*(1-s).
    arguments
        leftM double {mustBeReal,mustBeFinite}
        rightM double {mustBeReal,mustBeFinite}
        curvatureM double {mustBeReal,mustBeNonnegative,mustBeFinite}
    end
    excessM = max(0,curvatureM-abs(rightM-leftM));
    % At zero curvature the numerator vanishes and the peak is an endpoint.
    denominator = curvatureM;
    denominator(curvatureM==0) = 1;
    lossM = 0.25*excessM.*(excessM./denominator);
    peakM = max(leftM,rightM)+lossM;
    assert(all(isfinite(peakM),'all'),'pcbf:projection','Nonfinite projection bound.');
end
