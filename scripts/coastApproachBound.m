function distanceM = coastApproachBound(energyMps,chi,projectionMps,decayPerS)
%coastApproachBound Integrate the positive part of the closing speed bound.
% projectionMps is the guaranteed target projection throughout the coast.
% The transverse allowance is handled separately. Inf excludes finite entry.
    arguments
        energyMps (1,1) double {mustBeNonnegative,mustBeFinite}
        chi (1,1) double {mustBeNonnegative,mustBeLessThanOrEqual(chi,1)}
        projectionMps (1,1) double {mustBeNonnegative,mustBeFinite}
        decayPerS (1,1) double {mustBeNonnegative,mustBeFinite}
    end
    speedMps = chi*energyMps;
    excessMps = speedMps-projectionMps;
    if excessMps<=0
        distanceM = 0;
    elseif decayPerS==0
        distanceM = Inf;
    elseif projectionMps==0
        distanceM = speedMps/decayPerS;
    elseif excessMps<1e-4*projectionMps
        % Upper Taylor bound for x-log(1+x) near the switching point.
        x = excessMps/projectionMps;
        distanceM = excessMps*x*(1/2-x/3+x^2/4)/decayPerS;
    else
        logRatio = log(speedMps)-log(projectionMps);
        distanceM = (excessMps-projectionMps*logRatio)/decayPerS;
    end
end
