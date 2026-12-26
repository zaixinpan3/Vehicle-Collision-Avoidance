function geometry = pcbfTargetHold(c,normal,velocityMps,radiusMps,sideslipRad, ...
        egoBoundMps2,targetBoundMps2,startLeadS,rearSlipBoundMps,sideslipRateBoundRadps)
%pcbfTargetHold Compute the geometric coefficients for one physical hold.
% The complex velocity disks and normal use the same projection axes.
% egoBoundMps2 bounds minus the ego acceleration projection. targetBoundMps2
% bounds the norm of the target acceleration at its center of mass.
% sideslipRad is the current interval from pcbfTargetHeading. Supply []
% for disk coverage. For bounded deviations pass the lead to the hold start
% in s and the rear speed and sideslip rate bounds for this forecast.
% extraCurvatureM is the signed difference between the common rectangle
% coefficient and the center interpolation coefficient, both in metres.
    arguments
        c (1,1) struct
        normal (1,1) double {mustBeFinite,mustBeNonzero}
        velocityMps (1,2) double {mustBeFinite}
        radiusMps (1,2) double {mustBeFinite,mustBeNonnegative}
        sideslipRad double {mustBeReal,mustBeFinite}
        egoBoundMps2 (1,1) double {mustBeReal,mustBeFinite}
        targetBoundMps2 (1,1) double {mustBeNonnegative,mustBeFinite}
        startLeadS (1,1) double {mustBeFinite,mustBeNonnegative} = 0
        rearSlipBoundMps (1,1) double {mustBeFinite,mustBeNonnegative} = 0
        sideslipRateBoundRadps (1,1) double {mustBeFinite,mustBeNonnegative} = 0
    end
    a = c.targetLengthM/2;
    b = c.targetWidthM/2;
    validateattributes([a,b,c.h],{'double'},{'real','positive','finite','numel',3});
    diskM = hypot(a,b);
    diskCurvatureM = 0.5*c.h^2*max(0,egoBoundMps2+targetBoundMps2);
    geometry = struct('diskCurvatureM',diskCurvatureM,'extraCurvatureM',0, ...
        'savingM',[0,0],'supportM',[diskM,diskM],'gamma',NaN);
    if isempty(sideslipRad)
        return
    end
    assert(numel(sideslipRad)==2 && sideslipRad(1)<=sideslipRad(2) ...
        && all(abs(sideslipRad)<=pi/2),'pcbfTargetHold:sideslip', ...
        'Expected ordered sideslip bounds in [-pi/2,pi/2] rad.');
    lengthM = c.plant.target.rearAxleDistance;
    validateattributes(lengthM,{'double'},{'real','scalar','positive','finite'});
    % The second interval covers the entire hold. Use it to bound the
    % acceleration of the smooth part of every target point trajectory.
    growthRad = sideslipRateBoundRadps*[startLeadS,startLeadS+c.h];
    betaMinRad = max(-pi/2,sideslipRad(1)-growthRad);
    betaMaxRad = min(pi/2,sideslipRad(2)+growthRad);
    % Keep one row per body corner through both endpoint projections.
    cornerM = complex(a*[1;1;-1;-1],b*[1;-1;1;-1]);
    d = 2*real(cornerM)/lengthM+(diskM/lengthM)^2;
    e = -imag(cornerM)/lengthM;
    % The squared scale is 1+d*sin(beta)^2+e*sin(2*beta). Check both
    % ends even if the peak falls outside the signed sideslip interval.
    peakRad = atan2(2*e,-d)/2;
    betaRad = [repmat([betaMinRad(2),betaMaxRad(2)],4,1), ...
        min(betaMaxRad(2),max(betaMinRad(2),peakRad))];
    zetaPerM = 1i*exp(-1i*betaRad).*sin(betaRad)/lengthM;
    gamma = max(abs(1+cornerM.*zetaPerM),[],2);
    geometry.gamma = max(gamma);
    speedBoundMps = abs(velocityMps(1))+radiusMps(1)+c.h*targetBoundMps2;
    pointBoundMps2 = gamma*targetBoundMps2 ...
        +diskM*sideslipRateBoundRadps*speedBoundMps/lengthM;
    % Bound the integral of the remaining velocity directly.
    geometry.cornerCurvatureM = 0.5*c.h^2*max(0,egoBoundMps2+pointBoundMps2) ...
        +2*c.h*diskM*rearSlipBoundMps/lengthM;

    % Use the full circle for any endpoint without a course bound.
    geometry.cornerSupportM = diskM*ones(4,2);
    valid = abs(velocityMps)>radiusMps;
    if any(valid)
        headingRad = angle(velocityMps(valid))-(betaMinRad(valid)+betaMaxRad(valid))/2;
        halfArcRad = asin(radiusMps(valid)./abs(velocityMps(valid))) ...
            +(betaMaxRad(valid)-betaMinRad(valid))/2;
        % A single corner has period 2*pi. Folding modulo pi would
        % give the opposite corner the same endpoint projection.
        separationRad = abs(angle(-conj(normal)*cornerM.*exp(1i*headingRad)));
        geometry.cornerSupportM(:,valid) = diskM*cos(max(0,separationRad-halfArcRad));
    end
    geometry.supportM = max(geometry.cornerSupportM,[],1);
    geometry.savingM = diskM-geometry.supportM;
    geometry.extraCurvatureM = pcbfCornerMajorant(geometry)-diskCurvatureM;
end
