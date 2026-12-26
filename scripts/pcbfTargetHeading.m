function h = pcbfTargetHeading(bodyVelocityMps,bodyRadiusMps,relativeVelocityMps, ...
        targetAccelerationMps2,relativeShape,rearAxleDistanceM,egoPhasor,egoPhasorRadius, ...
        rearSlipBoundMps,sideslipRateBoundRadps)
%pcbfTargetHeading Bound target heading using one joint ellipsoid projection.
% All vectors are complex, in current ego axes. Acceleration is the target's
% inertial acceleration in these axes. relativeShape is the scaled observer
% shape for position, relative velocity and target acceleration, in SI units.
% Optional ego phasor data give an inertial heading. NaN means unavailable.
% The last two bounds cover rear lateral speed and the rate of change of
% sideslip at the center of mass. Both vanish in the nominal bicycle model.
    arguments
        bodyVelocityMps (1,1) double {mustBeFinite}
        bodyRadiusMps (1,1) double {mustBeFinite,mustBeNonnegative}
        relativeVelocityMps (1,1) double {mustBeFinite}
        targetAccelerationMps2 (1,1) double {mustBeFinite}
        relativeShape (3,3) double {mustBeFinite,mustBeReal}
        rearAxleDistanceM (1,1) double {mustBeFinite,mustBePositive}
        egoPhasor (1,1) double {mustBeFinite} = 0
        egoPhasorRadius (1,1) double {mustBeFinite,mustBeNonnegative} = 1
        rearSlipBoundMps (1,1) double {mustBeFinite,mustBeNonnegative} = 0
        sideslipRateBoundRadps (1,1) double {mustBeFinite,mustBeNonnegative} = 0
    end
    assert(issymmetric(relativeShape) && min(eig(relativeShape))>=0, ...
        'pcbfTargetHeading:shape','Expected a symmetric positive semidefinite shape.');
    z = bodyVelocityMps+relativeVelocityMps;
    radiusMps = bodyRadiusMps+sqrt(relativeShape(2,2));
    speedMps = abs(z)+[-1,1]*radiusMps;
    assert(speedMps(1)>0,'pcbfTargetHeading:course', ...
        'The velocity uncertainty must exclude zero to certify the target course.');
    h = struct('inertialRad',NaN,'inertialErrorRad',pi);

    % The real shape gives the same radius for lambda and its conjugate.
    lambdaPerS = targetAccelerationMps2/z;
    row = [0,-lambdaPerS,1];
    residualMps2 = sqrt(max(0,real(row*relativeShape*row'))) ...
        +abs(lambdaPerS)*bodyRadiusMps;

    % Scale reciprocal speed by the disk center speed. Each column uses
    % one endpoint and each row one sign. At zero radius both scales are 1.
    speedScale = abs(z)./speedMps;
    centerPerM = imag(lambdaPerS)/abs(z);
    ratioErrorPerM = residualMps2/abs(z)^2;
    crossErrorPerM = ratioErrorPerM+radiusMps*sqrt(relativeShape(3,3))/abs(z)^3;
    ratioPerM = speedScale.*(centerPerM+[-1;1]*ratioErrorPerM.*speedScale);
    crossPerM = (centerPerM+[-1;1]*crossErrorPerM).*speedScale.^3;
    lowerPerM = max(min(ratioPerM(1,:)),min(crossPerM(1,:)));
    upperPerM = min(max(ratioPerM(2,:)),max(crossPerM(2,:)));

    sineError = (rearSlipBoundMps+rearAxleDistanceM*sideslipRateBoundRadps)/speedMps(1);
    lower = max(-1,rearAxleDistanceM*lowerPerM-sineError);
    upper = min(1,rearAxleDistanceM*upperPerM+sineError);
    assert(lower<=upper && lower<1 && upper>-1,'pcbfTargetHeading:inconsistent', ...
        'No forward sideslip angle satisfies the supplied bounds.');
    h.sideslipIntervalRad = asin([lower,upper]);
    direction = z*exp(-1i*mean(h.sideslipIntervalRad));
    h.relativeRad = angle(direction);
    h.relativeErrorRad = asin(radiusMps/abs(z))+diff(h.sideslipIntervalRad)/2;
    if egoPhasorRadius<1
        assert(abs(abs(egoPhasor)-1)<=egoPhasorRadius+4*eps, ...
            'pcbfTargetHeading:phasor','The ego disk must include a unit phasor.');
        h.inertialRad = angle(egoPhasor*direction);
        h.inertialErrorRad = min(pi,h.relativeErrorRad+asin(egoPhasorRadius));
    end
end
