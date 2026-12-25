function h = pcbfTargetHeading(bodyVelocityMps,bodyRadiusMps,relativeVelocityMps, ...
        targetAccelerationMps2,relativeShape,rearAxleDistanceM,egoPhasor,egoPhasorRadius)
%pcbfTargetHeading Algebraic heading under the constant sideslip bicycle model.
% All vectors are complex, in current ego axes. Acceleration is the target's
% inertial acceleration in these axes. relativeShape is the scaled observer
% shape for position, relative velocity and target acceleration, in SI units.
% Optional ego phasor data give an inertial heading. NaN means unavailable.
    arguments
        bodyVelocityMps (1,1) double {mustBeFinite}
        bodyRadiusMps (1,1) double {mustBeFinite,mustBeNonnegative}
        relativeVelocityMps (1,1) double {mustBeFinite}
        targetAccelerationMps2 (1,1) double {mustBeFinite}
        relativeShape (3,3) double {mustBeFinite,mustBeReal}
        rearAxleDistanceM (1,1) double {mustBeFinite,mustBePositive}
        egoPhasor (1,1) double {mustBeFinite} = 0
        egoPhasorRadius (1,1) double {mustBeFinite,mustBeNonnegative} = 1
    end
    assert(issymmetric(relativeShape) && min(eig(relativeShape))>=0, ...
        'pcbfTargetHeading:shape','Expected a symmetric positive semidefinite shape.');
    h = struct('relativeRad',NaN,'relativeErrorRad',pi, ...
        'inertialRad',NaN,'inertialErrorRad',pi,'sideslipIntervalRad',[-pi/2,pi/2]);
    z = bodyVelocityMps+relativeVelocityMps;
    radiusMps = bodyRadiusMps+sqrt(relativeShape(2,2));
    speedMps = abs(z)+[-1,1]*radiusMps;
    if speedMps(1)<=0
        return
    end

    % Keep both linear terms of the cross product in one ellipsoid row.
    a = targetAccelerationMps2;
    row = [0,-conj(a),conj(z)];
    crossM2ps3 = imag(conj(z)*a);
    errorM2ps3 = sqrt(max(0,real(row*relativeShape*row'))) ...
        +abs(a)*bodyRadiusMps+radiusMps*sqrt(relativeShape(3,3));
    % Evaluate both denominator endpoints for either sign of the turn.
    ratios = rearAxleDistanceM*(crossM2ps3+[-1;1]*errorM2ps3)./(speedMps.^3);
    lower = max(-1,min(ratios,[],'all'));
    upper = min(1,max(ratios,[],'all'));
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
