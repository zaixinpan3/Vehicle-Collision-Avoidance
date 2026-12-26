function geometry = pcbfTargetHold(c,normal,velocityMps,radiusMps,sideslipRad, ...
        egoBoundMps2,targetBoundMps2)
%pcbfTargetHold Freeze the geometric coefficients for one physical hold.
% The complex velocity disks and normal use the same admission axes.
% egoBoundMps2 bounds minus the ego acceleration projection. targetBoundMps2
% bounds the norm of the target acceleration at its center of mass.
% Supply [] for sideslipRad unless a single constant sideslip in the
% specified interval is guaranteed by the target model over this hold.
    arguments
        c (1,1) struct
        normal (1,1) double {mustBeFinite,mustBeNonzero}
        velocityMps (1,2) double {mustBeFinite}
        radiusMps (1,2) double {mustBeFinite,mustBeNonnegative}
        sideslipRad double {mustBeReal,mustBeFinite}
        egoBoundMps2 (1,1) double {mustBeReal,mustBeFinite}
        targetBoundMps2 (1,1) double {mustBeNonnegative,mustBeFinite}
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
    % Maximize on the image of the sideslip interval under absolute value.
    lowerRad = max([0,sideslipRad(1),-sideslipRad(2)]);
    upperRad = max(abs(sideslipRad));
    d = 2*a/lengthM+(diskM/lengthM)^2;
    e = b/lengthM;
    peakRad = (pi-atan2(2*e,d))/2;
    x = min(upperRad,max(lowerRad,peakRad));
    geometry.gamma = sqrt(1+d*sin(x)^2+e*sin(2*x));
    pointCurvatureM = 0.5*c.h^2*max(0,egoBoundMps2+geometry.gamma*targetBoundMps2);
    geometry.extraCurvatureM = pointCurvatureM-diskCurvatureM;

    % A disk without a course bound leaves the full target support intact.
    valid = abs(velocityMps)>radiusMps;
    if ~any(valid)
        return
    end
    headingRad = angle(velocityMps(valid))-mean(sideslipRad);
    halfArcRad = asin(radiusMps(valid)./abs(velocityMps(valid))) ...
        +(sideslipRad(2)-sideslipRad(1))/2;
    relativeRad = angle(-normal)-headingRad;
    alphaRad = atan2(b,a);
    distanceRad = @(u) abs(mod(u+pi/2,pi)-pi/2);
    cornerRad = min(distanceRad(relativeRad-alphaRad),distanceRad(relativeRad+alphaRad));
    geometry.supportM(valid) = diskM*cos(max(0,cornerRad-halfArcRad));
    geometry.savingM = diskM-geometry.supportM;
end
