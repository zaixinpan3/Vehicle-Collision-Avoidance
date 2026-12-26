function geometry = pcbfTargetHold(c,normal,courseRad,sideslipRad, ...
        egoBoundMps2,targetBoundMps2,startLeadS,rearSlipBoundMps,sideslipRateBoundRadps)
%pcbfTargetHold Bound the four target corners on one arc in common axes.
% Columns of courseRad are the left and right endpoints. Its rows are
% lower and upper angles on each lift. sideslipRad is [lower,upper].
% egoBoundMps2 bounds minus the ego acceleration projection. targetBoundMps2
% bounds the magnitude of the acceleration at the target center of mass.
    arguments
        c (1,1) struct
        normal (1,1) double {mustBeFinite,mustBeNonzero}
        courseRad (2,2) double {mustBeReal,mustBeFinite}
        sideslipRad (1,2) double {mustBeReal,mustBeFinite}
        egoBoundMps2 (1,1) double {mustBeReal,mustBeFinite}
        targetBoundMps2 (1,1) double {mustBeNonnegative,mustBeFinite}
        startLeadS (1,1) double {mustBeFinite,mustBeNonnegative} = 0
        rearSlipBoundMps (1,1) double {mustBeFinite,mustBeNonnegative} = 0
        sideslipRateBoundRadps (1,1) double {mustBeFinite,mustBeNonnegative} = 0
    end
    assert(all(courseRad(1,:)<=courseRad(2,:)),'pcbfTargetHold:course', ...
        'Both endpoint course intervals must be ordered.');
    assert(sideslipRad(1)<=sideslipRad(2) && all(abs(sideslipRad)<=pi/2), ...
        'pcbfTargetHold:sideslip','Expected ordered sideslip bounds in [-pi/2,pi/2] rad.');
    lengthM = c.plant.target.rearAxleDistance;
    validateattributes([lengthM,c.h],{'double'},{'real','positive','finite','numel',2});
    growthRad = sideslipRateBoundRadps*[startLeadS,startLeadS+c.h];
    betaMinRad = max(-pi/2,sideslipRad(1)-growthRad);
    betaMaxRad = min(pi/2,sideslipRad(2)+growthRad);
    headingRad = courseRad-[betaMaxRad;betaMinRad];
    [geometry.supportM,~,geometry.cornerSupportM,cornerM] = pcbfFootprintSupport( ...
        -normal,c.targetLengthM/2,c.targetWidthM/2,mean(headingRad,1),diff(headingRad,1,1)/2);

    % The later sideslip interval covers the entire arc. Check both ends
    % and the peak of 1+d*sin(beta)^2+e*sin(2*beta) for each corner.
    d = 2*real(cornerM)/lengthM+(abs(cornerM)/lengthM).^2;
    e = -imag(cornerM)/lengthM;
    peakRad = atan2(2*e,-d)/2;
    betaRad = [repmat([betaMinRad(2),betaMaxRad(2)],4,1), ...
        min(betaMaxRad(2),max(betaMinRad(2),peakRad))];
    zetaPerM = 1i*exp(-1i*betaRad).*sin(betaRad)/lengthM;
    gamma = max(abs(1+cornerM.*zetaPerM),[],2);
    geometry.gamma = max(gamma);
    pointBoundMps2 = gamma*targetBoundMps2;
    if sideslipRateBoundRadps>0
        validateattributes(c.speedBoundMps,{'double'},{'real','finite','positive','scalar'});
        pointBoundMps2 = pointBoundMps2 ...
            +abs(cornerM)*sideslipRateBoundRadps*c.speedBoundMps/lengthM;
    end
    geometry.cornerCurvatureM = 0.5*c.h^2*max(0,egoBoundMps2+pointBoundMps2) ...
        +2*c.h*abs(cornerM)*rearSlipBoundMps/lengthM;
    geometry.curvatureM = pcbfCornerMajorant(geometry);
end
