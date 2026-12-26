function entry = verifyTerminalEntry()
%verifyTerminalEntry Offline coasting comparison for the bicycle model.
% Use the default vehicle parameters with the continuous Fiala law down
% to positive speed. Assume the previous command is zero, a center track
% and a separate target projection guarantee for the whole coast.
% The target rectangle keeps a fixed heading of zero in both cases.
    cfg = collisionAvoidanceControllerConfig();
    entry = checkEnvelope(cfg,cfg.referenceSpeed,16,0.15);

    % The original speed contracts work even with zero road load.
    normal = [1;-1];
    egoSupport = @(n,halfAngleRad) pcbfFootprintSupport(n,cfg.vehicle.length/2, ...
        cfg.vehicle.width/2,0,halfAngleRad);
    targetSupport = @(n) pcbfFootprintSupport(-n,cfg.target.defaultLength/2, ...
        cfg.target.defaultWidth/2,0,0);
    entry.targetSupportM = targetSupport(normal);
    supportM = egoSupport(normal,entry.yawHalfWidthRad)+entry.targetSupportM;
    chi = [1;0];
    minimumProjectionMps = chi*entry.speedBoundMps;
    approachM = sqrt(1-chi.^2)*entry.transverseBoundMps/entry.decayPerS;
    reserveM = 6-supportM-approachM;
    assert(all(reserveM>0));
    entry.conditions = table(normal,minimumProjectionMps,approachM,supportM,reserveM);

    % A stationary target ahead has chi = 1 and zero projected speed.
    slow = checkEnvelope(cfg,1,1.2,0.015);
    slow.approachM = coastApproachBound(slow.energyMps,1,0,slow.minimumRatePerS);
    slow.separationM = 20;
    slow.supportM = egoSupport(1,slow.yawHalfWidthRad)+targetSupport(1);
    slow.reserveM = slow.separationM-slow.supportM-slow.approachM;
    assert(slow.minimumRatePerS>0 && slow.reserveM>0);
    entry.stationary = slow;
end

function bounds = checkEnvelope(cfg,centerMps,speedBoundMps,transverseBoundMps)
    v = cfg.vehicle;
    dc = sqrt(v.Iz/v.m);                  % m
    cone = 0.02;                          % v_perp / v_x
    sectorRad = 0.15;

    % Uniform tire secants and the two endpoint tests in Appendix B.
    axle = [1,v.lf/dc;1,-v.lr/dc];
    tangent = cone*vecnorm(axle,2,2);
    secant = -nonlinearBicycleModel.tireForces(atan(tangent),0,cfg)./tangent;
    b = axle'*diag(secant)*axle/v.m;
    j = [0,1;1,0]/(2*dc);
    decay = min([eig(b);eig(b+speedBoundMps^2*j)])/speedBoundMps;
    % Bound D_x / v_x with tanh(u) <= u for u >= 0.
    r = cfg.roadLoad;
    rolling = r.rollingCoefficient+r.rollingSpeedCoefficient*speedBoundMps ...
        +r.rollingQuarticCoefficient*speedBoundMps^4;
    drag = 0.5*r.airDensity*r.dragCoefficient*r.frontalArea;
    loadRate = drag*speedBoundMps/v.m+v.gravity*rolling/r.rollingTransitionSpeed;
    % Concavity of tanh on the positive axis gives a lower secant.
    minimumRate = v.gravity*r.rollingCoefficient ...
        *tanh(speedBoundMps/r.rollingTransitionSpeed)/speedBoundMps;
    assert(decay>0 && decay>=loadRate && loadRate>=minimumRate);
    limits = cfg.model;
    assert(limits.speedMinimum==0 && speedBoundMps<limits.speedMaximum ...
        && atan(cone)<limits.sideslipMaximum ...
        && transverseBoundMps<limits.lateralVelocityMaximum ...
        && transverseBoundMps/dc<limits.yawRateMaximum);
    assert(cfg.actuation.brakingRatioMinimum<=0 && cfg.actuation.brakingRatioMaximum>=0 ...
        && cfg.outputFeedback.steeringMaximum>=0);

    % All entry states in this neighborhood satisfy the operating tests.
    longitudinalMps = centerMps+[-0.05,0.05];
    entryYawRad = 0.01;
    energyMps = hypot(longitudinalMps(2),transverseBoundMps);
    assert(transverseBoundMps<cone*longitudinalMps(1) && energyMps<speedBoundMps);
    yawReserve = sectorRad-entryYawRad-transverseBoundMps/(dc*decay);
    assert(yawReserve>0 && sectorRad<pi/2);
    bounds = struct('decayPerS',decay,'loadRatePerS',loadRate, ...
        'minimumRatePerS',minimumRate,'speedBoundMps',speedBoundMps, ...
        'transverseBoundMps',transverseBoundMps,'energyMps',energyMps, ...
        'yawReserveRad',yawReserve,'yawHalfWidthRad',sectorRad);
end
