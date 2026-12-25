function entry = verifyTerminalEntry()
%verifyTerminalEntry Check a family of zero-input entries for the paper model.
% Use the default vehicle parameters with the continuous Fiala law down
% to positive speed. Assume the previous command is zero, two equal
% footprints and a separate target projection guarantee for the whole coast.
    cfg = collisionAvoidanceControllerConfig();
    v = cfg.vehicle;
    dc = sqrt(v.Iz/v.m);                  % m
    speedBoundMps = 16;
    cone = 0.02;                          % v_perp / v_x
    transverseBoundMps = 0.15;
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
    assert(decay>0 && decay>=loadRate);
    limits = cfg.model;
    assert(limits.speedMinimum==0 && speedBoundMps<limits.speedMaximum ...
        && atan(cone)<limits.sideslipMaximum ...
        && transverseBoundMps<limits.lateralVelocityMaximum ...
        && transverseBoundMps/dc<limits.yawRateMaximum);
    assert(cfg.actuation.brakingRatioMinimum<=0 && cfg.actuation.brakingRatioMaximum>=0 ...
        && cfg.outputFeedback.steeringMaximum>=0);

    % All entry states in this neighborhood satisfy the operating tests.
    longitudinalMps = cfg.referenceSpeed+[-0.05,0.05];
    entryYawRad = 0.01;
    energyMps = hypot(longitudinalMps(2),transverseBoundMps);
    assert(transverseBoundMps<cone*longitudinalMps(1) && energyMps<speedBoundMps);
    yawReserve = sectorRad-entryYawRad-transverseBoundMps/(dc*decay);
    assert(yawReserve>0 && sectorRad<pi/2);

    % Normal +1 for a target ahead, -1 for a target behind. The yaw
    % sector contains zero. The two cases have different target contracts.
    normal = [1;-1];
    chi = [1;0];
    minimumProjectionMps = chi*speedBoundMps;
    approachM = sqrt(1-chi.^2)*transverseBoundMps/decay;
    supportM = hypot(v.length,v.width)+2*norm(v.rectangleOffset);
    separationM = 6;                     % lower bound along the chosen normal
    reserveM = separationM-supportM-cfg.outputFeedback.clearanceMeters-approachM;
    assert(all(reserveM>0));
    entry = struct('decayPerS',decay,'loadRatePerS',loadRate, ...
        'energyMps',energyMps,'yawReserveRad',yawReserve, ...
        'conditions',table(normal,minimumProjectionMps,approachM,reserveM));
end
