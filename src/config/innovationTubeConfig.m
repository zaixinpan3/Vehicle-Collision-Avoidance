function c = innovationTubeConfig(useDefaultVehicle)
%innovationTubeConfig SI parameters for the joint dissipation checks.
    arguments
        useDefaultVehicle (1,1) logical = false
    end
    c = lmiTrackingConfig();
    c.targetLengthM = 4.6;
    c.targetWidthM = 1.8;
    if useDefaultVehicle
        % Retain the maneuver and sensor assumptions, change the physical plant.
        c.plant = collisionAvoidanceControllerConfig();
        c.cone = 0.10;                   % transverse speed / longitudinal speed
        c.targetLengthM = c.plant.target.defaultLength;
        c.targetWidthM = c.plant.target.defaultWidth;
        c.support = 5.17;                % m, fixed upper bound for both holds
    end
    c.h = 0.01;                         % s
    c.slackFactor = 0.5;                % fixed for the maneuver, dimensionless
    c.plant.controller.sampleTime = c.h;
    c.rangeM = c.support+0.10;            % m, initial observer center
    c.radarErrorM = 0.002;              % m
    c.rangeLimitM = 10;                 % m
    c.relativeSpeedLimitMps = 4;        % m/s
    c.targetMps = 6.5;                  % m/s, constant course and speed
    c.constantSideslipCertified = false; % keep the disk baseline unless the model is certified
    c.terminalSupportM = 4.93;          % m, sum for the terminal yaw sector
    c.terminalYawRad = 0.15;            % rad, either side of the initial axis
    if useDefaultVehicle
        c.terminalSupportM = 5.13;       % m, default vehicle with the same yaw sector
    end
    c.initialRateBound = c.gyroError;   % rad/s
    c.targetProjectionMps = c.targetMps;
    c.shapeFloor = 1e-6;                % normalized eigenvalue bounds
    c.shapeCeiling = 50;
    c.shapeReserve = 1e-5;              % normalized additive shape reserve
    c.level = 2.5e-5;                   % initial relative error level
    c.alpha = 2;                        % 1/s
    c.gamma = 1000;
    c.contraction = 0.99;
    c.supply = 0.035;
    c.stateScale = diag([0.05,0.05,0.4,0.4,0.005,0.4]); % m, m/s, rad, rad/s
    c.inputScale = diag([0.01,0.1]);    % rad, force ratio
    c.shape = diag([0.015,0.015,0.04,0.04,0.002,0.04].^2);
    c.substeps = 40;
end
