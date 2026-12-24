function c = innovationTubeConfig()
%innovationTubeConfig SI parameters for the joint dissipation checks.
    c = lmiTrackingConfig();
    c.h = 0.01;                         % s
    c.plant.controller.sampleTime = c.h;
    c.rangeM = 5.10;                    % m, initial observer center
    c.radarErrorM = 0.002;              % m
    c.rangeLimitM = 10;                 % m
    c.relativeSpeedLimitMps = 4;        % m/s
    c.targetMps = 6.5;                  % m/s, constant course and speed
    c.terminalSupportM = 4.93;          % m, sum for the terminal yaw sector
    c.terminalYawRad = 0.15;            % rad, either side of the initial axis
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
