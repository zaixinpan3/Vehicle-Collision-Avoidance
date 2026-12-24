function c = lmiTrackingConfig()
%lmiTrackingConfig Synthetic two-hold example in SI units.
    cfg = collisionAvoidanceControllerConfig();
    cfg.vehicle.m = 1000;                      % kg
    cfg.vehicle.Iz = 1000;                     % kg m^2
    cfg.vehicle.lf = 1;                        % m
    cfg.vehicle.lr = 1;                        % m
    cfg.vehicle.wheelbase = 2;                 % m
    cfg.vehicle.length = 4.6;                  % m
    cfg.vehicle.width = 1.8;                   % m
    cfg.tire.frictionCoefficient = [1;1];
    cfg.tire.corneringStiffness = [1;1]*1e5;   % N/rad
    cfg.roadLoad.dragCoefficient = 0;
    cfg.roadLoad.rollingCoefficient = 0;
    cfg.controller.sampleTime = 0.03;          % s
    c.plant = cfg;
    c.h = cfg.controller.sampleTime;
    c.gravity = cfg.vehicle.gravity;
    c.initialSpeed = 6;                       % m/s
    c.velocityRadius = 0.01;                  % m/s
    c.positionRadius = 0.02;                  % m
    c.accelError = 0.03;                      % m/s^2
    c.gyroError = 0.001;                      % rad/s
    c.margin = 0.10;                          % m
    c.support = 5;                            % m, sum for both footprints
    c.commandMin = [0,0; -0.98,-0.55];        % steering (rad), force ratio
    c.commandMax = [0.20,0.10; -0.80,-0.35];
    c.commandStep = [0.10;0.55];              % maximum change per hold
    c.previous = [0.20;-0.90];
    c.steering = [0.18,0.09];                 % rad, one feasible tie choice
    c.ratioCenter = [-0.90,-0.45];            % affine model coefficients
    c.angleBound = 0.018;                     % rad
    c.rateBound = 0.59;                       % rad/s
    c.transverseBound = 0.60;                 % m/s in prediction axes
    c.cone = 0.18;
    c.lateralBound = 0.94;                    % m/s, includes scaled yaw rate
    c.decay = 3.4;                            % 1/s
    % Inverse scales for [bx,by] (m), [dbx,dby] (m/s), yaw (rad),
    % yaw rate (rad/s), steering (rad) and dimensionless force ratio.
    c.weights = [10;0.2;1;0.03;0.1;0.03;0.001;0.04];
    c.movePenalty = 0.03;                    % squared gain change in SI coordinates
    c.closingSpeed = 0.20;                    % m/s, nonlinear replay
    c.gap = 0.43;                             % m beyond combined supports
    c.substeps = 30;                          % RK4 substeps per hold
end
