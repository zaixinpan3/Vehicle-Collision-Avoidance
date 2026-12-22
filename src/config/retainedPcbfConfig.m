function c = retainedPcbfConfig()
%retainedPcbfConfig Synthetic fixed-tube experiment in SI units.
% These tight sensor bounds and straight trim are research assumptions.
    c.cfg = collisionAvoidanceControllerConfig();
    c.h = c.cfg.controller.sampleTime;
    c.steps = 8;
    c.floor = .1;
    c.target = .3;
    c.speed = 10;
    c.range = 180;
    c.relativeSpeed = 25;
    c.targetAcceleration = .2;
    c.jerk = .01;
    c.egoAcceleration = .23;
    % GNSS position (m), accelerometer (m/s^2), gyro (rad/s), radar (m).
    c.noise = [5e-6;.001;1e-5;.0001];
    c.useEgo = false;
    c.historySeconds = 6;
    c.observerRates = [3 3.5 3.8 4 5 6 8 12 16 20]; % energy decay (1/s)
    c.observer = retainedMotionObserver.design(c,c.observerRates);
    c.alignmentSeconds = .1;
    c.alignmentSpeedFloor = 9;
    c.gyroWindowSeconds = 1;
    % Straight alignment before admission, then gyro propagation and
    % acceleration correction of each two-fix velocity over one hold.
    yaw = asin(2*c.noise(1)/(c.alignmentSeconds*c.alignmentSpeedFloor)) ...
        +c.noise(3)*c.gyroWindowSeconds;
    velocity = 2*c.noise(1)/c.h+(c.noise(2)+2*c.egoAcceleration*sin(yaw/2))*c.h/2;
    c.readout = [c.noise(1);c.noise(1);yaw;velocity;velocity;c.noise(3)];
    % Inertial heading, longitudinal/lateral speed, yaw rate about trim.
    c.stateWidth = [.0005;.04;.006;.003];
    c.inputWidth = [.001;.01];
    c.slew = [.04;.5];                 % rad/s and force ratio/s
    c.mesh = 16;                        % containment subintervals per hold
    c.tubeDepth = 50;                   % offline powers of the closed-loop map
    c.resolution = 1e-8;                % numerical reserve on the local faces
    c.qpIterations = 500;
end
