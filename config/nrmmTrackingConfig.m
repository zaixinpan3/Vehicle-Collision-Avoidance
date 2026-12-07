function cfg = nrmmTrackingConfig()
% nrmmTrackingConfig Physical bounds and sampled NRMM estimator settings.
%
% Geometric gains set the displacement filter and repeated Jordan pole.
% The physical and sensor domains are shared with the Sharma comparator.

    cfg.runtime.samplePeriod = 0.02;                 % s
    cfg.runtime.integrationStepMaximum = 0.005;      % s, RK4 step limit
    % Zero retains constant scalar acceleration and constant curvature.
    % Nonzero rates are model-mismatch experiments for the chirp decoder.
    % The high-gain comparator can accept a separate jerk disturbance.
    cfg.target.model.scalarAccelerationRateMaximum = 0.0; % m/s^3
    cfg.target.model.curvatureRateMaximum = 0.0;      % 1/(m s)

    cfg.geometric.filterPole = 0.7;              % 1/s, displacement memory
    cfg.geometric.headingGain = 1.0;             % 1/s
    cfg.geometric.displacementScale = 0.5;       % m
    cfg.geometric.velocityGain = 2;              % 1/s
    cfg.geometric.targetBandwidth = 6;           % 1/s, repeated Jordan pole
    cfg.geometric.targetOrder = 4;               % number of two-vector moments

    %% Ego operating domain (Assumption 1)
    % The body-frame core permits a zero lower speed. A positive value here
    % declares this scenario's domain; it is not a core stability requirement.
    cfg.ego.domain.speedMinimum = 5.0;               % m/s   V_{E,min}
    cfg.ego.domain.speedMaximum = 20.0;              % m/s   Vbar_E
    cfg.ego.domain.yawRateMaximum = 0.30;            % rad/s omegabar_E
    % Optional true-trajectory envelopes for online error bounds only.
    % Inf means unspecified: a held sample is never treated as exact between
    % arrivals. The bound then uses the existing speed/yaw-rate domains.
    cfg.ego.domain.accelerationNormMaximum = Inf;   % m/s^2
    cfg.ego.domain.bodyAccelerationRateMaximum = Inf; % m/s^3
    cfg.ego.domain.yawAccelerationMaximum = Inf;    % rad/s^2

    %% Forward kinematics for velocity and the parallel yaw observer
    % The course channel estimates side slip pointwise from the measured
    % yaw rate and reconstructed inertial speed using the kinematic single-track relation.
    % sideslipDomainMaximum only selects the invertible principal branch;
    % it is not added as a fixed course-yaw disturbance. The declared
    % yaw-rate mismatch bounds unmodeled rear-tire slip and other departures
    % from omegaE = VE*sin(betaE)/lrE.
    % The ego is the MnCAV test vehicle at its stock curb-weight geometry.
    vehicle = mncavVehicleConfig();
    cfg.ego.yaw.rearAxleDistance = vehicle.rearAxleDistance; % m l_{r,E}
    cfg.ego.yaw.sideslipDomainMaximum = 0.05;        % rad betaDomain_E
    cfg.ego.yaw.singleTrackYawRateMismatchMaximum = 0.02; % rad/s dbar_st
    % The direction certificate uses the position/IMU velocity estimate and its error ball; no
    % reliability score or fixed validity threshold is configured.

    %% Target operating domain
    cfg.target.domain.speedMinimum = 10.0;           % m/s V_{C,min}
    % Used only when the physical speed domain starts at zero.
    cfg.target.domain.regularizationSpeedMinimum = 5.0; % m/s, Cartesian jerk extension
    cfg.target.domain.speedMaximum = 20.0;           % m/s Vbar_C
    cfg.target.domain.scalarAccelerationMaximum = 2.0; % m/s^2 Abar_C
    cfg.target.domain.sideslipMaximum = 0.015;       % rad beta_max
    cfg.target.domain.rearAxleDistance = 1.6;        % m l_r
    cfg.target.domain.relativePositionMaximum = 50.0; % m rhobar
    %% Deterministic sensor error bounds
    % Input contract: GNSS positions are inertial-frame,
    % center-of-mass, lever-arm-compensated samples; IMU acceleration is
    % ego-body-frame at the center of mass, gravity- and lever-arm-
    % compensated; radar relative position is ego-body-frame from the ego
    % center of mass to the tracked target reference point, extrinsics-
    % compensated. Synchronization to one common sample period happens
    % upstream of the observer.
    cfg.measurement.gps.positionNoiseMaximum = 0.12; % m nbar_p
    cfg.ego.positionVelocity.bandwidth = 8.0;       % 1/s, position/IMU fusion
    % Include residual compensation, calibration and bias errors in these
    % deterministic bounds. Neither observer carries a bias state. Acceleration
    % means R(psiE)'*pE_ddot, not the derivative of body-frame velocity.
    cfg.measurement.imu.noiseMaximum = 0.05;         % m/s^2 nbar_a
    cfg.measurement.gyroscope.noiseMaximum = 0.002;  % rad/s nbar_g
    cfg.measurement.radar.noiseMaximum = 0.12;       % m nbar_R
end
