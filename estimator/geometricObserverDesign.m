function design=geometricObserverDesign(cfg)
% Geometric observer parameters and declared motion and sensor envelopes.
    d=cfg.target.domain;
    turn=d.speedMaximum*sin(d.sideslipMaximum)/d.rearAxleDistance;
    if isfield(d,'yawRateMaximum'),turn=min(turn,d.yawRateMaximum);end
    d.yawRateMaximum=turn;
    acc=hypot(d.scalarAccelerationMaximum,d.speedMaximum*turn);
    if isfield(d,'accelerationNormBound'),acc=min(acc,d.accelerationNormBound);end
    d.accelerationNormBound=acc;
    omega=cfg.geometric.targetBandwidth;
    validateattributes(omega,{'double'},{'scalar','real','finite','positive'});
    design.target=struct('domain',d,'bandwidth',omega,'poles',omega./(1:3), ...
        'lambda',omega/3,'modelJerkMaximum',hypot(cfg.target.model.scalarAccelerationRateMaximum, ...
        d.speedMaximum^2*cfg.target.model.curvatureRateMaximum));
    design.yaw.courseModel=cfg.ego.yaw;
    design.operatingDomain=struct('egoSpeedMaximum',cfg.ego.domain.speedMaximum, ...
        'egoYawRateMaximum',cfg.ego.domain.yawRateMaximum);
    design.sensors=struct('positionNoiseMaximum',cfg.measurement.gps.positionNoiseMaximum, ...
        'gyroscopeNoiseMaximum',cfg.measurement.gyroscope.noiseMaximum);
end
