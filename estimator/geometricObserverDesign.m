function design=geometricObserverDesign(cfg)
% Geometric observer parameters and declared motion and sensor envelopes.
    cfg=invariantEgoObserver.defaults(cfg);
    d=cfg.target.domain;
    turn=d.speedMaximum*sin(d.sideslipMaximum)/d.rearAxleDistance;
    if isfield(d,'yawRateMaximum'),turn=min(turn,d.yawRateMaximum);end
    d.yawRateMaximum=turn;
    acc=hypot(d.scalarAccelerationMaximum,d.speedMaximum*turn);
    if isfield(d,'accelerationNormBound'),acc=min(acc,d.accelerationNormBound);end
    d.accelerationNormBound=acc;
    lambda=cfg.geometric.targetBandwidth;m=cfg.geometric.targetOrder;
    validateattributes(lambda,{'double'},{'scalar','finite','positive'});
    validateattributes(m,{'double'},{'scalar','integer','>=',2,'<=',8});
    assert(m>=3 || d.scalarAccelerationMaximum==0, ...
        'geometricObserverDesign:constantSpeedChart','Two moments require a declared constant speed.');
    j=(1:m).';jet=pinv([-j/lambda,j.*(j+1)/(2*lambda^2)]);
    dt=cfg.runtime.samplePeriod;
    [F,right,W]=kklTargetObserver.stepMatrices(lambda,m,dt);
    design.target=struct('domain',d,'bandwidth',lambda,'order',m,'poles',repmat(lambda,1,m), ...
        'lambda',lambda,'samplePeriod',dt,'F',F,'right',right,'W',W,'jet',jet, ...
        'modelJerkMaximum',hypot(cfg.target.model.scalarAccelerationRateMaximum, ...
        d.speedMaximum^2*cfg.target.model.curvatureRateMaximum));
    design.yaw.courseModel=cfg.ego.yaw;
    design.operatingDomain=struct('egoSpeedMaximum',cfg.ego.domain.speedMaximum, ...
        'egoYawRateMaximum',cfg.ego.domain.yawRateMaximum);
    design.sensors=struct('positionNoiseMaximum',cfg.measurement.gps.positionNoiseMaximum, ...
        'gyroscopeNoiseMaximum',cfg.measurement.gyroscope.noiseMaximum);
end
