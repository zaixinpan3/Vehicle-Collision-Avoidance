function information = buildNrmmObserverKernel()
%buildNrmmObserverKernel Compile the NRMM observer integration kernel.
    root = fileparts(fileparts(mfilename("fullpath")));
    addpath(fullfile(root,"estimator"),fullfile(root,"config"),fullfile(root,"controller"));
    output = fullfile(root,"solver","nrmm");
    if ~isfolder(output),mkdir(output);end
    addpath(output);
    addpath(fullfile(root,'scripts','native'));
    types = nrmmObserverIntervalTypes();
    settings = coder.config("mex");settings.GenerateReport = false;settings.EnableOpenMP = false;
    integrationWrapper = fullfile(output,"nrmmObserverIntegrationKernelV2.m");
    localWriteWrapper(integrationWrapper, ...
        "function [states,firstDerivatives] = nrmmObserverIntegrationKernelV2(state,measurement,design,step,count)\n" ...
        + "[states,firstDerivatives] = nrmmObserverVectorField('integrate',state,measurement,design,step,count);\nend\n");
    clear onlineNrmmTrackingRuntime nrmmObserverIntegrationKernelV2Mex;
    codegen("-config",settings,integrationWrapper, ...
        "-args",types,"-o",fullfile(output,"nrmmObserverIntegrationKernelV2Mex"), ...
        "-d",fullfile(output,"generated"));
    cfg=collisionAvoidanceControllerConfig();
    design=estimatorConfigurationFromController(estimatorControllerIntegrationConfig(),cfg);
    sensors=struct('velocityNoiseMaximum',0,'gyroscopeNoiseMaximum',0,'accelerometerNoiseMaximum',0);
    lateralWrapper=fullfile(output,"nrmmLateralInterval.m");
    localWriteWrapper(lateralWrapper, ...
        "function v=nrmmLateralInterval(velocity,rate,accel,input,model,sensors,cone)\n" ...
        + "s=nrmmEgoCourseGeometry('lateralVelocity',velocity,rate,accel,input,model,sensors,cone);\n" ...
        + "v=[s.center;s.lower;s.upper;s.radius;double(s.consistent);double(s.informative)];\nend\n");
    clear nrmmEgoCourseGeometry nrmmLateralIntervalMex;
    codegen("-config",settings,lateralWrapper,"-args", ...
        {zeros(2,1),0,zeros(2,1),zeros(2,1),coder.typeof(design.observer.ego.model),coder.typeof(sensors),0}, ...
        "-o",fullfile(output,"nrmmLateralIntervalMex"),"-d",fullfile(output,"generated","lateralInterval"));
    calibration=nrmmRollingBounds.calibration(cfg);
    limits=struct('acceleration',0,'bodyAccelerationRate',0,'yawAcceleration',0);
    prior=struct('time',0,'body',zeros(3,2),'tangent',0,'momentum',zeros(1,2));
    intervalWrapper=fullfile(output,"nrmmRollingInterval.m");
    momentumWrapper=fullfile(output,"nrmmRollingMomentum.m");
    localWriteWrapper(intervalWrapper, ...
        "function limits=nrmmRollingInterval(body,r0,r1,noise,u,h,limits,cfg,spread)\n" ...
        + "limits=nrmmRollingBounds.interval(body,r0,r1,noise,u,h,limits,cfg,spread);\nend\n");
    localWriteWrapper(momentumWrapper, ...
        "function next=nrmmRollingMomentum(prior,hasPrior,time,box,available,u,accel,cfg,limits,spread)\n" ...
        + "next=nrmmRollingBounds.momentum(prior,hasPrior,time,box,available,u,accel,cfg,limits,spread);\nend\n");
    clear nrmmRollingIntervalMex nrmmRollingMomentumMex onlineNrmmTrackingRuntime;
    codegen("-config",settings,intervalWrapper,"-args",{zeros(3,2),0,0,0,zeros(2,1),0,limits,calibration,0}, ...
        "-o",fullfile(output,"nrmmRollingIntervalMex"),"-d",fullfile(output,"generated","rollingInterval"));
    codegen("-config",settings,momentumWrapper,"-args",{prior,false,0,zeros(3,2),false,zeros(2,1),zeros(2,1),calibration,limits,0}, ...
        "-o",fullfile(output,"nrmmRollingMomentumMex"),"-d",fullfile(output,"generated","rollingMomentum"));
    blockArgs=localEgoBlockArguments(cfg,design,limits);
    clear nrmmEgoSensorBlockMex onlineNrmmTrackingRuntime;
    codegen("-config",settings,"nrmmEgoSensorBlock","-args",blockArgs, ...
        "-o",fullfile(output,"nrmmEgoSensorBlockMex"),"-d",fullfile(output,"generated","egoSensorBlock"));
    rehash;
    information = struct("binary",fullfile(output,"nrmmObserverIntegrationKernelV2Mex."+mexext), ...
        "lateralIntervalBinary",fullfile(output,"nrmmLateralIntervalMex."+mexext), ...
        "egoBlockBinary",fullfile(output,"nrmmEgoSensorBlockMex."+mexext), ...
        "rollingIntervalBinary",fullfile(output,"nrmmRollingIntervalMex."+mexext), ...
        "rollingMomentumBinary",fullfile(output,"nrmmRollingMomentumMex."+mexext), ...
        "matlabVersion",string(version),"algorithmSource","estimator/nrmmObserverVectorField.m");

end

function args=localEgoBlockArguments(cfg,integration,limits)
    design=nrmmMeasuredEgoDesign(synthesizeNrmmObserverGains(integration.observer));
    orientation=struct('intervals',coder.typeof(zeros(1,2),[Inf 2],[1 0]),'valid',true,'heading',0,'radius',0);
    moment=struct('point',zeros(2,1),'radius',0,'age',0,'remainder',0,'acceleration',0);
    filter=struct('point',zeros(4,1),'gain',zeros(2,1),'generator',coder.typeof(zeros(2,2),[2 Inf],[0 1]), ...
        'samplePeriod',0,'time',0,'positionMoment',moment,'initialPositionPending',false,'positionRadius',0,'velocityRadius',0);
    momentum=struct('time',0,'body',zeros(3,2),'tangent',0,'momentum',zeros(1,2));
    s=struct('state',zeros(15,1),'orientation',orientation,'bodyRadius',0,'valid',true,'time',0,'filter',filter, ...
        'cone',0,'gyro',struct('rate',0,'orientation',orientation),'momentum',momentum);
    args={s,coder.typeof(zeros(6,1),[6 Inf],[0 1]),zeros(2,1),false,0,limits,nrmmRollingBounds.calibration(cfg), ...
        nrmmRollingBounds.settings(cfg),design,0,0};
end

function localWriteWrapper(path, text)
    file = fopen(path,"w");
    assert(file>=0,"buildNrmmObserverKernel:writeFailed","Cannot create generated adapter %s.",path);
    cleanup = onCleanup(@() fclose(file));
    fprintf(file,"%s",compose(text));
    clear cleanup;
end
