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
    rehash;
    information = struct("binary",fullfile(output,"nrmmObserverIntegrationKernelV2Mex."+mexext), ...
        "lateralIntervalBinary",fullfile(output,"nrmmLateralIntervalMex."+mexext), ...
        "matlabVersion",string(version),"algorithmSource","estimator/nrmmObserverVectorField.m");

end

function localWriteWrapper(path, text)
    file = fopen(path,"w");
    assert(file>=0,"buildNrmmObserverKernel:writeFailed","Cannot create generated adapter %s.",path);
    cleanup = onCleanup(@() fclose(file));
    fprintf(file,"%s",compose(text));
    clear cleanup;
end
