function preparation = prepareCollisionAvoidanceController(block,road,cfg)
%prepareCollisionAvoidanceController Warm the raw-sensor controller on a discarded initial block.
    arguments
        block (1,1) struct
        road
        cfg
    end
    assert(isfield(block,'kind') && isequal(string(block.kind),"jointSensorBlock-v1"), ...
        'collisionAvoidanceController:invalidSensorBlock','Warm-up requires a jointSensorBlock-v1 initial block.');
    timer=tic;
    setupJointNlpSolver;
    addpath(fullfile(fileparts(fileparts(mfilename('fullpath'))),'src','estimator'));
    if ~isfield(block,'ellipsoidPrior')
        onlineNrmmTrackingRuntime("prepareTarget",collisionAvoidanceControllerConfig(cfg));
    end
    request=struct('operation',"prepareStep",'block',block,'cfg',cfg,'reference',road,'previousState',[]);
    result=solvePredictiveControl("outputFeedback",request);
    if isfield(block,'ellipsoidPrior')
        info = result.prediction;
        preparation = struct('performed',true,'elapsedSeconds',toc(timer), ...
            'solver',info.solver,'status',info.status,'discardedCommandCount',1, ...
            'nativeBuildRequired',false,'predictiveBarrierValue',info.pcbfValue, ...
            'scope',"Discarded ellipsoid PCBF admission");
        return
    end
    info=result.prediction.metadata;
    preparation=struct('performed',true,'elapsedSeconds',toc(timer), ...
        'optimizationReturned',info.optimizationReturned,'solver',info.solver, ...
        'discardedCommandCount',1,'nativeBuildRequired',false, ...
        'scope',"Raw-sensor controller warm-up with a discarded command");
    if isfield(info,'pcbfValue'),preparation.predictiveBarrierValue=info.pcbfValue;end
end
