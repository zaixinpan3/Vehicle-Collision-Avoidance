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
    request=struct('operation',"prepareStep",'block',block,'cfg',cfg,'reference',road,'previousState',[]);
    result=solvePredictiveControl("outputFeedback",request);
    info = result.prediction;
    preparation = struct('performed',true,'elapsedSeconds',toc(timer), ...
        'solver',info.solver,'status',info.status,'discardedCommandCount',1, ...
        'nativeBuildRequired',false,'predictiveBarrierValue',info.pcbfValue, ...
        'scope',"Discarded ellipsoid PCBF admission");
end
