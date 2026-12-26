function preparation = prepareCollisionAvoidanceController(block,road,cfg)
%prepareCollisionAvoidanceController Prepare a prediction without applying it.
    arguments
        block (1,1) struct
        road = []
        cfg = []
    end
    timer = tic;
    [~,~,prediction] = collisionAvoidanceController(block,[],road,cfg,[]);
    preparation = struct('performed',true,'elapsedSeconds',toc(timer), ...
        'solver',prediction.solver,'horizonSteps',prediction.horizonSteps, ...
        'predictiveBarrierValue',prediction.pcbfValue,'strict',prediction.strict, ...
        'discardedCommandCount',double(prediction.strict));
end
