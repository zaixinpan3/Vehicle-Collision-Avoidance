function results = runPcbfAdmissionPriorStudy()
%runPcbfAdmissionPriorStudy Compare one held plan and raw-sensor initialization.
% All three finite priors share the same measured pose and ego state. Replay
% the planner output on the original prior as well as checking its active flag.
    root=fileparts(fileparts(mfilename('fullpath')));
    addpath(fullfile(root,'src','controller'),fullfile(root,'src','estimator'),fullfile(root,'src','config'));
    setupJointNlpSolver;
    cfg=collisionAvoidanceControllerConfig(struct('referenceSpeed',8,'outputFeedback',struct( ...
        'nlpJit',false,'maximumSolveSeconds',1,'initializationSolveSeconds',8)));
    straight=struct('ego',zeros(6,1),'parameters',ones(4,1),'sensorBias',zeros(7,1), ...
        'target',[8;0;pi/2-asin(.4);5;0;0;1.6;2.4;.95;0;0]);
    braking=straight;
    braking.target(5)=-4;
    turning=straight;
    turning.target(6)=asin(.4);
    priors={straight,[straight,braking],[straight,braking,turning]};
    held=zeros(2,1);
    sample=solvePredictiveControl("outputFeedback",struct('operation',"sensor", ...
        'cfg',cfg,'hypothesis',straight,'input',held,'time',0));
    collisionAvoidanceController("warmUp",cfg,[]);
    rows=cell(1,numel(priors));
    for k=1:numel(priors)
        block=struct('kind',"jointSensorBlock-v1",'time',0,'heldInput',held,'samples',sample, ...
            'initialHypotheses',priors{k},'initialEgoState',straight.ego);
        request=struct('operation',"validateInputSequence",'cfg',cfg,'hypotheses',priors{k}, ...
            'input',held,'inputs',zeros(2,20));
        timer=tic;
        fixed=solvePredictiveControl("outputFeedback",request);
        terminalPassed=cellfun(@(trace)isstruct(trace) && isfield(trace,'terminal') && trace.terminal.member, ...
            fixed.trajectories);
        row=struct('labelCount',numel(priors{k}),'neutralAccepted',fixed.accepted, ...
            'neutralCommonMeterSeconds',fixed.commonMeterSeconds,'neutralPairedMeterSeconds',fixed.pairedMeterSeconds, ...
            'neutralTerminalMembers',sum(terminalPassed),'neutralReplaySeconds',toc(timer),'planReturned',false,'targetActive',false, ...
            'originalPriorAccepted',false,'plannerSeconds',NaN,'plannerFailure',"");
        timer=tic;
        try
            [~,~,prediction,state]=collisionAvoidanceController(block,[],[],cfg,[]);
            row.planReturned=true;
        catch failure
            if ~strcmp(failure.identifier,'collisionAvoidanceController:compactNoFeasiblePlan')
                rethrow(failure);
            end
            row.plannerFailure=string(failure.message);
        end
        row.plannerSeconds=toc(timer);
        if row.planReturned
            row.targetActive=prediction.metadata.collisionTargetActive;
            request.inputs=state.fineControls;
            replay=solvePredictiveControl("outputFeedback",request);
            row.originalPriorAccepted=replay.accepted;
        end
        rows{k}=row;
    end
    results=struct2table([rows{:}]);
end
