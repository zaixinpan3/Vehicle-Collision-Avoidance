function campaign = runJointOutputFeedbackScenario(options)
%runJointOutputFeedbackScenario Raw-sensor predictive-control experiments.
% Radar supplies relative position. Detected low-speed targets also supply
% perceived relative body heading. The NRMM observer estimates target motion.
% Pass EllipsoidPrior for a synchronized, in-range paper admission with
% a prepared observer and terminal contract. With no prior this compact
% benchmark supplies the known ego state at initialization. An independent
% ode45 plant generates GNSS position, body IMU, gyro and radar thereafter.
% Physical qualification replays a separate truth-based maneuver before the
% benchmark. RandomSeed governs sensor noise. Only diagnostic fixtures that
% intentionally exercise invalid scenes should disable RequirePhysicalWitness.
% RequireSteering also requires the nominal longitudinal-order argument
% and checks the ego footprint on the replay grid outside the timed call.
% The numerical first variation of the estimated ego state omits nonlinear
% remainders. Reported checks are empirical, with no deterministic guarantee.
    arguments
        options.Scenarios (1,:) string = ["stoppedLead","trafficBrakingLead","trafficHeadOn","trafficCrossing"]
        options.Speeds (1,:) double {mustBePositive,mustBeFinite} = 15
        options.ControllerExecutable (1,1) string = ""
        options.Frames (1,1) double {mustBeInteger,mustBePositive,mustBeFinite} = 200
        options.ControllerConfiguration (1,1) struct = struct()
        options.EllipsoidPrior (1,1) struct = struct()
        options.OutputDirectory (1,1) string = string(tempname)
        options.RandomSeed (1,1) double {mustBeInteger,mustBeNonnegative} = 20261104
        options.RequirePhysicalWitness (1,1) logical = true
        options.RequireSteering (1,1) logical = false
        options.Warmup (1,1) logical = true
        options.DropoutHolds (1,:) double {mustBeInteger,mustBeNonnegative} = []
        options.EgoPositionOffsetMeters (2,1) double {mustBeFinite} = [0;0]
        options.EgoYawOffsetRadians (1,1) double {mustBeFinite} = 0
        options.TargetPositionOffsetMeters (2,1) double {mustBeFinite} = [0;0]
    end
    assert(~options.RequireSteering || options.RequirePhysicalWitness, ...
        'runJointOutputFeedbackScenario:missingBypass','Steering qualification requires an independent bypass.');
    root=fileparts(fileparts(mfilename('fullpath')));
    addpath(fullfile(root,'src','controller'),fullfile(root,'src','config'),fullfile(root,'src','estimator'));
    if ~isfolder(options.OutputDirectory),mkdir(options.OutputDirectory);end
    summaries=struct([]);
    startupTimer=tic;
    native=options.ControllerExecutable~="";
    ellipsoid = ~isempty(fieldnames(options.EllipsoidPrior));
    assert(~(native && ellipsoid),'runJointOutputFeedbackScenario:prior', ...
        'The external executable does not accept an ellipsoid contract.');
    % Keep callbacks and complex priors out of the JSON summary.
    prior = options.EllipsoidPrior;
    options = rmfield(options,'EllipsoidPrior');
    [speeds,~,speedIndex]=unique(options.Speeds,'stable');
    configurations=cell(size(speeds));preparations=cell(size(speeds));
    if native
        client=nativeControllerProcess(options.ControllerExecutable);
        closeClient=onCleanup(@()delete(client));
        profile=client.exchange(struct('type',"profile"));
        assert(isscalar(speeds) && profile.cfg.referenceSpeed==speeds, ...
            'runJointOutputFeedbackScenario:profile','Use the cruise speed compiled into this executable.');
        assert(isfield(profile,'egoObserverFromRawSensors') && profile.egoObserverFromRawSensors, ...
            'runJointOutputFeedbackScenario:nativeObserver','This executable must support GNSS/IMU ego observation.');
        % JSON null represents unbounded configuration scalars in the build.
        nativeCfg=load(fullfile(fileparts(fileparts(options.ControllerExecutable)),'share','configuration.mat'),'cfg');
        cfg=nativeCfg.cfg;
        assert(isequaln(jsondecode(jsonencode(cfg)),profile.cfg), ...
            'runJointOutputFeedbackScenario:profile','The executable and simulation configuration must match.');
        assert(isempty(fieldnames(options.ControllerConfiguration)), ...
            'runJointOutputFeedbackScenario:profile','The executable already contains its controller configuration.');
        configurations{1}=cfg;
        preparations{1}=localNativeWarmup(client,options.Warmup);
    else
        base=collisionAvoidanceControllerConfig(options.ControllerConfiguration);
        if ~ellipsoid && isempty(base.target.observerDomain)
            % Use the complete benchmark population before selecting or observing a target.
            base.target.observerDomain=collisionThreatContract(strings(1,0),options.Speeds, ...
                WindowSeconds=max(20,options.Frames*base.controller.sampleTime),ControllerConfiguration=base);
        end
        if ~ellipsoid
            observer=onlineNrmmTrackingRuntime("prepareTarget",base);
        end
        if exist('casadi.SX','class')~=8,setupJointNlpSolver;end
        for i=1:numel(speeds)
            cfg=base;cfg.referenceSpeed=speeds(i);
            cfg.model.speedMaximum=max(base.model.speedMaximum,1.2*speeds(i));
            configurations{i}=cfg;
            if ellipsoid
                preparations{i}=localWarmup(cfg,false,0);
            else
                preparations{i}=localWarmup(cfg,options.Warmup,observer.domain.speedMaximum);
            end
        end
    end
    campaignWarmupSeconds=0;
    if options.Warmup,campaignWarmupSeconds=toc(startupTimer);end
    for i=1:numel(options.Speeds)
        speed=options.Speeds(i);startup=preparations{speedIndex(i)};
        for name=options.Scenarios
            [x,q,road,cfg]=collisionThreatScenario(name,configurations{speedIndex(i)});
            x(1:2)=x(1:2)+options.EgoPositionOffsetMeters;
            x(3)=x(3)+options.EgoYawOffsetRadians;
            q(1:2)=q(1:2)+options.TargetPositionOffsetMeters;
            reference=road;input=zeros(2,1);time=0;state=[];
            initialClearance=predictiveSafetyGeometry.rectangle(x(1:3), ...
                [cfg.vehicle.length/2;cfg.vehicle.width/2;cfg.vehicle.rectangleOffset],q(1:3),q(8:11));
            truth=localPlant(x);truth.target=q;
            qualification=[];refusalWitness=[];
            if options.RequirePhysicalWitness
                qualification=bypassFeasibilityBaseline(x,q,road,cfg,HalfWidthMeters=road.scenarioHalfWidthMeters);
            end
            admitted=isempty(qualification) || qualification.qualified;
            braking=[];minimumRoadMargin=NaN;
            if options.RequireSteering
                braking=maximumBrakingCollisionBaseline(x,q,cfg);
                admitted=admitted && braking.allLongitudinalPoliciesCertified;
            end

            stream=RandStream('mt19937ar','Seed',options.RandomSeed);
            sample=localSensor(truth,input,cfg,time,stream,false);
            block=localSensorBlock(time,input,sample);
            initialContract = struct('source',"exact ego initial condition",'initialEgoState',x);
            contractScope = "exactInitialEgo;radarAcquisition;nrmmPointMotion";
            model = "gnssImuEgoObserverAndNrmmTargetObserver";
            if ellipsoid
                block.ellipsoidPrior = prior;
                initialContract = struct('source',"supplied ellipsoid prior",'radii',[prior.rs prior.ra prior.rb prior.rq]);
                contractScope = "inRangeAdmissionWithSuppliedTerminalContract";
                model = "sampledEllipsoid";
                if isfield(prior.contract.observer,'flow'),model="continuousEllipsoid";end
                if options.Warmup && admitted
                    warm = prepareCollisionAvoidanceController(block,reference,cfg);
                    startup.seconds = warm.elapsedSeconds;
                    startup.solversReady = true;
                    campaignWarmupSeconds = campaignWarmupSeconds+warm.elapsedSeconds;
                end
            else
                block.initialEgoState=x;
            end
            trace=struct([]);failure="";failurePhase="";minimumClearance=Inf;minimumNodeClearance=Inf;failureCallSeconds=0;
            callSeconds=zeros(1,options.Frames);callCount=0;
            if ~admitted
                failurePhase="scenarioQualification";failure=qualification.reason;
                if options.RequireSteering && qualification.qualified
                    if braking.collisionDetected
                        failure="longitudinalOrderUnverified";
                    else
                        failure="noMaximumBrakingCollision";
                    end
                end
                minimumNodeClearance=initialClearance;
            end
            for frame=1:options.Frames
                if ~admitted,break;end
                if frame==1 && initialClearance<=0
                    minimumNodeClearance=initialClearance;
                    failurePhase="replaySafety";
                    failure="The vehicle footprints touched or overlapped at the initial node.";break;
                end
                callTimer=tic;
                try
                    if native
                        reply=localNativeCall(client,block,reference);
                        command=struct('actuatorInput',reply.actuatorInput(:));
                        prediction=struct('metadata',reply);
                        state=struct('memory',[]);
                    else
                        [command,~,prediction,state]=collisionAvoidanceController(block,[],reference,cfg,state);
                    end
                catch exception
                    failureCallSeconds=toc(callTimer);
                    callCount=callCount+1;callSeconds(callCount)=failureCallSeconds;
                    failurePhase="controller";
                    save(fullfile(options.OutputDirectory,sprintf('%g-%s-failure.mat',speed,name)), ...
                        'block','state','reference','cfg');
                    failure=string(exception.identifier)+": "+string(exception.message);
                    if options.RequirePhysicalWitness && strcmp(exception.identifier,'collisionAvoidanceController:compactNoFeasiblePlan')
                        % Use the true state reached by the executed prefix, including
                        % acquisition delay. This diagnostic never supplies a command.
                        if frame==1
                            refusalWitness=qualification;
                        else
                            refusalWitness=bypassFeasibilityBaseline(truth.ego,truth.target,road,cfg, ...
                                PreviousInput=block.heldInput,HalfWidthMeters=road.scenarioHalfWidthMeters);
                        end
                    end
                    break;
                end
                elapsed=toc(callTimer);callCount=callCount+1;callSeconds(callCount)=elapsed;
                if ellipsoid
                    input = command;
                    memory = [];
                    posteriorCount = NaN;
                    targetEstimate = [];
                    prediction.metadata = struct('source',prediction.source,'area',prediction.area, ...
                        'peak',prediction.peak,'pcbfValue',prediction.pcbfValue,'status',prediction.status);
                else
                    input=command.actuatorInput;
                    memory=state.memory;
                end
                if native
                    posteriorCount=reply.posteriorCount;targetEstimate=reply.targetEstimate;
                elseif ~ellipsoid
                    posteriorCount=numel(state.hypotheses);targetEstimate=localTargetEstimate(state);
                end
                % Read accepted forecast diagnostics outside the timed call.
                forecast=localForecastMetrics(state,q,cfg);
                try
                    [truth,samples,clearance,nodeClearance,replayStates,shortfall]=localReplay(truth,input,cfg,time,stream, ...
                        ismember(frame,options.DropoutHolds));
                catch exception
                    failurePhase="plantReplay";
                    failure=string(exception.identifier)+": "+string(exception.message);break;
                end
                nextBlock=localSensorBlock(time+cfg.controller.sampleTime,input,samples);
                minimumClearance=min(minimumClearance,clearance);
                minimumNodeClearance=min(minimumNodeClearance,nodeClearance);
                entry=struct('time',time,'input',input,'memory',memory, ...
                    'posteriorCount',posteriorCount,'metadata',prediction.metadata, ...
                    'controllerCallSeconds',elapsed,'deadlineMissed',elapsed>cfg.controller.sampleTime, ...
                    'minimumReplayClearanceMeters',clearance,'minimumNodeClearanceMeters',nodeClearance, ...
                    'sampledShortfallMeterSeconds',shortfall, ...
                    'stateAfterHold',truth.ego, ...
                    'rawSensorBlock',samples,'targetEstimateAtDecision',targetEstimate,'forecast',forecast);
                if isempty(trace),trace=entry;else,trace(end+1)=entry;end %#ok<AGROW>
                time=time+cfg.controller.sampleTime;
                % Positive clearance below the planning margin is diagnostic.
                if clearance<=0
                    failurePhase="replaySafety";
                    failure="The independent plant replay detected footprint contact during the hold.";break;
                end
                if options.RequireSteering
                    margin=localRoadMargin(replayStates,road,cfg);
                    minimumRoadMargin=min([minimumRoadMargin,margin],[],'omitnan');
                    if margin<0
                        failurePhase="replayRoad";
                        failure="The independent replay detected an ego footprint outside the road.";break;
                    end
                end
                block=nextBlock;
            end
            outcome="completed";if strlength(failure)>0,outcome="failed";end
            if ~admitted,outcome="unqualifiedScenario";end
            file=fullfile(options.OutputDirectory,sprintf('%g-%s.json',speed,name));
            result=struct('scenario',name,'referenceSpeedMetersPerSecond',speed, ...
                'observationModel',model,'controllerMethod',string(cfg.outputFeedback.method), ...
                'randomSeed',options.RandomSeed, ...
                'outcome',outcome,'requestedFrames',options.Frames,'executedFrames',numel(trace), ...
                'simulatedSeconds',time,'failure',failure,'failurePhase',failurePhase, ...
                'minimumReplayClearanceMeters',minimumClearance,'configuration',cfg, ...
                'collisionCheckScope',"independentPlantReplay", ...
                'minimumNodeClearanceMeters',minimumNodeClearance, ...
                'nodeClearanceSatisfied',~isempty(trace)&&minimumNodeClearance>0&&minimumNodeClearance>=cfg.outputFeedback.clearanceMeters-cfg.outputFeedback.nlpTolerance, ...
                'nodeCollisionDetected',minimumNodeClearance<=0, ...
                'sampledSafetyEvaluated',~isempty(trace), ...
                'sampledClearanceSatisfied',~isempty(trace)&&minimumClearance>0&&minimumClearance>=cfg.outputFeedback.clearanceMeters-cfg.outputFeedback.nlpTolerance, ...
                'sampledCollisionDetected',~isempty(trace)&&minimumClearance<=0, ...
                'initialFootprintClearanceMeters',initialClearance,'initialContactOrOverlap',initialClearance<=0, ...
                'finalSpeedMetersPerSecond',hypot(truth.ego(4),truth.ego(5)), ...
                'finalDistanceToTargetMeters',norm(truth.ego(1:2)-truth.target(1:2)), ...
                'finalLongitudinalProgressMeters',truth.ego(1)-x(1), ...
                'startupWarmupSeconds',startup.seconds,'warmupEnabled',options.Warmup, ...
                'warmupCompletedHolds',startup.holds,'warmupFailure',startup.failure, ...
                'compactSolversReadyBeforeFirstFrame',startup.solversReady,'warmupIpoptCalls',startup.ipoptCalls, ...
                'warmupIpoptIterations',startup.ipoptIterations, ...
                'warmupAvoidanceContinuation',startup.avoidanceContinuation, ...
                'failureCallSeconds',failureCallSeconds, ...
                'initialSensorSample',sample,'initialInformationContract',initialContract, ...
                'initialPlantState',struct('ego',x,'target',q), ...
                'maximumBraking',braking,'minimumEgoRoadMarginMeters',minimumRoadMargin, ...
                'physicalWitness',qualification,'physicalWitnessAtRefusal',refusalWitness, ...
                'initialContractScope',contractScope, ...
                'actualInitialMemberIncluded',false, ...
                'experimentOptions',options, ...
                'robustSafetyCertified',false,'timing',localTiming(callSeconds(1:callCount),cfg.controller.sampleTime), ...
                'trace',trace);
            result.barrier=localBarrierMetrics(trace,cfg.outputFeedback.clearanceMeters);
            result.solverTiming=localSolverTiming(trace);
            result.certificateTiming=localCertificateTiming(trace,callSeconds(1:callCount),cfg.controller.sampleTime);
            localWriteJson(file,result);
            entry=rmfield(result,{'configuration','trace','initialInformationContract','initialPlantState', ...
                'initialSensorSample','physicalWitness','physicalWitnessAtRefusal'});entry.source=file;
            entry.bypassQualified=[];entry.refusalBypassQualified=[];
            if ~isempty(qualification),entry.bypassQualified=qualification.qualified;end
            if ~isempty(refusalWitness),entry.refusalBypassQualified=refusalWitness.qualified;end
            if isempty(summaries),summaries=entry;else,summaries(end+1)=entry;end %#ok<AGROW>
            fprintf('%s at %g m/s: %s, %d/%d holds, mean/max call %.1f/%.1f ms, %d deadline misses\n', ...
                name,speed,outcome,numel(trace),options.Frames,1000*result.timing.meanSeconds, ...
                1000*result.timing.maximumSeconds,result.timing.deadlineMisses);
        end
    end
    campaign=struct('scope',"raw-sensor control with GNSS/IMU ego state and error observation", ...
        'pipeline',string(cfg.outputFeedback.method),'startupWarmupSeconds',campaignWarmupSeconds,'results',summaries);
    localWriteJson(fullfile(options.OutputDirectory,'campaign.json'),campaign);
end

function reply=localNativeCall(client,block,road)
    request=struct('type',"step",'block',block);
    if block.time==0
        request.type="init";
        if isfield(road,'referenceCurve')
            request.reference=road.referenceCurve;
        else
            points=road.centerline;d=points(end,:)-points(1,:);
            request.reference=struct('origin',points(1,:),'heading',atan2(d(2),d(1)), ...
                'curvature',0,'length',norm(d));
        end
    end
    reply=client.exchange(request);
end

function startup=localNativeWarmup(client,enabled)
    startup=struct('seconds',0,'holds',0,'failure',"",'solversReady',false, ...
        'avoidanceContinuation',false,'ipoptCalls',0,'ipoptIterations',NaN);
    if ~enabled,return;end
    clock=tic;
    reply=client.exchange(struct('type',"warmup"));
    startup.solversReady=reply.ipoptAttempts>0;startup.ipoptCalls=reply.ipoptAttempts;
    startup.seconds=toc(clock);
end

function startup=localWarmup(cfg,enabled,targetSpeedMaximum)
    startup=struct('seconds',0,'holds',0,'failure',"",'solversReady',false, ...
        'avoidanceContinuation',false,'ipoptCalls',0,'ipoptIterations',0);
    if ~enabled,return;end
    timer=tic;reference=[-100,0;1000,0];
    discardState=onCleanup(@()collisionAvoidanceController("resetNominalTrajectory"));
    initial=localPlant([0;0;0;cfg.referenceSpeed;0;0]);
    privateTarget=[cfg.collision.encounterRangeMeters/2;cfg.vehicle.width+cfg.target.defaultWidth; ...
        0;0;0;0;cfg.target.rearAxleDistance;cfg.target.defaultLength/2;cfg.target.defaultWidth/2;0;0];
    maximum=min(cfg.referenceSpeed,targetSpeedMaximum);
    probes="stopped";
    if maximum>0,probes=[probes,"receding","approaching","offset"];end
    % The stopped and receding probes must also exercise continuation.
    % This limit applies only to the disposable warm-up, never to admission.
    count=2+ceil(cfg.collision.encounterRangeMeters/(cfg.referenceSpeed*cfg.controller.sampleTime));
    for probe=probes
        state=[];input=zeros(2,1);truth=initial;truth.target=privateTarget;
        ordinaryOnly=probe=="approaching" || probe=="offset";
        switch probe
            case "stopped"
                % Leave enough preview to exercise the constrained
                % correction even with a one-iteration solver.
                truth.target(1:2)=[.75*cfg.collision.encounterRangeMeters;0];
            case "receding"
                truth.target([1,3,4])=[-truth.target(1);pi;maximum];
            case "approaching"
                % Exercise changing clearance witnesses on a closing track.
                truth.target(1:4)=[.55*cfg.collision.encounterRangeMeters;0;pi;maximum];
        end
        targetSpeed=truth.target(4);
        stream=RandStream('mt19937ar','Seed',0);
        sample=localSensor(truth,input,cfg,0,stream,false);
        block=localSensorBlock(0,input,sample);block.initialEgoState=initial.ego;
        prepared=false;continued=false;
        for k=1:count
            if ordinaryOnly && k==2
                % These probes exercise the fast path only. A long offline
                % search allowance would repeatedly run the full fallback.
                privateCfg=cfg;
                privateCfg.outputFeedback.initializationSolveSeconds=min( ...
                    cfg.outputFeedback.initializationSolveSeconds,2*cfg.controller.sampleTime);
                startup=localWarmAdmission(startup,block,reference,privateCfg,state,4);
                break
            end
            if ~prepared
                request=struct('operation',"prepareStep",'cfg',cfg,'reference',reference, ...
                    'block',block,'previousState',state);
                result=solvePredictiveControl("outputFeedback",request);
                if result.prediction.metadata.collisionTargetActive && result.prediction.metadata.nlpAttempts>0
                    % Exercise ordinary acquisition as well as the forced IPOPT
                    % probe, using the same private block and its original prior.
                    % Repeat this disposable call to warm the ordinary MATLAB
                    % and IPOPT paths. Each repetition starts from the same
                    % private prior and consumes no recorded sensor data.
                    startup=localWarmAdmission(startup,block,reference,cfg,state,8);
                end
                command=result.command;prediction=result.prediction;state=result.state;
            else
                [command,~,prediction,state]=collisionAvoidanceController(block,[],reference,cfg,state);
            end
            info=prediction.metadata;
            startup.ipoptCalls=startup.ipoptCalls+info.nlpAttempts;
            startup.ipoptIterations=startup.ipoptIterations+info.nlpIterations;
            continued=prepared && info.collisionTargetActive && info.budgetPhase=="continuation";
            prepared=prepared || (info.collisionTargetActive && info.nlpAttempts>0 && ...
                info.nonlinearDerivativeEvaluations>0 && info.nonlinearValidationPerformed);
            startup.holds=startup.holds+1;
            if continued,break;end
            if k<count
                input=command.actuatorInput;
                [truth,samples]=localReplay(truth,input,cfg,block.time,stream,false);
                block=localSensorBlock(block.time+cfg.controller.sampleTime,input,samples);
            end
        end
        if ordinaryOnly,continue;end
        assert(prepared && continued,'runJointOutputFeedbackScenario:incompleteWarmup', ...
            'Private startup at ego/target speeds %g/%g m/s did not exercise IPOPT, derivatives and active continuation.', ...
            cfg.referenceSpeed,targetSpeed);
    end
    startup.solversReady=true;startup.avoidanceContinuation=true;
    startup.seconds=toc(timer);
end

function startup=localWarmAdmission(startup,block,reference,cfg,state,repetitions)
    for repeat=1:repetitions
        try
            [~,~,ordinary]=collisionAvoidanceController(block,[],reference,cfg,state);
            startup.ipoptCalls=startup.ipoptCalls+ordinary.metadata.nlpAttempts;
            startup.ipoptIterations=startup.ipoptIterations+ordinary.metadata.nlpIterations;
        catch exception
            % A discarded ordinary probe can run out of time. The forced
            % startup and continuation checks still have to succeed.
            if ~strcmp(exception.identifier,'collisionAvoidanceController:compactNoFeasiblePlan')
                rethrow(exception);
            end
        end
    end
end

function timing=localTiming(seconds,deadline)
    ordered=sort(seconds);count=numel(seconds);
    if count==0,ordered=NaN;seconds=NaN;end
    timing=struct('scope',"wholeControllerCallIncludingRejectedCallsExcludingStartupWarmupAndOfflinePlantReplay", ...
        'calls',count,'deadlineSeconds',deadline,'meanSeconds',mean(seconds), ...
        'medianSeconds',median(seconds),'p95Seconds',ordered(max(1,ceil(.95*count))), ...
        'p99Seconds',ordered(max(1,ceil(.99*count))),'maximumSeconds',max(seconds), ...
        'deadlineMisses',sum(seconds>deadline),'deadlineMissRate',sum(seconds>deadline)/count, ...
        'callsOver100Milliseconds',sum(seconds>.1), ...
        'maximumAtOrBelow100Milliseconds',count>0 && all(seconds<=.1));
end

function result=localBarrierMetrics(trace,margin)
    % Only compare decisions belonging to the same active encounter.
    % A missing residual marks admission. Never bridge a range exit.
    result=struct('scope',"sampledPlantAndRepresentedCertificates",'encounters',[]);
    if isempty(trace) || ~all(arrayfun(@(t)isfield(t.metadata,'barrierResidualMeterSeconds'),trace)),return;end
    meta=[trace.metadata];
    active=[meta.collisionTargetActive];
    first=find(active & [true,~active(1:end-1)]);
    last=find(active & [~active(2:end),true]);
    for i=1:numel(first)
        ids=first(i):last(i);
        m=meta(ids);r=[m(2:end).barrierResidualMeterSeconds];
        jumps=[m.positiveAreaJumpMeterSeconds];
        tol=128*eps(max(1,m(1).separationOffsetMeterSeconds))*max([m.horizonSteps]);
        k=find([m.peakDeficitMeters]<margin,1);
        separation=NaN;
        if ~isempty(k),separation=trace(ids(k)).time;end
        peakResidual=NaN;
        if ~isempty(r),peakResidual=max(r);end
        stats=struct('admissionSeconds',trace(ids(1)).time,'holds',numel(ids), ...
            'firstSeparationSeconds',separation,'minimumRepresentedGapMeters',margin-max([m.peakDeficitMeters]), ...
            'minimumReplayGapMeters',min([trace(ids).minimumReplayClearanceMeters]), ...
            'sampledShortfallMeterSeconds',sum([trace(ids).sampledShortfallMeterSeconds]), ...
            'toleranceMeterSeconds',tol,'maximumResidualMeterSeconds',peakResidual, ...
            'residualViolations',nnz(r>tol),'missingResiduals',nnz(~isfinite(r)), ...
            'positiveAreaJumps',nnz(jumps>tol),'extraAreaMeterSeconds',sum(jumps), ...
            'originalSuffixExecutions',nnz([m.originalSuffixUsed]), ...
            'solverTimeouts',nnz(contains(string({m.ipoptStatus}),"Time_Exceeded")), ...
            'maximumLabels',max([m.hypothesisCount]),'maximumKnots',max([m.controlNodes]), ...
            'maximumActiveRank',max([m.normalCorrectionRank]));
        if i==1,result.encounters=stats;else,result.encounters(i)=stats;end
    end
end

function result=localCertificateTiming(trace,seconds,deadline)
    % Only successfully replayed holds carry per-plan certificate metadata.
    % Failed controller calls still contribute to the full-call distribution.
    firstCall=NaN;
    if ~isempty(seconds),firstCall=seconds(1);end
    result=struct('firstCallSeconds',firstCall,'firstTargetAdmissionSeconds',NaN, ...
        'activeContinuations',0,'continuationLatency',localTiming([],deadline), ...
        'inheritedContinuations',0,'inheritedFraction',NaN, ...
        'certificateAttemptsPerContinuation',NaN,'certifiedCandidatesPerContinuation',NaN);
    result.continuationLatency.scope="appliedActiveTargetContinuations";
    if isempty(trace),return;end
    meta={trace.metadata};
    available=cellfun(@(m)all(isfield(m,{'collisionTargetActive','budgetPhase','retainedFinePlanUsed'})),meta);
    if ~all(available)
        result.activeContinuations=NaN;result.inheritedContinuations=NaN;return
    end
    active=cellfun(@(m)m.collisionTargetActive,meta);
    continuation=active & cellfun(@(m)strcmp(m.budgetPhase,'continuation'),meta);
    first=find(active & cellfun(@(m)strcmp(m.budgetPhase,'initialization'),meta),1);
    if ~isempty(first),result.firstTargetAdmissionSeconds=trace(first).controllerCallSeconds;end
    if ~any(continuation),return;end
    counts=meta(continuation);
    result.activeContinuations=numel(counts);
    result.continuationLatency=localTiming([trace(continuation).controllerCallSeconds],deadline);
    result.continuationLatency.scope="appliedActiveTargetContinuations";
    result.inheritedContinuations=sum(cellfun(@(m)m.retainedFinePlanUsed,counts));
    result.inheritedFraction=result.inheritedContinuations/numel(counts);
    if all(cellfun(@(m)all(isfield(m,{'certificateAttempts','certifiedCandidates'})),counts))
        result.certificateAttemptsPerContinuation=mean(cellfun(@(m)m.certificateAttempts,counts));
        result.certifiedCandidatesPerContinuation=mean(cellfun(@(m)m.certifiedCandidates,counts));
    end
    if all(cellfun(@(m)isfield(m,'transferredClearanceHolds'),counts))
        result.transferredClearanceHolds=sum(cellfun(@(m)m.transferredClearanceHolds,counts));
        result.commonPrefixHolds=sum(cellfun(@(m)m.commonPrefixHolds,counts));
        result.duplicateComparisonsSkipped=sum(cellfun(@(m)m.duplicateComparisonsSkipped,counts));
    end
end

function timing=localSolverTiming(trace)
    seconds=[];
    for j=1:numel(trace)
        if isfield(trace(j).metadata,'nlpSeconds'),seconds(end+1)=trace(j).metadata.nlpSeconds;end %#ok<AGROW>
    end
    timing=localTiming(seconds,.1);
    timing.scope="acceptedCallsOptimizationIncludingTrialChecksExcludingCompilationAndRetainedPlanPreparation";
    timing.meanUnder100Milliseconds=~isempty(seconds) && mean(seconds)<.1;
end

function initial=localPlant(x)
    initial=struct('ego',x,'target',[],'parameters',ones(4,1),'sensorBias',zeros(7,1));
end

function block=localSensorBlock(time,input,samples)
    block=struct('kind',"jointSensorBlock-v1",'time',time,'heldInput',input,'samples',samples);
end

function metrics=localForecastMetrics(state,target,cfg)
    % Compare a one-second target envelope with the physical rectangle.
    % Only explicit stored occupancy boxes support the area measurement.
    metrics=struct('oneSecondTargetAreaRatio',NaN,'oneSecondCenterRadiusMeters',NaN, ...
        'representedGapLowerMeters',NaN);
    if ~isfield(state,'retainedTrajectories') || isempty(target),return;end
    node=1+round(1/cfg.controller.sampleTime);
    if abs((node-1)*cfg.controller.sampleTime-1)<1e-10
        ratios=NaN(1,numel(state.retainedTrajectories));
        radii=ratios;
        for j=1:numel(ratios)
            trajectory=state.retainedTrajectories{j};
            if isfield(trajectory,'rangeBoxes') && size(trajectory.rangeBoxes,2)>=node
                radii(j)=norm(trajectory.rangeBoxes(8:9,node));
            end
            if isfield(trajectory,'footprints') && size(trajectory.footprints,2)>=node
                boxes=trajectory.footprints;
                ratios(j)=prod(boxes(8:9,node))/prod(target(8:9));
            end
        end
        if ~isempty(radii) && all(isfinite(radii)),metrics.oneSecondCenterRadiusMeters=max(radii);end
        if ~isempty(ratios) && all(isfinite(ratios)),metrics.oneSecondTargetAreaRatio=max(ratios);end
    end
    if isfield(state,'deficitCertificate') && isfield(state.deficitCertificate,'density')
        % Use the peak of the same density used in the acceptance check.
        density=state.deficitCertificate.density;
        if ~isempty(density)
            metrics.representedGapLowerMeters=cfg.outputFeedback.clearanceMeters- ...
                predictiveSafetyGeometry.peakDeficit(density);
        end
    end
end

function estimate=localTargetEstimate(state)
    estimate=[];
    if isempty(state.hypotheses),return;end
    item=state.hypotheses(1);
    if isempty(item.target),return;end
    estimate=struct('state',item.target,'coordinateFrame',"current ego pose placed at its estimate",'member',1,'lastReturn',item.targetObserver.lastReturn, ...
        'detections',item.targetObserver.detections,'motionInitialized',item.targetObserver.initialized, ...
        'restCompatible',item.targetObserver.restCompatible);
    if item.targetObserver.initialized && ~isempty(item.targetObserver.motionBounds)
        estimate.accelerationIntervalMetersPerSecondSquared=item.targetObserver.motionBounds(:,1);
        estimate.sideslipIntervalRadians=item.targetObserver.motionBounds(:,2);
    end
end

function y=localSensor(truth,input,cfg,time,stream,dropout)
    persistent sensorSettings
    if isempty(sensorSettings),sensorSettings=estimatorControllerIntegrationConfig();end
    y=solvePredictiveControl('outputFeedback',struct('operation',"sensor",'cfg',cfg, ...
        'hypothesis',truth,'input',input,'time',time));
    bounds=cfg.outputFeedback.noiseBounds;
    y.position=y.position+localNoise(stream,.5*bounds(1));
    y.acceleration=y.acceleration+localNoise(stream,.5*bounds(2));
    y.yawRate=y.yawRate+.5*bounds(3)*(2*rand(stream)-1);
    % This generator uses a uniform disk of half the general sensor envelope.
    % Publish its fixed radius with the return, independently of the drawn sample.
    y.radarPositionErrorMeters=.5*bounds(4);
    y.relativePosition=y.relativePosition+localNoise(stream,y.radarPositionErrorMeters);
    if dropout,y.radarAvailable=false;y.relativePosition=[NaN;NaN];end
    y.relativeHeading=NaN;
    if y.radarAvailable && abs(truth.target(4))<=sensorSettings.sensor.radar.perceivedHeadingSpeedMaximum
        % The synthetic perception interface supplies body heading near rest.
        angle=truth.target(3)-truth.ego(3);
        y.relativeHeading=atan2(sin(angle),cos(angle));
    end
end

function noise=localNoise(stream,radius)
    angle=2*pi*rand(stream);noise=radius*sqrt(rand(stream))*[cos(angle);sin(angle)];
end

function margin=localRoadMargin(states,road,cfg)
    shape=[cfg.vehicle.length/2;cfg.vehicle.width/2;cfg.vehicle.rectangleOffset];
    if isfield(road,'drivablePolygons')
        curve=road;
    elseif isfield(road,'referenceCurve')
        curve=road.referenceCurve;
    else
        d=road.centerline(end,:)-road.centerline(1,:);
        curve=struct('origin',road.centerline(1,:).','heading',atan2(d(2),d(1)),'curvature',0);
    end
    margin=Inf;
    for k=1:size(states,2)
        margin=min(margin,scenarioRoadFootprintMargin(states(1:3,k),shape,curve,road.scenarioHalfWidthMeters));
    end
end

function [truth,samples,clearance,nodeClearance,states,shortfall]=localReplay(truth,input,cfg,time,stream,dropout)
    h=cfg.controller.sampleTime;dt=cfg.outputFeedback.sensorPeriod;count=round(h/dt);
    start=truth;ode=ode45(@(~,x)nonlinearBicycleModel.derivative(x,input,cfg),[0,h],truth.ego, ...
        odeset('RelTol',1e-10,'AbsTol',1e-12));
    samples=struct([]);
    for j=1:count
        truth.ego=deval(ode,j*dt);
        if j==count,truth.ego=nonlinearBicycleModel.sampleEndState(truth.ego,input,cfg);end
        if start.target(4)>0
            truth.target=predictiveSafetyGeometry.predictTarget(start.target,j*dt);
            truth.target(5:6)=start.target(5:6);
        end
        y=localSensor(truth,input,cfg,time+j*dt,stream,dropout);
        if isempty(samples),samples=y;else,samples(end+1)=y;end %#ok<AGROW>
    end
    % Integrate the physical plant independently and use the general signed
    % rectangle dual, including for the congruent nominal vehicle bodies.
    times=linspace(0,h,41);states=deval(ode,times);
    q=predictiveSafetyGeometry.predictTarget(start.target,times);
    shape=[cfg.vehicle.length/2;cfg.vehicle.width/2;cfg.vehicle.rectangleOffset];
    gaps=predictiveSafetyGeometry.rectangleClearance(states,q,shape);
    clearance=min(gaps);nodeClearance=min(gaps([1,end]));
    shortfall=trapz(times,max(0,cfg.outputFeedback.clearanceMeters-gaps));
end

function localWriteJson(path,value)
    file=fopen(path,'w');assert(file>=0);cleanup=onCleanup(@()fclose(file));
    fprintf(file,'%s\n',jsonencode(value,PrettyPrint=true));
end
