function [result,diagnostics,problem] = solvePredictiveControl(interface,request)
%solvePredictiveControl Raw-sensor PCBF with CasADi/IPOPT.
% Rank eligible replays by strict separation, common area and cruise cost.
% validateInputSequence replays request.inputs (2-by-N holds) from the
% supplied hypotheses and previous request.input. Optional request.budget
% supplies labelIds and spentMeterSeconds in hypothesis order, together
% with commonCapMeterSeconds and pairedCapMeterSeconds. Set the optional
% budget.requirePositiveGap to replay the inherited separation requirement.
% These optional offline audit limits reproduce earlier policies. Online
% selection compares the stored suffix and physical replays by scalar score.
% The certificate describes the represented numerical trajectories.
% Pass the controller state's coastProof flag to replay its choice of
% terminal witness. An independent replay enables the coast check by default.
    assert(nargin==2 && (ischar(interface) || isstring(interface)) && isequal(string(interface),"outputFeedback"), ...
        'collisionAvoidanceController:invalidSolverInterface','Expected the outputFeedback interface.');
    % Fixed-type build entries reuse the online numerical functions.
    if isequal(request.operation,"memberPreview")
        [result,diagnostics,problem]=localPreviewDurations( ...
            struct('ego',request.ego,'target',request.target),request.cfg);
        return
    elseif isequal(request.operation,"holdDomain")
        [v,defined,i,g,b]=localCompactModelDomain(request.dense,request.input,request.cfg,size(request.dense,2)-1);
        result=[v;i;g;b;double(defined)];diagnostics=[];problem=[];return
    end
    if ~isfield(request,'callTimer'),request.callTimer=tic;end
    cfg=collisionAvoidanceControllerConfig(request.cfg);
    diagnostics=[];problem=[];
    switch string(request.operation)
        case "predictionKernels"
            % Export the same graphs used by the planner before host JIT.
            cfg.outputFeedback.nlpJit=false;
            kernel=localCompactKernel(cfg,1,true);
            period=cfg.outputFeedback.sensorPeriod;
            samples=round(cfg.controller.sampleTime/period);
            x=casadi.SX.sym('x',6);u=casadi.SX.sym('u',2);p=casadi.SX.sym('p',4);
            dx=nonlinearBicycleModel.symbolicDerivative(x,u,p,cfg);
            imu=casadi.Function('pcbf_imu',{x,u,p},{[dx(4)-x(5)*x(6);dx(5)+x(4)*x(6)]});
            root=casadi.MX.sym('root',6);command=casadi.MX.sym('command',2);
            scales=casadi.MX.sym('scales',4);index=casadi.MX.sym('index');
            [finish,dense]=kernel.hold(root,command,scales);
            samplesForDomain=[root,dense];sample=samplesForDomain(:,index+1);
            variables=[root;command];
            exact=casadi.Function('pcbf_exact_tangent',{root,command,scales,index}, ...
                {densify(jacobian(finish,variables)),densify(jacobian(sample,variables))});
            result=struct('imu',imu,'exactTangent',exact,'hold',kernel.hold,'rollout',kernel.refinedRollout, ...
                'neutralRollout',kernel.neutralRollout,'sensitivity',kernel.sensitivity, ...
                'inference',localOfInferenceKernel(cfg,period,samples));
        case "warmUp"
            result=localWarmIpopt(cfg,request.reference);
        case "sensor"
            result=localOfSensor(request.hypothesis,request.input,cfg,request.time);
        case "advance"
            result=localOfAdvance(request.hypothesis,request.input,cfg,request.duration,request.endOfHold);
        case "condition"
            [result,diagnostics]=localOfCondition(request.hypotheses,request.block,cfg,request.initial);
        case "window"
            result=localOfWindow(localOfValidateHypotheses(request.hypotheses,cfg),0,cfg);
        case "validateInputSequence"
            hypotheses=localOfValidateHypotheses(request.hypotheses,cfg);
            validateattributes(request.inputs,{'double'},{'2d','nrows',2,'nonempty','finite','real'});
            validateattributes(request.input,{'double'},{'size',[2,1],'real','finite'});
            count=size(request.inputs,2);
            assert(count<=cfg.controller.maximumHorizonSteps, ...
                'collisionAvoidanceController:predictionWindowCapacity','Replay exceeds the fixed handoff bound.');
            if isfield(request,'avoidanceSteps')
                avoidance=request.avoidanceSteps;
                validateattributes(avoidance,{'numeric'},{'scalar','integer','positive','<=',count});
            else
                [~,connection]=localPreviewDurations(hypotheses,cfg);
                avoidance=count;
                if count>connection,avoidance=count-connection;end
            end
            boundaries=localCompactBoundaries(count,cfg,avoidance);
            kernel=localCompactKernel(cfg,diff(boundaries),~isempty(hypotheses(1).target));
            hypotheses=localCompactPlanningMembers(hypotheses,cfg,size(request.inputs,2));
            coastProof=true;
            if isfield(request,'coastProof'),coastProof=request.coastProof;end
            anchor={};
            requirePositiveGap=false;
            if isfield(request,'referenceInputs')
                validateattributes(request.referenceInputs,{'double'},{'size',size(request.inputs),'finite','real'});
                [referenceAccepted,reference]=localCompactValidate(request.referenceInputs,hypotheses, ...
                    request.input,kernel,cfg,true,[],[],[],coastProof,requirePositiveGap,{});
                if referenceAccepted,anchor=reference;end
            end
            if isfield(request,'budget') && isfield(request.budget,'requirePositiveGap')
                validateattributes(request.budget.requirePositiveGap,{'logical'},{'scalar'});
                requirePositiveGap=request.budget.requirePositiveGap;
            end
            [valid,traces,violation,~,slacks,transferred,prefixHolds]=localCompactValidate(request.inputs,hypotheses, ...
                request.input,kernel,cfg,true,[],[],[],coastProof,requirePositiveGap,anchor);
            traces=localPublishObserverMotion(traces,hypotheses);
            result=struct('accepted',false,'maximumViolation',violation,'transferredClearanceHolds',transferred,'commonPrefixHolds',prefixHolds,'trajectories',{traces}, ...
                'stageDeficits',slacks,'pcbfDeficit',sum(slacks), ...
                'pcbfValue',Inf,'commonMeterSeconds',Inf,'pairedMeterSeconds',Inf,'peakDeficitMeters',Inf, ...
                'positiveGapRequired',requirePositiveGap,'certificate',[]);
            % Each stage is the mean of the common density on its hold.
            labels=1:numel(hypotheses);
            spent=zeros(size(labels));
            commonCap=Inf;
            pairedCap=Inf;
            if isfield(request,'budget')
                budget=request.budget;
                labels=budget.labelIds;
                spent=budget.spentMeterSeconds;
                validateattributes(labels,{'double'},{'row','numel',numel(hypotheses),'positive','integer','finite'});
                assert(numel(unique(labels))==numel(labels),'Label IDs must be unique in hypothesis order.');
                validateattributes(spent,{'double'},{'size',size(labels),'real','nonnegative','finite'});
                commonCap=budget.commonCapMeterSeconds;
                pairedCap=budget.pairedCapMeterSeconds;
                validateattributes(commonCap,{'double'},{'scalar','real','nonnegative','nonnan'});
                validateattributes(pairedCap,{'double'},{'scalar','real','nonnegative','nonnan'});
            end
            if all(cellfun(@(t)isstruct(t) && isfield(t,'stageMeters'),traces))
                columns=cellfun(@(t)t.stageMeters,traces,'UniformOutput',false);
                stages=[columns{:}];
                h=cfg.controller.sampleTime;
                result.commonMeterSeconds=h*sum(slacks);
                result.pairedMeterSeconds=max(spent+h*sum(stages,1));
                result.peakDeficitMeters=max(cellfun(@(t)t.peakDeficitMeters,traces));
                result.pcbfValue=result.commonMeterSeconds+h*cfg.controller.maximumHorizonSteps*cfg.outputFeedback.clearanceMeters* ...
                    (result.peakDeficitMeters>=cfg.outputFeedback.clearanceMeters);
                result.accepted=valid && isfinite(result.commonMeterSeconds) && isfinite(result.pairedMeterSeconds) ...
                    && result.commonMeterSeconds<=commonCap && result.pairedMeterSeconds<=pairedCap;
                if result.accepted
                    tracesDensity=cellfun(@(t)t.density,traces,'UniformOutput',false);
                    result.certificate=struct('labelIds',labels,'spentMeterSeconds',spent,'stageMeters',stages, ...
                        'hypotheses',request.hypotheses,'configuration',cfg,'holdSeconds',h,'previousInput',request.input, ...
                        'inputs',request.inputs,'terminal',{cellfun(@(t)t.terminal,traces,'UniformOutput',false)}, ...
                        'density',cat(3,tracesDensity{:}),'scope',"representedNumericalTrajectories");
                end
            end
        case "evaluateControlSequence"
            hypotheses=localOfValidateHypotheses(request.hypotheses,cfg);
            nominal=ceil(numel(hypotheses)/2);
            hypotheses=localCompactPlanningMembers(hypotheses,cfg,sum(request.holds));
            controls=request.inputs;holds=request.holds;
            validateattributes(holds,{'double'},{'row','integer','positive','numel',size(controls,2)});
            validateattributes(controls,{'double'},{'2d','nrows',2,'nonempty','finite','real'});
            x=hypotheses(nominal).ego;
            stub=struct('position',x(1:2),'yaw',x(3),'speed',x(4),'lateralVelocity',x(5),'yawRate',x(6));
            reference=[-1000,0;1000,0];if isfield(request,'reference'),reference=request.reference;end
            [~,lane]=readControllerInputs(stub,[],reference,cfg);
            % The sequence evaluator differentiates the reported nonlinear
            % flow. Online IPOPT proposals use the cheaper tangent mesh.
            kernel=localCompactKernel(cfg,holds,~isempty(hypotheses(1).target),cfg.outputFeedback.validationSubsteps);
            model=localPerformanceModel(cfg,hypotheses,request.input,holds,lane,nominal,kernel);
            model=localAddControlMap(model);
            model.labelBudgetRows=true(1,numel(hypotheses));
            [~,rollouts]=localCondensedOracle(controls(:),model,false);
            result=localCondensedOracle(controls(:),model,true,rollouts);
            [result.densityStage,result.labelMeanSum]=localDensityRows(rollouts,model,result.stage);
        case {"step","prepareStep"}
            if isfield(request.block,'ellipsoidPrior') || ...
                    (isstruct(request.previousState) && isfield(request.previousState,'kind') && ...
                     request.previousState.kind=="ellipsoidPcbf-v1")
                [result,diagnostics] = localEllipsoidStep(request,cfg);
            else
                % A detected encounter needs an admission certificate.
                % Existing compact deployments identify their own prior.
                block = request.block;
                if isempty(request.previousState) && ~isfield(block,'initialHypotheses') ...
                        && ~isfield(block,'initialEgoState')
                    localOfValidateBlock(block,cfg);
                    assert(~any([block.samples.radarAvailable]), ...
                        'collisionAvoidanceController:missingInitialInformation', ...
                        'A detected target requires an ellipsoid prior and a terminal contract.');
                end
                [result,diagnostics]=localCompactStep(request,cfg);
            end
        otherwise
            error('collisionAvoidanceController:invalidOutputFeedbackOperation','Unknown joint operation.');
    end
end

function localOfValidateBlock(block,cfg)
    assert(isstruct(block) && isscalar(block) && ...
        all(isfield(block,{'kind','time','heldInput','samples'})), ...
        'collisionAvoidanceController:invalidSensorBlock','A timestamped raw block and previous input are required.');
    validateattributes(block.time,{'double'},{'scalar','real','finite'});
    validateattributes(block.heldInput,{'double'},{'size',[2,1],'real','finite'});
    assert(abs(block.heldInput(2))<=1,'collisionAvoidanceController:invalidSensorBlock','Invalid previous force ratio.');
    assert(isstruct(block.samples) && ~isempty(block.samples), ...
        'collisionAvoidanceController:invalidSensorBlock','The sensor block cannot be empty.');
    for j=1:numel(block.samples)
        y=block.samples(j);
        assert(all(isfield(y,{'time','position','acceleration','yawRate','relativePosition','radarAvailable'})), ...
            'collisionAvoidanceController:invalidSensorBlock','Every raw reading must include its detection flag.');
        validateattributes(y.time,{'double'},{'scalar','real','finite'});
        validateattributes(y.position,{'double'},{'size',[2,1],'real','finite'});
        validateattributes(y.acceleration,{'double'},{'size',[2,1],'real','finite'});
        validateattributes(y.yawRate,{'double'},{'scalar','real','finite'});
        validateattributes(y.radarAvailable,{'logical'},{'scalar'});
        if isfield(y,'radarPositionErrorMeters') && ~isempty(y.radarPositionErrorMeters)
            validateattributes(y.radarPositionErrorMeters,{'double'},{'real','scalar','finite','nonnegative'});
        end
        if isfield(y,'relativeHeading') && ~isempty(y.relativeHeading)
            validateattributes(y.relativeHeading,{'double'},{'real','scalar'});
            assert(isnan(y.relativeHeading) || (y.radarAvailable && isfinite(y.relativeHeading)), ...
                'collisionAvoidanceController:invalidSensorBlock','A relative heading requires a detected target.');
        end
        if y.radarAvailable
            validateattributes(y.relativePosition,{'double'},{'size',[2,1],'real','finite'});
        end
    end
    assert(cfg.model.speedMinimum==0,'collisionAvoidanceController:terminalRestExcluded', ...
        'The joint deployment uses a forward-only physical domain with zero minimum speed.');
end

function hypotheses=localOfInitialHypotheses(block,cfg)
    hypotheses=block.initialHypotheses;
    if ~any([block.samples.radarAvailable]) && isstruct(hypotheses) && isfield(hypotheses,'target')
        [hypotheses.target]=deal([]);
    end
    hypotheses=localOfValidateHypotheses(hypotheses,cfg);
end

function hypotheses = localOfValidateHypotheses(hypotheses,cfg)
    assert(isstruct(hypotheses) && ~isempty(hypotheses) ...
        && numel(hypotheses)<=cfg.outputFeedback.maximumHypotheses, ...
        'collisionAvoidanceController:invalidInitialInformation','Supply a nonempty bounded-size joint ensemble.');
    hasTarget=false(1,numel(hypotheses));
    for j=1:numel(hypotheses)
        assert(all(isfield(hypotheses(j),{'ego','target','parameters','sensorBias'})), ...
            'collisionAvoidanceController:invalidInitialInformation', ...
            'Each hypothesis needs ego, target, persistent parameter scales, and persistent sensor bias.');
        validateattributes(hypotheses(j).ego,{'double'},{'size',[6,1],'real','finite'});
        validateattributes(hypotheses(j).parameters,{'double'},{'size',[4,1],'real','finite','positive'});
        validateattributes(hypotheses(j).sensorBias,{'double'},{'size',[7,1],'real','finite'});
        q=hypotheses(j).target;hasTarget(j)=~isempty(q);
        if hasTarget(j)
            validateattributes(q,{'double'},{'size',[11,1],'real','finite'});
            assert(q(4)>=0 && q(7)>0 && all(q(8:9)>0), ...
                'collisionAvoidanceController:invalidInitialInformation','Invalid target speed or footprint.');
        end
    end
    assert(all(hasTarget==hasTarget(1)), ...
        'collisionAvoidanceController:unsupportedTargetExistenceMixture', ...
        'This finite transcription requires a common target-existence mode.');
end

function cfg = localOfPhysicalConfiguration(hypothesis,cfg)
    % Scales remain attached to their physical hypothesis for its lifetime.
    cfg.tire.corneringStiffness=cfg.tire.corneringStiffness.*hypothesis.parameters(1:2);
    cfg.tire.frictionCoefficient=cfg.tire.frictionCoefficient.*hypothesis.parameters(3:4);
end

function next = localOfAdvance(hypothesis,input,cfg,duration,endOfHold,ego)
    if nargin<6
        flow=localOfInferenceKernel(cfg,duration,1);
        ego=full(flow(hypothesis.ego,input,hypothesis.parameters));
    end
    next=hypothesis;
    next.ego=ego;
    if endOfHold,next.ego=nonlinearBicycleModel.sampleEndState(next.ego,input,cfg);end
    if ~isempty(hypothesis.target) && hypothesis.target(4)>0
        next.target=predictiveSafetyGeometry.predictTarget(hypothesis.target,duration);
        next.target(5:6)=hypothesis.target(5:6);
    end
    % V=0 is an absorbing mode, including when latent A was nonzero.
end

function flow=localOfInferenceKernel(cfg,duration,sampleCount)
    % Match the fixed prediction/replay mesh so conditioned successor roots
    % agree with the previously accepted held-input trajectory.
    persistent keys flows
    key={cfg,duration,sampleCount};index=[];
    for j=1:numel(keys),if isequaln(keys{j},key),index=j;break;end,end
    if isempty(index)
        import casadi.*
        % Align integer sensor blocks with the held-input integration mesh.
        requested=cfg.outputFeedback.validationSubsteps*duration/cfg.controller.sampleTime;
        count=max(1,ceil(requested-8*eps(max(1,requested))));dt=duration/count;
        root=SX.sym('inference_state',6);command=SX.sym('inference_input',2);scale=SX.sym('inference_scale',4);
        options=struct;
        if cfg.outputFeedback.nlpJit
            directory=tempname;mkdir(directory);
            options=struct('jit',true,'compiler','shell','jit_options',struct( ...
                'flags',sprintf('-O%d -march=native -fno-math-errno -ffp-contract=off',cfg.outputFeedback.nlpCompilerOptimization), ...
                'compiler',char(cfg.outputFeedback.nlpCompiler),'directory',[directory,filesep]));
        end
        step=localIntegrationStep(root,command,scale,dt,cfg,options);
        steps=count*sampleCount;
        mapped=step.mapaccum(steps);root=MX.sym('root',6);command=MX.sym('command',2);scale=MX.sym('scale',4);
        states=mapped(root,repmat(command,1,steps),repmat(scale,1,steps));
        flows{end+1}=Function('pcbf_inference',{root,command,scale},{states(:,count:count:end)});keys{end+1}=key;index=numel(keys);
    end
    flow=flows{index};
end

function step=localIntegrationStep(x,u,p,dt,cfg,options,withTangent,neutral)
    import casadi.*
    if nargin<7,withTangent=false;end
    applied=u;
    if nargin>=8 && neutral,applied=SX.zeros(2,1);end
    nominal=localRk4(x,applied,p,dt,cfg);
    coarse={nominal};
    if withTangent,coarse{2}=jacobian(nominal,x);end
    if dt<=cfg.outputFeedback.sensorPeriod/2
        step=Function('pcbf_rk4',{x,u,p},coarse,options);
        return
    end
    coarseStep=Function('pcbf_full_step',{x,u,p},coarse);
    half=localRk4(x,applied,p,dt/2,cfg);fineOutputs={half};
    if withTangent,fineOutputs{2}=jacobian(half,x);end
    halfStep=Function('pcbf_half_step',{x,u,p},fineOutputs);
    root=MX.sym('root',6);command=MX.sym('command',2);scale=MX.sym('scale',4);
    first=halfStep.call({root,command,scale});
    second=halfStep.call({first{1},command,scale});
    if withTangent,second{2}=second{2}*first{2};end
    fine=Function('pcbf_two_halves',{root,command,scale},second);
    choose=Function.if_else('pcbf_select_step',fine,coarseStep);
    % Extrapolate the current body coupling and road load by one substep.
    % Allow either tire-force direction when selecting the integration mesh.
    vx=root(4);range=cfg.model.kinematicSpeedRange;
    drift=dt*(root(5)*root(6)-nonlinearBicycleModel.symbolicRoadLoad(vx,cfg)/cfg.vehicle.m);
    tireSpan=dt*cfg.vehicle.gravity*mmax(cfg.tire.frictionCoefficient(:).*scale(3:4));
    % Near straight rolling, the lateral and yaw damping rates scale as
    % 1/vx. Resolve their shortest nominal time constant with two steps.
    stiffness=cfg.tire.corneringStiffness(:).*scale(1:2);
    lateral=sum1(stiffness)/cfg.vehicle.m;
    yaw=[cfg.vehicle.lf^2,cfg.vehicle.lr^2]*stiffness/cfg.vehicle.Iz;
    upper=fmax(range(2),2*dt*fmax(lateral,yaw));
    refine=(fmax(vx,vx+drift+tireSpan)>=range(1)) & (fmin(vx,vx+drift-tireSpan)<=upper);
    outputs=choose.call({refine,root,command,scale});
    step=Function('pcbf_transition_step',{root,command,scale},outputs,options);
end

function [next,k1,k2,k3,k4]=localRk4(x,u,p,dt,cfg)
    k1=nonlinearBicycleModel.symbolicDerivative(x,u,p,cfg);
    k2=nonlinearBicycleModel.symbolicDerivative(x+dt*k1/2,u,p,cfg);
    k3=nonlinearBicycleModel.symbolicDerivative(x+dt*k2/2,u,p,cfg);
    k4=nonlinearBicycleModel.symbolicDerivative(x+dt*k3,u,p,cfg);
    next=x+dt*(k1+2*k2+2*k3+k4)/6;
end

function y = localOfSensor(hypothesis,input,cfg,time)
    physical=localOfPhysicalConfiguration(hypothesis,cfg);
    [position,acceleration,yawRate]=localOfEgoSensor(hypothesis,input,physical);
    [relative,detected]=localOfRadar(hypothesis,cfg);
    y=struct('time',time,'position',position,'acceleration',acceleration,'yawRate',yawRate, ...
        'relativePosition',relative,'radarAvailable',detected);
end

function [position,acceleration,yawRate]=localOfEgoSensor(hypothesis,input,physical)
    x=hypothesis.ego;bias=hypothesis.sensorBias;
    dx=nonlinearBicycleModel.derivative(x,input,physical);
    position=x(1:2)+bias(1:2);
    acceleration=[dx(4)-x(6)*x(5);dx(5)+x(6)*x(4)]+bias(3:4);
    yawRate=x(6)+bias(5);
end

function [relative,detected]=localOfRadar(hypothesis,cfg)
    relative=NaN(2,1);detected=false;
    if isempty(hypothesis.target),return;end
    x=hypothesis.ego;rotation=[cos(x(3)),sin(x(3));-sin(x(3)),cos(x(3))];
    offset=rotation*(hypothesis.target(1:2)-x(1:2));
    detected=norm(offset)<=cfg.collision.encounterRangeMeters;
    if detected,relative=offset+hypothesis.sensorBias(6:7);end
end

function [posterior,info,observers] = localOfCondition(hypotheses,block,cfg,initial,observers)
    useEgoObserver=nargin>=5;
    if useEgoObserver
        if ~isfield(hypotheses,'egoError'),[hypotheses.egoError]=deal([]);end
        if ~isfield(hypotheses,'egoGenerator'),[hypotheses.egoGenerator]=deal([]);end
        [hypotheses.targetGauge]=deal([]);
    end
    hypotheses=localOfValidateHypotheses(hypotheses,cfg);
    observe=isempty(hypotheses(1).target) || ...
        (isfield(hypotheses,'targetObserver') && ~isempty(hypotheses(1).targetObserver));
    if observe && ~isfield(hypotheses,'targetObserver'),[hypotheses.targetObserver]=deal([]);end
    persistent updateObserver
    if isempty(updateObserver) && (useEgoObserver || observe)
        if exist('onlineNrmmTrackingRuntime','file')~=2
            addpath(fullfile(fileparts(fileparts(mfilename('fullpath'))),'estimator'));
        end
        updateObserver=@onlineNrmmTrackingRuntime;
    end
    keep=false(1,numel(hypotheses));residual=Inf(numel(hypotheses),1);
    next=hypotheses;bounds=cfg.outputFeedback.noiseBounds;
    tolerance=1e-9; % Numerical measurement comparison only; not extra noise.
    % The sensor mesh and model are shared; the persistent physical
    % parameters remain separate arguments for each hypothesis.
    sampleCount=numel(block.samples);
    if ~initial && ~useEgoObserver,flow=localOfInferenceKernel(cfg,cfg.outputFeedback.sensorPeriod,sampleCount);end
    for s=1:numel(hypotheses)
        item=hypotheses(s);excess=-Inf;
        fixes=zeros(4,0);
        if useEgoObserver && observe && ~isempty(item.targetObserver) && ...
                isfield(item.targetObserver,'positionDisk') && all(isfinite(item.targetObserver.positionDisk))
            fixes=[item.targetObserver.positionDisk;item.targetObserver.time];
        end
        if useEgoObserver && observe && ~isempty(item.targetObserver)
            item.targetGauge=struct('origin',item.ego(1:2),'image',item.ego(1:2), ...
                'angle',0,'angleError',0,'positionError',0);
        end
        physical=localOfPhysicalConfiguration(item,cfg);
        % Offline conditioning may instead compare exact physical members.
        if ~initial && ~useEgoObserver,egoSamples=full(flow(item.ego,block.heldInput,item.parameters));end
        egoBlock=[];
        if useEgoObserver && ~initial && isscalar(hypotheses)
            [observers{s},egoBlock]=updateObserver("egoBlock",observers{s},block.samples,block.heldInput,item.sensorBias);
        end
        for j=1:sampleCount
            measured=block.samples(j);
            if useEgoObserver
                previousEgo=item.ego;previousError=item.egoError;
                knownInitialEgo=[];
                if initial && isfield(block,'initialEgoState')
                    knownInitialEgo=block.initialEgoState;
                    innovation=[norm(measured.position-item.sensorBias(1:2)-knownInitialEgo(1:2)); ...
                        abs(measured.yawRate-item.sensorBias(5)-knownInitialEgo(6))];
                    excess=max(excess,max(innovation-bounds([1,3])));
                    if excess>tolerance,break;end
                end
                if isempty(egoBlock)
                    [observers{s},ego]=updateObserver("egoSample",observers{s},measured, ...
                        block.heldInput,item,physical,knownInitialEgo,true,j==sampleCount);
                    item.ego=[ego.egoPositionInertial;ego.egoYaw;ego.egoBodyVelocity;ego.egoYawRate];
                    item.egoError=ego.controllerStateErrorBound;
                    if j==sampleCount
                        if isfield(ego.controllerErrorBound,'generator'),item.egoGenerator=ego.controllerErrorBound.generator;
                        else,item.egoGenerator=diag(item.egoError);end
                    end
                    measuredLimits=ego.measuredHoldBounds;increment=ego.heldYawIncrement;
                else
                    item.ego=egoBlock.states(:,j);item.egoError=egoBlock.errors(:,j);
                    if j==sampleCount,item.egoGenerator=egoBlock.generator;end
                    increment=egoBlock.increments(:,j);
                    measuredLimits=struct('acceleration',egoBlock.limits(1,j),'bodyAccelerationRate',egoBlock.limits(2,j), ...
                        'yawAcceleration',egoBlock.limits(3,j));
                end
                assert(all(isfinite(item.egoError)),'collisionAvoidanceController:egoBoundUnavailable', ...
                    'The ego observer could not enclose its current state.');
                if observe && ~isempty(item.targetObserver)
                    [item.targetObserver,item.targetGauge,fixes]=localTransportTarget(item.targetObserver,item.targetGauge,previousEgo,previousError, ...
                        item.ego,item.egoError,measured.time,measuredLimits,bounds(3), ...
                        physical,observers{s}.observerDesign.egoModel.parameterUncertainty,isfield(observers{s},'straightHeading'),increment,fixes);
                end
                if ~initial && ~observe && ~isempty(item.target)
                    item.target=localCompactTargetNodes(item.target,cfg.outputFeedback.sensorPeriod);
                end
            elseif ~initial
                item=localOfAdvance(item,block.heldInput,cfg,cfg.outputFeedback.sensorPeriod,j==sampleCount,egoSamples(:,j));
            end
            if observe && (measured.radarAvailable || ~isempty(item.targetObserver))
                measuredPosition=[];
                if measured.radarAvailable
                    corrected=measured.relativePosition-item.sensorBias(6:7);
                    radius=cfg.collision.encounterRangeMeters;
                    rho=corrected*min(1,radius/max(norm(corrected),realmin));
                    excess=max(excess,norm(corrected-rho)-bounds(4));
                    yaw=item.ego(3);rotation=[cos(yaw),-sin(yaw);sin(yaw),cos(yaw)];
                    measuredPosition=item.ego(1:2)+rotation*rho;
                end
                relativeHeading=NaN;
                if measured.radarAvailable && isfield(measured,'relativeHeading') && ~isempty(measured.relativeHeading)
                    relativeHeading=measured.relativeHeading;
                end
                positionError=bounds(4);
                if isfield(measured,'radarPositionErrorMeters') && ~isempty(measured.radarPositionErrorMeters)
                    positionError=min(positionError,measured.radarPositionErrorMeters);
                end
                [item.targetObserver,motion]=updateObserver("targetPoint", ...
                    item.targetObserver,measured.time,measuredPosition,item.ego(3),cfg,relativeHeading,positionError);
                if measured.radarAvailable && useEgoObserver
                    % Keep a world-frame fix as well as the relative gauge. A
                    % fresh GNSS measurement then bounds range during coasting.
                    track=item.targetObserver;fixes=fixes(:,fixes(4,:)>=track.acquiredAt);
                    if ~isempty(fixes)
                        % The short chords and the acquisition chord constrain
                        % the same course with the same signed curvature.
                        d=measuredPosition-fixes(1:2,:);lengths=vecnorm(d);
                        chordError=positionError+fixes(3,:);age=measured.time-fixes(4,:);
                        turn=Inf(size(age));
                        if isfield(cfg.target.observerDomain,'yawRateMaximum')
                            turn=cfg.target.observerDomain.yawRateMaximum*age;
                        end
                        curvature=sin(track.motionBounds(:,2))/cfg.target.rearAxleDistance;
                        for k=find(lengths>chordError & age>0 & turn<=pi)
                            bearing=[atan2(d(2,k),d(1,k));asin(chordError(k)/lengths(k))];
                            interval=lengths(k)+[-1;1]*chordError(k);
                            track.courseArc=covariantHighGain.chordBounds( ...
                                track.courseArc,bearing,interval,curvature,turn(k));
                        end
                        item.targetObserver.courseArc=track.courseArc;
                    end
                    fixes(:,end+1)=[measuredPosition;positionError;measured.time];
                    fix=struct('time',measured.time,'position',measured.position-item.sensorBias(1:2)+rotation*rho, ...
                        'radius',bounds(1)+positionError+2*norm(rho)*sin(min(pi,item.egoError(3))/2), ...
                        'speed',track.speedUpper,'acceleration',track.motionBounds(2,1));
                    item.targetObserver.worldFix=fix;
                end
                positionBox=item.targetObserver.positionBounds;
                if ~isempty(positionBox) && any(positionBox(:,1)>positionBox(:,2)+tolerance)
                    excess=Inf;break
                end
                if item.targetObserver.initialized && isempty(motion)
                    % The current parameter enclosure is empty.
                    excess=Inf;break
                end
                if measured.radarAvailable && ~isempty(motion)
                    % Use the filtered position inside both the detection
                    % disk and the current bounded position observation.
                    filtered=rotation.'*(item.targetObserver.state(1:2)-item.ego(1:2));
                    filtered=filtered*min(1,radius/max(norm(filtered),realmin));
                    delta=filtered-rho;
                    room=max(0,bounds(4)-norm(corrected-rho));
                    center=measuredPosition+rotation*(min(1,room/max(norm(delta),realmin))*delta);
                    item.target=[center;motion;cfg.target.rearAxleDistance; ...
                        cfg.target.defaultLength/2;cfg.target.defaultWidth/2;0;0];
                elseif measured.radarAvailable && ~item.targetObserver.initialized
                    % Reacquisition invalidates the expired motion estimate.
                    item.target=[];
                elseif ~isempty(motion)
                    item.target=[item.targetObserver.state(1:2);motion;cfg.target.rearAxleDistance; ...
                        cfg.target.defaultLength/2;cfg.target.defaultWidth/2;0;0];
                end
            end
            if ~useEgoObserver
                [position,acceleration,yawRate]=localOfEgoSensor(item,block.heldInput,physical);
                errors=[norm(measured.position-position); ...
                    norm(measured.acceleration-acceleration);abs(measured.yawRate-yawRate)];
                excess=max(excess,max(errors-bounds(1:3)));
            end
            if measured.radarAvailable && ~observe
                [relative,detected]=localOfRadar(item,cfg);
                radarRadius=bounds(4);headingRadius=0;
                if useEgoObserver
                    headingRadius=item.egoError(3);
                    offset=item.target(1:2)-item.ego(1:2);
                    Q=predictiveSafetyGeometry.direction(item.ego(3));
                    relative=[Q,[-Q(2);Q(1)]].'*offset+item.sensorBias(6:7);
                    detected=norm(offset)<=cfg.collision.encounterRangeMeters+item.egoError(1);
                    radarRadius=radarRadius+item.egoError(1)+2*norm(offset)*sin(headingRadius/2);
                end
                if ~detected
                    excess=Inf;
                else
                    excess=max(excess,norm(measured.relativePosition-relative)-radarRadius);
                    if isfield(measured,'relativeHeading') && ~isempty(measured.relativeHeading) && isfinite(measured.relativeHeading)
                        angle=item.target(3)-item.ego(3)-measured.relativeHeading;
                        excess=max(excess,abs(atan2(sin(angle),cos(angle)))-headingRadius);
                    end
                end
            end
            % A missed return alone cannot establish target departure.
        end
        next(s)=item;residual(s)=excess;keep(s)=excess<=tolerance;
    end
    assert(any(keep),'collisionAvoidanceController:emptyJointInformation', ...
        'No retained physical hypothesis explains the complete raw block. No command or memory reset is authorized.');
    posterior=next(keep);
    if observe && any(arrayfun(@(s)isempty(s.target),posterior))
        % The common planner starts when every surviving ego hypothesis has
        % a full current target estimate.
        [posterior.target]=deal([]);
    end
    info=struct('priorCount',numel(hypotheses),'posteriorCount',nnz(keep), ...
        'retainedIndices',find(keep),'maximumNoiseExcess',residual, ...
        'rawReadingsConditioned',numel(block.samples),'representation',"finiteConsistentHypotheses");
    if observe,info.representation="finiteEgoHypothesesWithNrmmTargetPoint";end
    if useEgoObserver
        observers=observers(keep);
        info.representation="egoObserverAndNrmmTarget";
    end
end

function [track,gauge,fixes]=localTransportTarget(track,gauge,old,errors,current,currentError,time,limits,gyroNoise,cfg,spread,straight,measuredIncrement,fixes)
% Transport the target through the measured ego increment in the old axes.
    dt=time-track.time;
    turn=dt*(old(6)+current(6))/2;
    angle=current(3)-old(3)-turn;
    R=[cos(angle),-sin(angle);sin(angle),cos(angle)];
    Q=[cos(old(3)),-sin(old(3));sin(old(3)),cos(old(3))];
    Rt=[cos(turn),-sin(turn);sin(turn),cos(turn)];
    yawRadius=gyroNoise*dt+dt^2*limits.yawAcceleration/4;
    a=limits.acceleration;angular=limits.yawAcceleration;
    maxRate=abs(old(6))+errors(6)+dt*angular;
    maxSpeed=norm(old(4:5))+norm(errors(4:5))+dt*a;
    bodyRate=a+maxRate*maxSpeed;
    vxMin=old(4)-errors(4)-dt*bodyRate;
    if vxMin>max(cfg.model.kinematicSpeedRange(2),cfg.model.scheduleSpeedFloor)
        % For fixed actuation only the lateral tire forces change yaw torque.
        % On the adhesion branch |dFy/dalpha| <= C + (3Q)^2/C.
        % The Fiala slope is zero beyond saturation and continuous at the join.
        tire=nonlinearBicycleModel.tireParameters(cfg);
        stiffness=tire.corneringStiffness(:);
        capacity=(1+spread)*tire.longitudinalForceScale(:);
        slope=(1+spread)*stiffness+9*capacity.^2./((1-spread)*stiffness);
        arms=[cfg.vehicle.lf;cfg.vehicle.lr];
        slipRate=(1.5*bodyRate+arms*angular)/vxMin;
        jerk=sum(arms.*slope.*slipRate)/cfg.vehicle.Iz;
        yawRadius=gyroNoise*dt+min(dt^2*angular/4,dt^3*jerk/12);
    end
    if ~isempty(measuredIncrement)
        yawRadius=min(yawRadius,abs(measuredIncrement(1)-turn)+measuredIncrement(2));
    end
    if straight,yawRadius=0;end
    chord=2*sin(min(pi,yawRadius)/2);
    origin=old(1:2)+dt/2*Q*(old(4:5)+Rt*current(4:5));
    shift=current(1:2)-R*origin;
    travel=dt/2*(norm(errors(4:5))+norm(currentError(4:5))+chord*norm(current(4:5))) ...
        +dt^2*a/4;
    if ~isempty(fixes)
        fixes(3,:)=fixes(3,:)+travel+chord*vecnorm(fixes(1:2,:)-origin);
        fixes(1:2,:)=R*fixes(1:2,:)+shift;
    end
    if ~isempty(gauge)
        gauge.positionError=gauge.positionError+travel+chord*norm(gauge.image-origin);
        gauge.image=R*gauge.image+shift;
        gauge.angle=gauge.angle+angle;gauge.angleError=gauge.angleError+yawRadius;
    end
    if isfield(track,'targetChain') && isfield(track.targetChain,'P')
        track.targetChain=covariantHighGain.transport(track.targetChain,R,shift,origin,travel,chord);
    end
    noise=chord*vecnorm([track.center(:,1)-origin,track.center(:,2:3)]).';
    noise(1)=noise(1)+travel;
    if isfield(track,'motionStrips')
        strips=track.motionStrips;
        lever=vecnorm(strips.center-origin)+vecnorm(strips.width);
        strips.width=abs(R)*strips.width+travel+chord*lever;
        strips.center=R*strips.center+shift;
        track.motionStrips=strips;
    end
    if isfield(track,'positionMoment')
        m=track.positionMoment;
        if ~isfield(m,'extent'),m.extent=zeros(2,1);end
        m.radius=m.radius+dt^2*a/4+chord*(dt/2*norm(current(4:5))+norm(m.point-origin)+norm(m.extent));
        m.extent=abs(Rt.')*(m.extent+dt/2*errors(4:5))+dt/2*currentError(4:5);
        m.point=R*m.point+shift;
        track.positionMoment=m;
    end
    if isfield(track,'courseArc')
        track.courseArc(1)=track.courseArc(1)+angle;
        track.courseArc(2)=min(pi,track.courseArc(2)+yawRadius);
    end
    track.center=R*track.center;
    track.center(:,1)=track.center(:,1)+shift;
    point=R*reshape(track.state,2,3);point(:,1)=point(:,1)+shift;track.state=point(:);
    track.generators=[track.generators,diag(noise)];
    box=track.velocityBounds;middle=mean(box,2);half=diff(box,1,2)/2;
    % Re-express the inherited componentwise velocity enclosure as well.
    radius=abs(R)*half+chord*(norm(middle)+norm(half));
    track.velocityBounds=R*middle+[-radius,radius];
    track.heading=track.heading+angle;
end

function window = localOfWindow(hypotheses,inheritedCount,cfg)
    % Select coverage directly, before optimization; never try increasing
    % lengths until a solve succeeds. This is an engineering time scale,
    % not a certified Fiala stopping-time or feasibility upper bound.
    h=cfg.controller.sampleTime;
    speed=max(arrayfun(@(s)hypot(s.ego(4),s.ego(5)),hypotheses));
    [avoidance,connection,requested]=localPreviewDurations(hypotheses,cfg);
    count=max(inheritedCount,avoidance+connection);
    assert(count<=cfg.controller.maximumHorizonSteps, ...
        'collisionAvoidanceController:predictionWindowCapacity', ...
        'The selected %.3g s preview needs %d stages, exceeding the configured capacity %g. It was not truncated.', ...
        count*h,count,cfg.controller.maximumHorizonSteps);
    window=struct('source',"calculatedPreview",'requestedSeconds',requested,'allocatedSeconds',count*h, ...
        'horizonSteps',count,'avoidanceSteps',count-connection,'connectionSteps',connection, ...
        'speedUpperMetersPerSecond',speed, ...
        'inheritedHorizonSteps',inheritedCount,'feasibilityCertified',false);
end

function [avoidance,connection,requested]=localPreviewDurations(hypotheses,cfg)
    of=cfg.outputFeedback;h=cfg.controller.sampleTime;
    requested=0;connectionTime=0;
    egoRadius=hypot(cfg.vehicle.length/2,cfg.vehicle.width/2)+norm(cfg.vehicle.rectangleOffset);
    lateralAcceleration=cfg.planner.lateralAccelerationFraction*min(cfg.tire.frictionCoefficient)*cfg.vehicle.gravity;
    for member=hypotheses(:).'
        x=member.ego;q=member.target;
        egoSpeed=hypot(x(4),x(5));
        brakingTime=egoSpeed/of.previewDecelerationMetersPerSecondSquared+of.previewSettlingSeconds;
        leg=brakingTime;
        if ~isempty(q)
            body=predictiveSafetyGeometry.direction(x(3));left=[-body(2);body(1)];
            targetCourse=predictiveSafetyGeometry.direction(q(3)+q(6));
            relativeVelocity=[body,left]*x(4:5)-q(4)*targetCourse;
            span=2*(egoRadius+norm(q(8:9))+norm(q(10:11)));
            % Along the target course, positive relative velocity can carry
            % the ego past the target. Crossing traffic may have no such motion.
            passingSpeed=relativeVelocity.'*targetCourse;
            passTime=Inf;approachTime=Inf;
            if passingSpeed>0
                passTime=span/passingSpeed;
                approachTime=max(0,(q(1:2)-x(1:2)).'*targetCourse)/passingSpeed;
            end
            angle=q(3)-x(3);
            width=cfg.vehicle.width/2+abs(sin(angle))*q(8)+abs(cos(angle))*q(9)+of.clearanceMeters;
            lateralTime=2*sqrt(width/lateralAcceleration);
            leg=min(max(brakingTime,lateralTime),approachTime+lateralTime);
            leg=max(leg,span/max(egoSpeed,cfg.referenceSpeed));
            connectionTime=max(connectionTime,min(passTime,2*sqrt(span/lateralAcceleration)));
        end
        requested=max(requested,max(2*h,leg));
    end
    resolution=of.horizonResolutionSeconds;
    avoidance=ceil(resolution*ceil(requested/resolution)/h);
    connection=ceil(resolution*ceil(connectionTime/resolution)/h);
end

function [result,info] = localCompactStep(request,cfg)
    % Fixed inference and a condensed PCBF solve with exact geometry dual values.
    timer=request.callTimer;block=request.block;prior=request.previousState;initial=isempty(prior);
    localOfValidateBlock(block,cfg);
    sensorCount=cfg.controller.sampleTime/cfg.outputFeedback.sensorPeriod;
    assert(abs(sensorCount-round(sensorCount))<1e-10 && sensorCount>=2 && mod(round(sensorCount),2)==0, ...
        'collisionAvoidanceController:invalidSensorGrid','A hold needs an even integer number of sensor samples.');
    assert(~cfg.controller.enforceRoadBoundaries, ...
        'collisionAvoidanceController:unsupportedCompactRoadConstraint', ...
        'Hard road-boundary constraints are not implemented by this transcription.');
    if isempty(request.reference),request.reference=[-1000,0;1000,0];end
    if initial
        assert(numel(block.samples)==1 && abs(block.samples.time-block.time)<1e-9, ...
            'collisionAvoidanceController:invalidInitialBlock','Initialization uses the current reading.');
        assert(~isfield(block,'initialMemory') && ~isfield(block,'initialPolicies'), ...
            'collisionAvoidanceController:unsupportedCompactMemory','The compact controller has no optimized memory map.');
        p=block.samples.position;
        if ~isfield(block,'initialHypotheses')
            block.initialHypotheses=struct('ego',zeros(6,1),'target',[], ...
                'parameters',ones(4,1),'sensorBias',zeros(7,1));
        end
        hypotheses=localOfInitialHypotheses(block,cfg);
        if isfield(block,'initialEgoState')
            validateattributes(block.initialEgoState,{'double'},{'size',[6,1],'real','finite'});
        else
            stub=struct('position',p,'yaw',0,'speed',cfg.referenceSpeed,'lateralVelocity',0,'yawRate',0);
            [~,path]=readControllerInputs(stub,[],request.reference,cfg);
            for j=1:numel(hypotheses)
                position=p-hypotheses(j).sensorBias(1:2);
                projection=predictiveSafetyGeometry.project(position,path);
                hypotheses(j).ego=[position;projection.heading;cfg.referenceSpeed;0;block.samples.yawRate-hypotheses(j).sensorBias(5)];
            end
        end
        observers=cell(size(hypotheses));
        inherited=0;
    else
        assert(isfield(prior,'kind') && prior.kind=="compactOutputFeedback-v3", ...
            'collisionAvoidanceController:incompatibleContinuation','Expected a compact controller continuation.');
        previousCfg=prior.configuration;
        % A search deadline does not enter the dynamics or plan certificate.
        previousCfg.outputFeedback.maximumSolveSeconds=cfg.outputFeedback.maximumSolveSeconds;
        previousCfg.outputFeedback.initializationSolveSeconds=cfg.outputFeedback.initializationSolveSeconds;
        % Clearance changes preserve inference and dynamics. A stored plan
        % is only a candidate until replay under the current margin passes.
        previousCfg.outputFeedback.clearanceMeters=cfg.outputFeedback.clearanceMeters;
        assert(isequaln(previousCfg,cfg) && isequaln(prior.reference,request.reference), ...
            'collisionAvoidanceController:changedContinuationProblem','The continuation contract changed.');
        assert(~isfield(block,'initialEgoState') && ~isfield(block,'initialHypotheses') && ~isfield(block,'initialMemory') && ~isfield(block,'initialPolicies'), ...
            'collisionAvoidanceController:informationReset','Continuation cannot reset its information.');
        sensorCount=round(cfg.controller.sampleTime/cfg.outputFeedback.sensorPeriod);
        times=prior.time+(1:sensorCount)*cfg.outputFeedback.sensorPeriod;
        assert(abs(block.time-prior.time-cfg.controller.sampleTime)<1e-9 && ...
            numel(block.samples)==numel(times) && max(abs([block.samples.time]-times))<1e-9, ...
            'collisionAvoidanceController:invalidSensorGrid','Receive the complete consecutive block.');
        assert(norm(block.heldInput-prior.appliedInput,Inf)<1e-12, ...
            'collisionAvoidanceController:actuationMismatch','Measurements must use the committed input.');
        hypotheses=prior.hypotheses;observers=prior.egoObservers;inherited=size(prior.fineControls,2)-1;
    end
    clock=tic;[hypotheses,conditioning,observers]=localOfCondition(hypotheses,block,cfg,initial,observers);
    inferenceSeconds=toc(clock);
    % A dropout alone gives no range information. Keep the physical target
    % in the posterior even when all surviving members place it outside.
    planning=hypotheses;
    inRange=false;
    for member=hypotheses(:).'
        if isempty(member.target),continue;end
        nearest=member.target(1:2);
        if isfield(member,'targetObserver') && isstruct(member.targetObserver) && ...
                isfield(member.targetObserver,'positionBounds') && ~isempty(member.targetObserver.positionBounds)
            box=member.targetObserver.positionBounds;
            nearest=min(box(:,2),max(box(:,1),member.ego(1:2)));
        end
        range=cfg.collision.encounterRangeMeters;
        if ~isfield(member,'targetObserver') || isempty(member.targetObserver),range=range+member.egoError(1);end
        if ~block.samples(end).radarAvailable && isfield(member,'targetObserver') && ...
                isstruct(member.targetObserver) && isfield(member.targetObserver,'worldFix')
            fix=member.targetObserver.worldFix;dt=block.time-fix.time;
            duration=dt;
            if fix.acceleration<0,duration=min(dt,fix.speed/(-fix.acceleration));end
            travel=fix.speed*duration+fix.acceleration*duration^2/2;
            if fix.speed==0,travel=0;end
            gnss=block.samples(end).position-member.sensorBias(1:2);
            if norm(gnss-fix.position)>range+fix.radius+cfg.outputFeedback.noiseBounds(1)+travel
                continue
            end
        end
        if norm(nearest-member.ego(1:2))<=range,inRange=true;break;end
    end
    firstRadarTime=[];
    if ~initial,firstRadarTime=prior.firstRadarTime;end
    if isempty(firstRadarTime)
        hit=find([block.samples.radarAvailable],1);
        if ~isempty(hit),firstRadarTime=block.samples(hit).time;end
    end
    targetReady=all(arrayfun(@(s)~isempty(s.target),hypotheses));
    % A confirmed range exit ends the encounter. A new encounter starts
    % on detection; coasting uncertainty alone cannot supply a new target.
    detected=any([block.samples.radarAvailable]);
    knownMotion=targetReady && (~isfield(hypotheses,'targetObserver') || all(cellfun(@isempty,{hypotheses.targetObserver})));
    engaged=knownMotion || detected || (~initial && prior.collisionTargetActive);
    active=targetReady && engaged && (block.samples(end).radarAvailable || inRange);
    if active && ~initial && ~detected && isfield(prior,'successorOutsideRange') && ...
            all(prior.successorOutsideRange(conditioning.retainedIndices))
        active=false;
    end
    if ~active
        [planning.target]=deal([]);
        % Once the encounter is inactive and its track has expired, the next
        % detection starts a fresh NRMM prior even if it arrives immediately.
        if isfield(hypotheses,'targetObserver') && all(cellfun(@(track) ...
                isstruct(track) && isfield(track,'expired') && track.expired,{hypotheses.targetObserver}))
            [hypotheses.target]=deal([]);[hypotheses.targetObserver]=deal([]);
            [planning.targetObserver]=deal([]);targetReady=false;
        end
    end
    % Acquisition adds collision obligations absent from a cruise-only suffix.
    if active && ~initial && ~prior.collisionTargetActive,inherited=0;end
    try
        window=localOfWindow(planning,inherited,cfg);
    catch exception
        % Refuse an oversized new preview. A stored chain has its own
        % deadline and needs no extension to this requested duration.
        if ~strcmp(exception.identifier,'collisionAvoidanceController:predictionWindowCapacity') || ...
                ~active || initial || ~localStoredPlanAvailable(prior,cfg)
            rethrow(exception)
        end
        n=max(1,inherited);
        window=struct('source',"suffixOnly",'requestedSeconds',NaN,'allocatedSeconds',n*cfg.controller.sampleTime, ...
            'horizonSteps',n,'avoidanceSteps',n,'connectionSteps',0,'speedUpperMetersPerSecond',NaN, ...
            'inheritedHorizonSteps',inherited,'feasibilityCertified',false);
    end
    % Once a target falls behind, try a short nominal prefix with the
    % actual terminal continuation. Relative position only schedules the
    % test. A failed test leaves the complete inherited plan available.
    probe=window.source~="suffixOnly" && cfg.outputFeedback.earlyHandoff && active && ~initial && prior.collisionTargetActive && ...
        prior.pcbfDeficit==0 && prior.terminal.member && window.horizonSteps>2 && ...
        cfg.outputFeedback.clearanceMeters==prior.configuration.outputFeedback.clearanceMeters && ...
        ~strcmp(request.operation,"prepareStep") && all(arrayfun(@localBehind,planning));
    forecastSeconds=0;
    for short=double(probe):-1:0
        candidate=window;
        if short
            candidate.source="earlyHandoff";
            candidate.horizonSteps=2;
            candidate.allocatedSeconds=2*cfg.controller.sampleTime;
            candidate.avoidanceSteps=2;
            candidate.connectionSteps=0;
        end
        holds=diff(localCompactBoundaries(candidate.horizonSteps,cfg,candidate.avoidanceSteps));
        forecastClock=tic;
        [members,consistent]=localCompactPlanningMembers(planning,cfg,sum(holds),prior,conditioning.retainedIndices);
        members=localCacheTargetGrid(members,sum(holds),cfg.controller.sampleTime);
        forecastSeconds=forecastSeconds+toc(forecastClock);
        if short && ~all(consistent),continue;end
        assert(any(consistent),'collisionAvoidanceController:emptyJointInformation', ...
            'No current target enclosure meets its inherited motion and footprint bounds.');
        filtered=conditioning;
        filtered.maximumNoiseExcess(conditioning.retainedIndices(~consistent))=Inf;
        filtered.retainedIndices=conditioning.retainedIndices(consistent);
        filtered.posteriorCount=nnz(consistent);
        % A representative supplies the nominal dynamics. All surviving
        % members are replayed before accepting a control sequence.
        survivors=hypotheses(consistent);
        values=[survivors.ego];[~,nominal]=min(sum((values-mean(values,2)).^2,1));item=survivors(nominal);
        x=item.ego;
        stub=struct('position',x(1:2),'yaw',x(3),'speed',x(4),'lateralVelocity',x(5),'yawRate',x(6));
        if ~initial && isfield(prior,'referenceLane')
            lane=prior.referenceLane;
        else
            [~,lane]=readControllerInputs(stub,[],request.reference,cfg);
        end
        [result,info]=localCondensedSolve(request,cfg,members(consistent),filtered,candidate,holds,lane,nominal,timer,inferenceSeconds);
        if ~isempty(result),break;end
    end
    info.earlyHandoffAttempted=probe;
    hypotheses=survivors;conditioning=filtered;
    % Only explicit paths are pose-independent. An empty road description
    % can request a new straight reference through the current ego pose.
    ref=request.reference;
    if isnumeric(ref) || (isstruct(ref) && ((isfield(ref,'referenceCurve') && ~isempty(ref.referenceCurve)) || ...
            (isfield(ref,'centerline') && ~isempty(ref.centerline)) || (~isfield(ref,'centerline') && isfield(ref,'points') && ~isempty(ref.points))))
        result.state.referenceLane=lane;
    end
    result.state.egoObservers=observers(consistent);
    info.targetForecastSeconds=forecastSeconds;
    info.egoStateEstimate=item.ego;
    info.egoStateErrorBound=item.egoError;
    info.egoPredictionScope="initial-state first variation along the trial controls";
    info.conditioning=conditioning;result.state.conditioning=conditioning;
    info.hypothesisCount=numel(hypotheses);
    info.collisionTargetActive=active;
    info.targetEstimateReady=targetReady;
    info.firstRadarTime=firstRadarTime;
    result.prediction.metadata=info;
    result.prediction.information=hypotheses;
    result.state.hypotheses=hypotheses;
    result.state.targetEstimateReady=targetReady;
    result.state.firstRadarTime=firstRadarTime;
    result.state.targetEnteredRange=~isempty(firstRadarTime);
    result.state.collisionTargetActive=active;
end

function behind=localBehind(member)
    behind=~isempty(member.target) && predictiveSafetyGeometry.direction(member.ego(3)).' * ...
        (member.target(1:2)-member.ego(1:2))<0;
end

function [members,consistent]=localCompactPlanningMembers(members,cfg,count,prior,indices)
    consistent=true(1,numel(members));
    for j=1:numel(members)
        members(j).motionLimits=[];members(j).cover=[];members(j).positionRadius=0;
        members(j).egoTube=[];
        if isfield(members,'egoError') && any(members(j).egoError)
            radius=norm(cfg.vehicle.rectangleOffset)+hypot(cfg.vehicle.length,cfg.vehicle.width)/2;
            e=members(j).egoError;G=diag(e);
            if isfield(members,'egoGenerator') && ~isempty(members(j).egoGenerator),G=members(j).egoGenerator;end
            if isfield(members,'targetObserver') && ~isempty(members(j).targetObserver)
                % The measured target and ego share this exact rigid gauge.
                e(1:3)=0;G(1:3,:)=0;
                % Both current enclosures bound the same body-velocity error.
                if any(sum(abs(G(4:6,:)),2)>e(4:6)),G=diag(e);end
            end
            members(j).egoTube=struct('generator',G,'arm',radius, ...
                'yaw',e(3),'speed',e(4),'position',e(1),'poseDisk',e(1)+2*radius*sin(e(3)/2), ...
                'translation',zeros(2,size(G,2)), ...
                'velocity',e(4)+2*abs(members(j).ego(4))*sin(e(3)/2));
        end
        q=members(j).target;track=[];
        if isfield(members,'targetObserver'),track=members(j).targetObserver;end
        members(j).terminalForecast=[];members(j).rootHalfSize=[];members(j).observedFootprint=[];members(j).sweepBounds=[];
        members(j).arcPlanes=[];members(j).observerMotion=[];
        members(j).acquiredAt=NaN;
        if isempty(q),continue;end
        physicalHalfSize=q(8:9);members(j).rootHalfSize=physicalHalfSize;
        if isempty(track),continue;end
        members(j).observerMotion=q(3:6);
        if isfield(track,'acquiredAt'),members(j).acquiredAt=track.acquiredAt;end
        bounds=repmat(q(5:6).',2,1);
        if isfield(track,'motionBounds') && ~isempty(track.motionBounds),bounds=track.motionBounds;end
        if isfield(track,'movingAcceleration') && track.clockSize>0
            bounds(:,1)=[max(bounds(1,1),track.movingAcceleration(1));min(bounds(2,1),track.movingAcceleration(2))];
        end
        if isfield(track,'center') && isfield(track,'generators')
            velocity=track.center(:,2);
            velocityRadius=sum(abs(track.generators(2,:)));
            if isfield(track,'velocityDisk')
                velocity=track.velocityDisk(1:2);velocityRadius=track.velocityDisk(3);
            end
            if norm(velocity)>velocityRadius
                % Center the geometric enclosure on its current velocity disk.
                % The decoded point can lie near or beyond one edge.
                if ~isfinite(track.lastReturnHeading) || track.lastReturn~=track.time
                    q(3)=atan2(velocity(2),velocity(1))-mean(bounds(:,2));
                end
                q(4)=norm(velocity);
                members(j).target=q;
            end
            if isfield(track,'courseArc') && (~isfinite(track.lastReturnHeading) || track.lastReturn~=track.time)
                diskWidth=pi;
                if norm(velocity)>velocityRadius,diskWidth=asin(velocityRadius/norm(velocity));end
                if track.courseArc(2)<diskWidth
                    q(3)=track.courseArc(1)-mean(bounds(:,2));members(j).target=q;
                end
            end
        end
        obs=nrmmControllerErrorBounds("footprintObservation",track,q,bounds,cfg.target.observerDomain);
        if obs.speed(1)>obs.speed(2)
            consistent(j)=false;continue
        end
        initialMotion=struct('speed',obs.speed,'headingRadius',obs.headingRadius,'courseOffsets',obs.courseOffsets);
        if isfield(track,'clockSize')
            initialMotion.clock=track.clock(:,1:track.clockSize);
            if track.restCompatible,initialMotion.clock(:,end+1)=[0;0];end
        end
        if isfield(track,'positionBounds') && ~isempty(track.positionBounds)
            box=track.positionBounds;
            q(1:2)=mean(box,2);
            half=max(0,(box(:,2)-box(:,1))/2);
            members(j).positionRadius=norm(half);
            % Bound translation in the nominal body axes; rotation is enclosed below.
            c=abs(cos(q(3)));s=abs(sin(q(3)));projection=[c,s;s,c]*half;
            members(j).rootHalfSize=q(8:9)+projection;
            if q(4)>0
                % Future axes of a moving target can turn.
                projection=repmat(norm(half),2,1);
            end
            q(8:9)=q(8:9)+projection;
            members(j).target=q;
        end
        if initialMotion.speed(2)>0
            members(j).target(5:6)=min(bounds(2,:).',max(bounds(1,:).',q(5:6)));
        end
        if (any(initialMotion.speed~=q(4)) || initialMotion.headingRadius>0) || (q(4)>0 && any(bounds(1,:)~=bounds(2,:)))
            members(j).motionLimits=bounds;
        end
        if obs.headingRadius>0
            materialRadius=norm(q(10:11))+norm(physicalHalfSize);
            members(j).rootHalfSize=members(j).rootHalfSize+2*materialRadius*sin(obs.headingRadius/2);
        end
        physical=members(j).target;physical(8:9)=physicalHalfSize;
        % Keep the same inertial footprint coordinates when the tracked
        % speed interval collapses to its absorbing stop. This preserves the
        % preceding forecast through a moving-to-stopped update.
        if ~isempty(members(j).motionLimits) || (initialMotion.speed(2)==0 && isfinite(members(j).acquiredAt))
            radius=members(j).positionRadius;
            if ~isempty(obs.current),radius=min(radius,norm(physical(1:2)-obs.current)+obs.radius);end
            initialMotion.positionRadius=radius;
            coverRoot=physical;coverRoot(8:9)=physicalHalfSize+radius;
            if cfg.controller.jointMomentPrediction && isfield(track,'targetChain') && ...
                    ~track.targetChain.fresh && size(track.targetChain.z,2)>=4 && initialMotion.speed(2)>0
                design=onlineNrmmTrackingRuntime("prepareTarget",cfg);
                limits=[initialMotion.speed,bounds(:,1),sin(bounds(:,2))/physical(7)];
                joint=track.targetChain;
                if string(cfg.target.momentMetric)=="euclidean"
                    % Forecast ablation only. Retain the original observer
                    % state and relax its shape to a containing ball.
                    joint.P=(norm(joint.P,2)*(1+256*eps))*eye(size(joint.P));
                end
                if exist('nrmmForecastModelMex','file')==3
                    initialMotion.moments=nrmmForecastModelMex(joint.z(:,1:4),complex(joint.P(1:4,1:4)), ...
                        joint.fix,joint.fixRadius,design.bandwidth,limits,design.domain.yawRateMaximum,track.restCompatible);
                    initialMotion.nativeMoments=true;
                else
                    initialMotion.moments=jordanMomentConsistency.predictionModel(joint,design.bandwidth, ...
                        limits,design.domain.yawRateMaximum,track.restCompatible);
                end
                initialMotion.physicalHalfSize=physicalHalfSize;
            end
            [tail,cover,clock]=localTerminalForecast(coverRoot,bounds,initialMotion,count,cfg);
            members(j).terminalForecast=tail;
            cover.boxes(:,1)=members(j).target;cover.boxes(8:9,1)=members(j).rootHalfSize;
            hasGauge=isfield(members,'targetGauge') && ~isempty(members(j).targetGauge);
            if nargin>=5 && ~isempty(prior) && (isempty(members(j).egoTube) || hasGauge) && prior.collisionTargetActive && isfield(prior,'retainedTrajectories')
                old=prior.retainedTrajectories{indices(j)};
                if isfield(old,'footprints') && ~isempty(old.footprints) && isfield(old,'acquiredAt') && ...
                        members(j).acquiredAt==old.acquiredAt
                    gauge=[];if hasGauge,gauge=members(j).targetGauge;end
                    tail=members(j).terminalForecast;
                    last=size(cover.boxes,2);
                    % The bridge endpoint is also the first continuation node.
                    % Target motion is independent of the new ego controls.
                    joint=[cover.boxes,tail.boxes(:,2:end)];
                    [joint,valid]=localRestrictTimedBoxes(old.footprints,joint,gauge);
                    consistent(j)=all(valid(1:last));
                    cover.boxes=joint(:,1:last);tail.boxes=joint(:,last:end);
                    if isfield(old,'centerRangeIncludesRoot') && old.centerRangeIncludesRoot && ~isempty(old.rangeBoxes)
                        range=localRangeBoxes([cover.rangePose,tail.rangePose(:,2:end)], ...
                            [cover.centers,tail.centers(:,2:end)]);
                        range=localRestrictTimedBoxes(old.rangeBoxes,range,gauge);
                        centers=[range(10,:)-range(8,:);range(10,:)+range(8,:); ...
                            range(11,:)-range(9,:);range(11,:)+range(9,:)];
                        cover.rangePose=range(1:3,1:last);cover.centers=centers(:,1:last);
                        tail.rangePose=range(1:3,last:end);tail.centers=centers(:,last:end);
                    end
                    members(j).terminalForecast=tail;
                end
            end
            members(j).cover=cover;
            t=(0:count+1+localFlowCapacity(cfg))*cfg.controller.sampleTime;
            members(j).arcPlanes=localArcPlanes(coverRoot,bounds,initialMotion,t,cfg,clock);
            if ~consistent(j),continue;end
        end
        if ~isempty(obs.current) && isempty(members(j).motionLimits)
            % A current position disk translates all four corners equally.
            % Translation invariance carries this disk through a known motion.
            origin=physical;origin(1:2)=obs.current;
            times=(0:count+1)*cfg.controller.sampleTime;
            if physical(4)==0,times=0;end
            boxes=localCompactTargetNodes(origin,times);
            members(j).observedFootprint=struct('boxes',boxes,'radius',obs.radius+zeros(size(times)), ...
                'relevant',true(size(times)));
        end
    end
    for j=1:numel(members)
        if consistent(j) && ~isempty(members(j).target)
            members(j).sweepBounds=localSweepBounds(members(j),cfg);
            if isempty(members(j).terminalForecast)
                members(j).terminalForecast=localTerminalForecast(members(j).target,[],[],count,cfg);
            end
        end
    end
    if nargout<2
        assert(all(consistent),'collisionAvoidanceController:emptyJointInformation','The target motion bounds are disjoint.');
    end
    if isfield(members,'targetObserver'),members=rmfield(members,'targetObserver');end
end

function [members,compatible]=localAdvanceJointPrediction(previous,indices,fresh,input,kernel,cfg,block)
    members=previous(indices);compatible=false;h=cfg.controller.sampleTime;
    count=sum(kernel.holds);domain=cfg.target.observerDomain;
    for j=1:numel(members)
        m=members(j);tail=m.terminalForecast;
        if ~isequal(m.parameters,fresh(j).parameters) || ~isequal(m.sensorBias,fresh(j).sensorBias)
            return
        end
        fixedTarget=localFixedTargetWithEgoTube(m);
        if fixedTarget
            % The label has survived this sensor block. Its declared target
            % stays in the same inertial pose while its prior ego tube flows.
            if ~localFixedTargetWithEgoTube(fresh(j)) || ~isequal(m.target,fresh(j).target),return;end
        elseif isempty(m.cover)
            % A deterministic admission member stays a point under the
            % executed input. Check its entire sensor block before using it.
            if ~localPointAdmission(m) || ~isempty(fresh(j).observerMotion),return;end
            try
                point=localOfCondition(m,block,cfg,false);
            catch exception
                if strcmp(exception.identifier,'collisionAvoidanceController:emptyJointInformation'),return;end
                rethrow(exception);
            end
            members(j)=localCompactPlanningMembers(point,cfg,count);
            continue
        elseif isempty(fresh(j).cover) || fresh(j).acquiredAt~=m.acquiredAt
            return
        end
        % Propagate the old ego root and its *same* generator columns through
        % the command actually applied. Retain only the successor root.
        [~,x]=localCompactHeldFlow(kernel,m.ego,input,m.parameters,[]);
        m=localEgoForecast(m,[m.ego,x],input,kernel);m.ego=x;
        if ~isempty(m.egoTube)
            m.egoTube.translation=localTranslationPages(m.egoTube,numel(m.egoTube.position));
            for field=["position","poseDisk","velocity","speed","yaw"]
                values=m.egoTube.(field);m.egoTube.(field)=values(end);
            end
        end
        if fixedTarget
            m.egoError=sum(abs(m.egoTube.generator),2);
            if isfield(m,'egoGenerator'),m.egoGenerator=m.egoTube.generator;end
            members(j)=m;
            continue
        end
        age=tail.age+h;
        absoluteCenters=isfield(tail.motion,'positionRadius');
        if ~absoluteCenters
            % Saved displacement-only ranges omit uncertainty of the root.
            % Regenerate from the original motion and its enclosing disk.
            tail.motion.positionRadius=m.positionRadius;
        end
        [nextTail,cover,clock]=localTerminalForecast(tail.root,tail.bounds,tail.motion,count,cfg,age);
        boxes=cover.boxes;rangeBoxes=localRangeBoxes(cover.rangePose,cover.centers);
        % Old and new forecasts here share a single inertial gauge. Preserve
        % earlier restrictions over their temporal overlap, including the bridge.
        oldBoxes=[m.cover.boxes,tail.boxes(:,2:end)];
        allBoxes=[boxes,nextTail.boxes(:,2:end)];
        [allBoxes,valid]=localRestrictTimedBoxes(oldBoxes,allBoxes,[]);
        if ~all(valid),return;end
        times=age+(0:size(allBoxes,2)-1)*h;
        allBoxes=predictiveSafetyGeometry.restrictToTargetArcs(allBoxes,tail.root,tail.bounds,tail.motion,times,domain);
        rangeBoxes=[rangeBoxes,localRangeBoxes(nextTail.rangePose(:,2:end),nextTail.centers(:,2:end))];
        if absoluteCenters
            oldRange=localRangeBoxes([m.cover.rangePose,tail.rangePose(:,2:end)],[m.cover.centers,tail.centers(:,2:end)]);
            [rangeBoxes,valid]=localRestrictTimedBoxes(oldRange,rangeBoxes,[]);
            if ~all(valid),return;end
        end
        % Both enclosures refer to this same target at the same absolute
        % times. Express the measured successor in the preceding ego gauge
        % before intersecting, including the uncertain successor pose.
        measured=fresh(j);positionError=0;angleError=0;
        if ~isempty(m.egoTube),positionError=m.egoTube.position;angleError=m.egoTube.yaw;end
        gauge=struct('origin',measured.ego(1:2),'image',x(1:2),'angle',x(3)-measured.ego(3), ...
            'positionError',positionError,'angleError',angleError);
        measuredTail=measured.terminalForecast;
        footprint=[measured.cover.boxes,measuredTail.boxes(:,2:end)];
        locations=localRangeBoxes([measured.cover.rangePose,measuredTail.rangePose(:,2:end)], ...
            [measured.cover.centers,measuredTail.centers(:,2:end)]);
        [allBoxes,valid]=localRestrictTimedBoxes(footprint,allBoxes,gauge,0);
        if ~all(valid),return;end
        [rangeBoxes,valid]=localRestrictTimedBoxes(locations,rangeBoxes,gauge,0);
        if ~all(valid),return;end
        centers=[rangeBoxes(10,:)-rangeBoxes(8,:);rangeBoxes(10,:)+rangeBoxes(8,:); ...
            rangeBoxes(11,:)-rangeBoxes(9,:);rangeBoxes(11,:)+rangeBoxes(9,:)];
        % Compare the received relative position with the old joint prediction
        % in the ego axes actually used by the sensor. A return never certifies
        % an old predicted exit. A contradicted prior cannot provide a witness.
        sample=block.samples(end);
        if sample.radarAvailable
            measured=sample.relativePosition-m.sensorBias(6:7);
            R=predictiveSafetyGeometry.direction(x(3));point=x(1:2)+[R,[-R(2);R(1)]]*measured;
            radius=cfg.outputFeedback.noiseBounds(4);
            if isfield(sample,'radarPositionErrorMeters') && ~isempty(sample.radarPositionErrorMeters)
                radius=min(radius,sample.radarPositionErrorMeters);
            end
            if ~isempty(m.egoTube)
                radius=radius+m.egoTube.position+2*norm(measured)*sin(m.egoTube.yaw/2);
            end
            if predictiveSafetyGeometry.targetEnvelopeRange(point,rangeBoxes(1:3,1),centers(:,1))>radius+1e-9
                return
            end
        end
        k=count+2;m.cover.boxes=allBoxes(:,1:k);m.cover.freshBoxes=boxes;
        m.cover.recheckNormals=false;m.cover.normals=zeros(2,k);
        m.cover.rangePose=rangeBoxes(1:3,1:k);m.cover.centers=centers(:,1:k);
        nextTail.boxes=allBoxes(:,k:end);nextTail.rangePose=rangeBoxes(1:3,k:end);
        nextTail.centers=centers(:,k:end);m.terminalForecast=nextTail;
        m.target=localCompactTargetNodes(m.target,h);m.observerMotion=[];
        speed=clock(4,1);
        % The same inertial orbit and clock define every overlapping plane.
        % Construct supports only for newly appended forecast times.
        planes=m.arcPlanes;
        if isempty(planes)
            planes=localArcPlanes(tail.root,tail.bounds,tail.motion,times,cfg,clock);
        else
            overlap=min(size(planes.x,2)-1,numel(times));
            added=[];
            if overlap<numel(times)
                added=localArcPlanes(tail.root,tail.bounds,tail.motion,times(overlap+1:end),cfg,clock(:,overlap+1:end));
            end
            for field={'x','y','offset','support'}
                key=field{1};planes.(key)=planes.(key)(:,2:overlap+1);
                if ~isempty(added),planes.(key)=[planes.(key),added.(key)];end
            end
        end
        m.arcPlanes=planes;
        m.cover.initialSpeedMaximum=speed;m.sweepBounds=localSweepBounds(m,cfg);
        members(j)=m;
    end
    compatible=true;
end

function point=localPointAdmission(member)
    point=~isempty(member.target) && isempty(member.observerMotion) && ...
        isfield(member,'egoError') && ~isempty(member.egoError) && all(member.egoError==0) && ...
        isempty(member.egoTube) && isequal(member.rootHalfSize,member.target(8:9));
end

function fixed=localFixedTargetWithEgoTube(member)
    fixed=~isempty(member.egoTube) && ~isempty(member.target) && member.target(4)==0 && ...
        (~isfield(member,'targetObserver') || isempty(member.targetObserver)) && ...
        isempty(member.cover) && isempty(member.observerMotion) && isempty(member.observedFootprint) && ...
        isempty(member.motionLimits) && isequal(member.rootHalfSize,member.target(8:9));
end

function range=localRangeBoxes(pose,centers)
    range=zeros(11,size(pose,2));range(1:3,:)=pose;
    range(8:9,:)=(centers([2,4],:)-centers([1,3],:))/2;
    range(10:11,:)=(centers([2,4],:)+centers([1,3],:))/2;
end

function [current,valid]=localRestrictTimedBoxes(old,current,gauge,shift)
    if nargin<4,shift=1;end
    last=min(size(current,2),size(old,2)-shift);valid=true(1,size(current,2));
    if last<=0,return;end
    previous=old(:,shift+(1:last));
    if ~isempty(gauge)
        offset=previous(1:2,:)-gauge.origin;
        lever=vecnorm(offset)+vecnorm(previous(10:11,:))+vecnorm(previous(8:9,:));
        direction=predictiveSafetyGeometry.direction(gauge.angle);
        previous(1:2,:)=gauge.image+[direction,[-direction(2);direction(1)]]*offset;
        previous(3,:)=previous(3,:)+gauge.angle;
        previous(8:9,:)=previous(8:9,:)+gauge.positionError+2*sin(min(pi,gauge.angleError)/2)*lever;
    end
    if shift==0
        % The transported observation restricts an already shifted certificate.
        % Clip in its inherited axes so a rotated observation cannot widen it.
        clipped=predictiveSafetyGeometry.restrictFootprints(current(:,1:last),previous,true);
    else
        clipped=predictiveSafetyGeometry.restrictFootprints(previous,current(:,1:last));
    end
    valid(1:last)=all(clipped(8:9,:)>=0,1);
    use=find(valid(1:last));current(:,use)=clipped(:,use);
end

function contained=localCompactShiftContained(prior,members,indices,h)
    contained=isfield(prior,'retainedTrajectories');
    if ~contained,return;end
    for j=1:numel(members)
        old=prior.retainedTrajectories{indices(j)};item=members(j);
        if size(old.collisionEgo,2)<2 || (isfield(item,'egoError') && any(item.egoError)) || ~isequal(old.collisionEgo(:,2),item.ego) || ~isequal(old.parameters,item.parameters)
            contained=false;return
        end
        if ~isempty(item.observedFootprint) || (isfield(old,'observedFootprint') && old.observedFootprint)
            contained=false;return
        end
        if isempty(item.target),continue;end
        if ~isempty(item.motionLimits),contained=false;return;end
        if ~isfield(old,'target') || isempty(old.target),contained=false;return;end
        pred=localCompactTargetNodes(old.target,h);
        if pred(4)==0 && item.target(4)==0,pred(5:6)=item.target(5:6);end
        delta=pred-item.target;delta(3)=atan2(sin(delta(3)),cos(delta(3)));
        if any(abs(delta)>128*eps(max(1,abs(pred)))),contained=false;return;end
    end
end

function boundaries=localCompactBoundaries(count,cfg,avoidance)
    if nargin<3,avoidance=count;end
    response=ceil(2*avoidance*cfg.controller.sampleTime*cfg.nominalClf.courseGain);
    nodes=min([avoidance,cfg.outputFeedback.controlNodes,max(2,response+1)]);
    near=min(nodes-1,min(1,cfg.outputFeedback.nearControlNodes));
    boundaries=[0:near,near+round((1:nodes-near)*(avoidance-near)/(nodes-near))];
    connection=count-avoidance;
    if connection>0
        % Keep the avoidance coordinates. The connection has independent
        % endpoint inputs at the same coarse temporal resolution.
        spacing=max(diff(boundaries));
        knots=min(cfg.outputFeedback.controlNodes,ceil(connection/spacing));
        boundaries=[boundaries,avoidance+round((1:knots)*connection/knots)];
    end
end

function [result,info] = localCondensedSolve(request,cfg,hypotheses,conditioning,window,holds,lane,nominal,timer,inferenceSeconds)
    clock=tic;[kernel,cacheHit]=localCompactKernel(cfg,holds,~isempty(hypotheses(1).target));buildSeconds=toc(clock);
    count=sum(holds);nodes=numel(holds);nu=2*nodes;previous=request.block.heldInput;prior=request.previousState;
    initial=isempty(prior);h=cfg.controller.sampleTime;boundaries=[0,cumsum(holds)];
    validationModel=localPerformanceModel(cfg,hypotheses,previous,holds,lane,nominal,kernel);
    item=hypotheses(nominal);
    tolerance=cfg.outputFeedback.nlpTolerance;
    best=[];traces={};violation=Inf;validationSeconds=0;replaySeconds=0;retained=false;
    transferredHolds=0;commonPrefixHolds=0;duplicateComparisons=0;
    replayAttempts=0;certifiedInputs={};certificateSeconds=0;projectedVariables=0;
    inheritedReusedHolds=zeros(1,numel(hypotheses));solveClock=tic;
    startupBuildSeconds=0;
    firstEncounter=~initial && ~prior.collisionTargetActive && ~isempty(item.target);
    budget=cfg.outputFeedback.maximumSolveSeconds;budgetPhase="continuation";
    if initial || firstEncounter
        budget=cfg.outputFeedback.initializationSolveSeconds;budgetPhase="initialization";
        if ~cacheHit,startupBuildSeconds=buildSeconds;end
    end
    preparing=strcmp(request.operation,"prepareStep");
    % Skip optional tie-breaking at acquisition once replay reaches zero.
    % Keep cruise recovery on later cycles, even for a zero-loss suffix.
    stopAtZero=cfg.outputFeedback.earlyHandoff && ~preparing && firstEncounter;
    coastProof=~initial && isfield(prior,'coastProof') && prior.coastProof && ~firstEncounter;
    if preparing,budget=realmax;end
    inherit=~initial;
    attempts=0;iterationCount=0;calls=0;reuseCount=0;restoration=false;seedCount=0;gradientCalls=0;
    solverStatus="notCalled";converged=false;ipoptSeconds=0;constraintCount=0;
    cacheU=[];cache=[];rollouts=[];knotOrigin=[];scaledOrigin=[];initialDeficit=NaN;initialTerminal=NaN;initialPeakDeficit=NaN;
    preferenceSteps=0;preferenceChange=0;cruiseForecast=[];terminalArcFirst=false;deferredGeometry=[];
    reducedSearch=false;reducedPoint=[];reducedCalls=0;reducedAccepted=false;
    normalBasis=[];normalSteps=0;normalRank=0;normalVariables=0;
    normalAccepted=false;normalImproved=false;
    domainKnots=[];midpointReplays=0;meritTransition=0;
    bestPoint=[];bestResidual=Inf;trialInputs=[];
    rebalance=false;monitorProgress=false;restartPending=false;
    previousResidual=Inf;slowSteps=0;proposalIterations=cfg.outputFeedback.nlpMaximumIterations;
    deadline=budget+startupBuildSeconds;proposalDeadline=Inf;
    budgetStopped=false;budgetStopPhase="";
    bestPeak=Inf;bestLoss=Inf;minimumCandidateLoss=Inf;bestSlacks=[];priorCap=Inf;
    slackRoundoff=128*eps(max(1,cfg.outputFeedback.clearanceMeters))*count;
    contained=inherit && ~firstEncounter && cfg.outputFeedback.clearanceMeters==prior.configuration.outputFeedback.clearanceMeters ...
        && localCompactShiftContained(prior,hypotheses,conditioning.retainedIndices,h);
    sameEncounter=inherit && ~firstEncounter && cfg.outputFeedback.clearanceMeters==prior.configuration.outputFeedback.clearanceMeters;
    % Each column follows one persistent physical member through conditioning.
    % Per-label totals are diagnostics only. Eligibility uses the scalar score.
    margin=cfg.outputFeedback.clearanceMeters;
    offset=cfg.controller.maximumHorizonSteps*h*margin;
    labelIds=1:numel(hypotheses);
    spent=zeros(1,numel(hypotheses));
    % Start accounting here on admission, a changed clearance, or a legacy
    % continuation without label history. Its common suffix cap still applies
    % if the clearance is unchanged.
    budgetStart=request.block.time;
    conditionedCap=Inf;
    inheritedLabelTotal=Inf;
    inheritedPeak=NaN;
    if sameEncounter
        priorCap=sum(prior.stageDeficits(2:end));
        conditionedCap=priorCap;
        if isfield(prior,'deficitCertificate') && ~isempty(prior.deficitCertificate)
            certificate=prior.deficitCertificate;
            inheritedLabelTotal=max(certificate.spentMeterSeconds+h*sum(certificate.stageMeters,1));
            survivors=conditioning.retainedIndices;
            labelIds=certificate.labelIds(survivors);
            spent=certificate.spentMeterSeconds(survivors)+h*certificate.stageMeters(1,survivors);
            budgetStart=certificate.startTime;
            % The executed hold and eliminated members no longer constrain
            % the peak. Legacy stage means alone cannot certify separation.
            if ~isempty(item.target) && isfield(certificate,'density') && ~isempty(certificate.density)
                inheritedPeak=predictiveSafetyGeometry.peakDeficit(certificate.density(2:end,:,survivors));
            end
            if numel(survivors)<numel(certificate.labelIds)
                if isfield(certificate,'density')
                    conditionedCap=sum(predictiveSafetyGeometry.commonDensity(certificate.density(2:end,:,survivors)));
                else
                    conditionedCap=sum(max(certificate.stageMeters(2:end,survivors),[],2));
                end
            end
        end
    end
    % Within a separation class only a smaller area can improve safety.
    % An inconclusive suffix leaves the search open to both classes.
    hasSuffix=sameEncounter && ~isempty(item.target) && isfinite(inheritedPeak) && ...
        localStoredPlanAvailable(prior,cfg);
    suffixLoss=priorCap;
    if hasSuffix,suffixLoss=conditionedCap;end
    if hasSuffix && inheritedPeak>=margin
        priorCap=Inf;
    else
        priorCap=suffixLoss;
    end
    requirePositiveGap=inheritedPeak<margin;
    capacityExceeded=window.source=="suffixOnly";
    skipSearch=hasSuffix && (capacityExceeded || (~preparing && toc(timer)>=deadline));
    lossFloor=0;
    shape=[cfg.vehicle.length/2;cfg.vehicle.width/2;cfg.vehicle.rectangleOffset];
    % A pointwise root deficit alone gives no lower bound on the mean.
    verifiedMembers=hypotheses;jointTried=false;usedPriorJoint=false;precise=[];checkedInheritedWitness=false;
    inheritedContact=false;fieldPending=false;fieldTried=false;
    repairTerminal=false;
    nominalOptimal=false;
    if skipSearch
        initializationSource="storedSuffix";
        budgetStopped=~capacityExceeded;budgetStopPhase=budgetPhase;
    elseif window.source=="earlyHandoff"
        result=[];info=[];
        try
            if ~validatePlan(nominalForecast(count),[]) || bestLoss~=0,return;end
        catch exception
            if any(strcmp(exception.identifier,{'collisionAvoidanceController:invalidTireOperatingPoint', ...
                    'collisionAvoidanceController:nonlinearDomain'})),return;end
            rethrow(exception);
        end
        nominalOptimal=true;initializationSource="nominalCruiseWithCertifiedContinuation";
    elseif inherit && ~firstEncounter
        suffix=prior.fineControls(:,2:end);
        extra=count-size(suffix,2);
        cruise=terminalSafeSet.continuationControl(cfg,~isempty(item.target));
        extension=localCompactRateLimit(repmat(cruise,1,extra),prior.fineControls(:,end),ones(1,extra),cfg);
        inherited=[suffix,extension];
        initializationSource="shiftedMovingTerminalLaw";
        if isempty(item.target) && toc(timer)<budget
            % In free cruise the current field splice can be the first
            % feasible driving plan. Keep the executable suffix as its backup.
            try
                proposal=inherited;proposal(:,1)=localCompactSeed(item,previous,1,lane,cfg);
                proposal=localCompactRateLimit(proposal,previous,ones(1,count),cfg);
                if ~isequal(proposal,inherited) && validatePlan(proposal,[])
                    initializationSource="guideWithDrivingSuffix";
                end
            catch exception
                if ~strcmp(exception.identifier,'collisionAvoidanceController:invalidTireOperatingPoint'),rethrow(exception);end
            end
        end
        % A preceding-gauge certificate must follow the executed command and
        % surviving labels. A freshly centered observer box need not be nested.
        if isempty(best) && sameEncounter && priorCap==0 && isfield(prior,'jointPrediction') && ...
                isfield(prior,'retainedTrajectories') && all(cellfun(@(trace) ...
                isfield(trace,'integrationRule') && trace.integrationRule=="precedingJointCoordinates",prior.retainedTrajectories))
            tryPreviousCoordinates();
        end
        if isempty(best)
            try
                [shifted,reused]=localCompactShiftedCache(prior,hypotheses,conditioning,inherited,kernel,cfg,false);
                [selected,peak,repairTerminal]=validatePlan(inherited,shifted);
                inheritedContact=peak>=cfg.outputFeedback.clearanceMeters && peak>0;
                if selected,retained=true;inheritedReusedHolds=reused;end
            catch exception
                if ~any(strcmp(exception.identifier,{'collisionAvoidanceController:invalidTireOperatingPoint', ...
                        'collisionAvoidanceController:nonlinearDomain'})),rethrow(exception);end
            end
        end
        if isempty(best) && sameEncounter && ~isempty(item.target) && isfield(prior,'jointPrediction') && ~jointTried && ~repairTerminal
            tryPreviousCoordinates();
        end
        % Only a verified incumbent permits an optional comparison to expire.
        % With no witness, retain the ordinary feasibility search and refusal.
        if ~isempty(item.target) && toc(timer)<deadline && (isempty(best) || toc(timer)+replaySeconds<deadline)
            try
                clockCheck=[];
                if ~isempty(best),clockCheck=@checkClock;end
                if sameEncounter && ~isempty(item.target) && conditionedCap==0 && ~preparing && ...
                        isfield(prior,'fullNominalFeasible') && prior.fullNominalFeasible
                    trial=nominalForecast(count);
                    if isequal(trial,best) && bestLoss==0
                        nominalOptimal=true;
                    elseif validatePlan(trial,[],clockCheck) && bestLoss==0
                        nominalOptimal=true;initializationSource="nominalCruiseWithCertifiedContinuation";
                    end
                end
                if ~nominalOptimal && toc(timer)<deadline && (isempty(best) || toc(timer)+replaySeconds<deadline)
                    guide=localCompactSeed(item,previous,1,lane,cfg);
                    proposal=inherited;proposal(:,1)=guide;
                    proposal=localCompactRateLimit(proposal,previous,ones(1,count),cfg);
                    if ~isequal(proposal,inherited) && (bestLoss>0 || preferenceDelta(proposal)<0) && ...
                            validatePlan(proposal,[],clockCheck)
                        retained=false;initializationSource="guideWithDrivingSuffix";
                    end
                end
            catch exception
                if ~any(strcmp(exception.identifier,{'collisionAvoidanceController:condensedDeadline', ...
                        'collisionAvoidanceController:invalidTireOperatingPoint','collisionAvoidanceController:nonlinearDomain'}))
                    rethrow(exception);
                end
            end
        end
    end
    % A tighter joint witness can improve the clearance at the same root.
    if ~skipSearch && bestLoss>lossFloor+slackRoundoff
        if isempty(item.target),initializationSource="nominalCruiseRollout";
        else,initializationSource="singleVelocityObstacleRollout";end
        try
            model=localAddControlMap(validationModel);
            coldCruise=initial && isempty(item.target);
            if ~coldCruise,checkClock();end
            if inherit && ~firstEncounter && ~isempty(item.target)
                guideInputs=inherited;
                if ~isempty(best),guideInputs=best;end
                controls=guideInputs(:,cumsum(holds));
                initializationSource="shiftedMovingTerminalLaw";
            else
                [controls,guideInputs]=localCompactSeed(item,previous,holds,lane,cfg,window.avoidanceSteps);
                seedCount=1;
            end
            if isempty(item.target)
                clockCheck=@checkClock;
                if coldCruise,clockCheck=[];end
                validatePlan(controls*model.map.'+model.offset,[],clockCheck);
            end
            if bestLoss>lossFloor+slackRoundoff
                [a,b]=localCondensedInputRows(previous,holds,cfg);
                if ~isempty(item.target)
                    % Interpolate actuator corrections about the field rollout.
                    % Zero correction reproduces its held commands at every
                    % node, including between knots of the condensed problem.
                    guideOffset=guideInputs-(controls*model.map.'+model.offset);
                    model.offset=model.offset+guideOffset;
                    [a,b]=localGuideInputRows(model,guideOffset,a,b);
                end
                lower=repmat([-cfg.outputFeedback.steeringMaximum;max(-1,cfg.actuation.brakingRatioMinimum)],nodes,1);
                upper=repmat([cfg.outputFeedback.steeringMaximum;min(1,cfg.actuation.brakingRatioMaximum)],nodes,1);
                start=controls(:);
                controlScale=ones(nu,1);
                % Express steering increments in units of the bicycle's
                % friction-limited turn angle. Bounds use the same coordinates.
                speedSquared=sum(item.ego(4:5).^2);
                lateralGrip=min(cfg.tire.frictionCoefficient)*cfg.vehicle.gravity;
                steerScale=atan2(cfg.vehicle.wheelbase*lateralGrip,speedSquared);
                controlScale(1:2:end)=min(cfg.outputFeedback.steeringMaximum,steerScale);
                physicalScale=controlScale;
                % Zero deficit attains the lower bound in the separating class.
                seekZero=~isempty(item.target);
                e=evaluate(start,false);
                initialPeakDeficit=max(0,max(e.stage));
                initialDeficit=sum(max(0,e.stage));initialTerminal=max(e.terminal);
                considerSolution(start);
                % A positive gap can miss the design margin under the outer
                % boxes. Check the same shifted inputs with the joint support
                % before differentiating a maneuver that may already pass.
                if ~preparing && isempty(best) && sameEncounter && priorCap==0 && ...
                        initialPeakDeficit>0 && initialPeakDeficit<cfg.outputFeedback.clearanceMeters && ...
                        all(e.forward<=tolerance) && initialTerminal<=tolerance
                    recheckWitness(inherited,true);
                end
                if ~preparing && priorCap==0 && max(e.stage)>0 && ...
                        max(e.stage)<cfg.outputFeedback.clearanceMeters && all([e.forward;e.terminal]<=tolerance)
                    % Positive separation already holds. Solve the remaining
                    % zero-deficit inequalities directly from this point.
                    seekZero=false;
                end
                restoration=true;
                if firstEncounter && initialPeakDeficit==0 && initialTerminal>tolerance && item.target(4)>0
                    % The arc proposal advances the anchor along the ego axis.
                    % Use it first when the measured target moves mainly along
                    % that axis. A crossing needs the timing of the full model.
                    angle=item.target(3)+item.target(6)-item.ego(3);
                    terminalArcFirst=cos(angle)>abs(sin(angle));
                end
                if firstEncounter && ~terminalArcFirst && seekZero && bestLoss>lossFloor+slackRoundoff && ...
                        count>1 && (initialPeakDeficit>0 || initialTerminal>tolerance)
                    tryNormalCorrection();
                end
                if seekZero && (preparing || (~normalAccepted && bestLoss>lossFloor+slackRoundoff && ...
                        (any(e.stage>0) || terminalArcFirst))) && count>1
                    projectedFlow=rollouts.trajectories{nominal}.oracle;
                    heading=[cos(item.ego(3));sin(item.ego(3))];
                    targetAhead=dot(item.target(1:2)-item.ego(1:2),heading)>0 && ...
                        cos(item.target(3)+item.target(6)-item.ego(3))>sqrt(.5);
                    if ~preparing && firstEncounter && targetAhead && initialPeakDeficit>0 && initialTerminal>tolerance
                        % The arc surrogate has no terminal constraint. For a
                        % longitudinal acquisition that violates both constraints,
                        % test the joint model first and keep the geometry proposals
                        % available while the admission budget permits.
                        deferredGeometry=projectedFlow;
                    else
                        tryGeometryProposals(guideInputs,projectedFlow,e.stage,e.terminal);
                    end
                end
                fullModel=model;
                if seekZero && bestLoss>lossFloor+slackRoundoff && numel(hypotheses)>1
                    working=false(1,numel(hypotheses));
                    while nnz(working)<numel(working)-1 && bestLoss>lossFloor+slackRoundoff
                        score=zeros(size(working));
                        for j=find(~working)
                            flow=rollouts.trajectories{j}.oracle;
                            score(j)=sum(max(0,flow.localStage).^2)+sum(max(0,flow.forward).^2)+max(0,flow.terminal)^2;
                        end
                        score(working)=-Inf;[~,worst]=max(score);working(worst)=true;
                        model=fullModel;model.hypotheses=hypotheses(working);
                        model.nominal=1;
                        reducedSearch=true;reducedPoint=[];cacheU=[];rollouts=[];
                        evaluate(start,false);
                        if isempty(reducedPoint),solveIpopt(start);end
                        reducedSearch=false;model=fullModel;cacheU=[];rollouts=[];
                        if ~isempty(reducedPoint),start=reducedPoint;end
                        evaluate(start,false);
                    end
                end
                if preparing && seekZero && bestLoss<=lossFloor+slackRoundoff
                    % A feasible private seed would skip the optimizer online.
                    % Exercise its actual horizon Jacobian and IPOPT callbacks.
                    [cache,rollouts]=localCondensedOracle(start,model,true,rollouts,[],false);
                    gradientCalls=gradientCalls+1;
                end
                % Once a certified proposal is available, use the time of
                % the preceding proposal as the estimate for another solve.
                % Its derivative callbacks cannot be preempted inside IPOPT.
                % A replayed separating plan already attains the best class.
                separatedAfterSolve=~preparing && (attempts>0 || normalAccepted) && bestPeak<cfg.outputFeedback.clearanceMeters;
                timeForImprovement=~separatedAfterSolve && (isempty(best) || toc(timer)+ipoptSeconds/max(1,attempts)<deadline);
                if (bestLoss>lossFloor+slackRoundoff && timeForImprovement) || (preparing && seekZero)
                    % A restoration merit can stall where the primary PCBF
                    % still has a feasible descent direction. Reserve part of
                    % the existing admission budget for its actual constraints.
                    if firstEncounter && seekZero && ~preparing && budget>2*h
                        proposalDeadline=toc(timer)+max(0,deadline-toc(timer))/2;
                    end
                    solveIpopt(start);
                    proposalDeadline=Inf;
                end
                if ~isempty(deferredGeometry) && bestLoss>lossFloor+slackRoundoff && toc(timer)<deadline
                    tryGeometryProposals(guideInputs,deferredGeometry,e.stage,e.terminal);
                    % The deferred admission comparison has now had its turn.
                    if ~isempty(best),deadline=min(deadline,h);end
                end
                if fieldPending && bestLoss>lossFloor+slackRoundoff && toc(timer)<deadline
                    % Preserve the numerical family centered on the shifted
                    % plan. Project one current field rollout into that same
                    % family after the inherited search stops making progress.
                    fieldTried=true;
                    [~,field]=localCompactSeed(item,previous,holds,lane,cfg,window.avoidanceSteps);
                    seedCount=1;
                    correction=(model.map\(field-guideInputs).').';correction=correction(:);
                    anchor=controls(:);
                    slope=[a*correction;correction;-correction];
                    room=[b-a*anchor;upper-anchor;anchor-lower];
                    growing=slope>0;
                    fraction=min([1;max(0,room(growing))./slope(growing)]);
                    trial=anchor+fraction*correction;
                    if any(trial~=anchor)
                        solveIpopt(trial);
                    end
                end
                if restartPending && bestLoss>lossFloor+slackRoundoff && toc(timer)<deadline
                    rebalance=true;
                    solveIpopt(start);
                end
                if seekZero && timeForImprovement && bestLoss>lossFloor+slackRoundoff && toc(timer)<deadline
                    seekZero=false;
                    % The primary NLP also needs Jacobians of satisfied constraints.
                    cache.derivatives=false;
                    if ~firstEncounter && ~isempty(bestPoint),start=bestPoint;end
                    solveIpopt(start);
                end
            end
        catch exception
            if ~strcmp(exception.identifier,'collisionAvoidanceController:condensedDeadline'),rethrow(exception);end
        end
    end
    if repairTerminal && sameEncounter && isfield(prior,'jointPrediction') && ~jointTried
        better=~isempty(best) && bestLoss==0 && preferenceDelta(best,inherited)<0;
        if ~better && ~isempty(best) && bestLoss==0 && toc(timer)+replaySeconds<budget
            try
                trial=routeCorrection(true);
                if ~isempty(trial) && preferenceDelta(trial,inherited)<0
                    [ok,checked,v,sl]=replayCandidate(trial,hypotheses,[],@checkRepairClock,coastProof,traces);
                    if ok && all(sl==0) && toc(timer)<budget && selectReplay(trial,checked,v,sl,false)
                        retained=false;better=true;initializationSource="routeCorrectionWithCertifiedContinuation";
                    end
                end
            catch exception
                if ~any(strcmp(exception.identifier,{'collisionAvoidanceController:condensedDeadline', ...
                        'collisionAvoidanceController:invalidTireOperatingPoint','collisionAvoidanceController:nonlinearDomain'}))
                    rethrow(exception);
                end
            end
        end
        if ~better
            try
                tryPreviousCoordinates();
            catch exception
                if ~any(strcmp(exception.identifier,{'collisionAvoidanceController:invalidTireOperatingPoint', ...
                        'collisionAvoidanceController:nonlinearDomain'})),rethrow(exception);end
            end
        end
    end
    if ~skipSearch && isempty(best) && ~isempty(item.target)
        if sameEncounter && ~checkedInheritedWitness
            recheckWitness(inherited,true);
        end
        if ~isempty(trialInputs) && (isempty(best) || bestLoss>lossFloor+slackRoundoff) && ...
                (~sameEncounter || ~isequal(trialInputs,inherited))
            recheckWitness(trialInputs,false);
        end
    end
    if ~skipSearch && isempty(best) && ~isempty(item.target) && ~coastProof
        % Try the stronger inner certificate on the existing candidate only
        % after the ordinary search found no continuation.
        candidate=trialInputs;
        if isempty(candidate) && exist('guideInputs','var'),candidate=guideInputs;end
        if isempty(candidate) && exist('inherited','var'),candidate=inherited;end
        if ~isempty(candidate) && size(candidate,2)==count && all(isfinite(candidate),'all')
            coastProof=true;
            validatePlan(candidate,[]);
        end
    end
    if isempty(best) && ~hasSuffix
        error('collisionAvoidanceController:compactNoFeasiblePlan', ...
            'No validated PCBF plan within the %s search (initial peak deficit %.3g m, terminal residual %.3g, best residual %.3g).', ...
            budgetPhase,initialPeakDeficit,initialTerminal,bestResidual);
    end
    if ~stopAtZero && firstEncounter && gradientCalls==0 && ~terminalArcFirst && bestLoss==0 && initialPeakDeficit==0 && initialTerminal>2*max(shape(1:2)) && toc(timer)<h
        % With a separated driving prefix, a remote terminal constraint may
        % bend the whole maneuver. Compare the lower-order IPOPT correction
        % against the incumbent using the same primary and secondary costs.
        [trial,stats,seconds]=localArcProposal(item,guideInputs,previous,shape,cfg,false);
        if ~isempty(stats)
            attempts=attempts+1;iterationCount=iterationCount+stats.iter_count;
            ipoptSeconds=ipoptSeconds+seconds;
            if all(isfinite(trial),'all') && preferenceDelta(trial)<0 && toc(timer)<h
                try
                    validatePlan(trial,[],@checkClock);
                catch exception
                    if ~strcmp(exception.identifier,'collisionAvoidanceController:condensedDeadline'),rethrow(exception);end
                end
            end
        end
    end
    % Reserve the measured cost of another trajectory comparison before
    % starting optional tracking work in an already feasible control period.
    trackingLimit=min(h,deadline);
    comparisonSeconds=max(validationSeconds,ipoptSeconds/max(1,attempts));
    if ~stopAtZero && firstEncounter && bestLoss==0 && initialPeakDeficit==0 && toc(timer)+comparisonSeconds<trackingLimit
        originalProof=coastProof;
        try
            trial=routeCorrection(false);
            if ~isempty(trial) && preferenceDelta(trial)<0 && toc(timer)+replaySeconds<trackingLimit
                coastProof=true;
                if validatePlan(trial,[],@checkClock)
                    initializationSource="routeCorrectionWithCertifiedContinuation";
                else
                    coastProof=originalProof;
                end
            end
        catch exception
            coastProof=originalProof;
            if ~any(strcmp(exception.identifier,{'collisionAvoidanceController:condensedDeadline', ...
                    'collisionAvoidanceController:invalidTireOperatingPoint'})),rethrow(exception);end
        end
    end
    if sameEncounter && ~isempty(item.target) && bestLoss==0 && ~nominalOptimal && ~preparing && toc(timer)<min(h,deadline)
        trace=traces{nominal};
        tail=item.terminalForecast;
        route=predictiveSafetyGeometry.project(item.ego(1:2),lane);
        axis=predictiveSafetyGeometry.direction(route.heading);
        speed=item.target(4);course=item.target(3)+item.target(6);width=0;
        if ~isempty(tail.motion)
            speed=tail.motion.speed(1);course=tail.root(3)+mean(tail.motion.courseOffsets);
            width=diff(tail.motion.courseOffsets)/2;
        end
        angle=abs(atan2(sin(course-route.heading),cos(course-route.heading)));
        advances=speed*cos(min(pi,angle+width))>cfg.referenceSpeed;
        ahead=axis.'*(item.target(1:2)-item.ego(1:2))>0;
        if ahead && advances && abs(trace.collisionEgo(4,end))<cfg.model.kinematicSpeedRange(1)
            try
                [~,trial]=localCompactSeed(item,previous,holds,lane,cfg,window.avoidanceSteps);
                if preferenceDelta(trial)<0 && toc(timer)<min(h,deadline) && validatePlan(trial,[],@checkClock)
                    retained=false;initializationSource="currentFieldWithTerminalContinuation";
                end
            catch exception
                if ~any(strcmp(exception.identifier,{'collisionAvoidanceController:condensedDeadline', ...
                        'collisionAvoidanceController:invalidTireOperatingPoint'})),rethrow(exception);end
            end
        end
    end
    if ~usedPriorJoint,verifiedMembers=hypotheses;end
    % Tracking cost is quadratic along the segment to the nominal command.
    % The same separation and area comparison applies to tracking proposals.
    % Warm-start the segment length from the previous feasibility test.
    fraction=1;
    if sameEncounter && isfield(prior,'trackingFraction')
        fraction=prior.trackingFraction;
    end
    % After a continuation needs a new constraint linearization to recover
    % feasibility, submit that plan. The next update can refine tracking.
    recoveredContinuation=sameEncounter && ((restoration && gradientCalls>0) || ...
        initializationSource=="recheckedSeparationWitness");
    trackingSeconds=replaySeconds;
    if firstEncounter,trackingSeconds=max(trackingSeconds,ipoptSeconds/max(1,attempts));end
    if ~(stopAtZero && bestLoss==0) && bestLoss<=lossFloor+slackRoundoff && ~nominalOptimal && ~isempty(item.target) && ~recoveredContinuation && ~preparing && toc(timer)+trackingSeconds<trackingLimit
        try
            improveCruise();
        catch exception
            if ~any(strcmp(exception.identifier,{'collisionAvoidanceController:condensedDeadline', ...
                    'collisionAvoidanceController:invalidTireOperatingPoint','collisionAvoidanceController:nonlinearDomain'}))
                rethrow(exception);
            end
        end
    end
    % The original chain is independent of all replay and optimization grids.
    % Compare its zero continuation over the same nominal reference. No
    % trajectory propagation or membership test is needed to execute it.
    carry=false;
    if hasSuffix
        suffix=prior.fineControls(:,2:end);
        minimumCandidateLoss=min(minimumCandidateLoss,suffixLoss);
        order=predictiveSafetyGeometry.compareDeficit(inheritedPeak,suffixLoss,bestPeak,bestLoss,margin);
        carry=isempty(best) || order<0 || (order==0 && preferenceDelta(suffix,best)<0);
        if carry
            [traces,stored]=localStoredSuffix(prior,survivors,h);
            best=suffix;bestPeak=inheritedPeak;bestLoss=suffixLoss;
            bestSlacks=predictiveSafetyGeometry.commonDensity(stored.density);
            count=size(best,2);
            if count==0
                % The stored invariant law supplies a zero-density hold.
                best=traces{nominal}.terminal.input;count=1;bestSlacks=0;
            end
            boundaries=0:count;
            window.source="storedSuffix";window.horizonSteps=count;window.allocatedSeconds=count*h;
            window.avoidanceSteps=size(suffix,2);window.connectionSteps=count-size(suffix,2);
            retained=true;nominalOptimal=false;coastProof=prior.coastProof;
            preferenceSteps=0;preferenceChange=0;violation=stored.violation;
            inheritedReusedHolds(:)=size(suffix,2);
            initializationSource="storedSuffix";
        end
    end
    if ~carry && retained && ~isequal(best,inherited)
        retained=false;
        inheritedReusedHolds(:)=0;
    end
    solveSeconds=toc(solveClock);
    retainedTrajectories=cell(1,numel(hypotheses));
    for s=1:numel(hypotheses)
        trace=traces{s};
        footprints=[];
        rangeBoxes=[];
        if ~isempty(hypotheses(s).cover)
            cover=hypotheses(s).cover;tail=hypotheses(s).terminalForecast;
            footprints=[cover.boxes,tail.boxes(:,2:end)];
            rangeBoxes=localRangeBoxes([cover.rangePose,tail.rangePose(:,2:end)],[cover.centers,tail.centers(:,2:end)]);
        end
        % Only the current-gauge forecast may seed next-frame geometry reuse.
        integrationRule="tireDynamicsRefinedRK4";
        if usedPriorJoint,integrationRule="precedingJointCoordinates";end
        if carry,integrationRule="storedCertificate";end
        stationaryWidths=[];
        member=verifiedMembers(s);
        if ~carry && ~isempty(member.target) && member.target(4)==0 && isempty(member.cover) && isempty(member.observedFootprint)
            boxes=trace.targets;
            boxes(8:9,1)=member.rootHalfSize;
            padded=localEgoPaddedBoxes(boxes,1:size(boxes,2),trace.egoTube);
            stationaryWidths=padded(8:9,:);
        end
        retainedTrajectories{s}=struct('inputs',trace.inputs,'denseEgo',trace.denseEgo, ...
            'collisionEgo',trace.collisionEgo,'validationSubsteps',kernel.validationSubsteps, ...
            'parameters',hypotheses(s).parameters,'stateJacobians',trace.stateJacobians,'target',hypotheses(s).target, ...
            'stationaryWidths',stationaryWidths,'footprints',footprints,'rangeBoxes',rangeBoxes, ...
            'centerRangeIncludesRoot',~isempty(rangeBoxes),'acquiredAt',hypotheses(s).acquiredAt, ...
            'observedFootprint',~isempty(hypotheses(s).observedFootprint),'integrationRule',integrationRule);
    end
    input=best(:,1);state=struct('kind',"compactOutputFeedback-v3",'time',request.block.time,'memory',zeros(0,1), ...
        'hypotheses',hypotheses,'appliedInput',input,'controls',best(:,boundaries(2:end)), ...
        'fineControls',best,'firstFeasibleDrivingPlan',preferenceSteps==0,'boundaries',boundaries,'horizonSteps',count,'configuration',cfg, ...
        'reference',request.reference,'conditioning',conditioning,'terminal',traces{nominal}.terminal, ...
        'pcbfDeficit',bestLoss,'stageDeficits',bestSlacks, ...
        'retainedTrajectories',{retainedTrajectories});
    state.deficitCertificate=[];state.storedPlan=[];
    labelTotal=max(spent);rootDeficit=NaN;rateLimit=NaN;acceptedPeak=NaN;
    if ~isempty(item.target)
        stageMeters=cellfun(@(trace)trace.stageMeters,traces,'UniformOutput',false);
        stageMeters=[stageMeters{:}];
        labelTotal=max(spent+h*sum(stageMeters,1));
        densities=cellfun(@(trace)trace.density,traces,'UniformOutput',false);
        acceptedPeak=bestPeak;
        state.deficitCertificate=struct('density',cat(3,densities{:}),'startTime',budgetStart, ...
            'densityEpoch',request.block.time,'holdSeconds',h,'labelIds',labelIds, ...
            'spentMeterSeconds',spent,'stageMeters',stageMeters);
        if ~carry
            % Hold-indexed entry images, uncertainty descriptions and terminal
            % witnesses stay in the original prediction coordinates.
            stored=struct('entries',verifiedMembers,'traces',{traces},'violation',violation, ...
                'handoffTime',request.block.time+count*h,'firstHold',1);
        end
        stored.inputs=best;stored.density=state.deficitCertificate.density;
        state.storedPlan=stored;
        % A conditional threshold for this accepted suffix. No common rate
        % or physical coverage is inferred from sampled clearance values.
        [rootDeficit,rateLimit]=predictiveSafetyGeometry.deficitRateLimit( ...
            state.deficitCertificate.density,h*bestLoss,cfg.outputFeedback.clearanceMeters);
    end
    state.successorOutsideRange=false(size(verifiedMembers));
    for s=1:numel(verifiedMembers)
        m=verifiedMembers(s);trace=traces{s};
        if carry || isempty(m.cover),continue;end
        range=predictiveSafetyGeometry.targetEnvelopeRange(trace.collisionEgo(:,2), ...
            m.cover.rangePose(:,2),m.cover.centers(:,2));
        limit=cfg.collision.encounterRangeMeters;
        if ~isempty(trace.egoTube),limit=limit+trace.egoTube.position(2);end
        state.successorOutsideRange(s)=range>limit;
    end
    % Keep one sufficient prediction state, with no raw measurement history.
    % The observer remains in its own current gauge, including after a recheck.
    if ~carry && all(arrayfun(@(m)~isempty(m.cover) || localPointAdmission(m) || localFixedTargetWithEgoTube(m),verifiedMembers))
        state.jointPrediction=rmfield(verifiedMembers,'targetGrid');
    end
    score=h*bestLoss+offset*(acceptedPeak>=margin);
    suffixScore=h*suffixLoss+offset*(inheritedPeak>=margin);
    areaJump=0;residual=NaN;
    if hasSuffix
        areaJump=h*max(0,bestLoss-suffixLoss);
        residual=score-prior.pcbfValue+h*prior.stageDeficits(1);
    end
    state.pcbfValue=score;
    info=struct('solver',"casadiIpoptCompactPcbf",'ipoptStatus',solverStatus,'ipoptSeconds',ipoptSeconds,'nlpStatus',"feasible", ...
        'nlpConverged',converged,'nlpIterations',iterationCount,'nlpSeconds',solveSeconds, ...
        'nlpAttempts',attempts,'nlpBuildSeconds',buildSeconds,'nlpCacheHit',cacheHit, ...
        'nlpVariables',nu,'nlpConstraints',constraintCount, ...
        'normalCorrectionSteps',normalSteps,'normalCorrectionRank',normalRank, ...
        'normalCorrectionVariables',normalVariables, ...
        'normalCorrectionAccepted',normalAccepted,'normalCorrectionImproved',normalImproved, ...
        'conditionedSuffixCapMeterSeconds',h*conditionedCap,'deficitBudgetStartTime',budgetStart, ...
        'spentDeficitMeterSeconds',max(spent),'labelTotalDeficitMeterSeconds',labelTotal, ...
        'inheritedLabelTotalMeterSeconds',inheritedLabelTotal, ...
        'inheritedSlackHolds',sum(cellfun(@(t)t.inheritedSlackHolds,traces)), ...
        'rootDeficitBoundMeters',rootDeficit,'conditionalClearanceRateLimitMetersPerSecond',rateLimit, ...
        'peakDeficitMeters',acceptedPeak,'inheritedPeakDeficitMeters',inheritedPeak, ...
        'positiveGapRequired',requirePositiveGap, ...
        'remainingDeficitMeterSeconds',h*bestLoss,'totalDeficitMeterSeconds',max(spent)+h*bestLoss, ...
        'informationUpdateSeconds',inferenceSeconds,'nonlinearValidationSeconds',validationSeconds, ...
        'inheritedReusedHolds',sum(inheritedReusedHolds), ...
        'elapsedSeconds',toc(timer),'deadlineSeconds',h,'predictionWindow',window, ...
        'controlNodes',nodes,'horizonSteps',count,'initializationTrajectoryCount',seedCount,'initializationSource',initializationSource, ...
        'reducedSearchEvaluations',reducedCalls,'reducedSearchAccepted',reducedAccepted, ...
        'projectedProposalVariables',projectedVariables,'certificateAttempts',replayAttempts, ...
        'transferredClearanceHolds',transferredHolds,'commonPrefixHolds',commonPrefixHolds,'duplicateComparisonsSkipped',duplicateComparisons, ...
        'certifiedCandidates',numel(certifiedInputs),'certificateReplaySeconds',certificateSeconds, ...
        'midpointReplays',midpointReplays, ...
        'fallbackUsed',retained && preferenceSteps==0,'retainedFinePlanUsed',retained && ~initial,'rootTerminalPlanUsed',false, ...
        'retainedTailRepaired',false, ...
        'restorationAttempted',restoration,'initialRestorationSlack',initialDeficit, ...
        'initialPeakClearanceDeficitMeters',initialPeakDeficit, ...
        'initialNlpViolation',max(0,initialTerminal),'finalRestorationSlack',bestLoss, ...
        'validationSubsteps',kernel.validationSubsteps,'sensitivitySubsteps',kernel.sensitivitySubsteps,'nonlinearValidationPerformed',~carry, ...
        'maximumConstraintViolation',violation,'scenarioCount',numel(hypotheses), ...
        'activeScenarioCount',numel(hypotheses),'hypothesisCount',numel(hypotheses),'memoryDimension',0, ...
        'conditioning',conditioning,'terminalSetEnforced',true,'terminalSafetyAssumed',true, ...
        'terminalModel',"collisionFreeContinuation",'terminalValue',max(cellfun(@(t)t.terminal.value,traces)), ...
        'terminalInput',traces{nominal}.terminal.input,'robustNonlinearSafetyCertified',false, ...
        'recursiveFeasibilityCertified',false,'safetyScope',"finiteHypothesesSweptRectangleHulls", ...
        'collisionCheckPeriodSeconds',h,'collisionNodeCount',count+1, ...
        'wholeHoldReserveScope',"materialPointChordRemainder", ...
        'predictionModel',"condensedSharedInputNonlinearRollout",'previousInputUsedForMeasurements',previous, ...
        'optimizationReturned',true,'pcbfValue',score,'primaryOptimumComputed',bestLoss==0, ...
        'shiftContained',contained,'inheritedDeficitCap',suffixLoss,'deficitDescentMet',score<=suffixScore+h*slackRoundoff, ...
        'separationOffsetMeterSeconds',offset,'suffixScoreMeterSeconds',suffixScore, ...
        'positiveAreaJumpMeterSeconds',areaJump,'barrierResidualMeterSeconds',residual, ...
        'originalSuffixUsed',carry,'previewCapacityExceeded',capacityExceeded, ...
        'interventionCostChange',preferenceChange, ...
        'performanceAcceptedSteps',preferenceSteps, ...
        'searchRestartedAtRest',false, ...
        'deferredTrialAccepted',false,'deferredTrialStored',false, ...
        'safetyObjective',"separationPriorityBarrier",'minimumCandidateAreaMeterSeconds',h*minimumCandidateLoss, ...
        'nonlinearOracleEvaluations',calls, ...
        'oraclePropagationReuses',reuseCount,'nonlinearDerivativeEvaluations',gradientCalls,'callBudgetSeconds',budget, ...
        'startupBuildSeconds',startupBuildSeconds,'budgetPhase',budgetPhase, ...
        'budgetScope',"completeWarmControllerCall",'budgetStopped',budgetStopped,'budgetStopPhase',budgetStopPhase);
    info.callBudgetOverrunSeconds=max(0,info.elapsedSeconds-budget-startupBuildSeconds);
    info.deadlineMissed=info.elapsedSeconds>h;
    state.trackingFraction=fraction;state.coastProof=coastProof;
    state.fullNominalFeasible=nominalOptimal;
    command=struct('actuatorInput',input,'steeringAngle',input(1),'brakingRatio',input(2));
    if carry
        traces=cellfun(@(t)rmfield(t,{'stateJacobians','inheritedSlackHolds'}),traces,'UniformOutput',false);
    else
        traces=localPublishObserverMotion(traces,verifiedMembers);
    end
    prediction=struct('metadata',info,'scenarios',{traces},'memory',zeros(0,1),'information',hypotheses);
    result=struct('command',command,'inputs',best,'prediction',prediction,'state',state);

    function refineClearance(inputs,previousInputs,previousStages)
        % Continue a successful IPOPT correction along its existing direction.
        % Use the largest zero crossing predicted by the deficient holds.
        % Reflect across it, at most one previous step. The second secant
        % uses the change measured by the fine nonlinear replay.
        for step=1:2
            if bestLoss<=lossFloor+slackRoundoff || toc(timer)+replaySeconds>=deadline,return;end
            active=bestSlacks>0;
            decrease=previousStages(active)-bestSlacks(active);
            if any(~isfinite(decrease) | decrease<=0),return;end
            increment=min(1,2*max(bestSlacks(active)./decrease));
            candidateInputs=localCompactRateLimit(inputs+increment*(inputs-previousInputs),previous,ones(1,count),cfg);
            if isequal(candidateInputs,inputs),return;end
            previousStages=bestSlacks;
            previousInputs=inputs;
            inputs=candidateInputs;
            try
                if ~validatePlan(inputs,[],@checkClock),return;end
            catch exception
                if ~any(strcmp(exception.identifier,{'collisionAvoidanceController:invalidTireOperatingPoint', ...
                        'collisionAvoidanceController:nonlinearDomain','collisionAvoidanceController:condensedDeadline'}))
                    rethrow(exception);
                end
                return
            end
        end
    end

    function recordProjectedSolve(stats,seconds,knots)
        if isempty(stats),return;end
        projectedVariables=2*knots;
        attempts=attempts+1;iterationCount=iterationCount+stats.iter_count;
        ipoptSeconds=ipoptSeconds+seconds;solverStatus=string(stats.return_status);
    end

    function tryGeometryProposals(anchorInputs,projectedFlow,seedStages,seedTerminal)
        [arc,stats,seconds,stationaryGap]=localArcProposal(item,anchorInputs,previous,shape,cfg,preparing);
        if ~isempty(stats)
            attempts=attempts+1;iterationCount=iterationCount+stats.iter_count;
            ipoptSeconds=ipoptSeconds+seconds;solverStatus=string(stats.return_status);
            if ~preparing && all(isfinite(arc),'all'),validatePlan(arc,[]);end
        end
        if preparing
            for knots=[3,8]
                for iterations=[6,20,7]
                    [~,stats,seconds]=localProjectedShooting(anchorInputs,item,projectedFlow,shape,cfg,knots,iterations);
                    recordProjectedSolve(stats,seconds,knots);
                end
            end
            return
        end
        needsProjection=stationaryGap<=cfg.outputFeedback.clearanceMeters || max(seedStages)>max(seedTerminal);
        if bestLoss<=lossFloor+slackRoundoff || toc(timer)>=deadline || ~needsProjection
            return
        end
        knots=8;
        if sameEncounter,knots=3;end
        [candidate,stats,seconds]=localProjectedShooting(anchorInputs,item,projectedFlow,shape,cfg,knots);
        recordProjectedSolve(stats,seconds,knots);
        if isempty(stats) || ~all(isfinite(candidate),'all'),return;end
        candidate=localCompactRateLimit(candidate,previous,ones(1,count),cfg);
        incumbentLoss=bestLoss;
        if validatePlan(candidate,[]) && sameEncounter && isfinite(incumbentLoss) && bestLoss<incumbentLoss
            refineClearance(candidate,anchorInputs,seedStages);
        end
    end

    function recheckWitness(inputs,isInherited)
        if isInherited,checkedInheritedWitness=true;end
        if isempty(precise)
            indices=[];
            if sameEncounter,indices=conditioning.retainedIndices;end
            precise=localJointWitnessMembers(hypotheses,prior,indices,shape,cfg);
            if isempty(precise),return;end
        end
        clock=tic;
        [ok,checked,v,sl]=replayCandidate(inputs,precise,[],[],false);
        replaySeconds=toc(clock);validationSeconds=validationSeconds+replaySeconds;
        if ok && ~optionalExpired() && selectReplay(inputs,checked,v,sl,isInherited)
            hypotheses=precise;usedPriorJoint=false;retained=isInherited;initializationSource="recheckedSeparationWitness";
        end
    end

    function tryPreviousCoordinates()
        jointTried=true;
        % Re-evaluate the exact shifted controls in the joint coordinates of
        % the preceding prediction. A measurement restricts this image. It
        % need not make a freshly centered rectangular enclosure lie inside it.
        [joint,compatible]=localAdvanceJointPrediction(prior.jointPrediction, ...
            conditioning.retainedIndices,hypotheses,previous,kernel,cfg,request.block);
        if compatible
            joint=localCacheTargetGrid(joint,count,h);
            clock=tic;
            sameAppliedInput=isequal(previous,prior.appliedInput);
            [shifted,reused]=localCompactShiftedCache(prior,joint,conditioning,inherited,kernel,cfg,sameAppliedInput);
            [ok,checked,v,sl]=replayCandidate(inherited,joint,shifted,[],coastProof);
            loss=sum(sl);
            if ok && selectReplay(inherited,checked,v,sl,true)
                verifiedMembers=joint;retained=true;usedPriorJoint=true;inheritedReusedHolds=reused;
                if ~preparing,deadline=min(deadline,h);end
                initializationSource="shiftedJointPrediction";
            elseif isempty(best) && ~ok && loss==0 && toc(timer)<deadline && ...
                    all(cellfun(@(t)isstruct(t) && isfield(t,'terminal'),checked)) && ...
                    any(cellfun(@(t)~t.terminal.member,checked))
                % The shifted driving prefix passed. Test an earlier handoff
                % to the existing continuation law in these same joint coordinates.
                neutral=terminalSafeSet.continuationControl(cfg,true);
                trial=localCompactRateLimit(repmat(neutral,1,count),previous,ones(1,count),cfg);
                if ~isequal(trial,inherited)
                    [ok,checked,v,sl]=replayCandidate(trial,joint,[],[],true);
                    if ok && sum(sl)==0 && selectReplay(trial,checked,v,sl,false)
                        verifiedMembers=joint;usedPriorJoint=true;coastProof=true;
                        if ~preparing,deadline=min(deadline,h);end
                        initializationSource="certifiedTerminalContinuation";
                    end
                end
            end
            replaySeconds=toc(clock);validationSeconds=validationSeconds+replaySeconds;
        end
    end

    function expired=optionalExpired()
        expired=sameEncounter && ~preparing && ~isempty(best) && toc(timer)>=min(h,deadline);
    end

    function [ok,checked,maximum,sl]=replayCandidate(inputs,members,flows,clockCheck,coast,anchor)
        if nargin<6,anchor={};end
        % A larger area can still win by establishing strict separation.
        % Only a separating incumbent permits pruning at its own area.
        cap=priorCap+slackRoundoff;
        if bestPeak<cfg.outputFeedback.clearanceMeters,cap=min(cap,bestLoss);end
        if ~isempty(anchor) && ~cfg.outputFeedback.transferClearanceMargins && ...
                ~isequal(inputs(:,1),anchor{1}.inputs(:,1))
            anchor={};
        end
        replayAttempts=replayAttempts+1;
        replayStart=tic;
        try
            [ok,checked,maximum,~,sl,skipped,prefixHolds]=localCompactValidate(inputs,members,previous,kernel,cfg,true,flows,clockCheck,cap,coast,requirePositiveGap,anchor);
            transferredHolds=transferredHolds+skipped;commonPrefixHolds=commonPrefixHolds+prefixHolds;
        catch exception
            certificateSeconds=certificateSeconds+toc(replayStart);
            rethrow(exception);
        end
        certificateSeconds=certificateSeconds+toc(replayStart);
        ok=ok && isfinite(sum(sl)) && sum(sl)<=cap;
        if ok && ~any(cellfun(@(accepted)isequal(accepted,inputs),certifiedInputs))
            certifiedInputs{end+1}=inputs;
        end
    end

    function [selected,peak]=selectReplay(inputs,checked,maximum,sl,preferSuffix)
        % Every dispatch path compares the peak over all retained labels.
        % The fixed hold length multiplies every area by the same factor.
        selected=false;
        peak=max(cellfun(@(trace)trace.peakDeficitMeters,checked));
        loss=sum(sl);
        minimumCandidateLoss=min(minimumCandidateLoss,loss);
        order=predictiveSafetyGeometry.compareDeficit(peak,loss,bestPeak,bestLoss,cfg.outputFeedback.clearanceMeters);
        if order>0,return;end
        if order==0
            delta=preferenceDelta(inputs);
            if delta>0 || (delta==0 && ~preferSuffix),return;end
            if delta<0
                preferenceSteps=preferenceSteps+1;preferenceChange=preferenceChange+delta;
            end
        end
        best=inputs;traces=checked;violation=maximum;bestLoss=loss;bestPeak=peak;bestSlacks=sl;
        selected=true;
    end

    function [selected,peak,terminalOnly]=validatePlan(inputs,flows,clockCheck)
        terminalOnly=false;
        if nargin<3,clockCheck=[];end
        clock=tic;
        anchor={};
        if ~isempty(best) && ~usedPriorJoint && isempty(flows)
            if bestLoss==0 && isequal(inputs,best)
                selected=false;peak=bestPeak;
                duplicateComparisons=duplicateComparisons+1;return
            end
            anchor=traces;
        end
        [valid,checked,maximum,slacks]=replayCandidate(inputs,hypotheses,flows,clockCheck,coastProof,anchor);
        replaySeconds=toc(clock);validationSeconds=validationSeconds+replaySeconds;
        selected=false;peak=Inf;
        if nargout>=3 && ~valid && sameEncounter && priorCap==0 && ~isempty(item.target) && ...
                item.ego(4)>cfg.model.kinematicSpeedRange(1) && all(slacks==0) && ...
                all(cellfun(@(t)isstruct(t) && isfield(t,'terminal'),checked))
            % A slow terminal handoff can fail after the whole driving prefix
            % passes. Give the current observer coordinates one repair before
            % falling back to the shifted certificate in its previous coordinates.
            terminalOnly=checked{nominal}.ego(4,end)<cfg.model.kinematicSpeedRange(1) && ...
                any(cellfun(@(t)~t.terminal.member,checked));
        end
        if ~valid || optionalExpired(),return;end
        [selected,peak]=selectReplay(inputs,checked,maximum,slacks,false);
        if ~selected,return;end
        usedPriorJoint=false;
        % On admission keep the configured initialization budget while
        % the incumbent still permits contact. A separated witness can
        % end the search at the control period as on continuation.
        if ~initial && ~preparing && (sameEncounter || (bestLoss>lossFloor+slackRoundoff && ...
                isempty(deferredGeometry) && (~firstEncounter || peak<cfg.outputFeedback.clearanceMeters)))
            % During online operation a feasible incumbent can be dispatched
            % this period. Cold initialization may use its preparation budget.
            deadline=min(deadline,h);
        end
    end

    function improveCruise()
        cruiseMember=item;cruiseMember.target=[];cruiseMember.cover=[];
        first=localCompactSeed(cruiseMember,previous,1,lane,cfg);
        scale=[1/cfg.outputFeedback.steeringMaximum;1];
        if norm(scale.*(first-best(:,1)),Inf)>cfg.outputFeedback.nlpTolerance
            cruise=nominalForecast(count);
            difference=cruise-best;
            step=fraction;
            if fraction<1 && ~isempty(item.terminalForecast.motion)
                path=traces{nominal}.collisionEgo;road=predictiveSafetyGeometry.project(path(1:2,:),lane);
                width=cfg.planner.guideHalfWidthMeters-shape(2)-abs(shape(4));
                forecast=item.terminalForecast;motion=forecast.motion;
                if max(abs(road.lateralPosition))>width && motion.speed(1)>0
                    % On transverse motion, timing and lateral position can
                    % be corrected independently. Weight the search by the
                    % minimum transverse component of the target's unit course.
                    angle=forecast.root(3)+mean(motion.courseOffsets)-road.heading(1);
                    halfWidth=diff(motion.courseOffsets)/2;
                    transverse=sin(max(0,asin(min(1,abs(sin(angle))))-halfWidth));
                    commandError=abs(scale.*difference(:,1));relativeError=commandError/max(commandError);
                    step=fraction.^(1+transverse^2*(1-1.5*relativeError));
                end
            end
            if toc(timer)+replaySeconds>=min(h,deadline),return;end
            trial=best+step.*difference;
            replayStart=tic;
            [ok,checked,mx,sl]=replayCandidate(trial,verifiedMembers,[],@checkClock,coastProof,traces);
            validationSeconds=validationSeconds+toc(replayStart);
            if ok && ~optionalExpired() && selectReplay(trial,checked,mx,sl,false)
                nominalOptimal=bestLoss==0 && all(step==1);
                retained=false;
                initializationSource="interpolatedCruiseWithCertifiedContinuation";
                fraction=min(1,2*fraction);
            else
                fraction=fraction/2;
                if fraction*max(abs(scale.*difference),[],'all')<=cfg.outputFeedback.nlpTolerance
                    fraction=1;
                end
            end
        end
    end

    function trial=routeCorrection(keepLongitudinal)
        trial=[];
        trace=traces{nominal};path=trace.collisionEgo;
        road=predictiveSafetyGeometry.project(path(1:2,:),lane);
        width=cfg.planner.guideHalfWidthMeters-shape(2)-abs(shape(4));
        followsCurve=isfield(lane,'referenceCurve') || all(abs(lane.tangent-lane.tangent(1,:))<1e-12,'all');
        if width<=0 || ~followsCurve || max(abs(road.lateralPosition))<=width,return;end
        [~,closest]=min(vecnorm(path(1:2,:)-trace.targets(1:2,:)));
        offset=max(-width,min(width,road.lateralPosition(closest)));
        frame=predictiveSafetyGeometry.roadFrame(lane,[]);stretch=1-frame(4)*offset;
        if stretch<=0,return;end
        if isfield(lane,'referenceCurve'),len=lane.referenceCurve.length;else,len=sum(lane.segmentLength);end
        curve=struct('origin',frame(1:2)+offset*[-sin(frame(3));cos(frame(3))], ...
            'heading',frame(3),'curvature',frame(4)/stretch,'length',len*stretch);
        free=item;free.target=[];free.cover=[];cc=cfg;
        % In a terminal repair the longitudinal command establishes the
        % handoff. Compare a lateral correction with that command held fixed.
        if ~keepLongitudinal
            angle=path(3,:)-road.heading;
            cc.referenceSpeed=max(0,min(path(4,:).*cos(angle)-path(5,:).*sin(angle)));
        end
        trial=localCompactSeed(free,previous,ones(1,count),struct('referenceCurve',curve),cc,count,zeros(2,1));
        if keepLongitudinal,trial(2,:)=best(2,:);end
    end

    function inputs=nominalForecast(last)
        if size(cruiseForecast,2)<last
            free=item;free.target=[];free.cover=[];
            cruiseForecast=localCompactSeed(free,previous,ones(1,last),lane,cfg);
        end
        inputs=cruiseForecast(:,1:last);
    end

    function delta=preferenceDelta(inputs,incumbent)
        if nargin<2,incumbent=best;end
        % The active encounter has a common neutral tail. Up to the longer
        % handoff include its cost on the shorter plan, even for early handoff.
        last=max(size(inputs,2),size(incumbent,2));
        if size(inputs,2)<last,inputs(:,last)=0;end
        if size(incumbent,2)<last,incumbent(:,last)=0;end
        changed=find(any(inputs~=incumbent,1));
        if isempty(changed),delta=0;return;end
        % All equal commands cancel in the difference of the two costs.
        % Generate the nominal trajectory only up to its last needed input.
        nominalInputs=nominalForecast(changed(end));
        u0=nominalInputs(:,changed);weights=[1/cfg.outputFeedback.steeringMaximum^2;1];
        delta=h/2*sum(weights.*(inputs(:,changed)-incumbent(:,changed)).*(inputs(:,changed)+incumbent(:,changed)-2*u0),'all');
    end

    function tryNormalCorrection()
        % Generate a basis from active inequalities in the metric of the
        % held commands. Every displacement stays in the accumulated span.
        projectionClock=tic;
        weights=diag([1/cfg.outputFeedback.steeringMaximum^2,1]);
        metric=chol(h*kron(model.map.'*model.map,weights));
        inputMatrix=[a;eye(nu);-eye(nu)];limits=[b;upper;-lower];
        point=start;flowCache=rollouts;span=zeros(nu,0);
        for pass=1:3
            [linearization,flowCache]=localCondensedOracle(point,model,true,flowCache,@checkClock,false);
            gradientCalls=gradientCalls+1;
            rows=[linearization.stageGradient,linearization.forwardGradient,linearization.terminalGradient].';
            rhs=-[linearization.stage;linearization.forward;linearization.terminal];
            [step,directions]=localMetricProjection([rows;inputMatrix],[rhs;limits-inputMatrix*point],metric,tolerance);
            if isempty(step),return;end
            span=orth([span,directions]);
            if size(span,2)>=nu,return;end
            normalRank=size(span,2);
            normalSteps=normalSteps+1;
            % Relax toward the reflection only when the actual held-input
            % limits permit it. A nonlinear evaluation decides what survives.
            trial=point+1.5*step;
            if any(inputMatrix*trial>limits+tolerance),trial=point+step;end
            try
                [candidate,flowCache]=localCondensedOracle(trial,model,false,[],@checkClock,false);
            catch exception
                if any(strcmp(exception.identifier,{'collisionAvoidanceController:invalidTireOperatingPoint', ...
                        'collisionAvoidanceController:nonlinearDomain'})),return;end
                rethrow(exception);
            end
            calls=calls+1;point=trial;
            promising=all([candidate.forward;candidate.terminal]<=tolerance) && ...
                all(candidate.stage<cfg.outputFeedback.clearanceMeters);
            if promising,break;end
        end
        if ~promising || ~validatePlan(flowCache.inputs,flowCache),return;end
        normalAccepted=true;
        if stopAtZero && bestLoss==0,return;end
        % One IPOPT step can need two Jacobians and a fresh replay. Keep
        % the verified plan when the estimated work exceeds the budget.
        costEstimate=2*toc(projectionClock)/normalSteps+replaySeconds;
        if ~preparing && toc(timer)+costEstimate>=min(h,deadline),return;end
        % In the orthonormal coordinates the exact fixed-cruise objective
        % has identity Hessian. Project the sensitivity map once, keeping
        % the original interpolation and offset for every forward rollout.
        normalBasis=metric\span;
        gradient=h*weights*(flowCache.inputs-nominalForecast(count))*model.map;
        savedCache=cache;savedRollouts=rollouts;fullMap=model.controlMap;
        model.controlMap=fullMap*normalBasis;
        cacheU=point;cache=candidate;rollouts=flowCache;
        solveIpopt(point,-normalBasis.'*gradient(:));
        normalImproved=~isequal(best,flowCache.inputs);
        normalBasis=[];model.controlMap=fullMap;
        cache=savedCache;rollouts=savedRollouts;cacheU=start;
    end

    function solveIpopt(start,normalTarget)
        import casadi.*
        % Expose the same nonlinear values in either the active subspace
        % or the original scaled actuator coordinates.
        checkClock();
        domainKnots=[];
        if exist('casadiFunctionCallback','file')~=2
            addpath(fullfile(fileparts(fileparts(mfilename('fullpath'))),'optimization'));
        end
        residualCount=2*count+numel(model.hypotheses);
        % A separating suffix with zero area already attains the lower bound.
        atZero=priorCap==0;
        restricted=~isempty(normalBasis);
        if seekZero && ~restricted,outputCount=1;else,outputCount=residualCount;end
        % In a clearance-only restoration, equilibrate each actuator knot
        % by the diagonal of the regularized local least-squares model of
        % the pseudo-Huber merit. A unit scaled step then accounts for its
        % effect on every violated clearance. All bounds use the same map.
        controlScale=physicalScale;
        meritTransition=0;
        if ~restricted && (seekZero || atZero)
            seed=evaluate(start,false);
            terminalRow=seed.terminal>tolerance;
            violated=seed.stage>0;
            terminalOnly=nnz(terminalRow)==1 && ~any(violated);
            marginOnly=~any(terminalRow) && any(violated) && max(seed.stage)<cfg.outputFeedback.clearanceMeters;
            if ~preparing && all(seed.forward<=0) && ((seekZero && terminalOnly) || marginOnly)
                % Reflect the current knots across the tangent of the remaining
                % deficit in normalized actuator coordinates. A margin-only
                % correction uses the gradient of the norm of its positive rows.
                seed=evaluate(start,true);
                if terminalOnly
                    residual=seed.terminal(terminalRow);
                    gradient=seed.terminalGradient(:,terminalRow);
                else
                    residual=norm(seed.stage(violated));
                    gradient=seed.stageGradient(:,violated)*(seed.stage(violated)/residual);
                end
                normal=physicalScale.*gradient;
                normSquared=normal.'*normal;
                if normSquared>eps
                    reflected=start-2*residual/normSquared*(physicalScale.*normal);
                    admissible=all(reflected>=lower & reflected<=upper) && all(a*reflected<=b);
                    if terminalOnly && ~admissible && all(isfinite(reflected))
                        physical=reshape(reflected,2,[])*model.map.'+model.offset;
                        clipped=localCompactRateLimit(physical,previous,ones(1,count),cfg);
                        validatePlan(clipped,[]);
                        if bestLoss<=lossFloor+slackRoundoff,return;end
                    end
                    if admissible
                        seedRollouts=rollouts;
                        trial=evaluate(reflected,false);
                        if bestLoss<=lossFloor+slackRoundoff || (reducedSearch && ~isempty(reducedPoint)),return;end
                        % Use the new expansion point only if its original
                        % nonlinear constraints improve without a new deficit.
                        if terminalOnly
                            better=all(trial.stage<=0) && max(trial.terminal)<residual;
                        else
                            better=all(trial.terminal<=tolerance) && norm(max(0,trial.stage))<residual;
                        end
                        if better && all(trial.forward<=0)
                            start=reflected;seed=trial;
                        else
                            % IPOPT will start at the original knots. Keep their
                            % evaluated flow and derivatives after probing the tangent.
                            cacheU=start;cache=seed;rollouts=seedRollouts;
                        end
                    end
                end
            end
        end
        if seekZero && ~restricted
            active=seed.stage>0;
            monitorProgress=~preparing && ~reducedSearch && ~rebalance && any(active) && ...
                (firstEncounter || any(seed.terminal>tolerance) || (inheritedContact && ~fieldTried));
            previousResidual=Inf;slowSteps=0;
            if rebalance
                % Equilibrate the active residual Jacobian at the original guide.
                % The median keeps a typical knot in its original physical units.
                seed=evaluate(start,true);
                residual=[seed.stage;seed.forward;seed.terminal];
                jacobian=[seed.stageGradient,seed.forwardGradient,seed.terminalGradient];
                violated=residual>0;
                columns=jacobian(:,violated).*physicalScale;
                diagonal=1+columns.^2*(1./hypot(1,residual(violated)));
                if all(isfinite(diagonal))
                    controlScale=physicalScale./sqrt(diagonal)*sqrt(median(diagonal));
                end
            elseif any(active) && all(seed.forward<=0) && all(seed.terminal<=0)
                meritTransition=cfg.outputFeedback.clearanceMeters;
                seed=evaluate(start,true);
                jacobian=seed.stageGradient(:,active).*physicalScale;
                weights=1./hypot(1,seed.stage(active));
                diagonal=1+jacobian.^2*weights;
                if all(isfinite(diagonal))
                    controlScale=physicalScale./sqrt(diagonal);
                end
            end
        end
        % The first IPOPT evaluation must map exactly to the cached seed,
        % including when division followed by multiplication rounds a knot.
        knotOrigin=start;
        if restricted
            dimension=size(normalBasis,2);
            scaledOrigin=zeros(dimension,1);
            lb=-inf(dimension,1);ub=-lb;
        else
            dimension=nu;
            scaledOrigin=start./controlScale;
            lb=lower./controlScale;ub=upper./controlScale;
        end
        oracle=casadiFunctionCallback('pcbf_rollout',[dimension,1],[outputCount,1], ...
            @ipoptValues,@ipoptJacobian);
        oracleLifetime=onCleanup(@()oracle.release());
        v=MX.sym('knots',dimension);value=oracle.call({v});value=value{1};
        if restricted
            % Zero is the lower bound of the integrated PCBF loss. Solve
            % its zero level first, with every physical inequality present.
            inputRows=[a*normalBasis;normalBasis;-normalBasis];
            room=[b-a*start;upper-start;start-lower];
            varying=any(inputRows,2) | room<0;
            constraints=[value;inputRows(varying,:)*v-room(varying)];
            objective=.5*sumsqr(v-normalTarget);
        else
            inputRows=sparse(a.*controlScale.');
            constraints=inputRows*v-b;
        end
        if ~restricted && seekZero
            % The scalar merit proposes a zero-deficit trajectory. Only a
            % full nonlinear replay can authorize dispatch.
            objective=value;
        elseif ~restricted
            stage=value(1:count);
            objective=sum(fmax(stage,0));
            hard=[value(count+1:residualCount);constraints];
            if atZero
                constraints=[stage;hard];
                % The primary value is fixed at zero on the feasible set.
                objective=sumsqr(v-start./controlScale)/nu;
            else
                constraints=hard;
            end
        end
        ng=size(constraints,1);constraintCount=ng;
        % nlpsol outputs x, f, g, lam_x, lam_g, lam_p.
        stop=casadiFunctionCallback('pcbf_stop',[[dimension;1;ng;dimension;ng;0],ones(6,1)],[1,1], ...
            @stopIpopt);
        stopLifetime=onCleanup(@()stop.release());
        options=struct('print_time',false,'error_on_fail',false,'calc_lam_p',false, ...
            'iteration_callback',stop,'show_eval_warnings',false, ...
            'ipopt',struct('print_level',0,'sb','yes','max_iter',cfg.outputFeedback.nlpMaximumIterations, ...
            'hessian_approximation','limited-memory','bound_relax_factor',0, ...
            'mu_strategy','monotone','mu_init',1e-6,'bound_push',1e-6,'bound_frac',1e-6, ...
            'tol',tolerance,'constr_viol_tol',tolerance));
        if restricted
            options.ipopt.max_iter=1;
        elseif seekZero
            options.ipopt.max_iter=proposalIterations;
            if any(seed.terminal>tolerance) || any(seed.forward>tolerance)
                % In scaled knot coordinates a log-barrier row contributes
                % curvature mu/d^2, where d is the distance to its plane.
                rowNorm=sqrt(sum(inputRows.^2,2));
                nonzero=rowNorm>0;
                rowDistance=(b(nonzero)-a(nonzero,:)*start)./rowNorm(nonzero);
                distance=max(0,min([(start-lower)./controlScale; ...
                    (upper-start)./controlScale;rowDistance]));
                options.ipopt.mu_init=max(options.ipopt.mu_init,min(0.1,distance^2));
            end
            % A rejected trial costs a full nonlinear rollout. Backtrack by
            % two halvings at a time when searching for a zero PCBF deficit.
            options.ipopt.alpha_red_factor=0.25;
        end
        % The offline prewarm uses realmax. Passing it through the CasADi
        % options converter can overflow; omit a wall limit for that case.
        searchEnd=min(deadline,proposalDeadline);
        if searchEnd<flintmax,options.ipopt.max_wall_time=max(.001,searchEnd-toc(timer));end
        nlp=nlpsol('compact_pcbf','ipopt',struct('x',v,'f',objective,'g',constraints),options);
        solverLifetime=onCleanup(@()delete(nlp));
        attempts=attempts+1;
        if restricted,normalVariables=dimension;end
        ipoptClock=tic;
        answer=nlp('x0',scaledOrigin,'lbx',lb,'ubx',ub,'lbg',-inf(ng,1),'ubg',zeros(ng,1));
        ipoptSeconds=ipoptSeconds+toc(ipoptClock);
        stats=nlp.stats();solverStatus=string(stats.return_status);
        iterationCount=iterationCount+stats.iter_count;
        if monitorProgress && restartPending
            proposalIterations=proposalIterations-stats.iter_count;
            restartPending=proposalIterations>0;
        end
        converged=stats.success;
        if toc(timer)>=deadline,budgetStopped=true;budgetStopPhase=budgetPhase;end
        % A solver status alone never authorizes an actuator command.
        point=full(answer.x);
        clear solverLifetime options objective constraints hard stage value
        clear stopLifetime oracleLifetime
        if bestLoss>lossFloor+slackRoundoff && all(isfinite(point)) && toc(timer)<deadline
            evaluate(decodeKnots(point),false);
        end
    end

    function knots=decodeKnots(point)
        if isempty(normalBasis)
            knots=knotOrigin+(point-scaledOrigin).*controlScale;
        else
            knots=knotOrigin+normalBasis*point;
        end
    end

    % Keep callback state in the controller frame. A callback must not retain
    % the solver workspace that owns it across an encounter or MATLAB exit.
    function stop=stopIpopt(args)
        stop=double(toc(timer)>=min(deadline,proposalDeadline) || (reducedSearch && ~isempty(reducedPoint)) || bestLoss<=lossFloor+slackRoundoff);
        % Let IPOPT exercise its linear solver on the discarded startup call.
        if preparing && bestLoss<=lossFloor+slackRoundoff,stop=0;return;end
        if ~isempty(normalBasis)
            stop=double(toc(timer)>=deadline);
            return
        end
        if stop || ~seekZero || reducedSearch,return;end
        if monitorProgress
            % Two consecutive accepted steps with little reduction suggest
            % that the current knot scaling is wasting rollout evaluations.
            if bestResidual>=0.9*previousResidual,slowSteps=slowSteps+1;else,slowSteps=0;end
            previousResidual=bestResidual;
            if slowSteps>=2
                if inheritedContact && ~fieldTried
                    fieldPending=true;
                elseif ~firstEncounter
                    restartPending=true;
                end
                stop=1;return
            end
        end
        knots=decodeKnots(full(args{1}));
        if ~isequal(knots,cacheU)
            domainKnots=[];
            return
        end
        geometryPassed=all(cache.stage<=0) && all(cache.terminal<=tolerance);
        if ~geometryPassed && all(cache.forward<=0)
            domainKnots=knots;
            return
        end
        % The accepted step can clear the obstacle but leave the tire domain.
        % Replay one interior control sequence before requesting another step.
        if ~isempty(domainKnots) && geometryPassed && any(cache.forward>0)
            midpoint=domainKnots+(knots-domainKnots)/2;
            if all(a*midpoint-b<=tolerance) && all(midpoint>=lower-tolerance & midpoint<=upper+tolerance)
                midpointReplays=midpointReplays+1;
                inputs=reshape(midpoint,2,nodes)*model.map.'+model.offset;
                try
                    validatePlan(inputs,[],@checkClock);
                catch exception
                    if ~strcmp(exception.identifier,'collisionAvoidanceController:condensedDeadline'),rethrow(exception);end
                end
                stop=double(bestLoss<=lossFloor+slackRoundoff || toc(timer)>=deadline);
            end
        end
        domainKnots=[];
    end

    function output=ipoptValues(args)
        e=evaluate(decodeKnots(full(args{1})),false);
        stage=e.stage;
        if ~seekZero
            stage=localDensityRows(rollouts,model,stage);
        end
        output=[stage;e.forward;e.terminal];
        if seekZero && isempty(normalBasis)
            residual=max(output,0);
            output=localFeasibilityMerit(residual,meritTransition,tolerance);
        end
    end

    function output=ipoptJacobian(args)
        u=decodeKnots(full(args{1}));
        if ~isempty(normalBasis)
            e=evaluate(u,true);
            output=[e.stageGradient,e.forwardGradient,e.terminalGradient].';
            return
        end
        if seekZero
            e=evaluate(u,false);
            residual=max([e.stage;e.forward;e.terminal],0);
            % At zero every squared positive-part term has zero derivative,
            % including a constraint exactly on its boundary.
            if ~any(residual)
                output=zeros(1,nu);
                return
            end
        end
        e=evaluate(u,true);
        gradients=[e.stageGradient,e.forwardGradient,e.terminalGradient];
        if ~seekZero && any(e.stage>0)
            % The swept normal and active polynomial can switch. Differentiate
            % the same integrated values as the positive-budget callback.
            active=find(e.stage>0);
            columns=active(:).';
            gradients(:,columns)=0;
            activeKnots=find(any(model.controlMap(1:2*active(end),:),1));
            for knot=activeKnots
                checkClock();step=eps^(1/3)*max(1,abs(u(knot)));
                offsets=[-min(step,max(0,u(knot)-lower(knot))),min(step,max(0,upper(knot)-u(knot)))];
                if diff(offsets)==0,continue;end
                sideValues=zeros(numel(columns),2);
                for side=1:2
                    trial=u;trial(knot)=trial(knot)+offsets(side);
                    [trialValue,trialFlow]=localCondensedOracle(trial,model,false,[],@checkClock,false);
                    stage=localDensityRows(trialFlow,model,trialValue.stage);
                    sideValues(:,side)=stage(active);
                end
                gradients(knot,columns)=diff(sideValues,1,2).'/diff(offsets);
            end
        end
        if seekZero
            [~,weights]=localFeasibilityMerit(residual,meritTransition,tolerance);
            gradients=gradients*weights;
        end
        output=(gradients.*controlScale).';
    end

    function checkRepairClock()
        if toc(timer)>=budget
            error('collisionAvoidanceController:condensedDeadline','The continuation comparison budget elapsed.');
        end
    end
    function checkClock()
        if toc(timer)>=deadline
            budgetStopped=true;budgetStopPhase=budgetPhase;
            error('collisionAvoidanceController:condensedDeadline','The feasibility search budget elapsed.');
        end
    end
    function result=evaluate(u,derivatives)
        if ~isequal(cacheU,u)
            [cache,rollouts]=localCondensedOracle(u,model,derivatives,[],[],false);
            cacheU=u;calls=calls+1;gradientCalls=gradientCalls+derivatives;
            reducedCalls=reducedCalls+reducedSearch;
            if restoration,considerSolution(u);end
        elseif derivatives && ~cache.derivatives
            flow=rollouts.trajectories{1}.oracle;
            if ~isempty(normalBasis)
                [cache,rollouts]=localCondensedOracle(u,model,true,rollouts,[],false);
            elseif seekZero && numel(model.hypotheses)==1 && all(cache.forward<=0) && all(cache.stage<=0) ...
                    && cache.terminal>0 && cache.terminal==flow.terminal
                cache=localTerminalMeritDerivatives(cache,flow,model);
            elseif seekZero && numel(model.hypotheses)==1 && all(cache.forward<=0) && all(cache.terminal<=0)
                cache=localClearanceMeritDerivatives(cache,rollouts.trajectories{1}.oracle,model);
            else
                [cache,rollouts]=localCondensedOracle(u,model,true,rollouts,[],false,seekZero && numel(model.hypotheses)==1);
            end
            gradientCalls=gradientCalls+1;
        end
        result=cache;
    end
    function considerSolution(u)
        if ~reducedSearch
            residual=sum(max(0,[cache.stage;cache.terminal;cache.forward;a*u-b;u-upper;lower-u]).^2);
            if residual<bestResidual
                bestResidual=residual;bestPoint=u;
                if ~isempty(item.target),trialInputs=reshape(u,2,nodes)*model.map.'+model.offset;end
            end
        end
        loss=sum(max(0,cache.stage));
        if (min(bestLoss,priorCap)==0 && loss>tolerance) || ...
                max([cache.forward;cache.terminal;a*u-b;lower-u;u-upper])>tolerance
            return
        end
        inputs=reshape(u,2,nodes)*model.map.'+model.offset;
        if reducedSearch
            reducedPoint=u;
            selected=validatePlan(inputs,[]);
            reducedAccepted=reducedAccepted || selected;
        else
            validatePlan(inputs,rollouts);reuseCount=reuseCount+1;
        end
    end
end

function available=localStoredPlanAvailable(prior,cfg)
    available=prior.collisionTargetActive && ...
        prior.configuration.outputFeedback.clearanceMeters==cfg.outputFeedback.clearanceMeters && ...
        isfield(prior,'storedPlan') && ~isempty(prior.storedPlan) && ...
        isfield(prior,'deficitCertificate') && isstruct(prior.deficitCertificate) && ...
        isfield(prior.deficitCertificate,'density') && ...
        isequal(prior.fineControls,prior.storedPlan.inputs) && ...
        isequal(prior.appliedInput,prior.fineControls(:,1)) && ...
        isequal(prior.deficitCertificate.density,prior.storedPlan.density);
end

function [traces,stored]=localStoredSuffix(prior,indices,h)
    % Sensor conditioning has already checked the applied command, time,
    % parameters and surviving labels. Restrict the original numerical
    % witness by index, without moving it into a newly estimated frame.
    stored=prior.storedPlan;
    stored.entries=stored.entries(indices);
    stored.traces=stored.traces(indices);
    stored.firstHold=stored.firstHold+1;
    stored.density=stored.density(2:end,:,indices);
    traces=stored.traces;
    for j=1:numel(traces)
        t=traces{j};k=stored.firstHold;n=size(t.inputs,2);
        if k<=n
            t.inputs=t.inputs(:,k:end);
            t.collisionEgo=t.collisionEgo(:,k:end);t.ego=t.collisionEgo;
            t.denseEgo=t.denseEgo(:,1+(k-1)*t.validationSubsteps:end);
            t.collisionTimes=(0:n-k+1)*h;t.targets=t.targets(:,k:end);
            t.density=stored.density(:,:,j);t.stageMeters=t.stageMeters(k:end);
            t.inheritedSlackHolds=n-k+1;
        else
            % No finite forecast beyond handoff is implied by membership.
            t.inputs=t.terminal.input;t.collisionTimes=0;
            t.collisionEgo=t.collisionEgo(:,end);t.ego=t.collisionEgo;
            t.denseEgo=t.ego;t.targets=t.targets(:,end);
            t.density=zeros(1,size(t.density,2));t.stageMeters=0;
            t.inheritedSlackHolds=0;
        end
        t.peakDeficitMeters=predictiveSafetyGeometry.peakDeficit(t.density);
        t.stateJacobians=[];t.egoTube=[];t.certificateFirstHold=k;
        if isfield(t,'endpointHullSupport'),t=rmfield(t,'endpointHullSupport');end
        traces{j}=t;
    end
end

function [step,directions]=localMetricProjection(rows,room,metric,tolerance)
    % min ||y||^2 / 2 with D y <= d, y = metric * step.
    % The dual stationarity equation y = -D(active,:)' * lambda
    % reduces each solve to the Gram matrix of the current support.
    step=[];directions=[];
    if any(~isfinite(rows),'all') || any(isnan(room) | room==-Inf),return;end
    scaled=rows/metric;
    lengths=vecnorm(scaled,2,2);use=lengths>1e-11 & isfinite(room);
    if any(room(~use)<0),return;end
    D=scaled(use,:)./lengths(use);d=room(use)./lengths(use);
    y=zeros(size(rows,2),1);active=zeros(0,1);lambda=zeros(0,1);
    for exchange=1:2*numel(y)
        [violation,index]=max(D*y-d);
        if isempty(index) || violation<=1e-10
            if isempty(active),return;end
            candidate=metric\y;
            if any(~isfinite(candidate)) || any(rows*candidate-room>tolerance),return;end
            step=candidate;directions=D(active,:).';
            return
        end
        if any(active==index),return;end
        active(end+1,1)=index;lambda(end+1,1)=0;
        while ~isempty(active)
            support=D(active,:);gram=support*support.';
            if rcond(gram)<1e-12,return;end
            target=-(gram\d(active));
            if any(~isfinite(target)),return;end
            negative=find(target<0);
            if isempty(negative),lambda=target;break;end
            % Follow the dual segment to the first zero multiplier.
            [fraction,which]=min(lambda(negative)./(lambda(negative)-target(negative)));
            lambda=lambda+fraction*(target-lambda);
            drop=negative(which);active(drop)=[];lambda(drop)=[];
        end
        y=-D(active,:).'*lambda;
    end
end

function precise=localJointWitnessMembers(members,prior,indices,shape,cfg)
    if ~any(arrayfun(@(m)~isempty(m.cover),members)),precise=[];return;end
    precise=members;
    for j=1:numel(precise)
        if isempty(precise(j).cover),continue;end
        precise(j).cover.recheckNormals=true;
        cover=precise(j).cover;tail=precise(j).terminalForecast;
        bridgeNode=size(cover.boxes,2);
        joint=[cover.boxes,tail.boxes(:,2:end)];
        time=tail.age+(0:size(joint,2)-1)*cover.h;
        joint=predictiveSafetyGeometry.restrictToTargetArcs(joint,tail.root,tail.bounds,tail.motion,time,cfg.target.observerDomain);
        joint=predictiveSafetyGeometry.restrictToMomentFootprint(joint,tail.root,tail.bounds,tail.motion,time);
        precise(j).cover.boxes=joint(:,1:bridgeNode);
        precise(j).terminalForecast.boxes=joint(:,bridgeNode:end);
        if isempty(indices) || ~isfield(prior,'retainedTrajectories'),continue;end
        old=prior.retainedTrajectories{indices(j)};
        if ~isfield(old,'footprints') || isempty(old.footprints) || ~isfield(old,'acquiredAt') || ...
                old.acquiredAt~=precise(j).acquiredAt,continue;end
        n=min([size(old.collisionEgo,2)-1,size(old.footprints,2)-1,size(precise(j).cover.boxes,2)]);
        idx=2:n+1;
        [~,g]=predictiveSafetyGeometry.rectangleClearance(old.collisionEgo(:,idx),old.footprints(:,idx),shape);
        normals=g(1:2,:);
        if isfield(precise,'targetGauge') && ~isempty(precise(j).targetGauge)
            d=predictiveSafetyGeometry.direction(precise(j).targetGauge.angle);
            normals=[d,[-d(2);d(1)]]*normals;
        end
        precise(j).cover.normals(:,1:n)=normals;
    end
end

function [inputs,stats,seconds]=localProjectedShooting(guide,item,flow,shape,cfg,knotCount,prepareIterations)
    % Solve for interpolated actuator corrections along the single guide.
    % When the conflict is early, only knots in its causal prefix vary. The
    % full Fiala rollout, dual clearance and terminal test decide admission.
    import casadi.*
    persistent preparedSolvers

    inputs=[];stats=[];seconds=0;
    if size(guide,2)<2,return;end
    count=size(guide,2);
    lastNearStage=find(flow.activeStages(1:count) & flow.localStage(1:count)>-max(shape(1:2)),1,'last');
    localCorrection=~isempty(lastNearStage) && lastNearStage<count/2 && flow.terminal<0;
    iterations=7;
    if localCorrection
        iterations=20;
        if any(flow.terminalGradient),iterations=6;end
    end
    if nargin>=7,iterations=prepareIterations;localCorrection=iterations~=7;end
    total=flow.total;last=count;
    if localCorrection && ~isempty(lastNearStage)
        last=min(count,lastNearStage+max(2,ceil((lastNearStage-1)/2)));
    end
    if localCorrection
        capacity=64;
        % Only the optional padding may extend beyond the prepared graph.
        if nargin>=7 || lastNearStage<=capacity,last=min(last,capacity);end
    else
        capacity=224;
    end
    if last<count,total=last;end
    if total>capacity,return;end
    damping=.004;
    if localCorrection,damping=.0002;end
    if isempty(preparedSolvers),preparedSolvers={};end
    key={knotCount,iterations,capacity,cfg.model,cfg.vehicle,cfg.tire,cfg.roadLoad,cfg.controller.sampleTime,cfg.outputFeedback.steeringMaximum, ...
        cfg.outputFeedback.nlpJit,cfg.outputFeedback.nlpCompiler,cfg.outputFeedback.nlpCompilerOptimization};
    cacheIndex=0;
    for i=1:size(preparedSolvers,1)
        if isequaln(preparedSolvers{i,1},key)
            cacheIndex=i;
            break
        end
    end
    if cacheIndex==0
        correction=MX.sym('correction',2,knotCount);params=MX.sym('physical',4);root=MX.sym('root',6);
        data=MX.sym('geometry',8+knotCount,capacity);scale=MX.sym('scale',2);t=MX.sym('terminal',7);
        sx=SX.sym('x',6);su=SX.sym('u',2);sp=SX.sym('p',4);
        midstate=localRk4(sx,su,sp,cfg.controller.sampleTime/2,cfg);
        half=Function('halfstep',{sx,su,sp},{midstate});endstate=half(midstate,su,sp);
        stopped=(su(2)<=0)&(endstate(4)<.2*cfg.model.brakeHoldSpeed);
        step=Function('coarse_step',{sx,su,sp},{[endstate(1:3);if_else(stopped,SX.zeros(3,1),endstate(4:6))]});
        q=MX.sym('x',6);command=MX.sym('u',2);active=MX.sym('active');
        advance=Function('step',{q,command,params,active},{if_else(active,step(q,command,params),q,true)});
        rollout=advance.mapaccum(capacity);
        candidate=data(1:2,:)+diag(scale)*correction*data(9:end,:);
        upper=repmat([cfg.outputFeedback.steeringMaximum;1],1,capacity);
        controls=fmax(-upper,fmin(upper,candidate));
        states=rollout(root,controls,repmat(params,1,capacity),data(8,:));
        d=data(6,:)+sum1(data(3:5,:).*states(1:3,:));
        distances=fmax(0,d).*data(7,:);
        terminal=fmax(0,t(7)+dot(t(1:6),states(:,end)));
        f=sum2(sqrt(1+distances.^2)-1)+10*(sqrt(1+terminal^2)-1) + damping*sumsqr(correction);
        problem=struct('x',correction(:),'p',[root;params;scale;data(:);t],'f',f);
        options=struct('print_time',false,'error_on_fail',false,'calc_lam_p',false, ...
            'ipopt',struct('print_level',0,'sb','yes','max_iter',iterations,'tol',1e-4, ...
            'hessian_approximation','limited-memory','mu_init',1e-5,'bound_relax_factor',0));
        if cfg.outputFeedback.nlpJit
            folder=tempname;mkdir(folder);options.jit=true;options.compiler='shell';
            % IPOPT emits its generated dependency source into the process
            % working directory even when the compiler has an output directory.
            sourceDirectory=pwd;restoreDirectory=onCleanup(@()cd(sourceDirectory));
            cd(folder);
            options.jit_options=struct('flags',sprintf('-O%d -march=native -fno-math-errno -ffp-contract=off',cfg.outputFeedback.nlpCompilerOptimization), ...
                'compiler',char(cfg.outputFeedback.nlpCompiler),'directory',[folder filesep]);
        end
        solver=nlpsol('projected_fiala','ipopt',problem,options);
        if cfg.outputFeedback.nlpJit,clear restoreDirectory;end
        preparedSolvers(end+1,:)={key,solver};
    else
        solver=preparedSolvers{cacheIndex,2};
    end
    states=[item.ego,flow.ends];
    % Reconcile all active swept constraints at their influencing end pose.
    data=zeros(8+knotCount,capacity);data(1:2,1:total)=flow.allInputs(:,1:total);
    activeStages=find(flow.activeStages & flow.nodeIndices>1 & flow.nodeIndices<=total+1);
    sample=flow.nodeIndices(activeStages);chart=item;chart.egoTube=flow.egoTube;
    normalGradient=zeros(3,0);
    if ~isempty(sample),[~,normalGradient]=localCompactNodeGap(chart,states(:,sample),flow.boxes(:,sample),sample,shape);end
    for i=1:numel(activeStages)
        holdIndex=sample(i)-1;deficit=flow.localStage(activeStages(i));
        if data(7,holdIndex) && deficit<=flow.localStage(data(7,holdIndex)),continue;end
        data(3:5,holdIndex)=-normalGradient(:,i);
        data(6,holdIndex)=deficit+6*cfg.outputFeedback.clearanceMeters+normalGradient(:,i).'*states(1:3,holdIndex+1);
        data(7,holdIndex)=activeStages(i);
    end
    data(7,:)=data(7,:)>0;data(8,1:total)=1;
    knots=linspace(0,1,knotCount).^1.4;
    if localCorrection && ~isempty(lastNearStage)
        knots=linspace(0,1,knotCount);
    end
    map=zeros(knotCount,count);map(:,1:last)=interp1(knots,eye(knotCount),linspace(0,1,last)).';
    data(9:end,1:last)=map(:,1:last);
    steerScale=atan2(cfg.vehicle.wheelbase*min(cfg.tire.frictionCoefficient)*cfg.vehicle.gravity,max(1,item.ego(4)^2));scale=[steerScale;1];
    g=flow.terminalGradient(:);term=[g;flow.terminal+6*cfg.outputFeedback.clearanceMeters-g.'*states(:,end)];
    if last<count,term=zeros(7,1);end
    parameters=[item.ego;item.parameters;scale;data(:);term];
    if any(~isfinite(parameters)),return;end
    clock=tic;
    solution=solver('x0',zeros(2*knotCount,1),'lbx',-3*ones(2*knotCount,1),'ubx',3*ones(2*knotCount,1),'p',parameters);
    seconds=toc(clock);stats=solver.stats();correction=reshape(full(solution.x),2,knotCount);
    inputs=guide+scale.*(correction*map);
end

function [inputs,stats,seconds,stationaryGap]=localArcProposal(item,guide,previous,shape,cfg,preparing)
    import casadi.*
    persistent solver
    N=24;
    if isempty(solver)
        % The columns are a relative time, a unit normal and the target's
        % support in that direction. All observation data are NLP parameters.
        w=SX.sym('actuation',3);p=SX.sym('geometry',4*N+13);
        speed=p(1);slip=p(2);yaw=p(3);wheelbase=p(4);gain=p(5);load=p(6);
        body=p(7:10);steerScale=p(11);reference=p(12:13);
        data=reshape(p(14:end),4,N);time=data(1,:);axis=data(2:3,:);
        ratio=w(2);delta=steerScale*w(1)*sqrt(fmax(1e-12,1-ratio^2));
        accel=gain*ratio-load;
        duration=if_else(accel<0,fmin(time,-speed/fmin(-1e-8,accel)),time);
        distance=speed*duration+.5*accel*duration.^2;
        turn=tan(delta)/wheelbase*distance;half=turn/2;
        small=abs(half)<1e-4;
        chord=distance.*if_else(small,1-half.^2/6,sin(half)./if_else(small,1,half));
        center=[chord.*cos(yaw+slip+half);chord.*sin(yaw+slip+half)];
        along=axis(1,:).*cos(yaw+turn)+axis(2,:).*sin(yaw+turn);
        across=axis(2,:).*cos(yaw+turn)-axis(1,:).*sin(yaw+turn);
        gap=sum1(axis.*center)+body(3)*along+body(4)*across-body(1)*abs(along)-body(2)*abs(across)-data(4,:);
        problem=struct('x',w,'p',p,'f',-w(3)+.015*sumsqr(w(1:2)-reference),'g',w(3)-gap(:));
        options=struct('print_time',false,'error_on_fail',false,'ipopt',struct('print_level',0,'sb','yes', ...
            'max_iter',35,'tol',1e-4,'mu_init',1e-4,'bound_push',1e-6,'bound_relax_factor',0));
        solver=nlpsol('pcbf_arc_proposal','ipopt',problem,options);
    end
    count=size(guide,2);nodes=1+round(linspace(0,count,N));time=(nodes-1)*cfg.controller.sampleTime;
    if isempty(item.cover),boxes=localTargetGridNodes(item,nodes,cfg.controller.sampleTime);
    else,boxes=item.cover.boxes(:,nodes);end
    chart=item;chart.egoTube=[];x=item.ego;
    course=predictiveSafetyGeometry.direction(x(3));
    targetCourse=predictiveSafetyGeometry.direction(item.target(3)+item.target(6));
    alignment=max(0,course.'*targetCourse)^2;
    if item.target(4)==0,alignment=0;end
    velocity=[course,[-course(2);course(1)]]*x(4:5);
    anchor=repmat(x,1,N);anchor(1:2,:)=x(1:2)+alignment*velocity*time;
    [gap,g]=localCompactNodeGap(chart,anchor,boxes,nodes,shape);
    stationaryGap=min(gap);inputs=[];stats=[];seconds=0;
    if ~preparing && alignment<eps && stationaryGap<=cfg.outputFeedback.clearanceMeters,return;end
    normals=g(1:2,:);direction=predictiveSafetyGeometry.direction(x(3));
    axes=[direction,[-direction(2);direction(1)]].'*normals;
    support=sum(normals.*(anchor(1:2,:)-x(1:2)),1)+shape(3:4).'*axes-shape(1:2).'*abs(axes)-gap;
    speed=hypot(x(4),x(5));physical=localOfPhysicalConfiguration(item,cfg);
    gain=nonlinearBicycleModel.tireAccelerationGain(physical);
    scale=atan2(cfg.vehicle.wheelbase*min(physical.tire.frictionCoefficient)*cfg.vehicle.gravity,max(1,speed^2));
    load=nonlinearBicycleModel.roadLoad(x(4),cfg)/cfg.vehicle.m;
    reference=mean(guide,2)./[scale;1];
    data=[time;normals;support];params=[speed;atan2(x(5),max(.01,x(4)));x(3);cfg.vehicle.wheelbase;gain;load;shape;scale;reference;data(:)];
    maximum=cfg.outputFeedback.steeringMaximum/scale;
    limit=min(maximum,.25+alignment*maximum);
    clock=tic;
    answer=solver('x0',[reference;0],'lbx',[-limit;cfg.actuation.brakingRatioMinimum;-inf], ...
        'ubx',[limit;cfg.actuation.brakingRatioMaximum;inf],'p',params,'lbg',-inf(N,1),'ubg',zeros(N,1));
    seconds=toc(clock);stats=solver.stats();w=full(answer.x);
    input=[w(1)*scale*sqrt(max(0,1-w(2)^2));w(2)];
    inputs=localCompactRateLimit(repmat(input,1,count),previous,ones(1,count),cfg);
end

function [value,weights]=localFeasibilityMerit(residual,transition,tolerance)
    scale=hypot(1,residual);
    mass=sum(residual.*(residual./(1+scale)));
    % Keep the original search slope above the clearance scale. Below it,
    % a regularized square root counters the flattening of the squared loss.
    % Both branches have the same value and first derivative at the join.
    join=sqrt(transition^2+tolerance^2);
    if 2*mass<transition^2
        root=sqrt(2*mass+tolerance^2);
        value=join*(2*mass/(root+tolerance));
        slope=join/root;
    else
        value=mass+transition^2/2-tolerance*transition^2/(join+tolerance);
        slope=1;
    end
    if nargout>1,weights=(residual./scale)*slope;end
end

function model=localPerformanceModel(cfg,hypotheses,previous,holds,lane,nominal,kernel)
    model=struct('cfg',cfg,'hypotheses',hypotheses,'previous',previous,'kernel',kernel,'nominal',nominal);
    model.lane=lane;
end

function model=localAddControlMap(model)
    % Shifted executable commands can be evaluated directly on the hold grid.
    holds=model.kernel.holds;count=sum(holds);nodes=numel(holds);
    map=zeros(count,nodes);offset=zeros(2,count);row=0;
    for i=1:nodes
        for j=1:holds(i)
            row=row+1;fraction=j/holds(i);map(row,i)=fraction;
            if i==1,offset(:,row)=(1-fraction)*model.previous;else,map(row,i-1)=1-fraction;end
        end
    end
    model.map=map;model.offset=offset;model.controlMap=kron(map,eye(2));
end

function [a,b]=localCondensedInputRows(previous,holds,cfg)
    n=numel(holds);a=zeros(0,2*n);b=zeros(0,1);rates=[cfg.outputFeedback.steeringRateMaximum;cfg.model.brakingRatioRateMaximum];
    for i=1:n
        for k=1:2
            if ~isfinite(rates(k)),continue;end
            row=zeros(1,2*n);row(2*i-2+k)=1;origin=0;
            if i>1,row(2*i-4+k)=-1;else,origin=previous(k);end
            a=[a;row;-row];b=[b;rates(k)*cfg.controller.sampleTime*holds(i)+origin;rates(k)*cfg.controller.sampleTime*holds(i)-origin];
        end
    end

end

function [a,b]=localGuideInputRows(model,offset,a,b)
    % Bounds on knot values already constrain their convex interpolation.
    % Add the fine rows changed by centering the interpolation on the guide.
    cfg=model.cfg;map=model.controlMap;bias=model.offset(:);previous=model.previous;
    lower=[-cfg.outputFeedback.steeringMaximum;max(-1,cfg.actuation.brakingRatioMinimum)];
    upper=[cfg.outputFeedback.steeringMaximum;min(1,cfg.actuation.brakingRatioMaximum)];
    up=find(offset(:)>0);
    down=find(offset(:)<0);
    a=[a;map(up,:);-map(down,:)];
    b=[b;upper(1+mod(up-1,2))-bias(up);bias(down)-lower(1+mod(down-1,2))];
    rates=[cfg.outputFeedback.steeringRateMaximum;cfg.model.brakingRatioRateMaximum];
    if any(isfinite(rates))
        delta=diff([zeros(2,1),offset],1,2);
        active=find(delta~=0 & isfinite(rates));channel=1+mod(active-1,2);
        changes=map-[zeros(2,size(map,2));map(1:end-2,:)];
        base=bias-[previous;bias(1:end-2)];
        span=cfg.controller.sampleTime*rates(channel);
        a=[a;changes(active,:);-changes(active,:)];
        b=[b;span-base(active);span+base(active)];
    end
end

function [kernel,hit] = localCompactKernel(cfg,holds,hasTarget,tangentSteps)
    persistent keys kernels lastUsed
    of=cfg.outputFeedback;h=cfg.controller.sampleTime;
    if nargin<4
        tangentSteps=min(of.validationSubsteps,max(2,ceil(h/(2*of.sensorPeriod))));
    end
    capacity=localFlowCapacity(cfg);K=of.validationSubsteps;
    % Only the held-flow equations, integration mesh and compiler options
    % enter this graph. A different cruise reference can use the same graph.
    key={cfg.vehicle,cfg.tire,cfg.model,cfg.roadLoad,h,of.sensorPeriod,K, ...
        tangentSteps,capacity,of.nlpJit,of.nlpCompiler,of.nlpCompilerOptimization};
    hit=true;
    if ~isempty(lastUsed) && isequaln(key,keys{lastUsed})
        kernel=kernels{lastUsed};kernel.holds=holds;kernel.hasTarget=hasTarget;return
    end
    for k=1:numel(keys)
        if isequaln(key,keys{k})
            lastUsed=k;kernel=kernels{k};kernel.holds=holds;kernel.hasTarget=hasTarget;return
        end
    end
    hit=false;
    import casadi.*
    M=K;dt=h/M;
    x=SX.sym('x',6);u=SX.sym('u',2);p=SX.sym('p',4);
    options=struct;
    if of.nlpJit
        directory=tempname;mkdir(directory);options=struct('jit',true,'compiler','shell', ...
            'jit_options',struct('flags',sprintf('-O%d -march=native -fno-math-errno -ffp-contract=off',of.nlpCompilerOptimization), ...
            'compiler',char(of.nlpCompiler),'directory',[directory,filesep]));
    end
    step=localIntegrationStep(x,u,p,dt,cfg,options);
    root=MX.sym('root',6);command=MX.sym('command',2);parameters=MX.sym('parameters',4);
    mappedStep=step.mapaccum(M);ends=mappedStep(root,repmat(command,1,M),repmat(parameters,1,M));
    points=ends;
    last=ends(:,end);stopped=(command(2)<=0)&(last(4)<.2*cfg.model.brakeHoldSpeed);
    finish=[last(1:3);if_else(stopped,zeros(3,1),last(4:6))];
    hold=Function('pcbf_hold',{root,command,parameters},{finish,points});
    % RK4 continuous extension supplies dense physical-domain samples and
    % their derivatives without an additional integration at every sample.
    % IPOPT uses this approximation to the trajectory Jacobian.
    % The nonlinear oracle and acceptance gate always use the flow above.
    M=tangentSteps;D=K/M;dt=h/M;
    [next,k1,k2,k3,k4]=localRk4(x,u,p,dt,cfg);
    sensitivity=SX.sym('sensitivity',6,8);
    updated=jacobian(next,x)*sensitivity+[SX.zeros(6,6),jacobian(next,u)];
    % Only the binding physical-domain sample needs a within-hold Jacobian.
    % Geometry and the terminal law use the post-reset boundary Jacobians.
    index=MX.sym('index');initialSensitivity=DM([eye(6),zeros(6,2)]);
    augmented=[x;sensitivity(:)];
    % The returned kernels compile their dependencies. These symbolic
    % intermediates have no independent runtime caller.
    if M==K && dt>of.sensorPeriod/2
        exact=step(root,command,parameters);seed=MX.sym('seed',6,8);
        change=jacobian(exact,root)*seed+[MX.zeros(6,6),jacobian(exact,command)];
        variation=Function('pcbf_variation',{[root;seed(:)],command,parameters},{[exact;change(:)]});
    else
        variation=Function('pcbf_variation',{augmented,u,p},{[next;updated(:)]});
    end
    initialVariation=[root;initialSensitivity(:)];
    variationMap=variation.mapaccum(M);
    varying=variationMap(initialVariation,repmat(command,1,M),repmat(parameters,1,M));
    history=densify([initialVariation,varying]);
    position=index*M/K;left=floor(position);
    base=history(:,left+1);
    sample=reshape(base(7:54),6,8);
    if D~=1
        % A fine-grid sample between coarse RK4 endpoints uses the continuous
        % extension of that single substep, evaluated at its own initial state.
        t=SX.sym('fraction');
        point=x+dt*((t-1.5*t^2+2/3*t^3)*k1+(t^2-2/3*t^3)*(k2+k3)+(-.5*t^2+2/3*t^3)*k4);
        tangent=jacobian(point,x)*sensitivity+[SX.zeros(6,6),jacobian(point,u)];
        interpolate=Function('pcbf_dense_tangent',{augmented,u,p,t},{tangent});
        fraction=position-left;
        sample=if_else(fraction>0,interpolate(base,command,parameters,fraction),sample,true);
    end
    E=reshape(varying(7:54,end),6,8);
    % At exact rest and neutral force, select the outgoing acceleration
    % branch. The reset value is unchanged; nonlinear replay accepts steps.
    starting=(command(2)==0)&(dot(root(4:6),root(4:6))==0);
    stopped=(command(2)<=0)&(varying(4,end)<.2*cfg.model.brakeHoldSpeed)&~starting;
    E=[E(1:3,:);if_else(stopped,MX.zeros(3,8),E(4:6,:))];
    derivative=Function('pcbf_sensitivity',{root,command,parameters,index},{E,sample},options);
    boundary=Function('pcbf_boundary_sensitivity',{root,command,parameters},{E},options);
    identity=Function('pcbf_identity',{x,u,p},{x,repmat(x,1,K)});
    switchFlow=Function.if_else('pcbf_active',hold,identity);
    root=MX.sym('root',6);input=MX.sym('input',2);scale=MX.sym('scale',4);active=MX.sym('active');
    [endpoint,dense]=switchFlow(active,root,input,scale);
    piece=Function('pcbf_piece',{root,input,scale,active},{endpoint,dense});mapped=piece.mapaccum(capacity);
    inputs=MX.sym('inputs',2,capacity);enabled=MX.sym('enabled',1,capacity);
    [ends,points]=mapped(root,inputs,repmat(scale,1,capacity),enabled);
    rollout=Function('pcbf_rollout',{root,inputs,scale,enabled},{points,ends},options);
    finish=hold(root,command,parameters);
    stateJacobian=Function('ego_initial_state_derivative',{root,command,parameters}, ...
        {densify(jacobian(finish,root))},options);
    % Each substep supplies its primal state and its derivative together.
    % The post-hold stop reset acts on the same rows in both outputs.
    tangentStep=localIntegrationStep(x,u,p,h/K,cfg,struct(),true);
    tangentMap=tangentStep.mapaccum(K);
    [samples,jacs]=tangentMap(root,repmat(command,1,K),repmat(parameters,1,K));
    J=jacs(:,1:6);
    for j=2:K,J=jacs(:,6*j-5:6*j)*J;end
    last=samples(:,end);stopped=(command(2)<=0)&(last(4)<.2*cfg.model.brakeHoldSpeed);
    endpoint=[last(1:3);if_else(stopped,MX.zeros(3,1),last(4:6))];
    J=[J(1:3,:);if_else(stopped,MX.zeros(3,6),J(4:6,:))];
    tangentHold=Function('pcbf_tangent_hold',{root,command,parameters},{endpoint,samples,densify(J)});
    idle=Function('pcbf_idle_tangent',{x,u,p},{x,repmat(x,1,K),SX.eye(6)});
    selectTangent=Function.if_else('pcbf_active_tangent',tangentHold,idle);
    [endpoint,samples,J]=selectTangent(active,root,command,parameters);
    piece=Function('pcbf_tangent_piece',{root,command,parameters,active},{endpoint,samples,J});
    mapped=piece.mapaccum(capacity);
    [ends,points,jacs]=mapped(root,inputs,repmat(parameters,1,capacity),enabled);
    tangentRollout=Function('pcbf_tangent_rollout',{root,inputs,parameters,enabled},{points,ends,jacs},options);
    neutralStep=localIntegrationStep(x,u,p,h/K,cfg,struct(),true,true);
    neutralMap=neutralStep.mapaccum(K);
    [samples,jacs]=neutralMap(root,DM.zeros(2,K),repmat(parameters,1,K));
    J=jacs(:,1:6);
    for j=2:K,J=jacs(:,6*j-5:6*j)*J;end
    last=samples(:,end);stopped=last(4)<.2*cfg.model.brakeHoldSpeed;
    endpoint=[last(1:3);if_else(stopped,MX.zeros(3,1),last(4:6))];
    J=[J(1:3,:);if_else(stopped,MX.zeros(3,6),J(4:6,:))];
    neutralHold=Function('pcbf_neutral_hold',{root,parameters},{endpoint,samples,densify(J)});
    neutralMap=neutralHold.mapaccum(capacity);
    [ends,points,jacs]=neutralMap(root,repmat(parameters,1,capacity));
    neutralRollout=Function('pcbf_neutral_rollout',{root,parameters},{ends,points,jacs},options);
    kernel=struct('stateJacobian',stateJacobian,'boundarySensitivity',boundary,'hold',hold,'refinedRollout',rollout,'sensitivity',derivative,'capacity',capacity, ...
        'neutralRollout',neutralRollout,'tangentRollout',tangentRollout, ...
        'mappedSensitivity',containers.Map('KeyType','double','ValueType','any'), ...
        'holds',holds,'validationSubsteps',K,'integrationSubsteps',K,'sensitivitySubsteps',M,'hasTarget',hasTarget);
    keys{end+1}=key;kernels{end+1}=kernel;lastUsed=numel(keys);
end

function [e,rollouts]=localCondensedOracle(u,model,derivatives,rollouts,checkBudget,performance,positiveOnly)
    if nargin<7,positiveOnly=false;end
    if nargin<6,performance=true;end
    if nargin<3,derivatives=true;end
    if nargin<5,checkBudget=[];end
    cfg=model.cfg;kernel=model.kernel;N=sum(kernel.holds);n=numel(kernel.holds);K=kernel.validationSubsteps;h=cfg.controller.sampleTime;
    % Propagate only the actuator directions exposed to the optimizer.
    nu=size(model.controlMap,2);
    controls=reshape(u,2,n);inputs=controls*model.map.'+model.offset;
    if nargin<4,rollouts=[];end
    if ~localCompactCacheMatches(rollouts,inputs,model.hypotheses,model.previous,kernel,cfg)
        rollouts=struct('hypotheses',model.hypotheses,'inputs',inputs,'previous',model.previous, ...
            'cfg',cfg,'holds',kernel.holds,'integrationSubsteps',kernel.integrationSubsteps, ...
            'trajectories',{cell(1,numel(model.hypotheses))});
    end
    shape=[cfg.vehicle.length/2;cfg.vehicle.width/2;cfg.vehicle.rectangleOffset];
    e=struct('stage',-Inf(N,1),'forward',-Inf(N,1),'terminal',zeros(numel(model.hypotheses),1), ...
        'cost',0,'derivatives',derivatives);
    labelRows=isfield(model,'labelBudgetRows');
    if labelRows
        e.labelLoss=zeros(numel(model.hypotheses),1);
        if derivatives,e.labelLossGradient=zeros(nu,numel(model.hypotheses));end
    end
    if derivatives
        e.stageGradient=zeros(nu,N);e.forwardGradient=zeros(nu,N);
        e.terminalGradient=zeros(nu,numel(model.hypotheses));
    end
    if performance
        free=model.hypotheses(model.nominal);free.target=[];free.cover=[];
        targetFree=localCompactSeed(free,model.previous,ones(1,N),model.lane,cfg);
        error=inputs-targetFree;weights=[1/cfg.outputFeedback.steeringMaximum^2;1];
        e.cost=h/2*sum(weights.*error.^2,'all');
        if derivatives
            e.costGradient=reshape(h*(weights.*error)*model.map,[],1);
            e.costHessian=h*kron(model.map.'*model.map,diag(weights));
        end
    end
    for s=1:numel(model.hypotheses)
        if ~isempty(checkBudget),checkBudget();end
        item=model.hypotheses(s);
        if ~isempty(rollouts.trajectories{s}) && isfield(rollouts.trajectories{s},'oracle')
            flow=rollouts.trajectories{s}.oracle;item.egoTube=rollouts.trajectories{s}.egoTube;
            dense=flow.dense;
            ends=flow.ends;
            allInputs=flow.allInputs;
            total=flow.total;
            q=flow.q;boxes=flow.boxes;activeStages=flow.activeStages;
            localStage=flow.localStage;
            nodeIndices=flow.nodeIndices;swept=flow.swept;
            forward=flow.forward;
            fi=flow.fi;
            domainState=flow.domainState;
            domainInput=flow.domainInput;terminal=flow.terminal;g=flow.terminalGradient;
        else
            matrices=[];
            if ~isempty(rollouts.trajectories{s}) && isfield(rollouts.trajectories{s},'ends')
                dense=rollouts.trajectories{s}.dense;ends=rollouts.trajectories{s}.ends;
            else
                if ~isempty(item.target) && ~isempty(item.egoTube) && any(item.egoTube.generator(4:6,:),'all') && ...
                        ~(all(item.ego(4:6)==0) && all(inputs(2,:)<=0))
                    [dense,ends,matrices]=localCompactHeldFlow(kernel,item.ego,inputs,item.parameters,checkBudget);
                else
                    [dense,ends]=localCompactHeldFlow(kernel,item.ego,inputs,item.parameters,checkBudget);
                end
                dense=[item.ego,dense];
            end
            [item,matrices]=localEgoForecast(item,[item.ego,ends],inputs,kernel,matrices);
            remaining=[];
            if ~isempty(item.cover)
                [drivingGap,drivingBoxes,remaining]=localCompactOccupied(item,[item.ego,ends],(0:N)*h,shape,cfg);
                activeAtHandoff=remaining;
            end
            [backupDense,backupEnds,backupInputs]=localCompactCruiseRollout(kernel,ends(:,end),item,N*h,cfg,checkBudget,remaining);
            rollouts.trajectories{s}=struct('stateJacobians',matrices,'dense',dense,'states',ends(:,cumsum(kernel.holds)), ...
                    'collisionStates',[item.ego,ends], ...
                    'backup',struct('dense',backupDense,'states',backupEnds,'inputs',backupInputs));
            item=localEgoForecast(item,[ends(:,end),backupEnds],backupInputs,kernel);
            rollouts.trajectories{s}.egoTube=item.egoTube;
            ends=[ends,backupEnds];dense=[dense,backupDense(:,2:end)];
            allInputs=[inputs,backupInputs];total=size(allInputs,2);times=(0:total)*h;
            nodes=[item.ego,ends];q=[];boxes=[];gap=[];localStage=-ones(1,total);nodeIndices=1:total;
            activeStages=false(1,total);swept=zeros(8,0);
            if ~isempty(item.target)
                q=localTargetGridNodes(item,1:total+1,h);
                boxes=q;
                if isempty(item.cover)
                    boxes(8:9,1)=item.rootHalfSize;
                    gap=localCompactNodeGap(item,nodes,boxes,1:size(nodes,2),shape);
                else
                    gap=drivingGap;boxes=drivingBoxes;
                    if total>N
                        tailNodes=N+2:total+1;
                        [tailGap,tailBoxes,remaining]=localCompactOccupied(item,nodes(:,tailNodes),times(tailNodes),shape,cfg,remaining);
                        gap=[gap,tailGap];boxes=[boxes,tailBoxes];
                    end
                end
                [localStage,side,swept]=localSweptStages(item,nodes,boxes,1:total+1,gap,shape,cfg,allInputs);
                activeStages=isfinite(localStage);
                localStage(~activeStages)=-1;
                nodeIndices=(0:total-1)+max(1,side);
            end
            [forward,~,fi,domainState,domainInput]=localCompactModelDomain(dense,allInputs,cfg,K);
            target=[];if ~isempty(q),target=q(:,end);end
            [terminal,witness,g,steps]=localCompactMovingValue(ends(:,end),target,item,total*h,cfg,remaining,kernel,true);
            rollouts.trajectories{s}.backup.core=struct('value',terminal,'normal',witness,'exitSteps',steps);
            rollouts.trajectories{s}.oracle=struct('egoTube',item.egoTube,'dense',dense,'ends',ends,'allInputs',allInputs,'total',total, ...
                'q',q,'boxes',boxes,'terminal',terminal,'terminalGradient',g,'activeStages',activeStages,'localStage',localStage,'nodeIndices',nodeIndices,'swept',swept, ...
                'forward',forward,'fi',fi,'domainState',domainState, ...
                'domainInput',domainInput);
            if ~isempty(q)
                rollouts.trajectories{s}.targets=q(:,1:N+1);
                rollouts.trajectories{s}.separation=gap(1:N+1);
                rollouts.trajectories{s}.stageLoss=localStage(1:N);
                if ~isempty(item.cover)
                    rollouts.trajectories{s}.remaining=activeAtHandoff;
                end
            end
        end
        slew=-Inf;channel=1;
        if total>N
            trim=allInputs(:,end);
            rates=[cfg.outputFeedback.steeringRateMaximum;cfg.model.brakingRatioRateMaximum];
            [slew,channel]=max(abs(inputs(:,end)-trim)-h*rates);
        end
        if labelRows && model.labelBudgetRows(s)
            positiveStages=find(localStage(1:N)>0);
            e.labelLoss(s)=sum(localStage(positiveStages));
        end
        if ~derivatives
            e.stage=max(e.stage,localStage(1:N).');e.forward=max(e.forward,forward(1:N).');
            e.terminal(s)=max([terminal,slew,localStage(N+1:end),forward(N+1:end)]);
            continue;
        end
        nodes=[item.ego,ends];roots=nodes(:,1:end-1);derivativeModel=model;
        derivativeModel.controlMap=[model.controlMap;zeros(2*(total-N),nu)];
        % Geometry uses boundary sensitivities. Only the active physical
        % domain sample inside each hold needs a dense-sample sensitivity.
        stageNeeded=false(1,total);domainNeeded=false(1,total);
        stageNeeded(1:N)=activeStages(1:N);domainNeeded(1:N)=true;
        if positiveOnly
            % Satisfied rows have exactly zero weight in the scalar merit.
            stageNeeded(1:N)=stageNeeded(1:N) & localStage(1:N)>0;
            domainNeeded(1:N)=forward(1:N)>0;
        end
        if total>N
            [~,backupStage]=max(localStage(N+1:end));
            [~,backupDomain]=max(forward(N+1:end));
            stageNeeded(N+backupStage)=activeStages(N+backupStage);domainNeeded(N+backupDomain)=true;
        end
        if ~isempty(checkBudget),checkBudget();end
        [SF,SE]=localCondensedSensitivities(roots,allInputs,item.parameters,fi,domainNeeded,derivativeModel);
        if ~isempty(checkBudget),checkBudget();end
        gradient=zeros(3,total);
        if any(stageNeeded)
            selected=nodeIndices(stageNeeded);
            [~,gradient(:,stageNeeded)]=localCompactNodeGap(item,nodes(:,selected),boxes(:,selected),selected,shape);
        end
        stageGradient=zeros(nu,total);
        for i=find(stageNeeded)
            S=SE(:,:,nodeIndices(i));
            stageGradient(:,i)=-(gradient(:,i).'*S(1:3,:)).';
        end
        for j=1:size(swept,2)
            k=swept(1,j);
            if stageNeeded(k),stageGradient(:,k)=localSweepGradient(swept,j,nodes,SE,item,(k-1)*h);end
        end
        if labelRows && model.labelBudgetRows(s)
            e.labelLossGradient(:,s)=sum(stageGradient(:,positiveStages),2);
        end
        updateStage=localStage(1:N).'>e.stage;
        e.stage(updateStage)=localStage(updateStage);
        e.stageGradient(:,updateStage)=stageGradient(:,updateStage);
        updateDomain=forward(1:N).'>e.forward;
        e.forward(updateDomain)=forward(updateDomain);
        for i=find(updateDomain.' & domainNeeded(1:N))
            e.forwardGradient(:,i)=(domainState(:,i).'*SF(:,:,i)+domainInput(:,i).'*derivativeModel.controlMap(2*i-1:2*i,:)).';
        end
        e.terminal(s)=terminal;e.terminalGradient(:,s)=(g*SE(:,:,end)).';
        if total>N
            [backupValue,index]=max(localStage(N+1:end));
            if backupValue>e.terminal(s),e.terminal(s)=backupValue;e.terminalGradient(:,s)=stageGradient(:,N+index);end
            [backupForward,index]=max(forward(N+1:end));
            if backupForward>e.terminal(s)
                j=N+index;e.terminal(s)=backupForward;
                e.terminalGradient(:,s)=(domainState(:,j).'*SF(:,:,j)+domainInput(:,j).'*derivativeModel.controlMap(2*j-1:2*j,:)).';
            end
        end
        if slew>e.terminal(s)
            e.terminal(s)=slew;
            e.terminalGradient(:,s)=sign(inputs(channel,end)-trim(channel))*model.controlMap(2*N-2+channel,:).';
        end
    end
end

function e=localTerminalMeritDerivatives(e,flow,model)
    % A single terminal residual owns the entire merit gradient.
    % Pull its covector backwards instead of propagating a dense
    % matrix of derivatives for every control knot and every hold.
    roots=[model.hypotheses(1).ego,flow.ends(:,1:end-1)];
    J=full(model.kernel.boundarySensitivity(roots,flow.allInputs,repmat(model.hypotheses(1).parameters,1,flow.total)));
    row=flow.terminalGradient;
    commandGradient=zeros(2,numel(e.stage));
    for k=flow.total:-1:1
        columns=8*k-7:8*k;
        if k<=size(commandGradient,2),commandGradient(:,k)=(row*J(:,columns(7:8))).';end
        row=row*J(:,columns(1:6));
    end
    e.stageGradient=zeros(size(model.controlMap,2),numel(e.stage));e.forwardGradient=zeros(size(e.stageGradient));
    e.terminalGradient=model.controlMap.'*commandGradient(:);
    e.derivatives=true;
end

function e=localClearanceMeritDerivatives(e,flow,model)
    % The full rollout identifies which node determines each stage deficit.
    % Only positive deficits contribute to the zero-deficit search gradient.
    width=size(model.controlMap,2);
    e.stageGradient=zeros(width,numel(e.stage));
    e.forwardGradient=zeros(width,numel(e.forward));
    e.terminalGradient=zeros(width,1);
    e.derivatives=true;
    stages=find(e.stage>0);
    nodes=flow.nodeIndices(stages);
    % Node 1 is fixed. Propagate through the hold ending at the last
    % contributing node; later controls cannot affect its clearance.
    lastHold=max([1;nodes(:);flow.swept(1,:).'+1])-1;
    if lastHold==0,return;end
    item=model.hypotheses(1);item.egoTube=flow.egoTube;
    states=[item.ego,flow.ends(:,1:lastHold)];
    model.controlMap=model.controlMap(1:2*lastHold,:);
    [~,sensitivity]=localCondensedSensitivities(states(:,1:lastHold),flow.allInputs(:,1:lastHold), ...
        item.parameters,flow.fi(1:lastHold),false(1,lastHold),model);
    vehicle=model.cfg.vehicle;
    shape=[vehicle.length/2;vehicle.width/2;vehicle.rectangleOffset];
    [~,gradients]=localCompactNodeGap(item,states(:,nodes),flow.boxes(:,nodes),nodes,shape);
    for j=1:numel(stages)
        e.stageGradient(:,stages(j))=-(gradients(:,j).'*sensitivity(1:3,:,nodes(j))).';
    end
    for j=1:size(flow.swept,2)
        k=flow.swept(1,j);
        e.stageGradient(:,k)=localSweepGradient(flow.swept,j,states,sensitivity,item,(k-1)*model.cfg.controller.sampleTime);
    end
end

function [selected,ends]=localCondensedSensitivities(roots,inputs,parameters,index,required,model)
    N=size(inputs,2);nu=size(model.controlMap,2);
    if any(required)
        maps=model.kernel.mappedSensitivity;
        if isKey(maps,N)
            mapped=maps(N);
        else
            mapped=model.kernel.sensitivity.map(N);
            % Horizons can vary with the terminal continuation. Bound the cache
            % per compiled model while reusing maps across hypotheses and iterates.
            if maps.Count>=16,remove(maps,keys(maps));end
            maps(N)=mapped;
        end
        [allEnd,allSelected]=mapped(roots,inputs,repmat(parameters,1,N),index);
        allEnd=full(allEnd);allSelected=full(allSelected);
    else
        allEnd=full(model.kernel.boundarySensitivity(roots,inputs,repmat(parameters,1,N)));
        allSelected=allEnd; % No within-hold rows are consumed.
    end
    native=[];
    if model.cfg.outputFeedback.nlpJit,native=localCompactSensitivityKernel();end
    if ~isempty(native)
        [points,endpoints]=native(allEnd,allSelected,model.controlMap,index,required,model.kernel.validationSubsteps);
        selected=reshape(points,6,nu,N);
        ends=reshape(endpoints,6,nu,N+1);
        return
    end
    selected=zeros(6,nu,N);ends=zeros(6,nu,N+1);
    for i=1:N
        columns=8*(i-1)+(1:8);
        E=allEnd(:,columns);U=model.controlMap(2*i-1:2*i,:);
        before=ends(:,:,i);
        ends(:,:,i+1)=E(:,1:6)*before+E(:,7:8)*U;
        if required(i)
            D=allSelected(:,columns);
            if index(i)==0
                selected(:,:,i)=before;
            elseif index(i)==model.kernel.validationSubsteps && isequal(D,E)
                selected(:,:,i)=ends(:,:,i+1);
            else
                selected(:,:,i)=D(:,1:6)*before+D(:,7:8)*U;
            end
        end
    end
end

function kernel=localCompactSensitivityKernel()
    % Optional native copy of the numerical chain rule. A deterministic
    % probe covers a pre-reset sample and causal control columns.
    persistent handle checked
    if isempty(checked)
        checked=true;handle=[];
        folder=fullfile(fileparts(fileparts(fileparts(mfilename('fullpath')))),'solver','controller');
        if isfile(fullfile(folder,['domainSensitivityKernelMex.',mexext]))
            previous=addpath(folder);cleanup=onCleanup(@()path(previous));candidate=@domainSensitivityKernelMex;
            E=[eye(6),ones(6,2)/8];E=[E,E];E(4:6,9:16)=0;
            D=repmat([eye(6),ones(6,2)/8],1,2);
            U=[eye(2),zeros(2);eye(2)/2,eye(2)/2];
            index=[0,64];required=true(1,2);
            [points,ends]=nonlinearBicycleModel.condenseSensitivities(E,D,U,index,required,64);
            same=false;
            try
                [a,b]=candidate(E,D,U,index,required,64);same=isequal(a,points)&&isequal(b,ends);
            catch
                % Missing or stale native interfaces use the MATLAB path.
            end
            if same,handle=candidate;
            else
                warning('collisionAvoidanceController:staleSensitivityKernel', ...
                    'The compiled sensitivity kernel differs from its source probe. Rebuild it with buildControllerKernels.');
            end
        end
    end
    kernel=handle;
end

function data=localSweepBounds(item,cfg)
    % A bound for every material point, in m/s^2, on one held interval.
    h=cfg.controller.sampleTime;car=cfg.vehicle;
    axle=cfg.tire.frictionCoefficient(:).*item.parameters(3:4).* ...
        (car.m*car.gravity/car.wheelbase).*[car.lr;car.lf];
    data=struct('h',h,'grip',sum(axle)/car.m,'torque',[car.lf,car.lr]*axle/car.Iz, ...
        'radius',norm([car.length;car.width]/2)+norm(car.rectangleOffset), ...
        'low',cfg.model.kinematicSpeedRange(2),'lag',cfg.model.kinematicLagSeconds, ...
        'kinYaw',cfg.model.kinematicSpeedRange(2)*tan(cfg.outputFeedback.steeringMaximum)/car.wheelbase, ...
        'lr',car.lr,'drag',.5*cfg.roadLoad.airDensity*cfg.roadLoad.dragCoefficient*cfg.roadLoad.frontalArea/car.m, ...
        'rolling',car.gravity*[cfg.roadLoad.rollingCoefficient,cfg.roadLoad.rollingSpeedCoefficient,cfg.roadLoad.rollingQuarticCoefficient], ...
        'speedLimit',Inf,'yawLimit',Inf);
    domain=cfg.target.observerDomain;
    if isfield(domain,'speedMaximum'),data.speedLimit=domain.speedMaximum;end
    if isfield(domain,'yawRateMaximum'),data.yawLimit=domain.yawRateMaximum;end
    if isempty(item.target),return;end
    q=item.target;
    speed=q(4);
    if ~isempty(item.cover),speed=item.cover.initialSpeedMaximum;end
    if speed==0,return;end
    A=abs(q(5));k=abs(sin(q(6))/q(7));
    if ~isempty(item.motionLimits)
        A=max(abs(item.motionLimits(:,1)));k=max(abs(sin(item.motionLimits(:,2))))/q(7);
    end
    data.A=A;data.curvature=k;data.speed=speed;data.targetRadius=norm(q(8:9))+norm(q(10:11));
end

function pad=localChordPad(states,times,d)
    vx=states(4,:);vy=abs(states(5,:));h=d.h;
    yaw=max(abs(states(6,:)),d.kinYaw)+h*d.torque;
    speed=hypot(vx,vy)+h*(d.grip+d.lr*d.kinYaw/d.lag+d.low*yaw);
    load=d.drag*speed.^2+d.rolling(1)+d.rolling(2)*speed+d.rolling(3)*speed.^4;
    acceleration=d.grip+load;
    lat=max(vy,d.lr*d.kinYaw)+h*(d.grip+speed.*yaw);
    blend=vx-h*(acceleration+lat.*yaw)<=d.low;
    torque=repmat(d.torque,size(vx));
    torque(blend)=max(d.torque,(d.kinYaw+yaw(blend))/d.lag);
    acceleration(blend)=hypot(acceleration(blend),(d.lr*d.kinYaw+lat(blend))/d.lag+d.low*yaw(blend));
    target=0;
    if isfield(d,'A')
        speed=min(d.speedLimit,d.speed+d.A*(times+h));omega=min(speed*d.curvature,d.yawLimit);
        target=hypot(d.A,speed.*omega)+d.targetRadius*(d.curvature*d.A+omega.^2);
    end
    pad=(acceleration+d.radius*(torque+yaw.^2)+target)*(h^2/8);
end

function [stages,side,detail]=localSweptStages(item,x,boxes,nodes,gap,shape,cfg,inputs,certifiedZero)
    margin=cfg.outputFeedback.clearanceMeters;
    [stages,side]=max(margin-[gap(1:end-1);gap(2:end)],[],1);
    % Extend the same signed swept constraint through contact. Switching
    % from an endpoint distance to the hull only on the positive side
    % otherwise gives the feasibility objective a jump at zero clearance.
    detail=zeros(8,0);
    check=find(isfinite(gap(1:end-1)) & isfinite(gap(2:end)));
    if nargin>=9,check=check(~certifiedZero(check));end
    if isempty(check),return;end
    time=(nodes(check)-1)*cfg.controller.sampleTime;
    pad=localChordPad(x(:,check),time,item.sweepBounds);
    a=check;b=check+1;
    % A forward, straight roll against an absorbed target sweeps precisely
    % the segment between the two configurations, regardless of acceleration.
    % At rest, any steering angle with nonpositive drive preserves that pose.
    straight=~isfield(item.sweepBounds,'A') & x(4,a)>=0 & x(5,a)==0 & x(6,a)==0 & ...
        (inputs(1,a)==0 | (x(4,a)==0 & inputs(2,a)<=0));
    pad(straight)=0;
    unpadded=boxes;
    boxes=localEgoPaddedBoxes(boxes,nodes,item.egoTube);
    % A center-direction separating normal is an inexpensive sufficient
    % certificate. Its failure triggers the continuous-direction hull dual.
    egoAxis=[cos(x(3,:));sin(x(3,:))];targetAxis=[cos(boxes(3,:));sin(boxes(3,:))];
    egoSide=[-egoAxis(2,:);egoAxis(1,:)];targetSide=[-targetAxis(2,:);targetAxis(1,:)];
    rel=x(1:2,:)+egoAxis*shape(3)+egoSide*shape(4)-boxes(1:2,:) ...
        -targetAxis.*boxes(10,:)-targetSide.*boxes(11,:);
    center=rel(:,a)+rel(:,b);axis=center./max(vecnorm(center),realmin);
    refine=nargout==1;
    bound=intervalGap(a,b,axis,pad);
    near=find(bound<margin);
    % A single endpoint face often separates both configurations. Every
    % unresolved interval still goes to the full convex hull distance dual.
    faces={egoAxis,egoSide,targetAxis,targetSide};
    for f=1:4
        if isempty(near),break;end
        n=faces{f}(:,a(near));sgn=sign(sum(n.*center(:,near),1));n=n.*sgn;
        bound=intervalGap(a(near),b(near),n,pad(near));
        near=near(bound<margin);
    end
    obs=item.observedFootprint;
    orbitBest=-inf(size(check));orbitAt=zeros(size(check));orbitFace=zeros(size(check));
    if ~isempty(near) && isfield(item,'arcPlanes') && ~isempty(item.arcPlanes)
        eligible=near(nodes(b(near))<=size(item.arcPlanes.x,2));
        if ~isempty(eligible)
            % One common normal must separate both ends. Reuse each endpoint
            % projection across adjacent holds before calling the hull dual.
            [used,~,location]=unique([a(eligible),b(eligible)]);
            [projection,orbitNormals]=localOrbitGaps(item,x(:,used),nodes(used),shape);
            pairs=reshape(location,[],2);
            first=projection(:,pairs(:,1));last=projection(:,pairs(:,2));
            [values,faces]=max(min(first,last),[],1);
            at=sub2ind(size(first),faces,1:numel(faces));
            orbitBest(eligible)=values;orbitFace(eligible)=faces;
            orbitAt(eligible)=1+(last(at)<first(at));
            near=near(orbitBest(near)<margin+pad(near));
        end
    end
    % The two sector normals at the end of a hold also bound both of its
    % endpoints. Project all such holds in one pass before invoking Qhull.
    sectorGap=-inf(size(check));sectorLeft=zeros(3,numel(check));sectorRight=sectorLeft;
    if ~isempty(near) && isfield(item,'arcPlanes') && ~isempty(item.arcPlanes)
        eligible=near(nodes(b(near))<=size(item.arcPlanes.x,2));
        if ~isempty(eligible)
            ends=[a(eligible);b(eligible)];ends=ends(:).';
            planeNodes=repelem(nodes(b(eligible)),2);
            for face=1:2
                [value,gradient]=localArcPlaneGap(item,x(:,ends),nodes(ends),planeNodes,face,shape);
                [lower,at]=min(reshape(value,2,[]),[],1);
                wins=find(lower>sectorGap(eligible));
                if isempty(wins),continue;end
                use=eligible(wins);
                sectorGap(use)=lower(wins);
                sectorLeft(:,use)=gradient(:,2*wins-1).*(at(wins)==1);
                sectorRight(:,use)=gradient(:,2*wins).*(at(wins)==2);
            end
        end
        near=near(sectorGap(near)<margin+pad(near));
    end
    if isempty(near),return;end
    [swept,left,right]=predictiveSafetyGeometry.sweptRectangleBatch(x,boxes,shape,a(near));
    starts=a(near);ends=b(near);
    if nargout==1
        % The sum of the endpoint translation derivatives is the hull dual
        % normal. Evaluate that same witness at both endpoints before any
        % alternative enclosure replaces the dual or its derivatives.
        witness=left(1:2,:)+right(1:2,:);
        lengths=vecnorm(witness);usable=isfinite(lengths) & lengths>0;
        refined=-inf(size(near));
        n=witness(:,usable)./lengths(usable);
        refined(usable)=predictiveSafetyGeometry.projectedHoldLowerBound( ...
            endpointGap(starts(usable),n),endpointGap(ends(usable),n),pad(near(usable)));
    end
    if ~isempty(item.cover) && item.cover.recheckNormals
        pairs=reshape([starts;ends],1,[]);
        [~,fresh]=predictiveSafetyGeometry.rectangleClearance(x(:,pairs),item.cover.freshBoxes(:,nodes(pairs)),shape);
        sources={item.cover.normals(:,nodes(pairs)),fresh(1:2,:)};
        for source=1:numel(sources)
            directions=sources{source};
            for endpoint=1:2
                normals=directions(:,endpoint:2:end);usable=find(any(normals,1));
                if isempty(usable),continue;end
                selected=reshape([starts(usable);ends(usable)],1,[]);
                idx=nodes(selected);
                [gaps,derivative]=predictiveSafetyGeometry.jointWitnessGap(x(:,selected),unpadded(:,selected), ...
                    item.cover.freshBoxes(:,idx),shape,repelem(normals(:,usable),1,2),item.egoTube,idx);
                [value,at]=min(reshape(gaps,2,[]),[],1);
                wins=find(value>swept(usable));
                if isempty(wins),continue;end
                j=usable(wins);swept(j)=value(wins);
                left(:,j)=derivative(:,2*wins-1).*(at(wins)==1);
                right(:,j)=derivative(:,2*wins).*(at(wins)==2);
            end
        end
    end
    use=find(orbitBest(near)>swept);
    if ~isempty(use)
        j=near(use);at=orbitAt(j);
        n=orbitNormals(orbitFace(j),:).';
        gradient=localPlaneGradient(x(:,a(j)+at-1),n,shape);
        swept(use)=orbitBest(j);left(:,use)=gradient.*(at==1);right(:,use)=gradient.*(at==2);
    end
    use=find(sectorGap(near)>swept);
    if ~isempty(use)
        j=near(use);swept(use)=sectorGap(j);left(:,use)=sectorLeft(:,j);right(:,use)=sectorRight(:,j);
    end
    if ~isempty(obs)
        first=nodes(starts);last=nodes(ends);
        if size(obs.boxes,2)==1,first=ones(size(starts));last=first;end
        use=find(last<=numel(obs.radius));
        use=use(isfinite(obs.radius(first(use))) & isfinite(obs.radius(last(use))) & ...
            (obs.relevant(first(use)) | obs.relevant(last(use))));
        if ~isempty(use)
            pairs=reshape([starts(use);ends(use)],1,[]);
            sample=reshape([first(use);last(use)],1,[]);
            measuredBoxes=localEgoPaddedBoxes(obs.boxes(:,sample),nodes(pairs),item.egoTube);
            [distance,g0,g1]=predictiveSafetyGeometry.sweptRectangleBatch(x(:,pairs),measuredBoxes,shape,1:2:numel(pairs));
            distance=distance-max(obs.radius(first(use)),obs.radius(last(use)));
            wins=find(distance>swept(use));
            if ~isempty(wins)
                j=use(wins);swept(j)=distance(wins);left(:,j)=g0(:,wins);right(:,j)=g1(:,wins);
            end
        end
    end
    loss=margin+pad(near)-swept;
    if nargout==1,loss=min(loss,margin-refined);end
    wins=find(loss>max(0,stages(starts)));
    if ~isempty(wins)
        k=starts(wins);stages(k)=loss(wins);side(k)=0;
        detail=[k;left(:,wins);right(:,wins);~straight(near(wins))];
    end
    function lower=intervalGap(first,last,n,reserve)
        firstGap=endpointGap(first,n);
        lastGap=endpointGap(last,n);
        if refine
            lower=predictiveSafetyGeometry.projectedHoldLowerBound(firstGap,lastGap,reserve);
        else
            lower=min(firstGap,lastGap)-reserve;
        end
    end
    function g=endpointGap(i,n)
        g=sum(n.*rel(:,i),1)-shape(1)*abs(sum(n.*egoAxis(:,i),1)) ...
            -shape(2)*abs(sum(n.*egoSide(:,i),1))-boxes(8,i).*abs(sum(n.*targetAxis(:,i),1)) ...
            -boxes(9,i).*abs(sum(n.*targetSide(:,i),1));
    end
end

function [stage,label]=localDensityRows(rollouts,model,peak)
    % Keep signed interior slack for the feasibility search. Positive rows
    % use the mean of the pointwise common deficit on the original hold.
    N=numel(peak);count=numel(model.hypotheses);rows=zeros(N,8,count);
    label=zeros(count,1);stage=peak;
    if ~any(peak>0),return;end
    cfg=model.cfg;shape=[cfg.vehicle.length/2;cfg.vehicle.width/2;cfg.vehicle.rectangleOffset];
    for index=1:count
        trace=rollouts.trajectories{index};local=trace.oracle.localStage(1:N);
        if ~any(local>0),continue;end
        member=model.hypotheses(index);member.egoTube=trace.egoTube;
        boxes=trace.oracle.boxes(:,1:N+1);
        cap=localSweptStages(member,trace.collisionStates,boxes,1:N+1,trace.separation, ...
            shape,cfg,trace.oracle.allInputs(:,1:N),local<=0);
        rows(:,:,index)=localHoldDensity(member,trace.collisionStates,boxes,shape,cfg,max(0,cap));
        if nargout>1,label(index)=sum(predictiveSafetyGeometry.commonDensity(rows(:,:,index)));end
    end
    meanDensity=predictiveSafetyGeometry.commonDensity(rows);
    stage(peak>0)=meanDensity(peak>0);
end

function density=localHoldDensity(item,x,boxes,shape,cfg,peak)
    % A common translation of both endpoints of the swept hull gives its
    % normal. The other two witnesses are endpoint rectangle dual normals.
    peak=peak(:);density=[peak,zeros(numel(peak),2),peak,zeros(numel(peak),4)];
    use=find(peak>0).';
    if isempty(use),return;end
    boxes=localEgoPaddedBoxes(boxes,1:size(x,2),item.egoTube);
    [~,left,right]=predictiveSafetyGeometry.sweptRectangleBatch(x,boxes,shape,use);
    nodes=unique([use,use+1]);
    [~,nodeGradient]=predictiveSafetyGeometry.rectangleClearance(x(:,nodes),boxes(:,nodes),shape);
    endpoint=zeros(2,size(x,2));endpoint(:,nodes)=nodeGradient(1:2,:);
    normals=cat(3,left(1:2,:)+right(1:2,:),endpoint(:,use),endpoint(:,use+1));
    % Even straight acceleration needs a temporal interpolation remainder.
    bend=4*localChordPad(x(:,use),(use-1)*cfg.controller.sampleTime,item.sweepBounds);
    e=predictiveSafetyGeometry.direction(x(3,:));ep=[-e(2,:);e(1,:)];
    t=predictiveSafetyGeometry.direction(boxes(3,:));tp=[-t(2,:);t(1,:)];
    centers=x(1:2,:)+e*shape(3)+ep*shape(4)-boxes(1:2,:)-t.*boxes(10,:)-tp.*boxes(11,:);
    % Only positive-cap holds need the additional support. The rectangle
    % dual points toward ego, so the target lower support uses its negative.
    direct=[];
    if ~isempty(item.cover) && isfield(item,'terminalForecast') && ...
            isfield(item.terminalForecast,'motion') && isfield(item.terminalForecast.motion,'moments')
        tail=item.terminalForecast;
        dirs=reshape(normals,2,[]);dirs=dirs./max(realmin,vecnorm(dirs));
        k=repmat([use;use+1],1,3);k=k(:).';
        time=tail.age+(k-1)*cfg.controller.sampleTime;
        n=repelem(dirs,1,2);
        target=predictiveSafetyGeometry.momentFootprintLower(tail.root,tail.bounds,tail.motion,time, ...
            -complex(n(1,:),n(2,:)));
        ego=x(1:2,k)+e(:,k)*shape(3)+ep(:,k)*shape(4);
        gap=target+sum(n.*ego,1)-shape(1)*abs(sum(n.*e(:,k),1))-shape(2)*abs(sum(n.*ep(:,k),1)) ...
            -localEgoProjectionRadius(item.egoTube,k,n);
        direct=reshape(gap,2,[],3);
    end
    for witness=1:3
        n=normals(:,:,witness);lengths=vecnorm(n);
        n=n./max(lengths,realmin);
        support=zeros(2,numel(use));
        for side=1:2
            k=use+side-1;
            support(side,:)=sum(n.*centers(:,k),1)-abs(sum(n.*e(:,k),1))*shape(1) ...
                -abs(sum(n.*ep(:,k),1))*shape(2)-abs(sum(n.*t(:,k),1)).*boxes(8,k) ...
                -abs(sum(n.*tp(:,k),1)).*boxes(9,k);
        end
        if ~isempty(direct),support=max(support,direct(:,:,witness));end
        guard=256*eps*(1+vecnorm(x(1:2,use))+vecnorm(boxes(1:2,use))+abs(bend)+sum(abs(support),1));
        affine=[cfg.outputFeedback.clearanceMeters-support(1,:)+guard;support(1,:)-support(2,:)+bend].';
        valid=isfinite(lengths) & lengths>0 & all(isfinite(affine),2).';
        if witness==1
            hullValid=valid;
            density(use(valid),1:3)=[affine(valid,:),-bend(valid).'];
        else
            % Zero corrections retain the hull for unavailable witnesses.
            valid=valid & hullValid;
            cols=2*witness+(1:2);
            correction=affine(valid,:)-density(use(valid),1:2);
            % An affine correction that is nonnegative at both ends never
            % improves the hull. Discard roundoff-sized gains as well.
            improves=all(isfinite(correction),2) & min(correction(:,1),sum(correction,2)) < -guard(valid).';
            indices=use(valid);
            density(indices(improves),cols)=correction(improves,:);
        end
    end
end

function gradient=localSweepGradient(data,j,states,SE,member,start)
    k=data(1,j);ds=states(:,k);extra=zeros(3,1);
    if data(8,j)
        for c=1:3
            dv=zeros(6,1);dv(c+3)=1e-5*max(1,abs(ds(c+3)));
            extra(c)=(localChordPad(ds+dv,start,member.sweepBounds)-localChordPad(ds-dv,start,member.sweepBounds))/(2*dv(c+3));
        end
    end
    gradient=SE(:,:,k).'*[-data(2:4,j);extra]-SE(1:3,:,k+1).'*data(5:7,j);
end

function [item,matrices,bodyRadii]=localEgoForecast(item,states,inputs,kernel,matrices)
% First variation of the held nonlinear flow with respect to its initial
% state. The same generator columns evolve through the complete trial.
    if nargin<5,matrices=[];end
    bodyRadii=[];
    if isempty(item.target) || isempty(item.egoTube) || isempty(inputs),return;end
    tube=item.egoTube;G=tube.generator;
    count=size(inputs,2);
    % World translation and yaw do not drive the body dynamics. Once no
    % body-velocity generator remains, differentiate the SE(2) action
    % directly: a yaw perturbation rotates the displacement from that root.
    integrated=count;
    if ~any(G(4:6,:),'all')
        integrated=0;
    else
        stop=find(inputs(2,:)<=0 & all(states(4:6,2:end)==0,1),1);
        if ~isempty(stop),integrated=stop;end
    end
    generators=zeros(6,size(G,2),count);
    if integrated>0
        firstMissing=size(matrices,2)/6+1;
        if firstMissing<=integrated
            missing=firstMissing:integrated;
            rest=full(kernel.stateJacobian(states(:,missing),inputs(:,missing),repmat(item.parameters,1,numel(missing))));
            matrices=[matrices,rest];
        end
        for k=1:integrated
            G=matrices(:,6*k-5:6*k)*G;
            generators(:,:,k)=G;
        end
    end
    if integrated<count
        suffix=integrated+1:count;
        if any(G(4:6,:),'all')
            if size(matrices,2)<6*count
                missing=size(matrices,2)/6+1:count;
                rest=full(kernel.stateJacobian(states(:,missing),inputs(:,missing),repmat(item.parameters,1,numel(missing))));
                matrices=[matrices,rest];
            end
            for k=suffix
                G=matrices(:,6*k-5:6*k)*G;
                generators(:,:,k)=G;
            end
        else
            displacement=states(1:2,suffix+1)-states(1:2,integrated+1);
            generators(:,:,suffix)=repmat(G,1,1,numel(suffix));
            rotation=reshape([-displacement(2,:);displacement(1,:)],2,1,[]);
            generators(1:2,:,suffix)=G(1:2,:)+rotation.*G(3,:);
            G=generators(:,:,end);
            if size(matrices,2)<6*count,matrices=[];end
        end
    end
    bounds=reshape(sum(abs(generators(1:4,:,:)),2),4,count);
    if nargout>2,bodyRadii=reshape(sum(abs(generators(4:6,:,:)),2),3,count);end
    xy=generators(1:2,:,:);
    p=min(hypot(bounds(1,:),bounds(2,:)),reshape(sum(vecnorm(xy,2,1),2),1,count));
    yaw=min(pi,bounds(3,:));chord=2*sin(yaw/2);speed=bounds(4,:);
    tube.generator=G;
    translation=localTranslationPages(tube,1:numel(tube.position));
    tube.position=[tube.position,p];
    tube.poseDisk=[tube.poseDisk,tube.arm*chord];
    tube.translation=cat(3,translation,xy);
    tube.velocity=[tube.velocity,speed+abs(states(4,2:end)).*chord];
    tube.yaw=[tube.yaw,yaw];tube.speed=[tube.speed,speed];
    item.egoTube=tube;
end

function G=localTranslationPages(tube,nodes)
    if ~iscell(tube.translation)
        G=tube.translation(:,:,nodes);return
    end
    cells=tube.translation(nodes);
    if isempty(cells),G=zeros(2,size(tube.generator,2),0);return;end
    % Earlier saved roots used an empty matrix for the zero translation.
    empty=cellfun('isempty',cells);
    if any(empty),cells(empty)={zeros(2,size(tube.generator,2))};end
    G=cat(3,cells{:});
end

function boxes=localEgoPaddedBoxes(boxes,nodes,tube)
    if isempty(tube) || isempty(nodes),return;end
    c=cos(boxes(3,:));s=sin(boxes(3,:));
    axes=reshape([c;-s;s;c],2,2,[]);
    widths=reshape(sum(abs(pagemtimes(axes,localTranslationPages(tube,nodes))),2),2,[]);
    boxes(8:9,:)=boxes(8:9,:)+widths+tube.poseDisk(nodes);
end

function planes=localArcPlanes(root,bounds,motion,t,cfg,clock)
    % A forward circular chord points along the bisector of its endpoint
    % courses. Both tangent planes of the resulting sector contain every
    % possible target center, including all shorter arcs up to this time.
    arcLo=clock(1,:);arc=clock(2,:);
    turn=max(abs(sin(bounds(:,2))))/root(7)*arc;
    domain=cfg.target.observerDomain;
    if isfield(domain,'yawRateMaximum'),turn=min(turn,domain.yawRateMaximum*t);end
    span=diff(motion.courseOffsets)+turn;
    theta=root(3)+motion.courseOffsets+[-1;1].*(pi/2+turn/2);
    planes=struct('x',cos(theta),'y',sin(theta),'offset',zeros(size(theta)),'origin',root(1:2));
    vertices=root(10:11)+root(8:9).*[-1,1,1,-1;-1,-1,1,1];
    for side=1:2
        angle=theta(side,:)-root(3);
        delta=atan2(vertices(2,:),vertices(1,:)).'-angle;
        closest=max(0,abs(atan2(sin(delta),cos(delta)))-motion.headingRadius-turn);
        planes.offset(side,:)=max(vecnorm(vertices).'.*cos(closest),[],1);
    end
    planes.offset(:,span>=pi)=Inf;
    planes.offset=planes.offset+128*eps(max(1,norm(root(1:2))+norm(root(8:9))+arc));
    % Express a material point in chord coordinates before rotating the
    % entire displacement: R(course+turn/2)*([chord;0]+R(turn/2-beta)*q).
    % This retains the rotation shared by the position and the footprint.
    arcHi=arc;
    a=turn/2;factor=ones(size(a));short=a>0 & a<=pi;
    factor(short)=sin(a(short))./a(short);factor(a>pi)=-1;
    lower=min(arcLo.*factor,arcHi.*factor);
    innerAngle=-mean(bounds(:,2));innerWidth=a+diff(bounds(:,2))/2;
    vertexAngle=atan2(vertices(2,:),vertices(1,:)).';vertexRadius=vecnorm(vertices).';
    limits=zeros(4,numel(t));
    for d=1:4
        phase=(d-1)*pi/2;
        delta=abs(atan2(sin(vertexAngle+innerAngle-phase),cos(vertexAngle+innerAngle-phase)));
        limits(d,:)=max(vertexRadius.*cos(max(0,delta-innerWidth)),[],1);
    end
    X=[lower-limits(3,:);arcHi+limits(1,:);arcHi+limits(1,:);lower-limits(3,:)];
    Y=[-limits(4,:);-limits(4,:);limits(2,:);limits(2,:)];
    theta=root(3)+mean(motion.courseOffsets);
    directions=theta+2*pi*(0:31)'/32;
    planes.directions=[cos(directions),sin(directions)];
    span=diff(motion.courseOffsets)/2+a;
    % Project each corner over its allowed rotation. If the direction lies
    % inside the arc its support is the corner radius. Otherwise an endpoint
    % attains it. Every support uses the same time-dependent aperture.
    aperture=min(pi,span);co=cos(aperture);si=sin(aperture);
    axis=2*pi*(0:31)'/32;along=cos(axis);across=sin(axis);
    support=-inf(numel(directions),numel(t));
    for v=1:4
        projection=along.*X(v,:)+across.*Y(v,:);
        transverse=across.*X(v,:)-along.*Y(v,:);
        radius=hypot(X(v,:),Y(v,:));
        atEndpoint=projection.*co+abs(transverse).*si;
        inside=projection>=radius.*co;
        values=atEndpoint+(radius-atEndpoint).*inside;
        support=max(support,values);
    end
    planes.support=support+128*eps(max(1,norm(root(1:2))+norm(root(8:9))+arcHi));

end

function [gap,gradient]=localArcPlaneGap(item,x,nodes,planeNodes,side,shape)
    planes=item.arcPlanes;n=[planes.x(side,planeNodes);planes.y(side,planeNodes)];
    axis=[cos(x(3,:));sin(x(3,:))];left=[-axis(2,:);axis(1,:)];
    arm=axis.*(shape(3)-shape(1)*sign(sum(n.*axis,1)))+left.*(shape(4)-shape(2)*sign(sum(n.*left,1)));
    gap=sum(n.*(x(1:2,:)-planes.origin+arm),1)-planes.offset(side,planeNodes) ...
        -localEgoProjectionRadius(item.egoTube,nodes,n);
    if nargout>1,gradient=[n;n(2,:).*arm(1,:)-n(1,:).*arm(2,:)];end
end

function radius=localEgoProjectionRadius(tube,nodes,n)
    if isempty(tube),radius=0;return;end
    widths=pagemtimes(reshape(n,1,2,[]),localTranslationPages(tube,nodes));
    radius=tube.poseDisk(nodes)+reshape(sum(abs(widths),2),1,[]);
end

function [gaps,normals]=localOrbitGaps(item,x,idx,shape)
    planes=item.arcPlanes;n=planes.directions;
    axis=[cos(x(3,:));sin(x(3,:))];left=[-axis(2,:);axis(1,:)];
    along=n*axis;across=n*left;
    gaps=n*(x(1:2,:)-planes.origin)+shape(3)*along+shape(4)*across ...
        -shape(1)*abs(along)-shape(2)*abs(across)-planes.support(:,idx);
    if ~isempty(item.egoTube)
        gaps=gaps-item.egoTube.poseDisk(idx);
        widths=pagemtimes(n,localTranslationPages(item.egoTube,idx));
        gaps=gaps-reshape(sum(abs(widths),2),size(n,1),[]);
    end
    normals=n;
end

function gradient=localPlaneGradient(x,n,shape)
    axis=[cos(x(3,:));sin(x(3,:))];left=[-axis(2,:);axis(1,:)];
    arm=axis.*(shape(3)-shape(1)*sign(sum(n.*axis,1)))+left.*(shape(4)-shape(2)*sign(sum(n.*left,1)));
    gradient=[n;n(2,:).*arm(1,:)-n(1,:).*arm(2,:)];
end

function [gap,gradient]=localCompactNodeGap(item,states,targets,nodes,shape,threshold)
    % A feasibility replay only needs a sufficient node separation. The
    % optimization oracle and its derivatives request the full lower bound.
    if nargin<6,threshold=Inf;end
    padded=localEgoPaddedBoxes(targets,nodes,item.egoTube);
    if nargout>1,[gap,gradient]=predictiveSafetyGeometry.rectangleClearance(states,padded,shape);
    else,gap=predictiveSafetyGeometry.rectangleClearance(states,padded,shape);end
    if ~isempty(item.cover) && item.cover.recheckNormals
        [~,fresh]=predictiveSafetyGeometry.rectangleClearance(states,item.cover.freshBoxes(:,nodes),shape);
        directions={item.cover.normals(:,nodes),fresh(1:2,:)};
        for j=1:numel(directions)
            n=directions{j};use=find(any(n,1));if isempty(use),continue;end
            [w,g]=predictiveSafetyGeometry.jointWitnessGap(states(:,use),targets(:,use), ...
                item.cover.freshBoxes(:,nodes(use)),shape,n(:,use),item.egoTube,nodes(use));
            improves=w>gap(use);gap(use(improves))=w(improves);
            if nargout>1,gradient(:,use(improves))=g(:,improves);end
        end
    end
    if isfield(item,'arcPlanes') && ~isempty(item.arcPlanes)
        valid=find(nodes<=size(item.arcPlanes.x,2) & gap<=threshold);
        if ~isempty(valid)
            [values,n]=localOrbitGaps(item,states(:,valid),nodes(valid),shape);
            [v,at]=max(values,[],1);improved=v>gap(valid);use=valid(improved);
            gap(use)=v(improved);
            if nargout>1,gradient(:,use)=localPlaneGradient(states(:,use),n(at(improved),:).',shape);end
            for side=1:2
                if nargout>1
                    [v,d]=localArcPlaneGap(item,states(:,valid),nodes(valid),nodes(valid),side,shape);
                else
                    v=localArcPlaneGap(item,states(:,valid),nodes(valid),nodes(valid),side,shape);
                end
                improved=v>gap(valid);
                gap(valid(improved))=v(improved);
                if nargout>1,gradient(:,valid(improved))=d(:,improved);end
            end
        end
    end
    data=item.observedFootprint;
    if isempty(data),return;end
    sample=nodes;
    if size(data.boxes,2)==1,sample=ones(size(nodes));end
    available=find(sample<=numel(data.relevant));
    use=available(data.relevant(sample(available)));
    if isempty(use),return;end
    indices=sample(use);boxes=localEgoPaddedBoxes(data.boxes(:,indices),nodes(use),item.egoTube);
    if nargout>1
        [distance,measurementGradient]=predictiveSafetyGeometry.rectangleClearance(states(:,use),boxes,shape);
    else
        distance=predictiveSafetyGeometry.rectangleClearance(states(:,use),boxes,shape);
    end
    observed=distance-data.radius(indices);
    if nargout>1
        active=observed>gap(use);gradient(:,use(active))=measurementGradient(:,active);
    end
    gap(use)=max(gap(use),observed);
end

function controls = localCompactRateLimit(controls,previous,holds,cfg)
    rates=[cfg.outputFeedback.steeringRateMaximum;cfg.model.brakingRatioRateMaximum];
    lower=[-cfg.outputFeedback.steeringMaximum;max(-1,cfg.actuation.brakingRatioMinimum)];
    upper=[cfg.outputFeedback.steeringMaximum;min(1,cfg.actuation.brakingRatioMaximum)];
    if all(isinf(rates))
        controls=max(lower,min(upper,controls));
        return
    end
    for i=1:numel(holds)
        change=rates*(cfg.controller.sampleTime*holds(i));
        controls(:,i)=max(previous-change,min(previous+change,controls(:,i)));
        controls(:,i)=max(lower,min(upper,controls(:,i)));
        previous=controls(:,i);
    end
end

function [controls,guideInputs] = localCompactSeed(item,previous,holds,lane,cfg,avoidance,trimOffset)
    % One held-input field rollout supplies the initial geometry and controls.
    count=sum(holds);x=item.ego;
    if nargin<6,avoidance=count;end
    frame=predictiveSafetyGeometry.roadFrame(lane,struct('lateralClearance',[]));
    nominal=struct('state',[0;0;0;cfg.referenceSpeed;0;0],'curvature',frame(4));
    model=struct('cfg',cfg,'initialState',x,'previousInput',previous,'target',item.target, ...
        'lane',lane,'road',struct('lateralClearance',[]),'frame',frame,'nominalReference',nominal,'motionCover',item.cover, ...
        'uncertainty',struct('collisionGenerator',zeros(6,0),'target',[]));
    if isempty(item.target)
        if nargin<7,trimOffset=localCompactCruiseOffset(cfg,frame(4));end
        inputs=[];
        if isfield(lane,'referenceCurve') || all(abs(lane.tangent-lane.tangent(1,:))<1e-12,'all')
            persistent cruiseKernel checkedCruise
            if isempty(checkedCruise)
                checkedCruise=true;
                folder=fullfile(fileparts(fileparts(fileparts(mfilename('fullpath')))),'solver','controller');
                if isfile(fullfile(folder,['cruiseInputsKernelMex.',mexext]))
                    oldPath=addpath(folder);restoreCruisePath=onCleanup(@()path(oldPath));
                    cruiseKernel=@cruiseInputsKernelMex;
                end
            end
            if ~isempty(cruiseKernel)
                if isfield(lane,'referenceCurve'),lengthMeters=lane.referenceCurve.length;
                else,lengthMeters=sum(lane.segmentLength);end
                curve=struct('origin',frame(1:2),'heading',frame(3),'curvature',frame(4),'length',lengthMeters);
                cc=predictiveSafetyGeometry.fieldConfiguration(cfg);
                cc.outputFeedback.steeringRateMaximum=cfg.outputFeedback.steeringRateMaximum;
                inputs=cruiseKernel(x,previous,curve,trimOffset,count,cc);
            end
        end
        if ~isempty(inputs)
            guideInputs=inputs;controls=guideInputs(:,cumsum(holds));return
        end
        inputs=zeros(2,count);prior=previous;
        for i=1:count
            projection=predictiveSafetyGeometry.project(x(1:2),lane);
            acceleration=predictiveSafetyGeometry.routeAcceleration(x,projection,model);
            guided=nonlinearBicycleModel.accelerationGuidance(x,acceleration,prior,cfg,1,true,true);
            prior=localCompactRateLimit(guided+trimOffset,prior,1,cfg);
            inputs(:,i)=prior;
            if i<count,x=nonlinearBicycleModel.sample(x,prior,cfg);end
        end
    else
        fieldInputs=[];
        if ~isempty(item.cover) && (isfield(lane,'referenceCurve') || all(abs(lane.tangent-lane.tangent(1,:))<1e-12,'all'))
            if isfield(lane,'referenceCurve'),lengthMeters=lane.referenceCurve.length;
            else,lengthMeters=sum(lane.segmentLength);end
            curve=struct('origin',frame(1:2),'heading',frame(3),'curvature',frame(4),'length',lengthMeters);
            persistent fieldKernel checkedField
            if isempty(checkedField)
                checkedField=true;
                folder=fullfile(fileparts(fileparts(fileparts(mfilename('fullpath')))),'solver','controller');
                if isfile(fullfile(folder,['fieldInputsKernelMex.',mexext]))
                    oldPath=addpath(folder);restorePath=onCleanup(@()path(oldPath));
                    candidate=@fieldInputsKernelMex;
                    fieldCfg=predictiveSafetyGeometry.fieldConfiguration(cfg);
                    len=min(4,avoidance);
                    reference=predictiveSafetyGeometry.avoidanceInputs(model,len);
                    try
                        probe=candidate(x,previous,item.target,curve,item.cover.boxes,item.cover.rangePose,item.cover.centers,len,fieldCfg);
                        if norm(reference-probe,'fro')<1e-11,fieldKernel=candidate;end
                    catch
                        % A binary from another MATLAB release may have a stale interface.
                        fieldKernel=[];
                    end
                end
            end
            if ~isempty(fieldKernel)
                fieldInputs=fieldKernel(x,previous,item.target,curve,item.cover.boxes, ...
                    item.cover.rangePose,item.cover.centers,avoidance,predictiveSafetyGeometry.fieldConfiguration(cfg));
            end
        end
        if isempty(fieldInputs),fieldInputs=predictiveSafetyGeometry.avoidanceInputs(model,avoidance);end
        % Only the first leg comes from the planner. Trim initializes the
        % remaining actuator variables, which are free in the same NLP.
        inputs=[fieldInputs,repmat(terminalSafeSet.movingControl(cfg),1,count-avoidance)];
    end
    guideInputs=localCompactRateLimit(inputs,previous,ones(1,count),cfg);
    controls=guideInputs(:,cumsum(holds));
end

function offset=localCompactCruiseOffset(cfg,curvature)
    % Anchor route feedback at the physical steady turn. Its longitudinal
    % inverse accounts for road load but omits the tangential tire forces.
    offset=zeros(2,1);
    if curvature==0,return;end
    persistent lastCfg lastCurvature lastOffset
    if isequal(lastCurvature,curvature) && isequaln(lastCfg,cfg),offset=lastOffset;return;end
    try
        trim=nonlinearBicycleModel.operatingPoint(cfg,curvature);
        acceleration=[0;curvature*cfg.referenceSpeed^2];
        guided=nonlinearBicycleModel.accelerationGuidance(trim.state,acceleration,trim.input,cfg,1,true,true);
        offset=trim.input-guided;
    catch exception
        if ~strcmp(exception.identifier,'collisionAvoidanceController:unrealizableReference'),rethrow(exception);end
    end
    lastCfg=cfg;lastCurvature=curvature;lastOffset=offset;
end

function matches=localCompactCacheMatches(rollouts,inputs,hypotheses,previous,kernel,cfg)
    matches=~isempty(rollouts) && isequal(inputs,rollouts.inputs) ...
        && isequal(previous,rollouts.previous) && isequaln(hypotheses,rollouts.hypotheses) ...
        && isequaln(cfg,rollouts.cfg) && isequal(kernel.holds,rollouts.holds) ...
        && kernel.integrationSubsteps==rollouts.integrationSubsteps;
end

function [cache,reusedHolds]=localCompactShiftedCache(prior,hypotheses,conditioning,inputs,kernel,cfg,restrictedJoint)
    % Reuse only the identical suffix of the accepted numerical trajectory.
    % Measurement conditioning may prune members, so use their retained indices.
    cache=[];reusedHolds=zeros(1,numel(hypotheses));
    if ~isfield(prior,'retainedTrajectories') || ~iscell(prior.retainedTrajectories),return;end
    count=size(inputs,2);substeps=kernel.validationSubsteps;
    cache=struct('hypotheses',hypotheses,'inputs',inputs,'previous',prior.appliedInput, ...
        'cfg',cfg,'holds',kernel.holds,'integrationSubsteps',kernel.integrationSubsteps, ...
        'trajectories',{cell(1,numel(hypotheses))});
    for s=1:numel(hypotheses)
        original=conditioning.retainedIndices(s);item=hypotheses(s);prefix=0;
        if original<=numel(prior.retainedTrajectories)
            old=prior.retainedTrajectories{original};
            compatible=isstruct(old) && isscalar(old) && all(isfield(old, ...
                {'inputs','denseEgo','collisionEgo','validationSubsteps','parameters'}));
            if compatible
                oldCount=size(old.inputs,2);
                % Both coordinate frames use the same hold integrator. Exact
                % equality of the successor root is required in either frame.
                compatible=isfield(old,'integrationRule') && ...
                    any(old.integrationRule==["tireDynamicsRefinedRK4","precedingJointCoordinates"]) ...
                    && old.validationSubsteps==substeps && oldCount>=1 ...
                    && isequal(size(old.inputs),[2,oldCount]) ...
                    && isequal(size(old.collisionEgo),[6,oldCount+1]) ...
                    && isequal(size(old.denseEgo),[6,substeps*oldCount+1]) ...
                    && isequal(old.collisionEgo(:,2),item.ego) ...
                    && isequal(old.parameters,item.parameters);
            end
            if compatible
                prefix=min(count,oldCount-1);
                mismatch=find(any(inputs(:,1:prefix)~=old.inputs(:,2:prefix+1),1),1);
                if ~isempty(mismatch),prefix=mismatch-1;end
            end
        end
        if prefix==0 && isscalar(hypotheses)
            % The ordinary validator already integrates this trajectory.
            cache=[];return
        end
        if prefix>0
            dense=old.denseEgo(:,substeps+1:substeps*(prefix+1)+1);
            % Dense samples precede the hold-end stop reset; the new root follows it.
            dense(:,1)=item.ego;
            ends=old.collisionEgo(:,3:prefix+2);root=ends(:,end);
        else
            dense=item.ego;ends=zeros(6,0);root=item.ego;
        end
        if prefix<count
            [points,states]=localCompactHeldFlow(kernel,root,inputs(:,prefix+1:end),item.parameters,[]);
            dense=[dense,points];ends=[ends,states];
        end
        reusedHolds(s)=prefix;
        % The validator rechecks the physical domain and terminal continuation.
        matrices=[];
        if prefix>0 && isfield(old,'stateJacobians') && size(old.stateJacobians,2)>=6*(prefix+1)
            matrices=old.stateJacobians(:,7:6*(prefix+1));
        end
        cache.trajectories{s}=struct('dense',dense,'states',ends(:,cumsum(kernel.holds)), ...
            'collisionStates',[item.ego,ends],'backup',[],'stateJacobians',matrices);
        if restrictedJoint && prefix>0 && ~isempty(item.cover) && ...
                isfield(prior,'deficitCertificate') && isstruct(prior.deficitCertificate) && ...
                isfield(prior.deficitCertificate,'density')
            % The transported member and executed prefix are identical. Older
            % center ranges only described travel. Keep their density only up
            % to the first node where a range exit could have skipped geometry.
            densityHolds=prefix;
            if ~isfield(old,'centerRangeIncludesRoot') || ~old.centerRangeIncludesRoot
                previousCover=prior.jointPrediction(original).cover;
                nodes=1:prefix+2;
                distances=predictiveSafetyGeometry.targetEnvelopeRange(old.collisionEgo(:,nodes), ...
                    previousCover.rangePose(:,nodes),previousCover.centers(:,nodes));
                outside=find(distances>cfg.collision.encounterRangeMeters,1);
                if ~isempty(outside),densityHolds=max(0,outside-3);end
            end
            cert=prior.deficitCertificate;
            if densityHolds>0 && size(cert.density,2)==8
                cache.trajectories{s}.restrictedDensity=cert.density(2:densityHolds+1,:,original);
            end
        end
        if prefix>0 && isfield(old,'stationaryWidths') && ~isempty(old.stationaryWidths) && ...
                isequal(item.target,old.target) && isempty(item.cover) && isempty(item.observedFootprint) && ...
                cfg.outputFeedback.clearanceMeters==prior.configuration.outputFeedback.clearanceMeters && ...
                isfield(prior,'deficitCertificate') && isstruct(prior.deficitCertificate) && ...
                isfield(prior.deficitCertificate,'density')
            cache.trajectories{s}.priorWidths=old.stationaryWidths(:,2:prefix+2);
            cert=prior.deficitCertificate;
            cache.trajectories{s}.priorDensity=cert.density(2:prefix+1,:,original);
        end
    end
end

function [valid,traces,violation,nodeStates,slacks,transferred,prefixHolds] = localCompactValidate(controls,hypotheses,previous,kernel,cfg,fine,rollouts,checkBudget,admissibleLoss,coastProof,requirePositiveGap,anchor)
    transferred=0;
    prefixHolds=0;
    shape=[cfg.vehicle.length/2;cfg.vehicle.width/2;cfg.vehicle.rectangleOffset];
    if nargin<12,anchor={};end
    if nargin<10,coastProof=false;end
    if nargin<6,fine=false;end
    if nargin<7,rollouts=[];end
    if nargin<8,checkBudget=[];end
    reuse=fine && localCompactCacheMatches(rollouts,controls,hypotheses,previous,kernel,cfg);
    traces=cell(1,numel(hypotheses));nodeStates=cell(size(traces));violation=0;h=cfg.controller.sampleTime;
    durations=kernel.holds;if fine,durations=ones(1,size(controls,2));end
    slacks=zeros(sum(durations),1);
    clipped=localCompactRateLimit(controls,previous,durations,cfg);
    violation=max(violation,max(abs(controls-clipped),[],'all'));
    stateViolation=violation;
    for s=1:numel(hypotheses)
        if ~isempty(checkBudget),checkBudget();end
        item=hypotheses(s);matrices=[];common=0;
        % The caller supplies an accepted plan at this identical root and target clock.
        if fine && ~reuse && ~isempty(anchor)
            changed=find(any(controls~=anchor{s}.inputs,1),1);
            common=size(controls,2);
            if ~isempty(changed),common=changed-1;end
        end
        if common>0
            original=anchor{s};inputs=controls;
            root=original.collisionEgo(:,common+1);suffix=inputs(:,common+1:end);
            [points,ends]=localCompactHeldFlow(kernel,root,suffix,item.parameters,checkBudget);
            dense=[original.denseEgo(:,1:1+common*kernel.validationSubsteps),points];
            collisionStates=[original.collisionEgo(:,1:common+1),ends];
            states=collisionStates(:,1+cumsum(kernel.holds));
            jacobianColumns=min(6*common,size(original.stateJacobians,2));
            matrices=original.stateJacobians(:,1:jacobianColumns);
            prefixHolds=prefixHolds+common;
        elseif reuse
            flow=rollouts.trajectories{s};dense=flow.dense;states=flow.states;inputs=controls;collisionStates=flow.collisionStates;
        elseif fine && ~isempty(item.target) && ~isempty(item.egoTube) && any(item.egoTube.generator(4:6,:),'all') && ...
                ~(all(item.ego(4:6)==0) && all(controls(2,:)<=0))
            inputs=controls;
            [points,ends,matrices]=localCompactHeldFlow(kernel,item.ego,inputs,item.parameters,checkBudget);
            dense=[item.ego,points];states=ends(:,cumsum(kernel.holds));collisionStates=[item.ego,ends];
        else
            [dense,states,inputs,collisionStates]=localCompactRollout(kernel,item.ego,previous,controls,item.parameters,fine);
        end
        % The accepted trace contains the original control-knot states.
        nodeStates{s}=states;
        if any(~isfinite(dense),'all'),violation=Inf;valid=false;return;end
        [domain,defined]=localCompactModelDomain(dense,inputs,cfg,kernel.validationSubsteps);
        stateViolation=max(stateViolation,max(domain));
        if ~defined,stateViolation=Inf;end
        violation=max(violation,stateViolation);
        if reuse && isfield(flow,'egoTube')
            item.egoTube=flow.egoTube;
            if isfield(flow,'stateJacobians'),matrices=flow.stateJacobians;end
        else
            if reuse && isfield(flow,'stateJacobians'),matrices=flow.stateJacobians;end
            [item,matrices]=localEgoForecast(item,collisionStates,inputs,kernel,matrices);
        end
        times=(0:size(inputs,2))*h;q=[];remaining=[];stageMeters=zeros(size(slacks));
        inheritedSlackHolds=0;eligible=[];density=zeros(numel(slacks),8);
        if ~isempty(item.target)
            if reuse && isfield(flow,'separation')
                q=flow.targets;separation=flow.separation;stageLoss=flow.stageLoss;
                boxes=flow.oracle.boxes(:,1:numel(times));
                if any(stageLoss>0)
                    stageLoss=localSweptStages(item,collisionStates,boxes,1:numel(times),separation, ...
                        shape,cfg,inputs,stageLoss<=0);
                end
                if ~isempty(item.cover),remaining=flow.remaining;end
            else
                q=localTargetGridNodes(item,1:numel(times),h);
                slackBound=[];
                skip=false(1,numel(times)-1);
                if reuse && isfield(flow,'restrictedDensity')
                    eligible=1:size(flow.restrictedDensity,1);
                    inheritedSlackHolds=numel(eligible);
                    skip(eligible)=true;
                elseif ~isempty(anchor) && ~reuse
                    skip=localTransferClearance(anchor{s},item,collisionStates,times,shape,cfg);
                    skip(1:common)=true;
                end
                if any(skip)
                    needed=[~skip,false] | [false,~skip];
                    if isempty(item.cover)
                        boxes=q;boxes(8:9,1)=item.rootHalfSize;
                        separation=inf(size(times));nodes=find(needed);
                        if ~isempty(nodes)
                            separation(nodes)=localCompactNodeGap(item,collisionStates(:,nodes),boxes(:,nodes),nodes,shape);
                        end
                    else
                        [separation,boxes,remaining]=localCompactOccupied(item,collisionStates,times,shape,cfg,[],cfg.outputFeedback.clearanceMeters,needed);
                    end
                    slackBound=inf(size(skip));slackBound(skip)=0;
                    transferred=transferred+nnz(skip(common+1:end));
                elseif isempty(item.cover)
                    boxes=q;boxes(8:9,1)=item.rootHalfSize;
                    if reuse && isfield(flow,'priorWidths')
                        % Same stationary target, ego path, inputs and chord reserve.
                        % Nested padded boxes at both ends imply nested swept hulls.
                        nodes=1:size(flow.priorWidths,2);
                        padded=localEgoPaddedBoxes(boxes(:,nodes),nodes,item.egoTube);
                        nested=all(padded(8:9,:)<=flow.priorWidths,1);
                        eligible=find(nested(1:end-1) & nested(2:end));
                        slackBound=inf(1,numel(times)-1);
                        % Copy the complete old density after fresh holds are checked.
                        % Zero here only masks that work, including for positive old caps.
                        slackBound(eligible)=0;
                        inheritedSlackHolds=numel(eligible);
                        fresh=slackBound>0;
                        checkNodes=find([fresh,false] | [false,fresh]);
                        separation=inf(1,numel(times));
                        if ~isempty(checkNodes)
                            separation(checkNodes)=localCompactNodeGap(item,collisionStates(:,checkNodes), ...
                                boxes(:,checkNodes),checkNodes,shape);
                        end
                    else
                        separation=localCompactNodeGap(item,collisionStates,boxes,1:numel(times),shape);
                    end
                else
                    [separation,boxes,remaining]=localCompactOccupied(item,collisionStates,times,shape,cfg,[],cfg.outputFeedback.clearanceMeters);
                end
                if isempty(slackBound)
                    stageLoss=localSweptStages(item,collisionStates,boxes,1:numel(times),separation,shape,cfg,inputs);
                else
                    stageLoss=localSweptStages(item,collisionStates,boxes,1:numel(times),separation,shape,cfg,inputs,slackBound==0);
                    stageLoss=min(stageLoss,slackBound);
                end
            end
            if any(isnan(separation) | separation==-Inf) || any(isnan(stageLoss) | stageLoss==Inf)
                valid=false;violation=Inf;return
            end
            density=localHoldDensity(item,collisionStates,boxes,shape,cfg,max(0,stageLoss));
            % A shared control prefix retains its complete original density, including positive loss.
            if common>0
                density(1:common,:)=anchor{s}.density(1:common,:);
            end
            if ~isempty(eligible) && isfield(flow,'restrictedDensity')
                density(eligible,:)=flow.restrictedDensity;
            elseif ~isempty(eligible) && isfield(flow,'priorDensity')
                old=flow.priorDensity(eligible,:);
                % Four-column certificates predate the endpoint witnesses.
                density(eligible,:)=0;
                density(eligible,1:size(old,2))=old;
            end
            stageMeters=predictiveSafetyGeometry.commonDensity(density);
        end
        parameters=[];if ~isempty(item.target),parameters=item.target(5:6);end
        traces{s}=struct('ego',[item.ego,states],'inputs',inputs,'denseEgo',dense,'collisionEgo',collisionStates,'collisionTimes',times, ...
            'peakDeficitMeters',predictiveSafetyGeometry.peakDeficit(density), ...
            'egoTube',item.egoTube,'stateJacobians',matrices,'targets',q,'inheritedSlackHolds',inheritedSlackHolds,'density',density,'stageMeters',stageMeters,'remainingParameterCells',remaining,'targetMotionParameters',parameters,'validationSubsteps',kernel.validationSubsteps);
    end
    if isscalar(traces)
        slacks=traces{1}.stageMeters;
    else
        densities=cellfun(@(trace)trace.density,traces,'UniformOutput',false);
        slacks=predictiveSafetyGeometry.commonDensity(cat(3,densities{:}));
    end
    valid=isfinite(violation) && violation<=cfg.outputFeedback.nlpTolerance;
    % A separating original suffix dominates every inconclusive replay,
    % including a repaired or extended version of those same commands.
    if nargin>=11 && requirePositiveGap && ...
            ~all(cellfun(@(trace)trace.peakDeficitMeters<cfg.outputFeedback.clearanceMeters,traces))
        valid=false;
        return
    end
    % A replay needs no terminal rollout when its driving prefix
    % already fails a hard constraint or cannot beat a separating plan.
    if nargin>=9 && ~isempty(admissibleLoss) && (~valid || sum(slacks)>admissibleLoss)
        valid=false;return
    end
    if isfinite(violation)
        for s=1:numel(hypotheses)
            if ~isempty(checkBudget),checkBudget();end
            trace=traces{s};
            backup=[];if reuse,backup=rollouts.trajectories{s}.backup;end
            item=hypotheses(s);item.egoTube=trace.egoTube;item.coastProof=coastProof;
            [terminalValue,terminal]=localCompactTerminalCheck(trace.ego(:,end),item,trace.collisionTimes(end),trace.inputs(:,end),kernel,cfg,backup,checkBudget,trace.remainingParameterCells);
            traces{s}.terminal=terminal;violation=max(violation,terminalValue);
            valid=valid && terminal.member;
        end
    end
    if valid && cfg.outputFeedback.transferClearanceMargins
        for s=1:numel(hypotheses)
            item=hypotheses(s);trace=traces{s};
            if isempty(item.target),continue;end
            boxes=trace.targets;boxes(8:9,1)=item.rootHalfSize;
            if ~isempty(item.cover),boxes=item.cover.boxes(:,1:size(boxes,2));end
            traces{s}.endpointHullSupport=localEndpointHullSupport(trace.collisionEgo,boxes,shape);
        end
    end
end

function lower=localEndpointHullSupport(x,boxes,shape)
    % An unclipped support lower bound for the nominal two-endpoint hull.
    % No range release, measured-position refinement or ego padding enters it.
    e=[cos(x(3,:));sin(x(3,:))];ep=[-e(2,:);e(1,:)];
    t=[cos(boxes(3,:));sin(boxes(3,:))];tp=[-t(2,:);t(1,:)];
    rel=x(1:2,:)+shape(3)*e+shape(4)*ep-boxes(1:2,:)-t.*boxes(10,:)-tp.*boxes(11,:);
    a=1:size(x,2)-1;b=a+1;
    center=rel(:,a)+rel(:,b);n=center./max(realmin,vecnorm(center));
    lower=min(support(a),support(b));
    lower(vecnorm(center)<realmin)=-Inf;
    function v=support(k)
        v=sum(n.*rel(:,k),1)-shape(1)*abs(sum(n.*e(:,k),1))-shape(2)*abs(sum(n.*ep(:,k),1)) ...
            -boxes(8,k).*abs(sum(n.*t(:,k),1))-boxes(9,k).*abs(sum(n.*tp(:,k),1));
    end
end

function skip=localTransferClearance(anchor,item,x,times,shape,cfg)
    % Preserve the current numerical padded-box enclosure for every support direction.
    skip=false(1,size(x,2)-1);
    if ~isfield(anchor,'endpointHullSupport'),return;end
    arm=hypot(shape(1)+abs(shape(3)),shape(2)+abs(shape(4)));
    old=anchor.collisionEgo;
    deviation=vecnorm(x(1:2,:)-old(1:2,:))+arm*min(2,abs(x(3,:)-old(3,:)));
    tube=item.egoTube;
    if ~isempty(tube)
        translations=localTranslationPages(tube,1:size(x,2));
        boxRadius=reshape(sum(vecnorm(translations,2,1),2),1,[]);
        deviation=deviation+sqrt(2)*(boxRadius+tube.poseDisk(1:size(x,2)));
    end
    idx=1:numel(skip);
    pad=localChordPad(x(:,idx),times(idx),item.sweepBounds);
    lower=anchor.endpointHullSupport-max(deviation(idx),deviation(idx+1))-pad;
    skip=isfinite(lower) & lower>=cfg.outputFeedback.clearanceMeters+128*eps(max(1,abs(lower)));
end

function [dense,states,inputs,collisionStates] = localCompactRollout(kernel,x,previous,controls,parameters,fine)
    N=sum(kernel.holds);inputs=zeros(2,N);k=0;
    if fine,inputs=controls;else
        for i=1:numel(kernel.holds)
            for j=1:kernel.holds(i),k=k+1;inputs(:,k)=previous+(controls(:,i)-previous)*j/kernel.holds(i);end
            previous=controls(:,i);
        end
    end
    [points,ends]=localCompactHeldFlow(kernel,x,inputs,parameters,[]);
    dense=[x,points];states=ends(:,cumsum(kernel.holds));
    if nargout>3,collisionStates=[x,ends];end
end

function [points,ends,matrices]=localCompactHeldFlow(kernel,x,inputs,parameters,checkBudget)
    % The compiled integrator owns a block of holds. A longer online horizon
    % continues at its post-reset endpoint with the same parameters and inputs.
    count=size(inputs,2);capacity=kernel.capacity;substeps=kernel.validationSubsteps;
    matrices=[];
    if nargout<3 && all(x(4:6)==0) && all(inputs(2,:)<=0)
        points=repmat(x,1,substeps*count);ends=repmat(x,1,count);
        return
    end
    if nargout<3 && count==1
        [ends,points]=kernel.hold(x,inputs,parameters);
        ends=full(ends);points=full(points);return
    end
    points=zeros(6,substeps*count);ends=zeros(6,count);
    if nargout>=3,matrices=zeros(6,6*count);end
    for first=1:capacity:count
        if first>1 && ~isempty(checkBudget),checkBudget();end
        last=min(first+capacity-1,count);blockCount=last-first+1;
        commands=[inputs(:,first:last),zeros(2,capacity-blockCount)];
        enabled=double((1:capacity)<=blockCount);
        if nargout>=3
            [dense,nodes,jacs]=kernel.tangentRollout(x,commands,parameters,enabled);
            blockMatrices=full(jacs);
            matrices(:,6*(first-1)+1:6*last)=blockMatrices(:,1:6*blockCount);
        else
            [dense,nodes]=kernel.refinedRollout(x,commands,parameters,enabled);
        end
        dense=full(dense);nodes=full(nodes);
        points(:,substeps*(first-1)+1:substeps*last)=dense(:,1:substeps*blockCount);
        ends(:,first:last)=nodes(:,1:blockCount);x=nodes(:,blockCount);
    end
end

function [terminalValue,terminal]=localCompactTerminalCheck(x,item,start,previous,kernel,cfg,backup,checkBudget,remaining)
    h=cfg.controller.sampleTime;
    if nargin<8,checkBudget=[];end
    if nargin<7 || isempty(backup)
        [tail,tailEnds,tailInputs]=localCompactCruiseRollout(kernel,x,item,start,cfg,checkBudget,remaining);
    else
        tail=backup.dense;tailEnds=backup.states;tailInputs=backup.inputs;
    end
    nBridge=size(tailInputs,2);
    normalWitness=zeros(2,1);exitSteps=0;terminalValue=0;member=true;
    if nBridge>0
        command=tailInputs(:,1);
        [domain,defined]=localCompactModelDomain(tail,tailInputs,cfg,kernel.validationSubsteps);
        times=start+(0:nBridge)*h;
        if ~isempty(item.egoTube) && numel(item.egoTube.position)==round(start/h)+1
            item=localEgoForecast(item,[x,tailEnds],tailInputs,kernel);
        end
        q=localTargetGridNodes(item,round(start/h)+(1:nBridge+1),h);
        shape=[cfg.vehicle.length/2;cfg.vehicle.width/2;cfg.vehicle.rectangleOffset];
        if isempty(item.cover)
            boxes=q;gaps=localCompactNodeGap(item,[x,tailEnds],boxes,round(times/h)+1,shape);
        else
            [gaps,boxes,remaining]=localCompactOccupied(item,[x,tailEnds],times,shape,cfg,remaining,cfg.outputFeedback.clearanceMeters);
        end
        if isstruct(backup) && isfield(backup,'core') && (~item.coastProof || backup.core.value<=cfg.outputFeedback.nlpTolerance)
            core=backup.core.value;normalWitness=backup.core.normal;coreSteps=backup.core.exitSteps;
        else
            [core,normalWitness,~,coreSteps]=localCompactMovingValue(tailEnds(:,end),q(:,end),item,times(end),cfg,remaining,kernel,false);
        end
        exitSteps=nBridge+coreSteps;
        rates=[cfg.outputFeedback.steeringRateMaximum;cfg.model.brakingRatioRateMaximum];
        slew=abs(command-previous)-h*rates;
        sweep=localSweptStages(item,[x,tailEnds],boxes,round(times/h)+1,gaps,shape,cfg,tailInputs);
        terminalValue=max([0,max(domain),sweep,core,slew.']);
        member=defined && all(gaps>0) && ...
            terminalValue<=cfg.outputFeedback.nlpTolerance && ...
            core<cfg.outputFeedback.clearanceMeters;
    else
        % No encounter action is required. The next nominal input must
        % still be reachable from the preceding actuator command.
        command=terminalSafeSet.continuationControl(cfg,~isempty(item.target));
        command=localCompactRateLimit(command,previous,1,cfg);
    end
    terminal=struct('value',terminalValue,'member',member, ...
        'input',command,'bridgeHolds',nBridge,'exitSteps',exitSteps, ...
        'exitStepsAreUpperBound',isfinite(exitSteps) && exitSteps>nBridge,'normal',normalWitness, ...
        'model',"collisionFreeContinuation",'safetyAssumed',true,'safetyProved',false);
end

function [dense,ends,inputs]=localCompactCruiseRollout(kernel,x,item,start,cfg,checkBudget,remaining)
    if ~isempty(checkBudget),checkBudget();end
    if isempty(item.cover)
        target=item.target;
        if ~isempty(target),target=localTargetGridNodes(item,round(start/cfg.controller.sampleTime)+1,cfg.controller.sampleTime);end
        limit=cfg.collision.encounterRangeMeters+item.positionRadius;
        if ~isempty(target) && ~isempty(item.egoTube),limit=limit+item.egoTube.position(round(start/cfg.controller.sampleTime)+1);end
        released=isempty(target) || norm(x(1:2)-target(1:2))>limit;
    else
        released=~remaining;
    end
    if released
        dense=x;ends=zeros(6,0);inputs=zeros(2,0);return;
    end
    inputs=terminalSafeSet.continuationControl(cfg,true);
    [points,ends]=localCompactHeldFlow(kernel,x,inputs,item.parameters,checkBudget);
    dense=[x,points];
end

function [gap,boxes,remaining]=localCompactOccupied(item,states,times,shape,cfg,remaining,threshold,needed)
    if nargin<7,threshold=Inf;end
    cover=item.cover;nodes=round(times/cover.h)+1;
    boxes=cover.boxes(:,nodes);gap=inf(1,numel(nodes));
    if nargin<6 || isempty(remaining),remaining=true;end
    if ~remaining,return;end
    ranges=predictiveSafetyGeometry.targetEnvelopeRange(states,cover.rangePose(:,nodes),cover.centers(:,nodes));
    limit=cfg.collision.encounterRangeMeters;
    if ~isempty(item.egoTube),limit=limit+item.egoTube.position(nodes);end
    last=find(ranges>limit,1);
    remaining=isempty(last);
    if remaining,last=numel(nodes);end
    selected=1:last;
    if nargin>=8,selected=selected(needed(selected));end
    if ~isempty(selected)
        gap(selected)=localCompactNodeGap(item,states(:,selected),boxes(:,selected),nodes(selected),shape,threshold);
    end
end

function [forecast,cover,clock]=localTerminalForecast(root,bounds,motion,count,cfg,age)
    % Target data beyond the neutral bridge are independent of every IPOPT trial.
    h=cfg.controller.sampleTime;
    if nargin<6,age=0;end
    bridge=count+2;capacity=localFlowCapacity(cfg);
    if nargout>1
        times=age+(0:count+1+capacity)*h;
    else
        times=age+(count+1+(0:capacity))*h;
    end
    if isempty(bounds)
        boxes=localCompactTargetNodes(root,times);
        centers=zeros(4,numel(times));
        minimum=boxes(4,:);maximum=minimum;stopped=maximum==0;
        acceleration=[root(5);root(5)];beta=[root(6);root(6)];
        width=0;course=root(3)+root(6);
    else
        [boxes,centers,clock]=predictiveSafetyGeometry.targetMotionEnvelope(root,bounds,times,[],cfg.target.observerDomain,motion);
        if nargout>1
            % The neutral handoff node belongs to both forecasts.
            prefix=1:bridge;
            cover=struct('h',h,'boxes',boxes(:,prefix),'freshBoxes',boxes(:,prefix), ...
                'normals',zeros(2,bridge),'recheckNormals',false,'centers',centers(:,prefix), ...
                'rangePose',boxes(1:3,prefix),'initialSpeedMaximum',motion.speed(2));
            nodes=bridge:numel(times);
            boxes=boxes(:,nodes);centers=centers(:,nodes);times=times(nodes);
        else
            nodes=1:numel(times);
        end
        minimum=clock(3,nodes);maximum=clock(4,nodes);
        acceleration=bounds(:,1);beta=bounds(:,2);
        stopped=motion.speed(2)==0 | (acceleration(2)<0 & motion.speed(2)+acceleration(2)*times<=0);
        width=diff(motion.courseOffsets)/2;course=root(3)+mean(motion.courseOffsets);
    end
    arc=inf(size(times));
    if acceleration(2)<0,arc=maximum.^2/(-2*acceleration(2));end
    arc(stopped)=0;
    curvature=sin(beta)/root(7);arm=norm(root(8:9))+norm(root(10:11));
    if prod(curvature)>0,travel=min(arc,2/min(abs(curvature)));else,travel=arc;end
    if any(curvature),travel=travel+2*arm*sin(min(pi,max(abs(curvature))*arc)/2);end
    if acceleration(1)<0,minimum(:)=0;end
    if acceleration(2)>0,maximum(~stopped)=Inf;end
    forecast=struct('boxes',boxes,'rangePose',boxes(1:3,:),'centers',centers,'stopped',stopped,'straight',all(beta==0), ...
        'minSpeed',minimum,'maxSpeed',maximum,'course',course,'courseWidth',width,'travel',travel, ...
        'orbit',terminalSafeSet.orbitBand(root,beta,course,width),'age',age,'root',root,'bounds',bounds,'motion',motion);

end

function capacity=localFlowCapacity(cfg)
    speed=hypot(cfg.model.speedMaximum,cfg.model.lateralVelocityMaximum);
    span=speed/cfg.outputFeedback.previewDecelerationMetersPerSecondSquared+cfg.outputFeedback.previewSettlingSeconds;
    capacity=max(2,ceil(span/cfg.controller.sampleTime));
end

function [value,normal,gradient,exitSteps]=localCompactMovingValue(x,target,item,start,cfg,remaining,kernel,wantGradient,extend)
    if nargin<9,extend=1;end
    certifyCoast=isfield(item,'coastProof') && item.coastProof;
    R=cfg.collision.encounterRangeMeters;h=cfg.controller.sampleTime;
    value=-R;normal=zeros(2,1);gradient=zeros(1,6);exitSteps=0;
    if isempty(target) || isequal(remaining,false),return;end
    node=round(start/h)+1;positionRadius=item.positionRadius;
    if ~isempty(item.egoTube),positionRadius=positionRadius+item.egoTube.position(node);end
    if isempty(item.motionLimits) && norm(x(1:2)-target(1:2))>R+positionRadius,return;end

    tail=item.terminalForecast;shape=[cfg.vehicle.length/2;cfg.vehicle.width/2;cfg.vehicle.rectangleOffset];
    margin=cfg.outputFeedback.clearanceMeters;exitSteps=Inf;
    [core,entryNormal,entryGradient]=localTerminalInvariant(x,1,node,item,shape,cfg,[],certifyCoast);
    if core<=cfg.outputFeedback.nlpTolerance && core<margin
        value=core;normal=entryNormal;gradient=entryGradient;return
    end
    % A finite neutral prefix proves membership only if it reaches a release
    % or an invariant component. Reaching the integration limit proves neither.
    count=size(tail.boxes,2)-1;
    commands=repmat(terminalSafeSet.continuationControl(cfg,true),1,count);
    parked=all(x(4:6)==0) && (isempty(item.egoTube) || ~any(item.egoTube.generator(4:6,:),'all'));
    nodes=node+(0:count);jacobians=[];bodyRadii=[];
    if parked
        states=repmat(x,1,count+1);
        if ~isempty(item.egoTube)
            lastPage=localTranslationPages(item.egoTube,numel(item.egoTube.position));
            prefix=localTranslationPages(item.egoTube,1:numel(item.egoTube.position));
            item.egoTube.translation=cat(3,prefix,repmat(lastPage,1,1,count));
            fields={'position','poseDisk','velocity','yaw','speed'};
            for f=1:numel(fields)
                field=fields{f};values=item.egoTube.(field);
                item.egoTube.(field)=[values,repmat(values(end),1,count)];
            end
        end
    else
        if count==kernel.capacity && ~any(commands,'all') && ~isempty(item.egoTube) && any(item.egoTube.generator(4:6,:),'all')
            [ends,dense,jacobians]=kernel.neutralRollout(x,item.parameters);
            ends=full(ends);dense=full(dense);jacobians=full(jacobians);
        else
            [dense,ends]=localCompactHeldFlow(kernel,x,commands,item.parameters,[]);
        end
        states=[x,ends];
        [item,jacobians,bodyRadii]=localEgoForecast(item,states,commands,kernel,jacobians);
    end
    centers=tail.centers;boxes=tail.boxes;
    limit=R;
    if isempty(tail.bounds),limit=limit+item.positionRadius;end
    if ~isempty(item.egoTube),limit=limit+item.egoTube.position(nodes);end
    ranges=predictiveSafetyGeometry.targetEnvelopeRange(states,tail.rangePose,centers);
    outside=find(ranges>limit,1);
    if isempty(outside),last=count+1;else,last=outside;exitSteps=last-1;end
    % The overlap at entry has already been checked with the inherited boxes.
    % Beyond that overlap use the same persistent motion from the observer root.
    item.cover=[];item.observedFootprint=[];
    [gap,dg]=localCompactNodeGap(item,states(:,1:last),boxes(:,1:last),nodes(1:last),shape);
    if last==1,value=margin-gap(1);normal=dg(1:2,1);gradient(1:3)=-dg(:,1).';return;end
    inputs=commands(:,1:last-1);K=kernel.validationSubsteps;
    if parked
        domain=-Inf(1,last-1);defined=true;
    else
        [domain,defined,index,ds]=localCompactModelDomain([x,dense(:,1:K*(last-1))],inputs,cfg,K);
    end
    [loss,side,detail]=localSweptStages(item,states(:,1:last),boxes(:,1:last),nodes(1:last),gap,shape,cfg,inputs);
    domain(domain<=0)=-Inf;
    if ~defined,domain=max(domain,2*cfg.outputFeedback.nlpTolerance);end
    prefix=cummax(max(loss,domain));
    [release,releaseNormal]=localTerminalRelease(states(:,1:last),tail.rangePose(:,1:last),centers(:,1:last),limit,cfg);
    discharge=release(2:end);
    lastCore=Inf;
    if isempty(outside)
        [lastCore,lastNormal,lastGradient]=localTerminalInvariant(states(:,last),last,nodes(last),item,shape,cfg,[],certifyCoast);
        % A safe prefix can still end inside the encounter. The distance to
        % a time-varying outer set need not increase monotonically before an
        % exit, including along a previously accepted neutral continuation.
        % Only extend a second clear block when its speed decrease can
        % reach the low-speed invariant component in the next block.
        low=cfg.model.kinematicSpeedRange(1);
        approaching=extend==0 && certifyCoast && states(4,last)>low && ...
            states(4,last)-low<=x(4)-states(4,last);
        if (extend>0 || approaching) && all(prefix<=cfg.outputFeedback.nlpTolerance & prefix<margin) && ...
                lastCore>cfg.outputFeedback.nlpTolerance
            item.terminalForecast=localTerminalForecast(tail.root,tail.bounds,tail.motion,nodes(last)-2,cfg,tail.age);
            nextTime=(nodes(last)-1)*h;q=localCompactTargetNodes(item.target,nextTime);
            [extra,n,g,steps]=localCompactMovingValue(states(:,last),q,item,nextTime,cfg,true,kernel,wantGradient,extend-1);
            if extra<lastCore
                lastCore=extra;lastNormal=n;lastGradient=g;
                if isfinite(steps),exitSteps=last-1+steps;end
            end
        end
        discharge(end)=min(discharge(end),lastCore);
    else
        discharge(end)=-Inf;
    end
    % A neutral continuation may enter the invariant set before the
    % forecast ends. When an enclosure later loses clearance, test handoff
    % at the last safe prefix using the body uncertainty at that same time.
    join=[];joinValue=Inf;
    if min(max(discharge,prefix))>cfg.outputFeedback.nlpTolerance
        good=find(prefix<=cfg.outputFeedback.nlpTolerance & prefix<margin,1,'last');
        if ~isempty(good) && good<numel(prefix)
            join=good+1;body=[];
            if ~isempty(bodyRadii),body=bodyRadii(:,good);end
            [joinValue,joinNormal,joinGradient]=localTerminalInvariant(states(:,join), ...
                join,nodes(join),item,shape,cfg,body,certifyCoast);
            discharge(good)=min(discharge(good),joinValue);
        end
    end
    [value,at]=min(max(discharge,prefix));row=zeros(1,6);after=zeros(1,6);
    useJoin=~isempty(join) && at+1==join && joinValue<=release(join);
    if useJoin,exitSteps=Inf;end
    if discharge(at)>prefix(at)
        k=at+1;
        if useJoin
            normal=joinNormal;row=joinGradient;
        elseif isempty(outside) && k==last && lastCore<=release(k)
            normal=lastNormal;row=lastGradient;
        else
            normal=releaseNormal(:,k);row(1:2)=-normal.';
        end
    else
        [physical,k]=max(domain(1:at));[clearance,stage]=max(loss(1:at));
        if physical>clearance
            [~,jac]=kernel.sensitivity(states(:,k),inputs(:,k),item.parameters,index(k));
            row=ds(:,k).'*full(jac(:,1:6));
        elseif side(stage)>0
            k=stage+side(stage)-1;row(1:3)=-dg(:,k).';normal=-row(1:2).';
        else
            k=stage;j=find(detail(1,:)==k,1);
            interval=detail(:,j);interval(1)=1;
            row=localSweepGradient(interval,1,states(:,k:k+1),cat(3,eye(6),zeros(6)),item,(nodes(k)-1)*h).';
            after(1:3)=-detail(5:7,j).';normal=-(row(1:2)+after(1:2)).';
        end
    end
    if core<=value,value=core;gradient=entryGradient;normal=entryNormal;exitSteps=Inf;return;end
    if ~wantGradient,return;end
    if parked && (any(after) || k>1)
        % The neutral rest reset has J=[I B; 0 0], hence J^m=J for m>=1.
        J=full(kernel.stateJacobian(x,commands(:,1),item.parameters));
        row=row+after*J;if k>1,row=row*J;end
    else
        if any(after),row=row+after*full(kernel.stateJacobian(states(:,k),commands(:,k),item.parameters));end
        if k>1 && isempty(jacobians)
            jacobians=full(kernel.stateJacobian(states(:,1:k-1),commands(:,1:k-1),repmat(item.parameters,1,k-1)));
        end
        for m=k-1:-1:1,row=row*jacobians(:,6*m-5:6*m);end
    end
    gradient=row;

end

function [cost,normal]=localTerminalRelease(states,boxes,centers,limit,cfg)
    % Signed distance to the reference-point enclosure supplies an outward
    % derivative even inside it. Only a strictly outside node proves release.
    c=cos(boxes(3,:));s=sin(boxes(3,:));delta=states(1:2,:)-boxes(1:2,:);
    body=[c.*delta(1,:)+s.*delta(2,:);-s.*delta(1,:)+c.*delta(2,:)];
    middle=(centers([2,4],:)+centers([1,3],:))/2;
    half=(centers([2,4],:)-centers([1,3],:))/2;
    local=abs(body-middle)-half;offset=max(local,0);
    [face,axis]=max(local,[],1);
    distance=vecnorm(offset)+min(0,face);
    if ~isscalar(limit),limit=limit(1:numel(distance));end
    cost=max(2*cfg.outputFeedback.nlpTolerance,limit-distance);
    inside=find(face<=0);
    offset(sub2ind(size(offset),axis(inside),inside))=1;
    side=sign(body-middle);side(side==0)=1;
    d=side.*offset./max(vecnorm(offset),realmin);
    normal=[c.*d(1,:)-s.*d(2,:);s.*d(1,:)+c.*d(2,:)];
end

function [value,normal,gradient]=localTerminalInvariant(x,j,node,item,shape,cfg,bodyError,certifyCoast)
    value=Inf;normal=zeros(2,1);gradient=zeros(1,6);
    tail=item.terminalForecast;box=tail.boxes(:,j);tube=item.egoTube;
    margin=cfg.outputFeedback.clearanceMeters;
    if isempty(bodyError)
        if isempty(tube),bodyError=zeros(3,1);else,bodyError=sum(abs(tube.generator(4:6,:)),2);end
    end
    yaw=0;
    if ~isempty(tube)
        yaw=tube.yaw(node);
        box=localEgoPaddedBoxes(box,node,tube);
    end
    speed=abs(x(4:6))+bodyError;
    % In the pure low-speed mode lateral velocity and yaw rate decay
    % exponentially. Passive load dissipates the longitudinal travel,
    % including the v_y*r coupling, under the committed neutral command.
    lag=cfg.model.kinematicLagSeconds;low=cfg.model.kinematicSpeedRange(1);
    load=cfg.roadLoad;rate=cfg.vehicle.gravity*load.rollingCoefficient*tanh(low/load.rollingTransitionSpeed)/max(low,realmin);
    reserve=speed(1)+lag*speed(2)*speed(3)/2;
    if reserve<=low && rate>0
        arm=norm(shape(3:4))+norm(shape(1:2));angle=min(pi,lag*speed(3));
        egoTravel=reserve/rate+lag*speed(2)+2*arm*sin(angle/2);
        if isfinite(tail.travel(j))
            [gap,g]=predictiveSafetyGeometry.rectangleClearance(x(1:3),box,shape);
            value=margin-gap+tail.travel(j)+egoTravel;
            normal=g(1:2);gradient(1:3)=-g.';
        end
        if ~tail.stopped(j)
            pad=item.positionRadius;
            if ~isempty(tube),pad=pad+tube.position(node)+tube.poseDisk(node);end
            [gap,g]=terminalSafeSet.orbitClearance(x(1:3),shape,tail.orbit);
            v=margin-gap+pad+egoTravel;
            if v<value,value=v;normal=g(1:2)/max(realmin,norm(g(1:2)));gradient(1:3)=-g.';end
        end
        gradient(4:6)=[sign(x(4))/rate,sign(x(5))*lag*(1+speed(3)/(2*rate)), ...
            sign(x(6))*lag*(speed(2)/(2*rate)+arm*cos(angle/2)*(angle<pi))];
    end
    if certifyCoast && reserve<=low && rate>0 && ~tail.stopped(j) && value>cfg.outputFeedback.nlpTolerance
        swept=terminalSafeSet.neutralCoastFootprint(x,shape,bodyError,yaw,cfg);
        pad=item.positionRadius;
        if ~isempty(tube),pad=pad+tube.position(node);end
        gap=terminalSafeSet.orbitClearance(x(1:3),swept,tail.orbit);
        if gap>=margin+pad
            [~,g]=terminalSafeSet.orbitClearance(x(1:3),swept,tail.orbit);
            value=margin+pad-gap;normal=g(1:2)/max(realmin,norm(g(1:2)));
            return
        end
    end
    if value>cfg.outputFeedback.nlpTolerance && (any(speed(2:3)>0) || yaw>0) ...
            && (tail.straight || isfinite(tail.travel(j)))
        [safe,n]=terminalSafeSet.rollingSeparation(x,shape,bodyError,yaw,item.parameters,box,tail,j,cfg);
        if safe
            % This additional membership test has a constant feasible row.
            value=-cfg.outputFeedback.nlpTolerance;normal=n;gradient=zeros(1,6);return
        end
    end
    if x(4)<0 || any(speed(2:3)>0),return;end
    parked=speed(1)==0;
    if certifyCoast && parked && tail.straight && ~tail.stopped(j) && value>0
        [gap,n,g]=terminalSafeSet.parkedStraightProjection(x(1:3),shape,box,tail.course,tail.courseWidth);
        if gap>=margin
            value=margin-gap;normal=n;gradient=[-g,0,0,0];return
        end
    end
    if parked && isempty(item.motionLimits) && ~tail.stopped(j)
        % Check the entire remaining target track. An exit between sensor
        % boundaries cannot establish an observable release.
        if ~isempty(tube),shape(1:2)=shape(1:2)+tube.position(node)+tube.poseDisk(node);end
        context=struct('range',Inf,'shape',shape);
        [gap,witness]=terminalSafeSet.parkedClearance(context,x(1:3),tail.boxes(:,j));
        [~,g]=predictiveSafetyGeometry.rectangleClearance(x(1:3),witness,shape);
        if margin-gap<value,value=margin-gap;normal=g(1:2);gradient=[-g.',0,0,0];end
        return
    end
    if tail.stopped(j) && yaw==0
        % A separating plane for the forward ray works at every coast speed.
        trial=x;if ~parked,trial(4)=1;end
        [v,n,g]=terminalSafeSet.separatingMotion(trial,box,[0;0],0,0,cfg);
        if v<value,value=v;normal=n;gradient=g;gradient(4)=0;end
        % For positive rolling resistance, integrate v/F_load(v). The
        % inequality v/tanh(v/v0) <= v+v0 bounds the entire coast distance.
        rate=cfg.vehicle.gravity*cfg.roadLoad.rollingCoefficient;
        if rate>0 && ~parked
            v0=cfg.roadLoad.rollingTransitionSpeed;
            travel=(speed(1)^2/2+v0*speed(1))/rate;
            sweptShape=shape;sweptShape([1,3])=sweptShape([1,3])+travel/2;
            [gap,g]=predictiveSafetyGeometry.rectangleClearance(x(1:3),box,sweptShape);
            if margin-gap<value
                normal=g(1:2);value=margin-gap;gradient=[-g.',0,0,0];
                gradient(4)=-min(0,normal.'*predictiveSafetyGeometry.direction(x(3)))*(speed(1)+v0)/rate;
            end
        end
        return
    end
    if ~tail.straight,return;end
    % For straight motion with passive ego load, bound every future
    % projected velocity, including the target's possible absorbing stop.
    [gap,g]=predictiveSafetyGeometry.rectangleClearance(x(1:3),box,shape);
    n=g(1:2);ego=terminalSafeSet.velocitySector(0,speed(1),x(3),yaw);
    unit=terminalSafeSet.velocitySector(1,1,tail.course,tail.courseWidth);
    ct=terminalSafeSet.velocitySupport(unit,n);
    if ct>0,vt=ct*tail.maxSpeed(j);else,vt=ct*tail.minSpeed(j);end
    if -terminalSafeSet.velocitySupport(ego,-n)>=vt && margin-gap<value
        value=margin-gap;normal=n;gradient=[-g.',0,0,0];
    end
end

function members=localCacheTargetGrid(members,count,h)
    % Driving nodes and one neutral bridge share one inertial target clock.
    for k=1:numel(members)
        members(k).targetGrid=[];
        if ~isempty(members(k).target)
            members(k).targetGrid=localCompactTargetNodes(members(k).target,(0:count+1)*h);
        end
    end
end

function q=localTargetGridNodes(item,nodes,h)
    if isfield(item,'targetGrid') && size(item.targetGrid,2)>=max(nodes)
        q=item.targetGrid(:,nodes);
    else
        q=localCompactTargetNodes(item.target,(nodes-1)*h);
    end
end

function q=localCompactTargetNodes(target,times)
    if target(4)==0,q=repmat(target,1,numel(times));
    else,q=predictiveSafetyGeometry.predictTarget(target,times);end
end

function traces=localPublishObserverMotion(traces,members)
    % Publish the target point forecast in the accepted trace. The robust
    % footprint can be centered on a different course and speed.
    for j=1:numel(traces)
        if isempty(traces{j}),continue;end
        traces{j}=rmfield(traces{j},{'stateJacobians','inheritedSlackHolds'});
        if isempty(members(j).observerMotion),continue;end
        root=members(j).target;root(3:6)=members(j).observerMotion;
        traces{j}.targets=localCompactTargetNodes(root,traces{j}.collisionTimes);
    end
end

function [value,defined,index,stateGradient,inputGradient]=localCompactModelDomain(states,inputs,cfg,K)
    % The numerical Fiala guard must not become an accepted model extension.
    % Above the pure kinematic branch, front-wheel longitudinal velocity must
    % be positive (equivalent to |alpha_f|<pi/2 for the steering domain).
    % Check both sides of held-command jumps; no stability speed/rate cap is used.
    count=size(inputs,2);samples=(0:K).'+(0:count-1)*K+1;
    x=states(:,samples(:));u=repelem(inputs,1,K+1);c=cos(u(1,:));s=sin(u(1,:));
    lateral=x(5,:)+cfg.vehicle.lf*x(6,:);
    front=x(4,:).*c+lateral.*s;
    blend=x(4,:)-cfg.model.kinematicSpeedRange(1);
    defined=all(blend<=0 | front>0);
    if nargout<=2
        value=max(reshape(max(-x(4,:),min(blend,-front)),K+1,count),[],1);
        return
    end
    [v,branch]=max([-x(4,:);min(blend,-front)],[],1);
    [value,j]=max(reshape(v,K+1,count),[],1);index=j-1;
    if nargout<4,return;end
    selected=(0:count-1)*(K+1)+j;x=x(:,selected);u=u(:,selected);
    branch=branch(selected);c=c(selected);s=s(selected);lateral=lateral(selected);
    stateGradient=zeros(6,count);inputGradient=zeros(2,count);stateGradient(4,:)=-1;
    active=branch==2;low=active & blend(selected)<=-front(selected);
    stateGradient(4,low)=1;wheel=active & ~low;
    stateGradient(4,wheel)=-c(wheel);stateGradient(5,wheel)=-s(wheel);
    stateGradient(6,wheel)=-cfg.vehicle.lf*s(wheel);
    inputGradient(1,wheel)=x(4,wheel).*s(wheel)-lateral(wheel).*c(wheel);
end

function ready=localWarmIpopt(cfg,reference)
    % Compile and exercise the optimizer on a disposable numerical problem.
    % No plant, measurement contract or controller continuation is created.
    input=zeros(2,1);x=[0;0;0;cfg.referenceSpeed;0;0];
    item=struct('ego',x,'parameters',ones(4,1),'sensorBias',zeros(7,1));
    item.target=[cfg.collision.encounterRangeMeters/2;cfg.vehicle.width+cfg.target.defaultWidth; ...
        0;0;0;0;cfg.target.rearAxleDistance;cfg.target.defaultLength/2;cfg.target.defaultWidth/2;0;0];
    stub=struct('position',x(1:2),'yaw',x(3),'speed',x(4),'lateralVelocity',x(5),'yawRate',x(6));
    [~,lane]=readControllerInputs(stub,[],reference,cfg);
    window=localOfWindow(item,0,cfg);
    holds=diff(localCompactBoundaries(window.horizonSteps,cfg,window.avoidanceSteps));
    item=localCompactPlanningMembers(item,cfg,sum(holds));
    item=localCacheTargetGrid(item,sum(holds),cfg.controller.sampleTime);
    request=struct('operation',"prepareStep",'block',struct('time',0,'heldInput',input), ...
        'reference',reference,'previousState',[]);
    [~,info]=localCondensedSolve(request,cfg,item,struct(),window,holds,lane,1,tic,0);
    ready=info.solver=="casadiIpoptCompactPcbf" && info.nlpAttempts>0;
end

function [result,info] = localEllipsoidStep(request,cfg)
% Independent covers. Only physical time, plant contract, target identity
% and applied input must match the stored plan. Never recenter its proof.
    block = request.block;
    previous = request.previousState;
    h = cfg.controller.sampleTime;
    % The last certified hold can transfer to a sensor-independent
    % neutral domain. Keep the last estimate timestamp distinct from time
    % in this absorbing control mode.
    tubePlan = ~isempty(previous) && isfield(previous.storedPlan,'gains');
    terminalTube = tubePlan && previous.storedPlan.first>=size(previous.storedPlan.originalInputs,2);
    neutral = terminalTube || (~isempty(previous) && isfield(previous.storedPlan.terminal,'neutral'));
    if neutral
        validateattributes(block.time,{'double'},{'scalar','real','finite'});
        validateattributes(block.heldInput,{'double'},{'size',[2 1],'real','finite'});
    else
        localOfValidateBlock(block,cfg);
        y = block.samples(end);
        assert(y.time==block.time && y.radarAvailable && ~cfg.controller.enforceRoadBoundaries, ...
            'ellipsoidPcbf:frame','A synchronized in-range position fix and supported road model are required.');
    end
    stored = [];
    if isempty(previous)
        assert(isscalar(block.samples),'ellipsoidPcbf:initial','Supply one admission reading.');
        prior = block.ellipsoidPrior;
        assert(isstruct(prior) && isscalar(prior) && isfield(prior,'contract'), ...
            'ellipsoidPcbf:prior','Supply an admission prior with its terminal contract.');
        contract = prior.contract;
        localCheckContract(contract,cfg);
        assert(all(isfield(prior,{'s','a','b','q','rs','ra','rb','rq'})) && ...
            ~isfield(block,'initialHypotheses') && ~isfield(block,'initialEgoState'), ...
            'ellipsoidPcbf:prior','Supply a single complete ellipsoid prior.');
        options = contract.observer;
        assert(options.sampleTime==h,'ellipsoidPcbf:period','Observer and control holds must match.');
        if isfield(options,'flow')
            assert(options.rearDistance==cfg.target.rearAxleDistance, ...
                'ellipsoidPcbf:contract','Target geometry differs from the design.');
        end
        options.rearDistance = cfg.target.rearAxleDistance;
        assert(options.allowStop,'ellipsoidPcbf:stop','The controller requires absorbing stop coverage.');
        observer = onlineNrmmTrackingRuntime("ellipsoidInitialize",y.time, ...
            [complex(y.relativePosition(1),y.relativePosition(2));prior.s;prior.a], ...
            [options.radarError;prior.rs;prior.ra], ...
            [complex(y.position(1),y.position(2));prior.b;prior.q], ...
            [options.positionError;prior.rb;prior.rq],options);
        budget = cfg.outputFeedback.initializationSolveSeconds;
    else
        lastTime = previous.observer.time;
        if isfield(previous,'neutralTime'),lastTime = previous.neutralTime;end
        compatible = previous.configuration;
        compatible.outputFeedback.maximumSolveSeconds = cfg.outputFeedback.maximumSolveSeconds;
        assert(previous.kind=="ellipsoidPcbf-v1" && isequaln(compatible,cfg) && ...
            isequaln(request.reference,previous.reference) && ~isfield(block,'ellipsoidPrior') && ...
            isequal(previous.appliedInput,block.heldInput) && abs(block.time-lastTime-h)<1e-10, ...
            'ellipsoidPcbf:continuation','The stored certificate does not match this interval.');
        contract = previous.contract;
        observer = previous.observer;
        plan = previous.storedPlan;
        predictive = isfield(plan.terminal,'envelope');
        if tubePlan
            checked = predictiveSafetyGeometry.tubeReadout(plan,observer.x);
            expected = plan.terminal.input;
            if ~isempty(checked.inputs),expected = checked.inputs(:,1);end
            assert(isequal(checked.inputs,plan.inputs) && plan.terminal.valid && ...
                size(plan.density,1)==size(plan.originalInputs,2)-plan.first+1, ...
                'ellipsoidPcbf:continuation','Invalid stored tube or handoff.');
        elseif isfield(previous,'neutralTime')
            expected = plan.terminal.neutral.input;
        elseif predictive && plan.terminal.lastCell>0
            expected = plan.terminal.law.actions(:,plan.terminal.lastCell);
        elseif ~isempty(plan.inputs)
            expected = plan.inputs(:,1);
        elseif isfield(plan.terminal,'law')
            expected = plan.terminal.law.actions(:,plan.terminal.lastCell);
        else
            expected = plan.terminal.input;
        end
        if tubePlan
            consistent = plan.first>=1 && abs(plan.times(plan.first)-observer.time)<1e-9;
            if isfield(previous,'neutralTime'),consistent = isempty(plan.inputs);end
        elseif predictive && ~isfield(previous,'neutralTime')
            depth = numel(plan.terminal.envelope);
            if plan.terminal.lastCell>0
                depth = plan.terminal.rank(plan.terminal.lastCell);
                if neutral,depth = 1;end
            else
                expected = plan.originalInputs;
            end
            consistent = size(plan.density,1)==depth && isequal(plan.inputs,expected);
        else
            consistent = isequal(plan.originalInputs(:,plan.first:end),plan.inputs) && ...
                size(plan.density,1)==size(plan.inputs,2);
        end
        assert(isequal(expected,block.heldInput) && consistent, ...
            'ellipsoidPcbf:continuation','Stored inputs and executed prefix disagree.');
        if neutral
            if terminalTube
                witness = plan.terminal;
                plan.first = numel(plan.times);
                plan.inputs = zeros(2,0);
                plan.density = plan.density([],:);
                previous.storedPlan = plan;
                previous.pcbfValue = 0;
            else
                witness = plan.terminal.neutral;
            end
            assert(witness.valid,'ellipsoidPcbf:neutral','Missing neutral membership witness.');
            if predictive
                plan.inputs = zeros(2,0);
                plan.first = 2;
                plan.density = zeros(0,2);
                previous.storedPlan = plan;
                previous.pcbfValue = 0;
            end
            previous.neutralTime = block.time;
            previous.appliedInput = witness.input;
            info = struct('source',"terminalNeutral",'status',"retained",'area',0, ...
                'peak',0,'pcbfValue',0,'certificate',plan);
            result = struct('command',witness.input,'inputs',witness.input, ...
                'state',previous,'prediction',info);
            return
        end
        frame = y;
        frame.durations = diff([observer.time,block.samples.time]);
        frame.yawRate = [block.samples.yawRate];
        frame.acceleration = [block.samples.acceleration];
        if isfield(observer.cfg,'flow')
            assert(all([block.samples.radarAvailable]),'ellipsoidPcbf:frame', ...
                'The continuous reconstruction needs every synchronized radar fix.');
            if isfield(block.samples,'radarPositionErrorMeters')
                assert(all([block.samples.radarPositionErrorMeters]<=observer.cfg.radarError), ...
                    'ellipsoidPcbf:noise','A radar fix exceeds the design bound.');
            end
            frame.fixes = [[block.samples.position];[block.samples.relativePosition]];
            frame.tire = localTireContract(block.heldInput,contract.parameterRadius,cfg);
        end
        observer = onlineNrmmTrackingRuntime("ellipsoidStep",observer,frame);
        if tubePlan
            plan.first = plan.first+1;
            plan.density = plan.density(2:end,:);
            plan.gyroAngle = plan.gyroAngle+sum(frame.durations.*frame.yawRate);
            stored = predictiveSafetyGeometry.tubeReadout(plan,observer.x);
            % A correction outside the retained bound signals incompatible
            % sensor or model assumptions. Never silently saturate it.
            j = stored.first;
            margin = stored.tube.steps(j).inputMargin;
            command = stored.inputs(:,1);
            rate = h*[cfg.outputFeedback.steeringRateMaximum;cfg.model.brakingRatioRateMaximum];
            assert(all(abs(command-stored.originalInputs(:,j))<=margin) && ...
                all(abs(command-block.heldInput)<=rate),'tubePcbf:readout', ...
                'The measured correction or its transition exceeds the retained bound.');
        else
            stored = predictiveSafetyGeometry.ellipsoidSuffix(plan,observer,y.yawRate,block.heldInput);
        end
        budget = cfg.outputFeedback.maximumSolveSeconds;
    end
    if isfield(y,'radarPositionErrorMeters') && ~isempty(y.radarPositionErrorMeters)
        assert(y.radarPositionErrorMeters<=observer.cfg.radarError, ...
            'ellipsoidPcbf:noise','Radar error exceeds the observer contract.');
    end
    best = stored;
    info = struct('solver',"casadiIpoptEllipsoidPcbf",'source',"suffix",'status',"deadline");
    if tubePlan,info.solver = "casadiIpoptTubePcbf";end
    if ~isempty(stored) && isfield(stored.terminal,'envelope')
        info.source = "feedbackBranch";
    end
    atHandoff = ~isempty(stored) && isfield(stored.terminal,'envelope') && ...
        stored.terminal.rank(stored.terminal.lastCell)<=stored.terminal.seedDepth;
    if isempty(stored) || (~atHandoff && ~isempty(stored.inputs) && toc(request.callTimer)<budget)
        try
            data = localEllipsoidData(observer,y.yawRate,contract,cfg,request);
            if isfield(observer.cfg,'flow')
                info.solver = "casadiIpoptTubePcbf";
                [fresh,info.status] = localTubeSearch(data,cfg,request.callTimer,budget);
                if ~isempty(fresh) && (isempty(best) || (toc(request.callTimer)<budget && ...
                        predictiveSafetyGeometry.ellipsoidBetter(fresh,best,data.nominal,cfg)))
                    best = fresh;
                    info.source = "fresh";
                end
            else
                % The separately requested sampled comparator has a distinct
                % error contract. Its gain table cannot use the flow bound.
                if ~isempty(stored)
                    data.guide(:,1:size(stored.inputs,2)) = stored.inputs;
                end
                [proposal,angles,info.status] = localEllipsoidSearch(data,cfg, ...
                    budget-toc(request.callTimer));
                if isempty(stored) || toc(request.callTimer)<budget
                    for candidate = {data.guide,proposal}
                        inputs = candidate{1};
                        if isempty(inputs),continue;end
                        fresh = localEllipsoidCertificate(data,inputs,angles,cfg);
                        if isempty(fresh),continue;end
                        if isfield(fresh.terminal,'lossByDepth')
                            % Finite table diagnostic across fresh roots only.
                            losses = fresh.terminal.lossByDepth;
                            if isfield(info,'lossByDepth'),losses = min(losses,info.lossByDepth);end
                            info.lossByDepth = losses;
                        end
                        if isempty(best) || predictiveSafetyGeometry.ellipsoidBetter(fresh,best,data.nominal,cfg)
                            best = fresh;
                            info.source = "fresh";
                        end
                    end
                end
            end
        catch exception
            if isempty(best),rethrow(exception);end
            info.status = "retained after "+string(exception.identifier);
            info.detail = exception.message;
        end
    end
    assert(~isempty(best),'ellipsoidPcbf:noCertificate', ...
        'No complete maneuver including an invariant terminal handoff was certified.');
    [meanSum,peak] = predictiveSafetyGeometry.planCost(best);
    area = h*meanSum;
    margin = cfg.outputFeedback.clearanceMeters;
    score = area+h*cfg.controller.maximumHorizonSteps*margin*(peak>=margin);
    commands = best.inputs;
    if isempty(commands)
        if isfield(best.terminal,'law')
            [commands,best.terminal] = terminalSafeSet.feedbackCommand( ...
                best.terminal,observer,y.yawRate,block.heldInput);
            info.source = "terminalFeedback";
        else
            commands = best.terminal.input;
            info.source = "terminal";
        end
    end
    info.area = area;
    info.peak = peak;
    info.pcbfValue = score;
    info.certificate = best;
    state = struct('kind',"ellipsoidPcbf-v1",'configuration',cfg,'contract',contract, ...
        'observer',observer,'storedPlan',best,'appliedInput',commands(:,1), ...
        'reference',request.reference,'pcbfValue',score);
    result = struct('command',commands(:,1),'inputs',commands,'state',state,'prediction',info);
end

function model = localTireContract(input,radius,cfg)
    tire = nonlinearBicycleModel.tireParameters(cfg);
    force = tire.longitudinalForceScale;
    ratio = abs(input(2));
    model = struct('mass',cfg.vehicle.m,'lf',cfg.vehicle.lf,'lr',cfg.vehicle.lr, ...
        'sideslip',cfg.model.sideslipMaximum,'steer',input(1), ...
        'minimum',max(cfg.model.scheduleSpeedFloor,cfg.model.kinematicSpeedRange(2)), ...
        'front',ratio*force(1)*(1+radius(3)), ...
        'capacity',sqrt(1-ratio^2)*force(2)*(1-radius(4)), ...
        'stiffness',tire.corneringStiffness(2)*(1-radius(2)));
end

function localCheckContract(c,cfg)
    assert(isstruct(c) && isscalar(c) && all(isfield(c, ...
        {'steps','parameterRadius','terminalDomain','normal'})), ...
        'ellipsoidPcbf:contract','Incomplete terminal contract.');
    validateattributes(c.steps,{'double'},{'scalar','integer','nonnegative','<=',cfg.controller.maximumHorizonSteps});
    validateattributes(c.parameterRadius,{'double'},{'size',[4 1],'real','finite','nonnegative','<',1});
    validateattributes(c.terminalDomain,{'double'},{'size',[4 2],'real','finite'});
    validateattributes(c.normal,{'double'},{'size',[2 1],'real','finite'});
    if isfield(c,'observer') && isfield(c.observer,'flow')
        assert(~isfield(c,'feedback'),'tubePcbf:contract', ...
            'Continuous feedback uses tube.gains and a neutral handoff.');
        localTubeOptions(c);
    else
        assert(c.steps>0 && ~isfield(c,'tube'),'tubePcbf:contract', ...
            'The sampled comparator requires a positive prefix without a continuous tube.');
    end
    if isfield(c,'feedback') && isfield(c.feedback,'maxLoss')
        assert(isfield(c.feedback,'neutral'),'ellipsoidPcbf:layers', ...
            'Predictive feedback requires a neutral successor certificate.');
        validateattributes(c.feedback.maxLoss,{'double'},{'scalar','real','finite','nonnegative'});
    end
    if isfield(c,'directionalHandoff')
        a = c.directionalHandoff;
        validateattributes(a,{'double'},{'vector','numel',5,'real','finite'});
        assert(all(a([1:3 5])>=0) && a(5)<pi/2 && ~isfield(c,'arcHandoff') && ...
            isfield(c.observer,'flow') && ~isfield(c,'egoTransient') && ...
            (~isfield(c,'egoSlope') || isequal(c.egoSlope,0)), ...
            'tubePcbf:contract','Select one valid spatial handoff contract.');
    elseif ~isfield(c,'arcHandoff') && (~isfield(c,'feedback') || isfield(c.feedback,'neutral'))
        validateattributes(c.egoSupport,{'double'},{'scalar','real','finite','nonnegative'});
    end
    if isfield(c,'arcHandoff')
        validateattributes(c.arcHandoff,{'double'},{'vector','numel',2,'real','finite','positive'});
        assert(isfield(c.observer,'flow') && ~isfield(c,'egoTransient') && ...
            (~isfield(c,'egoSlope') || isequal(c.egoSlope,0)), ...
            'tubePcbf:contract','Arc handoff requires a fixed ego reach disk.');
    end
    if isfield(c,'egoTransient')
        validateattributes(c.egoTransient,{'double'},{'vector','numel',2,'real','finite','positive'});
        assert(isfield(c.observer,'flow') && c.egoTransient(1)<=c.egoSupport, ...
            'tubePcbf:contract','A transient needs a continuous tube and a valid entry support.');
    end
    assert(isfinite(norm(c.normal)) && norm(c.normal)>0 && all(c.terminalDomain(:,1)<=c.terminalDomain(:,2)), ...
        'ellipsoidPcbf:contract','Invalid terminal continuation contract.');
    assert(isfield(c,'observer') && isstruct(c.observer) && ...
        (isfield(c.observer,'flow') || isfield(c.observer,'radar')), ...
        'ellipsoidPcbf:contract','Supply a prepared observer design.');
    limits = [c.observer.positionError;c.observer.accelerationError; ...
        c.observer.yawRateError;c.observer.radarError];
    assert(all(limits>=cfg.outputFeedback.noiseBounds), ...
        'ellipsoidPcbf:noise','Include all sensor, residual bias and IMU hold errors.');
end

function data = localEllipsoidData(state,yawRate,c,cfg,request)
    o = onlineNrmmTrackingRuntime("ellipsoidOutput",state);
    count = c.steps;
    data.branching = isfield(c,'feedback') && isfield(c.feedback,'maxLoss');
    if data.branching,count = 1;end
    data.time = (0:count)*cfg.controller.sampleTime;
    data.target = predictiveSafetyGeometry.ellipsoidForecast(state,data.time);
    data.initial = [zeros(3,1);real(o.v);imag(o.v);yawRate];
    data.previous = request.block.heldInput;
    data.observer = state;
    data.contract = c;
    data.shapes = [cfg.vehicle.length/2 cfg.target.defaultLength/2; ...
        cfg.vehicle.width/2 cfg.target.defaultWidth/2;cfg.vehicle.rectangleOffset(:) zeros(2,1)];
    if count==0
        data.nominal = zeros(2,0);
        data.guide = data.nominal;
        return
    end
    % One fixed cruise reference, independent of the solver trajectory.
    path = request.reference;
    if isempty(path),path = [-1000 0;1000 0];end
    ego = [real(o.egoPosition);imag(o.egoPosition);angle(o.heading);data.initial(4:6)];
    stub = struct('position',ego(1:2),'yaw',ego(3),'speed',ego(4), ...
        'lateralVelocity',ego(5),'yawRate',ego(6));
    [~,lane] = readControllerInputs(stub,[],path,cfg);
    item = struct('ego',ego,'target',[],'cover',[]);
    data.nominal = localCompactSeed(item,data.previous,ones(1,count),lane,cfg);
    % Single avoidance seed in decision coordinates.
    data.guide = data.nominal;
    x = data.initial;
    last = data.previous;
    for j = 1:count
        t = data.target;
        center = t.center(j)+data.time(j)*o.v;
        target = [real(center);imag(center);t.yaw(j);mean(t.speed(:,j)); ...
            mean(t.acceleration);mean(o.sideslip);cfg.target.rearAxleDistance;data.shapes(:,2)];
        if ~o.resolved,target(6) = 0;end
        [acceleration,~] = predictiveSafetyGeometry.velocityObstacleField( ...
            x,target,cfg,zeros(2,1),t.radius(j),[]);
        desired = nonlinearBicycleModel.accelerationGuidance(x,acceleration,last,cfg,1,true,true);
        last = localCompactRateLimit(desired,last,1,cfg);
        data.guide(:,j) = last;
        x = nonlinearBicycleModel.sample(x,last,cfg);
    end
end

function [inputs,angles,status] = localEllipsoidSearch(data,cfg,seconds)
% Single-shooting proposal. Optimize continuous separation directions.
% Only the subsequent enclosure replay may admit a proposal.
    import casadi.*
    count = numel(data.time)-1;
    inputs = [];
    tube = data.target;
    angles = angle(tube.center(1:count));
    status = "deadline";
    if seconds<=0,return;end
    h = cfg.controller.sampleTime;
    u = SX.sym('u',2,count);
    theta = SX.sym('theta',1,count);
    slack = SX.sym('slack',2,count);
    x = data.initial;
    constraints = cell(1,count);
    rate = h*[cfg.outputFeedback.steeringRateMaximum;cfg.model.brakingRatioRateMaximum];
    for j = 1:count
        next = nonlinearBicycleModel.symbolicSensorFlow(x,u(:,j),ones(4,1),cfg,h,false);
        n = [cos(theta(j));sin(theta(j))];
        endpoints = [x,next];
        rows = cell(2,1);
        for m = 1:2
            k = j+m-1;
            center = tube.center(k);
            offset = [real(center);imag(center)]+data.time(k)*data.initial(4:5)-endpoints(1:2,m);
            ego = endpoints(3,m);
            support = data.shapes(1:2,1).'*abs([cos(theta(j)-ego);sin(theta(j)-ego)]) ...
                +data.shapes(1:2,2).'*abs([cos(theta(j)-tube.yaw(k));sin(theta(j)-tube.yaw(k))]);
            rows{m} = n.'*offset-support-tube.radius(k)+slack(m,j)-cfg.outputFeedback.clearanceMeters;
        end
        constraints{j} = vertcat(rows{:});
        x = next;
    end
    change = [u(:,1)-data.previous,u(:,2:end)-u(:,1:end-1)];
    if ~isfield(data.contract,'feedback'),change = [change,-u(:,end)];end
    limits = repmat(rate,1,size(change,2));
    [lo,hi] = nonlinearBicycleModel.inputBounds(cfg);
    hi(1) = cfg.outputFeedback.steeringMaximum;
    lo(1) = -hi(1);
    variables = [u(:);theta(:);slack(:)];
    % Necessary handoff-domain conditions guide the nominal search.
    % Acceptance still requires the full terminal image and infinite tail.
    domain = data.contract.terminalDomain;
    % The first feedback boundary need not be a neutral handoff.
    if data.branching,domain = repmat([-Inf Inf],4,1);end
    problem = struct('x',variables,'f',h*sum(slack(:))/2, ...
        'g',[vertcat(constraints{:});change(:);x(3:6)]);
    options = struct('print_time',false,'error_on_fail',false, ...
        'ipopt',struct('sb','yes','print_level',0,'max_iter',cfg.outputFeedback.nlpMaximumIterations, ...
        'tol',cfg.outputFeedback.nlpTolerance));
    if isfinite(seconds),options.ipopt.max_wall_time = seconds;end
    solver = nlpsol('ellipsoid_pcbf','ipopt',problem,options);
    % Try the separated class first. Replay determines actual membership.
    for cap = [cfg.outputFeedback.clearanceMeters*(1-1e-6),Inf]
        solution = solver('x0',[data.guide(:);angles(:);zeros(2*count,1)], ...
            'lbx',[repmat(lo,count,1);-inf(count,1);zeros(2*count,1)], ...
            'ubx',[repmat(hi,count,1);inf(count,1);repmat(cap,2*count,1)], ...
            'lbg',[zeros(2*count,1);-limits(:);domain(:,1)], ...
            'ubg',[inf(2*count,1);limits(:);domain(:,2)]);
        stats = solver.stats();
        status = string(stats.return_status);
        if stats.success
            values = full(solution.x);
            inputs = reshape(values(1:2*count),2,count);
            angles = values(2*count+(1:count)).';
            return
        end
        if contains(lower(status),"time"),return;end
    end
end

function plan = localEllipsoidCertificate(data,inputs,angles,cfg)
    plan = [];
    count = size(inputs,2);
    h = cfg.controller.sampleTime;
    feedback = isfield(data.contract,'feedback');
    rate = h*[cfg.outputFeedback.steeringRateMaximum;cfg.model.brakingRatioRateMaximum];
    [lower,upper] = nonlinearBicycleModel.inputBounds(cfg);
    upper(1) = cfg.outputFeedback.steeringMaximum;
    lower(1) = -upper(1);
    commands = inputs;
    if ~feedback,commands = [inputs,terminalSafeSet.continuationControl(cfg,true)];end
    if any(~isfinite(commands) | commands<lower | commands>upper,'all') || ...
            any(abs(diff([data.previous,commands],1,2))>rate,'all')
        return
    end
    c = data.contract;
    observer = data.observer;
    o = onlineNrmmTrackingRuntime("ellipsoidOutput",observer);
    uncertainty = [0;0;0;o.rv;o.rv;observer.cfg.yawRateError];
    ego = nrmmSet(data.initial,diag(uncertainty));
    velocity = ego(4:5);
    parameters = nrmmSet(zeros(4,1),[zeros(4,6),diag(c.parameterRadius)]);
    tube = data.target;
    center = tube.center;
    positionRadius = tube.radius;
    yaw = [zeros(1,count+1);tube.yaw];
    spread = [zeros(1,count+1);tube.yawRadius];
    normals = [cos(angles);sin(angles)];
    density = zeros(count,2);
    entries = cell(1,count+1);
    entries{1} = ego;
    cornerRadius = vecnorm(data.shapes(1:2,:))+vecnorm(data.shapes(3:4,:));
    options = struct('maximumStep',min(0.005,h/cfg.outputFeedback.validationSubsteps));
    for i = 1:count
        command = nrmmSet(inputs(:,i));
        try
            motion = nrmmJointEnclosure("exactPlant",ego,command,parameters,cfg,h,options);
            [lo,hi] = bounds(motion.slab);
            maximum = max(abs(lo),abs(hi));
            % The continuous hold proof excludes a discrete ego rest reset.
            if ~terminalSafeSet.admissibleSlab(lo,hi,cfg)
                return
            end
            field = nrmmJointEnclosure("field",motion.slab,command,parameters,cfg);
        catch exception
            if startsWith(string(exception.identifier),["nrmmJointEnclosure:","nrmmSet:"])
                return
            end
            rethrow(exception)
        end
        ego = motion.endpoint;
        entries{i+1} = ego;
        % p_E(t)-t*v(0) encloses the entire acceleration integral,
        % retaining the initial shared velocity columns.
        integral = ego(1:2)-data.time(i+1)*velocity;
        center(i+1) = center(i+1)-complex(integral.center(1),integral.center(2));
        positionRadius(i+1) = positionRadius(i+1)+norm(radius(integral));
        yaw(1,i+1) = ego.center(3);
        spread(1,i+1) = radius(ego(3));
        [al,ah] = bounds(motion.acceleration);
        [rl,rh] = bounds(field(6));
        egoBound = norm(max(abs(al),abs(ah)))+cornerRadius(1)*(max(abs([rl,rh]))+maximum(6)^2);
        k = max(abs(tube.curvature));
        a = max(abs(tube.acceleration));
        v = max(tube.speed(2,i:i+1));
        targetBound = hypot(a,k*v^2)+cornerRadius(2)*(k*a+(k*v)^2);
        nodes = i:i+1;
        density(i,:) = predictiveSafetyGeometry.ellipsoidSegment(center(nodes), ...
            positionRadius(nodes),yaw(:,nodes),spread(:,nodes),data.shapes,normals(:,i), ...
            h,egoBound+targetBound,cfg.outputFeedback.clearanceMeters);
    end
    if any(~isfinite(density),'all'),return;end
    plan = struct('root',observer,'previous',data.previous,'originalInputs',inputs, ...
        'first',1,'entries',{entries},'times',observer.time+data.time, ...
        'forecast',tube,'center',center,'radius',positionRadius,'yaw',yaw,'spread',spread, ...
        'normals',normals,'inputs',inputs,'density',density, ...
        'scope',"conditional real-arithmetic enclosure, floating point unverified");
    if feedback
        plan.rootYawRate = data.initial(6);
        plan.terminal = terminalSafeSet.feedbackHandoff(plan,c,data.shapes,cfg);
        if data.branching && plan.terminal.valid
            plan.density = repmat(plan.terminal.envelope,1,2);
        end
    else
        plan.terminal = terminalSafeSet.ellipsoidHandoff(ego,tube,center(end),positionRadius(end), ...
            data.shapes,c,cfg);
    end
    if ~plan.terminal.valid,plan = [];end
end

function options = localTubeOptions(c)
    % These widths define a trial, never a clipping of the initial cover.
    m = c.steps;
    gain = [0 .005;.02 0]*[eye(2),c.observer.lambda*eye(2),zeros(2)];
    options = struct('stateWidth',[.04;.45;.12;.08],'inputWidth',[.01;.05], ...
        'fraction',.75,'gains',repmat(gain,1,1,m),'refineSupports',false, ...
        'linkDepth',2,'arcPartitions',0);
    if m>0,options.gains(:,:,1) = 0;end
    if isfield(c,'tube')
        assert(isstruct(c.tube) && isscalar(c.tube),'tubePcbf:contract','Expected one tube design.');
        for name = string(fieldnames(c.tube)).'
            assert(isfield(options,name),'tubePcbf:contract','Unknown tube field %s.',name);
            options.(name) = c.tube.(name);
        end
    end
    validateattributes(options.fraction,{'double'},{'real','finite','scalar','positive','<=',1});
    validateattributes(options.stateWidth,{'double'},{'real','finite','size',[4 1],'positive'});
    validateattributes(options.inputWidth,{'double'},{'real','finite','size',[2 1],'positive'});
    validateattributes(options.gains,{'double'},{'real','finite','size',[2 6 m]});
    validateattributes(options.linkDepth,{'double'},{'scalar','real','positive','integer','finite'});
    validateattributes(options.arcPartitions,{'double'},{'scalar','real','nonnegative','integer','finite'});
    validateattributes(options.refineSupports,{'logical'},{'scalar'});
    assert(m==0 || ~any(options.gains(:,:,1),'all'),'tubePcbf:gain','Fresh plans require a zero first gain.');
end

function [best,status] = localTubeSearch(data,cfg,timer,budget)
    % One propagation for the guide, peak LP, area LP and cruise QP.
    m = data.contract.steps;
    options = localTubeOptions(data.contract);
    p = localTubeRows(data,options,cfg);
    best = [];
    status = "terminal or operating bounds unavailable";
    if isempty(p),return;end
    seed = data.guide(:);
    cap = Inf;
    best = localTubeCandidate(p,seed,cap);
    if m==0
        status = "direct handoff";
        return
    end
    status = "deadline";
    if ~isempty(best),status = "verified guide only";end
    if toc(timer)>=budget,return;end
    % All inequality matrices include their right-hand side separately.
    n = 2*m;
    a = p.deficit(:,2:end);
    offset = p.deficit(:,1);
    peakRows = [p.hard zeros(size(p.hard,1),1);a -ones(4*m,1);zeros(1,n) -1];
    peakBound = [p.limit;-offset;0];
    guide = best;
    peak = [];
    initial = [seed;max([0;offset+a*seed])];
    [value,status] = localTubeOptimize(peakRows,peakBound,[zeros(n,1);1],initial, ...
        [],[],timer,budget,cfg);
    if ~isempty(value)
        peak = localTubeCandidate(p,value(1:n),Inf);
        if ~isempty(peak)
            if isempty(best)
                best = peak;
            else
                q = max(peak.density,[],'all');
                old = max(best.density,[],'all');
                if q<old || (q==old && predictiveSafetyGeometry.ellipsoidBetter(peak,best,data.nominal,cfg))
                    best = peak;
                end
            end
        end
    end
    if isempty(best),return;end
    q = max(best.density,[],'all');
    d = cfg.outputFeedback.clearanceMeters;
    if q<d
        cap = max(q,d-options.fraction*(d-q));
        if cap>=d,cap = q;end
    end
    % Keep the linear witness for the LP. Compare eligible candidates
    % by the actual stored quadratic score, including an uncapped guide.
    if ~isempty(guide) && all(guide.density<=cap,'all') && ...
            predictiveSafetyGeometry.ellipsoidBetter(guide,best,data.nominal,cfg)
        best = guide;
    end
    if ~isempty(peak) && all(peak.density<=cap,'all') && ...
            predictiveSafetyGeometry.ellipsoidBetter(peak,best,data.nominal,cfg)
        best = peak;
    end
    best.peakCap = cap;
    best.peakWitness = q;
    % A scalar per hold bounds all weighted subsets of the four deficits.
    faces = predictiveSafetyGeometry.tubeAreaRows(p.deficit);
    rows = [p.hard zeros(size(p.hard,1),m);faces(:,2:end) -repelem(eye(m),16,1)];
    bound = [p.limit;-faces(:,1)];
    if isfinite(cap)
        rows = [rows;a zeros(4*m,m)];
        bound = [bound;cap-offset];
    end
    cost = [zeros(n,1);ones(m,1)*cfg.controller.sampleTime];
    dimensions = [size(peakRows,2) size(rows,2) size(rows,2)];
    best.programSizes = dimensions;
    linear = best;
    for stage = 1:2
        if toc(timer)>=budget,return;end
        initial = [linear.originalInputs(:);predictiveSafetyGeometry.shortfallMean(linear.density)];
        reference = [];
        weights = [];
        if stage==2
            % The attained epigraph sum is an upper bound. A better iterate
            % can decrease it when the preceding LP stopped prematurely.
            rows = [rows;cost.'];
            bound = [bound;cost.'*initial];
            known = size(best.inputs,2);
            reference = reshape(data.nominal(:,1:known),[],1);
            weights = repmat([1/cfg.outputFeedback.steeringMaximum;1],known,1);
        end
        [value,last] = localTubeOptimize(rows,bound,cost,initial,reference,weights,timer,budget,cfg);
        status = status+" / "+last;
        if isempty(value),continue;end
        trial = localTubeCandidate(p,value(1:n),cap);
        if isempty(trial),continue;end
        if sum(predictiveSafetyGeometry.shortfallMean(trial.density))<sum(initial(n+1:end))
            linear = trial;
        end
        if predictiveSafetyGeometry.ellipsoidBetter(trial,best,data.nominal,cfg)
            best = trial;
            best.programSizes = dimensions;
            best.peakCap = cap;
            best.peakWitness = q;
        end
    end
end

function [value,status] = localTubeOptimize(rows,bound,cost,initial,reference,weights,timer,budget,cfg)
    % CasADi/IPOPT solves the affine LP or convex QP. All candidate
    % commands are checked independently of the termination code.
    value = [];
    status = "deadline";
    if toc(timer)>=budget,return;end
    v = casadi.SX.sym('tube',numel(initial),1);
    objective = cost.'*v;
    if ~isempty(reference)
        deviation = weights.*(v(1:numel(reference))-reference);
        objective = deviation.'*deviation;
    end
    problem = struct('x',v,'f',objective,'g',densify(sparse(rows)*v));
    options = struct('print_time',false,'error_on_fail',false, ...
        'ipopt',struct('sb','yes','print_level',0,'max_iter',cfg.outputFeedback.nlpMaximumIterations, ...
        'tol',cfg.outputFeedback.nlpTolerance,'bound_relax_factor',0));
    if isfinite(budget),options.ipopt.max_wall_time = max(eps,budget-toc(timer));end
    try
        solver = casadi.nlpsol('tubePcbf','ipopt',problem,options);
        if toc(timer)>=budget,return;end
        solution = solver('x0',initial,'ubg',bound,'lbg',-inf(size(bound)));
        stats = solver.stats();
    catch exception
        % An unsuccessful refinement must not erase a verified candidate.
        status = "solver error "+string(exception.message);
        return
    end
    status = string(stats.return_status);
    if toc(timer)<budget,value = full(solution.x);end
end


function plan = localTubeCandidate(p,v,cap)
    plan = [];
    if any(~isfinite(v)) || any(~(p.hard*v<=p.limit)),return;end
    controls = reshape(v,2,[]);
    nominal = p.initial;
    for i = 1:size(controls,2)
        step = p.steps(i);
        nominal(:,i+1) = step.phi*nominal(:,i)+step.gamma*controls(:,i)+step.bias;
    end
    % Replay hard and clearance rows in the original state coordinates.
    % Optimization epigraph variables are never used for the stored score.
    signed = zeros(size(controls,2),4);
    bend = zeros(size(controls,2),1);
    for i = 1:numel(p.steps)
        step = p.steps(i);
        if any(~(step.monitor*[nominal(:,i);controls(:,i)]<=step.room)),return;end
        gaps = p.blend*(nominal(1:2,i:i+1).'*step.normal)-step.padding;
        signed(i,:) = (p.design-gaps).';
        bend(i) = step.bend;
    end
    if any(~isfinite(nominal),'all') || any(~isfinite(signed) | signed>cap,'all'),return;end
    density = max(0,signed);
    for i = 1:numel(p.steps)
        step = p.steps(i);
        if ~isempty(step.joint)
            yaw = nominal(7,i:i+1).';
            bounds = step.joint.bounds+p.blend*(step.joint.slopes.*yaw);
            signed(i,:) = signed(i,:)+min(0,min(bounds,[],2)-step.padding).';
        end
    end
    sharp = predictiveSafetyGeometry.quadraticShortfall(signed,bend);
    if any(~isfinite([sharp.average;sharp.maximum])),return;end
    term = p.terminal;
    final = nominal(:,end);
    term.gap = min(term.axes.'*final(1:2)-term.padding);
    term.valid = term.gap>=p.design && all(final(7:10)-term.radius>=term.domain(:,1) & ...
        final(7:10)+term.radius<=term.domain(:,2));
    if isfield(term,'arcHandoff') || isfield(term,'directionalHandoff')
        % The range rows were checked with all hard inequalities above.
        term.gap = min(term.gap,p.design);
    end
    if ~term.valid,return;end
    plan = struct('times',p.times,'first',1,'gyroAngle',0,'originalInputs',controls, ...
        'nominal',nominal,'gains',p.gains,'density',density,'terminal',term, ...
        'tube',p,'sharp',sharp,'scope',"conditional real-arithmetic tube, floating point unverified");
    plan = predictiveSafetyGeometry.tubeReadout(plan,p.radar);
end

function p = localTubeRows(data,options,cfg)
    % Real state order: p(2), s(2), aC(2), relative yaw, vx, vy, yaw rate.
    % Column one of every nominal map is its constant term.
    state = data.observer;
    o = onlineNrmmTrackingRuntime("ellipsoidOutput",state);
    c = data.contract;
    m = c.steps;
    n = 2*m;
    h = cfg.controller.sampleTime;
    d = cfg.outputFeedback.clearanceMeters;
    sensor = state.cfg;
    range = min(sensor.rangeMax,cfg.collision.encounterRangeMeters);
    radar = reshape([real(state.x).';imag(state.x).'],[],1);
    initial = [radar;data.initial(3:6)];
    z = [initial zeros(10,n)];
    response = blkdiag(kron(chol(state.p,'lower'),eye(2)),zeros(1,0),o.rv*eye(2),sensor.yawRateError);
    widths = [6 2 1];
    rate = h*[cfg.outputFeedback.steeringRateMaximum;cfg.model.brakingRatioRateMaximum];
    [lo,hi] = nonlinearBicycleModel.inputBounds(cfg);
    hi(1) = cfg.outputFeedback.steeringMaximum;
    lo(1) = -hi(1);
    if isfield(c,'directionalHandoff')
        [axes,loss] = terminalSafeSet.directionalHandoff(data.target,data.shapes,c,d);
        if isempty(axes),p = [];return;end
        normal = c.normal/norm(c.normal);
        slope = 0;
        entrySupport = c.directionalHandoff(2);
        intercept = entrySupport;
    elseif isfield(c,'arcHandoff')
        normal = c.normal/norm(c.normal);
        slope = 0;
        loss = terminalSafeSet.arcHandoff(data.target,data.shapes,c,d);
        entrySupport = c.arcHandoff(1);
        intercept = entrySupport;
    else
        [normal,slope,loss,entrySupport] = terminalSafeSet.tubeNeutralPlane(data.target,data.shapes,c);
        intercept = c.egoSupport;
    end
    domain = c.terminalDomain;
    egoSupport = predictiveSafetyGeometry.rotationSupport(data.shapes(:,1), ...
        mean(domain(1,:)),diff(domain(1,:))/2,normal.');
    if any(~isfinite(loss)) || egoSupport>entrySupport || any(lo>0 | hi<0) || ...
            any(data.target.speed(2,:)>sensor.targetSpeedMax)
        p = [];
        return
    end
    hard = cell(m+1,1);
    blend = predictiveSafetyGeometry.tubeNodes();
    deficit = zeros(4*m,n+1);
    steps = cell(1,m);
    previous = [data.previous zeros(2,n)];
    oldResponse = zeros(2,sum(widths));
    reference = data.initial;
    leftYaw = [0 0];
    link = [];
    joint = [];
    arc = [];
    partitions = options.arcPartitions;
    if partitions>0 && o.resolved && all(data.target.speed(1,:)>0) && ...
            all(isfinite(o.parameterBox),'all')
        half = diff(o.parameterBox,1,2)/(2*partitions);
        centers = o.parameterBox(:,1)+half*(1:2:2*partitions);
        cells = centers(1,:)+1i*centers(2,:).';
        arc = struct('z',cells(:).','half',half,'initial',response, ...
            'w',o.w,'a',state.x(3),'vmax',sensor.targetSpeedMax);
        [arc.map,arc.error] = predictiveSafetyGeometry.arcMap(0,arc.z,arc.half);
    end
    if options.refineSupports
        joint = state;
        lastError = -response(1:6,:);
    end
    for i = 1:m
        % Append one six-dimensional radar ball and three phase-error disks.
        readout = response(1:6,:);
        if i>1
            time = (i-1)*h;
            design = sensor.flow.radar;
            tau = 1+exp(-design.alpha*time)*(state.tau-1);
            scale = sqrt(tau);
            if data.target.speed(1,i)<=0
                % One possible jump in the executable target extension.
                scale = scale+sensor.targetAccelerationMax*sqrt(design.w(3,3));
            end
            phase = min(2,time*sensor.yawRateError);
            radius = phase*[sensor.rangeMax;sensor.relativeSpeedMax;sensor.flow.lc];
            e = [scale*kron(chol(design.p,'lower'),eye(2)),kron(diag(radius),eye(2))];
            if options.refineSupports
                columns = size(readout,2)+(1:6);
                currentError = [zeros(size(readout)),e];
                if all(data.target.speed(1,1:i)>0)
                    history = link;
                    link = localReadoutLink(state,lastError,currentError,columns,time,h, ...
                        o.upcoming,i==2,steps{i-1});
                    link.previous = localLinkHistory(history,options.linkDepth-1);
                else
                    link = [];
                end
                lastError = currentError;
            end
            readout = [readout,e];
            widths = [widths 6 2 2 2];
            response(:,sum(widths)) = 0;
        end
        input = zeros(2,n+1);
        input(:,2*i:2*i+1) = eye(2);
        uResponse = options.gains(:,:,i)*readout;
        oldResponse(:,end+1:sum(widths)) = 0;
        slew = predictiveSafetyGeometry.tubeSupport(uResponse-oldResponse,widths,link);
        margin = predictiveSafetyGeometry.tubeSupport(uResponse,widths,link);
        [model,next] = localTubeField(reference,data.guide(:,i),options,c,cfg);
        [drift,mismatch,jump] = localTubeDrift(o,sensor,data.target,i,h);
        model.a(5:6,5:6) = [real(drift) -imag(drift);imag(drift) real(drift)];
        model.noise(5:6) = mismatch;
        [monitor,room,step] = localTubeMonitor(model,sensor,range,cfg,jump, ...
            response,uResponse,widths,i<m,link,options.refineSupports || ~isempty(arc));
        rows = [input;-input;input-previous;previous-input;monitor*[z;input]];
        limits = [min(hi,model.hi)-margin;-max(lo,model.lo)-margin;rate-slew;rate-slew;room];
        hard{i} = [rows(:,1)-limits,rows(:,2:end)];
        oldResponse = uResponse;
        previous = input;
        % An unrestricted signed-distance dual witness from the reference.
        center = data.target.center(i)+data.time(i)*o.v;
        target = [real(center);imag(center);data.target.yaw(i);zeros(4,1);data.shapes(:,2)];
        [~,gradient] = predictiveSafetyGeometry.rectangleClearanceNumeric( ...
            reference(1:3),target,data.shapes(:,1));
        axis = -gradient(1:2);
        if norm(axis)==0,axis = normal;end
        axis = axis/norm(axis);
        acceleration = localCornerBound(data,i,model,axis);
        zNext = step.phi*z+step.gamma*input;
        zNext(:,1) = zNext(:,1)+step.bias;
        nextResponse = [step.phi*response+step.gamma*uResponse,diag(step.error)];
        nextWidths = [widths ones(1,10)];
        % Interpolate first, then take the adverse support. Later residuals
        % have zero coefficients at the left knot. Keep corner labels fixed.
        adverse = [-axis.'*response(1:2,:),zeros(1,numel(step.error)); ...
            -axis.'*nextResponse(1:2,:)];
        % All contributing yaw intervals follow from hard rows. At a shared
        % knot use both regions and the yaw reachable within this hold.
        nextYaw = domain(1,:);
        if i<m,nextYaw = next(3)+[-1 1]*options.stateWidth(1);end
        yawRanges = [model.region(1,:);nextYaw;leftYaw+h*model.region(4,:)];
        rightYaw = [max(yawRanges(:,1)),min(yawRanges(:,2))];
        if rightYaw(1)>rightYaw(2)
            p = [];
            return
        end
        step.yaw = [leftYaw;rightYaw];
        leftYaw = rightYaw;
        egoCorners = zeros(2,4);
        targetCorners = zeros(2,4);
        for endpoint = 1:2
            k = i+endpoint-1;
            yaw = step.yaw(endpoint,:);
            [~,~,egoCorners(endpoint,:)] = predictiveSafetyGeometry.rotationSupport( ...
                data.shapes(:,1),mean(yaw),diff(yaw)/2,axis.');
            [~,~,targetCorners(endpoint,:)] = predictiveSafetyGeometry.rotationSupport( ...
                data.shapes(:,2),data.target.yaw(k),data.target.yawRadius(k),-axis.');
        end
        padding = predictiveSafetyGeometry.tubeClearance(adverse,nextWidths, ...
            egoCorners,targetCorners,acceleration*h^2/2,link,joint);
        step.joint = [];
        if ~isempty(arc)
            plant = step.plant;
            plant.phi = step.phi(1:6,1:6);
            arc.plants{i} = plant;
            [arc.map(3*i+(1:3),:),arc.error(3*i+(1:3),:)] = ...
                predictiveSafetyGeometry.arcMap(i*h,arc.z,arc.half);
        end
        if options.refineSupports || ~isempty(arc)
            turn = [response(7,:) zeros(1,10);nextResponse(7,:)];
            step.joint = predictiveSafetyGeometry.jointPadding(adverse,turn,step.yaw, ...
                data.shapes(:,1),axis.',targetCorners,acceleration*h^2/2,nextWidths,link,joint,arc);
        end
        nodes = -axis.'*[z(1:2,:) zNext(1:2,:)];
        projected = blend*reshape(nodes,n+1,2).';
        projected(:,1) = projected(:,1)+d+padding;
        deficit(4*i-3:4*i,:) = projected;
        step.normal = axis;
        step.acceleration = acceleration;
        step.bend = acceleration*h^2/2;
        step.padding = padding;
        step.inputResponse = uResponse;
        step.knotResponse = nextResponse;
        step.slew = slew;
        step.inputMargin = margin;
        step.monitor = monitor;
        step.room = room;
        step.drift = drift;
        step.mismatch = mismatch;
        step.link = link;
        steps{i} = step;
        reference = next;
        z = zNext;
        response = nextResponse;
        widths = nextWidths;
    end
    % Joint terminal position projection, state domain and final transition.
    oldResponse(:,end+1:sum(widths)) = 0;
    terminalRate = rate-predictiveSafetyGeometry.tubeSupport(oldResponse,widths,link);
    radius = predictiveSafetyGeometry.tubeSupport(response(7:10,:),widths,link);
    if ~isfield(c,'directionalHandoff'),axes = normal;end
    padding = loss+predictiveSafetyGeometry.adverseSupport(-axes.'*response(1:2,:),widths,link,joint);
    limits = [domain(:,2)-radius;-domain(:,1)-radius;-d-padding;terminalRate;terminalRate];
    rows = [z(7:10,:);-z(7:10,:);-axes.'*z(1:2,:);previous;-previous];
    if isfield(c,'arcHandoff') || isfield(c,'directionalHandoff')
        if isfield(c,'arcHandoff')
            rangeLimit = c.arcHandoff(2);
        else
            rangeLimit = c.directionalHandoff(3);
        end
        % An inscribed diamond ensures the range premise for every error.
        faces = [1 1;1 -1;-1 1;-1 -1];
        rows = [rows;faces*z(1:2,:)];
        limits = [limits;rangeLimit-predictiveSafetyGeometry.tubeSupport( ...
            faces*response(1:2,:),widths,link)];
    end
    hard{end} = [rows(:,1)-limits,rows(:,2:end)];
    hard = vertcat(hard{:});
    hard = hard(hard(:,1)~=-Inf,:);
    assert(all(isfinite([hard;deficit]),'all'),'tubePcbf:bounds','Nonfinite prediction row.');
    terminal = struct('normal',normal,'axes',axes,'domain',domain,'radius',radius,'padding',padding, ...
        'egoSupport',intercept,'egoSlope',slope,'input',terminalSafeSet.continuationControl(cfg,true));
    if isfield(c,'directionalHandoff'),terminal.directionalHandoff = c.directionalHandoff;end
    if isfield(c,'arcHandoff'),terminal.arcHandoff = c.arcHandoff;end
    p = struct('initial',initial,'steps',[steps{:}],'times',state.time+data.time,'design',d, ...
        'hard',hard(:,2:end),'limit',-hard(:,1),'deficit',deficit,'gains',options.gains, ...
        'widths',widths,'radar',state.x,'terminal',terminal,'blend',blend);
end

function history = localLinkHistory(history,count)
    if count==0
        history = [];
    elseif ~isempty(history)
        history.previous = localLinkHistory(history.previous,count-1);
    end
end

function link = localReadoutLink(state,last,current,columns,time,h,schedule,first,step)
    % Bound the actual readout difference over the PRECEDING hold.
    % The observer signal through this knot is covered by earlier hard rows.
    sensor = state.cfg;
    design = sensor.flow.radar;
    phase = min(2,time*sensor.yawRateError);
    tau = 1+max(exp(-design.alpha*[time-h,time])*(state.tau-1));
    acceleration = sensor.flow.lc+sqrt(tau*design.p(3,3));
    b = [design.epsilon+phase*sensor.rangeMax; ...
        sensor.accelerationError+phase*(sensor.imuAccelerationMax+sensor.accelerationError); ...
        sqrt(10)*design.omegaMax*acceleration+sensor.flow.jerk];
    % Only the first schedule is known. All later schedules have a
    % certified mismatch no larger than the zero-center jerk budget.
    drift = sqrt(10)*design.omegaMax;
    mismatch = sensor.flow.jerk;
    if first && schedule.duration==h
        drift = abs(schedule.center);
        mismatch = schedule.bound;
    end
    linked = mismatch+drift*(sqrt(tau*design.p(3,3))+phase*sensor.flow.lc);
    b(3) = min(b(3),linked);
    % A Metzler comparison bounds the entire convolution in each planar pair.
    f = design.f;
    comparison = abs(f)-diag(abs(diag(f)))+diag(diag(f));
    forcing = abs(design.gain)*b(1)+[0;b(2:3)];
    envelope = expm(h*[comparison forcing;zeros(1,4)]);
    last(:,end+1:size(current,2)) = 0;
    link = struct('columns',columns,'factor',current(:,columns), ...
        'difference',current-kron(expm(h*f),eye(2))*last, ...
        'thirdBound',b(3),'radius',max(0,envelope(1:3,4)));

    delta = drift+abs(step.drift);
    if first && schedule.duration==h,delta = abs(schedule.center-step.drift);end
    f(3,3) = f(3,3)+step.drift;
    phi = expm(h*f);
    transition = kron(real(phi),eye(2))+kron(imag(phi),[0 -1;1 0]);
    comparison(3,3) = comparison(3,3)+real(step.drift);
    forcing(3) = abs(design.gain(3))*b(1)+delta*acceleration;
    envelope = expm(h*[comparison forcing;zeros(1,4)]);
    data = step.plant;
    data.difference = current-transition*last;
    data.radius = max(0,envelope(1:3,4));
    data.shared = predictiveSafetyGeometry.sharedResponse( ...
        design.gain,step.drift,h,step.mismatch);
    link.joint = data;
end

function [model,next] = localTubeField(reference,guide,options,contract,cfg)
    % Static affine arithmetic on one operating box. No ODE set iteration.
    % The first six symbols are the four ego coordinates and two commands.
    widths = options.stateWidth;
    center = reference(3:6);
    assert(terminalSafeSet.admissibleSlab([0;0;center-widths],[0;0;center+widths],cfg), ...
        'tubePcbf:region','Reference region exceeds the rolling or sideslip domain.');
    model.lo = max(guide-options.inputWidth,[-cfg.outputFeedback.steeringMaximum;-1]);
    model.hi = min(guide+options.inputWidth,[cfg.outputFeedback.steeringMaximum;1]);
    u = (model.lo+model.hi)/2;
    half = (model.hi-model.lo)/2;
    assert(all(half>0),'tubePcbf:region','Empty command region.');
    symbols = diag([widths;half;contract.parameterRadius]);
    x = nrmmSet([zeros(2,1);center],[zeros(2,10);symbols(1:4,:)]);
    command = nrmmSet(u,symbols(5:6,:));
    params = nrmmSet(zeros(4,1),symbols(7:10,:));
    f = nrmmJointEnclosure("field",x,command,params,cfg);
    acc = nrmmJointEnclosure("acceleration",x,command,params,cfg);
    cf = cos(x(3));
    sf = sin(x(3));
    field = [-cf*acc(1)+sf*acc(2);-sf*acc(1)-cf*acc(2);f(3:6)];
    % Component-wise residual covers all parameter and nonlinear symbols.
    map = field.generator(:,1:6)./[widths;half].';
    indices = [3 4 7:10];
    model.a = zeros(10);
    model.a(1:4,3:6) = eye(4);
    model.a(indices,7:10) = map(:,1:4);
    model.b = zeros(10,2);
    model.b(indices,:) = map(:,5:6);
    model.bias = zeros(10,1);
    model.bias(indices) = field.center-map*[center;u];
    model.noise = zeros(10,1);
    model.noise(indices) = sum(abs(field.generator(:,7:end)),2)+field.remainder;
    model.speed = abs(field.center)+radius(field);
    model.acceleration = norm(abs(acc.center)+radius(acc));
    model.negativeEgo = field(1:2);
    model.imuMap = acc.generator(:,1:6)./[widths;half].';
    model.imuBias = acc.center-model.imuMap*[center;u];
    model.imuError = sum(abs(acc.generator(:,7:end)),2)+acc.remainder;
    model.region = [center-widths,center+widths];
    next = nonlinearBicycleModel.sample(reference,guide,cfg);
end

function [drift,bound,jump] = localTubeDrift(o,cfg,target,index,h)
    % Transport the root ratio box to the entire upcoming hold.
    jump = 0;
    drift = 0;
    bound = cfg.flow.jerk;
    if target.speed(1,index+1)<=0
        jump = cfg.targetAccelerationMax;
        return
    end
    if index==1
        drift = o.upcoming.center;
        bound = o.upcoming.bound;
        return
    end
    box = o.parameterBox;
    times = [index-1;index]*h;
    scale = 1+times*box(1,:);
    if ~all(isfinite(scale),'all') || min(scale,[],'all')<=0,return;end
    sigma = box(1,:)./scale;
    omega = scale(:)*box(2,:);
    cap = cfg.flow.radar.omegaMax;
    span = [min(sigma,[],'all'),max(sigma,[],'all'); ...
        max(-cap,min(omega,[],'all')),min(cap,max(omega,[],'all'))];
    assert(all(span(:,1)<=span(:,2)),'tubePcbf:motion','Empty drift range.');
    [center,radius] = nrmmTargetParameters.generatorDisk(span);
    if radius*cfg.flow.lc<bound
        drift = center;
        bound = radius*cfg.flow.lc;
    end
end

function [monitor,room,step] = localTubeMonitor(model,sensor,range,cfg,jump,s,u,widths,needsFix,link,trackPlant)
    % Left-grid rate reserves rule out a first exit even between knots.
    % Use inscribed diamonds for range, relative speed and IMU limits.
    count = max(8,cfg.outputFeedback.validationSubsteps);
    dt = cfg.controller.sampleTime/count;
    signs = [1 1;1 -1;-1 1;-1 -1];
    rows = blkdiag(signs,signs,zeros(0,2),[eye(4);-eye(4)]);
    limits = [repmat(range,4,1);repmat(sensor.relativeSpeedMax,4,1); ...
        model.region(:,2);-model.region(:,1)];
    speeds = [sensor.relativeSpeedMax; sensor.relativeSpeedMax; ...
        sensor.flow.lc+model.speed(1:2);0;0;model.speed(3:6)];
    direct = zeros(size(rows,1),2);
    if needsFix
        % Enforce the IMU contract before relying on the next correction.
        % Enclose the true body acceleration plus the sensor disk.
        imu = signs*model.imuMap;
        rows = [rows;zeros(4,6),imu(:,1:4)];
        direct = [direct;imu(:,5:6)];
        imuLimit = sensor.imuAccelerationMax-sensor.accelerationError ...
            -signs*model.imuBias-abs(signs)*model.imuError;
        limits = [limits;imuLimit];
    end
    limits = limits-abs(rows)*speeds*dt-1e-9;
    monitor = zeros(numel(limits)*count,12);
    room = zeros(size(monitor,1),1);
    a = model.a;
    comparison = abs(a)-diag(abs(diag(a)))+diag(diag(a));
    % Exponentiate once per hold. The final column integrates a constant
    % componentwise residual through the Metzler comparison generator.
    flow = expm(dt*[a model.b model.bias;zeros(3,13)]);
    growth = expm(dt*[comparison model.noise;zeros(1,11)]);
    nominal = eye(13);
    envelope = eye(11);
    for j = 0:count
        map = nominal(1:10,:);
        local = max(0,envelope(1:10,end));
        if jump>0
            t = j*dt;
            local(1:6) = local(1:6)+jump*repelem([t^2/2;t;1],2);
        end
        if j==count,break;end
        hard = rows*map;
        hard(:,11:12) = hard(:,11:12)+direct;
        idx = j*numel(limits)+(1:numel(limits));
        monitor(idx,:) = hard(:,1:12);
        margin = predictiveSafetyGeometry.tubeSupport(hard(:,1:12)*[s;u],widths,link);
        room(idx) = limits-hard(:,13)-margin-abs(rows)*local;
        nominal = flow*nominal;
        envelope = growth*envelope;
    end
    step = struct('phi',map(:,1:10),'gamma',map(:,11:12),'bias',map(:,13),'error',local);
    if ~trackPlant,return;end
    % Retain every other physical remainder in the position and speed rows.
    % Ego states do not depend on the target acceleration.
    noise = model.noise;
    noise(5:6) = 0;
    other = expm(cfg.controller.sampleTime*[comparison noise;zeros(1,11)]);
    step.plant = struct('columns',sum(widths)+(1:6),'error',local(1:6), ...
        'other',max(0,other(1:6,end)));
end

function bound = localCornerBound(data,i,model,axis)
    % Upper bound on the signed second derivative of the pair projection.
    arm = vecnorm(data.shapes(1:2,:))+vecnorm(data.shapes(3:4,:));
    rate = max(abs(model.region(4,:)));
    negativeEgo = axis.'*model.negativeEgo;
    ego = min(model.acceleration,negativeEgo.center+radius(negativeEgo));
    [target,spin] = predictiveSafetyGeometry.targetAccelerationCeiling(data.target,i,axis);
    bound = max(0,ego+target+arm(1)*(model.speed(end)+rate^2)+arm(2)*spin);
end
