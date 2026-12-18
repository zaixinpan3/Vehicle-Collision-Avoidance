classdef compactPredictiveControlTest < matlab.unittest.TestCase
    % Direct-input planning with one fixed flow and checked CasADi/IPOPT proposals.
    properties (Access=private)
        cfg
        block
        command
        prediction
        state
    end
    properties (TestParameter)
        rootSideGap={-.02,.05}
        pruningPosition=struct('tightCap',-4.75,'recentered',-4.5)
        budgetObservation=struct('withReturn',struct('detected',true,'labels',2), ...
            'withoutReturn',struct('detected',false,'labels',[1,2]))
        rectangleYaw={0,.2,pi/4,pi/2}
        refinedHolds={24,60}
        requestedSpeed={4,12}
        crossingSpeed={15,20}
        crossingEncounter={"intersectionCrossing","trafficCrossing"}
        integrationMesh={4,64}
        movingTarget={false,true}
        earlyHandoff={false,true}
        admissionMeasurements={"boundedRadar","exactRadar","exactRadarWithDropout"}
        leadEncounter={"stoppedLead","hardBrakingLead"}
        acquisitionEncounter={"brakingLead","acceleratingHeadOn"}
        jointDeficitCase=struct( ...
            'interiorCrossing',struct('name',"curvedCrossing",'speed',12,'seed',20261104,'iterations',8), ...
            'nearFullBraking',struct('name',"hardBrakingLead",'speed',20,'seed',20261107,'iterations',3))
        uncertainEncounter={"brakingLead","trafficBrakingLead","curvedCrossing", ...
            "headOn","trafficHeadOn","curvedHeadOn","acceleratingHeadOn"}
        cacheSpeed={0,.04,3}
        cacheMesh={8,24,64}
    end
    methods (TestClassSetup)
        function prepareController(testCase)
            root=fileparts(fileparts(mfilename('fullpath')));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root,'src','controller')));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root,'src','config')));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root,'src','estimator')));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root,'scripts')));
            setupJointNlpSolver;
            testCase.cfg=collisionAvoidanceControllerConfig(struct('referenceSpeed',8, ...
                'model',struct('speedMaximum',16,'lateralVelocityMaximum',1), ...
                'outputFeedback',struct('method',"ipopt",'nlpJit',false,'maximumSolveSeconds',1,'initializationSolveSeconds',4)));
            testCase.block=localBlock(testCase.cfg,8);
            [testCase.command,~,testCase.prediction,testCase.state]= ...
                collisionAvoidanceController(testCase.block,[],[],testCase.cfg,[]);
        end
    end
    methods (Test)
        function rawReadingsDetermineEgoEvenWhenAPointIsSupplied(testCase)
            block=testCase.block;
            block.initialHypotheses.ego=[15;-12;.8;3;2;.1];
            [command,~,prediction]=collisionAvoidanceController(block,[],[],testCase.cfg,[]);
            testCase.verifyEqual(prediction.metadata.egoStateEstimate,testCase.prediction.metadata.egoStateEstimate);
            testCase.verifyEqual(prediction.metadata.egoStateErrorBound,testCase.prediction.metadata.egoStateErrorBound);
            testCase.verifyEqual(command.actuatorInput,testCase.command.actuatorInput,AbsTol=1e-10);
        end

        function exactEgoPriorAppliesOnlyAtTheInitialBoundary(testCase)
            cfg=testCase.cfg;block=testCase.block;truth=block.initialHypotheses;
            truth.ego=[2;-1;.07;cfg.referenceSpeed-2;.02;.01];
            block.initialEgoState=truth.ego;
            block.samples=solvePredictiveControl("outputFeedback",struct('operation',"sensor", ...
                'cfg',cfg,'hypothesis',truth,'input',block.heldInput,'time',block.time));
            block.samples.position(1)=block.samples.position(1)+cfg.outputFeedback.noiseBounds(1)/2;
            block.samples.yawRate=block.samples.yawRate+cfg.outputFeedback.noiseBounds(3)/2;
            [~,~,prediction,state]=collisionAvoidanceController(block,[],[],cfg,[]);
            testCase.verifyEqual(prediction.metadata.egoStateEstimate,truth.ego,AbsTol=1e-14);
            testCase.verifyEqual(prediction.metadata.egoStateErrorBound,zeros(6,1));
            testCase.verifyEqual(state.hypotheses.egoGenerator,zeros(size(state.hypotheses.egoGenerator)));
            testCase.verifyEmpty(state.hypotheses.target);
            next=localNextBlock(state,cfg);next.initialEgoState=truth.ego;
            testCase.verifyError(@()collisionAvoidanceController(next,[],[],cfg,state), ...
                'collisionAvoidanceController:informationReset');
            block.initialEgoState(1)=block.initialEgoState(1)+1;
            testCase.verifyError(@()collisionAvoidanceController(block,[],[],cfg,[]), ...
                'collisionAvoidanceController:emptyJointInformation');
        end

        function gnssAndImuCorrectAnUnknownInitialCruiseSpeed(testCase)
            cfg=testCase.cfg;dt=cfg.outputFeedback.sensorPeriod;
            block=rmfield(testCase.block,'initialHypotheses');
            truth=testCase.block.initialHypotheses;truth.ego(4)=cfg.referenceSpeed-2;
            block.samples=solvePredictiveControl("outputFeedback",struct('operation',"sensor", ...
                'cfg',cfg,'hypothesis',truth,'input',block.heldInput,'time',0));
            prior=[];count=round(cfg.controller.sampleTime/dt);
            for k=1:31
                [command,~,prediction,prior]=collisionAvoidanceController(block,[],[],cfg,prior);
                info=prediction.metadata;difference=abs(info.egoStateEstimate(4)-truth.ego(4));
                testCase.verifyLessThanOrEqual(difference,info.egoStateErrorBound(4));
                if k==1,testCase.verifyEqual(difference,2,AbsTol=1e-10);end
                if k==31,break;end
                block.heldInput=command.actuatorInput;
                for j=1:count
                    truth=solvePredictiveControl("outputFeedback",struct('operation',"advance",'cfg',cfg, ...
                        'hypothesis',truth,'input',block.heldInput,'duration',dt,'endOfHold',j==count));
                    block.samples(j)=solvePredictiveControl("outputFeedback",struct('operation',"sensor",'cfg',cfg, ...
                        'hypothesis',truth,'input',block.heldInput,'time',block.time+j*dt));
                end
                block.time=block.samples(end).time;
            end
            testCase.verifyLessThan(difference,.5);
        end

        function egoVelocityUncertaintyChangesThePredictedClearance(testCase)
            cfg=testCase.cfg;item=testCase.block.initialHypotheses;
            item.target=[7;0;0;0;0;0;1.6;2.4;.95;0;0];
            request=struct('operation',"validateInputSequence",'cfg',cfg,'hypotheses',item, ...
                'input',[0;0],'inputs',zeros(2,4));
            known=solvePredictiveControl("outputFeedback",request);
            item.egoError=[0;0;0;4;0;0];request.hypotheses=item;
            uncertain=solvePredictiveControl("outputFeedback",request);
            tube=uncertain.trajectories{1}.egoTube;
            testCase.verifyEqual(tube.position(1),0);
            testCase.verifyGreaterThan(tube.position(end),.5);
            testCase.verifyGreaterThan(uncertain.stageDeficits(end),known.stageDeficits(end));
        end

        function initialYawUncertaintyRotatesTheEntireCurvedRollout(testCase)
            cfg=testCase.cfg;item=testCase.block.initialHypotheses;
            item.target=[45;8;0;0;0;0;1.6;2.4;.95;0;0];
            item.egoError=[0;0;.06;0;0;0];
            request=struct('operation',"validateInputSequence",'cfg',cfg,'hypotheses',item, ...
                'input',zeros(2,1),'inputs',repmat([.08;.05],1,12));
            value=solvePredictiveControl("outputFeedback",request);
            predicted=value.trajectories{1}.egoTube.translation(:,3,:);
            epsilon=1e-4;
            request.hypotheses.ego(3)=item.ego(3)+epsilon*item.egoError(3);
            plus=solvePredictiveControl("outputFeedback",request);
            request.hypotheses.ego(3)=item.ego(3)-epsilon*item.egoError(3);
            minus=solvePredictiveControl("outputFeedback",request);
            displacement=(plus.trajectories{1}.collisionEgo(1:2,:)-minus.trajectories{1}.collisionEgo(1:2,:))/(2*epsilon);
            testCase.verifyEqual(reshape(predicted,2,[]),displacement,AbsTol=1e-8);
        end

        function rollingTubeMatchesPerturbedSteeredTrajectories(testCase)
            cfg=testCase.cfg;item=testCase.block.initialHypotheses;
            item.ego=[0;0;.13;8;.04;.02];
            item.target=[45;8;0;0;0;0;1.6;2.4;.95;0;0];
            item.egoError=[0;0;0;.2;.1;.04];
            request=struct('operation',"validateInputSequence",'cfg',cfg,'hypotheses',item, ...
                'input',[0;0],'inputs',[.04,.06,.03,-.02;.1,.03,-.05,0]);
            value=solvePredictiveControl("outputFeedback",request);
            trace=value.trajectories{1};fragment=1e-5;
            request.hypotheses.egoError=zeros(6,1);
            point=solvePredictiveControl("outputFeedback",request);
            testCase.verifyEqual(trace.denseEgo,point.trajectories{1}.denseEgo,AbsTol=1e-12);
            for row=4:6
                delta=zeros(6,1);delta(row)=fragment*item.egoError(row);
                request.hypotheses.ego=item.ego+delta;
                plus=solvePredictiveControl("outputFeedback",request);
                request.hypotheses.ego=item.ego-delta;
                minus=solvePredictiveControl("outputFeedback",request);
                derivative=(plus.trajectories{1}.collisionEgo(1:2,:)-minus.trajectories{1}.collisionEgo(1:2,:))/(2*fragment);
                testCase.verifyEqual(reshape(trace.egoTube.translation(:,row,:),2,[]),derivative,AbsTol=1e-8);
            end
        end

        function changedControlsCanInheritClearanceWithoutInheritingTerminalMembership(testCase)
            cfg=testCase.cfg;cfg.outputFeedback.transferClearanceMargins=true;item=testCase.block.initialHypotheses;
            item.target=[20;0;0;9;0;0;1.6;2.4;.95;0;0];
            inputs=zeros(2,8);inputs(2,5:6)=-.015;
            request=struct('operation',"validateInputSequence",'cfg',cfg,'hypotheses',item, ...
                'input',[0;0],'inputs',inputs,'referenceInputs',zeros(size(inputs)));
            reused=solvePredictiveControl("outputFeedback",request);
            fresh=solvePredictiveControl("outputFeedback",rmfield(request,'referenceInputs'));
            testCase.verifyTrue(reused.accepted && fresh.accepted);
            testCase.verifyEqual(reused.commonPrefixHolds,4);
            testCase.verifyEqual(reused.transferredClearanceHolds,4);
            testCase.verifyEqual(reused.trajectories{1}.denseEgo,fresh.trajectories{1}.denseEgo,AbsTol=1e-13);
            testCase.verifyEqual(reused.stageDeficits,fresh.stageDeficits);
            testCase.verifyEqual(reused.trajectories{1}.terminal,fresh.trajectories{1}.terminal);
            prefixOnly=request;prefixOnly.cfg.outputFeedback.transferClearanceMargins=false;
            prefix=solvePredictiveControl("outputFeedback",prefixOnly);
            testCase.verifyEqual(prefix.commonPrefixHolds,4);
            testCase.verifyEqual(prefix.transferredClearanceHolds,0);
            testCase.verifyEqual(prefix.stageDeficits,fresh.stageDeficits);
            request.referenceInputs(2,1)=-2;
            invalidAnchor=solvePredictiveControl("outputFeedback",request);
            testCase.verifyEqual(invalidAnchor.transferredClearanceHolds,0);
            testCase.verifyEqual(invalidAnchor.accepted,fresh.accepted);
            request.referenceInputs=zeros(size(inputs));request.inputs(2,1)=-2;
            invalid=solvePredictiveControl("outputFeedback",request);
            testCase.verifyFalse(invalid.accepted);
            request.inputs=[zeros(1,12);zeros(1,4),.6*ones(1,8)];
            request.referenceInputs=zeros(2,12);request.hypotheses.target(1)=5.4;
            missedTerminal=solvePredictiveControl("outputFeedback",request);
            testCase.verifyEqual(missedTerminal.stageDeficits,zeros(12,1));
            testCase.verifyFalse(missedTerminal.trajectories{1}.terminal.member);
            testCase.verifyFalse(missedTerminal.accepted);
            request.hypotheses.target(1)=4.6;
            near=solvePredictiveControl("outputFeedback",request);
            nearFresh=solvePredictiveControl("outputFeedback",rmfield(request,'referenceInputs'));
            testCase.verifyEqual(near.commonPrefixHolds,4);
            testCase.verifyGreaterThan(near.stageDeficits(1),0);
            testCase.verifyEqual(near.stageDeficits,nearFresh.stageDeficits,AbsTol=1e-13);
        end

        function steeredHoldPropagationFitsTheLocalTireComparison(testCase)
            cfg=testCase.cfg;largest=0;
            for vx=[7.9,8,8.1]
                for vy=[-.02,.02]
                    for yawRate=[-.01,.01]
                        for mu=[.6,.85]
                            cfg.tire.frictionCoefficient=[mu;mu];
                            x=[0;0;.1;vx;vy;yawRate];y=x;
                            for k=1:25
                                x=nonlinearBicycleModel.sensorFlow(x,[0;-.05],cfg,.002,k==25);
                                y=nonlinearBicycleModel.sensorFlow(y,[.001;-.06],cfg,.002,k==25);
                                arm=hypot(cfg.vehicle.length,cfg.vehicle.width)/2;
                                delta=norm(x(1:2)-y(1:2))+2*arm*sin(abs(x(3)-y(3))/2);
                                largest=max(largest,delta);
                            end
                        end
                    end
                end
            end
            % The independently evaluated rational comparison covers this entire box.
            testCase.verifyLessThanOrEqual(largest,.106278819674);
        end

        function terminalContinuationAccountsForUncertainEgoClosingSpeed(testCase)
            cfg=testCase.cfg;item=testCase.block.initialHypotheses;
            % The two-hold prefix stays separated. An ego at the upper
            % velocity bound reaches this target under neutral continuation.
            item.target=[5.4;0;0;9;0;0;1.6;2.4;.95;0;0];
            request=struct('operation',"validateInputSequence",'cfg',cfg,'hypotheses',item, ...
                'input',[0;0],'inputs',zeros(2,2));
            known=solvePredictiveControl("outputFeedback",request);
            item.egoError=[0;0;0;2;0;0];request.hypotheses=item;
            uncertain=solvePredictiveControl("outputFeedback",request);
            testCase.verifyTrue(known.trajectories{1}.terminal.member);
            testCase.verifyEqual(uncertain.stageDeficits,zeros(2,1));
            testCase.verifyFalse(uncertain.trajectories{1}.terminal.member);
        end

        function radarCorrectionIntersectsTheTransportedVelocitySet(testCase)
            cfg=testCase.cfg;
            design=onlineNrmmTrackingRuntime("prepareTarget",cfg);
            dt=cfg.outputFeedback.sensorPeriod;track=[];prior=[];
            v=[-5;.12];samples=0;
            for k=0:20
                position=[12;3]+k*dt*v;
                if k==19,position=[];end
                [track,~]=onlineNrmmTrackingRuntime("targetPoint",track,k*dt,position,0,cfg,NaN,.005);
                if ~track.initialized,continue;end
                box=track.velocityBounds;
                testCase.verifyLessThanOrEqual(box(:,1),v+1e-10);
                testCase.verifyGreaterThanOrEqual(box(:,2),v-1e-10);
                if ~isempty(prior)
                    grow=dt*design.domain.accelerationNormBound+1e-10;
                    testCase.verifyGreaterThanOrEqual(box(:,1),prior(:,1)-grow);
                    testCase.verifyLessThanOrEqual(box(:,2),prior(:,2)+grow);
                end
                prior=box;samples=samples+1;
            end
            testCase.verifyGreaterThan(samples,2);
        end
        function theMainEntryRejectsStateEstimatesAndRetiredSolverRequests(testCase)
            block=testCase.block;cfg=testCase.cfg;
            testCase.verifyError(@()collisionAvoidanceController(struct('speed',8),[],[],cfg,[]), ...
                'collisionAvoidanceController:invalidSensorBlock');
            testCase.verifyError(@()collisionAvoidanceController(block,[],[],struct('solver',struct('method',"rti")),[]), ...
                'collisionAvoidanceController:invalidConfiguration');
            old=cfg;old.outputFeedback.method="sqpRti";
            testCase.verifyError(@()collisionAvoidanceController(block,[],[],old,[]), ...
                'collisionAvoidanceController:invalidConfiguration');
            prior=testCase.state;prior.configuration=old;
            testCase.verifyError(@()collisionAvoidanceController(localNextBlock(prior,cfg),[],[],cfg,prior), ...
                'collisionAvoidanceController:changedContinuationProblem');
            for operation=["linearize","linearizeStep"]
                request=struct('operation',operation,'cfg',cfg);
                testCase.verifyError(@()solvePredictiveControl("outputFeedback",request), ...
                    'collisionAvoidanceController:invalidOutputFeedbackOperation');
            end
            testCase.verifyError(@()solvePredictiveControl("probe",struct()), ...
                'collisionAvoidanceController:invalidSolverInterface');
        end
        function discardedPreparationUsesTheRawSensorSolver(testCase)
            step=prepareCollisionAvoidanceController(testCase.block,[],testCase.cfg);
            testCase.verifyEqual(step.solver,"casadiIpoptCompactPcbf");
            testCase.verifyEqual(step.predictiveBarrierValue,testCase.prediction.metadata.pcbfValue);
            testCase.verifyError(@()prepareCollisionAvoidanceController(struct('speed',8),[],testCase.cfg), ...
                'collisionAvoidanceController:invalidSensorBlock');
        end
        function independentOfflineSolvesCanLoadTheCallbackFromTheController(testCase)
            scripts=fileparts(which('setupJointNlpSolver'));
            testCase.addTeardown(@path,path);
            rmpath(scripts);
            request=struct('operation',"warmUp",'cfg',testCase.cfg,'reference',[-100,0;1000,0]);
            testCase.assertTrue(solvePredictiveControl("outputFeedback",request));
            request.cfg.referenceSpeed=6;
            testCase.verifyTrue(solvePredictiveControl("outputFeedback",request));
        end
        function anUnsupportedCheckpointRequiresNewInitialization(testCase)
            prior=testCase.state;prior.kind="unsupported";
            testCase.verifyError(@()collisionAvoidanceController(localNextBlock(prior,testCase.cfg), ...
                [],[],testCase.cfg,prior),'collisionAvoidanceController:incompatibleContinuation');
        end
        function aLongerSearchBudgetCanResumeAnExistingDrivingPlan(testCase)
            cfg=testCase.cfg;cfg.outputFeedback.maximumSolveSeconds=2;
            [~,~,p,state]=collisionAvoidanceController(localNextBlock(testCase.state,cfg),[],[],cfg,testCase.state);
            testCase.verifyEqual(p.metadata.callBudgetSeconds,2);
            testCase.verifyEqual(state.pcbfDeficit,0);
            testCase.verifyTrue(p.scenarios{1}.terminal.member);
        end

        function aDepartingTargetAllowsAnEarlierCheckedHandoff(testCase)
            cfg=testCase.cfg;cfg.outputFeedback.earlyHandoff=true;
            cfg.controller.maximumHorizonSteps=240;
            prior=localHandoffPlan(cfg,[-12;0;pi;8;0;0;1.6;2.4;.95;0;0]);
            [~,~,p,state]=collisionAvoidanceController(localNextBlock(prior,cfg),[],[],cfg,prior);
            testCase.assertTrue(p.metadata.collisionTargetActive);
            testCase.verifyLessThan(state.horizonSteps,prior.horizonSteps-1);
            testCase.verifyTrue(state.terminal.member && p.metadata.deficitDescentMet);
            testCase.verifyEqual(state.pcbfDeficit,0);
            testCase.verifyTrue(p.metadata.positiveGapRequired);
            testCase.verifyEqual(size(state.deficitCertificate.density,1),state.horizonSteps);
            next=localNextPrediction(state,cfg);
            testCase.verifyTrue(next.scenarios{1}.terminal.member && next.metadata.deficitDescentMet);
            testCase.verifyEqual(next.metadata.pcbfValue,0);
        end

        function aFollowingTargetCanRequireTheLongerPlan(testCase)
            % A follower can catch a coasting ego. The longer cruise prefix
            % opens enough distance for an admissible continuation.
            cfg=testCase.cfg;cfg.outputFeedback.earlyHandoff=true;
            cfg.controller.maximumHorizonSteps=240;
            prior=localHandoffPlan(cfg,[-26;0;0;7;0;0;1.6;2.4;.95;0;0]);
            [~,~,p,state]=collisionAvoidanceController(localNextBlock(prior,cfg),[],[],cfg,prior);
            testCase.assertTrue(p.metadata.earlyHandoffAttempted);
            testCase.verifyGreaterThanOrEqual(state.horizonSteps,prior.horizonSteps-1);
            testCase.verifyTrue(state.terminal.member && p.metadata.deficitDescentMet);
            testCase.verifyEqual(state.pcbfDeficit,0);
        end

        function confirmedExitReleasesOnlyTheCollisionObligation(testCase)
            cfg=testCase.cfg;block=localBlock(cfg,8);item=block.initialHypotheses;
            radius=cfg.collision.encounterRangeMeters;
            item.target=[-radius+.46;0;pi;1;0;0;1.6;2.4;.95;0;0];
            other=item;other.target(1)=item.target(1)-.02;
            block.initialHypotheses=[item,other];
            % This fixture resolves a range crossing of only a few centimeters.
            block.initialEgoState=block.initialHypotheses(1).ego;
            block.samples=solvePredictiveControl('outputFeedback',struct('operation',"sensor", ...
                'cfg',cfg,'hypothesis',item,'input',block.heldInput,'time',0));
            [~,~,p,prior]=collisionAvoidanceController(block,[],[],cfg,[]);
            testCase.verifyTrue(p.metadata.collisionTargetActive);
            block=localNextBlock(prior,cfg);
            for j=1:numel(block.samples),block.samples(j).radarAvailable=false;end
            [~,~,p,prior]=collisionAvoidanceController(block,[],[],cfg,prior);
            testCase.verifyTrue(p.metadata.collisionTargetActive);
            testCase.verifyNumElements(prior.hypotheses,2);
            block=localNextBlock(prior,cfg);
            for j=1:numel(block.samples),block.samples(j).radarAvailable=false;end
            [~,~,p,state]=collisionAvoidanceController(block,[],[],cfg,prior);
            testCase.verifyFalse(p.metadata.collisionTargetActive);
            testCase.verifyEmpty(state.deficitCertificate);
            testCase.verifyEqual(p.metadata.deficitBudgetStartTime,prior.deficitCertificate.startTime);
            testCase.verifyNumElements(state.hypotheses,2);
            testCase.verifyEqual(p.information,state.hypotheses);
            for j=1:2
                testCase.verifyNotEmpty(state.hypotheses(j).target);
                testCase.verifyEmpty(p.scenarios{j}.targets);
                testCase.verifyTrue(p.scenarios{j}.terminal.member);
            end
        end
        function reentryChecksTheRetainedTargetAgain(testCase)
            cfg=testCase.cfg;block=localBlock(cfg,8);
            edge=sqrt(cfg.collision.encounterRangeMeters^2-3^2);
            % The braking target crosses the range edge twice. Its maximum
            % excursion exceeds the noise in the ego position estimate.
            target=[edge-.04;3;0;10;-4;0;1.6;2.4;.95;0;0];
            block.initialHypotheses.target=target;
            block.initialEgoState=block.initialHypotheses.ego;
            block.samples=solvePredictiveControl('outputFeedback',struct('operation',"sensor", ...
                'cfg',cfg,'hypothesis',block.initialHypotheses,'input',block.heldInput,'time',0));
            [~,~,p,prior]=collisionAvoidanceController(block,[],[],cfg,[]);
            testCase.verifyTrue(p.metadata.collisionTargetActive);
            released=false;reentered=false;
            for k=1:40
                next=localNextBlock(prior,cfg);
                if released && next.samples(end).radarAvailable
                    for seen=[true,false]
                        if ~seen,[next.samples.radarAvailable]=deal(false);end
                        [~,~,p,state]=collisionAvoidanceController(next,[],[],cfg,prior);
                        testCase.verifyTrue(p.metadata.collisionTargetActive);
                        testCase.verifyEqual(p.scenarios{1}.targets(:,1),state.hypotheses.target);
                        testCase.verifyTrue(p.scenarios{1}.terminal.member);
                    end
                    reentered=true;break
                end
                [~,~,p,prior]=collisionAvoidanceController(next,[],[],cfg,prior);
                released=released || ~p.metadata.collisionTargetActive;
            end
            testCase.verifyTrue(released);
            testCase.verifyTrue(reentered);
        end

        function anUnseenTargetCannotChangeCruiseOrSurviveInControllerMemory(testCase)
            cfg=testCase.cfg;block=localBlock(cfg,8);
            [~,cruise,baseline]=collisionAvoidanceController(block,[],[],cfg,[]);
            item=block.initialHypotheses;
            item.target=[cfg.collision.encounterRangeMeters+.2;0;pi;5;0;0;1.6;2.4;.95;0;0];
            block.samples=solvePredictiveControl('outputFeedback',struct('operation',"sensor", ...
                'cfg',cfg,'hypothesis',item,'input',block.heldInput,'time',0));
            testCase.assertFalse(block.samples.radarAvailable);
            testCase.verifyTrue(all(isnan(block.samples.relativePosition)));
            block.initialHypotheses=item;
            [~,inputs,p,prior]=collisionAvoidanceController(block,[],[],cfg,[]);
            testCase.verifyEqual(inputs,cruise);
            testCase.verifyEqual(p.metadata.predictionWindow,baseline.metadata.predictionWindow);
            testCase.verifyEmpty(p.information.target);
            testCase.verifyEmpty(prior.hypotheses.target);
            testCase.verifyEmpty(prior.firstRadarTime);
            testCase.verifyFalse(p.metadata.collisionTargetActive);

            % The plant enters range during the first hold, but all returns
            % are dropped. Its actual motion remains private to the fixture.
            plant=prior;plant.hypotheses=item;
            block=localNextBlock(plant,cfg);
            testCase.assertTrue(any([block.samples.radarAvailable]));
            for j=1:numel(block.samples),block.samples(j).radarAvailable=false;end
            [~,~,p,prior]=collisionAvoidanceController(block,[],[],cfg,prior);
            testCase.verifyEmpty(prior.hypotheses.target);
            testCase.verifyFalse(p.metadata.collisionTargetActive);

            item=localAdvanceHold(item,plant.appliedInput,cfg);
            plant=prior;plant.hypotheses=item;
            block=localNextBlock(plant,cfg);
            block.samples(1).radarAvailable=false;
            [~,~,p,state]=collisionAvoidanceController(block,[],[],cfg,prior);
            testCase.verifyEqual(state.firstRadarTime,block.samples(2).time);
            testCase.verifyFalse(p.metadata.collisionTargetActive);
            testCase.verifyEmpty(state.hypotheses.target);
            testCase.verifyEmpty(p.scenarios{1}.targets);
            testCase.verifyEqual(state.hypotheses.targetObserver.detections,numel(block.samples)-1);
            testCase.verifyTrue(p.scenarios{1}.terminal.member);
        end
        function firstRadarReturnLocalizesTheTrackWithinItsMeasuredDisk(testCase)
            cfg=testCase.cfg;block=localBlock(cfg,8);item=block.initialHypotheses;
            item.ego(1:3)=[42;-17;.3];item.sensorBias(6:7)=[.01;-.005];
            block.initialHypotheses=item;
            block.samples=solvePredictiveControl('outputFeedback',struct('operation',"sensor", ...
                'cfg',cfg,'hypothesis',item,'input',block.heldInput,'time',0));
            block.samples.radarAvailable=true;radius=cfg.collision.encounterRangeMeters;
            block.samples.relativePosition=[0;radius+.01]+item.sensorBias(6:7);
            request=struct('operation',"condition",'cfg',cfg,'initial',true, ...
                'block',block,'hypotheses',item);
            posterior=solvePredictiveControl('outputFeedback',request);
            position=item.ego(1:2)+radius*[-sin(item.ego(3));cos(item.ego(3))];
            testCase.verifyEqual(posterior.targetObserver.state(1:2),position,AbsTol=1e-12);
            testCase.verifyFalse(posterior.targetObserver.initialized);
            testCase.verifyEmpty(posterior.target);
            [~,~,prediction]=collisionAvoidanceController(request.block,[],[],cfg,[]);
            testCase.verifyFalse(prediction.metadata.collisionTargetActive);
            request.block.samples.relativePosition(2)=radius+1;
            testCase.verifyError(@()solvePredictiveControl('outputFeedback',request), ...
                'collisionAvoidanceController:emptyJointInformation');
        end
        function firstCompleteTargetEstimateActivatesPlanningAtTheSameBoundary(testCase,admissionMeasurements)
            cfg=testCase.cfg;block=localBlock(cfg,8);item=block.initialHypotheses;
            cfg.target.observerDomain=collisionThreatContract(strings(1,0),[8,15,20], ...
                WindowSeconds=20,ControllerConfiguration=cfg);
            block.initialEgoState=item.ego;
            item.target=[10;22;.3;9;-.4;.01;1.6;2.4;.95;0;0];
            exactRadar=admissionMeasurements~="boundedRadar";
            dropoutAtAdmission=admissionMeasurements=="exactRadarWithDropout";
            block.time=3;
            block.samples=solvePredictiveControl('outputFeedback',struct('operation',"sensor", ...
                'cfg',cfg,'hypothesis',item,'input',block.heldInput,'time',block.time));
            % Without a reported radius the original bounded sensor contract applies.
            if exactRadar,block.samples.radarPositionErrorMeters=0;end
            [~,~,p,state]=collisionAvoidanceController(block,[],[],cfg,[]);
            testCase.verifyEqual(p.metadata.initializationSource,"nominalCruiseRollout");
            admission=block.time+cfg.controller.sampleTime;
            expected=admission+double(dropoutAtAdmission)*cfg.controller.sampleTime;
            while state.time<expected-1e-9
                plant=state;plant.hypotheses=item;
                block=localNextBlock(plant,cfg);
                if exactRadar,[block.samples.radarPositionErrorMeters]=deal(0);end
                if dropoutAtAdmission && abs(block.time-admission)<1e-9
                    [block.samples.radarAvailable]=deal(false);
                end
                item=localAdvanceHold(item,state.appliedInput,cfg);
                [~,~,p,state]=collisionAvoidanceController(block,[],[],cfg,state);
                testCase.verifyEqual(p.metadata.collisionTargetActive,p.metadata.targetEstimateReady);
                if state.time<expected-1e-9
                    testCase.verifyFalse(p.metadata.collisionTargetActive);
                    testCase.verifyEmpty(p.scenarios{1}.targets);
                end
            end
            testCase.verifyEqual(state.time,expected,AbsTol=1e-12);
            testCase.verifyTrue(p.metadata.collisionTargetActive);
            testCase.verifyEqual(p.metadata.budgetPhase,"initialization");
            testCase.verifyNotEmpty(p.scenarios{1}.targets);
            track=p.information.targetObserver;
            testCase.verifyTrue(track.initialized);
            testCase.verifyLessThanOrEqual(track.motionBounds(1,:),item.target(5:6).'+1e-9);
            testCase.verifyGreaterThanOrEqual(track.motionBounds(2,:),item.target(5:6).'-1e-9);
        end

        function aStationaryYawMeasurementCorrectsAPositionConsistentForecast(testCase)
            cfg=testCase.cfg;block=localBlock(cfg,8);item=block.initialHypotheses;
            item.ego(3)=.4;item.target=[10;8;-.7;0;0;0;1.6;2.4;.95;0;0];
            track=[];
            for k=1:8
                time=(k-1)*cfg.outputFeedback.sensorPeriod;
                [track,~]=onlineNrmmTrackingRuntime("targetPoint",track,time,item.target(1:2),item.ego(3),cfg,-1.1);
            end
            item.targetObserver=track;
            block.time=time+cfg.outputFeedback.sensorPeriod;
            block.samples=solvePredictiveControl('outputFeedback',struct('operation',"sensor", ...
                'cfg',cfg,'hypothesis',item,'input',block.heldInput,'time',block.time));
            block.samples.relativeHeading=-.1;
            posterior=solvePredictiveControl('outputFeedback',struct('operation',"condition", ...
                'cfg',cfg,'initial',true,'block',block,'hypotheses',item));
            testCase.verifyEqual(posterior.target(1:3),[10;8;.3],AbsTol=1e-12);
            testCase.verifyEqual(posterior.target(4:6),zeros(3,1));
        end

        function perceivedHeadingAnchorsTheMovingForecastBeforeTheStop(testCase)
            cfg=testCase.cfg;block=localBlock(cfg,8);item=block.initialHypotheses;
            item.ego(3)=2.95;
            target=[12;4;-3.05;2;-.6;.035;1.6;2.4;.95;0;0];
            track=[];
            for j=0:7
                t=j*cfg.outputFeedback.sensorPeriod;
                q=predictiveSafetyGeometry.predictTarget(target,t);
                [track,~]=onlineNrmmTrackingRuntime("targetPoint",track,t,q(1:2),item.ego(3),cfg);
            end
            item.targetObserver=track;block.time=t+cfg.outputFeedback.sensorPeriod;
            q=predictiveSafetyGeometry.predictTarget(target,block.time);
            item.target=q;item.target(3)=q(3)+.2;
            block.samples=solvePredictiveControl("outputFeedback",struct('operation',"sensor", ...
                'cfg',cfg,'hypothesis',item,'input',block.heldInput,'time',block.time));
            angle=q(3)-item.ego(3);
            block.samples.relativeHeading=atan2(sin(angle),cos(angle));
            posterior=solvePredictiveControl("outputFeedback",struct('operation',"condition", ...
                'cfg',cfg,'initial',true,'block',block,'hypotheses',item));
            testCase.verifyFalse(posterior.targetObserver.restCompatible);
            testCase.verifyEqual(posterior.targetObserver.heading,q(3),AbsTol=1e-12);
            testCase.verifyEqual(posterior.target(3),q(3),AbsTol=1e-12);
            replay=solvePredictiveControl("outputFeedback",struct('operation',"validateInputSequence", ...
                'cfg',cfg,'hypotheses',posterior,'input',block.heldInput,'inputs',zeros(2,1)));
            testCase.assertNumElements(replay.trajectories,1);
            testCase.verifyEqual(replay.trajectories{1}.targets(3,1),q(3),AbsTol=1e-12);
        end

        function positionOnlyUpdatesCarryTheAdmittedMotionIntoTheNextHold(testCase)
            cfg=testCase.cfg;block=localBlock(cfg,8);item=block.initialHypotheses;
            initial=[12;4;.3;9;-.6;.012;1.6;2.4;.95;0;0];track=[];
            for t=0:cfg.outputFeedback.sensorPeriod:1
                q=predictiveSafetyGeometry.predictTarget(initial,t);
                track=onlineNrmmTrackingRuntime('targetPoint',track,t,q(1:2),0,cfg);
            end
            item.targetObserver=track;t=t+cfg.outputFeedback.sensorPeriod;
            item.target=predictiveSafetyGeometry.predictTarget(initial,t);
            item.target(5:6)=[5;-.1];
            block.time=t;block.samples=solvePredictiveControl('outputFeedback',struct('operation',"sensor", ...
                'cfg',cfg,'hypothesis',item,'input',block.heldInput,'time',t));
            posterior=solvePredictiveControl('outputFeedback',struct('operation',"condition", ...
                'cfg',cfg,'initial',true,'block',block,'hypotheses',item));
            [~,motion]=onlineNrmmTrackingRuntime("targetPoint",track,t,item.target(1:2),item.ego(3),cfg);
            testCase.verifyEqual(posterior.target(3:6),motion,AbsTol=1e-10);
            replay=solvePredictiveControl('outputFeedback',struct('operation',"validateInputSequence", ...
                'cfg',cfg,'hypotheses',posterior,'input',block.heldInput,'inputs',zeros(2,1)));
            root=replay.trajectories{1}.targets(:,1);
            testCase.verifyEqual(root(3:7),posterior.target(3:7),AbsTol=1e-12);
            testCase.verifyEqual(root(1:2),mean(posterior.targetObserver.positionBounds,2),AbsTol=1e-12);
            testCase.verifyGreaterThanOrEqual(root(8:9),posterior.target(8:9));
            next=predictiveSafetyGeometry.predictTarget(root,cfg.controller.sampleTime);
            testCase.verifyEqual(replay.trajectories{1}.targets(:,end),next,AbsTol=1e-12);
        end

        function anExactRelativeHeadingConditionsKnownTargetHypotheses(testCase)
            cfg=testCase.cfg;block=localBlock(cfg,8);item=block.initialHypotheses;
            item.ego(3)=2.95;item.target=[12;4;-3.05;2;-.6;.035;1.6;2.4;.95;0;0];
            block.samples=solvePredictiveControl("outputFeedback",struct('operation',"sensor", ...
                'cfg',cfg,'hypothesis',item,'input',block.heldInput,'time',0));
            block.samples.relativeHeading=item.target(3)-item.ego(3)+2*pi;
            other=item;other.target(3)=other.target(3)+.2;
            posterior=solvePredictiveControl("outputFeedback",struct('operation',"condition", ...
                'cfg',cfg,'initial',true,'block',block,'hypotheses',[item,other]));
            testCase.verifyEqual(posterior,item);
        end

        function campaignObservesEgoBeforeFirstContact(testCase)
            folder=testCase.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture());
            run=runJointOutputFeedbackScenario(Frames=8,Speeds=15,Scenarios="trafficHeadOn", ...
                EgoYawOffsetRadians=.08,EgoPositionOffsetMeters=[.3;-.1],Warmup=false, ...
                RandomSeed=20261107,OutputDirectory=string(folder.Folder), ...
                ControllerConfiguration=struct('outputFeedback',struct('maximumSolveSeconds',2)));
            testCase.assertEqual(run.results.outcome,"completed");
            data=jsondecode(fileread(run.results.source));
            x0=data.initialPlantState.ego;
            testCase.verifyEqual(data.initialInformationContract.initialEgoState,x0);
            testCase.verifyEqual(data.trace(1).metadata.egoStateEstimate,x0,AbsTol=1e-14);
            testCase.verifyEqual(data.trace(1).metadata.egoStateErrorBound,zeros(6,1));
            testCase.verifyGreaterThan(norm(data.initialSensorSample.position-x0(1:2)),0);
            testCase.verifyGreaterThan(norm(data.trace(2).metadata.egoStateErrorBound),0);
            testCase.verifyGreaterThan(norm(data.trace(2).metadata.egoStateEstimate-data.trace(1).stateAfterHold),0);
            for j=1:numel(data.trace)
                physical=data.initialPlantState.ego;
                if j>1,physical=data.trace(j-1).stateAfterHold;end
                m=data.trace(j).metadata;error=physical-m.egoStateEstimate;
                error(3)=atan2(sin(error(3)),cos(error(3)));
                testCase.verifyLessThanOrEqual(abs(error),m.egoStateErrorBound+1e-10);
            end
            testCase.verifyFalse(isfield(data,'initialAcquisitionMotionPrior'));
            testCase.verifyFalse(data.initialSensorSample.radarAvailable);
            testCase.verifyTrue(all(isnan(data.initialSensorSample.relativePosition)));
            first=[];
            for k=1:numel(data.trace)
                current=data.trace(k);
                testCase.verifyFalse(current.metadata.collisionTargetActive && ~current.metadata.targetEstimateReady);
                testCase.verifyEqual(current.metadata.firstRadarTime,first);
                hits=[current.rawSensorBlock.radarAvailable];
                if isempty(first) && any(hits)
                    first=current.rawSensorBlock(find(hits,1)).time;
                end
                if ~current.metadata.targetEstimateReady
                    testCase.verifyEmpty(current.targetEstimateAtDecision);
                else
                    testCase.verifyGreaterThanOrEqual(current.targetEstimateAtDecision.detections,1);
                    testCase.verifyTrue(current.targetEstimateAtDecision.motionInitialized);
                end
            end
            testCase.verifyEmpty(first);
        end
        function aMovingBrakingLeadSuppliesPerceptionYawOnlyOnDetections(testCase)
            folder=testCase.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture());
            % This sensor fixture places the target outside the benchmark road.
            run=runJointOutputFeedbackScenario(Scenarios="hardBrakingLead",Speeds=15,Frames=49, ...
                Warmup=false,RequirePhysicalWitness=false,DropoutHolds=48,EgoYawOffsetRadians=.02,TargetPositionOffsetMeters=[0;15], ...
                RandomSeed=20261107,OutputDirectory=string(folder.Folder));
            testCase.assertEqual(run.results.outcome,"completed");
            data=jsondecode(fileread(run.results.source));
            seen=data.trace(47).rawSensorBlock(end);
            speed=data.initialPlantState.target(4)+data.initialPlantState.target(5)*seen.time;
            testCase.verifyGreaterThan(speed,0);
            testCase.verifyTrue(seen.radarAvailable);
            testCase.verifyEqual(seen.relativeHeading,-data.trace(47).stateAfterHold(3),AbsTol=1e-10);
            missed=data.trace(48).rawSensorBlock;
            testCase.verifyFalse(any([missed.radarAvailable]));
            testCase.verifyTrue(all(arrayfun(@(y) isempty(y.relativeHeading) || isnan(y.relativeHeading),missed)));
            seen=data.trace(49).rawSensorBlock(end);
            testCase.verifyEqual(seen.relativeHeading,-data.trace(49).stateAfterHold(3),AbsTol=1e-10);
        end
        function startupExercisesAvoidanceWithoutSeedingTheExperiment(testCase)
            folder=testCase.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture());
            speeds=[8,15,20];prepared=cell(size(speeds));
            % A private preparation must preserve the physical experiment and
            % its random stream. Deadline-gated choices can diverge later.
            budgets=struct('maximumSolveSeconds',2,'initializationSolveSeconds',12);
            for warmup=[true,false]
                campaign=runJointOutputFeedbackScenario(Frames=8,Speeds=speeds,Scenarios="stoppedLead", ...
                    ControllerConfiguration=struct('outputFeedback',budgets),Warmup=warmup, ...
                    RandomSeed=20261107,OutputDirectory=string(folder.Folder));
                for i=1:numel(speeds)
                    result=campaign.results(i);
                    testCase.assertEqual(result.outcome,"completed");
                    testCase.verifyEqual(result.compactSolversReadyBeforeFirstFrame,warmup);
                    testCase.verifyEqual(result.warmupAvoidanceContinuation,warmup);
                    testCase.verifyEqual(result.warmupFailure,"");
                    testCase.verifyEqual(result.timing.calls,8);
                    data=jsondecode(fileread(result.source));
                    testCase.verifyEqual(data.trace(1).time,0);
                    if warmup
                        prepared{i}=data;
                        calls=[data.trace.metadata];
                        testCase.verifyTrue(all([calls.nlpCacheHit]));
                        testCase.verifyEqual([calls.startupBuildSeconds],zeros(1,numel(calls)));
                        testCase.verifyGreaterThanOrEqual(result.warmupIpoptCalls,2);
                        testCase.verifyGreaterThan(result.warmupIpoptIterations,0);
                        testCase.verifyGreaterThan(result.startupWarmupSeconds,0);
                        testCase.verifyGreaterThanOrEqual(campaign.startupWarmupSeconds,result.startupWarmupSeconds);
                    else
                        testCase.verifyEqual(campaign.startupWarmupSeconds,0);
                        testCase.verifyEqual(result.warmupIpoptCalls,0);
                        testCase.verifyEqual(result.warmupIpoptIterations,0);
                        testCase.verifyEqual(prepared{i}.initialSensorSample,data.initialSensorSample);
                        testCase.verifyEqual(prepared{i}.initialPlantState,data.initialPlantState);
                        testCase.verifyEqual(prepared{i}.initialInformationContract,data.initialInformationContract);
                        testCase.verifyEqual([prepared{i}.trace.time],[data.trace.time]);
                        sameInput=all([prepared{i}.trace.input]==[data.trace.input],1);
                        prefix=find(~sameInput,1);
                        if isempty(prefix),prefix=numel(sameInput)+1;end
                        matched=1:prefix-1;
                        testCase.verifyEqual([prepared{i}.trace(matched).rawSensorBlock],[data.trace(matched).rawSensorBlock]);
                        testCase.verifyEqual([prepared{i}.trace(matched).stateAfterHold],[data.trace(matched).stateAfterHold]);
                        for experiment={prepared{i},data}
                            decisions=[experiment{1}.trace.metadata];
                            testCase.verifyTrue(all([decisions.deficitDescentMet] & [decisions.terminalSetEnforced]));
                        end
                    end
                end
            end
        end
        function failedPreparationProducesNoMeasuredScenario(testCase)
            folder=testCase.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture());
            cfg=struct('controller',struct('enforceRoadBoundaries',true));
            testCase.verifyError(@()runJointOutputFeedbackScenario(Frames=2,Speeds=8,Scenarios="stoppedLead", ...
                ControllerConfiguration=cfg,OutputDirectory=string(folder.Folder)), ...
                'collisionAvoidanceController:unsupportedCompactRoadConstraint');
            testCase.verifyEmpty(dir(fullfile(folder.Folder,'*.json')));
        end
        function transverseCruiseCorrectionKeepsThePassingFootprintOnTheRoad(testCase)
            dirFixture=testCase.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture());
            cfg=collisionAvoidanceControllerConfig();
            cfg.target.observerDomain=collisionThreatContract(strings(1,0),[8,15,20], ...
                WindowSeconds=20,ControllerConfiguration=cfg);
            campaign=runJointOutputFeedbackScenario(Frames=160,Speeds=8,Scenarios="intersectionCrossing", ...
                RandomSeed=20261107,ControllerConfiguration=cfg,OutputDirectory=string(dirFixture.Folder));
            testCase.assertEqual(campaign.results.outcome,"completed");
            data=jsondecode(fileread(campaign.results.source));
            [~,~,road,physical]=collisionThreatScenario("intersectionCrossing",struct('referenceSpeed',8));
            shape=[physical.vehicle.length/2;physical.vehicle.width/2;physical.vehicle.rectangleOffset];
            margin=arrayfun(@(f)scenarioRoadFootprintMargin(f.stateAfterHold(1:3),shape, ...
                road,road.scenarioHalfWidthMeters),data.trace);
            testCase.verifyGreaterThanOrEqual(min(margin),0);
            testCase.verifyFalse(data.sampledCollisionDetected);
            meta=[data.trace.metadata];
            testCase.verifyTrue(all([meta.deficitDescentMet]));
        end

        function aSlowTerminalHandoffCanPassTheLeadAndRecoverCruise(testCase)
            folder=testCase.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture());
            cfg=collisionAvoidanceControllerConfig();
            cfg.target.observerDomain=collisionThreatContract(strings(1,0),[8,15,20], ...
                WindowSeconds=20,ControllerConfiguration=cfg);
            campaign=runJointOutputFeedbackScenario(Scenarios="stoppedLead",Speeds=8,Frames=400, ...
                RandomSeed=20261107,ControllerConfiguration=cfg,OutputDirectory=string(folder.Folder));
            testCase.assertEqual(campaign.results.outcome,"completed");
            data=jsondecode(fileread(campaign.results.source));
            testCase.verifyGreaterThan(data.minimumReplayClearanceMeters,0);
            decisions=[data.trace.metadata];
            testCase.verifyTrue(all([decisions.deficitDescentMet] & [decisions.terminalSetEnforced]));
            shape=[cfg.vehicle.length/2;cfg.vehicle.width/2;cfg.vehicle.rectangleOffset];
            curve=struct('origin',[0;0],'heading',0,'curvature',0);
            margins=arrayfun(@(f)scenarioRoadFootprintMargin(f.stateAfterHold(1:3),shape, ...
                curve,data.physicalWitness.halfWidthMeters),data.trace);
            testCase.verifyGreaterThanOrEqual(min(margins),0);
            framesPerSecond=round(1/cfg.controller.sampleTime);
            final=[data.trace(end-framesPerSecond+1:end).stateAfterHold];
            testCase.verifyLessThanOrEqual(max(abs(final(2,:))),.1);
            testCase.verifyLessThanOrEqual(max(abs(atan2(sin(final(3,:)),cos(final(3,:))))),pi/180);
            testCase.verifyLessThanOrEqual(max(abs(hypot(final(4,:),final(5,:))-8)),.1);
            testCase.verifyLessThanOrEqual(max(abs(final(5,:))),.05);
            testCase.verifyLessThanOrEqual(max(abs(final(6,:))),.01);
        end

        function crossingRetainsCertifiedControlsAfterBrakingToRest(testCase)
            folder=testCase.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture());
            cfg=collisionAvoidanceControllerConfig();
            cfg.target.observerDomain=collisionThreatContract(strings(1,0),[8,15,20], ...
                WindowSeconds=20,ControllerConfiguration=cfg);
            run=runJointOutputFeedbackScenario(Scenarios="crossing",Speeds=15,Frames=180, ...
                RandomSeed=20261107,ControllerConfiguration=cfg,OutputDirectory=string(folder.Folder));
            testCase.assertEqual(run.results.outcome,"completed");
            data=jsondecode(fileread(run.results.source));
            decisions=[data.trace.metadata];
            active=[decisions.collisionTargetActive];
            states=[data.trace(active).stateAfterHold];
            testCase.verifyLessThan(min(states(4,:)),.1);
            testCase.verifyTrue(all([decisions(active).terminalSetEnforced]));
            testCase.verifyEqual([decisions(active).pcbfValue],zeros(1,nnz(active)));
            testCase.verifyGreaterThan(data.minimumReplayClearanceMeters,0);
        end

        function firstStoppedLeadEncounterReachesZeroDeficitWithIpopt(testCase)
            folder=testCase.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture());
            campaign=runJointOutputFeedbackScenario(Frames=8,Speeds=15,Scenarios="stoppedLead", ...
                RandomSeed=20261107,OutputDirectory=string(folder.Folder));
            testCase.assertEqual(campaign.results.outcome,"completed");
            data=jsondecode(fileread(campaign.results.source));
            active=find(arrayfun(@(frame) frame.metadata.collisionTargetActive,data.trace),1);
            testCase.assertNotEmpty(active);
            info=data.trace(active).metadata;
            testCase.verifyEqual(active,find(arrayfun(@(frame)frame.metadata.targetEstimateReady,data.trace),1));
            testCase.verifyEqual(info.callBudgetSeconds,data.configuration.outputFeedback.initializationSolveSeconds);
            testCase.verifyEqual(string(info.solver),"casadiIpoptCompactPcbf");
            testCase.verifyEqual(info.initializationTrajectoryCount,1);
            testCase.verifyGreaterThanOrEqual(info.nlpAttempts,1);
            testCase.verifyGreaterThan(info.nlpIterations,0);
            testCase.verifyNotEqual(string(info.ipoptStatus),"notCalled");
            testCase.verifyTrue(info.nonlinearValidationPerformed && info.terminalSetEnforced);
            testCase.verifyEqual(info.pcbfValue,0,AbsTol=128*eps(1)*info.horizonSteps);
            testCase.verifyLessThanOrEqual(info.maximumConstraintViolation,data.configuration.outputFeedback.nlpTolerance);
            testCase.verifyLessThanOrEqual(info.terminalValue,data.configuration.outputFeedback.nlpTolerance);
        end
        function cruiseRefinementPreservesTheMinimumSafetyDeficit(testCase)
            folder=testCase.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture());
            cfg=collisionAvoidanceControllerConfig();
            cfg.target.observerDomain=collisionThreatContract(strings(1,0),[8 15 20], ...
                WindowSeconds=20,ControllerConfiguration=cfg);
            campaign=runJointOutputFeedbackScenario(Frames=10,Speeds=15,Scenarios="stoppedLead", ...
                RandomSeed=20261107,ControllerConfiguration=cfg,OutputDirectory=string(folder.Folder));
            testCase.assertEqual(campaign.results.outcome,"completed");
            data=jsondecode(fileread(campaign.results.source));
            frames=[data.trace.metadata];
            improved=frames([frames.interventionCostChange]<0 & [frames.pcbfValue]==0);
            testCase.assertNotEmpty(improved);
            testCase.verifyTrue(all([improved.deficitDescentMet]));
            testCase.verifyLessThanOrEqual(max([improved.terminalValue]),cfg.outputFeedback.nlpTolerance);
            testCase.verifyTrue(all([improved.nonlinearValidationPerformed]));
        end
        function aCrossingReachesZeroDeficitWithinFiveIpoptIterations(testCase,crossingSpeed,crossingEncounter)
            folder=testCase.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture());
            cfg=collisionAvoidanceControllerConfig();
            cfg.target.observerDomain=collisionThreatContract(strings(1,0),[8,15,20], ...
                WindowSeconds=20,ControllerConfiguration=cfg);
            cfg.outputFeedback.nlpMaximumIterations=5;
            frames=3;
            if crossingEncounter=="trafficCrossing",frames=40;end
            run=runJointOutputFeedbackScenario(Scenarios=crossingEncounter,Speeds=crossingSpeed,Frames=frames, ...
                RandomSeed=20261107,ControllerConfiguration=cfg,OutputDirectory=string(folder.Folder));
            testCase.assertEqual(run.results.outcome,"completed");
            data=jsondecode(fileread(run.results.source));
            metadata=[data.trace.metadata];
            first=find([metadata.collisionTargetActive],1);
            testCase.assertNotEmpty(first);
            testCase.assertLessThan(first,numel(metadata));
            admission=metadata(first);
            testCase.verifyGreaterThan(admission.initialPeakClearanceDeficitMeters,0);
            testCase.verifyEqual(admission.nlpAttempts,1);
            testCase.verifyEqual(admission.pcbfValue,0);
            testCase.verifyTrue(admission.primaryOptimumComputed && admission.terminalSetEnforced);
            testCase.verifyLessThanOrEqual(admission.maximumConstraintViolation,cfg.outputFeedback.nlpTolerance);
            testCase.verifyEqual(metadata(first+1).inheritedDeficitCap,0);
            testCase.verifyTrue(metadata(first+1).deficitDescentMet);
        end
        function aStalledCrossingReachesZeroDeficitAndRetainsItsPlan(testCase)
            folder=testCase.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture());
            run=runJointOutputFeedbackScenario(Scenarios="trafficCrossing",Speeds=15,Frames=400, ...
                RandomSeed=20261104,OutputDirectory=string(folder.Folder));
            testCase.assertEqual(run.results.outcome,"completed");
            data=jsondecode(fileread(run.results.source));
            metadata=[data.trace.metadata];
            first=find([metadata.collisionTargetActive],1);
            testCase.assertNotEmpty(first);
            testCase.assertLessThan(first,numel(metadata));
            admission=metadata(first);
            testCase.verifyGreaterThan(admission.initialPeakClearanceDeficitMeters,0);
            testCase.verifyEqual(admission.pcbfValue,0);
            testCase.verifyTrue(admission.primaryOptimumComputed && admission.terminalSetEnforced);
            testCase.verifyLessThanOrEqual(admission.maximumConstraintViolation,data.configuration.outputFeedback.nlpTolerance);
            testCase.verifyEqual(metadata(first+1).inheritedDeficitCap,0);
            testCase.verifyTrue(all([metadata(first+1:end).deficitDescentMet]));
            testCase.verifyFalse(data.nodeCollisionDetected || data.sampledCollisionDetected);
        end
        function aSeparatedCrossingUsesFewDirectionsToRecoverTerminalMembership(testCase,earlyHandoff)
            folder=testCase.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture());
            cfg=collisionAvoidanceControllerConfig();
            cfg.target.observerDomain=collisionThreatContract(strings(1,0),[8,15,20], ...
                WindowSeconds=20,ControllerConfiguration=cfg);
            cfg.outputFeedback.earlyHandoff=earlyHandoff;
            cfg.controller.maximumHorizonSteps=240;
            cfg.outputFeedback.nlpMaximumIterations=8;
            run=runJointOutputFeedbackScenario(Scenarios="curvedCrossing",Speeds=8,Frames=3, ...
                RandomSeed=20261108,ControllerConfiguration=cfg,OutputDirectory=string(folder.Folder));
            testCase.assertEqual(run.results.outcome,"completed");
            data=jsondecode(fileread(run.results.source));
            info=data.trace(2).metadata;
            testCase.verifyEqual(info.initialPeakClearanceDeficitMeters,0);
            testCase.verifyGreaterThan(info.initialNlpViolation,cfg.outputFeedback.nlpTolerance);
            testCase.verifyEqual(info.initializationTrajectoryCount,1);
            testCase.verifyTrue(info.normalCorrectionAccepted && info.nonlinearValidationPerformed);
            % The projection supplies directions even when the optional
            % IPOPT call cannot fit the period. A zero-loss acquisition in
            % early handoff mode must skip that call regardless of timing.
            testCase.verifyGreaterThan(info.normalCorrectionRank,0);
            testCase.verifyLessThan(info.normalCorrectionRank,info.nlpVariables);
            testCase.verifyTrue(info.normalCorrectionVariables==0 || ...
                (~earlyHandoff && info.normalCorrectionVariables==info.normalCorrectionRank));
            testCase.verifyEqual(info.pcbfValue,0);
            testCase.verifyLessThanOrEqual(info.terminalValue,cfg.outputFeedback.nlpTolerance);
            testCase.verifyEqual(data.trace(3).metadata.inheritedDeficitCap,0);
            testCase.verifyTrue(data.trace(3).metadata.deficitDescentMet);
        end
        function aJointClearanceAndTerminalDeficitFitsAShortIpoptSolve(testCase,jointDeficitCase)
            folder=testCase.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture());
            cfg=collisionAvoidanceControllerConfig();
            cfg.target.observerDomain=collisionThreatContract(strings(1,0),[8,15,20], ...
                WindowSeconds=20,ControllerConfiguration=cfg);
            cfg.outputFeedback.nlpMaximumIterations=jointDeficitCase.iterations;
            run=runJointOutputFeedbackScenario(Scenarios=jointDeficitCase.name,Speeds=jointDeficitCase.speed,Frames=3, ...
                RandomSeed=jointDeficitCase.seed,ControllerConfiguration=cfg,OutputDirectory=string(folder.Folder));
            testCase.assertEqual(run.results.outcome,"completed");
            data=jsondecode(fileread(run.results.source));
            info=data.trace(2).metadata;
            testCase.verifyGreaterThan(info.initialPeakClearanceDeficitMeters,0);
            testCase.verifyGreaterThan(info.initialNlpViolation,cfg.outputFeedback.nlpTolerance);
            testCase.verifyEqual(info.nlpAttempts,1);
            testCase.verifyEqual(info.pcbfValue,0);
            testCase.verifyLessThanOrEqual(info.terminalValue,cfg.outputFeedback.nlpTolerance);
            testCase.verifyTrue(data.trace(3).metadata.deficitDescentMet);
        end
        function aShiftedPlanPreservesAnInheritedZeroDeficit(testCase)
            folder=testCase.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture());
            cfg=collisionAvoidanceControllerConfig();
            cfg.target.observerDomain=collisionThreatContract(strings(1,0),[8,15,20], ...
                WindowSeconds=20,ControllerConfiguration=cfg);
            run=runJointOutputFeedbackScenario(Scenarios="brakingLead",Speeds=8,Frames=60, ...
                ControllerConfiguration=cfg,RandomSeed=20261107,OutputDirectory=string(folder.Folder));
            testCase.assertEqual(run.results.outcome,"completed");
            data=jsondecode(fileread(run.results.source));
            frames=[data.trace.metadata];
            active=frames([frames.collisionTargetActive] & string({frames.budgetPhase})=="continuation");
            testCase.assertNotEmpty(active);
            timing=data.certificateTiming;
            testCase.verifyEqual(timing.activeContinuations,numel(active));
            testCase.verifyEqual(timing.inheritedContinuations,sum([active.retainedFinePlanUsed]));
            testCase.verifyEqual(timing.certifiedCandidatesPerContinuation,mean([active.certifiedCandidates]));
            testCase.verifyGreaterThanOrEqual([active.certificateAttempts],[active.certifiedCandidates]);
            testCase.verifyGreaterThanOrEqual([active.certifiedCandidates],ones(size(active)));
            testCase.verifyEqual([active.inheritedDeficitCap],zeros(size(active)));
            testCase.verifyEqual([active.pcbfValue],zeros(size(active)));
            testCase.verifyTrue(all([active.deficitDescentMet] & [active.terminalSetEnforced]));
            testCase.verifyFalse(data.nodeCollisionDetected || data.sampledCollisionDetected);
        end
        function aHeadOnCorrectionRecoversTheDesignClearance(testCase)
            folder=testCase.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture());
            cfg=collisionAvoidanceControllerConfig();
            cfg.target.observerDomain=collisionThreatContract(strings(1,0),[8,15,20], ...
                WindowSeconds=20,ControllerConfiguration=cfg);
            run=runJointOutputFeedbackScenario(Scenarios="headOn",Speeds=8,Frames=6, ...
                RandomSeed=20261107,ControllerConfiguration=cfg,OutputDirectory=string(folder.Folder));
            testCase.assertEqual(run.results.outcome,"completed");
            data=jsondecode(fileread(run.results.source));
            frames=[data.trace.metadata];
            active=frames([frames.collisionTargetActive]);
            testCase.assertNotEmpty(active);
            testCase.verifyFalse(data.sampledCollisionDetected || data.nodeCollisionDetected);
            testCase.verifyTrue(all([active.deficitDescentMet] & [active.terminalSetEnforced]));
            testCase.verifyLessThanOrEqual(max([active.terminalValue]),cfg.outputFeedback.nlpTolerance);
            % The first correction has a brief interior deficit. Even the
            % sum of the hold means understates that pointwise peak.
            testCase.verifyTrue(active(1).normalCorrectionAccepted);
            testCase.verifyGreaterThan(active(1).normalCorrectionSteps,1);
            testCase.verifyLessThan(active(1).normalCorrectionRank,active(1).nlpVariables);
            forecasts=[data.trace([frames.collisionTargetActive]).forecast];
            margin=cfg.outputFeedback.clearanceMeters;
            testCase.verifyFalse(active(1).positiveGapRequired);
            testCase.verifyTrue(all([active(2:end).positiveGapRequired]));
            testCase.verifyEqual([forecasts.representedGapLowerMeters], ...
                margin-[active.peakDeficitMeters],AbsTol=1e-12);
            testCase.verifyLessThan(forecasts(1).representedGapLowerMeters,margin-active(1).pcbfValue);
            testCase.verifyLessThanOrEqual(forecasts(end).representedGapLowerMeters,margin);
            testCase.verifyEqual(active(end).pcbfValue,0);
            for k=2:numel(active)
                testCase.verifyLessThanOrEqual(active(k).labelTotalDeficitMeterSeconds, ...
                    active(k).inheritedLabelTotalMeterSeconds+1e-10);
            end
        end
        function aShortCorrectionProtectsTheFullEncounter(testCase)
            folder=testCase.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture());
            cfg=collisionAvoidanceControllerConfig();
            cfg.target.observerDomain=collisionThreatContract(strings(1,0),[8,15,20], ...
                WindowSeconds=20,ControllerConfiguration=cfg);
            run=runJointOutputFeedbackScenario(Scenarios="trafficHeadOn",Speeds=8,Frames=33, ...
                RandomSeed=20261107,ControllerConfiguration=cfg,OutputDirectory=string(folder.Folder));
            testCase.assertEqual(run.results.outcome,"completed");
            data=jsondecode(fileread(run.results.source));
            frames=[data.trace.metadata];
            encounter=find([frames.collisionTargetActive],1);
            testCase.assertNotEmpty(encounter);
            info=frames(encounter);
            testCase.verifyGreaterThan(info.initialPeakClearanceDeficitMeters,0);
            testCase.verifyEqual(info.pcbfValue,0);
            testCase.verifyTrue(info.terminalSetEnforced && info.nonlinearValidationPerformed);
            testCase.verifyLessThanOrEqual(info.terminalValue,cfg.outputFeedback.nlpTolerance);
            testCase.verifyEqual(frames(encounter+1).inheritedDeficitCap,0);
            testCase.verifyTrue(frames(encounter+1).deficitDescentMet);
            testCase.verifyFalse(data.nodeCollisionDetected || data.sampledCollisionDetected);
        end
        function aStalledLeadAvoidanceSearchRetainsAFeasibleContinuation(testCase)
            folder=testCase.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture());
            cfg=collisionAvoidanceControllerConfig();
            cfg.target.observerDomain=collisionThreatContract(strings(1,0),[8,15,20], ...
                WindowSeconds=20,ControllerConfiguration=cfg);
            run=runJointOutputFeedbackScenario(Scenarios="trafficBrakingLead",Speeds=15,Frames=40, ...
                ControllerConfiguration=cfg,RandomSeed=20261107,OutputDirectory=string(folder.Folder));
            testCase.assertEqual(run.results.outcome,"completed");
            data=jsondecode(fileread(run.results.source));
            frames=[data.trace.metadata];active=frames([frames.collisionTargetActive]);
            testCase.assertNotEmpty(active);
            testCase.verifyTrue(all([active.deficitDescentMet] & [active.terminalSetEnforced]));
            testCase.verifyLessThanOrEqual(max([active.initializationTrajectoryCount]),1);
            testCase.verifyFalse(data.nodeCollisionDetected || data.sampledCollisionDetected);
        end

        function aTireDomainCrossingCanReachZeroDeficitInOneIpoptIteration(testCase)
            folder=testCase.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture());
            cfg=collisionAvoidanceControllerConfig();
            cfg.target.observerDomain=collisionThreatContract(strings(1,0),[8,15,20], ...
                WindowSeconds=20,ControllerConfiguration=cfg);
            cfg.outputFeedback.nlpMaximumIterations=1;
            run=runJointOutputFeedbackScenario(Scenarios="trafficBrakingLead",Speeds=15,Frames=3, ...
                RandomSeed=20261107,ControllerConfiguration=cfg,OutputDirectory=string(folder.Folder));
            testCase.assertEqual(run.results.outcome,"completed");
            data=jsondecode(fileread(run.results.source));
            admission=data.trace(2).metadata;
            testCase.verifyGreaterThan(admission.initialPeakClearanceDeficitMeters,0);
            testCase.verifyEqual(admission.initializationTrajectoryCount,1);
            testCase.verifyEqual(admission.nlpAttempts,1);
            testCase.verifyLessThanOrEqual(admission.nlpIterations,1);
            testCase.verifyEqual(admission.pcbfValue,0);
            testCase.verifyTrue(admission.primaryOptimumComputed && admission.nonlinearValidationPerformed);
            testCase.verifyLessThanOrEqual(admission.maximumConstraintViolation,cfg.outputFeedback.nlpTolerance);
            testCase.verifyLessThanOrEqual(admission.terminalValue,cfg.outputFeedback.nlpTolerance);
            testCase.verifyEqual(data.trace(3).metadata.inheritedDeficitCap,0);
            testCase.verifyTrue(data.trace(3).metadata.deficitDescentMet);
        end
        function difficultAcquisitionAndWarmupReturnAValidatedCommand(testCase,acquisitionEncounter)
            folder=testCase.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture());
            writelines(["function varargout=fmincon(varargin)"
                "error('compactPredictiveControlTest:forbiddenSolver','Unexpected fmincon call');"
                "end"],fullfile(folder.Folder,'fmincon.m'));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(folder.Folder));
            campaign=runJointOutputFeedbackScenario(Frames=9,Speeds=15,Scenarios=acquisitionEncounter, ...
                RandomSeed=20261108,OutputDirectory=string(folder.Folder));
            data=jsondecode(fileread(campaign.results.source));
            testCase.verifyTrue(data.compactSolversReadyBeforeFirstFrame);
            testCase.verifyEmpty(data.warmupFailure);
            testCase.assertEqual(string(data.outcome),"completed",string(data.failure));
            active=find(arrayfun(@(step)step.metadata.collisionTargetActive,data.trace));
            testCase.assertNotEmpty(active);
            info=data.trace(active(end)).metadata;
            testCase.verifyTrue(info.deficitDescentMet && info.terminalSetEnforced);
            testCase.verifyEqual(data.trace(active(1)).metadata.initializationTrajectoryCount,1);
            testCase.verifyEqual(info.initializationTrajectoryCount,double(numel(active)==1));
            testCase.verifyLessThanOrEqual(info.terminalValue,data.configuration.outputFeedback.nlpTolerance);
            testCase.verifyGreaterThan(data.minimumNodeClearanceMeters,0);
        end
        function aPenetratingFieldRolloutInitializesTheDualSolve(testCase)
            folder=testCase.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture());
            campaign=runJointOutputFeedbackScenario(Frames=12,Speeds=15,Scenarios="intersectionCrossing", ...
                RandomSeed=20261107,OutputDirectory=string(folder.Folder));
            testCase.assertEqual(campaign.results.outcome,"completed");
            data=jsondecode(fileread(campaign.results.source));
            initial=data.initialInformationContract;
            testCase.assertNumElements(initial,1);
            testCase.verifyEqual(initial.initialEgoState,data.initialPlantState.ego);
            testCase.verifyEqual(data.trace(1).metadata.egoStateErrorBound,zeros(6,1));
            testCase.verifyEqual([data.trace.posteriorCount],ones(1,numel(data.trace)));
            active=find(arrayfun(@(step)step.metadata.collisionTargetActive,data.trace),1);
            testCase.assertNotEmpty(active);
            info=data.trace(active).metadata;
            testCase.verifyGreaterThan(info.initialPeakClearanceDeficitMeters,data.configuration.outputFeedback.clearanceMeters);
            testCase.verifyEqual(info.initializationTrajectoryCount,1);
            testCase.verifyTrue(info.deficitDescentMet);
            testCase.verifyTrue(info.nonlinearValidationPerformed && info.terminalSetEnforced);
            testCase.verifyLessThanOrEqual(info.pcbfValue,data.configuration.outputFeedback.nlpTolerance);
            testCase.verifyLessThanOrEqual(info.maximumConstraintViolation,data.configuration.outputFeedback.nlpTolerance);
        end
        function theConnectionCanSteerAfterTheSameAvoidancePrefixAndShift(testCase)
            folder=testCase.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture());
            cfg=collisionAvoidanceControllerConfig();
            cfg.target.observerDomain=collisionThreatContract(strings(1,0),[8,15,20], ...
                WindowSeconds=20,ControllerConfiguration=cfg);
            run=runJointOutputFeedbackScenario(Scenarios="crossing",Speeds=8,Frames=3, ...
                ControllerConfiguration=cfg,RandomSeed=20261107,OutputDirectory=string(folder.Folder));
            testCase.assertEqual(run.results.outcome,"completed");
            data=jsondecode(fileread(run.results.source));
            cfg.referenceSpeed=8;cfg.model.speedMaximum=data.configuration.model.speedMaximum;
            [~,~,reference,cfg]=collisionThreatScenario("crossing",cfg);
            block=struct('kind',"jointSensorBlock-v1",'time',0,'heldInput',[0;0], ...
                'samples',data.initialSensorSample,'initialEgoState',data.initialInformationContract.initialEgoState);
            [first,~,~,prior]=collisionAvoidanceController(block,[],reference,cfg,[]);
            block=struct('kind',"jointSensorBlock-v1",'time',data.trace(2).time, ...
                'heldInput',first.actuatorInput,'samples',data.trace(1).rawSensorBlock);
            [command,inputs,prediction,state]=collisionAvoidanceController(block,[],reference,cfg,prior);
            window=prediction.metadata.predictionWindow;
            testCase.assertGreaterThan(window.avoidanceSteps,0);
            testCase.assertGreaterThan(window.connectionSteps,0);
            testCase.verifyEqual(size(inputs,2),window.avoidanceSteps+window.connectionSteps);
            testCase.verifyTrue(ismember(window.avoidanceSteps,state.boundaries));
            testCase.verifyTrue(state.terminal.member);
            testCase.verifyEqual(state.pcbfDeficit,0,AbsTol=cfg.outputFeedback.nlpTolerance);
            law=terminalSafeSet.continuationControl(cfg,true);
            fixed=[inputs(:,1:window.avoidanceSteps),repmat(law,1,window.connectionSteps)];
            replay=struct('operation',"validateInputSequence",'cfg',cfg,'hypotheses',prediction.information, ...
                'input',block.heldInput,'inputs',inputs);
            valid=solvePredictiveControl("outputFeedback",replay);
            testCase.verifyTrue(valid.accepted);
            replay.inputs=fixed;
            fixedResult=solvePredictiveControl("outputFeedback",replay);
            firstLeg=1:window.avoidanceSteps+1;
            testCase.verifyEqual(valid.trajectories{1}.collisionEgo(:,firstLeg), ...
                fixedResult.trajectories{1}.collisionEgo(:,firstLeg),AbsTol=1e-12);
            testCase.verifyGreaterThan(norm(valid.trajectories{1}.collisionEgo(:,end)- ...
                fixedResult.trajectories{1}.collisionEgo(:,end)),1e-5);
            block=struct('kind',"jointSensorBlock-v1",'time',data.trace(3).time, ...
                'heldInput',command.actuatorInput,'samples',data.trace(2).rawSensorBlock);
            [~,shifted,next]=collisionAvoidanceController(block,[],reference,cfg,state);
            testCase.verifyEqual(shifted(:,1),data.trace(3).input);
            testCase.verifyTrue(next.metadata.deficitDescentMet);
            testCase.verifyEqual(next.metadata.inheritedDeficitCap,sum(state.stageDeficits(2:end)));
            testCase.verifyTrue(next.scenarios{1}.terminal.member);
        end
        function uncertainEncounterReturnsToTheGivenCruise(testCase,uncertainEncounter)
            folder=testCase.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture());
            frames=400;
            if uncertainEncounter=="brakingLead"
                % The gently braking lead can remain in range past 20 s.
                frames=800;
            end
            campaign=runJointOutputFeedbackScenario(Scenarios=uncertainEncounter,Speeds=15, ...
                Frames=frames,RandomSeed=20261107,OutputDirectory=string(folder.Folder));
            record=campaign.results;
            testCase.assertEqual(record.outcome,"completed",record.failure);
            data=jsondecode(fileread(record.source));
            testCase.verifyGreaterThan(data.minimumNodeClearanceMeters,0);
            testCase.verifyGreaterThan(data.minimumReplayClearanceMeters,0);
            meta=[data.trace.metadata];
            testCase.verifyTrue(all([meta.terminalSetEnforced] & [meta.deficitDescentMet]));
            testCase.verifyLessThanOrEqual(max([meta.initializationTrajectoryCount]),1);
            if any(uncertainEncounter==["headOn","trafficHeadOn","curvedHeadOn","acceleratingHeadOn"])
                testCase.verifyEqual([meta.activeScenarioCount],[meta.hypothesisCount]);
                for k=1:numel(data.trace)
                    samples=data.trace(k).rawSensorBlock;
                    testCase.assertFalse(any(arrayfun(@(s) ~isempty(s.relativeHeading) && isfinite(s.relativeHeading),samples)));
                end
            end
            cfg=collisionAvoidanceControllerConfig();[x,~,road,cfg]=collisionThreatScenario(uncertainEncounter,cfg);
            stub=struct('position',x(1:2),'yaw',x(3),'speed',x(4),'lateralVelocity',x(5),'yawRate',x(6));
            [~,lane]=readControllerInputs(stub,[],road,cfg);
            frame=predictiveSafetyGeometry.roadFrame(lane,struct);
            trim=nonlinearBicycleModel.operatingPoint(cfg,frame(4));
            samples=round(1/cfg.controller.sampleTime);
            for k=numel(data.trace)-samples:numel(data.trace)
                err=nonlinearBicycleModel.error(data.trace(k).stateAfterHold,lane,trim);
                testCase.verifyLessThanOrEqual(abs(err),[.1;pi/180;.1;.05;.01]);
            end
        end

        function clearRoadSteadyTurnIsAPublicControllerEquilibrium(testCase)
            cfg=testCase.cfg;cfg.referenceSpeed=30;cfg.tire.frictionCoefficient=[.65;.65];
            [x,~,road,cfg]=collisionThreatScenario("curvedHeadOn",cfg);
            trim=nonlinearBicycleModel.operatingPoint(cfg,road.referenceCurve.curvature);
            block=localBlock(cfg,30);block.initialHypotheses.ego=x;block.heldInput=trim.input;
            block.samples=solvePredictiveControl('outputFeedback',struct('operation',"sensor",'cfg',cfg, ...
                'hypothesis',block.initialHypotheses,'input',trim.input,'time',0));
            [command,~,p,prior]=collisionAvoidanceController(block,[],road,cfg,[]);
            testCase.verifyEqual(command.actuatorInput,trim.input,AbsTol=1e-12);
            testCase.verifyFalse(p.metadata.collisionTargetActive);
            [command,~,p]=collisionAvoidanceController(localNextBlock(prior,cfg),[],road,cfg,prior);
            testCase.verifyEqual(command.actuatorInput,trim.input,AbsTol=1e-10);
            testCase.verifyTrue(p.scenarios{1}.terminal.member);
        end
        function sensorBlockPropagationPreservesEachSurvivingHypothesis(testCase)
            cfg=testCase.cfg;
            cfg.outputFeedback.noiseBounds=[.1;1;.1;.1];
            first=testCase.block.initialHypotheses;
            first.target=[12;3;pi/2;2;0;.01;1.6;2.4;.95;0;0];
            second=first;second.parameters=[.98;1;1.02;1];
            displaced=first;displaced.target(1)=displaced.target(1)+1;
            input=[.03;-.12];
            prior=struct('time',0,'appliedInput',input,'hypotheses',[first,displaced,second]);
            for samplesPerHold=[2,4]
                cfg.outputFeedback.sensorPeriod=cfg.controller.sampleTime/samplesPerHold;
                block=localNextBlock(prior,cfg);
                for j=2:samplesPerHold,block.samples(j).radarAvailable=false;end
                [posterior,info]=solvePredictiveControl('outputFeedback',struct('operation',"condition", ...
                    'cfg',cfg,'hypotheses',prior.hypotheses,'block',block,'initial',false));
                expected=[localAdvanceHold(first,input,cfg),localAdvanceHold(second,input,cfg)];
                testCase.verifyEqual(info.retainedIndices,[1,3]);
                testCase.verifyEqual(posterior,expected);
                testCase.verifyNotEqual(posterior(1).ego,posterior(2).ego);
            end
        end
        function targetForecastAtEachBoundaryUsesItsCurrentMotionClock(testCase)
            cfg=testCase.cfg;block=localBlock(cfg,0);
            truth=block.initialHypotheses;
            truth.target=[15;8;.25;2;-1;.02;1.6;2.4;1;0;0];
            block.initialEgoState=truth.ego;block.initialHypotheses=truth;
            block.samples=solvePredictiveControl("outputFeedback",struct('operation',"sensor", ...
                'cfg',cfg,'hypothesis',truth,'input',block.heldInput,'time',0));
            state=[];
            for k=1:3
                [~,~,prediction,state]=collisionAvoidanceController(block,[],[],cfg,state);
                testCase.assertTrue(prediction.metadata.collisionTargetActive);
                q=state.hypotheses(1).target;trace=prediction.scenarios{1};
                exact=predictiveSafetyGeometry.predictTarget(q,trace.collisionTimes);
                testCase.verifyEqual(trace.targets,exact,AbsTol=1e-11);
                block=localNextBlock(state,cfg);
            end
        end
        function aShiftedCachedPlanEqualsFreshPropagation(testCase,cacheSpeed,cacheMesh)
            cfg=testCase.cfg;cfg.outputFeedback.validationSubsteps=cacheMesh;
            cfg.referenceSpeed=max(.5,cacheSpeed);
            cfg.outputFeedback.maximumSolveSeconds=1e-12;
            if cacheSpeed==0,cfg.actuation.brakingRatioMaximum=0;end
            block=localBlock(cfg,cacheSpeed);
            block.initialEgoState=block.initialHypotheses.ego;
            [~,~,~,prior]=collisionAvoidanceController(block,[],[],cfg,[]);
            block=localNextBlock(prior,cfg);
            [~,inputs,prediction]=collisionAvoidanceController(block,[],[],cfg,prior);
            fresh=rmfield(prior,'retainedTrajectories');
            [~,expectedInputs,expected]=collisionAvoidanceController(block,[],[],cfg,fresh);
            testCase.verifyEqual(inputs,expectedInputs);
            testCase.verifyEqual(prediction.scenarios,expected.scenarios);
            oldRoot=prior.retainedTrajectories{1}.collisionEgo(:,2);
            sameRoot=isequal(oldRoot,prediction.scenarios{1}.collisionEgo(:,1));
            if cacheSpeed==0,testCase.verifyTrue(sameRoot);end
            if sameRoot
                testCase.verifyGreaterThan(prediction.metadata.inheritedReusedHolds,0);
            else
                testCase.verifyEqual(prediction.metadata.inheritedReusedHolds,0);
            end
            testCase.verifyTrue(prediction.scenarios{1}.terminal.member);
            testCase.verifyEqual(prediction.metadata.pcbfValue,0);
        end
        function staleTrajectoryMetadataRequiresFreshPropagation(testCase)
            [cfg,prior]=localRetainedPlan(testCase.cfg,3);
            block=localNextBlock(prior,cfg);
            [~,expectedInputs,expected]=collisionAvoidanceController(block,[],[],cfg, ...
                rmfield(prior,'retainedTrajectories'));
            for change=["root","parameters","mesh","integrationRule","input"]
                changed=prior;old=changed.retainedTrajectories{1};
                switch change
                    case "root",old.collisionEgo(1,2)=old.collisionEgo(1,2)+.01;
                    case "parameters",old.parameters(3)=old.parameters(3)+.01;
                    case "mesh",old.validationSubsteps=2*old.validationSubsteps;
                    case "integrationRule",old=rmfield(old,'integrationRule');
                    case "input",old.inputs(1,2)=old.inputs(1,2)+.01;
                end
                changed.retainedTrajectories{1}=old;
                [~,inputs,prediction]=collisionAvoidanceController(block,[],[],cfg,changed);
                testCase.verifyEqual(inputs,expectedInputs);
                testCase.verifyEqual(prediction.scenarios,expected.scenarios);
                testCase.verifyEqual(prediction.metadata.inheritedReusedHolds,0);
            end
        end
        function aChangedLaterInputReusesOnlyTheUnchangedPrefix(testCase)
            cfg=testCase.cfg;cfg.actuation.brakingRatioMaximum=0;
            cfg.outputFeedback.maximumSolveSeconds=1e-12;
            block=localBlock(cfg,0);block.initialEgoState=block.initialHypotheses.ego;
            [~,~,~,prior]=collisionAvoidanceController(block,[],[],cfg,[]);
            prior.fineControls(1,8)=.03;
            block=localNextBlock(prior,cfg);
            [~,inputs,prediction]=collisionAvoidanceController(block,[],[],cfg,prior);
            [~,expectedInputs,expected]=collisionAvoidanceController(block,[],[],cfg, ...
                rmfield(prior,'retainedTrajectories'));
            testCase.verifyEqual(inputs,expectedInputs);
            testCase.verifyEqual(prediction.scenarios,expected.scenarios);
            testCase.verifyGreaterThan(prediction.metadata.inheritedReusedHolds,0);
            testCase.verifyLessThan(prediction.metadata.inheritedReusedHolds,7);
        end
        function posteriorPruningUsesTheSurvivingTrajectory(testCase)
            cfg=testCase.cfg;cfg.outputFeedback.maximumSolveSeconds=1e-12;
            cfg.outputFeedback.initializationSolveSeconds=60;
            cfg.actuation.brakingRatioMaximum=0;
            block=localBlock(cfg,0);first=block.initialHypotheses;block.initialEgoState=first.ego;
            first.target=[20;4;0;0;0;0;1.6;2;.9;0;0];second=first;
            second.target(3)=pi/2;
            second.parameters(1)=.95;
            block.samples=solvePredictiveControl("outputFeedback",struct('operation',"sensor", ...
                'cfg',cfg,'hypothesis',first,'input',block.heldInput,'time',block.time));
            block.initialHypotheses=[first,second];
            [~,~,~,prior]=collisionAvoidanceController(block,[],[],cfg,[]);
            testCase.assertNumElements(prior.hypotheses,2);
            block=localNextBlock(prior,cfg);
            for j=1:numel(block.samples)
                block.samples(j).relativeHeading=second.target(3)-second.ego(3);
            end
            [~,inputs,prediction,state]=collisionAvoidanceController(block,[],[],cfg,prior);
            [~,expectedInputs,expected]=collisionAvoidanceController(block,[],[],cfg, ...
                rmfield(prior,'retainedTrajectories'));
            testCase.verifyNumElements(state.hypotheses,1);
            testCase.verifyEqual(prediction.metadata.conditioning.retainedIndices,2);
            testCase.verifyGreaterThan(prediction.metadata.inheritedReusedHolds,0);
            testCase.verifyEqual(inputs,expectedInputs);
            testCase.verifyEqual(prediction.scenarios,expected.scenarios);
        end
        function aSlowEncounterReceivesSpatialPreviewDirectly(testCase)
            cfg=testCase.cfg;cfg.referenceSpeed=1.5;
            item=testCase.block.initialHypotheses;item.ego(4)=1.5;
            item.target=[12;0;pi/2;0;0;0;1.6;2.4;.95;0;0];
            window=solvePredictiveControl('outputFeedback',struct('operation',"window",'cfg',cfg,'hypotheses',item));
            radius=hypot(cfg.vehicle.length/2,cfg.vehicle.width/2)+norm(cfg.vehicle.rectangleOffset) ...
                +norm(item.target(8:9))+norm(item.target(10:11));
            testCase.verifyGreaterThanOrEqual(window.allocatedSeconds*cfg.referenceSpeed,2*radius);
            testCase.verifyGreaterThanOrEqual(window.avoidanceSteps*cfg.controller.sampleTime,2*radius/cfg.referenceSpeed);
            testCase.verifyFalse(window.feasibilityCertified);
        end
        function calculatedWindowUsesTargetMotionAndCoversEachMember(testCase)
            cfg=testCase.cfg;cfg.referenceSpeed=20;
            member=localBlock(cfg,20);lead=member.initialHypotheses;
            lead.target=[30;0;0;5;0;0;1.6;2.4;.95;0;0];
            approaching=lead;approaching.target(3)=pi;
            getWindow=@(items)solvePredictiveControl("outputFeedback", ...
                struct('operation',"window",'cfg',cfg,'hypotheses',items));
            passing=getWindow(lead);opposing=getWindow(approaching);
            testCase.verifyLessThan(passing.avoidanceSteps,opposing.avoidanceSteps);
            testCase.verifyLessThan(passing.connectionSteps,opposing.connectionSteps);
            both=getWindow([lead,approaching]);
            testCase.verifyEqual(both.avoidanceSteps,max(passing.avoidanceSteps,opposing.avoidanceSteps));
            testCase.verifyEqual(both.connectionSteps,max(passing.connectionSteps,opposing.connectionSteps));
            lead.target=[];free=getWindow(lead);
            testCase.verifyEqual(free.connectionSteps,0);
        end
        function neutralRestExposesTheOneSidedStartingDirection(testCase,integrationMesh)
            cfg=testCase.cfg;cfg.referenceSpeed=1.5;
            cfg.outputFeedback.validationSubsteps=integrationMesh;
            item=testCase.block.initialHypotheses;item.ego=zeros(6,1);item.target=[];
            request=struct('operation',"evaluateControlSequence",'cfg',cfg, ...
                'hypotheses',item,'input',zeros(2,1),'holds',[1,2,2],'inputs',zeros(2,3));
            value=solvePredictiveControl('outputFeedback',request);
            step=1e-7;request.inputs(2,:)=step;
            moved=solvePredictiveControl('outputFeedback',request);
            testCase.verifyLessThan(sum(value.costGradient(2:2:end)),0);
            testCase.verifyEqual(sum(value.costGradient(2:2:end)), ...
                (moved.cost-value.cost)/step,AbsTol=1e-5);
        end
        function aValidatedDrivingPlanEndsTheSearch(testCase)
            for prediction={testCase.prediction,localNextPrediction(testCase.state,testCase.cfg)}
                info=prediction{1}.metadata;
                testCase.verifyEqual(info.performanceAcceptedSteps,0);
                testCase.verifyEqual(info.nlpAttempts,0);
                testCase.verifyEqual(info.nonlinearOracleEvaluations,0);
                testCase.verifyEqual(info.pcbfValue,0);
                testCase.verifyFalse(info.rootTerminalPlanUsed);
                testCase.verifyTrue(prediction{1}.scenarios{1}.terminal.member);
            end
        end
        function aShrinkingPreviewRetainsTheExecutableSuffixAndTerminalPoint(testCase)
            cfg=testCase.cfg;cfg.referenceSpeed=1.5;cfg.outputFeedback.maximumSolveSeconds=1e-12;
            cfg.outputFeedback.initializationSolveSeconds=2;
            block=localBlock(cfg,10.01);
            [~,~,first,prior]=collisionAvoidanceController(block,[],[],cfg,[]);
            block=localNextBlock(prior,cfg);
            [command,~,prediction,state]=collisionAvoidanceController(block,[],[],cfg,prior);
            testCase.verifyEqual(state.horizonSteps,prior.horizonSteps-1);
            testCase.verifyEqual(state.fineControls,prior.fineControls(:,2:end),AbsTol=1e-12);
            testCase.verifyEqual(command.actuatorInput,prior.fineControls(:,2),AbsTol=1e-12);
            testCase.verifyEqual(prediction.scenarios{1}.ego(:,end),first.scenarios{1}.ego(:,end),AbsTol=1e-5);
            testCase.verifyTrue(prediction.metadata.retainedFinePlanUsed);
            testCase.verifyTrue(prediction.scenarios{1}.terminal.member);
            testCase.verifyEqual(prediction.metadata.pcbfValue,0);
            testCase.verifyEqual(prediction.metadata.nonlinearOracleEvaluations,0);
        end
        function shrinkingBelowTheKnotCountKeepsPositiveControlIntervals(testCase)
            cfg=testCase.cfg;cfg.referenceSpeed=1.5;cfg.outputFeedback.maximumSolveSeconds=1e-12;
            cfg.outputFeedback.initializationSolveSeconds=2;
            cfg.outputFeedback.horizonResolutionSeconds=cfg.controller.sampleTime;
            cfg.outputFeedback.previewSettlingSeconds=0;cfg.referenceSpeed=.15;
            block=localBlock(cfg,cfg.referenceSpeed);
            [~,~,~,prior]=collisionAvoidanceController(block,[],[],cfg,[]);
            % A retained fine sequence can exceed the currently requested
            % preview. Supply a replay-checked longer sequence at cruise.
            initialCount=8;prior.horizonSteps=initialCount;
            prior.fineControls=repmat(prior.fineControls(:,end),1,initialCount);
            prior.controls=prior.fineControls;prior.boundaries=0:initialCount;
            check=solvePredictiveControl('outputFeedback',struct('operation',"validateInputSequence", ...
                'cfg',cfg,'hypotheses',prior.hypotheses,'input',block.heldInput,'inputs',prior.fineControls));
            testCase.assertTrue(check.accepted);
            for j=1:initialCount
                block=localNextBlock(prior,cfg);
                [~,~,prediction,state]=collisionAvoidanceController(block,[],[],cfg,prior);
                testCase.verifyEqual(state.horizonSteps,max(2,prior.horizonSteps-1));
                testCase.verifyGreaterThanOrEqual(diff(state.boundaries),ones(1,size(state.controls,2)));
                testCase.verifyLessThanOrEqual(size(state.controls,2),state.horizonSteps);
                testCase.verifyTrue(prediction.scenarios{1}.terminal.member);
                testCase.verifyEqual(prediction.metadata.pcbfValue,0);
                prior=state;
            end
            testCase.verifyEqual(state.horizonSteps,2);
        end
        function anOpenRoadRestStateCanResumeCruise(testCase)
            cfg=testCase.cfg;cfg.referenceSpeed=1.5;cfg.outputFeedback.nlpJit=true;
            cfg.outputFeedback.maximumSolveSeconds=2;
            block=localBlock(cfg,0);block.initialHypotheses.target=[];
            block.samples=solvePredictiveControl('outputFeedback',struct('operation',"sensor", ...
                'cfg',cfg,'hypothesis',block.initialHypotheses,'input',block.heldInput,'time',0));
            [command,~,prediction,state]=collisionAvoidanceController(block,[],[],cfg,[]);
            testCase.verifyGreaterThan(command.actuatorInput(2),.01);
            for k=1:140
                if prediction.scenarios{1}.ego(4,end)>1.4,break;end
                [~,~,prediction,state]=collisionAvoidanceController(localNextBlock(state,cfg),[],[],cfg,state);
            end
            testCase.verifyGreaterThan(prediction.scenarios{1}.ego(4,end),1.4);
            testCase.verifyLessThanOrEqual(prediction.metadata.maximumConstraintViolation,1e-6);
        end
        function aLoneTerminalDeficitCanBeClearedInTwoNonlinearEvaluations(testCase)
            folder=testCase.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture());
            domain=collisionThreatContract(strings(1,0),[8,15,20],WindowSeconds=20,ControllerConfiguration=collisionAvoidanceControllerConfig());
            campaign=runJointOutputFeedbackScenario(Frames=2,Speeds=8,Scenarios="trafficBrakingLead", ...
                RandomSeed=20261107,OutputDirectory=string(folder.Folder), ...
                ControllerConfiguration=struct('target',struct('observerDomain',domain)));
            testCase.assertEqual(campaign.results.outcome,"completed");
            data=jsondecode(fileread(campaign.results.source));info=data.trace(2).metadata;
            testCase.verifyEqual(info.initialPeakClearanceDeficitMeters,0);
            testCase.verifyGreaterThan(info.initialNlpViolation,data.configuration.outputFeedback.nlpTolerance);
            testCase.verifyEqual(info.pcbfValue,0);
            testCase.verifyLessThanOrEqual(info.terminalValue,data.configuration.outputFeedback.nlpTolerance);
            testCase.verifyLessThanOrEqual(info.nonlinearOracleEvaluations,2);
        end
        function interventionCostMeasuresDistanceFromTheSameCruiseCommand(testCase)
            cfg=testCase.cfg;cfg.referenceSpeed=8;
            item=testCase.block.initialHypotheses;item.target=[];item.ego=[0;0;0;8;0;0];
            trim=nonlinearBicycleModel.cruise(cfg,0);u=trim.input;
            request=struct('operation',"evaluateControlSequence",'cfg',cfg, ...
                'hypotheses',item,'input',u,'holds',[1,2,3],'inputs',repmat(u,1,3));
            nominal=solvePredictiveControl('outputFeedback',request);
            testCase.verifyEqual(nominal.cost,0,AbsTol=1e-9);
            du=[.05;-.2];request.inputs=u+repmat(du,1,3);
            left=solvePredictiveControl('outputFeedback',request);
            request.inputs=u-repmat(du,1,3);right=solvePredictiveControl('outputFeedback',request);
            expected=cfg.controller.sampleTime*sum(request.holds)/2*((du(1)/cfg.outputFeedback.steeringMaximum)^2+du(2)^2);
            testCase.verifyEqual((left.cost+right.cost)/2-nominal.cost,expected,AbsTol=1e-11);
        end
        function parkingRequiresMoreInterventionThanFollowingTheCruiseCommandAtTheSameState(testCase)
            cfg=testCase.cfg;cfg.referenceSpeed=8;trim=nonlinearBicycleModel.cruise(cfg,0);
            item=testCase.block.initialHypotheses;item.target=[];item.ego=trim.state;
            request=struct('operation',"evaluateControlSequence",'cfg',cfg,'hypotheses',item, ...
                'input',trim.input,'holds',[1,1,1],'inputs',repmat(trim.input,1,3));
            cruising=solvePredictiveControl('outputFeedback',request);
            request.inputs(2,:)=-1;
            braking=solvePredictiveControl('outputFeedback',request);
            testCase.verifyLessThan(cruising.cost,braking.cost);
        end
        function theTerminalCruiseInputRenewsTheRequestedHorizon(testCase)
            folder=testCase.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture());
            campaign=runJointOutputFeedbackScenario(Frames=18,Speeds=8,Scenarios="hardBrakingLead", ...
                RandomSeed=20261107,OutputDirectory=string(folder.Folder), ...
                ControllerConfiguration=struct('outputFeedback',struct('maximumSolveSeconds',1)));
            testCase.assertEqual(campaign.results.outcome,"completed");
            data=jsondecode(fileread(campaign.results.source));
            current=data.trace(17).metadata;prior=data.trace(16).metadata;
            testCase.verifyEqual(current.horizonSteps,prior.horizonSteps);
            testCase.verifyEqual(current.predictionWindow.allocatedSeconds, ...
                current.horizonSteps*data.configuration.controller.sampleTime);
            testCase.verifyEqual(current.pcbfValue,0);
            testCase.verifyLessThanOrEqual(current.terminalValue,data.configuration.outputFeedback.nlpTolerance);
            testCase.verifyEqual(current.nlpAttempts,0);
            testCase.verifyTrue(current.retainedFinePlanUsed || current.initializationSource=="guideWithDrivingSuffix");
        end
        function aCheckedPlanCanShiftPastItsOriginalEndWithoutAnotherSolve(testCase)
            cfg=testCase.cfg;cfg.referenceSpeed=3;
            cfg.outputFeedback.maximumSolveSeconds=1e-12;block=localBlock(cfg,3);
            [~,~,~,prior]=collisionAvoidanceController(block,[],[],cfg,[]);
            terminalInput=terminalSafeSet.movingControl(cfg);
            for k=1:prior.horizonSteps+2
                block=localNextBlock(prior,cfg);
                [~,inputs,prediction,next]=collisionAvoidanceController(block,[],[],cfg,prior);
                testCase.verifyEqual(inputs,[prior.fineControls(:,2:end),terminalInput]);
                testCase.verifyEqual(prediction.metadata.nlpAttempts,0);
                testCase.verifyTrue(next.terminal.member);
                testCase.verifyGreaterThan(min(prediction.scenarios{1}.collisionEgo(4,:)),0);
                prior=next;
            end
        end
        function aDepartingTargetMaintainsSeparationUntilRelease(testCase)
            cfg=testCase.cfg;x=[0;0;0;3;0;0];
            target=[40;0;pi;1;0;0;1.6;2.4;.95;0;0];
            testCase.verifyGreaterThan(terminalSafeSet.movingValue(x,target,cfg),0);
            target(2)=10;
            [value,~,~,steps]=terminalSafeSet.movingValue(x,target,cfg);
            testCase.verifyLessThan(value,0);
            h=cfg.controller.sampleTime;x(1)=h*x(4);
            target=predictiveSafetyGeometry.predictTarget(target,h);
            [next,~,~,remaining]=terminalSafeSet.movingValue(x,target,cfg);
            testCase.verifyLessThanOrEqual(next,value+1e-9);
            testCase.verifyEqual(remaining,steps-1);
        end
        function crossingAtDifferentTimesCanBelongToTheTerminalSet(testCase)
            cfg=testCase.cfg;
            ego=[0;0;0;5;0;0];
            target=[15;-5;pi/2;5;0;0;1.6;2.4;.95;0;0];
            % Both centerlines pass through (15,0). The target arrives at
            % 1 s and the ego at 3 s. Delaying the target produces contact.
            [safe,~,~,exitSteps]=terminalSafeSet.movingValue(ego,target,cfg);
            testCase.verifyLessThan(safe,0);
            testCase.verifyGreaterThan(exitSteps,0);
            testCase.verifyTrue(isfinite(exitSteps));
            target(2)=-15;
            testCase.verifyGreaterThan(terminalSafeSet.movingValue(ego,target,cfg), ...
                cfg.outputFeedback.clearanceMeters);
        end
        function coMovingVehiclesCanRemainWithinRangeIndefinitely(testCase)
            cfg=testCase.cfg;x=[0;0;0;3;0;0];
            target=[cfg.collision.encounterRangeMeters;0;0;3;0;0;1.6;2.4;.95;0;0];
            [v,~,~,steps]=terminalSafeSet.movingValue(x,target,cfg);
            testCase.verifyLessThan(v,0);
            testCase.verifyEqual(steps,Inf);
            rotated=x;rotated(3)=pi/7;
            wrapped=target;wrapped(3)=rotated(3)+2*pi;
            [~,~,~,steps]=terminalSafeSet.movingValue(rotated,wrapped,cfg);
            testCase.verifyEqual(steps,Inf);
            target(1)=target(1)+.01;
            [v,~,~,steps]=terminalSafeSet.movingValue(x,target,cfg);
            testCase.verifyLessThanOrEqual(v,0);testCase.verifyEqual(steps,0);
            target(1)=10;target(4)=3.0001;
            [v,~,~,steps]=terminalSafeSet.movingValue(x,target,cfg);
            testCase.verifyLessThan(v,0);testCase.verifyGreaterThan(steps,1e6);
        end
        function aTangentVelocityDiskRequiresANonclosingSeparatingPlane(testCase)
            cfg=testCase.cfg;x=zeros(6,1);
            target=[10;0;0;0;0;0;1.6;2.4;.95;0;0];
            for y=[0,4]
                target(2)=y;
                [v,n,g,steps]=terminalSafeSet.separatingMotion(x,target,[1;0],1,0,cfg);
                testCase.verifyLessThan(v,0);
                testCase.verifyEqual(n,[-1;0],AbsTol=1e-12);
                testCase.verifyTrue(all(isfinite(g)));
                testCase.verifyEqual(steps,Inf);
            end
            target(1:2)=[0;10];
            testCase.verifyGreaterThan(terminalSafeSet.separatingMotion(x,target,[1;0],1,0,cfg),0);
        end
        function theCompleteVelocitySectorAllowsAnOpeningHandoff(testCase)
            cfg=testCase.cfg;
            x=[5.842;9.531;3.3031;3.6857;0;0];
            box=[32.443;5.063;-1.6369;0;0;0;1.6;45.033;21.673;42.165;.044];
            sector=terminalSafeSet.velocitySector(0,26.202,-1.6369,.4204);
            [value,n,g]=terminalSafeSet.sectorSeparation(x,box,sector,0,cfg);
            testCase.verifyLessThan(value,-2);
            testCase.verifyEqual(norm(n),1,AbsTol=1e-12);
            % Independently maximize target projection on this returned normal.
            course=atan2(n(2),n(1));offset=atan2(sin(course+1.6369),cos(course+1.6369));
            maximum=max(0,26.202*cos(max(0,abs(offset)-.4204)));
            v=x(4)*[cos(x(3));sin(x(3))];
            testCase.verifyGreaterThanOrEqual(n.'*v,maximum-1e-12);
            for j=1:4
                dx=zeros(6,1);dx(j)=1e-6;
                plus=terminalSafeSet.sectorSeparation(x+dx,box,sector,0,cfg);
                minus=terminalSafeSet.sectorSeparation(x-dx,box,sector,0,cfg);
                testCase.verifyEqual(g(j),(plus-minus)/2e-6,AbsTol=1e-6);
            end
            % Shift the frozen footprints by a full hold at each course extreme.
            for speed=[0,26.202]
                for angle=-1.6369+[-.4204,.4204]
                    next=x;next(1:2)=x(1:2)+cfg.controller.sampleTime*v;
                    target=box;target(1:2)=box(1:2)+cfg.controller.sampleTime*speed*[cos(angle);sin(angle)];
                    testCase.verifyLessThanOrEqual(terminalSafeSet.sectorSeparation(next,target,sector,0,cfg),value+1e-10);
                end
            end
        end

        function aFrozenVelocityHandoffCannotCertifyThePhysicalBrakingContinuation(testCase)
            cfg=testCase.cfg;m=testCase.block.initialHypotheses;
            m.ego=[0;0;0;8;0;0];m.target=[12;0;0;8.49;-4;0;1.6;2.4;.95;0;0];
            neutral=terminalSafeSet.continuationControl(cfg,true);
            req=struct('operation',"validateInputSequence",'cfg',cfg,'hypotheses',m,'input',neutral,'inputs',neutral);
            entry=solvePredictiveControl("outputFeedback",req);
            handoff=entry.trajectories{1}.terminal;
            req.inputs=repmat(neutral,1,44);
            continued=solvePredictiveControl("outputFeedback",req);
            trace=continued.trajectories{1};
            shape=[cfg.vehicle.length/2;cfg.vehicle.width/2;cfg.vehicle.rectangleOffset];
            gaps=predictiveSafetyGeometry.rectangleClearance(trace.collisionEgo,trace.targets,shape);
            testCase.verifyLessThan(min(gaps),0);
            testCase.verifyFalse(continued.accepted);
            testCase.verifyFalse(handoff.member);
            testCase.verifyFalse(entry.accepted);
            req.operation="evaluateControlSequence";req.holds=1;req.inputs=neutral;
            oracle=solvePredictiveControl("outputFeedback",req);
            testCase.verifyEqual(oracle.terminal,handoff.value,AbsTol=1e-9);
        end

        function quadraticHoldBoundUsesTheSameWitnessAtBothEnds(testCase)
            first=[.6,1.2,.6,.6,.6];
            last=[1.2,.6,.6,1.4,1.7];
            bound=predictiveSafetyGeometry.projectedHoldLowerBound(first,last,.2);
            testCase.verifyEqual(bound,[.5875,.5875,.4,.6,.6],AbsTol=1e-14);
            testCase.verifyEqual(predictiveSafetyGeometry.projectedHoldLowerBound(first,last,0),min(first,last));
        end

        function candidateReplayPairsEachBudgetWithItsLabel(testCase)
            member=testCase.block.initialHypotheses;
            member.ego=zeros(6,1);
            member.target=[12;0;pi;4;-4;0;1.6;2.4;.95;0;0];
            other=member;
            other.target(4:5)=[0;2];
            budget=struct('labelIds',[7,3],'spentMeterSeconds',[.2,.4], ...
                'commonCapMeterSeconds',0,'pairedCapMeterSeconds',.4);
            req=struct('operation',"validateInputSequence",'cfg',testCase.cfg, ...
                'hypotheses',[member,other],'input',zeros(2,1),'inputs',zeros(2,4),'budget',budget);
            plan=solvePredictiveControl("outputFeedback",req);
            testCase.assertTrue(plan.accepted);
            testCase.verifyEqual(plan.certificate.labelIds,[7,3]);
            testCase.verifySize(plan.certificate.stageMeters,[4,2]);
            testCase.verifyEqual([plan.commonMeterSeconds,plan.pairedMeterSeconds],[0,.4]);
            req.budget.pairedCapMeterSeconds=.39;
            rejected=solvePredictiveControl("outputFeedback",req);
            testCase.verifyFalse(rejected.accepted);
            testCase.verifyEmpty(rejected.certificate);
        end

        function aSmallerAreaCannotDisplaceASeparatingSuffixWithOverlap(testCase)
            % At 8 m/s the straight plan passes a parked target with 4 cm
            % clearance. Steering toward it briefly can reduce total area.
            cfg=testCase.cfg;cfg.vehicle.width=2;
            item=testCase.block.initialHypotheses;
            item.target=[3;2.04;0;0;0;0;1.6;2.4;1;0;0];
            req=struct('operation',"validateInputSequence",'cfg',cfg, ...
                'hypotheses',item,'input',zeros(2,1),'inputs',zeros(2,60));
            suffix=solvePredictiveControl("outputFeedback",req);
            testCase.assertTrue(suffix.accepted);
            testCase.assertLessThan(suffix.peakDeficitMeters,cfg.outputFeedback.clearanceMeters);
            req.budget=struct('labelIds',1,'spentMeterSeconds',0, ...
                'commonCapMeterSeconds',suffix.commonMeterSeconds,'pairedCapMeterSeconds',suffix.pairedMeterSeconds);
            req.inputs(1,1:2)=.06;
            req.inputs(1,3:8)=-.07;
            areaOnly=solvePredictiveControl("outputFeedback",req);
            testCase.assertTrue(areaOnly.accepted);
            shape=[cfg.vehicle.length/2;1;cfg.vehicle.rectangleOffset];
            trace=areaOnly.trajectories{1};
            gaps=predictiveSafetyGeometry.rectangleClearance(trace.collisionEgo,trace.targets,shape);
            testCase.verifyLessThan(min(gaps),0);
            testCase.verifyLessThan(areaOnly.commonMeterSeconds,suffix.commonMeterSeconds);

            req.budget.requirePositiveGap=true;
            rejected=solvePredictiveControl("outputFeedback",req);
            testCase.verifyFalse(rejected.accepted);
            testCase.verifyEmpty(rejected.certificate);
            testCase.verifyGreaterThan(rejected.peakDeficitMeters,cfg.outputFeedback.clearanceMeters);
            % A smaller steering correction still worsens the peak, but
            % preserves separation and improves on the original area.
            req.inputs(1,1:2)=.01;
            improved=solvePredictiveControl("outputFeedback",req);
            testCase.verifyTrue(improved.accepted);
            testCase.verifyGreaterThan(improved.peakDeficitMeters,suffix.peakDeficitMeters);
            testCase.verifyLessThan(improved.peakDeficitMeters,cfg.outputFeedback.clearanceMeters);
            testCase.verifyLessThan(improved.commonMeterSeconds,suffix.commonMeterSeconds);
            req.inputs=suffix.certificate.inputs;
            retained=solvePredictiveControl("outputFeedback",req);
            testCase.verifyTrue(retained.accepted);
        end

        function touchingDoesNotPreserveAPositiveGap(testCase)
            cfg=testCase.cfg;cfg.vehicle.width=2;
            item=testCase.block.initialHypotheses;
            item.target=[-4.75;2;0;0;0;0;1.6;2.4;1;0;0];
            budget=struct('labelIds',1,'spentMeterSeconds',0,'commonCapMeterSeconds',Inf, ...
                'pairedCapMeterSeconds',Inf,'requirePositiveGap',true);
            req=struct('operation',"validateInputSequence",'cfg',cfg,'budget',budget, ...
                'hypotheses',item,'input',zeros(2,1),'inputs',zeros(2,1));
            plan=solvePredictiveControl("outputFeedback",req);
            testCase.verifyEqual(plan.peakDeficitMeters,cfg.outputFeedback.clearanceMeters,AbsTol=1e-12);
            testCase.verifyFalse(plan.accepted);
        end

        function freshPositiveDeficitMustFitTheCommonCap(testCase)
            cfg=testCase.cfg;
            member=testCase.block.initialHypotheses;
            member.ego=zeros(6,1);
            distance=cfg.vehicle.length/2+cfg.vehicle.rectangleOffset(1)+2.4+cfg.outputFeedback.clearanceMeters/2;
            member.target=[distance;0;0;5;0;0;1.6;2.4;.95;0;0];
            req=struct('operation',"validateInputSequence",'cfg',cfg, ...
                'hypotheses',member,'input',zeros(2,1),'inputs',zeros(2,20));
            plan=solvePredictiveControl("outputFeedback",req);
            testCase.assertTrue(plan.accepted);
            total=cfg.controller.sampleTime*sum(plan.certificate.stageMeters);
            testCase.verifyGreaterThan(total,0);
            testCase.verifyEqual([plan.commonMeterSeconds,plan.pairedMeterSeconds],[total,total]);
            req.budget=struct('labelIds',1,'spentMeterSeconds',0, ...
                'commonCapMeterSeconds',total/2,'pairedCapMeterSeconds',Inf);
            rejected=solvePredictiveControl("outputFeedback",req);
            testCase.verifyFalse(rejected.accepted);
            testCase.verifyEmpty(rejected.certificate);
        end

        function parkedEgoCanCertifyAnEntireFanOfTargetRays(testCase)
            cfg=testCase.cfg;pose=zeros(3,1);
            shape=[cfg.vehicle.length/2;cfg.vehicle.width/2;cfg.vehicle.rectangleOffset];
            box=[12;4;pi;5;0;0;1.6;2.4;.95;0;0];
            halfWidth=.015;
            [gap,n]=terminalSafeSet.parkedStraightProjection(pose,shape,box,pi,halfWidth);
            testCase.verifyGreaterThan(gap,cfg.outputFeedback.clearanceMeters);
            testCase.verifyEqual(norm(n),1,AbsTol=1e-12);
            testCase.verifyLessThanOrEqual(max(n.'*predictiveSafetyGeometry.direction(pi+[-halfWidth,halfWidth])),0);
            box(2)=0;
            testCase.verifyLessThanOrEqual(terminalSafeSet.parkedStraightProjection(pose,shape,box,pi,halfWidth),0);
        end

        function positiveLatentAccelerationPreservesTheStoppedTargetFootprint(testCase)
            cfg=testCase.cfg;
            pose=zeros(3,1);
            context=struct('range',Inf,'shape',[cfg.vehicle.length/2;cfg.vehicle.width/2;cfg.vehicle.rectangleOffset]);
            target=[12;0;pi;0;4;0;1.6;2.4;.95;0;0];
            [gap,~,track]=terminalSafeSet.parkedClearance(context,pose,target);
            initial=predictiveSafetyGeometry.rectangle(pose,context.shape,target(1:3),target(8:11));
            testCase.verifyEqual(gap,initial,AbsTol=1e-12);
            testCase.verifyEqual([track.lower,track.upper,track.exitSeconds],[0,0,Inf]);
        end

        function aBrakingTargetCanStopShortOfAParkedEgo(testCase)
            cfg=testCase.cfg;m=testCase.block.initialHypotheses;
            m.ego=zeros(6,1);m.target=[12;0;pi;4;-4;0;1.6;2.4;.95;0;0];
            req=struct('operation',"validateInputSequence",'cfg',cfg,'hypotheses',m, ...
                'input',zeros(2,1),'inputs',zeros(2,1));
            for shift=1:3
                plan=solvePredictiveControl("outputFeedback",req);
                testCase.assertTrue(plan.accepted);
                testCase.verifyEqual(plan.trajectories{1}.terminal.exitSteps,Inf);
                req.hypotheses.target=predictiveSafetyGeometry.predictTarget(req.hypotheses.target,cfg.controller.sampleTime);
            end
            req.hypotheses=m;req.hypotheses.target(5)=0;
            approaching=solvePredictiveControl("outputFeedback",req);
            testCase.verifyFalse(approaching.trajectories{1}.terminal.member);
        end

        function aTurningTargetCanReturnToAParkedTerminalFootprint(testCase)
            cfg=testCase.cfg;m=testCase.block.initialHypotheses;
            beta=asin(1.6/4);
            m.ego=zeros(6,1);m.target=[8;0;pi/2-beta;5;0;beta;1.6;2.4;.95;0;0];
            req=struct('operation',"validateInputSequence",'cfg',cfg,'hypotheses',m, ...
                'input',zeros(2,1),'inputs',zeros(2,1));
            curved=solvePredictiveControl("outputFeedback",req);
            testCase.verifyFalse(curved.trajectories{1}.terminal.member);
            req.hypotheses.target(3)=pi/2;req.hypotheses.target(6)=0;
            departing=solvePredictiveControl("outputFeedback",req);
            testCase.verifyTrue(departing.accepted);
        end

        function aParkedEgoCanSeparateFromEveryCompatibleTargetOrbit(testCase)
            cfg=testCase.cfg;m=testCase.block.initialHypotheses;
            m.ego=zeros(6,1);m.target=[0;10;0;3;0;0;1.6;2.4;.95;0;0];
            m.targetObserver=struct('motionBounds',[-1,-.01;1,.01]);
            req=struct('operation',"validateInputSequence",'cfg',cfg,'hypotheses',m, ...
                'input',zeros(2,1),'inputs',zeros(2,1));
            clear=solvePredictiveControl("outputFeedback",req);
            testCase.verifyTrue(clear.accepted);
            testCase.verifyEqual(clear.trajectories{1}.terminal.exitSteps,Inf);
            % The same interval contains a straight trajectory into the ego.
            req.hypotheses.target(3)=-pi/2;
            crossing=solvePredictiveControl("outputFeedback",req);
            testCase.verifyFalse(crossing.trajectories{1}.terminal.member);
        end

        function aNeutralDepartureCanExtendPastTheFirstIntegrationBlock(testCase)
            cfg=testCase.cfg;m=testCase.block.initialHypotheses;
            m.ego=[0;0;0;6.5;0;.01];m.target=[5;10;0;0;0;0;1.6;2.4;.95;0;0];
            req=struct('operation',"validateInputSequence",'cfg',cfg,'hypotheses',m, ...
                'input',zeros(2,1),'inputs',zeros(2,1));
            plan=solvePredictiveControl("outputFeedback",req);
            testCase.assertTrue(plan.accepted);
            testCase.verifyGreaterThan(plan.trajectories{1}.terminal.exitSteps*cfg.controller.sampleTime,6);
        end

        function aLaterNeutralHoldCanContainAnIntersampleContact(testCase)
            cfg=testCase.cfg;cfg.vehicle.length=.05;cfg.vehicle.width=.05;
            cfg.outputFeedback.clearanceMeters=.01;
            m=testCase.block.initialHypotheses;m.ego=[0;0;0;4;0;0];
            m.target=[2.08;-7.35;pi/2;14;0;0;1.6;.025;.025;0;0];
            req=struct('operation',"validateInputSequence",'cfg',cfg,'hypotheses',m, ...
                'input',zeros(2,1),'inputs',zeros(2,1));
            plan=solvePredictiveControl("outputFeedback",req);
            testCase.verifyFalse(plan.trajectories{1}.terminal.member);
            req.operation="evaluateControlSequence";req.holds=1;
            oracle=solvePredictiveControl("outputFeedback",req);
            testCase.verifyEqual(oracle.terminal,plan.trajectories{1}.terminal.value,AbsTol=1e-9);
            testCase.verifyTrue(all(isfinite(oracle.terminalGradient),'all'));
        end

        function aPossibleNonbrakingContinuationEntersTerminalMembership(testCase)
            cfg=testCase.cfg;m=testCase.block.initialHypotheses;
            m.ego=zeros(6,1);m.target=[12;0;pi;4;-4;0;1.6;2.4;.95;0;0];
            m.targetObserver=struct('motionBounds',[-4,0;0,0]);
            req=struct('operation',"validateInputSequence",'cfg',cfg,'hypotheses',m, ...
                'input',zeros(2,1),'inputs',zeros(2,1));
            uncertain=solvePredictiveControl("outputFeedback",req);
            testCase.verifyEqual(uncertain.pcbfDeficit,0);
            testCase.verifyFalse(uncertain.trajectories{1}.terminal.member);
        end

        function anInteriorTargetCourseCanCloseEverySeparatingDirection(testCase)
            cfg=testCase.cfg;x=[0;0;0;4;0;0];
            box=[-10;0;0;0;0;0;1.6;2.4;.95;0;0];
            sector=terminalSafeSet.velocitySector(1,5,2*pi,pi/3);
            % Both extreme courses project only 2.5 m/s forward. The allowed
            % interior velocities surround the ego velocity in two dimensions.
            testCase.verifyGreaterThan(terminalSafeSet.sectorSeparation(x,box,sector,0,cfg),cfg.outputFeedback.nlpTolerance);
            x(4)=5;
            [value,n,~,steps]=terminalSafeSet.sectorSeparation(x,box,sector,0,cfg);
            testCase.verifyLessThan(value,0);
            testCase.verifyEqual(n,[1;0],AbsTol=1e-12);
            testCase.verifyEqual(steps,Inf);
            x(4)=0;sector=terminalSafeSet.velocitySector(0,5,pi,.3);
            testCase.verifyLessThan(terminalSafeSet.sectorSeparation(x,box,sector,0,cfg),0);
            sector=terminalSafeSet.velocitySector(0,5,pi,pi);
            testCase.verifyGreaterThan(terminalSafeSet.sectorSeparation(x,box,sector,0,cfg),cfg.outputFeedback.nlpTolerance);
        end

        function theMeasuredPositionDiskEntersTheSamePcbfInSearchAndReplay(testCase)
            cfg=testCase.cfg;item=testCase.block.initialHypotheses;item.ego=[0;0;0;3;0;0];
            margin=.24;r=.2;
            center=cfg.vehicle.rectangleOffset-[cfg.vehicle.length/2+2.4;cfg.vehicle.width/2+.95]-margin;
            item.target=[center;0;0;0;0;1.6;2.4;.95;0;0];
            item.targetObserver=struct('positionBounds',center+[-r,r],'motionBounds',zeros(2), ...
                'positionDisk',[center;r]);
            req=struct('operation',"evaluateControlSequence",'cfg',cfg,'hypotheses',item, ...
                'input',zeros(2,1),'inputs',zeros(2,1),'holds',1);
            oracle=solvePredictiveControl("outputFeedback",req);
            testCase.verifyEqual(oracle.stage,cfg.outputFeedback.clearanceMeters-(sqrt(2)*margin-r),AbsTol=1e-8);
            req.operation="validateInputSequence";
            replay=solvePredictiveControl("outputFeedback",req);
            testCase.verifyEqual(replay.stageDeficits,0);
            req.hypotheses.targetObserver.positionDisk=[];req.operation="evaluateControlSequence";
            prior=solvePredictiveControl("outputFeedback",req);
            testCase.verifyEqual(prior.stage,cfg.outputFeedback.clearanceMeters-sqrt(2)*(margin-r),AbsTol=1e-8);
            testCase.verifyGreaterThan(prior.stage,0);
        end

        function pastPositionsCannotChangeTheCurrentPcbf(testCase)
            cfg=testCase.cfg;item=testCase.block.initialHypotheses;item.ego=[0;0;0;15;0;0];
            p=[8;5];item.target=[p;0;10;0;0;1.6;2.4;.95;0;0];
            item.targetObserver=struct('positionBounds',p+[-.2,.2], ...
                'positionDisk',[p;.2],'motionBounds',zeros(2));
            req=struct('operation',"evaluateControlSequence",'cfg',cfg,'hypotheses',item, ...
                'input',zeros(2,1),'inputs',zeros(2,1),'holds',1);
            before=solvePredictiveControl("outputFeedback",req);
            req.hypotheses.targetObserver.positions=[1000;-2000];
            req.hypotheses.targetObserver.times=-20;
            after=solvePredictiveControl("outputFeedback",req);
            testCase.verifyEqual(after.stage,before.stage);
            testCase.verifyEqual(after.terminal,before.terminal);
        end

        function theClearanceConstraintUsesTheUnobservedTargetHeading(testCase)
            cfg=testCase.cfg;item=testCase.block.initialHypotheses;
            item.ego=zeros(6,1);
            % A transverse target fits beside the ego. The same measured
            % position admits overlap when its body can also point forward.
            x=cfg.vehicle.length/2+cfg.vehicle.rectangleOffset(1)+1.6;
            item.target=[x;0;pi/2;6;0;0;1.6;2.4;.95;0;0];
            request=struct('cfg',cfg,'hypotheses',item,'input',zeros(2,1),'inputs',zeros(2,1), ...
                'holds',1,'operation',"evaluateControlSequence");
            point=solvePredictiveControl("outputFeedback",request);
            request.hypotheses.targetObserver=struct('state',[x;0;0;6;0;0],'speedUpper',10, ...
                'positionBounds',[x,x;0,0],'errorBound',struct('targetComponents',[0;7;1]));
            uncertain=solvePredictiveControl("outputFeedback",request);
            testCase.verifyLessThan(point.stage,0);
            testCase.verifyGreaterThan(uncertain.stage,0);
        end

        function theCurrentFootprintUsesTheObservedPositionBox(testCase)
            cfg=testCase.cfg;item=testCase.block.initialHypotheses;item.ego=zeros(6,1);
            x=cfg.vehicle.length/2+cfg.vehicle.rectangleOffset(1)+2.4+.16;
            item.target=[x;0;0;8;0;0;1.6;2.4;.95;0;0];
            for bounds={zeros(2),[-.5,-.02;.5,.02]}
                item.targetObserver=struct('positionBounds',[x-.02,x+.02;-.20,.20],'motionBounds',bounds{1});
                request=struct('cfg',cfg,'hypotheses',item,'input',zeros(2,1),'inputs',zeros(2,1), ...
                    'operation',"validateInputSequence");
                replay=solvePredictiveControl("outputFeedback",request);
                testCase.verifyTrue(replay.accepted);
                testCase.verifyEqual(replay.stageDeficits,0);
                request.operation="evaluateControlSequence";request.holds=1;
                oracle=solvePredictiveControl("outputFeedback",request);
                testCase.verifyEqual(oracle.stage,cfg.outputFeedback.clearanceMeters-.14,AbsTol=1e-9);
            end
        end

        function parkedVehiclesCanRemainInRangeWithTheSameTerminalInput(testCase)
            cfg=testCase.cfg;item=testCase.block.initialHypotheses;item.ego=zeros(6,1);
            item.target=[10;0;0;0;0;0;1.6;2.4;.95;0;0];
            request=struct('operation',"validateInputSequence",'cfg',cfg,'hypotheses',item, ...
                'input',zeros(2,1),'inputs',zeros(2,5));
            for j=1:2
                checked=solvePredictiveControl("outputFeedback",request);
                testCase.assertTrue(checked.accepted);
                trace=checked.trajectories{1};term=trace.terminal;
                testCase.verifyTrue(term.member);
                testCase.verifyEqual(term.exitSteps,Inf);
                testCase.verifyEqual(term.input,zeros(2,1));
                testCase.verifyEqual(trace.collisionEgo,zeros(size(trace.collisionEgo)));
                request.hypotheses.ego=trace.collisionEgo(:,end);
                request.inputs=[request.inputs(:,2:end),term.input];
            end
            request.hypotheses.target(1)=0;
            testCase.verifyFalse(solvePredictiveControl("outputFeedback",request).accepted);
        end
        function aReleasedEncounterDoesNotRequirePerpetualCruise(testCase)
            cfg=testCase.cfg;cfg.actuation.brakingRatioMaximum=0;
            item=testCase.block.initialHypotheses;item.target=[];
            checked=solvePredictiveControl('outputFeedback',struct('operation',"validateInputSequence", ...
                'cfg',cfg,'hypotheses',item,'input',zeros(2,1),'inputs',zeros(2,1)));
            testCase.verifyTrue(checked.accepted);
            testCase.verifyEqual(checked.trajectories{1}.terminal.exitSteps,0);
        end
        function terminalCoreUsesTheCourseAndSpeedAtHandoff(testCase)
            cfg=testCase.cfg;x=[0;0;0;.5;0;0];
            target=[49;0;-.2;10;.2;.2;1.6;2.4;.95;.3;-.2];
            [value,normal,~,steps]=terminalSafeSet.movingValue(x,target,cfg);
            velocity=target(4)*predictiveSafetyGeometry.direction(target(3)+target(6))-[x(4);0];
            h=cfg.controller.sampleTime;R=cfg.collision.encounterRangeMeters;
            testCase.verifyLessThan(value,0);
            testCase.verifyLessThanOrEqual(normal.'*velocity,1e-12);
            testCase.verifyGreaterThan(norm(target(1:2)+steps*h*velocity),R);
            testCase.verifyLessThanOrEqual(norm(target(1:2)+(steps-1)*h*velocity),R);
        end
        function eachTerminalPlaneSeparatesTheWholeHandoffVelocityDisk(testCase)
            cfg=testCase.cfg;x=[0;0;.1;5;0;0];
            q=[12;8;-.12;1;0;0;1.6;2.4;.95;0;0];
            c=[1;0];r=.35;
            [value,n,g,steps]=terminalSafeSet.separatingMotion(x,q,c,r,0,cfg);
            testCase.verifyLessThan(value,0);testCase.verifyTrue(isfinite(steps));
            relative=x(4)*predictiveSafetyGeometry.direction(x(3))-c;
            testCase.verifyEqual(norm(n),1,AbsTol=1e-12);
            testCase.verifyEqual(n.'*relative,r,AbsTol=1e-12);
            for k=1:4
                dx=zeros(6,1);dx(k)=1e-6;
                plus=terminalSafeSet.separatingMotion(x+dx,q,c,r,0,cfg);
                minus=terminalSafeSet.separatingMotion(x-dx,q,c,r,0,cfg);
                testCase.verifyEqual(g(k),(plus-minus)/(2e-6),AbsTol=1e-6);
            end
            [invalid,~,~,steps]=terminalSafeSet.separatingMotion(x,q,c,norm(relative)+.1,0,cfg);
            testCase.verifyGreaterThan(invalid,cfg.outputFeedback.nlpTolerance);
            testCase.verifyEqual(steps,Inf);
        end
        function aSinglePhysicalHandoffHoldAllowsACurvedTargetToDepart(testCase)
            cfg=testCase.cfg;item=testCase.block.initialHypotheses;
            item.ego=[0;0;0;.5;0;0];
            item.target=[49;0;-.2;10;0;.2;1.6;2.4;.95;0;0];
            request=struct('operation',"validateInputSequence",'cfg',cfg,'hypotheses',item, ...
                'input',zeros(2,1),'inputs',zeros(2,1));
            result=solvePredictiveControl("outputFeedback",request);
            testCase.assertTrue(result.accepted);
            term=result.trajectories{1}.terminal;
            testCase.verifyEqual(term.bridgeHolds,1);
            % Check the physical departure independently of which sufficient
            % membership witness (permanent separation or exit) was selected.
            request.inputs=zeros(2,3);
            replay=solvePredictiveControl("outputFeedback",request);
            trace=replay.trajectories{1};
            ranges=vecnorm(trace.collisionEgo(1:2,:)-trace.targets(1:2,:));
            testCase.verifyLessThanOrEqual(ranges(3),cfg.collision.encounterRangeMeters);
            testCase.verifyGreaterThan(ranges(4),cfg.collision.encounterRangeMeters);
            request.inputs=zeros(2,1);
            request.operation="evaluateControlSequence";request.holds=1;
            evaluated=solvePredictiveControl("outputFeedback",request);
            testCase.verifyLessThanOrEqual(evaluated.terminal,cfg.outputFeedback.nlpTolerance);
        end
        function anExpiredAdmissionCannotDispatchTheTerminalBrake(testCase)
            cfg=testCase.cfg;cfg.outputFeedback.initializationSolveSeconds=1e-12;
            block=localBlock(cfg,0);
            % Admission of an observed, separated stopped lead vehicle.
            item=block.initialHypotheses;
            item.target=[15;0;0;0;0;0;1.6;2.4;.95;0;0];
            block.initialHypotheses=item;
            block.samples=solvePredictiveControl('outputFeedback',struct('operation',"sensor", ...
                'cfg',cfg,'hypothesis',item,'input',block.heldInput,'time',0));
            testCase.verifyError(@()collisionAvoidanceController(block,[],[],cfg,[]), ...
                'collisionAvoidanceController:compactNoFeasiblePlan');
        end
        function anExpiredAdmissionCannotAuthorizeAnUncheckedSeed(testCase)
            cfg=testCase.cfg;cfg.outputFeedback.initializationSolveSeconds=1e-12;
            block=localBlock(cfg,0);item=block.initialHypotheses;
            item.target=[0;0;0;0;0;0;1.6;2.4;.95;0;0];block.initialHypotheses=item;
            block.samples=solvePredictiveControl('outputFeedback',struct('operation',"sensor", ...
                'cfg',cfg,'hypothesis',item,'input',block.heldInput,'time',0));
            testCase.verifyError(@()collisionAvoidanceController(block,[],[],cfg,[]), ...
                'collisionAvoidanceController:compactNoFeasiblePlan');
        end
        function theDefaultOptimizesDirectInputsWithoutMemoryMaps(testCase)
            cfg=collisionAvoidanceControllerConfig();
            testCase.verifyEqual(cfg.outputFeedback.method,"ipopt");
            testCase.verifyEmpty(testCase.state.memory);
            testCase.verifyFalse(isfield(testCase.state,'committedPolicy'));
            testCase.verifyTrue(testCase.prediction.metadata.nonlinearValidationPerformed);
            testCase.verifyFalse(testCase.prediction.metadata.robustNonlinearSafetyCertified);
            testCase.verifyEqual(testCase.prediction.metadata.nlpVariables, ...
                2*testCase.prediction.metadata.controlNodes);
        end
        function previewGrowthReusesTheCompiledProblem(testCase)
            cfg=testCase.cfg;cfg.outputFeedback.horizonResolutionSeconds=.5;
            cfg.model.speedMaximum=8;
            [~,~,baseline]=collisionAvoidanceController(localBlock(cfg,8),[],[],cfg,[]);
            % The driving model permits speeds above the build-time sizing
            % speed. The longer horizon must span more than one compiled block.
            block=localBlock(cfg,24);
            [~,inputs,prediction]=collisionAvoidanceController(block,[],[],cfg,[]);
            testCase.verifyGreaterThan(prediction.metadata.predictionWindow.allocatedSeconds, ...
                baseline.metadata.predictionWindow.allocatedSeconds);
            testCase.verifyEqual(prediction.metadata.controlNodes,baseline.metadata.controlNodes);
            testCase.verifyTrue(prediction.metadata.nlpCacheHit);
            % Compare every boundary and integration sample with a sequence
            % of short rollouts started at their actual preceding endpoints.
            item=block.initialHypotheses;previous=block.heldInput;trace=prediction.scenarios{1};
            substeps=cfg.outputFeedback.validationSubsteps;
            for first=1:20:size(inputs,2)
                last=min(first+19,size(inputs,2));
                replay=solvePredictiveControl('outputFeedback',struct('operation',"validateInputSequence", ...
                    'cfg',cfg,'hypotheses',item,'input',previous,'inputs',inputs(:,first:last)));
                part=replay.trajectories{1};
                testCase.verifyEqual(trace.collisionEgo(:,first+1:last+1),part.collisionEgo(:,2:end),AbsTol=1e-12);
                samples=substeps*(first-1)+2:substeps*last+1;
                testCase.verifyEqual(trace.denseEgo(:,samples),part.denseEgo(:,2:end),AbsTol=1e-12);
                item.ego=part.collisionEgo(:,end);previous=inputs(:,last);
            end
        end
        function everyAppliedHoldUsesThePredictedCommand(testCase)
            u=testCase.prediction.scenarios{1}.inputs;
            testCase.verifyEqual(testCase.command.actuatorInput,u(:,1),AbsTol=1e-12);
            testCase.verifyEqual(size(u,2),testCase.prediction.metadata.horizonSteps);
            testCase.verifyEqual(size(testCase.prediction.scenarios{1}.denseEgo,2), ...
                testCase.cfg.outputFeedback.validationSubsteps*testCase.prediction.metadata.horizonSteps+1);
        end
        function finiteActuatorRatesRemainBoundedInBothDirections(testCase,requestedSpeed,integrationMesh)
            cfg=testCase.cfg;cfg.referenceSpeed=requestedSpeed;
            cfg.outputFeedback.validationSubsteps=integrationMesh;
            cfg.outputFeedback.steeringRateMaximum=1;
            cfg.model.brakingRatioRateMaximum=.8;
            block=localBlock(cfg,8);
            [~,~,prediction]=collisionAvoidanceController(block,[],[],cfg,[]);
            u=prediction.scenarios{1}.inputs;
            rates=diff([block.heldInput,u],1,2)/cfg.controller.sampleTime;
            limits=[cfg.outputFeedback.steeringRateMaximum;cfg.model.brakingRatioRateMaximum];
            testCase.verifyLessThanOrEqual(max(rates,[],2),limits+1e-8);
            testCase.verifyGreaterThanOrEqual(min(rates,[],2),-limits-1e-8);
            states=prediction.scenarios{1}.denseEgo(4:6,:);
            testCase.verifyGreaterThanOrEqual(min(states(1,:)), -1e-6);
        end
        function defaultReplayAllowsSteeringChangesWithoutAnActuatorRateContract(testCase)
            item=testCase.block.initialHypotheses;item.ego(4:6)=[2;0;0];
            inputs=[.5,-.5;-1,-1];
            result=solvePredictiveControl('outputFeedback',struct('operation',"validateInputSequence", ...
                'cfg',testCase.cfg,'hypotheses',item,'input',zeros(2,1),'inputs',inputs));
            testCase.verifyTrue(result.accepted);
            testCase.verifyEqual(result.trajectories{1}.inputs,inputs,AbsTol=1e-14);
        end
        function replayRejectsChangesExceedingAnExplicitSteeringRate(testCase)
            cfg=testCase.cfg;cfg.outputFeedback.steeringRateMaximum=1;
            item=testCase.block.initialHypotheses;item.ego(4:6)=0;
            result=solvePredictiveControl('outputFeedback',struct('operation',"validateInputSequence", ...
                'cfg',cfg,'hypotheses',item,'input',zeros(2,1),'inputs',[.5,-.5;-1,-1]));
            testCase.verifyFalse(result.accepted);
            testCase.verifyGreaterThan(result.maximumViolation,.4);
        end
        function removingSteeringSlewPreservesAngleBounds(testCase)
            item=testCase.block.initialHypotheses;item.ego(4:6)=0;
            result=solvePredictiveControl('outputFeedback',struct('operation',"validateInputSequence", ...
                'cfg',testCase.cfg,'hypotheses',item,'input',zeros(2,1),'inputs',[.7;-1]));
            testCase.verifyFalse(result.accepted);
            testCase.verifyGreaterThan(result.maximumViolation,.08);
        end
        function diagonalClearanceUsesTheFullDistanceDual(testCase)
            item=testCase.block.initialHypotheses;item.ego=[0;0;pi;.3;0;0];
            % Both axis gaps fall below the margin while the diagonal exceeds it.
            axisGap=.8*testCase.cfg.outputFeedback.clearanceMeters;
            center=[testCase.cfg.vehicle.length/2+2.4;testCase.cfg.vehicle.width/2+.95]+axisGap;
            item.target=[center;0;0;0;0;1.6;2.4;.95;0;0];
            result=solvePredictiveControl('outputFeedback',struct('operation',"validateInputSequence", ...
                'cfg',testCase.cfg,'hypotheses',item,'input',zeros(2,1),'inputs',[0;-1]));
            testCase.verifyTrue(result.accepted);
        end
        function stabilityStateCapsDoNotRejectCollisionFreeMotion(testCase)
            cfg=testCase.cfg;cfg.model.speedMaximum=10;cfg.model.lateralVelocityMaximum=.1;cfg.model.yawRateMaximum=.1;
            item=testCase.block.initialHypotheses;item.ego(4:6)=[19;.2;.2];
            result=solvePredictiveControl('outputFeedback',struct('operation',"validateInputSequence", ...
                'cfg',cfg,'hypotheses',item,'input',zeros(2,1),'inputs',[0;0]));
            testCase.verifyTrue(result.accepted);
        end
        function symbolicTireClippingCannotAuthorizeAnUndefinedPhysicalFlow(testCase)
            item=testCase.block.initialHypotheses;item.ego=[0;0;0;4;-10;0];
            input=[testCase.cfg.outputFeedback.steeringMaximum;-1];
            testCase.verifyError(@()nonlinearBicycleModel.derivative(item.ego,input,testCase.cfg), ...
                'collisionAvoidanceController:invalidTireOperatingPoint');
            request=struct('operation',"validateInputSequence",'cfg',testCase.cfg, ...
                'hypotheses',item,'input',input,'inputs',input);
            value=solvePredictiveControl('outputFeedback',request);
            testCase.verifyFalse(value.accepted);
            request.operation="evaluateControlSequence";request.holds=1;
            value=solvePredictiveControl('outputFeedback',request);
            testCase.verifyGreaterThan(value.forward,1);
            step=1e-6;plus=request;minus=request;
            plus.inputs(1)=plus.inputs(1)+step;minus.inputs(1)=minus.inputs(1)-step;
            p=solvePredictiveControl('outputFeedback',plus);m=solvePredictiveControl('outputFeedback',minus);
            testCase.verifyEqual(value.forwardGradient(1),(p.forward-m.forward)/(2*step),AbsTol=1e-4);
        end
        function continuationReplaysTheUpdatedPhysicalState(testCase)
            block=localNextBlock(testCase.state,testCase.cfg);
            [command,~,prediction,state]=collisionAvoidanceController(block,[],[],testCase.cfg,testCase.state);
            expected=localAdvanceHold(state.hypotheses(1),command.actuatorInput,testCase.cfg);
            testCase.verifyEqual(prediction.scenarios{1}.ego(:,2),expected.ego,AbsTol=1e-5);
            testCase.verifyTrue(prediction.metadata.nlpCacheHit);
        end
        function transitionPredictionErrorsStayWithinTheSensorNoiseBounds(testCase)
            cfg=testCase.cfg;cfg.outputFeedback.nlpJit=true;
            item=testCase.block.initialHypotheses;
            item.ego=[0;0;-1.7876160012;4.5485240535;9.0552937408;-3.1554270904];
            input=[-.6106706604;.8325661619];
            exact=ode45(@(~,x)nonlinearBicycleModel.derivative(x,input,cfg), ...
                [0,cfg.controller.sampleTime],item.ego,odeset('RelTol',1e-11,'AbsTol',1e-13));
            count=round(cfg.controller.sampleTime/cfg.outputFeedback.sensorPeriod);
            for j=1:count
                item=solvePredictiveControl('outputFeedback',struct('operation',"advance", ...
                    'cfg',cfg,'hypothesis',item,'input',input,'duration',cfg.outputFeedback.sensorPeriod,'endOfHold',j==count));
                reference=deval(exact,j*cfg.outputFeedback.sensorPeriod);
                if j==count,reference=nonlinearBicycleModel.sampleEndState(reference,input,cfg);end
                predicted=solvePredictiveControl('outputFeedback',struct('operation',"sensor", ...
                    'cfg',cfg,'hypothesis',item,'input',input,'time',j*cfg.outputFeedback.sensorPeriod));
                physical=item;physical.ego=reference;
                measured=solvePredictiveControl('outputFeedback',struct('operation',"sensor", ...
                    'cfg',cfg,'hypothesis',physical,'input',input,'time',predicted.time));
                testCase.verifyLessThanOrEqual(norm(predicted.position-measured.position),cfg.outputFeedback.noiseBounds(1));
                testCase.verifyLessThanOrEqual(norm(predicted.acceleration-measured.acceleration),cfg.outputFeedback.noiseBounds(2));
                testCase.verifyLessThanOrEqual(abs(predicted.yawRate-measured.yawRate),cfg.outputFeedback.noiseBounds(3));
            end
        end
        function endpointClearanceCannotReplaceTerminalMembership(testCase)
            item=testCase.block.initialHypotheses;item.ego=[0;0;0;3;0;0];
            item.target=[30;0;pi;5;0;0;1.6;2.4;.95;0;0];
            result=solvePredictiveControl('outputFeedback',struct('operation',"validateInputSequence", ...
                'cfg',testCase.cfg,'hypotheses',item,'input',zeros(2,1),'inputs',[0;0]));
            testCase.verifyFalse(result.accepted);
            testCase.verifyFalse(result.trajectories{1}.terminal.member);
        end
        function everyReturnedPlanHasAnExplicitTerminalContinuation(testCase)
            testCase.verifyTrue(testCase.prediction.metadata.terminalSetEnforced);
            testCase.verifyTrue(testCase.state.terminal.member);
            testCase.verifyTrue(testCase.state.terminal.safetyAssumed);
            testCase.verifyEqual(testCase.state.terminal.input, ...
                terminalSafeSet.movingControl(testCase.cfg));
        end
        function rollingHandoffSeparatesTheWholeHeadingConeAtCruise(testCase)
            cfg=testCase.cfg;cfg.model.speedMaximum=24;
            shape=[2.4;.95;0;0];x=[0;0;0;20;.18;-.06];
            tail=struct('straight',true,'stopped',false,'course',0,'courseWidth',.03, ...
                'minSpeed',21,'travel',Inf);
            box=[12;0;0;21;0;0;1.6;shape];errors=[.05;.02;.005];
            check=@(ego,scales,box,forecast) terminalSafeSet.rollingSeparation( ...
                ego,shape,errors,.01,scales,box,forecast,1,cfg);
            nominal=ones(4,1);
            testCase.verifyTrue(check(x,nominal,box,tail));
            testCase.verifyFalse(check(x,[.1;.1;1;1],box,tail));
            testCase.verifyFalse(check([x(1:4);.65;0],nominal,box,tail));
            tail.minSpeed=20;
            testCase.verifyFalse(check(x,nominal,box,tail));
            tail.stopped=true;tail.travel=0;box(4)=0;
            testCase.verifyFalse(check(x,nominal,box,tail));
            box(1:2)=[5;4];
            testCase.verifyTrue(check(x,nominal,box,tail));
            tail.stopped=false;tail.straight=false;tail.travel=3;
            testCase.verifyFalse(check(x,nominal,box,tail));
        end

        function cruiseCanHandOffWithResidualLateralMotion(testCase)
            cfg=testCase.cfg;cfg.model.speedMaximum=24;
            item=testCase.block.initialHypotheses;item.ego=[0;0;0;20;.18;-.06];
            item.target=[12;0;0;21;0;0;1.6;2.4;.95;0;0];
            request=struct('operation',"validateInputSequence",'cfg',cfg, ...
                'hypotheses',item,'input',[0;0],'inputs',[0;0]);
            value=solvePredictiveControl('outputFeedback',request);
            testCase.assertTrue(value.accepted);
            terminal=value.trajectories{1}.terminal;
            testCase.verifyEqual(terminal.input,[0;0]);
            testCase.verifyEqual(terminal.exitSteps,Inf);
            testCase.verifyTrue(terminal.safetyAssumed);
            testCase.verifyFalse(terminal.safetyProved);
        end

        function neutralCoastEnclosesTheFootprintDuringLateralRelaxation(testCase)
            cfg=testCase.cfg;shape=[2.1;.9;.4;-.12];
            x=[5;-3;.6;1.6;-.24;.32];bodyError=[.08;.05;.04];yawError=.06;
            swept=terminalSafeSet.neutralCoastFootprint(x,shape,bodyError,yawError,cfg);
            fixedAxes=[cos(x(3)),-sin(x(3));sin(x(3)),cos(x(3))];
            vertices=shape(3:4)+shape(1:2).*[-1,1,1,-1;-1,-1,1,1];
            worst=-Inf;
            for sign=[-1,1]
                actual=x;actual(3)=x(3)+sign*yawError;
                actual(4:6)=x(4:6)+sign*bodyError;
                for k=1:600
                    axes=[cos(actual(3)),-sin(actual(3));sin(actual(3)),cos(actual(3))];
                    points=fixedAxes.'*(actual(1:2)-x(1:2)+axes*vertices);
                    worst=max(worst,max(abs(points-swept(3:4))-swept(1:2),[],'all'));
                    actual=nonlinearBicycleModel.sample(actual,[0;0],cfg);
                end
            end
            testCase.verifyLessThanOrEqual(worst,1e-11);
            straight=[x(1:4);0;0];
            strip=terminalSafeSet.neutralCoastFootprint(straight,shape,zeros(3,1),0,cfg);
            testCase.verifyEqual(strip([2 4]),shape([2 4]),AbsTol=1e-12);
            testCase.verifyEqual(strip(3)-strip(1),shape(3)-shape(1),AbsTol=1e-12);
        end

        function theActiveTerminalContinuationUsesNeutralDrive(testCase)
            item=testCase.block.initialHypotheses;item.ego=[0;0;.1;3;.4;.2];item.target=[0;20;pi/2;10;0;0;1.6;2.4;.95;0;0];
            request=struct('operation',"validateInputSequence",'cfg',testCase.cfg, ...
                'hypotheses',item,'input',[.2;0],'inputs',[.2;0]);
            value=solvePredictiveControl('outputFeedback',request);
            testCase.verifyTrue(value.accepted);
            terminal=value.trajectories{1}.terminal;
            testCase.verifyEqual(terminal.input(1),0);
            testCase.verifyGreaterThan(terminal.bridgeHolds,0);
            testCase.verifyEqual(terminal.model,"collisionFreeContinuation");
            testCase.verifyEqual(terminal.input(2),0);
        end
        function terminalEntryHonorsAnExplicitSteeringSlewContract(testCase)
            cfg=testCase.cfg;cfg.outputFeedback.steeringRateMaximum=.1;
            item=testCase.block.initialHypotheses;item.ego(4:6)=[3;0;0];item.target=[0;20;pi/2;10;0;0;1.6;2.4;.95;0;0];
            request=struct('operation',"validateInputSequence",'cfg',cfg, ...
                'hypotheses',item,'input',[.4;0],'inputs',[.4;0]);
            value=solvePredictiveControl('outputFeedback',request);
            testCase.verifyFalse(value.accepted);
            testCase.verifyGreaterThan(value.trajectories{1}.terminal.value,.39);
        end
        function obsoleteWarmIteratesCannotOverwriteTheExecutablePlan(testCase)
            cfg=testCase.cfg;cfg.referenceSpeed=3;cfg.outputFeedback.maximumSolveSeconds=1e-9;
            cfg.outputFeedback.initializationSolveSeconds=2;
            block=localBlock(cfg,0);item=block.initialHypotheses;
            item.target=[8;5;0;0;0;0;1.6;2.4;.95;0;0];block.initialHypotheses=item;
            block.samples=solvePredictiveControl('outputFeedback',struct('operation',"sensor", ...
                'cfg',cfg,'hypothesis',item,'input',block.heldInput,'time',0));
            [~,~,~,state]=collisionAvoidanceController(block,[],[],cfg,[]);
            expected=state.fineControls(:,2);
            state.searchFineControls=repmat([0;1],1,state.horizonSteps);
            block=localNextBlock(state,cfg);
            [command,~,prediction]=collisionAvoidanceController(block,[],[],cfg,state);
            testCase.verifyEqual(command.actuatorInput,expected,AbsTol=1e-12);
            testCase.verifyTrue(prediction.metadata.retainedFinePlanUsed);
            % The score drops by at least the area of the executed hold.
            remaining=state.pcbfValue-cfg.controller.sampleTime*state.stageDeficits(1);
            testCase.verifyLessThanOrEqual(prediction.metadata.pcbfValue,remaining+1e-9);
            testCase.verifyLessThanOrEqual(prediction.metadata.maximumConstraintViolation,1e-6);
        end
        function aMissingRawReadingIsRejected(testCase)
            block=localNextBlock(testCase.state,testCase.cfg);block.samples(2)=[];
            testCase.verifyError(@()collisionAvoidanceController(block,[],[],testCase.cfg,testCase.state), ...
                'collisionAvoidanceController:invalidSensorGrid');
        end
        function anInconsistentMeasurementDoesNotResetTheEstimate(testCase)
            block=testCase.block;block.samples.position(1)=block.samples.position(1)+1;
            testCase.verifyError(@()collisionAvoidanceController(block,[],[],testCase.cfg,[]), ...
                'collisionAvoidanceController:emptyJointInformation');
        end
        function optimizedMemorySeedsCannotBeSilentlyIgnored(testCase)
            block=testCase.block;block.initialMemory=0;
            testCase.verifyError(@()collisionAvoidanceController(block,[],[],testCase.cfg,[]), ...
                'collisionAvoidanceController:unsupportedCompactMemory');
        end
        function theMeasuredInputMustMatchTheCommittedCommand(testCase)
            block=localNextBlock(testCase.state,testCase.cfg);block.heldInput(1)=block.heldInput(1)+.01;
            testCase.verifyError(@()collisionAvoidanceController(block,[],[],testCase.cfg,testCase.state), ...
                'collisionAvoidanceController:actuationMismatch');
        end
        function thePredictionMatchesSensorPeriodPropagation(testCase)
            block=localNextBlock(testCase.state,testCase.cfg);
            item=testCase.state.hypotheses(1);
            item=localAdvanceHold(item,testCase.state.appliedInput,testCase.cfg);
            testCase.verifyEqual(testCase.prediction.scenarios{1}.ego(:,2),item.ego,AbsTol=1e-5);
            testCase.verifyEqual(block.time,testCase.cfg.controller.sampleTime,AbsTol=1e-12);
        end
        function aFinePlanIsValidatedWithoutCoarseReinterpolation(testCase)
            inputs=repmat([.025,-.025;-.1,-.1],1,30);
            result=solvePredictiveControl('outputFeedback',struct('operation',"validateInputSequence", ...
                'cfg',testCase.cfg,'hypotheses',testCase.block.initialHypotheses, ...
                'input',testCase.block.heldInput,'inputs',inputs));
            expected=localRefinedSequence(testCase.block.initialHypotheses.ego,inputs,testCase.cfg);
            testCase.verifyTrue(result.accepted);
            testCase.verifyEqual(result.trajectories{1}.inputs,inputs,AbsTol=1e-14);
            testCase.verifyEqual(result.trajectories{1}.ego(:,end),[expected(1:3,end);expected(4:6,end)],AbsTol=1e-10);
        end
        function passingThroughTheTargetAccumulatesPositiveDeficit(testCase)
            item=testCase.block.initialHypotheses;item.target=[8;0;0;0;0;0;1.6;2.4;.95;0;0];
            result=solvePredictiveControl('outputFeedback',struct('operation',"validateInputSequence", ...
                'cfg',testCase.cfg,'hypotheses',item,'input',zeros(2,1),'inputs',zeros(2,60)));
            testCase.assertTrue(result.accepted);
            testCase.verifyTrue(result.trajectories{1}.terminal.member);
            testCase.verifyGreaterThan(max(result.stageDeficits),testCase.cfg.outputFeedback.clearanceMeters);
        end
        function aFeasiblePrimaryOptimumCanDispatchWithHardTerminalMembership(testCase)
            % A previously tracked opposing vehicle exercises the nonzero
            % initial deficit independently of cold target acquisition.
            cfg=collisionAvoidanceControllerConfig(struct('referenceSpeed',15,'outputFeedback', ...
                struct('initializationSolveSeconds',10)));
            [ego,target,road]=collisionThreatScenario("headOn",cfg);
            block=localBlock(cfg,15);
            block.initialEgoState=ego;
            block.initialHypotheses.ego=ego;block.initialHypotheses.target=target;
            block.samples=solvePredictiveControl('outputFeedback',struct('operation',"sensor",'cfg',cfg, ...
                'hypothesis',block.initialHypotheses,'input',block.heldInput,'time',0));
            prepareCollisionAvoidanceController(block,road,cfg);
            [~,~,prediction]=collisionAvoidanceController(block,[],road,cfg,[]);
            info=prediction.metadata;
            testCase.verifyTrue(info.restorationAttempted);
            testCase.verifyGreaterThan(info.initialRestorationSlack,0);
            testCase.verifyEqual(string(info.solver),"casadiIpoptCompactPcbf");
            testCase.verifyGreaterThan(info.nlpAttempts,0);
            testCase.verifyGreaterThan(info.nlpIterations,0);
            testCase.verifyTrue(info.primaryOptimumComputed && info.deficitDescentMet);
            testCase.verifyEqual(info.pcbfValue,0);
            testCase.verifyTrue(info.terminalSetEnforced);
            testCase.verifyLessThanOrEqual(info.terminalValue,cfg.outputFeedback.nlpTolerance);
        end
        function highSpeedLeadAvoidanceKeepsRearWheelSlipBelowThePureCorneringPeak(testCase,leadEncounter)
            folder=testCase.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture());
            campaign=runJointOutputFeedbackScenario(Frames=160,Speeds=25,Scenarios=leadEncounter, ...
                RandomSeed=20261107,OutputDirectory=string(folder.Folder), ...
                ControllerConfiguration=struct('outputFeedback',struct('initializationSolveSeconds',10,'maximumSolveSeconds',1)));
            testCase.assertEqual(campaign.results.outcome,"completed");
            data=jsondecode(fileread(campaign.results.source));cfg=data.configuration;
            x=[data.trace.stateAfterHold];
            rearSlip=atan2(x(5,:)-cfg.vehicle.lr*x(6,:),x(4,:));
            tire=nonlinearBicycleModel.tireParameters(cfg);
            pureCorneringPeak=atan(3*tire.longitudinalForceScale(2)/tire.corneringStiffness(2));
            testCase.verifyLessThan(max(abs(rearSlip)),pureCorneringPeak);
            metadata=[data.trace.metadata];
            compared=[metadata.performanceAcceptedSteps]>0;
            testCase.verifyTrue(all([metadata(compared).interventionCostChange]<0));
            testCase.verifyTrue(all([metadata.deficitDescentMet]));
            testCase.verifyLessThanOrEqual([metadata.pcbfValue],128*eps*[metadata.horizonSteps]);
            testCase.verifyFalse(data.nodeCollisionDetected);
            testCase.verifyLessThan(abs(x(2,end)),cfg.vehicle.width/2);
        end
        function aMovingSuffixCanBeExtendedWhenRepeatingItsLastInputWouldStop(testCase)
            cfg=testCase.cfg;cfg.referenceSpeed=1.5;cfg.outputFeedback.maximumSolveSeconds=1e-12;
            block=localBlock(cfg,.3);item=block.initialHypotheses;
            brake=[0;-.1];count=0;
            while item.ego(4)>0 && count<60
                item=localAdvanceHold(item,brake,cfg);
                count=count+1;
            end
            testCase.assertEqual(item.ego(4),0);count=count-1;
            testCase.assertGreaterThan(count,2);
            [~,~,~,prior]=collisionAvoidanceController(block,[],[],cfg,[]);
            prior.fineControls=repmat(brake,1,count);prior.appliedInput=brake;
            block=localNextBlock(prior,cfg);
            [command,inputs,prediction]=collisionAvoidanceController(block,[],[],cfg,prior);
            testCase.verifyEqual(command.actuatorInput,brake);
            testCase.verifyEqual(inputs(:,1:count-1),prior.fineControls(:,2:end));
            testCase.verifyEqual(inputs(:,end),terminalSafeSet.movingControl(cfg));
            testCase.verifyFalse(prediction.metadata.restorationAttempted);
            testCase.verifyGreaterThan(min(prediction.scenarios{1}.collisionEgo(4,:)),0);
            testCase.verifyTrue(prediction.scenarios{1}.terminal.member);
        end
        function stoppingBeforeAnInRangeLeadCanSatisfyTerminalMembership(testCase)
            cfg=testCase.cfg;cfg.referenceSpeed=3;
            block=localBlock(cfg,3);item=block.initialHypotheses;
            item.target=[5.6;0;0;0;0;0;1.6;2.4;.95;0;0];
            request=struct('operation',"validateInputSequence",'cfg',cfg, ...
                'hypotheses',item,'input',block.heldInput,'inputs',repmat([0;-.8],1,60));
            parked=solvePredictiveControl('outputFeedback',request);
            testCase.assertTrue(parked.accepted);
            testCase.verifyTrue(parked.trajectories{1}.terminal.member);
            testCase.verifyEqual(parked.trajectories{1}.terminal.exitSteps,Inf);
            testCase.verifyEqual(parked.trajectories{1}.ego(4:6,end),zeros(3,1));
        end
        function brakingToRestUsesTheSameSafetyConstraints(testCase)
            cfg=testCase.cfg;item=testCase.block.initialHypotheses;
            item.ego(4)=.05*cfg.model.brakeHoldSpeed;
            item.target=[16;0;0;3;0;0;1.6;2.4;.95;0;0];
            inputs=repmat([0;-.2],1,4);
            request=struct('operation',"evaluateControlSequence",'cfg',cfg, ...
                'hypotheses',item,'input',inputs(:,1),'holds',ones(1,4),'inputs',inputs);
            value=solvePredictiveControl('outputFeedback',request);
            testCase.verifyLessThanOrEqual(max([value.forward;value.stage;value.terminal]), ...
                cfg.outputFeedback.nlpTolerance);
            request.operation="validateInputSequence";
            checked=solvePredictiveControl('outputFeedback',request);
            testCase.assertTrue(checked.accepted);
            trace=checked.trajectories{1};
            testCase.verifyEqual(trace.collisionEgo(4:6,2:end),zeros(3,4));
            testCase.verifyEqual(checked.pcbfDeficit,0);
            testCase.verifyTrue(trace.terminal.member);

            % The same stopped ego and input with a target approaching head-on.
            item.target(3)=pi;request.hypotheses=item;
            unsafe=solvePredictiveControl('outputFeedback',request);
            testCase.verifyFalse(unsafe.accepted);
        end
        function aDepartingTargetCanClearAStationaryTerminalEgo(testCase)
            cfg=testCase.cfg;x=zeros(6,1);
            q=[16;0;0;3;0;0;1.6;2.4;.95;0;0];
            [value,~,~,steps]=terminalSafeSet.movingValue(x,q,cfg);
            testCase.verifyLessThanOrEqual(value,0);
            testCase.verifyTrue(isfinite(steps));
            q(4)=0;
            [~,~,~,steps]=terminalSafeSet.movingValue(x,q,cfg);
            testCase.verifyEqual(steps,Inf);
        end
        function condensedGradientsDifferentiateTheActualConstraintValues(testCase,integrationMesh)
            cfg=testCase.cfg;cfg.outputFeedback.nlpJit=true;
            cfg.outputFeedback.validationSubsteps=integrationMesh;
            item=testCase.block.initialHypotheses;item.ego=[0;0;.12;4;.1;.03];
            item.target=[8;3;.8;2;0;.04;1.6;2.4;.95;0;0];
            request=struct('operation',"evaluateControlSequence",'cfg',cfg, ...
                'hypotheses',item,'input',[0;0],'holds',[1,2,2],'inputs',[.12,.1,.08;.1,.12,.1]);
            value=solvePredictiveControl('outputFeedback',request);
            direction=[.2;-.3;.1;.2;-.15;.4];step=1e-5;
            plus=request;minus=request;
            plus.inputs=request.inputs+step*reshape(direction,2,[]);
            minus.inputs=request.inputs-step*reshape(direction,2,[]);
            p=solvePredictiveControl('outputFeedback',plus);m=solvePredictiveControl('outputFeedback',minus);
            gradient=[value.stageGradient,value.forwardGradient,value.terminalGradient].'*direction;
            difference=([p.stage;p.forward;p.terminal]-[m.stage;m.forward;m.terminal])/(2*step);
            testCase.verifyEqual(gradient,difference,AbsTol=2e-4);
            testCase.verifyEqual(value.costGradient.'*direction,(p.cost-m.cost)/(2*step),AbsTol=2e-4);
        end
        function predictionsAgreeWithFreshReplayAcrossFrames(testCase,movingTarget)
            cfg=testCase.cfg;cfg.referenceSpeed=3;cfg.outputFeedback.nlpJit=true;
            block=localBlock(cfg,2);item=block.initialHypotheses;
            if movingTarget,item.target=[35;15;pi/2;2;0;.04;1.6;2.4;.95;0;0];end
            block.samples=solvePredictiveControl('outputFeedback',struct('operation',"sensor", ...
                'cfg',cfg,'hypothesis',item,'input',block.heldInput,'time',0));
            other=item;other.ego(1)=other.ego(1)+.005;
            block.initialHypotheses=[item,other];state=[];
            for k=1:2
                [~,inputs,prediction,state]=collisionAvoidanceController(block,[],[],cfg,state);
                replay=solvePredictiveControl('outputFeedback',struct('operation',"validateInputSequence", ...
                    'cfg',cfg,'hypotheses',state.hypotheses,'input',block.heldInput,'inputs',inputs,'coastProof',state.coastProof));
                testCase.verifyTrue(replay.accepted);
                testCase.verifyEqual(numel(prediction.scenarios),2);
                testCase.verifyEqual(replay.maximumViolation,prediction.metadata.maximumConstraintViolation,AbsTol=1e-12);
                for s=1:numel(prediction.scenarios)
                    actual=prediction.scenarios{s};expected=replay.trajectories{s};
                    testCase.verifyEqual(actual.denseEgo,expected.denseEgo,AbsTol=1e-12);
                    testCase.verifyEqual(actual.ego,expected.ego,AbsTol=1e-12);
                    testCase.verifyEqual(actual.targets,expected.targets,AbsTol=1e-12);
                    testCase.verifyEqual(actual.terminal,expected.terminal);
                    testCase.verifyTrue(actual.terminal.member);
                end
                block=localNextBlock(state,cfg);
            end
        end
        function nonuniformInputKnotsPreserveDirectionalDerivatives(testCase,integrationMesh,movingTarget)
            cfg=testCase.cfg;cfg.outputFeedback.nlpJit=true;
            cfg.outputFeedback.validationSubsteps=integrationMesh;
            item=testCase.block.initialHypotheses;item.ego=[0;0;.12;3.3;.08;.03];
            item.target=[];
            if movingTarget,item.target=[12;4;.8;2;0;.04;1.6;2.4;.95;0;0];end
            other=item;other.ego(2)=other.ego(2)+.03;other.ego(4)=other.ego(4)+.04;
            other.parameters(3:4)=.98;
            request=struct('operation',"evaluateControlSequence",'cfg',cfg, ...
                'hypotheses',[item,other],'input',zeros(2,1),'holds',[1,2,4,3,6], ...
                'inputs',[.02,.07,.1,.04,-.01;-.05,.08,.12,.02,-.04]);
            value=solvePredictiveControl('outputFeedback',request);
            direction=[.2;-.3;.1;.2;-.15;.4;.12;-.1;-.2;.05];step=1e-6;
            plus=request;minus=request;
            plus.inputs=request.inputs+step*reshape(direction,2,[]);
            minus.inputs=request.inputs-step*reshape(direction,2,[]);
            p=solvePredictiveControl('outputFeedback',plus);m=solvePredictiveControl('outputFeedback',minus);
            actual=[value.stageGradient,value.forwardGradient,value.terminalGradient].'*direction;
            expected=([p.stage;p.forward;p.terminal]-[m.stage;m.forward;m.terminal])/(2*step);
            testCase.verifyEqual(actual,expected,AbsTol=3e-4);
            testCase.verifyEqual(value.costGradient.'*direction,(p.cost-m.cost)/(2*step),AbsTol=3e-4);
            testCase.verifyEqual(value.forwardGradient(3:end,1),zeros(8,1));
            testCase.verifyGreaterThan(abs(value.forwardGradient(2,1)),1e-3);
        end
        function nativeDerivativesAgreeAcrossChangingHorizons(testCase,integrationMesh,movingTarget)
            root=fileparts(fileparts(mfilename('fullpath')));
            testCase.assumeTrue(isfile(fullfile(root,'solver','controller',['domainSensitivityKernelMex.',mexext])), ...
                'Run buildControllerKernels to test the optional native sensitivity implementation.');
            cfg=testCase.cfg;cfg.outputFeedback.validationSubsteps=integrationMesh;
            item=testCase.block.initialHypotheses;item.ego=[0;0;.12;3.3;.08;.03];item.target=[];
            if movingTarget,item.target=[12;4;.8;2;0;.04;1.6;2.4;.95;0;0];end
            other=item;other.ego(2)=other.ego(2)+.03;other.parameters(3:4)=.98;
            request=struct('operation',"evaluateControlSequence",'cfg',cfg, ...
                'hypotheses',[item,other],'input',zeros(2,1),'holds',[1,2,4,3,6], ...
                'inputs',[.02,.07,.1,.04,-.01;-.05,.08,.12,.02,-.04]);
            fields={'stage','forward','terminal','cost','stageGradient','forwardGradient', ...
                'terminalGradient','costGradient','costHessian'};
            windows={[1,2,4,3,6],[1,2,61,3,60],[2,1,1,2,1]};
            for i=1:numel(windows)
                request.holds=windows{i};request.cfg.outputFeedback.nlpJit=false;
                interpreted=solvePredictiveControl('outputFeedback',request);
                request.cfg.outputFeedback.nlpJit=true;
                native=solvePredictiveControl('outputFeedback',request);
                for j=1:numel(fields)
                    testCase.verifyEqual(native.(fields{j}),interpreted.(fields{j}),AbsTol=1e-9,RelTol=1e-12);
                end
            end
        end
        function denseStopSamplesKeepTheirPreResetSensitivity(testCase,integrationMesh)
            cfg=testCase.cfg;cfg.outputFeedback.nlpJit=true;
            cfg.outputFeedback.validationSubsteps=integrationMesh;
            item=testCase.block.initialHypotheses;item.ego=[0;0;0;.051;0;0];
            item.target=[8;3;.7;2;0;.02;1.6;2.4;.95;0;0];input=[0;-.1];
            stopped=solvePredictiveControl('outputFeedback',struct('operation',"advance",'cfg',cfg, ...
                'hypothesis',item,'input',input,'duration',cfg.controller.sampleTime,'endOfHold',true));
            testCase.assertEqual(stopped.ego(4:6),zeros(3,1));
            request=struct('operation',"evaluateControlSequence",'cfg',cfg, ...
                'hypotheses',item,'input',input,'holds',1,'inputs',input);
            value=solvePredictiveControl('outputFeedback',request);step=1e-6;
            plus=request;minus=request;plus.inputs(2)=input(2)+step;minus.inputs(2)=input(2)-step;
            p=solvePredictiveControl('outputFeedback',plus);m=solvePredictiveControl('outputFeedback',minus);
            testCase.verifyGreaterThan(abs(value.forwardGradient(2)),1e-3);
            testCase.verifyEqual([value.stageGradient(2,:).';value.forwardGradient(2,:).';value.terminalGradient(2,:).'], ...
                ([p.stage;p.forward;p.terminal]-[m.stage;m.forward;m.terminal])/(2*step),AbsTol=3e-4);
        end
        function penetrationCannotDisappearIntoAZeroDualWitness(testCase)
            item=testCase.block.initialHypotheses;item.ego=[0;0;0;1;0;0];
            item.target=[3;.2;0;0;0;0;1.6;2.4;.95;0;0];
            request=struct('operation',"evaluateControlSequence",'cfg',testCase.cfg, ...
                'hypotheses',item,'input',[0;0],'holds',[1,1],'inputs',zeros(2,2));
            value=solvePredictiveControl('outputFeedback',request);
            testCase.verifyGreaterThan(min(value.stage),testCase.cfg.outputFeedback.clearanceMeters+1);
            testCase.verifyGreaterThan(norm(value.stageGradient,'fro'),1e-5);
        end
        function centeredPenetrationHasAnImprovingTranslation(testCase,rectangleYaw)
            pose=[3;-2;rectangleYaw];shape=[2.4;.95;.2;-.1];
            [gap,gradient]=predictiveSafetyGeometry.rectangleAxisGaps(pose,shape,pose,shape);
            normal=gradient(1:2);step=1e-5;
            testCase.verifyEqual(norm(normal),1,AbsTol=1e-12);
            for side=[-1,1]
                moved=pose+[side*step*normal;0];
                gapMoved=predictiveSafetyGeometry.rectangleAxisGaps(moved,shape,pose,shape);
                testCase.verifyEqual(max(gapMoved)-max(gap),step,AbsTol=1e-10);
            end
        end
        function penetrationGradientFollowsTheActiveFacetOnEitherSide(testCase)
            ego=[1;2;.38];targets=[1.1,1.1;2.4,1.6;-.17,-.17];shape=[2.4;.95;.2;-.1];
            targetShape=[2.1;.8;-.15;.05];step=1e-6;
            [gap,gradient]=predictiveSafetyGeometry.rectangleAxisGaps(ego,shape,targets,targetShape);
            testCase.verifyLessThan(max(gap,[],1),0);
            for j=1:3
                delta=zeros(3,1);delta(j)=step;
                plus=predictiveSafetyGeometry.rectangleAxisGaps(ego+delta,shape,targets,targetShape);
                minus=predictiveSafetyGeometry.rectangleAxisGaps(ego-delta,shape,targets,targetShape);
                testCase.verifyEqual(gradient(j,:),(max(plus)-max(minus))/(2*step),AbsTol=1e-7);
            end
        end
        function centeredTerminalBridgeExposesASteeringCorrection(testCase)
            cfg=testCase.cfg;item=localBlock(cfg,8).initialHypotheses;
            item.target=[26;0;0;0;0;0;1.6;2.4;.95;0;0];
            request=struct('operation',"evaluateControlSequence",'cfg',cfg,'hypotheses',item, ...
                'input',zeros(2,1),'holds',[10,10],'inputs',zeros(2,2));
            value=solvePredictiveControl('outputFeedback',request);
            testCase.verifyLessThan(max(value.stage),0);
            testCase.verifyGreaterThan(value.terminal,1);
            centered=value.terminalGradient(1:2:end);
            testCase.verifyGreaterThan(norm(centered),1e-3);
            offsets=[-1e-8,1e-8];steering=zeros(numel(centered),numel(offsets));
            for k=1:numel(offsets)
                request.hypotheses.target(2)=offsets(k);
                near=solvePredictiveControl('outputFeedback',request);
                steering(:,k)=near.terminalGradient(1:2:end);
                testCase.verifyEqual(norm(steering(:,k)),norm(centered),AbsTol=1e-6);
            end
            testCase.verifyEqual(steering(:,1),-steering(:,2),AbsTol=1e-6);
        end
        function thePlanningMarginCanRelaxAtNodesAndRemainsHardAtTheHandoff(testCase)
            cfg=testCase.cfg;cfg.vehicle.width=2;
            margin=cfg.outputFeedback.clearanceMeters;
            testCase.verifyEqual(margin,.1);
            request=struct('operation',"validateInputSequence",'cfg',cfg, ...
                'hypotheses',testCase.block.initialHypotheses,'input',zeros(2,1),'inputs',zeros(2,1));
            % Each stationary target is alongside only at the root, on the
            % terminal bridge, or later in range under the handoff model.
            for station=[-4.75,10,42]
                for gap=[.2,margin+.01,margin,margin-.01,.014,0,-1e-9]
                    request.hypotheses.target=[station;2+gap;0;0;0;0;1.6;2.4;1;0;0];
                    result=solvePredictiveControl("outputFeedback",request);
                    if station<0
                        testCase.verifyTrue(result.accepted);
                        shortfall=max(0,margin-gap);
                        % The root shortfall decays no faster than the
                        % straight ego's speed relative to the parked target.
                        minMean=shortfall^2/(2*cfg.model.speedMaximum*cfg.controller.sampleTime);
                        testCase.verifyGreaterThanOrEqual(result.pcbfDeficit+1e-10,minMean);
                        testCase.verifyLessThanOrEqual(result.pcbfDeficit,shortfall+1e-10);
                    else
                        testCase.verifyEqual(result.accepted,gap>=margin);
                    end
                    if station>0
                        testCase.verifyEqual(result.trajectories{1}.terminal.member,gap>=margin);
                    end
                end
            end
            request.cfg.outputFeedback.clearanceMeters=.3;
            request.hypotheses.target=[-4.75;2.25;0;0;0;0;1.6;2.4;1;0;0];
            result=solvePredictiveControl("outputFeedback",request);
            testCase.verifyTrue(result.accepted);
            testCase.verifyGreaterThan(result.stageDeficits,0);
            testCase.verifyLessThan(result.stageDeficits,.05);
            request.operation="evaluateControlSequence";request.holds=1;
            value=solvePredictiveControl("outputFeedback",request);
            testCase.verifyEqual(value.stage,.3-.25,AbsTol=1e-10);
        end
        function aPositiveRootDeficitCanBeCommittedAndThenSpent(testCase,rootSideGap)
            cfg=testCase.cfg;cfg.vehicle.width=2;
            cfg.outputFeedback.initializationSolveSeconds=30;
            block=localBlock(cfg,8);item=block.initialHypotheses;
            item.target=[-4.75;2+rootSideGap;0;0;0;0;1.6;2.4;1;0;0];
            block.initialEgoState=item.ego;block.initialHypotheses=item;
            block.samples=solvePredictiveControl("outputFeedback",struct('operation',"sensor", ...
                'cfg',cfg,'hypothesis',item,'input',block.heldInput,'time',0));
            [cmd,~,prediction,state]=collisionAvoidanceController(block,[],[],cfg,[]);
            testCase.verifyEqual(cmd.actuatorInput,state.fineControls(:,1));
            replay=solvePredictiveControl("outputFeedback",struct('operation',"validateInputSequence", ...
                'hypotheses',state.hypotheses,'input',block.heldInput,'inputs',state.fineControls,'cfg',cfg));
            testCase.verifyTrue(replay.accepted);
            testCase.verifyEqual(state.stageDeficits,replay.stageDeficits,AbsTol=1e-10);
            % The density covers the instantaneous root shortfall, and its
            % integral is what gets charged for the executed hold.
            row=state.deficitCertificate.density(1,:,1);
            rootDeficit=min(row(4),max(0,row(1)+min([0,row(5:2:end)])));
            testCase.verifyGreaterThanOrEqual(rootDeficit,cfg.outputFeedback.clearanceMeters-rootSideGap-1e-10);
            testCase.verifyEqual(prediction.metadata.rootDeficitBoundMeters,rootDeficit,AbsTol=1e-12);
            limit=prediction.metadata.conditionalClearanceRateLimitMetersPerSecond;
            testCase.verifyEqual(limit*prediction.metadata.remainingDeficitMeterSeconds, ...
                max(0,cfg.outputFeedback.clearanceMeters^2-rootDeficit^2/2),AbsTol=1e-12);
            testCase.verifyGreaterThan(state.stageDeficits(1),0);
            offset=cfg.controller.sampleTime*cfg.controller.maximumHorizonSteps*cfg.outputFeedback.clearanceMeters;
            expected=cfg.controller.sampleTime*sum(state.stageDeficits)+offset*(rootSideGap<=0);
            testCase.verifyEqual(prediction.metadata.pcbfValue,expected,AbsTol=1e-12);
            testCase.verifyFalse(prediction.metadata.primaryOptimumComputed);
            [~,~,next]=collisionAvoidanceController(localNextBlock(state,cfg),[],[],cfg,state);
            % Even an overlapping root leaves a separating suffix here.
            testCase.verifyFalse(prediction.metadata.positiveGapRequired);
            testCase.verifyTrue(next.metadata.positiveGapRequired);
            testCase.verifyLessThan(next.metadata.peakDeficitMeters,cfg.outputFeedback.clearanceMeters);
            testCase.verifyEqual(next.metadata.inheritedDeficitCap,sum(state.stageDeficits(2:end)));
            testCase.verifyLessThanOrEqual(next.metadata.pcbfValue,next.metadata.suffixScoreMeterSeconds+1e-12);
            % Replay a pre-endpoint-witness certificate with its original
            % hull-only budget through the same continuation entry point.
            legacy=state;
            hull=legacy.deficitCertificate.density(:,1:4,:);
            legacy.deficitCertificate.density=hull;
            legacy.stageDeficits=predictiveSafetyGeometry.commonDensity(hull);
            legacy.deficitCertificate.stageMeters=legacy.stageDeficits;
            legacy.pcbfDeficit=sum(legacy.stageDeficits);
            [~,~,continued]=collisionAvoidanceController(localNextBlock(legacy,cfg),[],[],cfg,legacy);
            testCase.verifyEqual(continued.metadata.spentDeficitMeterSeconds, ...
                cfg.controller.sampleTime*legacy.stageDeficits(1),AbsTol=1e-12);
            testCase.verifyLessThanOrEqual(continued.metadata.pcbfValue,continued.metadata.suffixScoreMeterSeconds+1e-12);
            legacy=rmfield(state,'deficitCertificate');
            block=localNextBlock(legacy,cfg);
            [~,~,resumed]=collisionAvoidanceController(block,[],[],cfg,legacy);
            testCase.verifyFalse(resumed.metadata.positiveGapRequired);
            testCase.verifyEqual(resumed.metadata.deficitBudgetStartTime,block.time);
            testCase.verifyEqual(resumed.metadata.spentDeficitMeterSeconds,0);
            testCase.verifyEqual(resumed.metadata.inheritedDeficitCap,sum(state.stageDeficits(2:end)));
        end
        function labelBudgetsDifferentiateEachMembersOwnDeficit(testCase)
            cfg=testCase.cfg;
            item=testCase.block.initialHypotheses;item.ego=[0;0;.12;4;.1;.03];
            item.target=[2;1.5;.23;2;0;.04;1.6;2.4;.95;0;0];
            other=item;other.target(2)=4.5;
            request=struct('operation',"evaluateControlSequence",'cfg',cfg, ...
                'hypotheses',[item,other],'input',[0;0],'holds',[1,2,2], ...
                'inputs',[.12,.1,.08;.1,.12,.1]);
            value=solvePredictiveControl("outputFeedback",request);
            first=request;first.hypotheses=item;
            second=request;second.hypotheses=other;
            a=solvePredictiveControl("outputFeedback",first);
            b=solvePredictiveControl("outputFeedback",second);
            testCase.verifyEqual(value.labelLoss,[sum(max(0,a.stage));sum(max(0,b.stage))],AbsTol=1e-12);
            testCase.verifyGreaterThan(value.labelLoss(1),0);
            testCase.verifyEqual(value.labelLoss(2),0);
            direction=[.2,-.3,.1,.2,-.15,.4].';step=1e-5;
            plus=request;minus=request;
            plus.inputs=request.inputs+step*reshape(direction,2,[]);
            minus.inputs=request.inputs-step*reshape(direction,2,[]);
            p=solvePredictiveControl("outputFeedback",plus);
            m=solvePredictiveControl("outputFeedback",minus);
            testCase.verifyEqual(value.labelLossGradient.'*direction,(p.labelLoss-m.labelLoss)/(2*step),AbsTol=2e-4);
        end
        function conditioningSpendsOnlyTheSurvivingMembersDeficit(testCase,pruningPosition)
            cfg=testCase.cfg;cfg.vehicle.width=2;cfg.outputFeedback.initializationSolveSeconds=30;
            block=localBlock(cfg,8);truth=block.initialHypotheses;
            truth.target=[pruningPosition;2.05;0;0;0;0;1.6;2.4;1;0;0];
            moving=truth;moving.target(4)=7.5;
            block.initialHypotheses=[moving,truth];block.initialEgoState=truth.ego;
            block.samples=solvePredictiveControl("outputFeedback",struct('operation',"sensor", ...
                'cfg',cfg,'hypothesis',truth,'input',block.heldInput,'time',0));
            [~,~,first,state]=collisionAvoidanceController(block,[],[],cfg,[]);
            certificate=state.deficitCertificate;
            testCase.assertEqual(certificate.labelIds,[1,2]);
            testCase.verifyLessThanOrEqual(max(certificate.stageMeters,[],2),state.stageDeficits+1e-11);
            testCase.verifyEqual(predictiveSafetyGeometry.commonDensity(certificate.density),state.stageDeficits,AbsTol=1e-11);
            h=cfg.controller.sampleTime;
            commonCap=sum(state.stageDeficits(2:end));
            tightCap=sum(certificate.stageMeters(2:end,2));
            testCase.assertLessThan(tightCap,commonCap);
            [~,~,next,successor]=collisionAvoidanceController(localNextBlock(state,cfg,2),[],[],cfg,state);
            m=next.metadata;
            testCase.verifyEqual(successor.deficitCertificate.labelIds,2);
            expectedPeak=predictiveSafetyGeometry.peakDeficit(certificate.density(2:end,:,2));
            testCase.verifyEqual(m.inheritedPeakDeficitMeters,expectedPeak,AbsTol=1e-12);
            testCase.verifyEqual(m.positiveGapRequired,expectedPeak<cfg.outputFeedback.clearanceMeters);
            testCase.verifyEqual(m.spentDeficitMeterSeconds,h*certificate.stageMeters(1,2));
            testCase.verifyEqual(m.conditionedSuffixCapMeterSeconds,h*tightCap);
            testCase.verifyEqual(m.remainingDeficitMeterSeconds,h*successor.pcbfDeficit);
            [root,limit]=predictiveSafetyGeometry.deficitRateLimit(successor.deficitCertificate.density, ...
                h*successor.pcbfDeficit,cfg.outputFeedback.clearanceMeters);
            testCase.verifyEqual(m.rootDeficitBoundMeters,root);
            testCase.verifyEqual(m.conditionalClearanceRateLimitMetersPerSecond,limit);
            testCase.verifyEqual(m.totalDeficitMeterSeconds,m.spentDeficitMeterSeconds+m.remainingDeficitMeterSeconds);
            testCase.verifyLessThanOrEqual(m.totalDeficitMeterSeconds,first.metadata.totalDeficitMeterSeconds+1e-12);
            % Even after recentering, the restricted original witness
            % remains available independently of a fresh enclosure.
            testCase.verifyEqual(m.inheritedDeficitCap,tightCap);
            testCase.verifyLessThanOrEqual(m.pcbfValue,m.suffixScoreMeterSeconds+1e-12);
        end
        function historyAndForecastRemainPairedForDiagnostics(testCase,pruningPosition,budgetObservation)
            cfg=testCase.cfg;cfg.vehicle.width=2;
            cfg.outputFeedback.initializationSolveSeconds=30;
            block=localBlock(cfg,8);stopped=block.initialHypotheses;
            stopped.target=[pruningPosition;2.05;0;0;0;0;1.6;2.4;1;0;0];
            moving=stopped;moving.target([4,9])=[7.5;.98];
            block.initialHypotheses=[moving,stopped];block.initialEgoState=stopped.ego;
            block.samples=solvePredictiveControl("outputFeedback",struct('operation',"sensor", ...
                'cfg',cfg,'hypothesis',stopped,'input',block.heldInput,'time',0));
            [~,~,first,state]=collisionAvoidanceController(block,[],[],cfg,[]);
            c=state.deficitCertificate;h=cfg.controller.sampleTime;
            limit=max(c.spentMeterSeconds+h*sum(c.stageMeters,1));
            testCase.verifyEqual(first.metadata.labelTotalDeficitMeterSeconds,limit);
            testCase.verifyLessThan(limit,first.metadata.totalDeficitMeterSeconds);
            readings=localNextBlock(state,cfg,2,budgetObservation.detected);
            [~,~,next,successor]=collisionAvoidanceController(readings,[],[],cfg,state);
            c=successor.deficitCertificate;
            testCase.verifyEqual(c.labelIds,budgetObservation.labels);
            testCase.verifyEqual(next.metadata.inheritedLabelTotalMeterSeconds,limit);
            testCase.verifyEqual(next.metadata.labelTotalDeficitMeterSeconds,max(c.spentMeterSeconds+h*sum(c.stageMeters,1)));
            testCase.verifyLessThanOrEqual(next.metadata.barrierResidualMeterSeconds,1e-12);
            testCase.verifyTrue(next.metadata.deficitDescentMet);
        end

        function aNestedStationarySuffixKeepsItsTerminalWitnessWithoutReplay(testCase)
            cfg=testCase.cfg;cfg.actuation.brakingRatioMaximum=0;
            cfg.outputFeedback.initializationSolveSeconds=60;
            cfg.outputFeedback.noiseBounds=zeros(4,1);cfg.outputFeedback.maximumSolveSeconds=1e-12;
            block=localBlock(cfg,0);truth=block.initialHypotheses;
            truth.target=[20;2.05;0;0;0;0;1.6;2.4;1;0;0];
            block.initialHypotheses=truth;block.initialEgoState=truth.ego;
            block.samples=solvePredictiveControl("outputFeedback",struct('operation',"sensor", ...
                'cfg',cfg,'hypothesis',truth,'input',block.heldInput,'time',0));
            [~,~,~,state]=collisionAvoidanceController(block,[],[],cfg,[]);
            [~,~,~,state]=collisionAvoidanceController(localNextBlock(state,cfg),[],[],cfg,state);
            block=localNextBlock(state,cfg);
            [~,inputs,withCache]=collisionAvoidanceController(block,[],[],cfg,state);
            [~,replayed,fresh]=collisionAvoidanceController(block,[],[],cfg,rmfield(state,'retainedTrajectories'));
            testCase.verifyGreaterThan(withCache.metadata.inheritedSlackHolds,0);
            testCase.verifyEqual(withCache.metadata.nlpAttempts,0);
            testCase.verifyTrue(withCache.metadata.retainedFinePlanUsed);
            testCase.verifyEqual(withCache.metadata.certificateAttempts,0);
            testCase.verifyTrue(withCache.metadata.originalSuffixUsed);
            testCase.verifyEqual(withCache.scenarios{1}.density(1,:),state.deficitCertificate.density(2,:,1));
            legacy=state;
            legacy.deficitCertificate=rmfield(legacy.deficitCertificate,'density');
            [~,legacyInputs,legacyReplay]=collisionAvoidanceController(block,[],[],cfg,legacy);
            testCase.verifyEqual(legacyInputs(:,1:size(replayed,2)),replayed);
            testCase.verifyEqual(legacyReplay.metadata.inheritedSlackHolds,0);
            testCase.verifyEqual(inputs(:,1),state.fineControls(:,2));
            testCase.verifyLessThanOrEqual(withCache.metadata.labelTotalDeficitMeterSeconds, ...
                withCache.metadata.inheritedLabelTotalMeterSeconds+1e-12);
            testCase.verifyTrue(fresh.metadata.originalSuffixUsed);
            testCase.verifyEqual(inputs,replayed);
            testCase.verifyEqual(withCache.scenarios{1}.stageMeters,fresh.scenarios{1}.stageMeters);
            testCase.verifyTrue(withCache.scenarios{1}.terminal.member);
            cfg.outputFeedback.clearanceMeters=2*cfg.outputFeedback.clearanceMeters;
            [~,~,changed]=collisionAvoidanceController(block,[],[],cfg,state);
            testCase.verifyFalse(changed.metadata.positiveGapRequired);
            testCase.verifyEqual(changed.metadata.inheritedSlackHolds,0);
            testCase.verifyEqual(changed.metadata.inheritedLabelTotalMeterSeconds,Inf);
        end

        function eachPhysicalMemberHasOnePersistentTargetForecast(testCase)
            cfg=testCase.cfg;item=testCase.block.initialHypotheses;
            % The center forecast clears the ego, but the allowed turns can close the gap.
            item.target=[14;3;0;6;-1;0;1.6;2.4;1;0;0];
            item.targetObserver=struct('motionBounds',[-2,-.015;0,.015]);
            request=struct('operation',"validateInputSequence",'cfg',cfg,'hypotheses',item, ...
                'input',zeros(2,1),'inputs',zeros(2,5));
            replay=solvePredictiveControl("outputFeedback",request);
            testCase.assertNumElements(replay.trajectories,1);
            expected=predictiveSafetyGeometry.predictTarget(item.target,(0:5)*cfg.controller.sampleTime);
            testCase.verifyEqual(replay.trajectories{1}.targets,expected,AbsTol=1e-12);
            testCase.verifyFalse(replay.trajectories{1}.terminal.member);
            testCase.verifyGreaterThan(replay.trajectories{1}.terminal.value,1);
            point=request;point.hypotheses=rmfield(item,'targetObserver');
            nominal=solvePredictiveControl("outputFeedback",point);
            testCase.verifyTrue(nominal.accepted && nominal.trajectories{1}.terminal.member);
            request.operation="evaluateControlSequence";request.holds=ones(1,5);
            oracle=solvePredictiveControl("outputFeedback",request);
            testCase.verifyGreaterThanOrEqual(max(0,oracle.stage)+1e-11,replay.trajectories{1}.density(:,4));
            testCase.verifyEqual(max(0,oracle.densityStage),replay.stageDeficits,AbsTol=1e-11);
        end
        function fullObserverIntervalEntersEachNodeClearanceDirectly(testCase)
            cfg=testCase.cfg;item=testCase.block.initialHypotheses;
            item.target=[10;3.4;pi;8;-1;0;1.6;2.4;1;0;0];
            item.targetObserver=struct('motionBounds',[-4,-.05;4,.05]);
            inputs=zeros(2,25);request=struct('operation',"validateInputSequence",'cfg',cfg, ...
                'hypotheses',item,'input',zeros(2,1),'inputs',inputs);
            result=solvePredictiveControl("outputFeedback",request);
            trace=result.trajectories{1};time=trace.collisionTimes;
            [boxes,centers]=predictiveSafetyGeometry.targetMotionEnvelope( ...
                item.target,item.targetObserver.motionBounds,time,[],cfg.target.observerDomain);
            testCase.assertLessThan(max(predictiveSafetyGeometry.targetEnvelopeRange( ...
                trace.collisionEgo,boxes,centers)),cfg.collision.encounterRangeMeters);
            shape=[cfg.vehicle.length/2;cfg.vehicle.width/2;cfg.vehicle.rectangleOffset];
            gap=predictiveSafetyGeometry.rectangleClearance(trace.collisionEgo,boxes,shape);
            expected=max(0,cfg.outputFeedback.clearanceMeters-min(gap(1:end-1),gap(2:end)));
            % Arc supports may tighten the endpoint rectangle. Every admitted
            % concrete motion must still fit the stored density at both ends.
            testCase.verifyLessThanOrEqual(trace.density(:,4),expected(:)+1e-10);
            for beta=[-.015,0,.015]
                target=item.target;target(6)=beta;
                exact=predictiveSafetyGeometry.predictTarget(target,time);
                gap=predictiveSafetyGeometry.rectangleClearance(trace.collisionEgo,exact,shape);
                for endpoint=0:1
                    row=trace.density;
                    correction=min([zeros(size(row,1),1),row(:,5:2:end)+endpoint*row(:,6:2:end)],[],2);
                    covered=min(row(:,4),max(0,row(:,1)+endpoint*(row(:,2)+row(:,3))+correction));
                    physical=max(0,cfg.outputFeedback.clearanceMeters-gap(1+endpoint:end-1+endpoint));
                    testCase.verifyGreaterThanOrEqual(covered+1e-9,physical(:));
                end
            end
            testCase.verifyLessThanOrEqual(result.stageDeficits,expected(:)+1e-10);
            testCase.verifyLessThan(sum(result.stageDeficits),sum(expected));
        end
        function continuousMotionIntervalsContributeToThePrimaryDeficit(testCase)
            item=testCase.block.initialHypotheses;
            item.target=[10;3.4;pi;8;0;0;1.6;2.4;1;0;0];
            request=struct('operation',"validateInputSequence",'cfg',testCase.cfg,'hypotheses',item, ...
                'input',zeros(2,1),'inputs',zeros(2,28));
            nominal=solvePredictiveControl("outputFeedback",request);
            testCase.verifyTrue(nominal.accepted);
            testCase.verifyEqual(max(nominal.stageDeficits),0);
            % A permitted turn physically intersects the ego path while the
            % straight target clears it. Compare with that concrete member.
            turn=request;turn.hypotheses.target(6)=.13;
            witness=solvePredictiveControl("outputFeedback",turn);
            testCase.assertGreaterThan(max(witness.stageDeficits),.05);
            request.hypotheses.targetObserver=struct('motionBounds',[-1,-.13;1,.13]);
            replay=solvePredictiveControl("outputFeedback",request);
            testCase.assertNumElements(replay.trajectories,1);
            testCase.verifyGreaterThanOrEqual(replay.stageDeficits+1e-10,witness.stageDeficits);
            request.operation="evaluateControlSequence";request.holds=ones(1,28);
            oracle=solvePredictiveControl("outputFeedback",request);
            testCase.verifyGreaterThanOrEqual(max(0,oracle.stage)+1e-11,replay.trajectories{1}.density(:,4));
            testCase.verifyEqual(max(0,oracle.densityStage),replay.stageDeficits,AbsTol=1e-11);
        end
        function measuredJointMotionBoundsEnterTheSameStageAndTerminalReplay(testCase)
            item=testCase.block.initialHypotheses;
            item.target=[10;3.4;pi;8;0;0;1.6;2.4;1;0;0];
            r=struct('operation',"validateInputSequence",'cfg',testCase.cfg,'hypotheses',item, ...
                'input',zeros(2,1),'inputs',zeros(2,28));
            straight=solvePredictiveControl("outputFeedback",r);
            r.hypotheses.targetObserver=struct('motionBounds',[-1,-.13;1,.13]);
            broad=solvePredictiveControl("outputFeedback",r);
            testCase.assertGreaterThan(broad.pcbfDeficit,straight.pcbfDeficit);
            r.hypotheses.targetObserver.motionBounds=zeros(2,2);
            restricted=solvePredictiveControl("outputFeedback",r);
            testCase.verifyLessThan(restricted.pcbfDeficit,broad.pcbfDeficit);
            testCase.verifyEqual(restricted.trajectories{1}.targets,straight.trajectories{1}.targets);
            testCase.verifyTrue(restricted.accepted && restricted.trajectories{1}.terminal.member);
            r.operation="evaluateControlSequence";r.holds=ones(1,28);
            oracle=solvePredictiveControl("outputFeedback",r);
            testCase.verifyGreaterThanOrEqual(max(0,oracle.stage)+1e-11,restricted.trajectories{1}.density(:,4));
        end
        function aStoredPlanCanResumeAfterReplayWithTheCurrentMargin(testCase)
            cfg=testCase.cfg;prior=testCase.state;
            for previousMargin=[0,.2]
                prior.configuration.outputFeedback.clearanceMeters=previousMargin;
                [~,~,prediction,state]=collisionAvoidanceController(localNextBlock(prior,cfg),[],[],cfg,prior);
                testCase.verifyTrue(prediction.scenarios{1}.terminal.member);
                testCase.verifyEqual(state.configuration.outputFeedback.clearanceMeters,cfg.outputFeedback.clearanceMeters);
            end
        end
        function optimizationFromRestRespectsPhysicalVelocityBounds(testCase)
            block=localBlock(testCase.cfg,0);
            [~,~,prediction]=collisionAvoidanceController(block,[],[],testCase.cfg,[]);
            trace=prediction.scenarios{1};
            testCase.verifyGreaterThanOrEqual(min(trace.denseEgo(4,:)),-1e-6);
            request=struct('operation',"validateInputSequence",'cfg',testCase.cfg, ...
                'hypotheses',block.initialHypotheses,'input',block.heldInput,'inputs',trace.inputs);
            replay=solvePredictiveControl('outputFeedback',request);
            testCase.verifyTrue(replay.accepted);
            testCase.verifyEqual(replay.trajectories{1}.denseEgo,trace.denseEgo,AbsTol=1e-10);
        end
        function aMemberPredictingOverlapContributesItsFullDeficit(testCase)
            safe=testCase.block.initialHypotheses;safe.target=[80;0;0;0;0;0;1.6;2.4;.95;0;0];
            unsafe=safe;unsafe.target(1)=8;
            result=solvePredictiveControl('outputFeedback',struct('operation',"validateInputSequence", ...
                'cfg',testCase.cfg,'hypotheses',[safe,unsafe],'input',zeros(2,1),'inputs',zeros(2,60)));
            testCase.assertTrue(result.accepted);
            testCase.verifyEqual(numel(result.trajectories),2);
            testCase.verifyGreaterThan(max(result.stageDeficits),testCase.cfg.outputFeedback.clearanceMeters);
            request=struct('operation',"validateInputSequence",'cfg',testCase.cfg, ...
                'hypotheses',unsafe,'input',zeros(2,1),'inputs',zeros(2,60));
            alone=solvePredictiveControl('outputFeedback',request);
            testCase.verifyEqual(result.stageDeficits,alone.stageDeficits,AbsTol=1e-10);
        end
        function parkedMembershipUsesClearanceWithoutClaimingRangeExit(testCase)
            item=testCase.block.initialHypotheses;item.ego(4:6)=0;
            item.target=[4.95;0;0;0;0;0;1.6;2.4;.95;0;0];
            request=struct('operation',"validateInputSequence",'cfg',testCase.cfg, ...
                'hypotheses',item,'input',zeros(2,1),'inputs',repmat([0;-.1],1,60));
            result=solvePredictiveControl('outputFeedback',request);
            testCase.verifyTrue(result.accepted); % 0.15 m of actual clearance
            testCase.verifyEqual(result.trajectories{1}.terminal.exitSteps,Inf);
            request.hypotheses.target(1)=4.85; % 0.05 m, below the terminal margin
            close=solvePredictiveControl('outputFeedback',request);
            testCase.verifyFalse(close.trajectories{1}.terminal.member);
            testCase.verifyEqual(result.trajectories{1}.validationSubsteps,testCase.cfg.outputFeedback.validationSubsteps);
            testCase.verifyEqual(result.trajectories{1}.denseEgo(4:6,:), ...
                zeros(3,1+60*testCase.cfg.outputFeedback.validationSubsteps),AbsTol=1e-14);
        end
        function refinementPreservesTheMovingPrefixAndHoldBoundaryStop(testCase,refinedHolds)
            item=testCase.block.initialHypotheses;item.ego(4)=.5;
            item.target=[5.07;0;0;0;0;0;1.6;2.4;.95;0;0];
            inputs=repmat([0;-.8],1,refinedHolds);
            result=solvePredictiveControl('outputFeedback',struct('operation',"validateInputSequence", ...
                'cfg',testCase.cfg,'hypotheses',item,'input',zeros(2,1),'inputs',inputs));
            expected=localRefinedSequence(item.ego,inputs,testCase.cfg);
            testCase.verifyFalse(result.accepted);
            testCase.verifyFalse(result.trajectories{1}.terminal.member);
            testCase.verifyEqual(result.trajectories{1}.validationSubsteps,testCase.cfg.outputFeedback.validationSubsteps);
            testCase.verifyEqual(result.trajectories{1}.denseEgo,expected,AbsTol=1e-10);
            testCase.verifyGreaterThan(expected(1,end),item.ego(1));
            testCase.verifyEqual(result.trajectories{1}.ego(4:6,end),zeros(3,1),AbsTol=1e-14);
        end
        function overlapBetweenSeparatedNodesSpendsClearanceSlack(testCase)
            item=testCase.block.initialHypotheses;item.ego(4:6)=[.1;0;0];
            % The target crosses the slowly moving ego between two control
            % boundaries, then leaves sensing range.
            item.target=[0;-6;pi/2;480;0;0;1.6;2.4;.95;0;0];
            request=struct('operation',"validateInputSequence",'cfg',testCase.cfg, ...
                'hypotheses',item,'input',zeros(2,1),'inputs',zeros(2,1));
            result=solvePredictiveControl('outputFeedback',request);
            testCase.assertTrue(result.accepted);
            testCase.verifyTrue(result.trajectories{1}.terminal.member);
            testCase.verifyGreaterThan(result.pcbfDeficit,testCase.cfg.outputFeedback.clearanceMeters);
            testCase.verifySize(result.trajectories{1}.collisionEgo,[6,2]);
            testCase.verifyEqual(result.trajectories{1}.collisionTimes,[0,testCase.cfg.controller.sampleTime]);
            testCase.verifyEqual(result.trajectories{1}.validationSubsteps,testCase.cfg.outputFeedback.validationSubsteps);
            request.operation="evaluateControlSequence";request.holds=1;
            value=solvePredictiveControl('outputFeedback',request);
            testCase.verifyGreaterThan(max(value.stage),testCase.cfg.outputFeedback.clearanceMeters);
            crossing=predictiveSafetyGeometry.predictTarget(item.target,.0125);
            shape=[testCase.cfg.vehicle.length/2;testCase.cfg.vehicle.width/2;testCase.cfg.vehicle.rectangleOffset];
            testCase.verifyLessThanOrEqual(predictiveSafetyGeometry.rectangle(item.ego(1:3),shape,crossing(1:3),crossing(8:11)),0);
        end
        function overlapAtAnInteriorNodeSpendsClearanceSlack(testCase)
            item=testCase.block.initialHypotheses;item.ego(4:6)=0;
            item.target=[0;-12;pi/2;240;0;0;1.6;2.4;.95;0;0];
            request=struct('operation',"validateInputSequence",'cfg',testCase.cfg, ...
                'hypotheses',item,'input',zeros(2,1),'inputs',zeros(2,2));
            result=solvePredictiveControl('outputFeedback',request);
            testCase.assertTrue(result.accepted);
            testCase.verifyTrue(result.trajectories{1}.terminal.member);
            testCase.verifyGreaterThan(result.pcbfDeficit,testCase.cfg.outputFeedback.clearanceMeters);
            % A single control knot spans both holds. Its interior control
            % boundary must remain a collision node in the condensed oracle.
            request.operation="evaluateControlSequence";request.holds=2;request.inputs=zeros(2,1);
            value=solvePredictiveControl('outputFeedback',request);
            testCase.verifyGreaterThan(min(value.stage),testCase.cfg.outputFeedback.clearanceMeters);
        end
        function sweptSafetyScopeIdentifiesThePropagatedHypotheses(testCase)
            info=testCase.prediction.metadata;
            testCase.verifyEqual(info.safetyScope,"finiteHypothesesSweptRectangleHulls");
            testCase.verifyEqual(info.wholeHoldReserveScope,"materialPointChordRemainder");
            testCase.verifyEqual(info.collisionNodeCount,info.horizonSteps+1);
            testCase.verifyEqual(info.collisionCheckPeriodSeconds,testCase.cfg.controller.sampleTime);
        end
        function aSeparationWitnessBoundsActualFootprintDistance(testCase,rectangleYaw)
            ego=[0;0;rectangleYaw];target=[7;.3;-.3];shape=[2.4;.95;.1;-.2];
            gap=predictiveSafetyGeometry.rectangleAxisGaps(ego,shape,target,shape);
            smooth=predictiveSafetyGeometry.rectangleAxisGaps(ego,shape,target,shape,1e-5);
            distance=predictiveSafetyGeometry.rectangleNumeric(ego,shape,target,shape);
            testCase.verifyGreaterThan(max(smooth),0);
            testCase.verifyLessThanOrEqual(smooth,gap+1e-12);
            testCase.verifyLessThanOrEqual(max(gap),distance+1e-10);
        end
        function contactCannotHaveAPositiveSeparationWitness(testCase)
            shape=[2.4;.95;0;0];
            gap=predictiveSafetyGeometry.rectangleAxisGaps([0;0;0],shape,[4.8;0;0],shape);
            testCase.verifyEqual(max(gap),0,AbsTol=1e-12);
        end
        function aCommonTranslationCancelsBeforeSeparation(testCase)
            shape=[2.4;.95;.1;-.2];a=[0;0;.2];b=[7;.3;-.3];shift=[1e4;-1e4;0];
            gap=predictiveSafetyGeometry.rectangleAxisGaps(a,shape,b,shape);
            shifted=predictiveSafetyGeometry.rectangleAxisGaps(a+shift,shape,b+shift,shape);
            testCase.verifyEqual(shifted,gap,AbsTol=1e-10);
        end
        function anAbsorbingStopPreservesLatentTargetParameters(testCase)
            block=localBlock(testCase.cfg,8);item=block.initialHypotheses;
            item.target=[30;0;.2;.01;-1;.04;1.6;2.4;.95;0;0];
            next=localAdvanceHold(item,[0;-.1],testCase.cfg);
            testCase.verifyEqual(next.target(4),0,AbsTol=1e-12);
            testCase.verifyEqual(next.target(5:6),item.target(5:6),AbsTol=0);
        end
    end
end

function prior=localHandoffPlan(cfg,target)
    block=localBlock(cfg,8);item=block.initialHypotheses;
    item.target=target;
    block.initialEgoState=item.ego;
    block.initialHypotheses=item;
    block.samples=solvePredictiveControl('outputFeedback',struct('operation',"sensor", ...
        'cfg',cfg,'hypothesis',item,'input',block.heldInput,'time',0));
    [~,~,~,prior]=collisionAvoidanceController(block,[],[],cfg,[]);
end

function [cfg,prior]=localRetainedPlan(cfg,speed)
    cfg.referenceSpeed=1.5;
    cfg.outputFeedback.maximumSolveSeconds=1e-12;
    cfg.outputFeedback.initializationSolveSeconds=2;
    block=localBlock(cfg,speed);
    [~,~,~,prior]=collisionAvoidanceController(block,[],[],cfg,[]);
end

function item=localAdvanceHold(item,input,cfg)
    count=round(cfg.controller.sampleTime/cfg.outputFeedback.sensorPeriod);
    for j=1:count
        item=solvePredictiveControl('outputFeedback',struct('operation',"advance",'cfg',cfg, ...
            'hypothesis',item,'input',input,'duration',cfg.outputFeedback.sensorPeriod,'endOfHold',j==count));
    end
end

function item=localAdvanceSequence(item,inputs,cfg)
    for j=1:size(inputs,2),item=localAdvanceHold(item,inputs(:,j),cfg);end
end

function dense=localRefinedSequence(x,inputs,cfg)
    substeps=cfg.outputFeedback.validationSubsteps;dense=zeros(6,1+substeps*size(inputs,2));dense(:,1)=x;
    for i=1:size(inputs,2)
        for j=1:substeps
            x=nonlinearBicycleModel.sensorFlow(x,inputs(:,i),cfg,cfg.controller.sampleTime/substeps,false);
            dense(:,1+(i-1)*substeps+j)=x;
        end
        x=nonlinearBicycleModel.sampleEndState(x,inputs(:,i),cfg);
    end
end

function block=localBlock(cfg,speed)
    item=struct('ego',[0;0;0;speed;0;0],'target',[], ...
        'parameters',ones(4,1),'sensorBias',zeros(7,1));
    input=zeros(2,1);
    y=solvePredictiveControl('outputFeedback',struct('operation',"sensor",'cfg',cfg, ...
        'hypothesis',item,'input',input,'time',0));
    block=struct('kind',"jointSensorBlock-v1",'time',0,'heldInput',input, ...
        'samples',y,'initialHypotheses',item);
end

function block=localNextBlock(state,cfg,memberIndex,radarAvailable)
    if nargin<3,memberIndex=1;end
    item=state.hypotheses(memberIndex);input=state.appliedInput;samples=struct([]);
    count=round(cfg.controller.sampleTime/cfg.outputFeedback.sensorPeriod);
    for j=1:count
        item=solvePredictiveControl('outputFeedback',struct('operation',"advance",'cfg',cfg, ...
            'hypothesis',item,'input',input,'duration',cfg.outputFeedback.sensorPeriod,'endOfHold',j==count));
        y=solvePredictiveControl('outputFeedback',struct('operation',"sensor",'cfg',cfg, ...
            'hypothesis',item,'input',input,'time',state.time+j*cfg.outputFeedback.sensorPeriod));
        if nargin>=4 && ~radarAvailable
            y.radarAvailable=false;y.relativePosition=[];
            if isfield(y,'relativeHeading'),y.relativeHeading=NaN;end
        end
        if isempty(samples),samples=y;else,samples(end+1)=y;end %#ok<AGROW>
    end
    block=struct('kind',"jointSensorBlock-v1",'time',state.time+cfg.controller.sampleTime, ...
        'heldInput',input,'samples',samples);
end

function prediction=localNextPrediction(prior,cfg)
    [~,~,prediction]=collisionAvoidanceController(localNextBlock(prior,cfg),[],[],cfg,prior);
end
