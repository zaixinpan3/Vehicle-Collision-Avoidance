classdef storedPlanBarrierTest < matlab.unittest.TestCase
    methods (TestClassSetup)
        function loadController(test)
            root=fileparts(fileparts(mfilename('fullpath')));
            for folder=["src/config","src/controller","src/estimator","scripts"]
                test.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root,folder)));
            end
            setupJointNlpSolver;
        end
    end

    methods (Test)
        function aPositiveGapOutranksASmallerAreaInEitherOrder(test)
            % Two triangular bounds with respective durations of 1 and 2 s.
            compare=@predictiveSafetyGeometry.compareDeficit;
            test.verifyGreaterThan(compare(1.10,.55,.80,.80,1),0);
            test.verifyLessThan(compare(.80,.80,1.10,.55,1),0);
            test.verifyGreaterThan(compare(1,.01,.99,.90,1),0);
        end

        function areaBreaksClassTiesBeforeCruiseCost(test)
            compare=@predictiveSafetyGeometry.compareDeficit;
            test.verifyLessThan(compare(.95,.2,.4,.3,1),0);
            test.verifyLessThan(compare(1.2,.2,1,.3,1),0);
            test.verifyEqual(compare(.95,.2,.4,.2,1),0);
        end

        function aSeparatingReplayCanExceedBothLegacyAreaLimits(test)
            cfg=localConfig();cfg.vehicle.width=2;
            item=localPlant([3;2.04;0;0;0;0;1.6;2.4;1;0;0]);
            req=struct('operation',"validateInputSequence",'cfg',cfg, ...
                'hypotheses',item,'input',zeros(2,1),'inputs',zeros(2,60));
            straight=solvePredictiveControl("outputFeedback",req);
            req.inputs(1,1:2)=.06;req.inputs(1,3:8)=-.07;
            suffix=solvePredictiveControl("outputFeedback",req);
            test.assertTrue(straight.accepted && suffix.accepted);
            margin=cfg.outputFeedback.clearanceMeters;
            test.assertGreaterThanOrEqual(suffix.peakDeficitMeters,margin);
            test.assertLessThan(straight.peakDeficitMeters,margin);
            test.verifyGreaterThan(straight.commonMeterSeconds,suffix.commonMeterSeconds);
            test.verifyGreaterThan(straight.pairedMeterSeconds,suffix.pairedMeterSeconds);
            test.verifyLessThan(predictiveSafetyGeometry.compareDeficit(straight.peakDeficitMeters, ...
                straight.commonMeterSeconds,suffix.peakDeficitMeters,suffix.commonMeterSeconds,margin),0);
            test.verifyLessThan(straight.pcbfValue,suffix.pcbfValue);
            req.inputs(:)=0;
            req.budget=struct('labelIds',1,'spentMeterSeconds',0, ...
                'commonCapMeterSeconds',suffix.commonMeterSeconds,'pairedCapMeterSeconds',suffix.pairedMeterSeconds);
            legacy=solvePredictiveControl("outputFeedback",req);
            test.verifyFalse(legacy.accepted);
        end

        function anExpiredSearchExecutesThroughTheOriginalHandoff(test)
            cfg=localConfig();cfg.outputFeedback.maximumSolveSeconds=1e-12;
            truth=localPlant([3;6;0;0;0;0;1.6;2.4;1;0;0]);
            block=localInitialBlock(truth,cfg);block.initialHypotheses=truth;
            [~,~,p,state]=collisionAvoidanceController(block,[],[],cfg,[]);
            first=state;offset=p.metadata.separationOffsetMeterSeconds;
            for k=1:first.horizonSteps+1
                [truth,state,m]=localUpdate(truth,state,cfg);
                test.assertTrue(m.originalSuffixUsed);
                test.verifyEqual(m.certificateAttempts,0);
                test.verifyFalse(m.nonlinearValidationPerformed);
                test.verifyEqual(m.separationOffsetMeterSeconds,offset);
                test.verifyLessThanOrEqual(m.barrierResidualMeterSeconds,1e-12);
                test.verifyEqual(state.storedPlan.handoffTime,first.storedPlan.handoffTime);
                if k<first.horizonSteps
                    test.verifyEqual(state.fineControls,first.fineControls(:,k+1:end));
                else
                    test.verifyEqual(state.appliedInput,first.terminal.input);
                    test.verifyEqual(m.pcbfValue,0);
                end
            end
        end

        function admissionKeepsSeparationAgainstACheaperReplay(test)
            cfg=localConfig();
            cfg.vehicle.width=2;
            cfg.outputFeedback.nlpMaximumIterations=4;
            truth=localPlant([-1;2.02;0;0;0;0;1.6;2.4;1;0;0]);
            block=localInitialBlock(truth,cfg);
            block.initialHypotheses=truth;
            [~,~,prediction,state]=collisionAvoidanceController(block,[],[],cfg,[]);
            m=prediction.metadata;
            test.verifyFalse(m.positiveGapRequired);
            test.verifyGreaterThan(m.remainingDeficitMeterSeconds,m.minimumCandidateAreaMeterSeconds);
            test.verifyLessThan(m.peakDeficitMeters,cfg.outputFeedback.clearanceMeters);
            test.verifyTrue(state.terminal.member);
        end

        function aBrakingStopRetainsTheSuffixAfterTheSearchDeadline(test)
            cfg=localConfig();
            cfg.outputFeedback.maximumSolveSeconds=1e-12;
            cfg.outputFeedback.noiseBounds=[0;0;0;.001];
            cfg.target.observerDomain=struct('speedMinimum',0,'speedMaximum',2, ...
                'scalarAccelerationMaximum',4.5,'sideslipMaximum',.001, ...
                'yawRateMaximum',.002,'accelerationNormBound',4.51);
            % A 0.55 m/s target brakes at 4 m/s^2 and stops at 0.1375 s.
            % Only the sensors see the target. The raw radar disk has radius 1 mm.
            truth=localPlant([-2.8;1.96;0;.55;-4;0;1.6;2.4;.95;0;0]);
            block=localInitialBlock(truth,cfg);
            [~,~,~,prior]=collisionAvoidanceController(block,[],[],cfg,[]);
            [truth,admitted]=localUpdate(truth,prior,cfg);
            [truth,before,m1]=localUpdate(truth,admitted,cfg);
            [truth,atStop,m2]=localUpdate(truth,before,cfg);
            [truth,after,m3]=localUpdate(truth,atStop,cfg);
            test.verifyEqual(truth.target(4),0);
            test.verifyFalse(before.hypotheses.targetObserver.restCompatible);
            test.verifyTrue(atStop.hypotheses.targetObserver.restCompatible);
            test.verifyGreaterThan(atStop.hypotheses.targetObserver.speedUpper,0);
            test.verifyEqual(after.hypotheses.targetObserver.speedUpper,0,AbsTol=1e-10);
            tracks=[before.hypotheses.targetObserver,atStop.hypotheses.targetObserver,after.hypotheses.targetObserver];
            test.verifyGreaterThan(min(arrayfun(@(t)diff(t.positionBounds(1,:)),tracks)),0);
            steps=[m1,m2,m3];
            test.verifyTrue(all([steps.budgetStopped] & [steps.retainedFinePlanUsed]));
            test.verifyTrue(all([steps.originalSuffixUsed]));
            test.verifyEqual([steps.certificateAttempts],[0,0,0]);
            test.verifyLessThanOrEqual(max([steps.barrierResidualMeterSeconds]),1e-12);
            test.verifyTrue(all([steps.positiveGapRequired] & [steps.deficitDescentMet]));
            test.verifyLessThan(max([steps.peakDeficitMeters]),cfg.outputFeedback.clearanceMeters);
            test.verifyEqual(atStop.fineControls(:,1:before.horizonSteps-1),before.fineControls(:,2:end));
            test.verifyEqual(after.fineControls(:,1:atStop.horizonSteps-1),atStop.fineControls(:,2:end));
            test.verifyLessThanOrEqual(m2.remainingDeficitMeterSeconds, ...
                cfg.controller.sampleTime*sum(before.stageDeficits(2:end))+1e-12);
            test.verifyTrue(before.terminal.member && atStop.terminal.member && after.terminal.member);
            test.verifyEqual(after.terminal.input,zeros(2,1));
        end
    end
end

function cfg=localConfig()
    cfg=collisionAvoidanceControllerConfig(struct('referenceSpeed',8, ...
        'outputFeedback',struct('nlpJit',false,'initializationSolveSeconds',6)));
end

function truth=localPlant(target)
    truth=struct('ego',[0;0;0;8;0;0],'target',target, ...
        'parameters',ones(4,1),'sensorBias',zeros(7,1));
end

function block=localInitialBlock(truth,cfg)
    input=zeros(2,1);
    block=struct('kind',"jointSensorBlock-v1",'time',0,'heldInput',input, ...
        'initialEgoState',truth.ego,'samples',localReading(truth,cfg,input,0));
end

function sample=localReading(truth,cfg,input,time)
    sample=solvePredictiveControl("outputFeedback",struct('operation',"sensor", ...
        'cfg',cfg,'hypothesis',truth,'input',input,'time',time));
    sample.relativeHeading=truth.target(3)-truth.ego(3);
end

function [truth,state,metadata]=localUpdate(truth,prior,cfg)
    dt=cfg.outputFeedback.sensorPeriod;
    count=round(cfg.controller.sampleTime/dt);
    input=prior.appliedInput;
    for j=1:count
        truth=solvePredictiveControl("outputFeedback",struct('operation',"advance", ...
            'cfg',cfg,'hypothesis',truth,'input',input,'duration',dt,'endOfHold',j==count));
        samples(j)=localReading(truth,cfg,input,prior.time+j*dt); %#ok<AGROW>
    end
    block=struct('kind',"jointSensorBlock-v1",'time',prior.time+cfg.controller.sampleTime, ...
        'heldInput',input,'samples',samples);
    [~,~,prediction,state]=collisionAvoidanceController(block,[],[],cfg,prior);
    metadata=prediction.metadata;
end
