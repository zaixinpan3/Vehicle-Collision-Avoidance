classdef tubePcbfTest < matlab.unittest.TestCase
    % Deterministic algebra and sensor-interface checks. No trajectory campaign.
    properties
        design
    end
    methods (TestClassSetup)
        function prepareFilter(testCase)
            root = fileparts(fileparts(mfilename('fullpath')));
            for folder = ["src/config","src/estimator","src/controller"]
                testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root,folder)));
            end
            b = nrmmEllipsoidConfig();
            b.positionError = 1e-4;
            b.radarError = 1e-4;
            b.accelerationError = 1e-4;
            b.yawRateError = 1e-4;
            b.imuAccelerationMax = 5;
            b.curvatureMax = 0;
            b.targetAccelerationMax = 0;
            testCase.design = nrmmContinuousDesign(b);
        end
    end
    methods (Test)
        function commonColumnsCancelBeforeTakingSupport(testCase)
            previous = [3 4 0;1 2 0];
            current = [3 4 1;2 2 -1];
            margin = predictiveSafetyGeometry.tubeSupport(current-previous,[2 1]);
            testCase.verifyEqual(margin,[1;2]);
            testCase.verifyEqual(predictiveSafetyGeometry.tubeSupport(current,[2 1]), ...
                [6;1+sqrt(8)],'AbsTol',1e-13);
        end

        function radarShapePreservesCrossTerms(testCase)
            shape = [2 -.2 .01;-.2 .4 -.04;.01 -.04 .1];
            factor = kron(chol(shape,'lower'),eye(2));
            l = [1 -.3 .06];
            row = kron(l,[.6 .8]);
            testCase.verifyEqual(predictiveSafetyGeometry.tubeSupport(row*factor,6), ...
                sqrt(l*shape*l.'),'AbsTol',1e-13);
        end

        function condensedTrialScoresTrueEndpointsAndUsesOneSlackPerHold(testCase)
            [block,cfg] = fixture(testCase.design,4);
            cfg.outputFeedback.initializationSolveSeconds = 60;
            cfg.outputFeedback.clearanceMeters = 20.4;
            [~,prefix,info,state] = collisionAvoidanceController(block,[],[],cfg,[]);
            p = state.storedPlan;
            xi = reshape(max(0,p.tube.deficit*[1;p.originalInputs(:)]),2,[]).';
            testCase.verifyEqual(info.solver,"casadiIpoptTubePcbf");
            testCase.verifyEqual(numel(split(info.status," / ")),3);
            testCase.verifyFalse(contains(info.status,"solver error"));
            testCase.verifySize(prefix,[2 1]);
            testCase.verifySize(p.tube.deficit,[8 9]);
            testCase.verifyEqual(p.density,xi,'AbsTol',1e-12);
            testCase.verifyGreaterThan(info.area,0);
            testCase.verifyEqual(info.area,sum(xi,'all')*.025,'AbsTol',1e-12);
            testCase.verifyLessThanOrEqual(info.peak,p.peakCap);
            testCase.verifyEqual(p.peakCap,20.4-.75*(20.4-p.peakWitness),'AbsTol',1e-12);
            testCase.verifyLessThanOrEqual(p.tube.hard*p.originalInputs(:),p.tube.limit);
            testCase.verifyTrue(p.terminal.valid);
            step = p.tube.steps;
            testCase.verifyLessThan(sum(step(3).slew),sum(step(3).inputMargin+step(2).inputMargin));
        end

        function twentyHoldsUseFortyOneThenSixtyVariables(testCase)
            [block,cfg] = fixture(testCase.design,20);
            cfg.outputFeedback.initializationSolveSeconds = 60;
            [~,~,info,state] = collisionAvoidanceController(block,[],[],cfg,[]);
            testCase.verifyEqual(state.storedPlan.programSizes,[41 60 60]);
            testCase.verifySize(state.storedPlan.tube.deficit,[40 41]);
            testCase.verifyEqual(numel(split(info.status," / ")),3);
            testCase.verifyFalse(contains(info.status,"solver error"));
            testCase.verifyTrue(state.storedPlan.terminal.valid);
        end

        function deadlineRetainsTheMeasuredCorrectionAndFrame(testCase)
            [block,cfg] = fixture(testCase.design,3);
            [u,~,~,first] = collisionAvoidanceController(block,[],[],cfg,[]);
            plan = first.storedPlan;
            block = following(block,u);
            [u,~,info,second] = collisionAvoidanceController(block,[],[],cfg,first);
            measured = exp(1i*.05*block.samples.yawRate)*second.observer.x;
            y = reshape([real(measured).';imag(measured).'],[],1);
            correction = plan.gains(:,:,2)*(y-plan.nominal(1:6,2));
            testCase.verifyEqual(info.source,"suffix");
            testCase.verifyGreaterThan(norm(correction),1e-12);
            testCase.verifyEqual(u,plan.originalInputs(:,2)+correction,'AbsTol',1e-13);
            testCase.verifyEqual(second.storedPlan.density,plan.density(2:end,:));
            testCase.verifyEqual(second.storedPlan.tube,plan.tube);
            testCase.verifyEqual(second.storedPlan.first,2);
            testCase.verifyEqual(second.storedPlan.gyroAngle,2.5e-6,'AbsTol',1e-14);
            testCase.verifyLessThanOrEqual(second.pcbfValue,first.pcbfValue);
        end

        function transferNeedsNoExtraFixAndRetainsTheNeutralLaw(testCase)
            [block,cfg] = fixture(testCase.design,1);
            [u,~,~,first] = collisionAvoidanceController(block,[],[],cfg,[]);
            block = struct('kind',block.kind,'time',.10,'heldInput',u);
            [u,~,info,second] = collisionAvoidanceController(block,[],[],cfg,first);
            testCase.verifyEqual(info.source,"terminalNeutral");
            testCase.verifyEqual(u,first.storedPlan.terminal.input);
            block.time = .15;
            block.heldInput = u;
            [again,~,~,third] = collisionAvoidanceController(block,[],[],cfg,second);
            testCase.verifyEqual(again,u);
            testCase.verifyEqual(third.pcbfValue,0);
            testCase.verifyEmpty(third.storedPlan.density);
        end

        function immediateTransferChecksCurrentCover(testCase)
            [block,cfg] = fixture(testCase.design,0);
            [u,~,info,state] = collisionAvoidanceController(block,[],[],cfg,[]);
            testCase.verifyEqual(info.source,"terminal");
            testCase.verifyEqual(u,zeros(2,1));
            testCase.verifyEmpty(state.storedPlan.density);
            testCase.verifyTrue(state.storedPlan.terminal.valid);
        end

        function terminalSlewIsHardEvenForImmediateTransfer(testCase)
            [block,cfg] = fixture(testCase.design,0);
            cfg.outputFeedback.steeringRateMaximum = .1;
            block.heldInput = [.1;0];
            testCase.verifyError(@() collisionAvoidanceController(block,[],[],cfg,[]), ...
                'ellipsoidPcbf:noCertificate');
        end

        function largeGapCannotCompensateForMissedTerminalBox(testCase)
            [block,cfg] = fixture(testCase.design,2);
            block.ellipsoidPrior.contract.terminalDomain(2,:) = [4 5];
            testCase.verifyError(@() collisionAvoidanceController(block,[],[],cfg,[]), ...
                'ellipsoidPcbf:noCertificate');
        end

        function freshGainCannotActOnAnUnmodeledReadout(testCase)
            [block,cfg] = fixture(testCase.design,2);
            block.ellipsoidPrior.contract.tube.gains = ones(2,6,2);
            testCase.verifyError(@() collisionAvoidanceController(block,[],[],cfg,[]), ...
                'tubePcbf:gain');
        end
    end
end

function [block,cfg] = fixture(observer,steps)
    cfg = collisionAvoidanceControllerConfig();
    cfg.outputFeedback.initializationSolveSeconds = eps;
    cfg.outputFeedback.maximumSolveSeconds = eps;
    cfg.outputFeedback.noiseBounds = 1e-4*ones(4,1);
    cfg.referenceSpeed = 10;
    c = struct('observer',observer,'steps',steps,'parameterRadius',zeros(4,1), ...
        'normal',[1;0],'terminalDomain',[-.2 .2;8 12;-1 1;-1 1], ...
        'egoSupport',2.65,'egoSlope',11);
    prior = struct('contract',c,'s',5,'a',0,'b',10,'q',1, ...
        'rs',.001,'ra',.001,'rb',.001,'rq',.001);
    sample = struct('time',.05,'position',[.5;0],'relativePosition',[25;0], ...
        'acceleration',[0;0],'yawRate',0,'radarAvailable',true);
    block = struct('kind',"jointSensorBlock-v1",'time',sample.time, ...
        'heldInput',[0;0],'samples',sample,'ellipsoidPrior',prior);
end

function block = following(block,input)
    block = rmfield(block,'ellipsoidPrior');
    block.time = .1;
    block.heldInput = input;
    block.samples.time = block.time;
    block.samples.position = [1;0];
    block.samples.relativePosition = [25.25;0];
    block.samples.yawRate = .00005;
end
