classdef tubePcbfTest < matlab.unittest.TestCase
    % Deterministic algebra and sensor-interface checks. No trajectory campaign.
    properties
        design
    end
    methods (TestClassSetup)
        function prepareFilter(testCase)
            root = fileparts(fileparts(mfilename('fullpath')));
            for folder = ["src/config","src/estimator","src/controller","scripts"]
                testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root,folder)));
            end
            originalPath = path;
            testCase.addTeardown(@path,originalPath);
            setupJointNlpSolver;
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
        function separatingNowDoesNotCertifyAgainstLaterSlowdown(testCase)
            [block,cfg] = fixture(testCase.design,0);
            block.samples.relativePosition = [25;0];
            % A lead vehicle 5 m/s faster currently may slow arbitrarily.
            testCase.verifyError(@() collisionAvoidanceController(block,[],[],cfg,[]), ...
                'ellipsoidPcbf:noCertificate');
            block.ellipsoidPrior.s = 0;
            testCase.verifyError(@() collisionAvoidanceController(block,[],[],cfg,[]), ...
                'ellipsoidPcbf:noCertificate');
            block.samples.relativePosition = [10;20];
            [~,~,info] = collisionAvoidanceController(block,[],[],cfg,[]);
            term = info.certificate.terminal;
            testCase.verifyGreaterThanOrEqual(term.gap,cfg.outputFeedback.clearanceMeters);
            angles = term.course(1)+[-1 1]*term.course(2);
            testCase.verifyGreaterThanOrEqual(min(term.faces*[cos(angles);sin(angles)]),0);
        end

        function straightCrossingCanOverlapBetweenSamples(testCase)
            root = fileparts(fileparts(mfilename('fullpath')));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root,'src','controller')));
            t = [0 .012 .0192 .030 .05];
            body = [2.4;.95;0;0];
            ego = [10*t;zeros(2,5)];
            other = [-3.05*ones(1,5);-3.53+15*t;pi/2*ones(1,5);zeros(4,5);repmat(body,1,5)];
            g = predictiveSafetyGeometry.rectangleClearanceNumeric(ego,other,body);
            testCase.verifyEqual(g,[.18 0 -.108 0 .20],'AbsTol',1e-12);
        end

        function commonNormalRejectsPositiveSeparationForInteriorOverlap(testCase)
            ego = [0 .5;0 0;0 0];
            target = [-3.05 -3.05;-3.53 -2.78;pi/2 pi/2];
            shapes = repmat([2.4;.95;0;0],1,2);
            [normal,gap] = predictiveSafetyGeometry.commonNormal(ego,target,shapes);
            testCase.verifyEqual(normal,[-15;-10]/hypot(15,10),'AbsTol',1e-12);
            testCase.verifyEqual(gap,-2.7/hypot(15,10),'AbsTol',1e-12);
        end

        function lostFeedbackCannotBeSilentlyReplacedByNominalInputs(testCase)
            [block,cfg] = fixture(testCase.design,4);
            [u,~,~,state] = collisionAvoidanceController(block,[],[],cfg,[]);
            block = following(block,u);
            block.samples.radarAvailable = false;
            testCase.verifyError(@() collisionAvoidanceController(block,[],[],cfg,state), ...
                'ellipsoidPcbf:frame');
        end

        function forecastCoversBiasedFixesDuringEgoTurns(testCase)
            % Analytic relative motion, with one fix per full control hold.
            % The ego turns at 10 m/s. The target travels straight at 15 m/s.
            cfg = testCase.design;
            h = cfg.sampleTime;
            initial = 10+20i; % m
            for direction = [-1 1]
                rate = .3*direction; % rad/s
                bias = 1i*direction*cfg.radarError;
                state = onlineNrmmTrackingRuntime("ellipsoidInitialize",0, ...
                    [initial+bias;5;0],[cfg.radarError;.001;.001], ...
                    [-cfg.positionError;10;1],[cfg.positionError;.001;.001],cfg);
                storage = state.tau;
                frame.durations = h;
                frame.yawRate = rate+direction*cfg.yawRateError;
                frame.acceleration = [cfg.accelerationError;10*rate];
                for j = 1:20
                    t = j*h;
                    body = exp(-1i*rate*t);
                    ego = 10*expm1(1i*rate*t)/(1i*rate);
                    rho = body*(initial+15*t-ego);
                    frame.time = t;
                    frame.position = [real(ego)-cfg.positionError;imag(ego)];
                    frame.relativePosition = [real(rho);imag(rho+bias)];
                    % Integrate the 3 m/s^2 acceleration bound from t=0.
                    storage = nrmmContinuousObserver.forecastStorage(cfg,storage, ...
                        abs(initial)+5*t+1.5*t^2,5+3*t,3);
                    state = onlineNrmmTrackingRuntime("ellipsoidStep",state,frame);
                    delta = [rho;15*body-10;0]-state.x;
                    actual = real(delta'*cfg.flow.radar.w*delta);
                    testCase.verifyLessThanOrEqual(actual,storage+1e-10);
                    testCase.verifyLessThanOrEqual(actual,state.tau+1e-10);
                end
            end
        end

        function terminalClearanceIsHardAndHasNoReserveCost(testCase)
            [block,cfg] = fixture(testCase.design,2);
            [~,~,info] = collisionAvoidanceController(block,[],[],cfg,[]);
            term = info.certificate.terminal;
            d = cfg.outputFeedback.clearanceMeters;
            testCase.verifyEqual(info.pcbfValue,0);
            testCase.verifyEqual(term.kind,"ray");
            testCase.verifyEqual(term.anchor,2);
            testCase.verifyGreaterThan(term.gamma,0);
            testCase.verifyEqual(term.gap,d+min(term.slack));
            block.ellipsoidPrior.contract.terminalDomain(1,:) = [-.2 .2];
            testCase.verifyError(@() collisionAvoidanceController(block,[],[],cfg,[]), ...
                'ellipsoidPcbf:noCertificate');
        end

        function lastHoldUsesItsRightEndpointAndIndependentHandoff(testCase)
            [block,cfg] = fixture(testCase.design,1);
            [~,~,info] = collisionAvoidanceController(block,[],[],cfg,[]);
            plan = info.certificate;
            testCase.verifySize(plan.tube.deficit,[2 3]);
            testCase.verifyEqual(plan.tube.deficit(1,2:3),[0 0]);
            testCase.verifyEqual(info.pcbfValue,0);
            testCase.verifyTrue(plan.terminal.valid);
            step = plan.tube.steps;
            testCase.verifyGreaterThan(norm(plan.tube.deficit(2,2:3)),0);
            testCase.verifyEqual(step.interpolation,sum(step.accelerationTerms)* ...
                cfg.controller.sampleTime^2/8,'AbsTol',1e-14);
            testCase.verifyGreaterThan(step.interpolation,0);
            testCase.verifyFalse(isfield(plan.tube,'blend'));
        end

        function projectedGapsCoverMeasuredBicycleFallback(testCase)
            % Independent RK4 plant with synchronized GNSS, gyro, IMU and radar.
            bounds = testCase.design.designInputs;
            bounds.accelerationError = .015; % m/s^2
            bounds.yawRateError = .0005; % rad/s
            design = nrmmContinuousDesign(bounds);
            [block,cfg] = fixture(design,8);
            cfg.outputFeedback.initializationSolveSeconds = 60;
            block.proposedInput = [.003;-.025]; % steering (rad), braking ratio
            block.samples.relativePosition = [10;20];
            [u,~,info,state] = collisionAvoidanceController(block,[],[],cfg,[]);
            testCase.verifyEqual(u,block.proposedInput,'AbsTol',2e-5);
            p = info.certificate;
            gap = min(reshape(cfg.outputFeedback.clearanceMeters-p.tube.deficit*[1;p.originalInputs(:)],2,8));
            shape = [cfg.vehicle.length/2;cfg.vehicle.width/2;cfg.vehicle.rectangleOffset(:)];
            obstacle = [cfg.target.defaultLength/2;cfg.target.defaultWidth/2;0;0];
            x = [0;0;0;10;0;0];
            block = rmfield(block,'ellipsoidPrior');
            h = cfg.controller.sampleTime;
            count = 32;
            peakCorrection = zeros(2,1);
            for j = 1:8
                target = [10+15*h*(j-1);20;0];
                actual = predictiveSafetyGeometry.rectangleNumeric(x(1:3),shape,target,obstacle);
                testCase.verifyLessThanOrEqual(gap(j),actual+1e-10);
                step = p.tube.steps(j);
                correction = abs(u-p.originalInputs(:,j));
                peakCorrection = max(peakCorrection,correction);
                testCase.verifyLessThanOrEqual(correction,step.margin+1e-13);
                if j>1
                    change = (u-block.heldInput)-(p.originalInputs(:,j)-p.originalInputs(:,j-1));
                    testCase.verifyLessThanOrEqual(abs(change),step.slewMargin+1e-12);
                end
                testCase.verifyEqual(info.remainingSteps,9-j);
                testCase.verifyLessThanOrEqual(abs(state.storedPlan.readout-x),step.readout+1e-9);
                % True radar storage in the live rotating body axes.
                body = exp(-1i*x(3));
                rho = body*complex(target(1)-x(1),target(2)-x(2));
                truth = [rho;15*body-complex(x(4),x(5));0];
                error = truth-state.observer.x;
                storage = real(error'*design.flow.radar.w*error);
                testCase.verifyLessThanOrEqual(storage,step.estimation+1e-9);
                testCase.verifyLessThanOrEqual(norm(chol(step.metric)*(state.storedPlan.readout ...
                    -p.nominal(:,j))),step.tracking+1e-9);
                block.heldInput = u;
                block.time = p.times(j+1);
                dx = nonlinearBicycleModel.derivative(x,u,cfg);
                acc = dx(4:5)+x(6)*[-x(5);x(4)];
                maxChange = zeros(2,1);
                for k = 1:count
                    old = [x(6);acc];
                    x = nonlinearBicycleModel.sample(x,u,cfg,[],h/count);
                    dx = nonlinearBicycleModel.derivative(x,u,cfg);
                    acc = dx(4:5)+x(6)*[-x(5);x(4)];
                    maxChange = max(maxChange,[abs(x(6)-old(1));norm(acc-old(2:3))]);
                    y = block.samples(1);
                    y.time = block.time-(count-k)*(h/count);
                    delta = [10+15*(y.time-p.times(1));20]-x(1:2);
                    y.position = [.5;0]+x(1:2);
                    y.relativePosition = [cos(x(3)) sin(x(3));-sin(x(3)) cos(x(3))]*delta;
                    y.yawRate = x(6);
                    y.acceleration = acc;
                    actual = predictiveSafetyGeometry.rectangleNumeric(x(1:3),shape, ...
                        [10+15*(y.time-p.times(1));20;0],obstacle);
                    testCase.verifyLessThanOrEqual(gap(j),actual+1e-10);
                    block.samples(k) = y;
                end
                testCase.verifyLessThanOrEqual(maxChange,[bounds.yawRateError;bounds.accelerationError]);
                [u,~,info,state] = collisionAvoidanceController(block,[],[],cfg,state);
            end
            testCase.verifyGreaterThan(peakCorrection,[1e-6;1e-6]);
            testCase.verifyEqual(info.source,"terminalNeutral");
            testCase.verifyEqual(u,[0;0]);
        end

        function concessionCannotAdmitPossibleContact(testCase)
            [block,cfg] = crossingFixture(testCase.design,3.25);
            cfg.outputFeedback.clearanceMeters = .01;
            cfg.outputFeedback.clearanceReserveMeters = .09;
            testCase.verifyError(@()collisionAvoidanceController(block,[],[],cfg,[]), ...
                'ellipsoidPcbf:noCertificate');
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
                'tubePcbf:contract');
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
        'normal',[0;1],'terminalDomain',[-.017 .017;9.7 10.3;-.045 .045;-.021 .021]);
    c.terminalDomain(1,:) = [-1 1]*(.002+.00075*steps);
    prior = struct('contract',c,'s',5,'a',0,'b',10,'q',1, ...
        'rs',.001,'ra',.001,'rb',.001,'rq',.001);
    sample = struct('time',.05,'position',[.5;0],'relativePosition',[0;25], ...
        'acceleration',[0;0],'yawRate',0,'radarAvailable',true);
    block = struct('kind',"jointSensorBlock-v1",'time',sample.time, ...
        'heldInput',[0;0],'samples',sample,'ellipsoidPrior',prior);
end

function [block,cfg] = crossingFixture(observer,distanceMeters)
    [block,cfg] = fixture(observer,12);
    block.ellipsoidPrior.contract.normal = [-1;0];
    block.ellipsoidPrior.s = -10+15i;
    block.samples.relativePosition = [-distanceMeters;0];
end

function block = following(block,input)
    block = rmfield(block,'ellipsoidPrior');
    block.time = .1;
    block.heldInput = input;
    block.samples.time = block.time;
    block.samples.position = [1;0];
    block.samples.relativePosition = [.25;25];
    block.samples.yawRate = .00005;
end
