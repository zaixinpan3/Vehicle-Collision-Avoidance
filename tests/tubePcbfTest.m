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
        function preparationNeedsNoEgoVelocityOrHeadingPrior(testCase)
            [block,cfg] = fixture(testCase.design,0);
            frame = block.samples;
            frame.startPosition = frame.position;
            frame.startTime = -.95;
            frame.durations = 1;
            frame.acceleration = [2;0];
            block.samples.acceleration = frame.acceleration;
            prior = rmfield(block.ellipsoidPrior,{'b','q','rb','rq'});
            prior.preparation = frame;
            prior.s = 15;
            prior.contract.terminalDomain(2,:) = [.95 1.05];
            block.ellipsoidPrior = prior;
            [~,~,~,state] = collisionAvoidanceController(block,[],[],cfg,[]);
            testCase.verifyEqual(state.observer.headingRadius,2);
            testCase.verifyEqual(state.observer.zE(2),0);
            testCase.verifyEqual(state.observer.u(2),1,'AbsTol',1e-12);
            block.samples.position(1) = 5;
            testCase.verifyError(@() collisionAvoidanceController(block,[],[],cfg,[]),'ellipsoidPcbf:prior');
        end

        function warmupDiscardsTheDirectionalAdmission(testCase)
            [block,cfg] = fixture(testCase.design,0);
            prep = prepareCollisionAvoidanceController(block,[],cfg);
            testCase.verifyEqual(prep.solver,"casadiIpoptTubePcbf");
            testCase.verifyEqual(prep.discardedCommandCount,1);
        end

        function sharedYawCancelsTheLateralPositionColumn(testCase)
            shape = [2;1;0;0];
            [padding,slope] = predictiveSafetyGeometry.nodePadding(-.17,.1,[.1 .3], ...
                shape,[0 1],.2,1,[]);
            extra = padding+.2*slope-(2*sin(.2)+cos(.2));
            testCase.verifyEqual(slope,1.7,'AbsTol',1e-12);
            testCase.verifyEqual(extra,.001347,'AbsTol',1e-6);
            % Negative slope and multiple revolutions require the last maximizer.
            b = predictiveSafetyGeometry.cornerIntercept(shape,[0 1],[.1 .3]+4*pi,1.7);
            testCase.verifyEqual(max(b)+1.7*4*pi,max( ...
                predictiveSafetyGeometry.cornerIntercept(shape,[0 1],[.1 .3],1.7)),'AbsTol',1e-12);
            wide = predictiveSafetyGeometry.cornerIntercept(shape,[0 1],[0 6*pi],-1);
            theta = linspace(0,6*pi,5001).';
            testCase.verifyGreaterThanOrEqual(max(wide)+1e-12, ...
                max(2*abs(sin(theta))+abs(cos(theta))+theta));
        end

        function neutralConeCoversTireAndDragUncertainty(testCase)
            [block,cfg] = fixture(testCase.design,0);
            domain = block.ellipsoidPrior.contract.terminalDomain;
            roll = terminalSafeSet.rollingBounds(domain,.1*ones(4,1),cfg);
            speed = linspace(1e-6,roll.speed,501);
            rates = nonlinearBicycleModel.roadLoad(speed,cfg)./(cfg.vehicle.m*speed);
            testCase.verifyGreaterThanOrEqual(min(rates),roll.dragRates(1));
            testCase.verifyLessThanOrEqual(max(rates),roll.dragRates(2));
            testCase.verifyGreaterThan(roll.decay,roll.dragRates(2));
            testCase.verifyEmpty(terminalSafeSet.rollingBounds(domain,.99*ones(4,1),cfg));
            domain(2,1) = 0;
            testCase.verifyEmpty(terminalSafeSet.rollingBounds(domain,zeros(4,1),cfg));
        end

        function energyIntegralCoversNeutralCoastingDistance(testCase)
            [block,cfg] = fixture(testCase.design,0);
            domain = block.ellipsoidPrior.contract.terminalDomain;
            roll = terminalSafeSet.rollingBounds(domain,zeros(4,1),cfg);
            % For zero lateral motion integrate dx/dvx = -m*vx/Fd(vx).
            speed = linspace(1e-9,domain(2,2),10001);
            distance = cumtrapz(speed,cfg.vehicle.m*speed./nonlinearBicycleModel.roadLoad(speed,cfg));
            testCase.verifyGreaterThanOrEqual(min(roll.travelSeconds*speed-distance),0);
            testCase.verifyLessThan(roll.travelSeconds,hypot(1,roll.cone)/roll.dragRates(1));
        end

        function neutralFlowPreservesDirectionalReserves(testCase)
            [block,cfg] = fixture(testCase.design,0);
            domain = block.ellipsoidPrior.contract.terminalDomain;
            [roll,travel] = terminalSafeSet.rollingBounds(domain,zeros(4,1),cfg);
            % Sample the derivative of the invariant set inside each
            % energy bin with sideslip and yaw rate of either sign.
            speed = (travel(1,1:end-1)+travel(1,2:end))/2;
            slope = diff(travel(2,:))./diff(travel(1,:));
            [energy,phase] = meshgrid(speed,(1:2:15)*pi/8);
            dc = sqrt(cfg.vehicle.Iz/cfg.vehicle.m);
            y = min(roll.lateral,energy*roll.cone/hypot(1,roll.cone));
            states = [zeros(3,numel(y));sqrt(energy(:).^2-y(:).^2).'; ...
                (y(:).*cos(phase(:))).';(y(:).*sin(phase(:))).'/dc];
            flow = cell2mat(arrayfun(@(i) nonlinearBicycleModel.fialaDerivative( ...
                states(:,i),[0;0],cfg),1:numel(y),'UniformOutput',false));
            lateral = states(5,:).*flow(5,:)+dc^2*states(6,:).*flow(6,:);
            rate = reshape((states(4,:).*flow(4,:)+lateral)./energy(:).',size(energy));
            testCase.verifyLessThanOrEqual(max(rate.*slope+energy,[],'all'),1e-10);
            testCase.verifyLessThanOrEqual(max(lateral+roll.decay*y(:).'.^2),1e-10);
        end

        function coneFlankAndFiniteEndRecoverClosestApproach(testCase)
            % For one direction the travel segment has a flank tangent
            % at (3,0), while a point beyond the cap sees the endpoint.
            p = [3+4i;12+5i;-4;0];
            alpha = terminalSafeSet.coneNormals(p,[0 0],5);
            margin = max(real(p*exp(-1i*alpha))-5*max(0,cos(alpha)),[],2);
            testCase.verifyEqual(margin,[4;hypot(7,5);4;0],'AbsTol',1e-10);
        end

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

        function neutralFieldUsesFialaDownToPositiveSpeeds(testCase)
            cfg = collisionAvoidanceControllerConfig();
            x = [0;0;.1;.5;.002;-.001];
            dx = nonlinearBicycleModel.fialaDerivative(x,[0;0],cfg);
            v = cfg.vehicle;
            slip = atan((x(5)+[v.lf;-v.lr]*x(6))/x(4));
            fy = nonlinearBicycleModel.tireForces(slip,0,cfg);
            expected = [sum(fy)/v.m-x(4)*x(6);[v.lf -v.lr]*fy/v.Iz];
            testCase.verifyEqual(dx(5:6),expected,'AbsTol',1e-12);
            testCase.verifyLessThan(x(5)*dx(5)+v.Iz/v.m*x(6)*dx(6),0);
        end

        function zeroDragFloorAllowsOnlyNonforwardFaces(testCase)
            [block,cfg] = fixture(testCase.design,0);
            cfg.roadLoad.rollingCoefficient = 0;
            block.ellipsoidPrior.s = -25;
            block.samples.relativePosition = [-25;0];
            [~,~,info] = collisionAvoidanceController(block,[],[],cfg,[]);
            term = info.certificate.terminal;
            testCase.verifyEqual(term.roll.dragRates(1),0);
            testCase.verifyEqual(term.gamma,0);
            block.ellipsoidPrior.s = 5;
            block.samples.relativePosition = [25;0];
            testCase.verifyError(@() collisionAvoidanceController(block,[],[],cfg,[]), ...
                'ellipsoidPcbf:noCertificate');
        end

        function diskFacesCoverAllIntermediateNormals(testCase)
            eta = .12;
            k = .01;
            c = 4;
            basis = [0 1;0 -1;1 0;-1 0];
            [faces,bound] = terminalSafeSet.coneChords([k c eta],basis,[-6;-10;15;-20]);
            pairs = [1 3;1 5;2 4;2 6;3 4;5 6];
            vertices = cell2mat(arrayfun(@(j) faces(pairs(j,:),:)\bound(pairs(j,:)), ...
                1:6,'UniformOutput',false));
            angles = linspace(-eta,eta,101).';
            normals = [cos(angles) sin(angles)];
            distance = normals*vertices-k/2*(sum(vertices.^2,1)-c^2);
            testCase.verifyGreaterThanOrEqual(min(distance,[],'all'),c-1e-12);
            testCase.verifyGreaterThanOrEqual(min(faces*vertices-bound,[],'all'),-1e-12);
            testCase.verifyEqual(vecnorm(faces,2,2),ones(6,1),'AbsTol',1e-14);
        end

        function nearStraightChordsConvergeToBothCourseNormals(testCase)
            eta = .08;
            basis = [0 1;0 -1;1 0;-1 0];
            [faces,bound] = terminalSafeSet.coneChords([1e-12 3 eta],basis,[-9;-25;15;-20]);
            normals = [cos(eta) sin(eta);cos(eta) -sin(eta)];
            testCase.verifyEqual(faces(3:4,:),normals,'AbsTol',2e-10);
            testCase.verifyEqual(bound(3:4),[3;3],'AbsTol',2e-10);
        end

        function eitherExteriorTurnCoversAFullRevolution(testCase)
            base = testCase.design.designInputs;
            base.curvatureMax = .001;
            base.targetAccelerationMax = .1;
            [block,cfg] = fixture(nrmmContinuousDesign(base),0);
            block.ellipsoidPrior.a = .0005i*15^2;
            [~,~,left] = collisionAvoidanceController(block,[],[],cfg,[]);
            block.ellipsoidPrior.a = -.0005i*15^2;
            block.samples.relativePosition(2) = -25;
            [~,~,right] = collisionAvoidanceController(block,[],[],cfg,[]);
            a = left.certificate;
            b = right.certificate;
            testCase.verifyEqual([a.terminal.kind b.terminal.kind],["exterior" "exterior"]);
            testCase.verifyEqual([a.terminal.side b.terminal.side],[1 -1]);
            testCase.verifyGreaterThanOrEqual(annularGap(a,cfg),a.terminal.gap);
            testCase.verifyGreaterThanOrEqual(annularGap(b,cfg),b.terminal.gap);
        end

        function turnSignsAndVanishingCurvatureUseDifferentRegions(testCase)
            [block,cfg] = fixture(testCase.design,0);
            roll = terminalSafeSet.rollingBounds(block.ellipsoidPrior.contract.terminalDomain,zeros(4,1),cfg);
            t = struct('course',0,'courseRadius',.1,'curvature',[0 .02]);
            make = @(tube) terminalSafeSet.collisionCone(tube,1,[-.04 .04], ...
                [2;1;.3;-.1],.1,[0;25],roll,10);
            line = make(t);
            testCase.verifyEqual(line{1}.kind,"line");
            testCase.verifySize(line{1}.faces,[2 2]);
            t.curvature = [-.02 -.01];
            turn = make(t);
            testCase.verifyTrue(any(cellfun(@(r) r.kind=="exterior" && r.side==-1,turn)));
            t.curvature = [-.02 .02];
            t.courseRadius = pi/2;
            testCase.verifyEmpty(make(t));
        end

        function wholeBoxKernelCoversFrozenDisplacements(testCase)
            t = [0 .05 .75 2];
            v = 12-3i;
            w = 8+2i;
            rho = 4+5i;
            b = (.7-.4i)*t.^2;
            for z0 = [0 .12 -.1i .05+.2i]
                box = [real(z0);imag(z0)]+[.015;.03]*[-1 1];
                [h,r,hv,rv] = nrmmTargetParameters.moment(box,t,0);
                for z = z0+[0 .015+.03i .015-.03i -.015+.03i -.015-.03i]
                    dist = t.*(1+real(z)*t/2);
                    if imag(z)~=0,dist = expm1(1i*imag(z)*dist)/(1i*imag(z));end
                    phase = imag(z)*t.*(1+real(z)*t/2);
                    vel = (1+real(z)*t).*exp(1i*phase)*w;
                    testCase.verifyLessThanOrEqual(abs(vel-w-hv*z*w),rv*abs(z*w)+1e-12);
                    exact = rho+w*dist-(t*v+b);
                    predicted = rho+t*(w-v)+h*(z*w)-b;
                    testCase.verifyLessThanOrEqual(abs(exact-predicted),r*abs(z*w)+1e-12);
                end
            end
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

        function commonNormalCanSeparateBothPosesDespiteAxisSwitch(testCase)
            ego = [0 .5;0 0;0 0];
            target = [-3.25 -3.25;-3.65 -2.9;pi/2 pi/2];
            shapes = repmat([2.4;.95;0;0],1,2);
            [normal,gap] = predictiveSafetyGeometry.commonNormal(ego,target,shapes);
            testCase.verifyEqual(normal,[-15;-10]/hypot(15,10),'AbsTol',1e-12);
            testCase.verifyEqual(gap,1.5/hypot(15,10),'AbsTol',1e-12);
        end

        function sharpConstant(testCase)
            h = .05;
            t = [0 h/2 h];
            f = .104-20*t.*(h-t)/2;
            testCase.verifyEqual(min(f),min(f([1 end]))-20*h^2/8,'AbsTol',1e-15);
            testCase.verifyLessThan(min(f),.1);
        end

        function lateDeficitContractsBeforeItIsRealized(testCase)
            % Only the right endpoint of the second hold misses d by 2 cm.
            plan = struct('first',1,'deadlineSteps',3,'endpointShortfall',[0 0 0;0 .02 0]);
            testCase.verifyEqual(predictiveSafetyGeometry.planScore(plan),.06,'AbsTol',1e-14);
            plan.first = 2;
            plan.deadlineSteps = 2;
            testCase.verifyEqual(predictiveSafetyGeometry.planScore(plan),.04,'AbsTol',1e-14);
            plan.first = 3;
            plan.deadlineSteps = 1;
            testCase.verifyEqual(predictiveSafetyGeometry.planScore(plan),0);
        end

        function bothRowsAtDeadlineAndEveryLaterRowAreHard(testCase)
            plan = struct('first',1,'deadlineSteps',1,'endpointShortfall',[.01 0;0 0]);
            testCase.verifyEqual(predictiveSafetyGeometry.planScore(plan),.01);
            plan.endpointShortfall(2,1) = eps;
            testCase.verifyEqual(predictiveSafetyGeometry.planScore(plan),Inf);
            plan.endpointShortfall = [0 eps;0 0];
            testCase.verifyEqual(predictiveSafetyGeometry.planScore(plan),Inf);
            plan.deadlineSteps = 0;
            testCase.verifyEqual(predictiveSafetyGeometry.planScore(plan),Inf);
            plan.first = 3;
            testCase.verifyEqual(predictiveSafetyGeometry.planScore(plan),0);
        end

        function fullHorizonCannotRestartTheDeadline(testCase)
            w = predictiveSafetyGeometry.deadlineWeights(4,2);
            testCase.verifyEqual(w,[1 .5 0 0;.5 0 0 0]);
            testCase.verifyEqual(predictiveSafetyGeometry.deadlineWeights(4,0),zeros(2,4));
            testCase.verifyEqual(predictiveSafetyGeometry.deadlineWeights(4,1)/2,[w(:,2:end) zeros(2,1)]);
        end

        function previousProjectionRemovesTheMeasuredCommonTangent(testCase)
            [block,cfg] = fixture(testCase.design,4);
            [~,~,~,state] = collisionAvoidanceController(block,[],[],cfg,[]);
            old = state.observer;
            h = cfg.controller.sampleTime;
            t = [0 .1 .2];
            inc = struct('yawRadians',.3,'velocityMps',.4-.3i,'displacementMeters',.02+.01i);
            prior = predictiveSafetyGeometry.transportForecast(old,inc,t);
            kernel = [ones(1,3);h+t;(h+t).^2/2];
            actual = exp(.3i)*prior.center+inc.displacementMeters+t*inc.velocityMps;
            testCase.verifyEqual(actual,old.x.'*kernel,'AbsTol',1e-12);
            sensor = old.cfg;
            imu = sensor.accelerationError*(h^2/2+h*t) ...
                +(sensor.imuAccelerationMax+sensor.accelerationError)*sensor.yawRateError*(h^3/6+h^2*t/2);
            testCase.verifyEqual(prior.radius,sqrt(diag(kernel.'*old.p*kernel)).'+imu,'AbsTol',1e-12);
            testCase.verifyEqual(prior.angleRadius,h*sensor.yawRateError);
        end

        function jointReadoutDominatesTheGatedVelocityAlternative(testCase)
            blocks = struct('sizes',[4 1 4],'correlation',.5);
            rows = [1 0 0 1 0 0 0 0 0;0 0 0 0 1 3 4 0 0];
            margin = predictiveSafetyGeometry.tubeSupport(rows,blocks);
            testCase.verifyEqual(margin,[sqrt(3);6],'AbsTol',1e-14);
            testCase.verifyGreaterThan(margin(1),1+blocks.correlation);
            testCase.verifyLessThan(margin(1),2);
        end

        function radarMetricBoundsDifferencesUnderCommonRotation(testCase)
            config = testCase.design.designInputs;
            config.targetAccelerationMax = .15;
            config.curvatureMax = .001;
            design = nrmmContinuousDesign(config);
            radar = design.flow.radar;
            stream = RandStream('mt19937ar','Seed',1743);
            samples = 600;
            draw = @() complex(randn(stream,3,samples),randn(stream,3,samples));
            dx = chol(radar.w)\(draw()-draw());
            dd = draw()-draw();
            gyro = linspace(-3,3,samples);
            schedule = radar.omegaMax*(2*rand(stream,1,samples)-1 ...
                +3i*(2*rand(stream,1,samples)-1));
            change = [dx(2:3,:);schedule.*dx(3,:)]+radar.limits.*dd-1i*gyro.*dx;
            metric = radar.w*dx;
            derivative = 2*real(sum(conj(metric).*change,1));
            storage = real(sum(conj(dx).*metric,1));
            supply = radar.beta.'*abs(dd).^2+radar.chi*abs(dx(1,:)).^2;
            testCase.verifyLessThanOrEqual(derivative+radar.alpha*storage,supply+1e-10);
        end

        function freshFilterCompetesWithTheMeasuredSuffix(testCase)
            [block,cfg] = fixture(testCase.design,4);
            [u,~,~,state] = collisionAvoidanceController(block,[],[],cfg,[]);
            block = following(block,u);
            block.proposedInput = [.002;0];
            [fallback,~,old] = collisionAvoidanceController(block,[],[],cfg,state);
            testCase.verifyEqual(old.source,"suffix");
            testCase.verifyTrue(old.continuousClearanceCertified);
            cfg.outputFeedback.maximumSolveSeconds = 60;
            [filtered,commands,fresh,newState] = collisionAvoidanceController(block,[],[],cfg,state);
            testCase.verifyEqual(fresh.source,"fresh");
            testCase.verifyEqual(commands,filtered);
            testCase.verifyEqual(newState.storedPlan.first,1);
            testCase.verifyEqual(newState.storedPlan.angle,0);
            testCase.verifyLessThanOrEqual(fresh.pcbfValue,old.pcbfValue);
            testCase.verifyLessThanOrEqual(fresh.peak,old.peak);
            testCase.verifyEqual(fresh.deadlineSteps,3);
            testCase.verifyEqual(fresh.deadlineSteps,old.deadlineSteps);
            testCase.verifyEqual(newState.storedPlan.creationCapMeters,old.pcbfValue);
            testCase.verifyEqual(newState.storedPlan.programSizes,[0 8]);
            testCase.verifyNumElements(split(fresh.status," / "),1);
            scale = [cfg.outputFeedback.steeringMaximum;1];
            testCase.verifyLessThan(norm((filtered-block.proposedInput)./scale), ...
                norm((fallback-block.proposedInput)./scale));
        end

        function lostFeedbackCannotBeSilentlyReplacedByNominalInputs(testCase)
            [block,cfg] = fixture(testCase.design,4);
            [u,~,~,state] = collisionAvoidanceController(block,[],[],cfg,[]);
            block = following(block,u);
            block.samples.radarAvailable = false;
            testCase.verifyError(@() collisionAvoidanceController(block,[],[],cfg,state), ...
                'ellipsoidPcbf:frame');
        end

        function incrementalFeedbackContractsAndBothBoundsPropagate(testCase)
            [block,cfg] = fixture(testCase.design,8);
            [~,~,info,state] = collisionAvoidanceController(block,[],[],cfg,[]);
            p = info.certificate.tube;
            steps = p.steps;
            radar = testCase.design.flow.radar;
            decay = exp(-radar.alpha*cfg.controller.sampleTime);
            testCase.verifyEqual(steps(1).tracking,0);
            testCase.verifyEqual(steps(1).estimation,state.observer.tau);
            testCase.verifyEqual(steps(1).margin,[0;0]);
            testCase.verifyEqual(steps(1).clearanceMargin(1),steps(1).sharedMargin(1),'AbsTol',1e-12);
            correlation = abs(radar.p(1,2))/sqrt(radar.p(1,1)*radar.p(2,2));
            testCase.verifyEqual(steps(2).velocityGate,steps(2).noise(4)+ ...
                correlation*steps(2).radarRadii(2),'AbsTol',1e-13);
            previous = zeros(2,1);
            for j = 1:numel(steps)
                step = steps(j);
                testCase.verifyGreaterThan(norm(step.gain),0);
                closed = step.phi+step.gamma*step.gain;
                testCase.verifyLessThan(step.rho,1);
                testCase.verifyGreaterThan(min(eig(step.metric-closed'*step.nextMetric*closed)),0);
                testCase.verifyLessThanOrEqual(step.slewMargin,previous+step.margin+1e-12);
                previous = step.margin;
                if j<numel(steps)
                    next = steps(j+1);
                    testCase.verifyLessThan(step.observerSupply,radar.alpha);
                    forecast = decay*step.estimation+(1-decay)*step.observerSupply/radar.alpha;
                    testCase.verifyEqual(next.estimation,forecast,'AbsTol',1e-13);
                    testCase.verifyGreaterThan(min(next.margin),0);
                else
                    next = p.terminal;
                end
                testCase.verifyEqual(next.metric,step.nextMetric);
                % Independently pull back this gap row. Its direction changes
                % at each node, so consecutive stored radii cannot be added.
                a = [step.normal.' step.yawSlope(1) zeros(1,3)];
                radius = 0;
                for k = j-1:-1:1
                    prior = steps(k);
                    g = a*prior.gamma*prior.gain;
                    noise = g.*prior.noise.';
                    radius = radius+abs(a)*prior.error+norm(noise(1:2))+abs(noise(3)) ...
                        +norm(noise(4:5))+abs(noise(6));
                    x = norm(g(1:2))*prior.radarRadii(1);
                    y = norm(g(4:5))*prior.radarRadii(2);
                    radius = radius+sqrt(x^2+y^2+2*correlation*x*y);
                    previousRow = a*prior.phi+g;
                    testCase.verifyLessThanOrEqual(norm(previousRow/chol(prior.metric)), ...
                        prior.rho*norm(a/chol(prior.nextMetric))+1e-12);
                    a = previousRow;
                end
                testCase.verifyEqual(step.clearanceMargin(1),radius+step.sharedMargin(1)+step.arcMargin, ...
                    'AbsTol',1e-12);
            end
            testCase.verifyLessThan(steps(end).slewMargin,steps(end-1).margin+steps(end).margin);
        end

        function storageForecastUsesCompleteLocalChannels(testCase)
            cfg = testCase.design;
            h = cfg.sampleTime;
            r = cfg.flow.radar;
            [next,rate] = nrmmContinuousObserver.forecastStorage(cfg,.3,25,6,2);
            channels = [cfg.yawRateError*25;cfg.accelerationError+cfg.yawRateError*6];
            epsilon = cfg.radarError+2*h^2/8+cfg.yawRateError*25*h/2;
            expected = r.chi*epsilon^2+r.beta(1:2).'*(channels./r.limits(1:2)).^2;
            testCase.verifyEqual(rate,expected,'AbsTol',1e-12);
            testCase.verifyEqual(next,.3*exp(-r.alpha*h)+(1-exp(-r.alpha*h))*rate/r.alpha, ...
                'AbsTol',1e-13);
            [~,full] = nrmmContinuousObserver.forecastStorage(cfg,.3,cfg.rangeMax, ...
                cfg.relativeSpeedMax,cfg.imuAccelerationMax+cfg.accelerationError);
            testCase.verifyEqual(full,r.alpha,'AbsTol',1e-12);
            testCase.verifyError(@() nrmmContinuousObserver.forecastStorage(cfg,1, ...
                cfg.rangeMax+1,6,2),'nrmmFlow:channel');
            testCase.verifyError(@() nrmmContinuousObserver.forecastStorage(cfg,.3, ...
                25,6,-1),'nrmmFlow:channel');
            testCase.verifyError(@() nrmmContinuousObserver.forecastStorage(cfg,NaN, ...
                25,6,2),'nrmmFlow:channel');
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

        function directionalForecastReplaysBothTurnSigns(testCase)
            data = compareDirectionalTubeMargins(4,[0 .0005 -.0005]);
            testCase.verifyEqual(height(data),12);
            testCase.verifyLessThanOrEqual(data.observedStorage,data.localStorage+1e-9);
            testCase.verifyLessThanOrEqual(data.certifiedGapMeters,data.plantGapMeters+1e-9);
            testCase.verifyEqual(data.directionalMeters(data.node<2), ...
                data.globalJointMeters(data.node<2),'AbsTol',1e-12);
            tail = data.node>=2;
            testCase.verifyLessThan(data.directionalMeters(tail),data.localGeometryMeters(tail));
            testCase.verifyLessThanOrEqual(data.directionalMeters,data.independentRadarMeters+1e-12);
            testCase.verifyGreaterThan(max(data.independentRadarMeters-data.directionalMeters),0);
            testCase.verifyLessThanOrEqual(data.localGeometryMeters,data.globalJointMeters+1e-12);
        end

        function sharedCorrectionsAdmitARateLimitedTrial(testCase)
            bounds = testCase.design.designInputs;
            bounds.accelerationError = .015;
            bounds.yawRateError = .0005;
            [block,cfg] = fixture(nrmmContinuousDesign(bounds),8);
            cfg.outputFeedback.steeringRateMaximum = .03; % rad/s
            cfg.outputFeedback.initializationSolveSeconds = 60;
            block.samples.relativePosition = [10;20];
            block.proposedInput = [.003;-.025];
            [~,~,info] = collisionAvoidanceController(block,[],[],cfg,[]);
            testCase.verifyTrue(all(contains(split(info.status," / "),"Solve_Succeeded")));
            testCase.verifyTrue(info.continuousClearanceCertified);
            plan = info.certificate;
            testCase.verifyTrue(plan.terminal.valid);
            correction = [plan.tube.steps.margin];
            slew = [plan.tube.steps.slewMargin];
            allowance = cfg.controller.sampleTime*cfg.outputFeedback.steeringRateMaximum;
            independent = correction(1,2:end)+correction(1,1:end-1);
            testCase.verifyGreaterThan(max(independent),allowance);
            increments = abs(diff([block.heldInput(1) plan.originalInputs(1,:) 0]));
            testCase.verifyLessThanOrEqual(max(increments+[slew(1,:) correction(1,end)]),allowance);
        end

        function strictAdmissionProjectsWithZeroConcession(testCase)
            [block,cfg] = fixture(testCase.design,4);
            cfg.outputFeedback.initializationSolveSeconds = 60;
            block.proposedInput = [.003;0];
            [u,~,info] = collisionAvoidanceController(block,[],[],cfg,[]);
            plan = info.certificate;
            testCase.verifyTrue(all(contains(split(info.status," / "),"Solve_Succeeded")));
            testCase.verifyEqual(plan.creationCapMeters,0);
            testCase.verifyEqual(info.pcbfValue,0);
            testCase.verifyEqual(u,block.proposedInput,'AbsTol',2e-5);
            testCase.verifyGreaterThan(norm(plan.admissionInput-u),1e-4);
            block.proposedInput = [.9;2];
            [u,~,info] = collisionAvoidanceController(block,[],[],cfg,[]);
            testCase.verifyEqual(info.certificate.creationCapMeters,0);
            testCase.verifyLessThan(abs(u(1)),cfg.outputFeedback.steeringMaximum);
            testCase.verifyLessThan(abs(u(2)),1);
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

        function retiredContractsAreRejected(testCase)
            [block,cfg] = fixture(testCase.design,0);
            for name = ["arcHandoff","egoSupport","egoSlope","egoTransient","feedback"]
                old = block;
                old.ellipsoidPrior.contract.(name) = 0;
                testCase.verifyError(@() collisionAvoidanceController(old,[],[],cfg,[]),'tubePcbf:contract');
            end
            for name = ["refineSupports","linkDepth","arcPartitions","fraction"]
                old = block;
                old.ellipsoidPrior.contract.tube.(name) = 0;
                testCase.verifyError(@() collisionAvoidanceController(old,[],[],cfg,[]),'tubePcbf:contract');
            end
            block.ellipsoidPrior.contract.directionalHandoff = [8 4 40 0 .21];
            testCase.verifyError(@() collisionAvoidanceController(block,[],[],cfg,[]),'tubePcbf:contract');
        end

        function forwardRayAdmitsLongitudinalClearanceAndRejectsLegacySuffix(testCase)
            [block,cfg] = fixture(testCase.design,0);
            block.samples.relativePosition = [25;0];
            testCase.verifyError(@() collisionAvoidanceController(block,[],[],cfg,[]), ...
                'ellipsoidPcbf:noCertificate');
            block.ellipsoidPrior.b = 1;
            block.ellipsoidPrior.s = 14;
            block.ellipsoidPrior.contract.terminalDomain(2,:) = [.95 1.05];
            [~,~,info] = collisionAvoidanceController(block,[],[],cfg,[]);
            testCase.verifyGreaterThan(info.certificate.terminal.gap,9);
            block.samples.relativePosition = [-25;0];
            testCase.verifyError(@() collisionAvoidanceController(block,[],[],cfg,[]), ...
                'ellipsoidPcbf:noCertificate');
            old = struct('kind',"tubePcbf-v7");
            testCase.verifyError(@() collisionAvoidanceController(block,[],[],cfg,old), ...
                'ellipsoidPcbf:continuation');
            old = struct('kind',"tubePcbf-v6");
            testCase.verifyError(@() collisionAvoidanceController(block,[],[],cfg,old), ...
                'ellipsoidPcbf:continuation');
            old = struct('kind',"tubePcbf-v3");
            testCase.verifyError(@() collisionAvoidanceController(block,[],[],cfg,old), ...
                'ellipsoidPcbf:continuation');
            old = struct('kind',"tubePcbf-v2");
            testCase.verifyError(@() collisionAvoidanceController(block,[],[],cfg,old), ...
                'ellipsoidPcbf:continuation');
            old = struct('kind',"ellipsoidPcbf-v1");
            testCase.verifyError(@() collisionAvoidanceController(block,[],[],cfg,old), ...
                'ellipsoidPcbf:continuation');
        end

        function mixedArcReplaysBothEndpointsPerHold(testCase)
            base = testCase.design.designInputs;
            base.curvatureMax = .001;
            base.targetAccelerationMax = .1;
            observer = nrmmContinuousDesign(base);
            [block,cfg] = fixture(observer,3);
            block.samples.relativePosition(2) = 10;
            testCase.verifyError(@() collisionAvoidanceController(block,[],[],cfg,[]), ...
                'ellipsoidPcbf:noCertificate');
            block.samples.relativePosition(2) = 25;
            [~,~,info] = collisionAvoidanceController(block,[],[],cfg,[]);
            steps = info.certificate.tube.steps;
            testCase.verifyEqual(info.certificate.terminal.kind,"disk");
            testCase.verifySize(info.certificate.terminal.faces,[6 2]);
            testCase.verifyGreaterThanOrEqual(annularGap(info.certificate,cfg),info.certificate.terminal.gap);
            testCase.verifyTrue(info.certificate.terminal.valid);
            testCase.verifyFalse(isfield(steps,'link'));
            testCase.verifyTrue(all(isfinite(steps(3).yawSlope)));
            plan = info.certificate;
            raw = plan.tube.deficit*[1;plan.originalInputs(:)];
            testCase.verifyEqual(plan.shortfall,max(0,max(reshape(raw,2,3),[],1).'),'AbsTol',1e-12);
            testCase.verifyTrue(all(isfinite([steps.targetBound])));
            testCase.verifySize(plan.nominal,[6 4]);
        end

        function offlineRowsReproduceTubeRadarContributions(testCase)
            [block,cfg] = fixture(testCase.design,3);
            [~,~,~,state] = collisionAvoidanceController(block,[],[],cfg,[]);
            plan = state.storedPlan;
            radar = testCase.design.flow.radar;
            tau = state.observer.tau;
            rows = predictiveSafetyGeometry.radarRows(plan,tau);
            testCase.verifySize(rows,[6 1]);
            step = plan.tube.steps;
            testCase.verifyEqual(rows{1},-sqrt(tau)*[step(1).normal.' zeros(1,4)],'AbsTol',1e-12);
            for i = 1:6
                l = step(ceil(i/2)).kernel(:,2-mod(i,2)).';
                testCase.verifyEqual(norm(rows{i}*kron(chol(radar.p,'lower'),eye(2))), ...
                    sqrt(real(l*state.observer.p*l')),'AbsTol',1e-12);
            end
            design = nrmmContinuousDesign(testCase.design.designInputs,radar.alpha,rows);
            r = design.flow.radar;
            supports = cellfun(@(a) sum(vecnorm(a*kron(chol(r.p,'lower'),eye(2)),2,2)),rows);
            testCase.verifyEqual(r.rowRadius,max(supports),'AbsTol',1e-12);
            testCase.verifyGreaterThan(r.vertexMargin,0);
            testCase.verifyEqual(r.sampleCount,6);
            baseline = cellfun(@(a) sum(vecnorm(a*kron(chol(radar.p,'lower'),eye(2)),2,2)),rows);
            testCase.verifyLessThanOrEqual(r.rowRadius,max(baseline)+1e-7);
        end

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

        function nodeBoundCoversPositionAndYawWithOneError(testCase)
            shape = [2;1;.5;-.1];
            n = [0 1];
            [padding,slope] = predictiveSafetyGeometry.nodePadding(-.2,.15,[0 .4], ...
                shape,n,.2,1,[]);
            e = linspace(-1,1,101);
            theta = .2+.15*e;
            actual = -.2*e+2.5*sin(theta)+.9*cos(theta);
            testCase.verifyLessThanOrEqual(actual,.2*slope+padding+1e-12);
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

        function velocitySupportUsesThePairedHeadingCenterAndSignedRow(testCase)
            state = struct('zE',[0;10],'z',[0;0;1],'cPsi',0,'egoTau',1, ...
                'egoBound',1,'translationScale',1,'velocityRadius',2.1,'headingRadius',.2);
            state.cfg.flow.ego.p = .01*eye(2);
            rows = [2.1 0;-2.1 0];
            margin = predictiveSafetyGeometry.adverseSupport(rows,2,state);
            testCase.verifyEqual(margin,[.1;.3],'AbsTol',1e-13);
            % With an offset heading cue, every feasible velocity remains covered.
            state.cPsi = 8*exp(.03i);
            theta = linspace(-.2,.2,201);
            allowed = sqrt(.01*(1-8*abs(exp(1i*theta)-exp(.03i)).^2));
            actual = [1;-1]*(10*cos(theta)-10)+allowed;
            joint = predictiveSafetyGeometry.adverseSupport(rows,2,state);
            testCase.verifyGreaterThanOrEqual(joint+1e-13,max(actual,[],2));
            testCase.verifyLessThanOrEqual(joint,margin+1e-13);
        end

        function condensedTrialUsesTwoRowsPerHold(testCase)
            [block,cfg] = fixture(testCase.design,4);
            cfg.outputFeedback.initializationSolveSeconds = 60;
            [~,prefix,info,state] = collisionAvoidanceController(block,[],[],cfg,[]);
            p = state.storedPlan;
            xi = max(0,max(reshape(p.tube.deficit*[1;p.originalInputs(:)],2,4),[],1).');
            testCase.verifyEqual(info.solver,"casadiIpoptTubePcbf");
            testCase.verifyEqual(numel(split(info.status," / ")),1);
            testCase.verifyFalse(contains(info.status,"solver error"));
            testCase.verifySize(prefix,[2 1]);
            testCase.verifySize(p.tube.deficit,[8 9]);
            testCase.verifyEqual(p.tube.deficit(1:7,8:9),zeros(7,2));
            testCase.verifyEqual(p.shortfall,xi,'AbsTol',1e-12);
            testCase.verifyEqual(info.shortfallSum,sum(xi),'AbsTol',1e-12);
            testCase.verifyEqual(info.peak,max(xi),'AbsTol',1e-12);
            testCase.verifyTrue(info.continuousSeparationCertified);
            testCase.verifyTrue(info.continuousClearanceCertified);
            testCase.verifyFalse(isfield(p,'peakCap'));
            testCase.verifyEqual(p.programSizes,[0 8]);
            testCase.verifyLessThanOrEqual(p.tube.hard*p.originalInputs(:),p.tube.limit);
            testCase.verifyTrue(p.terminal.valid);
            step = p.tube.steps;
            testCase.verifyEqual(step(1).yaw,[0 0],'AbsTol',1e-14);
            testCase.verifyLessThan(diff(step(2).yaw),.01);
            testCase.verifyEqual(p.tube.blocks.sizes(1:3),[2 6 1]);
            testCase.verifyEqual(p.endpointShortfall,max(0,reshape(p.tube.deficit*[1;p.originalInputs(:)],2,4)),'AbsTol',1e-12);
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

        function twentyHoldsUseSlackLpThenProjectionQp(testCase)
            [block,cfg] = fixture(testCase.design,20);
            cfg.outputFeedback.clearanceReserveMeters = .05;
            cfg.outputFeedback.initializationSolveSeconds = 60;
            [~,~,info,state] = collisionAvoidanceController(block,[],[],cfg,[]);
            testCase.verifyEqual(state.storedPlan.programSizes,[41 40]);
            testCase.verifyEqual(state.storedPlan.tube.design,.15,'AbsTol',1e-14);
            testCase.verifyGreaterThanOrEqual(state.storedPlan.terminal.gap,.15);
            testCase.verifySize(state.storedPlan.tube.deficit,[40 41]);
            testCase.verifyEqual(numel(split(info.status," / ")),2);
            testCase.verifyFalse(contains(info.status,"solver error"));
            testCase.verifyTrue(state.storedPlan.terminal.valid);
        end

        function deadlineUsesFeedbackInTheOriginalFrame(testCase)
            [block,cfg] = fixture(testCase.design,3);
            [u,~,~,first] = collisionAvoidanceController(block,[],[],cfg,[]);
            plan = first.storedPlan;
            block = following(block,u);
            [u,~,info,second] = collisionAvoidanceController(block,[],[],cfg,first);
            testCase.verifyEqual(info.source,"suffix");
            testCase.verifyNotEqual(second.observer.x,first.observer.x);
            step = plan.tube.steps(2);
            correction = step.gain*(second.storedPlan.readout-plan.nominal(:,2));
            testCase.verifyEqual(u,plan.originalInputs(:,2)+correction);
            testCase.verifyGreaterThan(norm(correction),1e-10);
            testCase.verifyEqual(second.storedPlan.inputs,u);
            testCase.verifyEqual(second.storedPlan.angle,.05*block.samples.yawRate,'AbsTol',1e-14);
            testCase.verifyEqual(second.storedPlan.shortfall,plan.shortfall);
            testCase.verifyEqual(second.storedPlan.tube,plan.tube);
            testCase.verifyEqual(second.storedPlan.first,2);
            testCase.verifyEqual(info.remainingSteps,2);
            testCase.verifyLessThanOrEqual(second.pcbfValue,2*first.pcbfValue/3);
        end

        function positiveInitialShortfallIsSpentAtTheNextNode(testCase)
            [block,cfg] = crossingFixture(testCase.design,3.41);
            cfg.outputFeedback.clearanceMeters = .05;
            cfg.outputFeedback.clearanceReserveMeters = .05;
            [u,~,info,state] = collisionAvoidanceController(block,[],[],cfg,[]);
            testCase.verifyGreaterThan(info.peak,0);
            testCase.verifyTrue(info.continuousSeparationCertified);
            testCase.verifyTrue(info.continuousClearanceCertified);
            testCase.verifyFalse(info.targetClearanceCertified);
            testCase.verifyLessThanOrEqual(info.pcbfValue,.05);
            testCase.verifyEqual(info.deadlineSteps,12);
            testCase.verifyEqual(info.shortfallSum,state.storedPlan.shortfall(1));
            testCase.verifyEqual(info.pcbfValue,info.peak);
            block = following(block,u);
            block.samples.relativePosition = [-3.91;.75];
            [~,~,next] = collisionAvoidanceController(block,[],[],cfg,state);
            testCase.verifyEqual(next.source,"suffix");
            testCase.verifyTrue(next.targetClearanceCertified);
            testCase.verifyEqual(next.deadlineSteps,11);
            testCase.verifyEqual(next.pcbfValue,0);
        end

        function positiveSeparationBelowRequiredClearanceIsRejected(testCase)
            [block,cfg] = crossingFixture(testCase.design,3.41);
            cfg.outputFeedback.initializationSolveSeconds = 60;
            testCase.verifyError(@()collisionAvoidanceController(block,[],[],cfg,[]), ...
                'ellipsoidPcbf:noCertificate');
        end

        function concessionCannotAdmitPossibleContact(testCase)
            [block,cfg] = crossingFixture(testCase.design,3.25);
            cfg.outputFeedback.clearanceMeters = .01;
            cfg.outputFeedback.clearanceReserveMeters = .09;
            testCase.verifyError(@()collisionAvoidanceController(block,[],[],cfg,[]), ...
                'ellipsoidPcbf:noCertificate');
        end

        function previousFormatCannotRestartDeadline(testCase)
            [block,cfg] = fixture(testCase.design,4);
            old = struct('kind',"tubePcbf-v8");
            testCase.verifyError(@()collisionAvoidanceController(block,[],[],cfg,old), ...
                'ellipsoidPcbf:continuation');
        end

        function shiftDeletesExactlyOneNonzeroShortfall(testCase)
            plan = struct('first',1,'shortfall',[.5;.1;.2]);
            [total,peak] = predictiveSafetyGeometry.planCost(plan);
            plan.first = 2;
            [left,remainingPeak] = predictiveSafetyGeometry.planCost(plan);
            testCase.verifyEqual(total-left,.5,'AbsTol',1e-12);
            testCase.verifyEqual([peak remainingPeak],[.5 .2]);
            plan.first = 4;
            [total,peak] = predictiveSafetyGeometry.planCost(plan);
            testCase.verifyEqual([total peak],[0 0]);
        end

        function transferNeedsNoExtraFixAndRetainsTheNeutralLaw(testCase)
            [block,cfg] = fixture(testCase.design,1);
            [u,~,~,first] = collisionAvoidanceController(block,[],[],cfg,[]);
            block = struct('kind',block.kind,'time',.10,'heldInput',u);
            [u,~,info,second] = collisionAvoidanceController(block,[],[],cfg,first);
            testCase.verifyEqual(info.source,"terminalNeutral");
            testCase.verifyEqual(info.remainingSteps,0);
            testCase.verifyEqual(info.deadlineSteps,0);
            testCase.verifyEqual(u,first.storedPlan.terminal.input);
            block.time = .15;
            block.heldInput = u;
            [again,~,~,third] = collisionAvoidanceController(block,[],[],cfg,second);
            testCase.verifyEqual(again,u);
            testCase.verifyEqual(third.pcbfValue,0);
            testCase.verifyEqual(third.storedPlan.first,2);
            testCase.verifyEqual(info.shortfallSum,0);
            testCase.verifyTrue(info.continuousClearanceCertified);
        end

        function immediateTransferChecksCurrentCover(testCase)
            [block,cfg] = fixture(testCase.design,0);
            [u,~,info,state] = collisionAvoidanceController(block,[],[],cfg,[]);
            testCase.verifyEqual(info.source,"terminal");
            testCase.verifyEqual(u,zeros(2,1));
            testCase.verifySize(state.storedPlan.shortfall,[0 1]);
            testCase.verifyEqual(info.shortfallSum,0);
            testCase.verifyTrue(info.continuousSeparationCertified);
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

function gap = annularGap(plan,cfg)
    % Independent sweep. Compare the radial intervals of both full
    % rectangles over a revolution at each sampled curvature and pose.
    % Use nominal anchor, ego position and speed with the full yaw cone.
    term = plan.terminal;
    final = plan.nominal(:,end);
    entry = term.target-final(1:2);
    angles = term.course(1)+[-1 0 1]*term.course(2);
    lengths = linspace(0,term.roll.travelSeconds*final(4),65);
    yaw = linspace(term.roll.yaw(1),term.roll.yaw(2),5);
    [k,a,l,b,h] = ndgrid(linspace(term.curvature(1),term.curvature(2),8),angles,lengths,yaw,yaw);
    center = complex(entry(1),entry(2))+1i*exp(1i*a)./k;
    ego = (center-l.*exp(1i*b)).*exp(-1i*h);
    target = 1i*exp(1i*asin(cfg.target.rearAxleDistance*k))./k;
    [lo,hi] = radii(ego,cfg.vehicle.length,cfg.vehicle.width);
    [inner,outer] = radii(target,cfg.target.defaultLength,cfg.target.defaultWidth);
    gap = min(max(lo-outer,inner-hi),[],'all')-term.roll.lateral/term.roll.decay;
end

function [lo,hi] = radii(center,lengthMeters,widthMeters)
    x = abs(real(center));
    y = abs(imag(center));
    lo = hypot(max(0,x-lengthMeters/2),max(0,y-widthMeters/2));
    hi = hypot(x+lengthMeters/2,y+widthMeters/2);
end
