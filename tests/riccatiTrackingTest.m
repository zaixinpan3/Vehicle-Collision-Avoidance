classdef riccatiTrackingTest < matlab.unittest.TestCase
    % Algebra and independent admission checks for the tracking example.
    properties
        region
        replay
        models
    end

    methods (TestClassSetup)
        function loadExample(testCase)
            root = fileparts(fileparts(mfilename('fullpath')));
            for folder = ["src/config","src/controller","scripts"]
                testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root,folder)));
            end
            [testCase.region,testCase.replay,testCase.models] = verifyRiccatiTracking();
        end
    end

    methods (Test)
        function firstCommandHasNoCorrection(testCase)
            c = riccatiTrackingConfig();
            first = testCase.models(1);
            testCase.verifyEqual(first.K,zeros(2,6));
            testCase.verifyEqual(first.F,first.A);
            testCase.verifyEqual(first.support(eye(6)),first.box+ ...
                c.gyroError*abs(first.A(:,6)),'AbsTol',1e-13);
        end

        function gainSolvesBackwardStep(testCase)
            c = riccatiTrackingConfig();
            second = testCase.models(2);
            residual = second.G'*c.Q*second.F+c.R*second.K;
            testCase.verifyEqual(residual,zeros(2,6),'AbsTol',1e-12);
        end

        function supportsMatchExplicitErrorMap(testCase)
            original = rng(1234,'twister');
            testCase.addTeardown(@rng,original);
            rows = [eye(6);randn(1000,6)];
            c = riccatiTrackingConfig();
            first = testCase.models(1);
            second = testCase.models(2);
            % Push forward each independent interval and both IMU disks.
            h = c.h;
            gyro = c.gyroError;
            positionM = c.accelError*h^2/2+c.gravity*gyro*h^3/6;
            speedMps = c.accelError*h+c.gravity*gyro*h^2/2;
            firstBox = [gyro*first.A(:,6),diag(first.box)];
            readout = second.G*second.K;
            intervals = [second.F*firstBox,gyro*h*readout(:,5), ...
                gyro*readout(:,6),diag(second.box)];
            expected = sum(abs(rows*intervals),2) ...
                +positionM*vecnorm(rows*readout(:,1:2),2,2) ...
                +speedMps*vecnorm(rows*readout(:,3:4),2,2);
            testCase.verifyEqual(second.support(rows),expected,'AbsTol',1e-12);
        end

        function feasibleRegionMatchesLinearPrograms(testCase)
            c = riccatiTrackingConfig();
            bounds = testCase.region;
            grid = [0,0.1,0.13,0.2,0.26,0.30,bounds.closingMaxMps+[-1e-4,1e-4]];
            testCase.assertLessThanOrEqual(max(grid),0.35);
            expected = max(bounds.gapOffsetsM.'+(0:2)'*c.h*grid,[],1);
            expected(grid > bounds.closingMaxMps) = Inf;
            gaps = arrayfun(@(d) clearanceLP(bounds,d),grid);
            testCase.verifyEqual(gaps,expected,'AbsTol',1e-8);
        end

        function nonlinearHoldsWithSaturation(testCase)
            data = testCase.replay;
            testCase.verifyEqual(height(data),32);
            testCase.verifyGreaterThan(min(data.minGapM),0.10);
            testCase.verifyLessThanOrEqual(max(data.peakSteerStepRad),0.10);
            testCase.verifyLessThanOrEqual(max(data.peakRatioStep),0.55);
            testCase.verifyEqual(data.frontUtilization,ones(32,1),'AbsTol',1e-12);
            testCase.verifyLessThan(max(data.finalEnergySpeedMps),5.8);
            testCase.verifyGreaterThan(min(data.peakSteerCorrectionRad),0);
            testCase.verifyGreaterThan(min(data.peakRatioCorrection),0);
        end
    end
end

function gap = clearanceLP(bound,d)
    % Impose zero slack on each hold and the terminal speed and gap faces.
    % Variables are the two [steering; ratio] pairs and the initial gap.
    c = riccatiTrackingConfig();
    correction = [bound.steeringRad;bound.forceRatio];
    change = [eye(2),zeros(2);-eye(2),eye(2);zeros(2),-eye(2)];
    slack = repmat(c.commandStep,3,1)-[zeros(2,1);correction;correction];
    prior = [c.previous;zeros(4,1)];
    cap = sqrt((c.initialSpeed-d)^2-c.transverseBound^2-c.rateBound^2);
    h = c.h;
    rows = [change,zeros(6,1);-change,zeros(6,1); ...
        c.gravity*h*[0,1,0,1],0; c.gravity*h^2*[0,1.5,0,0.5],-1];
    rhs = [slack+prior;slack-prior;cap-c.initialSpeed-c.velocityRadius-bound.speedMps; ...
        -c.positionRadius-2*h*(d+c.velocityRadius)-bound.positionM-c.margin];
    % The two copies of the shared node coincide at zero slack.
    advance = c.gravity*h^2*[0,0,0,0;0,0.5,0,0;0,1.5,0,0.5];
    gapLoss = c.positionRadius+(0:2)'*h*(d+c.velocityRadius) ...
        +[0;bound.firstPositionM;bound.positionM]+c.margin+c.gravity*h^2/8;
    rows = [rows;advance,-ones(3,1)];
    rhs = [rhs;-gapLoss];
    reserve = [0;0;correction];
    options = optimoptions('linprog','Display','none');
    [~,gap,status] = linprog([0;0;0;0;1],rows,rhs,[],[], ...
        [c.commandMin(:)+reserve;0],[c.commandMax(:)-reserve;1],options);
    if status == -2
        gap = Inf;
    else
        assert(status == 1);
    end
end
