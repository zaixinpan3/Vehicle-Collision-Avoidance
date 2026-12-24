classdef lmiTrackingTest < matlab.unittest.TestCase
    % Algebra and independent admission checks for the tracking example.
    properties
        region
        replay
        models
        history
    end

    methods (TestClassSetup)
        function loadExample(testCase)
            root = fileparts(fileparts(mfilename('fullpath')));
            for folder = ["src/config","src/controller","scripts"]
                testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root,folder)));
            end
            for folder = ["YALMIP","sedumi"]
                location = fullfile(root,"solver",folder);
                if isfolder(location)
                    testCase.applyFixture(matlab.unittest.fixtures.PathFixture( ...
                        location,'IncludingSubfolders',true));
                end
            end
            [testCase.region,testCase.replay,testCase.models,testCase.history] = ...
                verifyLmiTracking();
        end
    end

    methods (Test)
        function firstCommandHasNoCorrection(testCase)
            c = lmiTrackingConfig();
            first = testCase.models(1);
            testCase.verifyEqual(first.K,zeros(2,6));
            testCase.verifyEqual(first.F,first.A);
            testCase.verifyEqual(first.support(eye(6)),first.box+ ...
                c.gyroError*abs(first.A(:,6)),'AbsTol',1e-13);
        end

        function gainReducesDirectionalCost(testCase)
            c = lmiTrackingConfig();
            first = testCase.models(1);
            second = testCase.models(2);
            correction = first.support(second.K)+second.readout(second.K);
            weighted = c.weights'*[second.support(eye(6));correction];
            move = c.movePenalty*norm(second.K,'fro')^2;
            testCase.verifyEqual(testCase.history(2,:),[weighted,move,2],'AbsTol',1e-12);
            testCase.verifyGreaterThan(move,0);
            testCase.verifyLessThan(weighted+move,testCase.history(1,1));
        end

        function updatesRecomputeTheProductOfGains(testCase)
            % With one initial interval the final support is
            % abs((1+K2)*(1+K3)). Each active step stays on the positive
            % branch and subtracts half the other factor from its gain.
            d.initial = 1;
            d.blocks = 1;
            d.weights = 1;
            d.A = {1,1,1};
            d.G = {1,1,1};
            d.disturbance = {0,0,0};
            d.readout = {0,0,0};
            d.stateRows = {0,0,0,1};
            d.inputRows = {0,0,0};
            [gains,updates] = designDirectionalGains(d,[2,3,2],1);
            testCase.verifyEqual([gains{:}],[0,-0.875,-0.25],'AbsTol',1e-4);
            testCase.verifyEqual(updates(:,1),[1;0.5;0.375;0.09375],'AbsTol',1e-4);
            testCase.verifyLessThan(diff(updates(:,1))+updates(2:end,2),0);
        end

        function repeatedUpdatesHandleRankLossAndSharedNoise(testCase)
            % A single unit disk enters both the state and the readouts.
            d.initial = [1,0];
            d.blocks = 2;
            d.A = {1,1,1};
            d.G = {1,0,1};
            d.disturbance = {zeros(1,2),zeros(1,2),zeros(1,2)};
            d.readout = {zeros(1,2),[0,0.1],[0,0.1]};
            d.stateRows = {zeros(2,1),zeros(2,1),zeros(2,1),[1;0]};
            d.inputRows = {zeros(2,1),[0;0.1],[0;0.1]};
            d.weights = ones(2,1);
            [gains,updates] = designDirectionalGains(d,[2,3,2],0.2);
            testCase.verifyEqual(gains{1},0);
            % The second actuator has no state effect. It still enters
            % the sum of corrections. Its last update offsets the third
            % correction until the quadratic penalty balances that saving.
            step = 0.1*norm([1,0.1])/(2*0.2);
            testCase.verifyEqual(gains{2},min(-gains{3},step),'AbsTol',1e-4);
            testCase.verifyLessThan(gains{3},0);
            testCase.verifyLessThanOrEqual(diff(updates(:,1))+updates(2:end,2),1e-7);
            last = d.initial+gains{3}*[1,0.1];
            effort = (gains{2}+gains{3})*[1,0.1];
            testCase.verifyEqual(updates(end,1),norm(last)+0.1*norm(effort),'AbsTol',1e-10);
        end

        function supportsMatchExplicitErrorMap(testCase)
            original = rng(1234,'twister');
            testCase.addTeardown(@rng,original);
            rows = [eye(6);randn(1000,6)];
            c = lmiTrackingConfig();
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
            c = lmiTrackingConfig();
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
            testCase.verifyLessThanOrEqual(max(data.peakSteerCorrectionRad), ...
                testCase.region.steeringRad+1e-12);
            testCase.verifyLessThanOrEqual(max(data.peakRatioCorrection), ...
                testCase.region.forceRatio+1e-12);
            testCase.verifyGreaterThan(min(data.peakRatioCorrection),0);
        end
    end
end

function gap = clearanceLP(bound,d)
    % Impose zero slack on each hold and the terminal speed and gap faces.
    % Variables are the two [steering; ratio] pairs and the initial gap.
    c = lmiTrackingConfig();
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
