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
        function energyIdentityAtEveryInputRank(testCase)
            original = rng(20261224,'twister');
            testCase.addTeardown(@rng,original);
            residuals = arrayfun(@identityResidual,mod(0:299,3));
            testCase.verifyLessThan(max(residuals),1e-12);
        end

        function stateNormAloneCanUnderestimateTracking(testCase)
            % Scalar A = G = Pnext = Q = R = 1, e = 1 and eta = -1/2.
            [k,p,stateRate] = predictiveSafetyGeometry.incrementalFeedback(1,1,1,1,1);
            actual = (1+k*(1-0.5))^2;
            betaSquared = 2*(0.5*k)^2;
            testCase.verifyGreaterThan(actual,stateRate^2*p+betaSquared);
            testCase.verifyEqual(actual+(0.5*k)^2,p-1+betaSquared,'AbsTol',1e-13);
        end

        function fixedGainFamily(testCase)
            c = [0.5,1,1.5,1.9];
            [rate,ratio,exact] = arrayfun(@longitudinalBounds,c);
            testCase.verifyEqual(rate,sqrt((2-c)./(2+c)),'AbsTol',1e-12);
            testCase.verifyEqual(ratio,sqrt(1+rate.^(-2)),'AbsTol',1e-12);
            testCase.verifyEqual(exact,ones(size(c)),'AbsTol',1e-12);
        end

        function directionalDominance(testCase)
            original = rng(20261225,'twister');
            testCase.addTeardown(@rng,original);
            rows = [eye(6);randn(1000,6)];
            excess = arrayfun(@(m) max(m.direct(rows)- ...
                m.radius*vecnorm(rows/chol(m.next),2,2)),testCase.models);
            testCase.verifyLessThanOrEqual(excess,[1e-12,1e-12]);
            testCase.verifyEqual(testCase.region.positionM,[0.0725337095;0.0299089230], ...
                'AbsTol',1e-9);
            testCase.verifyEqual(testCase.region.speedMps,[0.2417790316;0.1139565061], ...
                'AbsTol',1e-9);
        end

        function feasibleRegionMatchesLinearPrograms(testCase)
            bounds = testCase.region;
            grid = [0,0.1,0.13,0.132,0.2,0.26,0.263,0.30];
            expected = bounds.interceptM+0.06*grid;
            expected(grid > bounds.closingMaxMps) = Inf;
            gaps = arrayfun(@(d) clearanceLP(bounds(1,:),d),grid);
            direct = arrayfun(@(d) clearanceLP(bounds(2,:),d),grid);
            testCase.verifyEqual([gaps;direct],expected,'AbsTol',1e-8);
            testCase.verifyEqual(bounds.closingMaxMps,[0.131676595;0.262094009],'AbsTol',1e-9);
        end

        function nonlinearHoldsWithSaturation(testCase)
            data = testCase.replay;
            testCase.verifyEqual(height(data),32);
            testCase.verifyGreaterThan(min(data.minGapM),0.10);
            testCase.verifyLessThanOrEqual(max(data.peakSteerStepRad),0.10);
            testCase.verifyLessThanOrEqual(max(data.peakRatioStep),0.55);
            testCase.verifyEqual(data.frontUtilization,ones(32,1),'AbsTol',1e-12);
            testCase.verifyLessThan(max(data.peakEnergyFraction),1);
            testCase.verifyLessThan(max(data.finalEnergySpeedMps),5.8);
            testCase.verifyGreaterThan(min(data.peakSteerCorrectionRad),0);
            testCase.verifyGreaterThan(min(data.peakRatioCorrection),0);
        end
    end
end

function residual = identityResidual(inputRank)
    a = randn(6);
    g = randn(6,inputRank)*randn(inputRank,2);
    next = eye(6)+a'*a;
    q = diag(1:6);
    r = [2,0.2;0.2,1];
    [k,p] = predictiveSafetyGeometry.incrementalFeedback(a,g,next,q,r);
    e = randn(6,1);
    eta = randn(6,1);
    u = k*(e+eta);
    left = norm(chol(next)*(a*e+g*u))^2+u'*r*u;
    right = e'*(p-q)*e+norm(chol(r+g'*next*g)*k*eta)^2;
    residual = abs(left-right)/max(1,abs(right));
end

function [rho,ratio,exact] = longitudinalBounds(c)
    a = [1,1;0,1];
    g = [0.5;1];
    p = [4,c;c,1];
    k = -(g'*p*g)\(g'*p*a);
    rho = norm(chol(p)*(a+g*k)/chol(p));
    % Box half widths 0.5 m and 1 m/s give a 1 m position margin.
    exact = abs([1,0]*g*k)*[0.5;1];
    ratio = norm(chol(p)*g)*abs(k)*[0.5;1]*norm([1,0]/chol(p))/exact;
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
        -c.positionRadius-2*h*(d+c.velocityRadius)-bound.positionM-c.margin-c.lateralBound/c.decay];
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
