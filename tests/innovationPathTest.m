classdef innovationPathTest < matlab.unittest.TestCase
    % Independent checks of the innovation allocation and retained projections.
    methods (TestClassSetup)
        function setupPaths(testCase)
            root = fileparts(fileparts(mfilename('fullpath')));
            for folder = ["scripts","src/config","src/controller"]
                testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root,folder)));
            end
            for folder = ["YALMIP","sedumi"]
                location = fullfile(root,"solver",folder);
                if isfolder(location)
                    testCase.applyFixture(matlab.unittest.fixtures.PathFixture( ...
                        location,'IncludingSubfolders',true));
                end
            end
        end
    end

    methods (Test)
        function currentSingleHoldAndZeroSupply(testCase)
            testCase.verifyEqual(innovationPathBudget(4,0.8,9,4),8);
            testCase.verifyEqual(innovationPathBudget([3;4],0.75,1,4),10);
            c = [1;0;2;3;4];
            expected = sqrt(0.5*3*(1+0.5^2*4+0.5^3*25));
            testCase.verifyEqual(innovationPathBudget(c,0.5,0,3),expected,'AbsTol',1e-14);
            testCase.verifyEqual(innovationPathBudget(c,0.5,0,0),0);
        end

        function laterEnergyCannotBeSpentEarly(testCase)
            % The first constraint binds. Pooling the two budgets would
            % incorrectly let the first innovation use the second supply.
            first = innovationPathBudget([4;0;1],0.5,1,0);
            testCase.verifyEqual(first,5,'AbsTol',1e-14);
            testCase.verifyLessThan(first,sqrt(3*(16+0.5)));
            % A zero prefix followed by a large weight forces repeated merges.
            last = innovationPathBudget([0;0;0;3;4],0.5,1,0);
            testCase.verifyEqual(last,5*sqrt(1+0.5+0.25+0.125),'AbsTol',1e-14);
            tied = innovationPathBudget([2;2;0;2],1,1,0);
            testCase.verifyEqual(tied,6,'AbsTol',1e-14);
            long = innovationPathBudget([zeros(2000,1);1],0.5,1,0);
            testCase.verifyEqual(long,sqrt(2),'AbsTol',1e-11);
        end

        function stackMatchesOriginalConicBudgets(testCase)
            stream = RandStream('mt19937ar','Seed',713);
            settings = sdpsettings('solver','sedumi','verbose',0);
            for n = [2,3,4,6,8,12]
                c = 0.1+rand(stream,n+1,1);
                decay = 0.45+0.5*rand(stream);
                source = 0.1+rand(stream);
                initial = rand(stream);
                % Directly impose each x^2 <= available via a Lorentz cone.
                x = sdpvar(n+1,1);
                levels = [initial;sdpvar(n,1)];
                available = [decay*levels(1:n)+source-levels(2:end);levels(end)];
                constraints = [x>=0,levels(2:end)>=0];
                for i = 1:n+1
                    constraints = [constraints,cone([2*x(i);available(i)-1], ...
                        available(i)+1)]; %#ok<AGROW>
                end
                status = optimize(constraints,-c'*x,settings);
                testCase.assertEqual(status.problem,0,status.info);
                bound = innovationPathBudget(c,decay,source,initial);
                testCase.verifyEqual(bound,value(c'*x),'AbsTol',2e-7);
            end
        end

        function everyRealizedPrefixImprovesBothSigns(testCase)
            stream = RandStream('mt19937ar','Seed',170);
            o = struct('decay',0.8,'source',0.2,'correction',randn(stream,6,3)/5);
            n = 12;
            level = zeros(1,n+1);
            level(1) = 0.4;
            errors = randn(stream,6,n+1);
            stages = repmat(struct('A',[],'G',[],'K',[],'support',[]),1,n);
            for i = 1:n
                stages(i).A = 0.6*eye(6)+randn(stream,6)/6;
                stages(i).G = randn(stream,6,2)/5;
                stages(i).K = randn(stream,2,6)/5;
                box = rand(stream,6,1)/20;
                stages(i).support = @(rows) abs(rows)*box;
                available = level(i)*o.decay+o.source;
                level(i+1) = rand(stream)*available;
                v = randn(stream,3,1);
                v = v*sqrt(available-level(i+1))/norm(v);
                f = stages(i).A+stages(i).G*stages(i).K;
                errors(:,i+1) = f*errors(:,i)+o.correction*v+box.*sign(randn(stream,6,1));
            end
            rows = randn(stream,16,6);
            variance = rand(stream,16,1);
            for j = 2:n+1
                oldCenter = zeros(16,1);
                previous = Inf(16,1);
                for m = 1:j
                    [r,loss] = innovationPathProjection(stages(m:j-1),o,level(m),rows,variance);
                    % Compare the two affine centers directly for both signs.
                    change = abs(r*errors(:,m)-oldCenter)+loss-previous;
                    testCase.verifyLessThanOrEqual(max(change),1e-12);
                    previous = loss;
                    oldCenter = r*errors(:,m);
                end
                testCase.verifyEqual(oldCenter,rows*errors(:,j),'AbsTol',1e-13);
                testCase.verifyEqual(loss,sqrt(variance*level(j)),'AbsTol',1e-13);
            end
        end

        function terminalProjectionUsesTheFullPath(testCase)
            config = innovationTubeConfig(true);
            data = verifyInnovationTube(config);
            p = data.first;
            f = @(s) s.A+s.G*s.K;
            center = p.z(:,3)-f(data.stages(2))*f(data.stages(1))*p.z(:,1);
            testCase.verifyEqual(p.pathCenter(:,2),center(1:4),'AbsTol',1e-11);
            gyroM = 2*config.h*config.gyroError*config.rangeLimitM;
            expectedM = config.rangeM+2*config.h*(config.targetMps-config.initialSpeed) ...
                -center(1)-p.pathLoss(1,2)-gyroM;
            testCase.verifyEqual(p.lastProjectionM,expectedM,'AbsTol',1e-11);
            testCase.verifyGreaterThan(min(p.tubeGain(:,2)),0);
            shifts = data.checks(data.checks.stage==2,:);
            testCase.verifyGreaterThan(min(shifts.shiftPositionGainM),0);
            testCase.verifyGreaterThan(min(shifts.shiftSpeedGainMps),0);
        end
    end
end
