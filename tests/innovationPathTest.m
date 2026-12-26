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
    end
end
