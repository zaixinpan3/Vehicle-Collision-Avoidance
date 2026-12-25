classdef jointSynthesisTest < matlab.unittest.TestCase
    % Direct solution of the gain LMIs and the fresh-frame lower bound.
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
        function generalRowsMatchConstrainedProgram(testCase)
            stream = RandStream('mt19937ar','Seed',83);
            p = struct('initial',eye(6),'lambda',0.95,'terminal',eye(6), ...
                'floor',1e-5,'ceiling',100);
            for i = 1:3
                p.A(:,:,i) = eye(6)+0.1*randn(stream,6);
                p.G(:,:,i) = randn(stream,6,2);
                p.W(:,:,i) = 0.1*i*eye(6);
                rows = randn(stream,10,8);
                p.Q(:,:,i) = rows'*rows/10+eye(8);
            end
            p.G(:,2,2) = p.G(:,1,2);
            direct = designJointTube(p);
            reference = designJointTube(p,true);
            testCase.verifyEqual(direct.method,"Riccati");
            testCase.verifyEqual(direct.objective,direct.lowerBound,'AbsTol',1e-10);
            testCase.verifyEqual(direct.objective,reference.objective,'RelTol',1e-6);
            testCase.verifyGreaterThanOrEqual(direct.propagationReserve,-1e-12);
            p.W = 2*p.W;
            other = designJointTube(p);
            testCase.verifyEqual(other.K,direct.K);
            testCase.verifyGreaterThan(other.objective,direct.objective);
        end

        function activeEigenvalueFloorRequiresSdp(testCase)
            p = smallProblem();
            p.floor = 0.2;
            d = designJointTube(p);
            testCase.verifyEqual(d.method,"SDP");
            testCase.verifyFalse(d.candidateFeasible);
            testCase.verifyEqual(d.X(:,:,2),p.floor*eye(2),'AbsTol',1e-7);
            testCase.verifyGreaterThan(d.objective,d.lowerBound);
        end

        function singularInputBlockRequiresSdp(testCase)
            p = smallProblem();
            p.Q(3,3) = 0;
            d = designJointTube(p);
            testCase.verifyEqual(d.method,"SDP");
            testCase.verifyFalse(d.candidateFeasible);
            testCase.verifyEqual(d.objective,2+2*(0.01+0.01/p.lambda),'AbsTol',1e-7);
        end

        function upperAndLowerBoundsScreenOnlyDominatedFrames(testCase)
            % Exactly representable tie at a positive slack, in m.
            f = struct('marginM',0.25,'supportM',5,'holdS',0.5, ...
                'accelerationMps2',8,'projectionM',5,'lowerGuardM',0);
            plan = struct('slackM',0.25,'upperM',0.25);
            [chosen,ran,lower] = selectPcbfFrame(plan,f,@() error('Unnecessary solve.'));
            testCase.verifyFalse(ran);
            testCase.verifyEqual(lower,plan.slackM);
            testCase.verifyEqual(chosen,plan);
            f.lowerGuardM = 0.01;
            [~,ran] = selectPcbfFrame(plan,f,@() struct('slackM',Inf));
            testCase.verifyTrue(ran);
            f.projectionM = 6;
            [chosen,ran,lower] = selectPcbfFrame(plan,f,@() struct('slackM',0.125));
            testCase.verifyTrue(ran);
            testCase.verifyEqual(lower,0);
            testCase.verifyEqual(chosen.slackM,0.125);
        end

        function vehiclePassesLimitsAndMatchesBothSolves(testCase)
            c = innovationTubeConfig(true);
            for distanceM = [0,0.10]
                c.rangeM = c.support+0.10+distanceM;
                r = verifyInnovationTube(c,true);
                testCase.verifyEqual(r.design.method,"Riccati");
                testCase.verifyGreaterThan(r.minimumEigenvalue,0);
                testCase.verifyGreaterThanOrEqual(r.design.minimum,c.shapeFloor);
                testCase.verifyLessThanOrEqual(r.design.maximum,c.shapeCeiling);
                testCase.verifyGreaterThanOrEqual(r.first.lastProjectionM,c.margin+c.terminalSupportM);
                trial = r.frames;
                testCase.verifyEqual(trial.solvedFresh,repmat(distanceM==0,2,1));
                testCase.verifyEqual(trial.chosenM,min(trial.inheritedM,trial.freshM),'AbsTol',1e-7);
                testCase.verifyLessThanOrEqual(trial.lowerM,trial.freshM+1e-7);
            end
        end
    end
end

function p = smallProblem()
    p = struct('initial',eye(2),'A',0.1*eye(2),'G',zeros(2,1),'W',0.01*eye(2), ...
        'lambda',0.9,'terminal',eye(2),'Q',eye(3),'floor',1e-5,'ceiling',10);
end
