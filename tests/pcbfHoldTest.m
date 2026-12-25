classdef pcbfHoldTest < matlab.unittest.TestCase
    % Scalar interpolation, the control cone and fresh-frame screening.
    properties (TestParameter)
        % Left and right margins (m), M*h^2/2 (m), weight, optimal slack (m).
        holdData = struct( ...
            'affine',[-0.25,0.25,0,0.5,0.5], ...
            'midpoint',[0,0,1,1,0.25], ...
            'interior',[-0.25,0.25,1,0.5,0.625], ...
            'leftTangent',[-0.25,0.75,1,1,0.25], ...
            'rightMinimum',[1,-0.5,1,0.5,1], ...
            'strictlyFeasible',[0.5,0.5,1,1,0]);
    end

    methods (TestClassSetup)
        function setupPaths(testCase)
            root = fileparts(fileparts(mfilename('fullpath')));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root,'scripts')));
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
        function coneRecoversWeightedShortfall(testCase,holdData)
            slackM = sdpvar(1);
            marginsM = holdData(1:2)+holdData(4)*slackM;
            constraints = pcbfHoldCone(marginsM(1),marginsM(2),holdData(3));
            status = optimize([slackM>=0,constraints],slackM, ...
                sdpsettings('solver','sedumi','verbose',0));
            testCase.assertEqual(status.problem,0,status.info);
            testCase.verifyEqual(value(slackM),holdData(5),'AbsTol',1e-7);
        end

        function lossVanishesAtBothTangencies(testCase)
            deltaM = [-2,-1,-0.5,0,0.5,1,2];
            [gapM,lossM] = pcbfHoldClearance(5,5+deltaM,4,1);
            testCase.verifyEqual(lossM,[0,0,1/16,1/4,1/16,0,0]);
            testCase.verifyEqual(gapM,1+min(0,deltaM)-lossM);
            [affineM,zeroM] = pcbfHoldClearance(5,5+deltaM,4,0);
            testCase.verifyEqual(zeroM,zeros(size(deltaM)));
            testCase.verifyEqual(affineM,1+min(0,deltaM));
        end

        function sharpCurveAndEndpointOrder(testCase)
            stream = RandStream('mt19937ar','Seed',624);
            leftM = randn(stream,10000,1);
            rightM = randn(stream,10000,1);
            supportM = 0.6;
            curvatureM = 1.5;
            s = min(1,max(0,0.5+(leftM-rightM)/(2*curvatureM)));
            exactM = (1-s).*leftM+s.*rightM-curvatureM*s.*(1-s)-supportM;
            gapM = pcbfHoldClearance(leftM,rightM,supportM,curvatureM);
            oldM = min(leftM,rightM)-supportM-curvatureM/4;
            shiftedM = pcbfHoldClearance(leftM+rand(stream,size(leftM)), ...
                rightM+rand(stream,size(rightM)),supportM,curvatureM);
            testCase.verifyEqual(gapM,exactM,'AbsTol',2e-15);
            testCase.verifyGreaterThanOrEqual(min(gapM-oldM),-1e-15);
            testCase.verifyGreaterThanOrEqual(min(shiftedM-gapM),-1e-15);
            testCase.verifyEqual(pcbfHoldClearance(rightM,leftM,supportM,curvatureM),gapM);
        end

        function currentEndpointCannotChargeAnInteriorLoss(testCase)
            % C = 1 m. The right projection can reach 6 m, so the worst
            % instant is the left endpoint. Charging C/4 would skip a win.
            fresh = struct('projectionM',5,'supportM',5,'marginM',0.25, ...
                'holdS',0.5,'accelerationMps2',8,'lowerGuardM',0);
            old = struct('upperM',0.375,'slackM',0.375);
            gapM = pcbfHoldClearance(5,6,5,1);
            [chosen,solved,lowerM] = selectPcbfFrame(old,fresh, ...
                @() struct('slackM',fresh.marginM-gapM));
            testCase.verifyTrue(solved);
            testCase.verifyEqual(lowerM,0.25);
            testCase.verifyEqual(chosen.slackM,lowerM);
            testCase.verifyLessThan(chosen.slackM,old.slackM);
        end
    end
end
