classdef pcbfHoldTest < matlab.unittest.TestCase
    % Continuous clearance and monotonicity in the endpoint bounds.
    methods (TestClassSetup)
        function setupPaths(testCase)
            root = fileparts(fileparts(mfilename('fullpath')));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root,'scripts')));
        end
    end

    methods (Test)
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
    end
end
