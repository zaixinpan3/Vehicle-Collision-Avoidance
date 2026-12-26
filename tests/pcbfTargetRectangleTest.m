classdef pcbfTargetRectangleTest < matlab.unittest.TestCase
    % Reject stale footprint bounds before solving.
    methods (TestClassSetup)
        function setupPaths(testCase)
            root = fileparts(fileparts(mfilename('fullpath')));
            for folder = ["scripts","src/config","src/controller"]
                testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root,folder)));
            end
        end
    end

    methods (Test)
        function staleAllowancesRejectALargerTarget(testCase)
            c = innovationTubeConfig(true);
            c.targetLengthM = 6;
            testCase.verifyError(@() verifyInnovationTube(c),'jointTube:footprint');
            c.support = 8;
            testCase.verifyError(@() verifyInnovationTube(c),'jointTube:footprint');
        end
    end
end
