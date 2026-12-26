classdef innovationTubeTest < matlab.unittest.TestCase
    % Joint observation and feedback checks in the fixed prediction frame.
    properties
        data
        parameters
    end

    methods (TestClassSetup)
        function solveAndReplay(testCase)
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
            testCase.parameters = innovationTubeConfig();
            testCase.data = verifyInnovationTube();
        end
    end

    methods (Test)
        function gainsCertifyTheVehicleSupply(testCase)
            c = testCase.parameters;
            o = testCase.data.observer;
            testCase.verifyGreaterThan(testCase.data.minimumEigenvalue,0);
            for stage = testCase.data.stages
                map = [stage.A+stage.G*stage.K,o.correction,stage.E];
                upper = blkdiag(c.contraction*(stage.shape\eye(6)), ...
                    c.gamma*eye(6),c.supply*eye(6));
                slack = upper-map'*(stage.next\map);
                testCase.verifyGreaterThan(min(eig((slack+slack')/2)),0);
                testCase.verifyGreaterThan(norm(stage.K,'fro'),0);
                testCase.verifyGreaterThan(norm(stage.past,'fro'),0);
            end
        end
    end
end
