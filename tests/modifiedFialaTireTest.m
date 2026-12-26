classdef modifiedFialaTireTest < matlab.unittest.TestCase
    %modifiedFialaTireTest Combined force limits at full tire utilization.

    methods (TestClassSetup)
        function addModelPaths(testCase)
            root = fileparts(fileparts(mfilename("fullpath")));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root, "src","config")));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root, "src","controller")));
        end
    end

    methods (Test)
        function nonlinearCombinedForcesStayInsideThePhysicalCircle(testCase)
            cfg = collisionAvoidanceControllerConfig();
            tire = nonlinearBicycleModel.tireParameters(cfg);
            for ratio = linspace(-1,1,21)
                for angle = linspace(-0.6,0.6,41)
                    force = nonlinearBicycleModel.tireForces([angle;-angle],ratio,cfg);
                    utilization = ratio^2+(force./tire.longitudinalForceScale).^2;
                    testCase.verifyLessThanOrEqual(utilization,ones(2,1)+1e-14);
                end
            end
        end

        function fullBrakingAndThrottleHaveZeroLateralForce(testCase)
            cfg = collisionAvoidanceControllerConfig();
            braking = nonlinearBicycleModel.tireForces([0; -0.1], -1.0, cfg);
            throttle = nonlinearBicycleModel.tireForces([0.1; -0.1], 1.0, cfg);
            testCase.verifyEqual([braking, throttle], zeros(2, 2), AbsTol=0.0);
            testCase.verifyError(@() localEndpointTangent(cfg), ...
                "collisionAvoidanceController:singularTireLinearization");
        end
    end
end

function localEndpointTangent(cfg)
    [~,~]=nonlinearBicycleModel.tireForces([0.02;0.02],1,cfg);
end
