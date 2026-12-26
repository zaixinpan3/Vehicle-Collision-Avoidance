classdef controllerInputGeometryTest < matlab.unittest.TestCase
    methods (TestClassSetup)
        function prepare(testCase)
            root=fileparts(fileparts(mfilename('fullpath')));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root,'src','controller')));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root,'src','config')));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root,'src','estimator')));
        end
    end
    methods (Test)
        function multipleTargetsAreRejected(testCase)
            [ego,road,cfg,target]=localFixture();
            testCase.verifyError(@()readControllerInputs(ego,[target,target],road,cfg), ...
                'MATLAB:readControllerInputs:expectedScalar');
        end

        function aTargetRectangleNeedsAnExplicitBodyHeading(testCase)
            [ego,road,cfg,target]=localFixture();target=rmfield(target,'targetYawInertial');
            [~,~,~,obs]=readControllerInputs(ego,target,road,cfg);
            testCase.verifyError(@()predictiveSafetyGeometry.target(obs,target,cfg), ...
                'collisionAvoidanceController:missingBodyHeading');
        end

        function inconsistentVelocityAndSideslipAreRejected(testCase)
            [ego,road,cfg,target]=localFixture();target.targetSideslip=.2;
            [~,~,~,obs]=readControllerInputs(ego,target,road,cfg);
            testCase.verifyError(@()predictiveSafetyGeometry.target(obs,target,cfg), ...
                'collisionAvoidanceController:inconsistentTargetMotion');
        end
    end
end

function [ego,road,cfg,target]=localFixture()
    cfg=collisionAvoidanceControllerConfig();
    ego=struct('position',[0;0],'yaw',0,'speed',8);
    road=struct('centerline',[-100,0;1000,0],'lateralClearance',[4;4]);
    target=struct('targetPositionInertial',[20;1],'targetVelocityInertial',6*[cos(.38);sin(.38)], ...
        'targetYawInertial',.3);
end
