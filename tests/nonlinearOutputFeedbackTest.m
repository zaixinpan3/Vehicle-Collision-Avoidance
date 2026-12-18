classdef nonlinearOutputFeedbackTest < matlab.unittest.TestCase
    properties (TestParameter)
        speed = {.04, 1.5, 3.3, 8, 25}
        braking = {-1, -.6, 0, .5, 1}
    end
    methods (TestClassSetup)
        function loadSolver(testCase)
            root=fileparts(fileparts(mfilename('fullpath')));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root,'src','controller')));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root,'src','config')));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root,'scripts')));
            setupJointNlpSolver;
            testCase.addTeardown(@()clear('solvePredictiveControl'));
        end
    end
    methods (Test)
        function symbolicFlowMatchesTheDeclaredPlantAcrossModes(testCase,speed,braking)
            cfg=collisionAvoidanceControllerConfig();
            scales=[.95;1.02;.99;1.005];physical=cfg;
            physical.tire.corneringStiffness=physical.tire.corneringStiffness.*scales(1:2);
            physical.tire.frictionCoefficient=physical.tire.frictionCoefficient.*scales(3:4);
            x=[2;-1;.2;speed;.03;.02];u=[.02;braking];
            sx=casadi.SX.sym('x',6);su=casadi.SX.sym('u',2);
            flow=casadi.Function('flow',{sx,su},{nonlinearBicycleModel.symbolicSensorFlow(sx,su,scales,cfg,.025,true)});
            testCase.verifyEqual(full(flow(x,u)),nonlinearBicycleModel.sensorFlow(x,u,physical,.025,true),AbsTol=1e-10);
        end
        function automaticDerivativesMatchTheExistingAnalyticModel(testCase)
            cfg=collisionAvoidanceControllerConfig();x=[2;-1;.2;8;.1;.02];u=[.02;-.4];
            sx=casadi.SX.sym('x',6);su=casadi.SX.sym('u',2);
            f=nonlinearBicycleModel.symbolicDerivative(sx,su,ones(4,1),cfg);
            tangent=casadi.Function('tangent',{sx,su},{jacobian(f,[sx;su])});
            [a,b]=nonlinearBicycleModel.jacobian(x,u,cfg);
            testCase.verifyEqual(full(tangent(x,u)),[a,b],AbsTol=1e-9);
        end
        function wheelFrameVelocityRetainsTheClippedFialaForce(testCase)
            cfg=collisionAvoidanceControllerConfig();car=cfg.vehicle;
            sx=casadi.SX.sym('x',6);su=casadi.SX.sym('u',2);
            f=casadi.Function('force_probe',{sx,su},{nonlinearBicycleModel.symbolicDerivative(sx,su,ones(4,1),cfg)});
            tire=nonlinearBicycleModel.tireParameters(cfg);
            speed=8;yaw=.1;brake=.2;
            for steering=[-.5,.5]
                for along=[-1,0,1,7.9]
                    lateral=(along-speed*cos(steering))/sin(steering);
                    vy=lateral-car.lf*yaw;
                    slip=atan2([lateral;vy-car.lr*yaw],speed)-[steering;0];
                    slip=max(-pi/2+1e-6,min(pi/2-1e-6,slip));
                    tireForce=nonlinearBicycleModel.tireForces(slip,brake,cfg);
                    front=brake*tire.longitudinalForceScale(1)*sin(steering)+tireForce(1)*cos(steering);
                    dx=full(f([0;0;0;speed;vy;yaw],[steering;brake]));
                    testCase.verifyEqual([car.m*(dx(5)+speed*yaw);car.Iz*dx(6)], ...
                        [front+tireForce(2);car.lf*front-car.lr*tireForce(2)],AbsTol=1e-9);
                end
            end
        end
        function neutralContinuationMatchesTheHeldFlowAndItsStateJacobian(testCase)
            cfg=collisionAvoidanceControllerConfig();K=cfg.outputFeedback.validationSubsteps;
            graphs=solvePredictiveControl("outputFeedback",struct('operation',"predictionKernels",'cfg',cfg));
            p=[.97;1.02;.99;1.01];u=zeros(2,1);
            for speed=[.01,3.3,8]
                root=[5;-3;.7;speed;.02;-.01];
                [ends,dense,J]=graphs.neutralRollout(root,p);
                ends=full(ends);dense=full(dense);J=full(J);
                count=size(ends,2);
                [expectedDense,expectedEnds]=graphs.rollout(root,zeros(2,count),p,ones(1,count));
                testCase.verifyEqual(dense,full(expectedDense),AbsTol=2e-10);
                testCase.verifyEqual(ends,full(expectedEnds),AbsTol=2e-10);
                starts=[root,full(expectedEnds(:,1:end-1))];
                [expected,~]=graphs.exactTangent(starts,repmat(u,1,count),repmat(p,1,count),K*ones(1,count));
                expected=reshape(full(expected),6,8,count);
                testCase.verifyEqual(J,reshape(expected(:,1:6,:),6,[]),AbsTol=2e-10);
            end
        end
    end
end
