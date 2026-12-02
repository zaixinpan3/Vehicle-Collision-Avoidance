classdef nrmmNativeKernelTest < matlab.unittest.TestCase
    properties (TestParameter)
        informative = struct('headingCorrection',true,'gyroOnly',false)
    end
    methods (TestClassSetup)
        function addPaths(testCase)
            root = fileparts(fileparts(mfilename("fullpath")));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root,"estimator")));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root,"config")));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root,"controller")));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root,"solver","nrmm")));
        end
    end
    methods (Test)
        function blockMatchesConsecutiveRawReadings(testCase)
            testCase.assumeEqual(exist('nrmmEgoSensorBlockMex','file'),3);
            cfg=collisionAvoidanceControllerConfig();dt=cfg.outputFeedback.sensorPeriod;
            item=struct('ego',[0;0;0;8;0;0],'sensorBias',zeros(7,1));
            x=item.ego;u=zeros(2,1);time=0;
            sensor=@(x,u,t)struct('position',x(1:2),'yawRate',x(6),'time',t, ...
                'acceleration',localBodyAcceleration(x,u,cfg));
            [reference,~]=onlineNrmmTrackingRuntime("egoSample",[],sensor(x,u,time),u,item,cfg,x,true);
            actual=reference;
            for steer=[0,.018,-.022,0]
                u=[steer;.004];samples=repmat(sensor(x,u,time),1,4);
                for j=1:4
                    % Generate physically consistent consecutive measurements.
                    x=nonlinearBicycleModel.sample(x,u,cfg,[],dt);time=time+dt;
                    samples(j)=sensor(x,u,time);
                end
                [actual,block]=onlineNrmmTrackingRuntime("egoBlock",actual,samples,u,item.sensorBias);
                testCase.assertNotEmpty(block);
                for j=1:4
                    [reference,out]=onlineNrmmTrackingRuntime("egoSample",reference,samples(j),u,item,cfg,[],true,j==4);
                    testCase.verifyEqual(block.states(:,j),[out.egoPositionInertial;out.egoYaw;out.egoBodyVelocity;out.egoYawRate],AbsTol=1e-10);
                    testCase.verifyEqual(block.errors(:,j),out.controllerStateErrorBound,AbsTol=1e-9);
                    testCase.verifyEqual(block.increments(:,j),out.heldYawIncrement,AbsTol=1e-10);
                    limits=out.measuredHoldBounds;
                    testCase.verifyEqual(block.limits(:,j),[limits.acceleration;limits.bodyAccelerationRate;limits.yawAcceleration],AbsTol=1e-9);
                end
                testCase.verifyEqual(block.generator,out.controllerErrorBound.generator,AbsTol=1e-9);
                testCase.verifyEqual(actual.currentTime,reference.currentTime,AbsTol=1e-12);
                testCase.verifyEqual(actual.rollingMomentum.body,reference.rollingMomentum.body,AbsTol=1e-9);
                testCase.verifyEqual(actual.positionVelocity.generator,reference.positionVelocity.generator,AbsTol=1e-10);
                testCase.verifyEqual(actual.positionErrorBound.orientationSet.intervals,reference.positionErrorBound.orientationSet.intervals,AbsTol=1e-10);
            end
        end

        function compiledRollingBoundsPreserveMeasuredForceIntervals(testCase)
            testCase.assumeEqual(exist('nrmmRollingMomentumMex','file'),3);
            testCase.assumeEqual(exist('nrmmRollingIntervalMex','file'),3);
            cfg=collisionAvoidanceControllerConfig();
            data=nrmmRollingBounds.calibration(cfg);
            limits=struct('acceleration',20,'bodyAccelerationRate',80,'yawAcceleration',10);
            u=[.04;-.15];dt=cfg.outputFeedback.sensorPeriod;
            for speed=[1,15]
                x=[0;0;0;speed;.03;.02];
                dx=nonlinearBicycleModel.derivative(x,u,cfg);
                accel=dx(4:5)+x(6)*[-x(5);x(4)];
                box=x(4:6)+[-.2,.2];
                args={box,x(6),x(6),.001,u,dt,limits,data,.05};
                expected=nrmmRollingBounds.interval(args{:});actual=nrmmRollingIntervalMex(args{:});
                testCase.verifyEqual(actual.acceleration,expected.acceleration,AbsTol=1e-12);
                testCase.verifyEqual(actual.yawAcceleration,expected.yawAcceleration,AbsTol=1e-12);
                prior=struct('time',0,'body',box,'tangent',0,'momentum',box(1,:));
                for hasPrior=[false,true]
                    args={prior,hasPrior,dt,box,true,u,accel,data,limits,.05};
                    expected=nrmmRollingBounds.momentum(args{:});actual=nrmmRollingMomentumMex(args{:});
                    testCase.verifyEqual(actual.body,expected.body,AbsTol=1e-12);
                    testCase.verifyEqual(actual.momentum,expected.momentum,AbsTol=1e-12);
                end
            end
        end

        function nativeIntegrationPreservesEveryAcceptedSubstep(testCase,informative)
            testCase.assumeEqual(exist("nrmmObserverIntegrationKernelV2Mex","file"),3, ...
                "Rebuild the optional observer kernel for the continuous vector yaw law.");
            domain = struct("speedMinimum",5,"speedMaximum",20,"scalarAccelerationMaximum",2, ...
                "yawRateMaximum",0.1,"accelerationNormBound",3,"sideslipMaximum",0.1, ...
                "rearAxleDistance",1.6,"relativePositionMaximum",50);
            design = struct("velocity",struct("gain",2.7),"position",struct("gain",2.7), ...
                "target",struct("innovationGains",[8;20;30],"domain",domain), ...
                "yaw",struct("correctionBandwidth",4,"courseModel", ...
                struct("rearAxleDistance",1.5,"sideslipDomainMaximum",0.12)));
            target = [28;0.8;-12;0.2;0.2;0.1];
            predictor = [27.95;0.82];
            state = [10;0.1;0.01;-0.02;0;0;target;predictor;-pi+0.01];
            measurement = struct("yawRate",0.04,"gnssVelocity",[-10.02;-0.12], ...
                "bodyAcceleration",[0.2;0.1],"radarDetectionAvailable",true, ...
                "correspondence",struct("rotationVector",double(informative)*[cos(pi-.01);sin(pi-.01)]), ...
                "lateralVelocity",NaN);
            [expected,expectedDerivatives] = nrmmObserverVectorField("integrate",state,measurement,design,0.0025,5);
            [actual,actualDerivatives] = nrmmObserverIntegrationKernelV2Mex(state,measurement,design,0.0025,5);
            testCase.verifyEqual(actual,expected,AbsTol=1e-10);
            testCase.verifyEqual(actualDerivatives,expectedDerivatives,AbsTol=1e-10);
            testCase.verifySize(actual,[15,6]);
            testCase.verifyLessThanOrEqual(max(abs(actual(end,:))),pi);
        end
    end
end

function a=localBodyAcceleration(x,u,cfg)
    dx=nonlinearBicycleModel.derivative(x,u,cfg);
    a=dx(4:5)+x(6)*[-x(5);x(4)];
end
