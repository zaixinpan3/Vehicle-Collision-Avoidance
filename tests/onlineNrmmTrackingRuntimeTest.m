classdef onlineNrmmTrackingRuntimeTest < matlab.unittest.TestCase
% onlineNrmmTrackingRuntimeTest Tests for the cascaded measured-input observer.
% The retained cascade is direct kinematic body velocity and the
% covariant third-order NRMM target observer. Inertial position is an output
% reconstruction stage. Consistent truth has nonzero ego jerk and angular
% acceleration; neither input derivative is required by the vector field.

    methods (TestClassSetup)
        function addProjectPaths(testCase)
            repoRoot = fileparts(fileparts(mfilename("fullpath")));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture( ...
                fullfile(repoRoot, "config")));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture( ...
                fullfile(repoRoot, "estimator"), IncludingSubfolders=true));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture( ...
                fullfile(repoRoot, "controller")));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture( ...
                fullfile(repoRoot, "scripts")));
        end
    end


    methods (Test)
        function movingTargetResolvesFromBoundedSlowPositionReturns(testCase)
            cfg=localPointTestConfiguration();track=[];
            velocity=[.6;.8];dt=cfg.outputFeedback.sensorPeriod;radius=.02;
            for k=0:48
                t=k*dt;
                point=[17;3]+t*velocity+radius*[cos(k);sin(k)];
                track=onlineNrmmTrackingRuntime("targetPoint",track,t,point,0,cfg,[],radius);
                testCase.verifyLessThanOrEqual(norm(track.velocityDisk(1:2)-velocity),track.velocityDisk(3)+1e-10);
            end
            testCase.verifyTrue(track.initialized);
            testCase.verifyFalse(track.restCompatible);
        end

        function absorbingClockBoundsEncloseTheWholeVelocityPolygon(testCase)
            root=[0;0;0;2;1;0;1.6;2.4;.95;0;0];
            limits=[-2,0;1,0];time=[0,.05,2,5];
            motion=struct('speed',[0;6],'clock',[0,2,6;0,1,-2]);
            [lo,hi,vlo,vhi]=predictiveSafetyGeometry.clockBounds(root,limits,motion,time);
            for i=0:10
                for j=0:10-i
                    va=motion.clock*[i;j;10-i-j]/10;root(4:5)=va;
                    [arc,v]=predictiveSafetyGeometry.targetArc(root,time);
                    testCase.verifyGreaterThanOrEqual(arc,lo-1e-12);
                    testCase.verifyLessThanOrEqual(arc,hi+1e-12);
                    testCase.verifyGreaterThanOrEqual(v,vlo-1e-12);
                    testCase.verifyLessThanOrEqual(v,vhi+1e-12);
                end
            end
            testCase.verifyLessThan(hi(end),6*time(end)+time(end)^2/2);
            motion.clock=[2;1];motion.speed=[2;2];limits(:,1)=1;
            [lo,hi]=predictiveSafetyGeometry.clockBounds(root,limits,motion,time);
            testCase.verifyEqual(hi,lo,AbsTol=1e-11);
        end

        function measuredChordRetainsCourseThroughAnAbsorbingStop(testCase)
            cfg=localPointTestConfiguration();dt=cfg.outputFeedback.sensorPeriod;
            for beta=[-.015,.015]
                q=[7;3;3.12;1.4;-4;beta;1.6;2.4;.95;0;0];track=[];
                for k=0:32
                    t=k*dt;state=predictiveSafetyGeometry.predictTarget(q,t);
                    radar=state(1:2)+.003*[cos(k);sin(k)];
                    track=onlineNrmmTrackingRuntime("targetPoint",track,t,radar,0,cfg,[],.003);
                    angleError=angle(exp(1i*(state(3)+beta-track.courseArc(1))));
                    testCase.verifyLessThanOrEqual(abs(angleError),track.courseArc(2)+1e-10);
                end
                testCase.verifyTrue(track.initialized);
                testCase.verifyTrue(track.restCompatible);
                testCase.verifyLessThan(track.courseArc(2),pi/2);
            end
        end

        function currentPositionVelocityStripsEncloseATurningTargetThroughRest(testCase)
            cfg=localPointTestConfiguration();dt=cfg.outputFeedback.sensorPeriod;
            q=[17;3;2.4;2.2;-3;-.018;1.6;2.4;.95;0;0];track=[];
            for k=[0:13,16:2:90]
                t=k*dt;state=predictiveSafetyGeometry.predictTarget(q,t);
                radius=.007;radar=state(1:2)+radius*[cos(k);sin(k)];
                track=onlineNrmmTrackingRuntime("targetPoint",track,t,radar,0,cfg,[],radius);
                velocity=state(4)*[cos(state(3)+state(6));sin(state(3)+state(6))];
                strips=track.motionStrips;
                projection=state(1:2)-velocity*strips.tau;
                testCase.verifyLessThanOrEqual(abs(projection-strips.center),strips.width+1e-9);
                testCase.verifyGreaterThanOrEqual(velocity,track.velocityBounds(:,1)-1e-9);
                testCase.verifyLessThanOrEqual(velocity,track.velocityBounds(:,2)+1e-9);
            end
            testCase.verifyEqual(state(4),0);
        end

        function brakingImuDistinguishesRestFromRollingWithUncertainSpeed(testCase)
            cfg=localPointTestConfiguration();dt=cfg.outputFeedback.sensorPeriod;
            x=zeros(6,1);member=struct('ego',x,'sensorBias',zeros(7,1));runtime=[];
            for j=0:6
                sample=struct('time',j*dt,'position',.01*[cos(j);sin(j)], ...
                    'acceleration',.01*[sin(j);cos(j)],'yawRate',0);
                [runtime,out]=onlineNrmmTrackingRuntime("egoSample",runtime,sample,[0;-.8],member,cfg,[]);
            end
            testCase.assertTrue(out.controllerErrorBound.available);
            box=runtime.rollingMomentum.body(1:2,:);
            testCase.verifyLessThanOrEqual(box(:,1),zeros(2,1));
            testCase.verifyGreaterThanOrEqual(box(:,2),zeros(2,1));
            testCase.verifyLessThan(max(abs(box),[],2),[.1;.01]);
        end

        function egoImuEnclosesLowSpeedSteeringTransient(testCase)
            cfg=localPointTestConfiguration();x=[0;0;0;2.25;-.4;-.25];u=[.6;.43];
            member=struct('ego',x,'sensorBias',zeros(7,1));runtime=[];controllerRuntime=[];
            for j=0:3
                initial=[];
                if j==0,initial=x;else
                    [~,xs]=ode45(@(~,z)nonlinearBicycleModel.derivative(z,u,cfg),[0,cfg.outputFeedback.sensorPeriod],x);
                    x=xs(end,:).';
                end
                dx=nonlinearBicycleModel.derivative(x,u,cfg);imu=dx(4:5)+x(6)*[-x(5);x(4)];
                if j==0,testCase.verifyGreaterThan(imu(2),9);end
                y=struct('time',j*cfg.outputFeedback.sensorPeriod,'position',x(1:2),'acceleration',imu,'yawRate',x(6));
                [runtime,out]=onlineNrmmTrackingRuntime("egoSample",runtime,y,u,member,cfg,initial);
                [controllerRuntime,control]=onlineNrmmTrackingRuntime("egoSample",controllerRuntime,y,u,member,cfg,initial,true);
                testCase.verifyEqual(control.egoPositionInertial,out.egoPositionInertial);
                testCase.verifyEqual([control.egoYaw;control.egoBodyVelocity;control.egoYawRate], ...
                    [out.egoYaw;out.egoBodyVelocity;out.egoYawRate]);
                testCase.verifyEqual(control.controllerStateErrorBound,out.controllerStateErrorBound);
                testCase.verifyEqual(control.controllerErrorBound.generator,out.controllerErrorBound.generator);
                testCase.verifyEqual(control.heldYawIncrement,out.heldYawIncrement);
                testCase.verifyEqual(control.measuredHoldBounds,out.measuredHoldBounds);
                testCase.assertTrue(out.controllerErrorBound.available);
                testCase.verifyLessThanOrEqual(abs(out.egoBodyVelocity-x(4:5)),out.controllerStateErrorBound(4:5)+1e-9);
            end
        end

        function gyroAndForceBoundsContainALargeLateralTransient(testCase)
            cfg=localPointTestConfiguration();dt=cfg.outputFeedback.sensorPeriod;
            x=[0;0;.4;2.3;-9;1.1];u=[0;0];
            member=struct('ego',x,'sensorBias',zeros(7,1));runtime=[];
            for k=0:5
                priorYaw=x(3);initial=[];
                if k==0,initial=x;else
                    [~,trajectory]=ode45(@(~,v)nonlinearBicycleModel.derivative(v,u,cfg), ...
                        [0,dt],x,odeset('RelTol',1e-10,'AbsTol',1e-12));
                    x=trajectory(end,:).';
                end
                f=nonlinearBicycleModel.derivative(x,u,cfg);
                y=struct('time',k*dt,'position',x(1:2),'yawRate',x(6), ...
                    'acceleration',f(4:5)+x(6)*[-x(5);x(4)]);
                [runtime,out]=onlineNrmmTrackingRuntime("egoSample",runtime,y,u,member,cfg,initial);
                testCase.assertTrue(out.controllerErrorBound.available);
                testCase.verifyLessThanOrEqual(abs(out.egoBodyVelocity-x(4:5)),out.controllerStateErrorBound(4:5)+1e-8);
                if k>0
                    step=out.heldYawIncrement;
                    testCase.verifyLessThanOrEqual(abs(x(3)-priorYaw-step(1)),step(2)+1e-10);
                end
            end
        end

        function measuredTurnBoundsContainBothAxleParameterExtremes(testCase)
            cfg=localPointTestConfiguration();cfg.referenceSpeed=15;
            trim=nonlinearBicycleModel.operatingPoint(cfg,.005);
            dt=cfg.outputFeedback.sensorPeriod;
            for sign=[-1,1]
                actual=cfg;
                actual.tire.corneringStiffness=cfg.tire.corneringStiffness.*(1+.04*sign*[1;-1]);
                actual.tire.frictionCoefficient=cfg.tire.frictionCoefficient.*(1-.04*sign*[1;-1]);
                x=trim.state;member=struct('ego',x,'sensorBias',zeros(7,1));runtime=[];
                for i=0:4
                    initial=[];yaw=x(3);
                    if i==0,initial=x;else
                        [~,points]=ode45(@(~,z)nonlinearBicycleModel.derivative(z,trim.input,actual), ...
                            [0,dt],x,odeset('RelTol',1e-10,'AbsTol',1e-12));
                        x=points(end,:).';
                    end
                    f=nonlinearBicycleModel.derivative(x,trim.input,actual);
                    y=struct('time',i*dt,'position',x(1:2),'yawRate',x(6), ...
                        'acceleration',f(4:5)+x(6)*[-x(5);x(4)]);
                    [runtime,out]=onlineNrmmTrackingRuntime("egoSample",runtime,y,trim.input,member,cfg,initial);
                    if i==0,continue;end
                    for z=points.'
                        f=nonlinearBicycleModel.derivative(z,trim.input,actual);
                        testCase.verifyLessThanOrEqual(norm(f(4:5)+z(6)*[-z(5);z(4)]),out.measuredHoldBounds.acceleration);
                        testCase.verifyLessThanOrEqual(abs(f(6)),out.measuredHoldBounds.yawAcceleration);
                    end
                    testCase.verifyLessThanOrEqual(abs(x(3)-yaw-out.heldYawIncrement(1)),out.heldYawIncrement(2));
                    testCase.verifyLessThan(out.measuredHoldBounds.acceleration,runtime.rollingLimits.acceleration);
                end
            end
        end

        function measuredHeadingAllowsAStationaryTrackWithAmbiguousSpeed(testCase)
            cfg=localPointTestConfiguration();dt=cfg.outputFeedback.sensorPeriod;
            point=[18;-1];heading=.2;track=[];
            % Large position disks leave the full speed range possible at
            % acquisition. The body orientation is separately perceived.
            for i=0:2
                [track,motion]=onlineNrmmTrackingRuntime("targetPoint",track,i*dt,point,0,cfg,heading,1);
            end
            testCase.assertNotEmpty(motion);
            testCase.verifyEqual(motion(1),heading,AbsTol=1e-12);
            testCase.verifyTrue(track.restCompatible);
            testCase.verifyGreaterThan(track.speedUpper,1);
            testCase.verifyGreaterThan(track.clockSize,0);
        end

        function brakingAcrossTheForceBlendRetainsTheMeasuredVelocity(testCase)
            cfg=localPointTestConfiguration();dt=cfg.outputFeedback.sensorPeriod;
            x=[0;0;0;4.6;.04;.03];member=struct('ego',x,'sensorBias',zeros(7,1));
            runtime=[];maximumWidth=0;
            for j=0:32
                u=[.16*cos(j/8);-.8];initial=[];
                if j==0
                    initial=x;
                else
                    [~,curve]=ode45(@(~,z)nonlinearBicycleModel.derivative(z,u,cfg),[0,dt],x);
                    x=curve(end,:).';
                end
                dx=nonlinearBicycleModel.derivative(x,u,cfg);
                y=struct('time',j*dt,'position',x(1:2)+.01*[cos(j);sin(j)], ...
                    'acceleration',dx(4:5)+x(6)*[-x(5);x(4)]+.01*[sin(j);cos(j)],'yawRate',x(6)+.0004*cos(j));
                [runtime,out]=onlineNrmmTrackingRuntime("egoSample",runtime,y,u,member,cfg,initial);
                testCase.assertTrue(out.controllerErrorBound.available);
                testCase.verifyLessThanOrEqual(abs(x(4:5)-out.egoBodyVelocity),out.controllerStateErrorBound(4:5)+1e-9);
                maximumWidth=max(maximumWidth,diff(runtime.rollingMomentum.body(1,:)));
            end
            testCase.verifyLessThan(x(4),cfg.model.kinematicSpeedRange(1));
            testCase.verifyLessThan(maximumWidth,2);
        end

        function longitudinalBalanceHoldsAcrossTireSaturation(testCase)
            cfg=localPointTestConfiguration();vehicle=cfg.vehicle;
            axle=nonlinearBicycleModel.tireParameters(cfg).longitudinalForceScale;
            weights=[vehicle.lr,vehicle.Iz/vehicle.m]/(vehicle.lf+vehicle.lr);
            for lateral=[-2,.1,1.5]
                x=[10;-1;.8;15;lateral;.17];
                for steering=[-.3,0,.28]
                    for braking=[-1,-.4,.25]
                        u=[steering;braking];dx=nonlinearBicycleModel.derivative(x,u,cfg);
                        k=tan(steering);
                        expected=(braking*([1/cos(steering),1]*axle) ...
                            -nonlinearBicycleModel.roadLoad(x(4),cfg))/vehicle.m ...
                            +x(6)*(x(5)-k*weights(1)*x(4));
                        testCase.verifyEqual(dx(4)+k*weights*dx(5:6),expected,AbsTol=2e-13);
                    end
                end
            end
        end

        function appliedCommandsEncloseSpeedAcrossSteeringChanges(testCase)
            cfg=localPointTestConfiguration();physical=cfg;
            physical.tire.frictionCoefficient=cfg.tire.frictionCoefficient.*[1.04;.96];
            physical.tire.corneringStiffness=cfg.tire.corneringStiffness.*[.96;1.04];
            x=[2;3;.08;15;.02;.01];dt=cfg.outputFeedback.sensorPeriod;
            member=struct('ego',x,'sensorBias',zeros(7,1));runtime=[];
            inputs=[0,.015,-.07,.04,0;.01,.1,-.8,-.2,.15];
            for j=1:17
                u=inputs(:,1+ceil((j-1)/4));time=(j-1)*dt;initial=[];
                if j==1
                    initial=x;
                else
                    [~,trajectory]=ode45(@(~,v)nonlinearBicycleModel.derivative(v,u,physical), ...
                        [0,dt],x,odeset('RelTol',1e-10,'AbsTol',1e-12));
                    x=trajectory(end,:).';
                end
                dx=nonlinearBicycleModel.derivative(x,u,physical);
                sample=struct('time',time,'position',x(1:2)+.01*[sin(j);cos(j)], ...
                    'acceleration',dx(4:5)+x(6)*[-x(5);x(4)]+.01*[cos(j);sin(j)], ...
                    'yawRate',x(6)+.0004*cos(j));
                [runtime,out]=onlineNrmmTrackingRuntime("egoSample",runtime,sample,u,member,cfg,initial);
                testCase.assertTrue(out.controllerErrorBound.available);
                error=abs(x(4)-out.egoBodyVelocity(1));
                radius=out.controllerStateErrorBound(4);
                testCase.verifyLessThanOrEqual(error,radius+1e-10);
                testCase.verifyEqual(out.controllerErrorBound.bounds(4),radius);
                if j==5
                    testCase.verifyLessThan(radius,out.inertialVelocityEstimateErrorBound/2);
                end
            end
        end

        function noisyTurningReturnsResolveBrakingBeforeHalfASecond(testCase)
            cfg=localPointTestConfiguration();
            target=[7;3;.35;12;-4;.005;1.6;2.4;.95;0;0];
            times=(0:32)*cfg.outputFeedback.sensorPeriod;
            times([8,25])=[]; % Uneven return spacing in both speed windows.
            track=localRunMotionTrack([],cfg,target,times,0);
            testCase.assertNotEmpty(track.motionBounds);
            testCase.verifyLessThanOrEqual(track.motionBounds(1,1),target(5));
            testCase.verifyGreaterThanOrEqual(track.motionBounds(2,1),target(5));
            testCase.verifyLessThan(track.motionBounds(2,1),0);
        end

        function reacquiredAcceleratingTargetUsesItsOwnRadarReturns(testCase)
            cfg=localPointTestConfiguration();
            first=[7;3;.35;3;-4;0;1.6;2.4;.95;0;0];
            times=(0:90)*cfg.outputFeedback.sensorPeriod;
            stopped=localRunMotionTrack([],cfg,first,times,0);
            testCase.verifyLessThanOrEqual(stopped.motionBounds(1,1),first(5));
            testCase.verifyGreaterThanOrEqual(stopped.motionBounds(2,1),first(5));
            testCase.verifyLessThan(stopped.motionBounds(2,1),0);
            next=[2;-3;-.2;8;2;.01;1.6;2.4;.95;0;0];
            acquired=localRunMotionTrack(stopped,cfg,next,times,4);
            testCase.verifyGreaterThan(acquired.motionBounds(1,1),0);
            testCase.verifyLessThanOrEqual(acquired.motionBounds(1,1),next(5));
            testCase.verifyGreaterThanOrEqual(acquired.motionBounds(2,1),next(5));
        end

        function aLongRadarGapRequiresFreshObserverAcquisition(testCase)
            cfg=localPointTestConfiguration();track=[];dt=cfg.outputFeedback.sensorPeriod;
            q=[5;2;pi-.1;8;.4;.015;1.6;2.4;.95;0;0];
            for t=0:dt:.5
                p=predictiveSafetyGeometry.predictTarget(q,t);
                track=onlineNrmmTrackingRuntime("targetPoint",track,t,p(1:2),0,cfg);
            end
            for t=.5+dt:dt:2
                track=onlineNrmmTrackingRuntime("targetPoint",track,t,[],0,cfg);
            end
            testCase.verifyFalse(track.initialized);
            testCase.assertSize(track.motionBounds,[2,2]);
            testCase.verifyLessThanOrEqual(track.motionBounds(1,:),q(5:6).');
            testCase.verifyGreaterThanOrEqual(track.motionBounds(2,:),q(5:6).');
            t=2+dt;p=predictiveSafetyGeometry.predictTarget(q,t);
            [track,motion]=onlineNrmmTrackingRuntime("targetPoint",track,t,p(1:2),0,cfg);
            testCase.verifyEmpty(motion);
            testCase.verifyGreaterThan(track.errorBound.targetComponents(2),0);
        end

        function slowTurnPublishesTheNrmmInverseAndItsPropagatedUncertainty(testCase)
            cfg=localPointTestConfiguration();domain=onlineNrmmTrackingRuntime("prepareTarget",cfg).domain;
            q=[12;0;0;1.36;-.17;.05;1.6;2.4;.95;0;0];track=[];
            times=(0:19)*cfg.outputFeedback.sensorPeriod;
            for t=times
                p=predictiveSafetyGeometry.predictTarget(q,t);
                point=p(1:2)-[0;.017*(2*t/times(end)-1)^2];
                [track,motion]=onlineNrmmTrackingRuntime("targetPoint",track,t,point,0,cfg,[],.02);
            end
            [~,raw]=nrmmObserverVectorField("targetDerivative",track.state, ...
                struct('bodyVelocity',zeros(2,1),'yawRate',0),domain);
            testCase.assertNotEmpty(motion);
            testCase.verifyEqual(motion(4),raw.targetSideslip,AbsTol=1e-12);
            testCase.verifyLessThanOrEqual(track.motionBounds(1,2),q(6));
            testCase.verifyGreaterThanOrEqual(track.motionBounds(2,2),q(6));
            testCase.verifyLessThanOrEqual(max(abs(track.motionBounds(:,2))),domain.sideslipMaximum);

        end

        function yawRateBoundsPersistentSlipThroughBrakingAndReset(testCase)
            cfg=localPointTestConfiguration();
            cfg.target.observerDomain.yawRateMaximum=.065;
            dt=cfg.outputFeedback.sensorPeriod;
            target=[10;2;.1;12;-4;.006;1.6;2.4;.95;0;0];
            track=[];prior=[];firstMaximum=Inf;
            for t=0:dt:3.1
                q=predictiveSafetyGeometry.predictTarget(target,t);
                [track,motion]=onlineNrmmTrackingRuntime("targetPoint",track,t,q(1:2),0,cfg,q(3));
                if isempty(motion)
                    testCase.verifyFalse(track.initialized);
                    continue
                end
                bounds=track.motionBounds;
                if isempty(prior)
                    firstMaximum=max(abs(bounds(:,2)));
                    testCase.verifyLessThan(firstMaximum,cfg.target.observerDomain.sideslipMaximum);
                else
                    testCase.verifyGreaterThanOrEqual(bounds(1,:),prior(1,:));
                    testCase.verifyLessThanOrEqual(bounds(2,:),prior(2,:));
                end
                testCase.verifyLessThanOrEqual(bounds(1,:),target(5:6).');
                testCase.verifyGreaterThanOrEqual(bounds(2,:),target(5:6).');
                if t>=.2375,testCase.verifyLessThan(max(abs(bounds(:,2))),.01);end
                prior=bounds;
            end
            testCase.verifyNotEmpty(prior);
            testCase.verifyLessThanOrEqual(max(abs(track.motionBounds(:,2))),firstMaximum);
            % A new, slow track can turn more sharply at the same yaw-rate limit.
            other=[4;2;0;1.5;0;.04;1.6;2.4;.95;0;0];
            for t=0:dt:.30
                q=predictiveSafetyGeometry.predictTarget(other,t);
                [track,motion]=onlineNrmmTrackingRuntime("targetPoint",track,4+t,q(1:2),0,cfg,q(3));
            end
            testCase.verifyNotEmpty(motion);
            testCase.verifyGreaterThanOrEqual(track.motionBounds(2,2),other(6));
        end

        function radarAcquisitionBoundsVelocityAcrossBrakingAndAbsorption(testCase)
            cfg=localPointTestConfiguration();dt=cfg.outputFeedback.sensorPeriod;
            for initialSpeed=[12,.4]
                q=[1;2;.4;initialSpeed;-4;.01;1.6;2.4;.95;0;0];track=[];
                for i=0:32
                    t=i*dt;
                    state=predictiveSafetyGeometry.predictTarget(q,t);
                    radius=.005+.001*mod(i,4);
                    y=state(1:2)+radius*[cos(1.2*i);sin(1.2*i)];
                    [track,motion]=onlineNrmmTrackingRuntime("targetPoint",track,t,y,0,cfg,state(3),radius);
                    if isempty(motion),continue;end
                    course=state(3)+state(6);direction=[cos(course);sin(course)];
                    velocity=state(4)*direction;acceleration=zeros(2,1);
                    if state(4)>0
                        acceleration=state(5)*direction+state(4)^2*sin(state(6))/state(7)*[-direction(2);direction(1)];
                    end
                    error=[norm(velocity-track.state(3:4));norm(acceleration-track.state(5:6))];
                    testCase.verifyLessThanOrEqual(error,track.errorBound.targetComponents(2:3)+1e-10);
                    if i==19,testCase.verifyLessThan(track.errorBound.targetComponents(2),2);end
                end
                testCase.verifyTrue(track.initialized);
            end
        end

        function anExactStraightClockCoastsThroughAMissedReturn(testCase)
            cfg=localPointTestConfiguration();dt=cfg.outputFeedback.sensorPeriod;
            track=[];
            for k=0:20
                t=k*dt;
                track=onlineNrmmTrackingRuntime("targetPoint",track,t,[12*t;0],0,cfg);
            end
            % Declare an exact initial observer state for this propagation test.
            track.errorBound.targetComponents=zeros(3,1);
            track.errorBound.targetLyapunov=0;track.errorBound.radarPredictor=0;
            track.state=[12*t;0;12;0;0;0];
            track.generators(:)=0;track.center=reshape(track.state,2,3);
            track.clock(:,1)=[12;0];track.clockSize=1;track.motionBounds=zeros(2);
            track=onlineNrmmTrackingRuntime("targetPoint",track,t+dt,[],0,cfg);
            first=track.errorBound.targetComponents;
            track=onlineNrmmTrackingRuntime("targetPoint",track,t+2*dt,[],0,cfg);
            % Constant known velocity and zero curvature give zero physical
            % jerk. Only floating-point enclosures remain during prediction.
            testCase.verifyLessThan(first,1e-9*ones(3,1));
            testCase.verifyLessThan(track.errorBound.targetComponents,1e-9*ones(3,1));
            testCase.verifyEqual(track.center(:,2),[12;0],AbsTol=1e-12);
            testCase.verifyLessThan(diff(track.motionBounds),[12,.24]);
            testCase.verifyLessThanOrEqual(track.motionBounds(1,:),[0,0]);
            testCase.verifyGreaterThanOrEqual(track.motionBounds(2,:),[0,0]);
        end

        function trafficPointReconstructsTurningAndBrakingFromPositionSamples(testCase)
            cfg=localPointTestConfiguration();dt=.0125;
            for sideslip=[-.01,.01]
                target=[20;4;.7;15;-.6;sideslip;1.6;2.4;.95;0;0];track=[];
                for index=0:160
                    time=index*dt;
                    q=predictiveSafetyGeometry.predictTarget(target,time);
                    position=q(1:2);
                    if index>=80 && index<84,position=[];end
                    [track,motion]=onlineNrmmTrackingRuntime("targetPoint",track,time,position,0,cfg);
                    if index==0
                        testCase.verifyFalse(track.initialized);
                        testCase.verifyEmpty(motion);
                    end
                end
                testCase.verifyTrue(track.initialized);
                testCase.verifyEqual(motion,q(3:6),AbsTol=.025);
                testCase.verifyEqual(sign(motion(4)),sign(sideslip));
                testCase.verifyEqual(track.detections,157);
                testCase.verifyLessThanOrEqual(track.motionBounds(1,:),target(5:6).');
                testCase.verifyGreaterThanOrEqual(track.motionBounds(2,:),target(5:6).');
            end
        end

        function aNoisyTurningChordRulesOutTheOppositeCurvature(testCase)
            cfg=localPointTestConfiguration();dt=cfg.outputFeedback.sensorPeriod;
            for sideslip=[-.01,.01]
                % The course crosses the angular cut for one of the turns.
                target=[3;-7;pi-.01;15;-.6;sideslip;1.6;2.4;.95;0;0];
                track=[];
                for k=0:150
                    time=k*dt;q=predictiveSafetyGeometry.predictTarget(target,time);
                    y=q(1:2)+.016*[cos(3*k);sin(3*k)];
                    track=onlineNrmmTrackingRuntime("targetPoint",track,time,y,0,cfg,[],.02);
                    interval=track.motionBounds(:,2);
                    testCase.assertLessThanOrEqual(interval(1),sideslip);
                    testCase.assertGreaterThanOrEqual(interval(2),sideslip);
                end
                testCase.verifyFalse(interval(1)<=-sideslip && -sideslip<=interval(2));
            end
        end

        function fiveNoisyReturnsInitializeWithinThePhysicalAccelerationBound(testCase)
            cfg=localPointTestConfiguration();
            domain=onlineNrmmTrackingRuntime("prepareTarget",cfg).domain;
            track=[];
            for k=0:4
                time=k*cfg.outputFeedback.sensorPeriod;
                position=[10+12*time;.02*(k-2)^2/4];
                [track,motion]=onlineNrmmTrackingRuntime("targetPoint",track,time,position,0,cfg,[],.02);
            end
            testCase.assertNotEmpty(motion);
            testCase.verifyLessThanOrEqual(norm(track.state(5:6)),domain.accelerationNormBound+1e-12);
            testCase.verifyLessThanOrEqual(norm(track.state(3:4)-[12;0]),track.errorBound.targetComponents(2));
            testCase.verifyLessThanOrEqual(norm(track.state(5:6)),track.errorBound.targetComponents(3));
        end

        function theCurrentObserverIsSufficientToContinueAfterACheckpoint(testCase)
            cfg=localPointTestConfiguration();dt=cfg.outputFeedback.sensorPeriod;track=[];
            for k=0:100
                t=k*dt;[track,~]=onlineNrmmTrackingRuntime("targetPoint",track,t,[12*t-2*t^2;2],0,cfg);
            end
            testCase.verifyFalse(any(isfield(track,{'times','positions','arcAnchors','positionRadii'})));
            testCase.verifySize(track.generators,[3,36]);
            original=track;
            [track,motion]=onlineNrmmTrackingRuntime("targetPoint",track,t+dt,[],0,cfg);
            [resumed,same]=onlineNrmmTrackingRuntime("targetPoint",original,t+dt,[],0,cfg);
            testCase.verifyEqual(resumed,track);testCase.verifyEqual(same,motion);
            testCase.verifyTrue(isnan(track.positionDisk(1)));
        end

        function aCurrentHeadingResolvesOrientationAtRest(testCase)
            cfg=localPointTestConfiguration();dt=cfg.outputFeedback.sensorPeriod;track=[];
            [track,motion]=onlineNrmmTrackingRuntime("targetPoint",track,0,[12;3],.4,cfg,-.8);
            testCase.verifyEmpty(motion);
            [track,~]=onlineNrmmTrackingRuntime("targetPoint",track,0,[12;3],.4,cfg,-.8);
            testCase.verifyEqual(track.detections,1);
            for k=1:12
                [track,motion]=onlineNrmmTrackingRuntime("targetPoint",track,k*dt,[12;3],.4,cfg,-.8);
            end
            testCase.verifyTrue(track.initialized);testCase.verifyTrue(track.restCompatible);
            testCase.verifyEqual(motion,[-.4;0;0;0],AbsTol=1e-12);
            testCase.verifyLessThanOrEqual(track.positionBounds(:,1),[12;3]);
            testCase.verifyGreaterThanOrEqual(track.positionBounds(:,2),[12;3]);
        end

        function boundedPositionJitterAtRestPreservesTheLastResolvedHeading(testCase)
            cfg=localPointTestConfiguration();t0=[12;3;.8;4;-2;0;1.6;2.4;.95;0;0];
            track=[];motion=[];
            for index=0:256
                time=index*.0125;
                q=predictiveSafetyGeometry.predictTarget(t0,time);
                jitter=.3*cfg.outputFeedback.noiseBounds(4)*[sin(index);cos(index)];
                [track,motion]=onlineNrmmTrackingRuntime("targetPoint",track,time,q(1:2)+jitter,0,cfg);
            end
            testCase.verifyTrue(track.initialized);
            testCase.verifyTrue(track.restCompatible);
            testCase.verifyEqual(motion(2:4),zeros(3,1));
            testCase.verifyEqual(motion(1),t0(3),AbsTol=.15);
            [~,motion]=onlineNrmmTrackingRuntime("targetPoint",track,time+.0125,q(1:2),.3,cfg,.48);
            testCase.verifyEqual(motion,[.78;0;0;0],AbsTol=1e-12);
        end
        function noisyBrakingPositionsKeepTheResolvedHeadingThroughTheStop(testCase)
            cfg=localPointTestConfiguration();track=[];target=[20;4;0;5;-2;0;1.6;2.4;.95;0;0];
            for i=0:200
                t=i*cfg.outputFeedback.sensorPeriod;q=predictiveSafetyGeometry.predictTarget(target,t);
                noise=.49*cfg.outputFeedback.noiseBounds(4)*[cos(2*i);sin(3*i)];
                [track,motion]=onlineNrmmTrackingRuntime("targetPoint",track,t,q(1:2)+noise,0,cfg);
            end
            testCase.verifyLessThan(abs(motion(1)),deg2rad(1));
            testCase.verifyLessThanOrEqual(track.motionBounds(1,:),[-2,0]);
            testCase.verifyGreaterThanOrEqual(track.motionBounds(2,:),[-2,0]);
            [~,motion]=onlineNrmmTrackingRuntime("targetPoint",track,t+.0125,q(1:2),.3,cfg,-.3);
            testCase.verifyLessThan(abs(motion(1)),deg2rad(1));
        end

        function measuredBodyHeadingCorrectsOnlyOrientationOnASlowBrakingTurn(testCase)
            cfg=localPointTestConfiguration();track=[];positionsOnly=[];
            initial=[14;5;pi-.02;2.8;-.4;.035;1.6;2.4;.95;0;0];
            for j=0:120
                t=j*cfg.outputFeedback.sensorPeriod;
                q=predictiveSafetyGeometry.predictTarget(initial,t);
                point=q(1:2)+.4*cfg.outputFeedback.noiseBounds(4)*[sin(j);cos(j)];
                egoYaw=.3*sin(t);angle=q(3)-egoYaw;
                [track,motion]=onlineNrmmTrackingRuntime("targetPoint",track,t,point,egoYaw,cfg,atan2(sin(angle),cos(angle)));
                [positionsOnly,comparison]=onlineNrmmTrackingRuntime("targetPoint",positionsOnly,t,point,egoYaw,cfg);
            end
            testCase.verifyGreaterThan(q(3),pi);
            testCase.verifyEqual(motion(1),atan2(sin(q(3)),cos(q(3))),AbsTol=1e-12);
            testCase.verifyEqual(motion(2:4),comparison(2:4));
            testCase.verifyLessThanOrEqual(track.motionBounds(1,2),q(6));
            testCase.verifyGreaterThanOrEqual(track.motionBounds(2,2),q(6));
            testCase.verifyEqual(track.motionBounds,positionsOnly.motionBounds);
        end

        function sharedMeasurementPreservesCurrentPublicationAndEveryNextState(testCase)
            runtime = localRuntime();
            for detected = [true,false,true]
                frame = localCruiseFrame(runtime.currentTime);
                frame.radarDetectionAvailable = detected;
                if ~detected,frame.radarRelativePosition(:) = NaN;end
                expectedOutput = onlineNrmmTrackingRuntime("output",runtime,frame);
                expectedRuntime = onlineNrmmTrackingRuntime("step",runtime,frame);
                [actualRuntime,actualOutput] = onlineNrmmTrackingRuntime("sample",runtime,frame);
                testCase.verifyEqual(actualOutput,expectedOutput);
                testCase.verifyEqual(actualRuntime,expectedRuntime);
                runtime = actualRuntime;
            end
        end

        function omittedOutputPreservesEveryObserverAndBoundState(testCase)
            initial = localRuntime();
            frame = localCruiseFrame(0);
            withoutPublication = onlineNrmmTrackingRuntime("step",initial,frame);
            [withPublication,~] = onlineNrmmTrackingRuntime("step",initial,frame);
            testCase.verifyEqual(withoutPublication,withPublication);
        end

        function stepAdvancesOutputTimeByOneSamplePeriod(testCase)
            runtime = localRuntime();
            samplePeriod = runtime.samplePeriod;

            [runtime, output] = onlineNrmmTrackingRuntime( ...
                "step", runtime, localCruiseFrame(0.0));

            testCase.verifyEqual(output.time, samplePeriod, ...
                AbsTol=1.0e-12);
            testCase.verifyEqual(output.stateTime, output.time, ...
                AbsTol=0.0);
            testCase.verifyEqual(output.inputSampleTime, 0.0, AbsTol=0.0);
            testCase.verifyEqual(output.lastGnssTime, 0.0, AbsTol=0.0);
            testCase.verifyEqual(output.lastImuTime, 0.0, AbsTol=0.0);
            testCase.verifyEqual( ...
                output.lastGyroscopeTime, 0.0, AbsTol=0.0);
            testCase.verifyEqual(output.lastRadarTime, 0.0, AbsTol=0.0);
            testCase.verifyEqual(runtime.currentTime, samplePeriod, ...
                AbsTol=1.0e-12);
            testCase.verifyEqual( ...
                output.targetEstimate.estimateTime, samplePeriod, ...
                AbsTol=1.0e-12);

            [~, secondOutput] = onlineNrmmTrackingRuntime( ...
                "step", runtime, localCruiseFrame(samplePeriod));

            testCase.verifyEqual(secondOutput.time, 2.0*samplePeriod, ...
                AbsTol=1.0e-12);
            testCase.verifyEqual( ...
                secondOutput.inputSampleTime, samplePeriod, AbsTol=0.0);
        end

        function outputActionLeavesRuntimeStateUntouched(testCase)
            runtime = localRuntime();
            [runtime, stepOutput] = onlineNrmmTrackingRuntime( ...
                "step", runtime, localCruiseFrame(0.0));
            probeFrame = localCruiseFrame(runtime.samplePeriod);

            firstProbe = onlineNrmmTrackingRuntime( ...
                "output", runtime, probeFrame);
            secondProbe = onlineNrmmTrackingRuntime( ...
                "output", runtime, probeFrame);

            testCase.verifyEqual(firstProbe.time, runtime.currentTime, ...
                AbsTol=0.0);
            testCase.verifyEqual(firstProbe.stateTime, ...
                runtime.currentTime, AbsTol=0.0);
            testCase.verifyEqual(firstProbe.inputSampleTime, ...
                probeFrame.time, AbsTol=0.0);
            testCase.verifyEqual(firstProbe.egoPositionInertial, ...
                stepOutput.egoPositionInertial, AbsTol=0.0);
            testCase.verifyEqual(firstProbe.targetState, ...
                stepOutput.targetState, AbsTol=0.0);
            testCase.verifyEqual(secondProbe, firstProbe);

            [~, nextOutput] = onlineNrmmTrackingRuntime( ...
                "step", runtime, probeFrame);

            testCase.verifyEqual(nextOutput.time, ...
                probeFrame.time+runtime.samplePeriod, AbsTol=1.0e-12);
        end

        function framesMustLieOnTheSampleGrid(testCase)
            runtime = localRuntime();
            offGridFrame = localCruiseFrame(0.02);

            testCase.verifyError(@() onlineNrmmTrackingRuntime( ...
                "step", runtime, offGridFrame), ...
                "onlineNrmmTrackingRuntime:offSampleGrid");
            testCase.verifyError(@() onlineNrmmTrackingRuntime( ...
                "output", runtime, offGridFrame), ...
                "onlineNrmmTrackingRuntime:offSampleGrid");

            [runtime, ~] = onlineNrmmTrackingRuntime( ...
                "step", runtime, localCruiseFrame(0.0));

            testCase.verifyError(@() onlineNrmmTrackingRuntime( ...
                "step", runtime, localCruiseFrame(0.08)), ...
                "onlineNrmmTrackingRuntime:offSampleGrid");
        end

        function freshGyroKeepsItsSensorBoundAcrossTimestampRoundoff(testCase)
            runtime = localRuntime();
            [runtime, ~] = onlineNrmmTrackingRuntime("step", runtime, localCruiseFrame(0));
            frame = localCruiseFrame(runtime.currentTime);
            runtime.currentTime = runtime.currentTime+8*eps(max(1, runtime.currentTime));

            output = onlineNrmmTrackingRuntime("output", runtime, frame);

            testCase.verifyEqual(output.stateTime, frame.time, AbsTol=0);
            testCase.verifyEqual(output.controllerErrorBound.time, frame.time, AbsTol=0);
            testCase.verifyEqual(output.egoYawRateErrorBound, ...
                runtime.observerDesign.sensors.gyroscopeNoiseMaximum, AbsTol=0);
        end

        function anAdvancedStateStillChargesActualGyroAge(testCase)
            runtime = localRuntime();
            [~, output] = onlineNrmmTrackingRuntime("step", runtime, localCruiseFrame(0));
            testCase.verifyGreaterThan(output.stateTime-output.lastGyroscopeTime, 0);
            testCase.verifyGreaterThan(output.egoYawRateErrorBound, ...
                runtime.observerDesign.sensors.gyroscopeNoiseMaximum);
        end

        function initializationRequiresEveryInitialStateOption(testCase)
            cfg = nrmmTrackingConfig();
            design = synthesizeNrmmObserverGains(cfg);
            requiredOptionNames = ["egoInitialPosition", ...
                "egoInitialBodyVelocity", ...
                "targetInitialState"];

            for optionName = requiredOptionNames
                options = rmfield(localOptions(), optionName);
                testCase.verifyError(@() onlineNrmmTrackingRuntime( ...
                    "initialize", cfg, options, design), ...
                    "onlineNrmmTrackingRuntime:missingInitialState", ...
                    "Missing " + optionName + " must be rejected.");
            end
        end

        function initializationRejectsWrongSizedOptions(testCase)
            cfg = nrmmTrackingConfig();
            design = synthesizeNrmmObserverGains(cfg);
            invalidCases = { ...
                "egoInitialPosition", [0.0; 0.0; 0.0]; ...
                "egoInitialYaw", [0.0; 0.0]; ...
                "egoInitialBodyVelocity", 10.0; ...
                "targetInitialState", zeros(5, 1)};

            for caseIdx = 1:size(invalidCases, 1)
                options = localOptions();
                options.(invalidCases{caseIdx, 1}) = ...
                    invalidCases{caseIdx, 2};
                testCase.verifyError(@() onlineNrmmTrackingRuntime( ...
                    "initialize", cfg, options, design), ...
                    "onlineNrmmTrackingRuntime:invalidInitialState", ...
                    "Wrong-sized " + invalidCases{caseIdx, 1} ...
                        + " must be rejected.");
            end

        end



        function continuousDesignIsReusableAtDifferentSamplePeriods(testCase)
            cfg = nrmmTrackingConfig();
            design = synthesizeNrmmObserverGains(rmfield(cfg, "runtime"));
            cfg.runtime.samplePeriod = 2.0*cfg.runtime.samplePeriod;
            runtime = onlineNrmmTrackingRuntime( ...
                "initialize", cfg, localOptions(), design);
            [runtime, output] = onlineNrmmTrackingRuntime( ...
                "step", runtime, localCruiseFrame(0.0));

            testCase.verifyEqual(runtime.observerDesign, design, AbsTol=1.0e-12);
            testCase.verifyEqual(output.time, cfg.runtime.samplePeriod, AbsTol=1.0e-12);
            testCase.verifyLessThanOrEqual(runtime.integrationStep, ...
                cfg.runtime.integrationStepMaximum);
            testCase.verifyTrue(all(isfinite(runtime.targetState), "all"));
        end

        function integrationStepDoesNotChangeContinuousDesign(testCase)
            cfg = nrmmTrackingConfig();
            design = synthesizeNrmmObserverGains(rmfield(cfg, "runtime"));
            cfg.runtime.integrationStepMaximum = 0.002;
            runtime = onlineNrmmTrackingRuntime( ...
                "initialize", cfg, localOptions(), design);

            testCase.verifyEqual(runtime.observerDesign, design, AbsTol=1.0e-12);
            testCase.verifyEqual(runtime.integrationStep, 0.002, AbsTol=1.0e-14);
            testCase.verifyEqual(runtime.integrationSubstepCount, 10);
        end

        function runtimeRejectsInvalidSamplePeriod(testCase)
            cfg = nrmmTrackingConfig();
            design = synthesizeNrmmObserverGains(rmfield(cfg, "runtime"));
            cfg.runtime.samplePeriod = 0.0;

            testCase.verifyError(@() onlineNrmmTrackingRuntime( ...
                "initialize", cfg, localOptions(), design), ...
                "MATLAB:onlineNrmmTrackingRuntime:expectedPositive");
        end

        function runtimeRejectsInvalidIntegrationStep(testCase)
            cfg = nrmmTrackingConfig();
            design = synthesizeNrmmObserverGains(rmfield(cfg, "runtime"));
            cfg.runtime.integrationStepMaximum = Inf;

            testCase.verifyError(@() onlineNrmmTrackingRuntime( ...
                "initialize", cfg, localOptions(), design), ...
                "MATLAB:onlineNrmmTrackingRuntime:expectedFinite");
        end

        function everyFrameRequiresSynchronizedRadar(testCase)
            runtime = localRuntime();
            frame = rmfield(localCruiseFrame(0.0), ...
                "radarRelativePosition");

            testCase.verifyError(@() onlineNrmmTrackingRuntime( ...
                "step", runtime, frame), ...
                "onlineNrmmTrackingRuntime:missingSynchronizedRadar");
        end

        function everyFrameNeedsOnlyGnssPosition(testCase)
            runtime = localRuntime();
            frame = rmfield(localCruiseFrame(0.0), ["vxGps","vyGps"]);
            output=onlineNrmmTrackingRuntime("output",runtime,frame);
            testCase.verifyEqual(output.velocitySource,"position-observer-and-imu");
        end

        function radarRowsMustMatchDetectionAvailability(testCase)
            availableWithNaN = localCruiseFrame(0.0);
            availableWithNaN.radarRelativePosition = [NaN, NaN];
            unavailableWithFinite = localCruiseFrame(0.0);
            unavailableWithFinite.radarDetectionAvailable = false;

            testCase.verifyError(@() onlineNrmmTrackingRuntime( ...
                "step", localRuntime(), availableWithNaN), ...
                "onlineNrmmTrackingRuntime:invalidSynchronizedRadar");
            testCase.verifyError(@() onlineNrmmTrackingRuntime( ...
                "step", localRuntime(), unavailableWithFinite), ...
                "onlineNrmmTrackingRuntime:invalidSynchronizedRadar");
        end



        function synchronizedRadarRetainsTheTargetIdentity(testCase)
            runtime = localRuntime();
            frame = localCruiseFrame(0);
            frame.radarTargetIdentifier = "test-target";
            [~, output] = onlineNrmmTrackingRuntime("step",runtime,frame);
            testCase.verifyEqual(output.targetEstimate.trackId,"test-target");
            testCase.verifySize(output.targetState,[6,1]);
            testCase.verifyTrue(isscalar(output.targetEstimate));
            frame.radarTargetIdentifier = "different-target";
            testCase.verifyError(@() onlineNrmmTrackingRuntime("step",runtime,frame), ...
                "onlineNrmmTrackingRuntime:unknownRadarTargetIdentifier");
        end

        function anUnnamedTargetPublishesItsStateWithoutSyntheticIdentity(testCase)
            cfg = nrmmTrackingConfig();
            options = rmfield(localOptions(),"targetIdentifier");
            runtime = onlineNrmmTrackingRuntime("initialize",cfg,options);
            output = onlineNrmmTrackingRuntime("output",runtime,localCruiseFrame(0));
            testCase.verifyFalse(isfield(output.targetEstimate,"trackId"));
            testCase.verifyEqual(output.targetState,options.targetInitialState);
        end

        function cascadedObserverConvergesOnAnalyticManeuver(testCase)
            cfg = nrmmTrackingConfig();
            design = synthesizeNrmmObserverGains(cfg);
            frameCount = round(10.0/cfg.runtime.samplePeriod);
            scenario = localAnalyticScenario(cfg, frameCount);
            options = struct( ...
                "initialTime", 0.0, ...
                "egoInitialPosition", ...
                    scenario.egoPosition(:, 1)+[1.0; -1.0], ...
                "egoInitialYaw", scenario.egoYaw(1)+0.1, ...
                "egoInitialBodyVelocity", ...
                    scenario.egoBodyVelocity(:, 1)+[0.5; -0.2], ...
                "targetInitialState", [ ...
                    scenario.targetRho(:, 1)+[1.0; 0.5]; ...
                    scenario.targetQ(:, 1)+[2.0; -1.0]; ...
                    scenario.targetS(:, 1)]);
            runtime = onlineNrmmTrackingRuntime( ...
                "initialize", cfg, options, design);

            output = struct();
            for frameIdx = 1:frameCount
                [runtime, output] = onlineNrmmTrackingRuntime( ...
                    "step", runtime, scenario.frames(frameIdx));
            end

            finalIdx = frameCount+1;
            testCase.verifyLessThan(norm(output.egoPositionInertial ...
                - scenario.egoPosition(:, finalIdx)), 0.05, ...
                "The ego position estimate must settle below 5 cm.");
            testCase.verifyLessThan(abs(localWrapToPi( ...
                output.egoYaw-scenario.egoYaw(finalIdx))), 0.02, ...
                "The yaw error must stay within the sideslip bound.");
            testCase.verifyLessThan(norm(output.egoBodyVelocity ...
                - scenario.egoBodyVelocity(:, finalIdx)), 0.3, ...
                "The body-velocity error must settle below 0.3 m/s.");
            testCase.verifyEqual(output.egoYawRate, ...
                scenario.frames(frameCount).yawRateMeasured, ...
                "The published yaw rate is the measured gyroscope input.");

            estimate = output.targetEstimate;
            testCase.verifyLessThan(norm(estimate.relativePosition ...
                - scenario.targetRho(:, finalIdx)), 1.0e-3, ...
                "The continuous radar predictor must keep rho exact.");
            testCase.verifyLessThan(norm(estimate.targetVelocity ...
                - scenario.targetQ(:, finalIdx)), 0.3, ...
                "The reconstructed target velocity must converge.");
            testCase.verifyLessThan(abs(localWrapToPi( ...
                estimate.targetHeadingInertial ...
                - scenario.targetYaw(finalIdx))), 0.05, ...
                "The reconstructed target heading must approach psiC.");
        end

        function runtimeCarriesNoEgoJerkState(testCase)
            runtime = localRuntime();

            [runtime, output] = onlineNrmmTrackingRuntime( ...
                "step", runtime, localCruiseFrame(0.0));

            % The design records an ego jerk *bound* as a disturbance
            % magnitude; no runtime state or output estimates a jerk.
            runtimeFields = string(fieldnames(runtime));
            outputFields = string(fieldnames(output));
            testCase.verifyFalse(any(contains( ...
                lower(runtimeFields), "jerk")));
            testCase.verifyFalse(any(contains( ...
                lower(outputFields), "jerk")));
            testCase.verifyFalse(ismember("egoState", runtimeFields), ...
                "The runtime must not carry a lifted ego state vector.");
            testCase.verifyFalse(ismember("yawState", runtimeFields), ...
                "The runtime must not carry a lifted yaw chain.");
            testCase.verifyFalse(ismember("egoYawState", outputFields));
            testCase.verifySize(output.egoState, [6, 1]);
        end

        function radarDropoutAdvancesPurePrediction(testCase)
            runtime = localRuntime();
            [runtime, firstOutput] = onlineNrmmTrackingRuntime( ...
                "step", runtime, localCruiseFrame(0.0));
            priorTargetState = firstOutput.targetState;
            dropoutFrame = localFrame( ...
                runtime.samplePeriod, [10*runtime.samplePeriod; 0.0], [NaN, NaN]);
            dropoutFrame.radarDetectionAvailable = false;

            [~, output] = onlineNrmmTrackingRuntime( ...
                "step", runtime, dropoutFrame);

            % The default cruise frames hold every ego observer state at
            % its exact equilibrium, so the dropout interval must equal
            % the pure RK4 flow of the target model with zero innovation.
            frozenEgo = struct( ...
                "bodyVelocity", [10.0; 0.0], "yawRate", 0.0);
            predictedTargetState = localTargetRk4( ...
                priorTargetState, frozenEgo, ...
                runtime.observerDesign.target.domain, ...
                runtime.integrationStep, runtime.integrationSubstepCount);
            testCase.verifyEqual(output.targetState, ...
                predictedTargetState, AbsTol=1.0e-9);
            % The floor is a closing rate times the sample period, so it
            % states the intent -- prediction is not frozen -- without
            % depending on the implementation-layer sample period.
            testCase.verifyGreaterThan( ...
                norm(predictedTargetState-priorTargetState), ...
                10.0*runtime.samplePeriod, ...
                "Pure prediction must still advance the target state.");
            testCase.verifyTrue( ...
                all(isfinite(output.targetState), "all"));
            testCase.verifyFalse(output.radarDetectionAvailable);
            testCase.verifyEqual(output.stateTime, ...
                2.0*runtime.samplePeriod, AbsTol=1.0e-12);
            testCase.verifyEqual(output.lastRadarTime, 0.0, ...
                "The radar timestamp stays at the last detection.");
            testCase.verifyEqual( ...
                output.targetEstimate.lastRadarTime, 0.0, AbsTol=0.0);
        end

        function speedDomainAuditReportsPeakingWithoutRejection(testCase)
            cfg = nrmmTrackingConfig();
            design = synthesizeNrmmObserverGains(cfg);
            options = localOptions();
            % Large target-velocity error: |q| starts far below the
            % certified minimum and the high-gain observer peaks.
            options.targetInitialState = ...
                [100.0; 2.0; 1.0; 0.0; 0.0; 0.0];
            runtime = onlineNrmmTrackingRuntime( ...
                "initialize", cfg, options, design);
            samplePeriod = cfg.runtime.samplePeriod;
            % Fixed simulated duration: the sample period is an
            % implementation setting and must not change what is tested.
            frameCount = round(2.5/samplePeriod);

            frameTime = 0.0;
            output = struct();
            for frameIdx = 1:frameCount
                [runtime, output] = onlineNrmmTrackingRuntime( ...
                    "step", runtime, localCruiseFrame(frameTime));
                frameTime = frameTime+samplePeriod;
            end

            speedMinimum = design.target.domain.speedMinimum;
            testCase.verifyFalse(output.targetCertifiedSpeedDomainValid, ...
                "The cumulative audit must remember the domain exit.");
            testCase.verifyLessThan( ...
                output.minimumReconstructedTargetSpeed, speedMinimum);
            testCase.verifyTrue( ...
                output.targetCertifiedSpeedDomainValidThisInterval, ...
                "The estimate must re-enter the certified speed domain.");
            testCase.verifyTrue( ...
                output.targetEstimate.certifiedSpeedDomainValid);
            testCase.verifyEqual( ...
                output.targetEstimate.targetVelocity, [-12.0; 0.0], ...
                "The target velocity must recover.", AbsTol=0.5);
        end

        function yawEstimateConvergesAcrossPiWrap(testCase)
            cfg = nrmmTrackingConfig();
            design = synthesizeNrmmObserverGains(cfg);
            trueHeading = pi-0.3;
            speed = 12.0;
            options = localHeadingOptions(-pi+0.3, speed);
            runtime = onlineNrmmTrackingRuntime( ...
                "initialize", cfg, options, design);
            initialError = abs(localWrapToPi( ...
                options.egoInitialYaw-trueHeading));
            samplePeriod = cfg.runtime.samplePeriod;
            % Fixed simulated duration; see above.
            frameCount = round(3.0/samplePeriod);

            frameTime = 0.0;
            output = struct();
            for frameIdx = 1:frameCount
                [runtime, output] = onlineNrmmTrackingRuntime("step", ...
                    runtime, localConstantHeadingFrame( ...
                        frameTime, trueHeading, speed));
                frameTime = frameTime+samplePeriod;
                testCase.verifyGreaterThanOrEqual(output.egoYaw, -pi);
                testCase.verifyLessThan(output.egoYaw, pi);
            end

            finalError = abs(localWrapToPi(output.egoYaw-trueHeading));
            testCase.verifyLessThan(finalError, 0.05, ...
                "The wrapped heading error must shrink across the cut.");
            testCase.verifyLessThan(finalError, initialError);
        end

        function yawConvergesTowardPositionMotionCourse(testCase)
            cfg = nrmmTrackingConfig();
            design = synthesizeNrmmObserverGains(cfg);
            trueHeading = 0.4;
            speed = 15.0;
            options = localHeadingOptions(0.0, speed);
            runtime = onlineNrmmTrackingRuntime( ...
                "initialize", cfg, options, design);
            samplePeriod = cfg.runtime.samplePeriod;
            % Fixed simulated duration; see above.
            frameCount = round(3.0/samplePeriod);

            frameTime = 0.0;
            output = struct();
            for frameIdx = 1:frameCount
                [runtime, output] = onlineNrmmTrackingRuntime("step", ...
                    runtime, localConstantHeadingFrame( ...
                        frameTime, trueHeading, speed));
                frameTime = frameTime+samplePeriod;
            end

            testCase.verifyEqual(output.yawCoursePseudoHeading, ...
                trueHeading, ...
                "Position-history velocity converges to the constant motion direction.", ...
                AbsTol=1.0e-8);
            testCase.verifyLessThan(abs(localWrapToPi( ...
                output.egoYaw-trueHeading)), 0.02, ...
                "The yaw estimate must converge onto the direction inferred from positions.");
            testCase.verifyLessThanOrEqual(abs(localWrapToPi(output.egoYaw-trueHeading)), ...
                output.egoYawErrorBound);
        end

        function inconsistentYawIntersectionPreservesThePointDynamics(testCase)
            runtime=localRuntime();baseline=runtime;
            runtime.positionErrorBound.orientationSet=nrmmSet.yaw("initialize",pi,.01);
            frame=localCruiseFrame(0);
            [changed,output]=onlineNrmmTrackingRuntime("step",runtime,frame);
            [reference,~]=onlineNrmmTrackingRuntime("step",baseline,frame);
            testCase.verifyFalse(output.orientationCertificateAvailable);
            testCase.verifyEmpty(output.orientationSet.intervals);
            testCase.verifyFalse(output.controllerErrorBound.available);
            testCase.verifyEqual(changed.bodyVelocityEstimate,reference.bodyVelocityEstimate,AbsTol=1e-12);
            testCase.verifyEqual(changed.targetState,reference.targetState,AbsTol=1e-12);
        end

        function obsoleteVelocityFieldsDoNotChangeThePublication(testCase)
            runtime=localRuntime();firstFrame=localCruiseFrame(0);
            secondFrame=firstFrame;secondFrame.vxGps=-500;secondFrame.vyGps=800;
            first=onlineNrmmTrackingRuntime("output",runtime,firstFrame);
            second=onlineNrmmTrackingRuntime("output",runtime,secondFrame);
            testCase.verifyEqual(first,second);
            testCase.verifyEqual(first.egoYaw,runtime.yawEstimate);
        end

        function uninformativeCourseLeavesTheObserverDefined(testCase)
            runtime = localRuntime();
            [runtime,~] = onlineNrmmTrackingRuntime("step",runtime,localCruiseFrame(0));
            frame = localCruiseFrame(runtime.currentTime);
            runtime.positionVelocity.point(3:4)=0;
            frame.vxGps = 0;
            frame.vyGps = 0;
            [changed,output] = onlineNrmmTrackingRuntime("step",runtime,frame);
            testCase.verifyTrue(all(isfinite(changed.bodyVelocityEstimate)));
            testCase.verifyTrue(all(isfinite(changed.targetState)));
            testCase.verifyFalse(output.yawCourseChannelValid);
            % Zero speed contradicts this test's positive-speed domain.
            testCase.verifyFalse(output.positionErrorBoundAvailable);
        end

        function offGridFramesAreRejectedBeforeTheirCourseIsUsed(testCase)
            runtime = localRuntime();
            frame = localCruiseFrame(runtime.samplePeriod);
            frame.vxGps = 0.0;
            frame.vyGps = 0.0;

            testCase.verifyError(@() onlineNrmmTrackingRuntime( ...
                "step", runtime, frame), ...
                "onlineNrmmTrackingRuntime:offSampleGrid");
            testCase.verifyError(@() onlineNrmmTrackingRuntime( ...
                "output", runtime, frame), ...
                "onlineNrmmTrackingRuntime:offSampleGrid");
        end

        function courseChannelPublishesCertifiedGeometry(testCase)
            runtime = localRuntime();

            [~, output] = onlineNrmmTrackingRuntime( ...
                "step", runtime, localCruiseFrame(0.0));

            course = nrmmEgoCourseGeometry("kinematicCourse", ...
                output.inertialVelocityEstimate, 0.0, ...
                runtime.observerDesign.yaw.courseModel.rearAxleDistance, ...
                output.inertialVelocityEstimateErrorBound, ...
                runtime.observerDesign.sensors.gyroscopeNoiseMaximum, ...
                runtime.observerDesign.yaw.courseModel ...
                    .singleTrackYawRateMismatchMaximum, ...
                runtime.observerDesign.yaw.courseModel ...
                    .sideslipDomainMaximum);
            testCase.verifyTrue(output.yawCourseChannelValid);
            testCase.verifyEqual(output.yawCourseCertifiedRadius, ...
                course.correspondence.radius, RelTol=1.0e-12);
            testCase.verifyEqual(output.yawCourseEstimatedSideslip, ...
                course.estimatedSideslip, AbsTol=0.0);
            testCase.verifyEqual(output.yawCourseSideslipErrorMaximum, ...
                course.sideslipErrorMaximum, RelTol=1.0e-12);
            testCase.verifyEqual( ...
                output.yawCourseSideslipSineErrorMaximum, ...
                output.yawCourseSideslipSpeedErrorContribution ...
                    + output.yawCourseSideslipYawRateAndModelContribution, ...
                RelTol=1.0e-12);
            testCase.verifyFalse(isfield(runtime.observerDesign.yaw, ...
                "courseGain"));
            testCase.verifyFalse(isfield(runtime.observerDesign.yaw, ...
                "accelerationGain"));
        end

        function coursePseudoHeadingRemovesKinematicSideslip(testCase)
            cfg = nrmmTrackingConfig();
            cfg.measurement.gps.positionNoiseMaximum = 0.0;
            cfg.measurement.gyroscope.noiseMaximum = 0.0;
            cfg.ego.yaw.singleTrackYawRateMismatchMaximum = 0.0;
            design = synthesizeNrmmObserverGains(cfg);
            trueYaw = 0.35;
            trueSideslip = 0.04;
            speed = 12.0;
            rearAxleDistance = cfg.ego.yaw.rearAxleDistance;
            courseAngle = trueYaw+trueSideslip;
            bodyVelocity = speed ...
                * [cos(trueSideslip); sin(trueSideslip)];
            options = struct( ...
                "initialTime", 0.0, ...
                "egoInitialPosition", [0.0; 0.0], ...
                "egoInitialYaw", trueYaw, ...
                "egoInitialBodyVelocity", bodyVelocity, ...
                "targetInitialState", ...
                    [50.0; 0.0; speed; 0.0; 0.0; 0.0], ...
                "inertialVelocityInitialization",struct("value",speed*[cos(courseAngle);sin(courseAngle)],"radius",0));
            runtime = onlineNrmmTrackingRuntime( ...
                "initialize", cfg, options, design);
            frame = struct( ...
                "time", 0.0, ...
                "xGps", 0.0, ...
                "yGps", 0.0, ...
                "vxGps", speed*cos(courseAngle), ...
                "vyGps", speed*sin(courseAngle), ...
                "longitudinalAcceleration", 0.0, ...
                "lateralAcceleration", 0.0, ...
                "yawRateMeasured", ...
                    speed*sin(trueSideslip)/rearAxleDistance, ...
                "radarRelativePosition", [50.0, 0.0]);

            output = onlineNrmmTrackingRuntime("output", runtime, frame);

            testCase.verifyTrue(output.yawCourseChannelValid);
            testCase.verifyEqual(output.yawCourseEstimatedSideslip, ...
                trueSideslip, AbsTol=1.0e-14);
            testCase.verifyEqual(output.yawCoursePseudoHeading, ...
                trueYaw, AbsTol=1.0e-14);
            testCase.verifyEqual(output.yawCourseCertifiedRadius, ...
                0.0, AbsTol=1.0e-14);
        end

        function controllerInputsConsumeSynchronizedEstimatorOutput(testCase)
            output = localSynchronizedTurningOutput();
            controllerCfg = collisionAvoidanceControllerConfig();
            controllerCfg.referenceSpeed = 10.0;
            [ego, ~, ~, target] = readControllerInputs( ...
                output, [], localControllerRoad(output.egoPositionInertial), ...
                controllerCfg);

            testCase.verifyEqual(ego.position, ...
                output.egoPositionInertial, AbsTol=1.0e-12);
            testCase.verifyEqual(ego.inertialVelocity, ...
                output.egoState([2, 5]), AbsTol=1.0e-12);
            testCase.verifyEqual(ego.modelState(6), ...
                output.egoYawRate, AbsTol=0.0);
            testCase.verifyEqual(output.egoYawRate, 0.05, AbsTol=0.0);
            testCase.verifyEqual(target.position, ...
                output.targetEstimate.targetPositionInertial, ...
                AbsTol=1.0e-12);
            testCase.verifyEqual(target.yaw, ...
                output.targetEstimate.targetHeadingInertial, AbsTol=1.0e-12);
        end
    end
end

function runtime = localRuntime()
    cfg = nrmmTrackingConfig();
    runtime = onlineNrmmTrackingRuntime( ...
        "initialize", cfg, localOptions(), ...
        synthesizeNrmmObserverGains(cfg));
end

function options = localOptions()
    options = struct("initialTime",0,"egoInitialPosition",[0;0], ...
        "egoInitialYaw",0,"egoInitialBodyVelocity",[10;0], ...
        "targetInitialState",[100;2;-12;0;0;0],"targetIdentifier","test-target", ...
        "inertialVelocityInitialization",struct("value",[10;0],"radius",.05));
end

function output = localSynchronizedTurningOutput()
% Physically synchronized turning ego and straight target inside the
% declared 50 m range; no uncertainty radius is changed to admit this case.
    cfg = nrmmTrackingConfig();
    speed = 10;
    yawRate = 0.05;
    sideslip = asin(cfg.ego.yaw.rearAxleDistance*yawRate/speed);
    velocity = speed*[cos(sideslip); sin(sideslip)];
    options = localOptions();
    options.egoInitialBodyVelocity = velocity;
    options.targetInitialState = [30; 2; 8; 0; 0; 0];
    runtime = onlineNrmmTrackingRuntime("initialize", cfg, options);
    for index = 1:3
        time = runtime.currentTime;
        angle = yawRate*time;
        position = [sin(angle), cos(angle)-1; 1-cos(angle), sin(angle)]*velocity/yawRate;
        rotation = localRotation(angle);
        inertialVelocity = rotation*velocity;
        targetPosition = [30+8*time; 2];
        frame = localFrame(time, position, (rotation.'*(targetPosition-position)).');
        frame.vxGps = inertialVelocity(1);
        frame.vyGps = inertialVelocity(2);
        frame.longitudinalAcceleration = -yawRate*velocity(2);
        frame.lateralAcceleration = yawRate*velocity(1);
        frame.yawRateMeasured = yawRate;
        [runtime, output] = onlineNrmmTrackingRuntime("step", runtime, frame);
    end
end

function options = localHeadingOptions(initialYaw, speed)
% Heading-test options: a co-moving target keeps |q| in the domain.
    options = struct( ...
        "initialTime", 0.0, ...
        "egoInitialPosition", [0.0; 0.0], ...
        "egoInitialYaw", initialYaw, ...
        "egoInitialBodyVelocity", [speed; 0.0], ...
        "targetInitialState", [50.0; 0.0; speed; 0.0; 0.0; 0.0]);
end

function frame = localFrame( ...
        time, gpsPosition, radarPosition, radarTargetIdentifier)
    frame = struct( ...
        "time", time, ...
        "xGps", gpsPosition(1), ...
        "yGps", gpsPosition(2), ...
        "vxGps", 10.0, ...
        "vyGps", 0.0, ...
        "longitudinalAcceleration", 0.0, ...
        "lateralAcceleration", 0.0, ...
        "yawRateMeasured", 0.0, ...
        "radarRelativePosition", radarPosition);
    if nargin >= 4
        frame.radarTargetIdentifier = radarTargetIdentifier;
    end
end

function frame = localCruiseFrame(time)
% Frames consistent with the localOptions single-target equilibrium:
% the ego cruises at [10; 0] m/s with zero yaw while the oncoming
% target closes at 22 m/s along the same lane.
    frame = localFrame(time, [10.0*time; 0.0], [100.0-22.0*time, 2.0]);
end

function frame = localConstantHeadingFrame(time, heading, speed)
% Constant-course GNSS frames with a co-moving target at [50; 0].
    direction = [cos(heading); sin(heading)];
    frame = struct( ...
        "time", time, ...
        "xGps", speed*time*direction(1), ...
        "yGps", speed*time*direction(2), ...
        "vxGps", speed*direction(1), ...
        "vyGps", speed*direction(2), ...
        "longitudinalAcceleration", 0.0, ...
        "lateralAcceleration", 0.0, ...
        "yawRateMeasured", 0.0, ...
        "radarRelativePosition", [50.0, 0.0]);
end

function scenario = localAnalyticScenario(cfg, frameCount)
% localAnalyticScenario Consistent noise-free ego and Sharma target frames.
%
% The ego maneuver has nonzero jerk and nonzero yaw acceleration; the
% target follows the constant-scalar-acceleration, constant-sideslip
% Sharma kinematic single track (oncoming). Positions are recovered by
% composite Simpson quadrature of the closed-form velocities, so every
% frame is consistent with the continuous truth to near machine
% precision. Frame times accumulate by repeated addition of the sample
% period exactly as the runtime advances its own clock.

    samplePeriod = cfg.runtime.samplePeriod;
    rearAxleDistance = cfg.target.domain.rearAxleDistance;
    egoRearAxleDistance = cfg.ego.yaw.rearAxleDistance;
    targetSideslip = 0.01;
    targetScalarAcceleration = 0.3;
    targetSpeedInitial = 12.0;
    targetYawInitial = pi;
    targetPositionInitial = [150.0; 3.0];
    planarCross = [0.0, -1.0; 1.0, 0.0];
    curvatureRate = sin(targetSideslip)/rearAxleDistance;

    egoYawOf = @(t) 0.1*sin(0.2*t);
    egoYawRateOf = @(t) 0.02*cos(0.2*t);
    egoYawAccelerationOf = @(t) -0.004*sin(0.2*t);
    egoSpeedOf = @(t) 15.0+0.5*sin(0.3*t);
    egoSpeedRateOf = @(t) 0.15*cos(0.3*t);
    egoSideslipOf = @(t) asin(egoRearAxleDistance ...
        * egoYawRateOf(t)/egoSpeedOf(t));
    egoSideslipRateOf = @(t) egoRearAxleDistance ...
        * (egoYawAccelerationOf(t)*egoSpeedOf(t) ...
            - egoYawRateOf(t)*egoSpeedRateOf(t)) ...
        / (egoSpeedOf(t)^2 ...
            * sqrt(1.0-(egoRearAxleDistance ...
                * egoYawRateOf(t)/egoSpeedOf(t))^2));
    egoBodyVelocityOf = @(t) egoSpeedOf(t) ...
        * [cos(egoSideslipOf(t)); sin(egoSideslipOf(t))];
    egoBodyVelocityRateOf = @(t) egoSpeedRateOf(t) ...
            * [cos(egoSideslipOf(t)); sin(egoSideslipOf(t))] ...
        + egoSpeedOf(t)*egoSideslipRateOf(t) ...
            * [-sin(egoSideslipOf(t)); cos(egoSideslipOf(t))];
    egoInertialVelocityOf = ...
        @(t) localRotation(egoYawOf(t))*egoBodyVelocityOf(t);
    targetSpeedOf = @(t) targetSpeedInitial+targetScalarAcceleration*t;
    targetYawOf = @(t) targetYawInitial+curvatureRate ...
        * (targetSpeedInitial*t+0.5*targetScalarAcceleration*t^2);
    targetCourseOf = @(t) targetYawOf(t)+targetSideslip;
    targetVelocityOf = @(t) targetSpeedOf(t) ...
        * [cos(targetCourseOf(t)); sin(targetCourseOf(t))];

    sampleCount = frameCount+1;
    times = zeros(1, sampleCount);
    for sampleIdx = 2:sampleCount
        times(sampleIdx) = times(sampleIdx-1)+samplePeriod;
    end
    egoPosition = zeros(2, sampleCount);
    targetPosition = zeros(2, sampleCount);
    targetPosition(:, 1) = targetPositionInitial;
    for sampleIdx = 1:frameCount
        egoPosition(:, sampleIdx+1) = egoPosition(:, sampleIdx) ...
            + localSimpson(egoInertialVelocityOf, ...
                times(sampleIdx), samplePeriod);
        targetPosition(:, sampleIdx+1) = targetPosition(:, sampleIdx) ...
            + localSimpson(targetVelocityOf, ...
                times(sampleIdx), samplePeriod);
    end

    egoYaw = zeros(1, sampleCount);
    targetYaw = zeros(1, sampleCount);
    egoBodyVelocity = zeros(2, sampleCount);
    targetRho = zeros(2, sampleCount);
    targetQ = zeros(2, sampleCount);
    targetS = zeros(2, sampleCount);
    for sampleIdx = sampleCount:-1:1
        sampleTime = times(sampleIdx);
        yaw = egoYawOf(sampleTime);
        yawRate = egoYawRateOf(sampleTime);
        bodyVelocity = egoBodyVelocityOf(sampleTime);
        bodyAcceleration = egoBodyVelocityRateOf(sampleTime) ...
            + yawRate*planarCross*bodyVelocity;
        rotation = localRotation(yaw);
        courseDirection = [cos(targetCourseOf(sampleTime)); ...
            sin(targetCourseOf(sampleTime))];
        targetYawRate = targetSpeedOf(sampleTime)*curvatureRate;
        targetAcceleration = ...
            targetScalarAcceleration*courseDirection ...
            + targetSpeedOf(sampleTime)*targetYawRate ...
                * planarCross*courseDirection;

        egoYaw(sampleIdx) = yaw;
        targetYaw(sampleIdx) = localWrapToPi(targetYawOf(sampleTime));
        egoBodyVelocity(:, sampleIdx) = bodyVelocity;
        targetRho(:, sampleIdx) = rotation.' ...
            * (targetPosition(:, sampleIdx)-egoPosition(:, sampleIdx));
        targetQ(:, sampleIdx) = ...
            rotation.'*targetVelocityOf(sampleTime);
        targetS(:, sampleIdx) = rotation.'*targetAcceleration;
        if sampleIdx <= frameCount
            inertialVelocity = rotation*bodyVelocity;
            frames(sampleIdx) = struct( ...
                "time", sampleTime, ...
                "xGps", egoPosition(1, sampleIdx), ...
                "yGps", egoPosition(2, sampleIdx), ...
                "vxGps", inertialVelocity(1), ...
                "vyGps", inertialVelocity(2), ...
                "longitudinalAcceleration", bodyAcceleration(1), ...
                "lateralAcceleration", bodyAcceleration(2), ...
                "yawRateMeasured", yawRate, ...
                "radarRelativePosition", ...
                    targetRho(:, sampleIdx).');
        end
    end

    scenario = struct();
    scenario.times = times;
    scenario.frames = frames;
    scenario.egoPosition = egoPosition;
    scenario.egoYaw = egoYaw;
    scenario.egoBodyVelocity = egoBodyVelocity;
    scenario.targetRho = targetRho;
    scenario.targetQ = targetQ;
    scenario.targetS = targetS;
    scenario.targetYaw = targetYaw;
end

function integralValue = localSimpson(integrand, startTime, width)
% Composite Simpson quadrature with four panels over one frame interval.
    nodes = startTime+width*(0:4)/4.0;
    weights = (width/12.0)*[1.0, 4.0, 2.0, 4.0, 1.0];
    integralValue = zeros(2, 1);
    for nodeIdx = 1:numel(nodes)
        integralValue = integralValue ...
            + weights(nodeIdx)*integrand(nodes(nodeIdx));
    end
end

function state = localTargetRk4(state, ego, domain, stepSize, substepCount)
% Pure RK4 flow of the target model, matching the runtime substeps.
    for substepIdx = 1:substepCount
        first = nrmmObserverVectorField("targetDerivative", state, ego, domain);
        second = nrmmObserverVectorField("targetDerivative",  ...
            state+0.5*stepSize*first, ego, domain);
        third = nrmmObserverVectorField("targetDerivative",  ...
            state+0.5*stepSize*second, ego, domain);
        fourth = nrmmObserverVectorField("targetDerivative",  ...
            state+stepSize*third, ego, domain);
        state = state+(stepSize/6.0) ...
            * (first+2.0*second+2.0*third+fourth);
    end
end

function road = localControllerRoad(anchorPosition)
% Global corridor for the synchronized estimator-to-controller input check.
    road=struct('centerline',anchorPosition(:).'+[-100,0;200,0], ...
        'lateralClearance',[4;4]);
end

function rotation = localRotation(yaw)
    rotation = [cos(yaw), -sin(yaw); sin(yaw), cos(yaw)];
end

function value = localWrapToPi(value)
    value = mod(value+pi, 2.0*pi)-pi;
end

function track=localRunMotionTrack(track,cfg,target,times,start)
    for j=1:numel(times)
        state=predictiveSafetyGeometry.predictTarget(target,times(j));
        radius=.015+.005*mod(j,2);
        reading=state(1:2)+radius*[cos(j);sin(j)];
        track=onlineNrmmTrackingRuntime("targetPoint",track,start+times(j),reading,0,cfg,state(3),radius);
    end
end

function cfg=localPointTestConfiguration()
    % One operating envelope covers every synthetic point-observer fixture.
    cfg=collisionAvoidanceControllerConfig();
    cfg.target.observerDomain=struct('scalarAccelerationMaximum',5,'sideslipMaximum',.06);
end
