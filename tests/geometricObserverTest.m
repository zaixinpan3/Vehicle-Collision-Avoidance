classdef geometricObserverTest < matlab.unittest.TestCase
    methods (TestClassSetup)
        function useProject(test)
            root=fileparts(fileparts(mfilename('fullpath')));
            test.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root,'estimator')));
            test.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root,'config')));
        end
    end

    methods (Test)
        function rotatingArcHasExactResolvent(test)
            l=3./(1:3);v=9;k=-.03;
            test.verifyEqual(kklTargetObserver.kernel(v,0,k,l),-v./(l+1i*k*v),AbsTol=1e-12);
        end

        function backwardStopClipsAnAcceleratingHistory(test)
            l=3./(1:3);v=1.2;A=2;
            expected=-v./l+A*(-expm1(-l*v/A))./l.^2;
            test.verifyEqual(kklTargetObserver.kernel(v,A,0,l),expected,AbsTol=1e-11);
        end

        function absorbedClockRetainsItsPriorMovingHistory(test)
            l=3./(1:3);A=-2;age=.7;
            test.verifyEqual(kklTargetObserver.kernel(A*age,A,0,l), ...
                exp(-l*age).*A./l.^2,AbsTol=1e-10);
            test.verifyEqual(kklTargetObserver.kernel(0,0,.02,l),zeros(1,3));
        end

        function matchingStraightMotionDecaysAtEachPole(test)
            cfg=nrmmTrackingConfig();d=geometricObserverDesign(cfg).target;
            p=[12;-4];w=[15;0];h=.3;
            state=kklTargetObserver.initialize(p,0,d);
            next=kklTargetObserver.advance(state,p+h*w,0,h,d);
            truth=p+h*w-w./d.poles;
            test.verifyEqual(next.z-truth,(w./d.poles).*exp(-h*d.poles),AbsTol=1e-12);
            test.verifyLessThanOrEqual(vecnorm(next.z-truth),next.radius);
        end

        function pullbackRetainsTheBrakingHistoryAfterAStop(test)
            cfg=nrmmTrackingConfig();design=geometricObserverDesign(cfg).target;
            l=design.poles;rho=[8;2];nu=-.8;A=-2;k=.006;d=[.6;.8];
            state=kklTargetObserver.initialize(rho,0,design);
            expected=complex(rho(1),rho(2))+complex(d(1),d(2))*kklTargetObserver.kernel(nu,A,k,l);
            state.z=[real(expected);imag(expected)];state.radius(:)=0;
            [possible,defect]=kklTargetObserver.compatible(state,rho,nu,d,A,k,design);
            test.verifyTrue(possible);
            test.verifyLessThan(max(defect),.01);
            test.verifyFalse(kklTargetObserver.compatible(state,rho+[1;0],nu,d,A,k,design));
        end

        function sampledEgoCommutesWithAChangeOfWorldFrame(test)
            c=nrmmTrackingConfig();R=invariantEgoObserver.rotate(.9,eye(2));shift=[450;-31];
            p=[2;-4];v=[12;.3];yaw=.21;a=[-.8;.35];h=.05;
            one=invariantEgoObserver.initialize(p,yaw,v,0,0,0,c);
            two=invariantEgoObserver.initialize(R*p+shift,yaw+.9,v,0,0,0,c);
            hold=struct('acceleration',3,'bodyAccelerationRate',2);
            fix=p+h*one.w+invariantEgoObserver.rotate(yaw,a)*h^2/2;
            one=invariantEgoObserver.advance(one,fix,a,h,.01,.002,hold,c);
            two=invariantEgoObserver.advance(two,R*fix+shift,a,h,.01,.002,hold,c);
            test.verifyEqual(two.w,R*one.w,AbsTol=1e-10);
            test.verifyEqual(two.p,R*one.p+shift,AbsTol=1e-10);
            test.verifyEqual(two.yaw,one.yaw+.9,AbsTol=1e-10);
            test.verifyEqual(two.angleRadius,one.angleRadius,AbsTol=1e-10);
        end

        function matchedAccelerationRecoversAnInitialHeadingOffset(test)
            [error,radius]=localHeadingTrace([1;0]);
            test.verifyLessThan(abs(error(end)),.003);
            test.verifyLessThanOrEqual(abs(error),radius+1e-10);
        end

        function unexcitedMotionPreservesTheHeadingPrior(test)
            [error,radius]=localHeadingTrace([0;0]);
            test.verifyEqual(error,.6*ones(size(error)),AbsTol=1e-12);
            test.verifyEqual(radius,.6*ones(size(radius)),AbsTol=1e-12);
        end

        function movingCertificateRequiresAPositiveSpeedFloor(test)
            cfg=nrmmTrackingConfig();
            test.verifyLessThan(kklMovingChartBound(cfg.target.domain,300),1);
            cfg.target.domain.speedMinimum=0;
            test.verifyEqual(kklMovingChartBound(cfg.target.domain,300),Inf);
        end
    end
end

function [error,radius]=localHeadingTrace(acceleration)
    cfg=nrmmTrackingConfig();cfg.ego.domain.yawRateMaximum=0;
    cfg.measurement.gps.positionNoiseMaximum=0;
    cfg.measurement.imu.noiseMaximum=0;
    yaw=.6;h=.02;times=h*(1:400);
    ego=invariantEgoObserver.initialize([0;0],0,[0;0],0,yaw,0,cfg);
    hold=struct('acceleration',norm(acceleration),'bodyAccelerationRate',0);
    world=invariantEgoObserver.rotate(yaw,acceleration);
    error=zeros(size(times));radius=error;
    for j=1:numel(times)
        ego=invariantEgoObserver.advance(ego,world*times(j)^2/2,acceleration,h,0,0,hold,cfg);
        error(j)=yaw-ego.yaw;radius(j)=ego.angleRadius;
    end
end
