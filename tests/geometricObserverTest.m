classdef geometricObserverTest < matlab.unittest.TestCase
    methods (TestClassSetup)
        function useProject(test)
            root=fileparts(fileparts(mfilename('fullpath')));
            test.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root,'estimator')));
            test.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root,'config')));
        end
    end

    methods (Test)
        function fourChirpMomentsRecoverAnAcceleratingTurn(test)
            [s,d,limits,truth]=localArc(15,1.5,.008,.3);
            [point,fit,cert]=kklTargetObserver.decode(s,d,limits,false);
            test.verifyTrue(cert.fullRank);
            test.verifyEqual(point,truth,AbsTol=1e-8);
            test.verifyEqual(fit,[15,1.5,.008],AbsTol=1e-8);
        end

        function fifthMomentResolvesTheConstantTurnRankResonance(test)
            lambda=1;speed=3;course=exp(.42i);orders=1:5;
            for omega=[-sqrt(2),-1,-sqrt(.5),-sqrt(.4),.4,sqrt(1/3),1,sqrt(2)]
                offsets=complex(zeros(1,5));
                for j=orders
                    kernel=@(x) exp(-x).*x.^(j-1)/factorial(j-1);
                    offsets(j)=-course*integral(@(x) kernel(x).* ...
                        localChord(x,speed,0,omega/speed),0,80,AbsTol=1e-13,RelTol=1e-13);
                end
                p=lambda/(lambda+1i*omega);
                test.verifyEqual(offsets,speed*course*(p.^orders-1)/(1i*omega),AbsTol=2e-12);
                rows=(1:4).'/lambda;
                angular=[-1i*offsets(1:4).',1i*rows.*offsets(2:5).'];
                reduced=diff(angular,2,1);
                test.verifyEqual(imag(reduced(:,2)./reduced(:,1)), ...
                    ((1:2).'*omega^2-2*lambda^2)/(omega*(lambda^2+omega^2)),AbsTol=2e-11);
                inc=diff([0,offsets]);indices=2:3;
                left=inc(indices)./inc(indices+1)-1;
                right=inc(indices+2)./inc(indices+1)-1;
                slopes=real(-1-(indices+1).*left-left.*(indices+1).*conj(2+right));
                test.verifyEqual(slopes,(indices*omega^2-1)/(1+omega^2),AbsTol=2e-11);
                test.verifyGreaterThanOrEqual(max(abs(slopes)),1/7-2e-11);
                realRows=[-ones(4,1),-1i*ones(4,1),rows,1i*rows,angular];
                four=realRows(1:3,:);
                test.verifyEqual(rank([real(four);imag(four)],1e-10),6-(abs(omega)==sqrt(2)));
                test.verifyEqual(rank([real(realRows);imag(realRows)],1e-10),6);
            end
        end

        function fourMomentsAloneRecoverMotionOnThePhysicalChart(test)
            lambda=6;bound=1/30;
            for b=bound*[-1,-.4,0,.4,1]
                for o=bound*[-1,-.5,0,.5,1]
                    speed=15;acceleration=lambda*b*speed;curvature=lambda*o/speed;
                    s=localArc(speed,acceleration,curvature,.8);
                    shift=13-7i;moments=complex(s.z(1,:),s.z(2,:))+shift;
                    inc=diff(moments);
                    left=inc(1)/inc(2)-1;right=inc(3)/inc(2)-1;
                    n=[-1-3*left,left];k=[6+6*right,-6-3*right,1];
                    cubic=real(conv(n,conj(k)));
                    candidates=roots(cubic);
                    candidates=real(candidates(abs(imag(candidates))<1e-9 & ...
                        abs(real(candidates))<=bound+1e-10));
                    test.assertNumElements(candidates,1);
                    x=candidates(1);rate=imag(polyval(n,x)/polyval(k,x));
                    centered=moments-moments(1);
                    H=(inc(1)-1i*rate*(2*x*centered(3)-centered(2)))/(2*x-1);
                    D1=(x-1)*H+1i*rate*x*centered(2);
                    W=H-1i*rate*D1;
                    test.verifyEqual([x,rate,moments(1)-D1,lambda*W], ...
                        [b,o,6-3i+shift,speed*exp(.8i)],AbsTol=1e-9);
                    % The secant from the physical root is quadratic.
                    % Evaluate its maximum over the entire admissible interval.
                    [secant,remainder]=deconv(cubic,[1,-b]);
                    test.verifyLessThan(norm(remainder),1e-10);
                    vertex=-secant(2)/(2*secant(1));
                    points=[-bound,bound,max(-bound,min(bound,vertex))];
                    test.verifyLessThan(max(polyval(secant,points)),-1/3);
                end
            end
        end

        function jointMomentErrorsBoundThePhysicalCubicResidual(test)
            lambda=6;speed=15;along=-1.5;b=along/(lambda*speed);
            s=localArc(speed,along,.006,-.7);
            error=[.002-.001i,-.0005+.0013i,.0015+.0002i,-.002-.0004i];
            readings=complex(s.z(1,:),s.z(2,:))+error;
            components=[real(error);imag(error)];
            shape=2*(components.'*components);
            rows=diff(eye(4),1,1);
            radii=sqrt(diag(rows*shape*rows.')).';
            inc=diff(readings);ratios=inc([1,3])/inc(2);
            test.assertGreaterThan(abs(inc(2)),radii(2));
            ratioErrors=(radii([1,3])+abs(ratios)*radii(2))/(abs(inc(2))-radii(2));
            for x=[-1/30,b,0,1/30]
                n=-x+(1-3*x)*(ratios(1)-1);
                k=1-6*x+6*x^2-3*x*(1-2*x)*(ratios(2)-1);
                en=abs(1-3*x)*ratioErrors(1);ek=abs(3*x*(1-2*x))*ratioErrors(2);
                bound=3*(abs(real(n*conj(k)))+abs(n)*ek+abs(k)*en+en*ek);
                test.verifyLessThanOrEqual(abs(x-b),bound);
            end
        end

        function ratioDecodesBothTurningDirectionsAndStraightCruise(test)
            for curvature=[-.008,0,.008]
                [s,d,limits,truth]=localArc(15,0,curvature,-.4);
                limits(:,2)=0;
                [point,fit,cert]=kklTargetObserver.decode(s,d,limits,false);
                test.verifyEqual(point,truth,AbsTol=1e-9);
                test.verifyEqual(fit,[15,0,curvature],AbsTol=1e-9);
                test.verifyLessThan(cert.radii(2),1e-8);
            end
        end

        function declaredConstantSpeedRunsWithTwoComplexStates(test)
            [s,~,limits,truth]=localArc(15,0,-.008,-.4);
            cfg=nrmmTrackingConfig();cfg.target.domain.scalarAccelerationMaximum=0;
            cfg.geometric.targetOrder=2;d=geometricObserverDesign(cfg).target;
            state=kklTargetObserver.initialize(s.fix,0,d);
            state.z=s.z(:,1:2);state.P(:)=0;limits(:,2)=0;
            [point,~,cert]=kklTargetObserver.decode(state,d,limits,false);
            test.verifyEqual(point,truth,AbsTol=1e-9);
            test.verifyLessThan(cert.radii(2),1e-9);
        end

        function straightMotionCanLoseRankWhileThePointRemainsFinite(test)
            [s,d,limits,truth]=localArc(12,0,0,0);
            s.z(1,:)=s.fix(1)-12*(1:d.order)/d.bandwidth;
            [point,~,cert]=kklTargetObserver.decode(s,d,limits,false);
            test.verifyFalse(cert.fullRank);
            test.verifyEqual(point,truth,AbsTol=1e-10);
            test.verifyTrue(all(isfinite(cert.radii)));
        end

        function noisyMomentsCoverPhysicalMotionAndAnAmbiguousStop(test)
            [s,d,limits,truth]=localArc(12,-1,.007,.8);
            e=[.013,-.009,.011,-.004;-.007,.005,.002,.003];
            s.z=s.z+e;s.P=2*(e.'*e)+eye(4)*1e-9;
            s.fix=s.fix+[.01;-.02];s.fixRadius=.023;
            [point,~,cert]=kklTargetObserver.decode(s,d,limits,true);
            test.verifyLessThanOrEqual(vecnorm(reshape(point-truth,2,3)).',cert.radii+1e-12);
            test.verifyGreaterThanOrEqual(cert.radii(2),norm(point(3:4)));
            test.verifyGreaterThanOrEqual(cert.radii(3),norm(point(5:6)));
        end

        function rotatingGaugeAndCommonRadarRemainInTheJointEllipsoid(test)
            [s,d,~,~]=localArc(12,0,0,0);h=.02;
            s.P=eye(d.order)*1e-6;
            exact=s.z;p=s.fix;v=[12;0];R=invariantEgoObserver.rotate(-.012,eye(2));
            for i=1:100
                sensor=.04*[cos(2*i);sin(2*i)];
                shift=[-.18;.02];rot=invariantEgoObserver.rotate(.001,eye(2))*R;
                base=rot*exact+shift+[.0001;0];p=rot*p+shift+[.0001;0];v=rot*v;
                s=kklTargetObserver.transport(s,R,shift,zeros(2,1),.0001,2*sin(.001/2));
                mass=1-d.F*ones(d.order,1);
                exact=base*d.F.'+p*(mass-d.right).'+(p+h*v)*d.right.';
                p=p+h*v;s=kklTargetObserver.advance(s,p+sensor,.04,h,d);
                error=s.z-exact;
                test.verifyLessThanOrEqual(trace((s.P\error.')*error),1+1e-9);
            end
        end

        function acceleratingChirpUsesASignedVirtualHistory(test)
            [s,d,~,~]=localArc(.25,1.5,.008,0);l=d.bandwidth;j=(1:3).';
            D=complex(s.z(1,:)-s.fix(1),s.z(2,:)-s.fix(2)).';
            lhs=l*[D(1);diff(D(1:3))];
            rhs=-1i*(.008*.25)*D(1:3)+1i*(.008*1.5)*j/l.*D(2:4)-.25+j/l*1.5;
            test.verifyEqual(lhs,rhs,AbsTol=1e-11);
            clipped=@(t) localChord(min(t,.25/1.5),.25,1.5,.008);
            clippedMoment=-integral(@(t) l*exp(-l*t).*clipped(t),0,60/l);
            test.verifyGreaterThan(abs(clippedMoment-D(1)),.005);
        end

        function brakingHistoryContinuesAcrossAnAbsorbingStop(test)
            cfg=nrmmTrackingConfig();d=geometricObserverDesign(cfg).target;
            rho=[8;-1];accel=-2;h=.4;l=d.bandwidth;j=1:d.order;
            state=kklTargetObserver.initialize(rho,0,d);
            state.z(1,:)=rho(1)+accel*j.*(j+1)/(2*l^2);
            next=kklTargetObserver.advance(state,rho,0,h,d);
            expected=zeros(1,d.order);
            for k=1:d.order
                kernel=@(t) l*exp(-l*t).*(l*t).^(k-1)/factorial(k-1);
                expected(k)=integral(@(t) kernel(t).*accel.*(t-h).^2/2,h,60/l);
            end
            test.verifyEqual(next.z(1,:),rho(1)+expected,AbsTol=1e-10);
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

        function cruisingDisplacementCorrectsYawWithoutAcceleration(test)
            c=nrmmTrackingConfig();s=invariantEgoObserver.initialize([0;0],0,[12;0],0,.6,0,c);
            hold=struct('acceleration',0,'bodyAccelerationRate',0);h=.02;
            for j=1:400
                p=invariantEgoObserver.rotate(.6,[12*h*j;0]);
                s=invariantEgoObserver.advance(s,p,[0;0],h,0,0,hold,c,[12;0],0);
            end
            test.verifyLessThan(abs(s.yaw-.6),.003);
            test.verifyEqual(s.v,[12;0],AbsTol=1e-12);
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


function [s,d,limits,truth]=localArc(v,a,k,heading)
    cfg=nrmmTrackingConfig();design=geometricObserverDesign(cfg);d=design.target;
    rho=[6;-3];s=kklTargetObserver.initialize(rho,0,d);s.P(:)=0;
    course=exp(1i*heading);
    for j=1:d.order
        fun=@(t) localChord(t,v,a,k).*d.bandwidth.*exp(-d.bandwidth*t) ...
            .*(d.bandwidth*t).^(j-1)/factorial(j-1);
        moment=-course*integral(fun,0,60/d.bandwidth,AbsTol=5e-14,RelTol=5e-14);
        s.z(:,j)=rho+[real(moment);imag(moment)];
    end
    w=v*course;f=(a+1i*k*v^2)*course;
    truth=[rho;real(w);imag(w);real(f);imag(f)];
    maxK=sin(d.domain.sideslipMaximum)/d.domain.rearAxleDistance;
    limits=[0,-2,-maxK;20,2,maxK];
end

function z=localChord(t,v,a,k)
    arc=v*t-a*t.^2/2;
    if k==0,z=arc;else,z=-expm1(-1i*k*arc)/(1i*k);end
end
