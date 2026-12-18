classdef geometricObserverTest < matlab.unittest.TestCase
    properties (TestParameter)
        curvature = struct('right',-.08,'straight',0,'left',.08)
    end

    methods (TestClassSetup)
        function useProject(test)
            root=fileparts(fileparts(mfilename('fullpath')));
            test.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root,'src','estimator')));
            test.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root,'src','controller')));
            test.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root,'src','config')));
        end
    end

    methods (Test)
        function oneChordRecoversTravelAndFinalCourseAfterBraking(test,curvature)
            % The target travels 9 m and stops after three seconds.
            beta=asin(1.6*curvature);
            initial=[7;-3;pi-.1;6;-2;beta;1.6;2.4;.95;0;0];
            final=predictiveSafetyGeometry.predictTarget(initial,5);
            chord=final(1:2)-initial(1:2);
            bearing=atan2(chord(2),chord(1));

            [course,travel]=covariantHighGain.chordBounds([pi;1],[bearing;0], ...
                norm(chord)*ones(2,1),curvature*ones(2,1),2);

            test.verifyEqual(travel,[9;9],AbsTol=1e-11);
            test.verifyEqual(course,[final(3)+beta;0],AbsTol=1e-11);
        end

        function signedCurvatureTightensBothEndsOfTheTravelInterval(test)
            [course,travel]=covariantHighGain.chordBounds([0;pi],[.4;.02], ...
                [8;10],[.02;.04],1.2);

            angles=asin([.08;.2]);
            test.verifyEqual(course(1)+[-1;1]*course(2),[.38;.42]+angles,AbsTol=1e-12);
            test.verifyEqual(travel,[8;10].*angles./sin(angles),AbsTol=1e-11);
        end

        function unresolvedChordDoesNotChooseAnOrientation(test)
            prior=[2;.3];
            [course,travel]=covariantHighGain.chordBounds(prior,[0;0],[0;.2],[-.1;.1],.4);
            [ambiguous,unrestricted]=covariantHighGain.chordBounds( ...
                prior,[2;.01],[1;2],[-.1;.1],pi+.1);

            test.verifyEqual(course,prior,AbsTol=1e-12);
            test.verifyGreaterThanOrEqual(travel(2),.2);
            test.verifyEqual(ambiguous,prior,AbsTol=1e-12);
            test.verifyEqual(unrestricted,[0;Inf],AbsTol=1e-12);
        end

        function aSemicircleRetainsTheTangentAtTheInverseSineLimit(test)
            [course,travel]=covariantHighGain.chordBounds([0;pi],[0;0], ...
                [20;20],[.1;.1],pi);

            test.verifyLessThanOrEqual(abs(course(1)-pi/2),course(2)+1e-12);
            test.verifyLessThanOrEqual(travel(1),10*pi);
            test.verifyGreaterThanOrEqual(travel(2),10*pi-1e-12);
        end

        function straightCruiseNeedsAHeadingCue(test)
            root = fileparts(fileparts(mfilename('fullpath')));
            test.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root,'scripts')));

            [~,trials] = benchmarkCovariantHighGain("straight");
            clean = trials(trials.seed==0,:);

            % At constant velocity the accelerometer cannot remove the
            % scenario's initial 0.03 rad heading offset.
            test.verifyEqual(clean.egoYawRmse(clean.method=="withoutLateralCue"), ...
                0.03,AbsTol=1e-12);
            test.verifyLessThan(clean.egoYawRmse(clean.method=="joint"),0.005);
            test.verifyEqual(height(trials),8);
            test.verifyLessThan(clean.center1sRmse(clean.method=="joint"),0.05);
        end

        function nativeHighGainReadoutPreservesTheEstimateAndUncertainty(test)
            root=fileparts(fileparts(mfilename('fullpath')));
            test.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root,'solver','nrmm')));
            test.assumeEqual(exist('nrmmHighGainDecodeMex','file'),3);
            [s,d,limits]=localArc(12,-.6,.008,.3);
            z=complex(s.z(1,:),s.z(2,:)).';s.P=.0001*(eye(4)+z*z');
            for rest=[true,false]
                [p,fit,c]=covariantHighGain.decode(s,d,limits,rest);
                [expected,parameters,bounds]=covariantHighGain.decodeMoments(s,d,limits,rest);
                test.verifyEqual(p,expected,AbsTol=1e-11);
                test.verifyEqual(fit,parameters,AbsTol=1e-11);
                test.verifyEqual(c,bounds,AbsTol=1e-10);
            end
        end
        function compiledForecastPreservesTheMomentEnvelope(test)
            root=fileparts(fileparts(mfilename('fullpath')));
            test.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root,'solver','nrmm')));
            test.assumeEqual(exist('nrmmForecastModelMex','file'),3);
            test.assumeEqual(exist('nrmmForecastRadiusMex','file'),3);
            [s,d,wide]=localArc(4,-2,.08,.6);
            time=[0,.05,.5,1,2,4];
            arc=4*min(time,2)-min(time,2).^2;
            truth=6-3i+exp(.6i)*expm1(1i*.08*arc)/(1i*.08);
            nominal=truth+.2i;
            for covariance=[0,.001]
                s.P=covariance*eye(4);
                for limits={repmat([4,-2,.08],2,1),wide}
                    expected=jordanMomentConsistency.predictionModel(s,d.bandwidth,limits{1},1,true);
                    actual=nrmmForecastModelMex(s.z,complex(s.P),s.fix,s.fixRadius,d.bandwidth,limits{1},1,true);
                    test.verifyEqual(actual.acceleration,max(abs(limits{1}(:,2))));
                    test.verifyEqual([actual.unresolved,actual.rest],[expected.unresolved,expected.rest]);
                    test.verifyEqual([actual.tailSpeed,actual.tailAcceleration], ...
                        [expected.tailSpeed,expected.tailAcceleration],AbsTol=1e-12);
                    test.verifyEqual(numel(actual.cells),numel(expected.cells));
                    radii=nrmmForecastRadiusMex(actual,time,nominal);
                    test.verifyEqual(radii,jordanMomentConsistency.forecastRadius(expected,time,nominal), ...
                        AbsTol=1e-10,RelTol=1e-10);
                    test.verifyGreaterThanOrEqual(radii,abs(truth-nominal)-1e-12);
                end
            end
        end

        function complexYawSupportPreservesPhaseAndOrdersBothShapes(test)
            [s,d]=localArc(11,1,.03,.6);
            s.P=eye(4);R=covariantHighGain.rotate(.4,eye(2));origin=[-3;4];
            moved=covariantHighGain.transport(s,R,[1;2],origin,.04,.1);
            v=s.z-origin;v=complex(v(1,:),v(2,:)).';
            test.verifyEqual(moved.transportYaw,.01*(v*v'),AbsTol=1e-12);
            old=.02*real(v*v');
            test.verifyEqual(old-moved.transportYaw,.01*(conj(v)*v.'),AbsTol=1e-12);
            s=covariantHighGain.advanceTarget(moved,moved.fix,.04,.05,d);
            test.verifyEqual(s.P,s.P',AbsTol=1e-13);
            test.verifyGreaterThan(norm(imag(s.P)),1e-4);
            data=jordanMomentConsistency.coefficients(s.z,s.P);
            z=complex(s.z(1,:),s.z(2,:)).';
            for b=[-.3,.02,.7]
                for o=[-.2,.11]
                    [~,row]=jordanMomentConsistency.affineRows(b,o,0,0);
                    polynomial=b.^(0:4)*data.quadratic*[o^2;o;1];
                    test.verifyEqual(polynomial,abs(row*z)^2-real(row*s.P*row'),AbsTol=2e-10);
                end
            end
        end

        function fullHistorySubspaceAddsAnIndependentConstraint(test)
            [s,d]=localArc(8,-1.4,.03,.45);l=d.bandwidth;
            b=-1.4/(8*l);o=.03*8/l;
            [a,da]=jordanMomentConsistency.historyColumn(b,o,[0;0]);
            truth=[6-3i;8*exp(.45i)/l];H=[ones(4,1),a];
            z=complex(s.z(1,:),s.z(2,:)).';P=diag([1,2,3,4])*.01;
            test.verifyLessThanOrEqual(abs(z-H*truth),abs(truth(2))*da+1e-12);
            [center,shape,used,ok]=jordanMomentConsistency.physicalSection(z,P,H,da,8/l);
            test.verifyTrue(used && ok);
            delta=truth-center;test.verifyLessThanOrEqual(real(delta'*(shape\delta)),1);
            [~,c]=jordanMomentConsistency.affineRows(b,o,0,0);
            direction=null([H';c]);falseMoments=z+direction(:,1);
            test.verifyLessThan(abs(c*falseMoments),1e-10);
            [~,~,used,ok]=jordanMomentConsistency.physicalSection(falseMoments,P,H,da,8/l);
            test.verifyTrue(used);test.verifyFalse(ok);
            [~,~,used,ok]=jordanMomentConsistency.physicalSection(z,zeros(4),H,da,8/l);
            test.verifyFalse(used);test.verifyTrue(ok);
        end

        function diagonalWitnessRetainsTheJointRadiusWithoutBoxLoss(test)
            model=localProjectionModel([2/3,1;1,2],0,.1);
            motion=struct('moments',model,'speed',[1;1],'headingRadius',0,'physicalHalfSize',[2;1]);
            root=[0;0;0;1;0;0;1.6;2;1;0;0];
            n=exp(1i*pi/4);
            lower=predictiveSafetyGeometry.momentFootprintLower(root,zeros(2),motion,[1,1,1],[1,1i,n]);
            r=.25+sqrt(.985/2);
            test.verifyEqual(lower,-[2+r,1+r,3/sqrt(2)+r],AbsTol=1e-10);
            test.verifyGreaterThan(lower(3),sum(lower(1:2))/sqrt(2)+.39);
        end

        function eccentricRadarProjectionDominatesBothDisksAndCoversJointSamples(test)
            stream=RandStream('mt19937ar','Seed',20261215);
            u=rand(stream,5,10000);
            n=exp(2i*pi*u(1,:));time=3*u(2,:);
            gain=-.35+.8i;sigma=.7;
            model=localProjectionModel([1,conj(gain);gain,abs(gain)^2+sigma^2],.35+.2i,.27);
            rho=model.fix+model.fixRadius*sqrt(u(3,:)).*exp(2i*pi*u(4,:));
            w=gain*rho+sigma*sqrt(1-abs(rho).^2).*exp(2i*pi*u(5,:));
            c=1+gain*time;
            ellipsoid=-hypot(abs(c),sigma*time);
            radar=real(conj(n).*c*model.fix)-abs(c)*model.fixRadius-sigma*time;
            lower=jordanMomentConsistency.forecastLower(model,time,n);
            test.verifyGreaterThanOrEqual(min(lower-max(ellipsoid,radar)),-1e-10);
            test.verifyLessThanOrEqual(max(lower-real(conj(n).*(rho+time.*w))),1e-10);
            test.verifyGreaterThan(max(lower-max(ellipsoid,radar)),.01);
        end

        function singularOrUnresolvedCellsNeverRemoveAnotherBranch(test)
            model=localProjectionModel([1,-1;-1,1],0,.1);
            test.verifyEqual(jordanMomentConsistency.forecastLower(model,1,1),0,AbsTol=1e-6);
            model.cells(2)=model.cells(1);
            model.cells(2).physical(2)=-2;
            test.verifyEqual(jordanMomentConsistency.forecastLower(model,1,1),-2,AbsTol=1e-6);
            model.cells(2).resolved=false;
            test.verifyEqual(jordanMomentConsistency.forecastLower(model,1,1),-Inf);
        end

        function directQueryContainsCurvedBrakingAndAbsorbedTargets(test)
            [s,d]=localArc(4,-2,.08,.6);s.P=.001*eye(4);
            limits=repmat([4,-2,.08],2,1);
            model=jordanMomentConsistency.predictionModel(s,d.bandwidth,limits,1,false);
            test.assertNotEmpty(model.cells);test.verifyTrue(any([model.cells.resolved]));
            time=[0,1,2,3];travel=4*min(time,2)-min(time,2).^2;
            truth=6-3i+exp(.6i)*expm1(1i*.08*travel)/(1i*.08);
            nominal=truth+.2i;
            radius=jordanMomentConsistency.forecastRadius(model,time,nominal);
            test.verifyGreaterThanOrEqual(radius,abs(truth-nominal)-1e-12);
            test.verifyLessThan(max(radius),1);
            n=exp(1i*[0,.7,-2,-2]);
            lower=jordanMomentConsistency.forecastLower(model,time,n);
            test.verifyTrue(all(isfinite(lower)));
            test.verifyLessThanOrEqual(lower,real(conj(n).*truth)+1e-10);
            test.verifyEqual(lower(3),lower(4),AbsTol=1e-9);
            model.rest=true;
            radius=jordanMomentConsistency.forecastRadius(model,time,nominal);
            test.verifyGreaterThanOrEqual(radius,abs(nominal-model.fix));
            lower=jordanMomentConsistency.forecastLower(model,time,n);
            test.verifyLessThanOrEqual(lower,real(conj(n).*model.fix)-model.fixRadius+1e-10);
            model.unresolved=true;
            radius=jordanMomentConsistency.forecastRadius(model,time,nominal);
            test.verifyGreaterThanOrEqual(radius,abs(truth-nominal));
        end

        function radarExcludesDisjointMovingCellsWithoutInventingAStop(test)
            [s,d]=localArc(4,0,0,0);
            limits=repmat([4 0 0],2,1);
            s.P=1e-4*eye(4);
            s.fixRadius=0.1;
            consistent=jordanMomentConsistency.predictionModel(s,d.bandwidth,limits,1,false);
            test.verifyNotEmpty(consistent.cells);
            s.fix(2)=s.fix(2)+2;
            disjoint=jordanMomentConsistency.predictionModel(s,d.bandwidth,limits,1,false);
            test.verifyEmpty(disjoint.cells);
            test.verifyFalse(disjoint.rest);
            test.verifyTrue(disjoint.unresolved);
            nominal=complex(s.fix(1),s.fix(2));
            radius=jordanMomentConsistency.forecastRadius(disjoint,1,nominal);
            test.verifyGreaterThanOrEqual(radius,4+s.fixRadius);
        end

        function predictiveFootprintRetainsTheTruthAndTightensTheMarginalBox(test)
            [s,d]=localArc(12,-1,.02,.4);s.fixRadius=.08;
            v=[1;1i;-1;-1i];s.P=.0001*eye(4)+.0004*(v*v');
            for fraction=[1,.5,.25,.125,0]
                limits=[12,-1,.02]+fraction*[-.6,-.5,-.005;.6,.5,.005];
                lr=1.6;beta=asin(.02*lr);
                root=[s.fix;.4-beta;12;-1;beta;lr;2.4;.95;.1;0];
                padded=root;padded(8:9)=root(8:9)+s.fixRadius;
                bounds=[limits(:,2),asin(lr*limits(:,3))];
                % Cover the complete declared cell, including the true 0.24 rad/s.
                d.domain.sideslipMaximum=max(abs(bounds(:,2)));
                d.domain.yawRateMaximum=limits(2,1)*max(abs(limits(:,3)));
                motion=struct('speed',limits(:,1),'headingRadius',.2,'courseOffsets',beta+[-.2;.2]);
                time=[0,.5,1,2];
                motion.positionRadius=s.fixRadius;
                [prior,priorCenters]=predictiveSafetyGeometry.targetMotionEnvelope(padded,bounds,time,[],d.domain,motion);
                motion.moments=jordanMomentConsistency.predictionModel(s,d.bandwidth,limits,d.domain.yawRateMaximum,false);
                motion.physicalHalfSize=root(8:9);
                [bounded,centers]=predictiveSafetyGeometry.targetMotionEnvelope(padded,bounds,time,[],d.domain,motion);
                test.verifyGreaterThanOrEqual(centers([1 3],:),priorCenters([1 3],:));
                test.verifyLessThanOrEqual(centers([2 4],:),priorCenters([2 4],:));
                test.verifyTrue(any(centers(:)~=priorCenters(:)));
                test.verifyLessThan(prod(bounded(8:9,2:end),1),prod(prior(8:9,2:end),1));
                joint=predictiveSafetyGeometry.restrictToMomentFootprint(bounded,padded,bounds,motion,time);
                test.verifyLessThanOrEqual(joint(8:9,:),bounded(8:9,:)+1e-12);
                if fraction<=.25
                    test.verifyLessThan(prod(joint(8:9,3)),prod(bounded(8:9,3)));
                end
                truth=predictiveSafetyGeometry.predictTarget(root,time);
                corners=root(10:11)+root(8:9).*[-1,1,1,-1;-1,-1,1,1];
                for j=1:numel(time)
                    relative=covariantHighGain.rotate(-bounded(3,j),truth(1:2,j)-bounded(1:2,j));
                    test.verifyGreaterThanOrEqual(relative,centers([1 3],j)-1e-10);
                    test.verifyLessThanOrEqual(relative,centers([2 4],j)+1e-10);
                    world=truth(1:2,j)+covariantHighGain.rotate(truth(3,j),corners);
                    local=covariantHighGain.rotate(-bounded(3,j),world-bounded(1:2,j));
                    test.verifyLessThanOrEqual(max(abs(local-bounded(10:11,j)),[],2),bounded(8:9,j)+1e-10);
                    local=covariantHighGain.rotate(-joint(3,j),world-joint(1:2,j));
                    test.verifyLessThanOrEqual(max(abs(local-joint(10:11,j)),[],2),joint(8:9,j)+1e-10);
                end
            end
        end

        function fixedSpeedCancelsCorrelatedCornerTranslation(test)
            % At speed 4 and bandwidth 2, |W|=2. Here rho=2-W, so
            % the body point at longitudinal offset 2 is exactly fixed.
            factor=[-.5;.5];
            cell=struct('physical',[0;2],'gram',factor*factor','resolved',true, ...
                'pair',[0;0],'width',[0;0]);
            model=struct('origin',0,'speed',4,'bandwidth',2,'unresolved',false, ...
                'tailSpeed',0,'rest',false,'cells',cell);
            root=[0;0;0;4;0;0;1.6;.1;.1;2;0];
            motion=struct('physicalHalfSize',root(8:9),'moments',model,'speed',[4;4]);
            box=root;box(8:9)=5;
            tight=predictiveSafetyGeometry.restrictToMomentFootprint(box,root,zeros(2),motion,0);
            test.verifyLessThanOrEqual(tight(8:9)+abs(tight(10:11)-[2;0]),.151*ones(2,1));
            test.verifyGreaterThanOrEqual(tight(8:9)-abs(tight(10:11)-[2;0]),.1*ones(2,1));
        end

        function jointFootprintRecheckCoversConditionalCornersAcrossAStop(test)
            % The physical section is an outer image on this whole cell.
            % Exercise both sides of the turn-rate and acceleration intervals.
            lambda=2;w0=2+.1i;sigma=.36;s=-.65+.3i;position=5+2i;
            factor=[s,.12;sigma,0];pair=[-.22;.09];width=[.01;.015];
            cell=struct('physical',[position;w0],'gram',factor*factor','resolved',true, ...
                'pair',pair,'width',width);
            model=struct('origin',-2+.3i,'fix',2+2i,'fixRadius',.15,'speed',5, ...
                'bandwidth',lambda,'unresolved',false,'tailSpeed',0,'rest',false,'cells',cell);
            root=[0;0;0;4;-2;.05;1.6;2.4;.95;.3;-.1];
            motion=struct('physicalHalfSize',root(8:9),'moments',model);
            limits=[-3,-.15;0,.15];time=[0,.5,1,3,4];
            boxes=repmat(root,1,numel(time));boxes(3,:)=.38;boxes(8:9,:)=30;
            tight=predictiveSafetyGeometry.restrictToMomentFootprint(boxes,root,limits,motion,time);
            test.verifyLessThan(max(tight(8:9,:),[],'all'),12);
            vertices=root(10:11)+root(8:9).*[-1,1,1,-1;-1,-1,1,1];
            corners=complex(vertices(1,:),vertices(2,:)).';
            for u=[0,.8i,-.9i,.68+.68i,-.7-.7i,exp(.53i)]
                w=w0+sigma*u;
                for b=pair(1)+[-width(1),width(1)]
                    duration=min(lambda*time,-1/b);arc=duration.*(1+b*duration/2);
                    for o=pair(2)+[-width(2),width(2)]
                        yaw=angle(w)+o*arc-asin(root(7)*o/abs(w));
                        for phase=[0,pi/2,pi,3*pi/2]
                            rho=model.origin+position+s*u+.12*sqrt(max(0,1-abs(u)^2))*exp(1i*phase);
                            points=rho+w*expm1(1i*o*arc)/(1i*o)+corners.*exp(1i*yaw);
                            local=points.*exp(-1i*tight(3,:));
                            test.verifyLessThanOrEqual(max(abs(real(local)-tight(10,:)),[],1),tight(8,:)+1e-12);
                            test.verifyLessThanOrEqual(max(abs(imag(local)-tight(11,:)),[],1),tight(9,:)+1e-12);
                        end
                    end
                end
            end
            motion.moments.tailSpeed=.02;
            test.verifyEqual(predictiveSafetyGeometry.restrictToMomentFootprint(boxes,root,limits,motion,time),boxes);
            motion.moments.tailSpeed=0;motion.moments.rest=true;motion.moments.fix=-15-3i;
            combined=predictiveSafetyGeometry.restrictToMomentFootprint(boxes,root,limits,motion,time);
            extent=motion.moments.fixRadius+max(abs(corners));
            center=motion.moments.fix*exp(-.38i);
            test.verifyGreaterThanOrEqual(combined(8,:),abs(real(center)-combined(10,:))+extent-1e-11);
        end

        function conditionalChainRecoversAnAcceleratingTurn(test)
            [s,d,limits,truth]=localArc(15,1.5,.008,.3);
            [point,fit,cert]=covariantHighGain.decode(s,d,limits,false);
            test.verifyTrue(cert.usedMomentIdentity);
            test.verifyEqual(point,truth,AbsTol=1e-8);
            test.verifyEqual(fit,[15,1.5,.008],AbsTol=1e-8);
        end

        function theOnlineObserverRejectsAnUnrelatedDesign(test)
            cfg=nrmmTrackingConfig();
            test.verifyError(@()onlineNrmmTrackingRuntime("initialize",cfg,struct(), ...
                struct('target',struct('order',2))),"onlineNrmmTrackingRuntime:incompatibleDesign");
        end

        function targetDetectionsCannotSteerTheEgoEstimate(test)
            cfg=nrmmTrackingConfig();
            options=struct('egoInitialPosition',[0;0],'egoInitialBodyVelocity',[10;0], ...
                'targetInitialState',[30;1;-5;0;0;0]);
            first=onlineNrmmTrackingRuntime("initialize",cfg,options);
            second=first;
            for j=1:20
                t=first.currentTime;
                frame=struct('time',t,'xGps',10*t,'yGps',0,'longitudinalAcceleration',0, ...
                    'lateralAcceleration',0,'yawRateMeasured',0,'radarRelativePosition',[30-15*t;1]);
                first=onlineNrmmTrackingRuntime("step",first,frame);
                frame.radarRelativePosition=[20+t;-3];
                frame.radarDetectionAvailable=j<5 || j>13;
                if ~frame.radarDetectionAvailable,frame.radarRelativePosition=nan(2,1);end
                second=onlineNrmmTrackingRuntime("step",second,frame);
                test.verifyEqual(first.ego,second.ego);
            end
            test.verifyGreaterThan(norm(first.targetState-second.targetState),5);
            test.verifyEqual(first.lastRadarTime,second.lastRadarTime);
        end

        function continuingTrackCannotSilentlyDiscardItsJointShape(test)
            cfg=collisionAvoidanceControllerConfig();
            track=onlineNrmmTrackingRuntime("targetPoint",[],0,[12;1],0,cfg);
            track.targetChain=rmfield(track.targetChain,"P");
            test.verifyError(@() onlineNrmmTrackingRuntime("targetPoint",track, ...
                cfg.outputFeedback.sensorPeriod,[12.1;1],0,cfg), ...
                "onlineNrmmTrackingRuntime:incompatibleTrack");
        end

        function commonCascadeReproducesTheConditionalDynamics(test)
            design=covariantHighGain.parameters(nrmmTrackingConfig());
            gains=design.highGain;
            x=[2+3i;1-.4i;.2i;.1-.2i;.4;21+3i;1+.2i;-.1+.3i;.1;2+3.1i;21+4i];
            accel=-.4+.1i;rate=-.13;
            dx=covariantHighGain.jointFlow(x,accel,rate,NaN,gains,true);
            le=gains.egoPole;lt=gains.targetPole;
            v=le*(exp(-1i*x(5))*x(2)+x(4));
            dp=x(10)-x(1);dr=x(11)-x(6);
            test.verifyEqual(dx(1:2),le*[x(2)+2*dp;dp],AbsTol=1e-12);
            test.verifyEqual(dx(3:4)+1i*rate*x(3:4), ...
                le*[x(4)-2*x(3);accel/le^2-x(3)],AbsTol=1e-12);
            test.verifyEqual(dx(6:9)+1i*rate*x(6:9), ...
                lt*[x(7)+3*dr;x(8)+3*dr;dr;x(7)-3*x(8)-x(9)]-[v;0;0;0],AbsTol=1e-12);
        end

        function nominalResidualIsTheMovingSectionInAngularCoordinates(test)
            z=[2+4i;1+.4i;-.6+.8i;-.5-.3i];
            x=covariantHighGain.companion(z);
            [n,k]=jordanMomentConsistency.residualBasis(-diff(z));
            [g,h,turn,r]=covariantHighGain.fitMotion(n,k,.15,10);
            [~,c]=jordanMomentConsistency.affineRows(h/g,g*turn,0,0);
            [~,~,~,pointResidual]=covariantHighGain.point(x,6,.15,10);
            test.verifyGreaterThan(g,0);
            test.verifyEqual(r,-g*(c*z),AbsTol=2e-13);
            test.verifyEqual(pointResidual,r,AbsTol=2e-13);
        end

        function turnProjectionResolvesBothSignsAndTheClippedEndpoint(test)
            % At the initial angle N = delta1-delta2 and K = delta2.
            [n,k]=jordanMomentConsistency.residualBasis([1+.04i;1;.6]);
            [~,~,left,r]=covariantHighGain.fitMotion(n,k,.1,1);
            [~,~,right]=covariantHighGain.fitMotion(conj(n),conj(k),.1,1);
            [~,~,clipped,remaining]=covariantHighGain.fitMotion(n,k,.01,1);
            test.verifyEqual([left,right,clipped],[.04,-.04,.01],AbsTol=1e-14);
            test.verifyEqual([r,remaining],[0,.03i],AbsTol=1e-14);
        end

        function currentSpeedBoundLimitsTurnBeforeThePositionReadout(test)
            [s,d,~,truth]=localArc(6,0,0,0);
            % One noisy moment gives k0=.04 at cruise. With v<=6,
            % a=0 and |curvature|<=.01, the endpoint is k=.01.
            s.z(2,1)=s.z(2,1)+.04;
            s.P=.04^2*eye(4);
            s.channelRadius(:)=.04;
            d.iterations=1;
            limits=[0,0,-.01;6,0,.01];
            [p,~,cert]=covariantHighGain.decode(s,d,limits,false);
            test.verifyEqual(cert.residual,.03,AbsTol=1e-12);
            test.verifyEqual(p(1:2),truth(1:2)+[-.0004;.12],AbsTol=1e-12);
        end

        function aCommonStationaryPositionHasNoDistinguishedTurn(test)
            z=(12-4i)*ones(4,1);
            [p,v,a,r]=covariantHighGain.point(covariantHighGain.companion(z),6,.15,10);
            test.verifyEqual([p;v;a;r],[z(1);0;0;0],AbsTol=1e-14);
            [n,k]=jordanMomentConsistency.residualBasis([1;0;2]);
            [~,~,turn,residual]=covariantHighGain.fitMotion(n,k,.1,1);
            test.verifyEqual([turn,residual],[0,1],AbsTol=1e-14);
        end

        function companionCoordinatesCommuteWithRigidTransport(test)
            [s,d]=localArc(13,-.4,.005,-.1);
            z=complex(s.z(1,:),s.z(2,:)).';
            rotation=exp(.7i); shift=-3+2i;
            x=covariantHighGain.companion(z);
            y=covariantHighGain.companion(rotation*z+shift);
            test.verifyEqual(y,rotation*x+[shift;0;0;0],AbsTol=1e-13);
            [p,v,a]=covariantHighGain.point(x,d.bandwidth,d.turnLimit,d.iterations);
            [pr,vr,ar]=covariantHighGain.point(y,d.bandwidth,d.turnLimit,d.iterations);
            test.verifyEqual([pr;vr;ar],rotation*[p;v;a]+[shift;0;0],AbsTol=1e-10);
        end

        function twoRowDecoderCoversBothIndividualRowSingularities(test)
            v=1.4;heading=.37;o=-.021;lambda=6;
            for b=[-1.7,0,1/3,5/13,.5]
                s=localArc(v,b*lambda*v,o*lambda/v,heading);
                z=complex(s.z(1,:),s.z(2,:)).';
                [L,c]=jordanMomentConsistency.affineRows(b,o,0,0);
                test.verifyEqual(L*ones(4,1),[1;0],AbsTol=1e-12);
                test.verifyEqual(c*z,0,AbsTol=4e-11);
                test.verifyEqual(L*z,[6-3i;v*exp(1i*heading)/lambda],AbsTol=5e-10);
            end
            [s,d,limits,truth]=localArc(15,-.6,.008,heading);
            s.fix=s.fix+[1;-2];s.fixRadius=3;
            limits(:,:)=repmat([15,-.6,.008],2,1);
            [point,~,cert]=covariantHighGain.decode(s,d,limits,false);
            test.verifyEqual(point,truth,AbsTol=1e-8);
            test.verifyLessThan(cert.radii(1),3);
        end

        function conditionedJointImageMatchesWhitenedNullSpace(test)
            G=[.2,.8,.3;.1,-.3,.6;.7,.5,-.1;-.4,.2,.9];P=G*G.';
            z=[.2-.1i;.01+.13i;.12+.04i;-.08i];
            [L,c]=jordanMomentConsistency.affineRows(.22,-.8,0,0);
            [center,shape,~,valid]=jordanMomentConsistency.sectionImage(z,P,L,c,0,0);
            row=c*G;u=-pinv(row)*(c*z);basis=null(row);
            map=sqrt(1-norm(u)^2)*L*G*basis;
            test.verifyTrue(valid);
            test.verifyEqual(center,L*(z+G*u),AbsTol=1e-12);
            test.verifyEqual(shape,map*map',AbsTol=1e-12);
            % Attain the boundary in a direction mixing position and speed.
            select=[1+.3i,-.4i];v=(select*map)'/norm(select*map);
            test.verifyEqual(abs(select*map*v)^2,real(select*shape*select'),AbsTol=1e-12);
            [point,small,~,ok]=jordanMomentConsistency.sectionImage([1;0;0;0],eye(4),L,[1,0,0,0],0,0);
            test.verifyTrue(ok);test.verifyEqual(small,zeros(2));test.verifyEqual(point,zeros(2,1));
            for offset=[0,1]
                z0=[0;offset;0;0];P0=diag([1,0,0,0]);
                [point,full,~,ok]=jordanMomentConsistency.sectionImage(z0,P0,L,[0,1,0,0],0,0);
                test.verifyEqual(ok,offset==0);
                if ok
                    test.verifyEqual(point,L*z0);test.verifyEqual(full,L*P0*L');
                end
            end
        end

        function parameterCellDisksCoverOffCenterMotion(test)
            P=diag([.002,.001,.003,.002])+1.2*ones(4);
            lambda=6;v=2.3;pair=[.41;-.17];width=[.11;.04];
            for b=pair(1)+[-1,.18,1]*width(1)
                for o=pair(2)+[-1,.2,1]*width(2)
                    s=localArc(v,lambda*b*v,o*lambda/v,.63);
                    z=complex(s.z(1,:),s.z(2,:)).'+20-11i;
                    z=z+sqrtm(P)*[.5i;-.3;.6;.19i];
                    [center,radius]=jordanMomentConsistency.cellDisks(z,P,pair,width);
                    test.verifyLessThanOrEqual(abs([26-14i;v*exp(.63i)/lambda]-center),radius);
                end
            end
        end

        function projectedMomentDiskContainsThePhysicalPair(test)
            lambda=6;course=.7;
            for v=[.08,12]
                for a=[-1.6,0,1.6]
                    for k=[-.008,.008]
                        [s,d,limits]=localArc(v,a,k,course);
                        b=a/(lambda*v);o=k*v/lambda;
                        noise=[.002,.005,-.002,.003;.001,-.004,-.002,.001];
                        P=2*(noise.'*noise);
                        [bp,op]=jordanMomentConsistency.prior(lambda,limits,d.domain.yawRateMaximum);
                        data=jordanMomentConsistency.coefficients(s.z+noise,P);
                        abc=([1,b,b^2,b^3,b^4]*data.quadratic);
                        test.verifyLessThanOrEqual(polyval(abc,o),1e-13);
                        [br,orr]=jordanMomentConsistency.project(data,bp,op);
                        test.verifyLessThanOrEqual([br(1),orr(1)],[b,o]);
                        test.verifyGreaterThanOrEqual([br(2),orr(2)],[b,o]);
                        [~,~,cert]=covariantHighGain.decode(s,d,limits,false);
                        test.verifyLessThanOrEqual(cert.movingBounds(1,:),[v,a,k]+1e-10);
                        test.verifyGreaterThanOrEqual(cert.movingBounds(2,:),[v,a,k]-1e-10);
                    end
                end
            end
        end

        function bothResidualsKeepNoisyMovingArcsInEveryChart(test)
            for a=[-1.5,0,1.5]
                for k=[-.008,.008]
                    [s,d]=localArc(.1,a,k,-.4);
                    b=a/(.1*d.bandwidth);o=.1*k/d.bandwidth;
                    err=[.002+.001i;-.003+.001i;-.002i;.004];
                    s.P=err*err';s.z=s.z+[real(err).';imag(err).'];
                    s.fix=s.fix+[.003;.004];s.fixRadius=.005;
                    data=jordanMomentConsistency.coefficients(s.z,s.P);
                    for prior={[b;b],[-Inf;Inf]}
                        [~,~,boxes,count]=jordanMomentConsistency.project(data,prior{1},[-1;1],s);
                        box=boxes(:,1:count);
                        test.verifyTrue(any(box(1,:)<=b & b<=box(2,:) & box(3,:)<=o & o<=box(4,:)));
                    end
                end
            end
        end

        function currentFixNarrowsTurnsWhenLaterMomentsAreUncertain(test)
            % Unit scaled speed, straight course. Only z3 and z4 have error.
            s=struct('z',[-1:-1:-4;zeros(1,4)],'fix',[0;0],'fixRadius',.01, ...
                'P',diag([0,0,4,4]));
            data=jordanMomentConsistency.coefficients(s.z,s.P);
            [~,outer]=jordanMomentConsistency.project(data,[0;0],[-1;1]);
            [~,inner]=jordanMomentConsistency.project(data,[0;0],[-1;1],s);
            test.verifyEqual(outer,[-1;1]);
            test.verifyEqual(inner,[-.01;.01],AbsTol=3e-6);
            test.verifyLessThanOrEqual(inner(1),0);
            test.verifyGreaterThanOrEqual(inner(2),0);
        end

        function currentFixRulesOutAnInconsistentHistoryEvenWithNoTurn(test)
            [s,~]=localArc(8,0,0,0);
            s.fix(2)=s.fix(2)+.1;
            data=jordanMomentConsistency.coefficients(s.z,s.P);
            [~,~,~,withoutFix]=jordanMomentConsistency.project(data,[0;0],[0;0]);
            [~,~,~,withFix]=jordanMomentConsistency.project(data,[0;0],[0;0],s);
            test.verifyGreaterThan(withoutFix,0);
            test.verifyEqual(withFix,0);
        end

        function complexMomentProjectionAttainsItsRadiusAtSingularShape(test)
            q=[.3,-1.2,.8,0];p=[0,.45,-.6,.7];o=-.27;
            H=[.1,-.3;.4,.8;.7,-.1;.15,-.5];P=H*H.';
            L=kron(q,eye(2))-o*kron(p,[0,-1;1,0]);
            radius=sqrt(q*P*q.'+o^2*p*P*p.');
            map=L*kron(H,eye(2));
            test.verifyEqual(map*map.',radius^2*eye(2),AbsTol=1e-14);
            direction=[cos(.8);sin(.8)];
            witness=map.'*direction/radius;
            test.verifyEqual(norm(witness),1,AbsTol=1e-14);
            test.verifyEqual(map*witness,radius*direction,AbsTol=1e-14);
        end

        function quadraticSectionsKeepBothTailsTangenciesAndZeroIncrements(test)
            hull=@jordanMomentConsistency.quadraticHull;
            test.verifyEqual(hull(-1,0,1,-2,3),[-2;3]);
            test.verifyEqual(hull(-1,0,1,0,2),[1;2],AbsTol=1e-12);
            test.verifyEqual(hull(1,-2,1,-2,3),[1;1],AbsTol=1e-12);
            test.verifyEqual(hull(0,2,-1,-2,3),[-2;.5],AbsTol=1e-12);
            test.verifyEqual(hull(0,0,1,-2,3),[Inf;-Inf]);
            z=[2,4,4,-1;-5,3,3,2];b=.2;o=-.28;
            data=jordanMomentConsistency.coefficients(z,zeros(4));
            moments=complex(z(1,:),z(2,:)).';
            N=[3*b-1,2-5*b,2*b-1,0]*moments;
            K=[0,3*b-1,1-6*b^2,-3*b*(1-2*b)]*moments;
            test.verifyEqual(polyval([1,b,b^2,b^3,b^4]*data.quadratic,o),abs(N-1i*o*K)^2,AbsTol=1e-12);
            data=jordanMomentConsistency.coefficients(repmat(z(:,1),1,4),zeros(4));
            [br,orr]=jordanMomentConsistency.project(data,[-Inf;Inf],[-1;1]);
            test.verifyEqual(br,[-Inf;Inf]);test.verifyEqual(orr,[-1;1]);
        end

        function fixedSpeedAndAccelerationIdentifyTurnRateInThePresenceOfCommonShift(test)
            [s,d,limits]=localArc(12,0,.008,-.4);
            s.P=9*ones(4);s.z=s.z+[25;-43];s.fix=s.fix+[25;-43];
            data=jordanMomentConsistency.coefficients(s.z,s.P);
            [br,orr]=jordanMomentConsistency.project(data,[0;0],[-1;1]);
            o=.008*12/d.bandwidth;
            test.verifyEqual(br,[0;0]);
            test.verifyLessThanOrEqual(orr(1),o);
            test.verifyGreaterThanOrEqual(orr(2),o);
            test.verifyLessThan(diff(orr),1e-4);
            limits(:,1)=12;limits(:,2)=0;
            [~,~,cert]=covariantHighGain.decode(s,d,limits,false);
            test.verifyLessThan(diff(cert.movingBounds(:,3)),diff(limits(:,3)));
        end

        function affineGnssChordPreservesConstantVelocity(test)
            cfg=nrmmTrackingConfig();
            p=[4;-1];v=[9;.3];yaw=.7;h=.05;
            s=covariantHighGain.initializeEgo(p,yaw,v,0,0,0,cfg);
            limits=struct('acceleration',0,'bodyAccelerationRate',0);
            next=covariantHighGain.advanceEgo(s,p+h*s.w,[0;0],h,0,0,limits,cfg);
            test.verifyEqual(next.p,p+h*s.w,AbsTol=1e-12);
            test.verifyEqual(next.v,v,AbsTol=1e-12);
            test.verifyEqual(next.yaw,yaw,AbsTol=1e-12);
        end

        function aOneSidedSpeedBoundDoesNotPullThePointTowardItsMidpoint(test)
            cfg=nrmmTrackingConfig();
            cfg.ego.domain.speedMinimum=0;
            p=[0;0];v=[.8;0];h=.0125;
            s=covariantHighGain.initializeEgo(p,0,v,0,0,9,cfg);
            limits=struct('acceleration',0,'bodyAccelerationRate',0);
            % The longitudinal interval [0,8] covers the measured motion.
            % Its midpoint is unrelated to the true speed.
            next=covariantHighGain.advanceEgo(s,h*v,[0;0],h,0,0,limits,cfg,[4;0],4);
            test.verifyEqual(next.v,v,AbsTol=1e-12);
            test.verifyLessThanOrEqual(norm(next.v-next.reachableVelocity),next.reachableRadius);
            % If the estimate lies below [1,1.2], only the nearest endpoint
            % is needed to restore consistency with the speed constraint.
            truth=[1.05;0];
            next=covariantHighGain.advanceEgo(s,h*truth,[0;0],h,0,0,limits,cfg,[1.1;0],.1);
            test.verifyEqual(next.v,[1;0],AbsTol=1e-12);
            test.verifyLessThanOrEqual(norm(next.v-truth),next.velocityRadius);
        end

        function conditionalEgoChainPreservesTheVelocityDiskAcrossATurn(test)
            cfg=nrmmTrackingConfig();
            p=[4;-1];v=[9;.3];yaw=.7;h=.05;
            s=covariantHighGain.initializeEgo(p,yaw,v,0,.04,.1,cfg);
            limits=struct('acceleration',1,'bodyAccelerationRate',.1);
            next=covariantHighGain.advanceEgo(s,p+h*s.w,[.01;0],h,.02,.001,limits,cfg);
            trueVelocity=covariantHighGain.rotate(-.0205,v+[.05;.02]);
            test.verifyLessThanOrEqual(norm(next.v-trueVelocity),next.velocityRadius);
            test.verifyLessThanOrEqual(abs(next.yaw-(yaw+.0205)),next.angleRadius);
        end

        function noisyHoldsEncloseBothTransformedEgoErrorsDuringVariableYaw(test)
            cfg=nrmmTrackingConfig();h=.0125;pole=cfg.highGain.egoPole;
            v=10;p=complex(0);heading=@(t).4+.1*t+.05*(1-cos(t));
            s=covariantHighGain.initializeEgo([0;0],.4,[v;0],0,0,0,cfg);
            bounds=struct('acceleration',1.5,'bodyAccelerationRate',.5,'yawAcceleration',.05);
            excess=zeros(4,320);
            for j=1:size(excess,2)
                t=j*h;psi=heading(t);
                p=p+v*h*sum(exp(1i*heading([t-h,t-h/2,t])).*[1,4,1])/6;
                turn=psi-heading(t-h)+.001*h*cos(j);
                fix=[real(p);imag(p)]+.08*[cos(2*j);sin(2*j)];
                a=[.02*sin(j);v*(.1+.05*sin(t))];
                s=covariantHighGain.advanceEgo(s,fix,a,h,turn,.001*h,bounds,cfg);
                e=s.b+exp(1i*psi)*s.m-[p;v*exp(1i*psi)/pole];
                excess(:,j)=[abs([e(1);e(2)-e(1)])-s.chainRadius; ...
                    norm(s.p-[real(p);imag(p)])-s.positionRadius;norm(s.v-[v;0])-s.velocityRadius];
            end
            test.verifyLessThanOrEqual(max(excess,[],'all'),1e-10);
        end

        function conditionalResidualResolvesBothTurningDirectionsAndStraightCruise(test)
            for curvature=[-.008,0,.008]
                [s,d,limits,truth]=localArc(15,0,curvature,-.4);
                limits(:,2)=0;
                [point,fit,cert]=covariantHighGain.decode(s,d,limits,false);
                test.verifyEqual(point,truth,AbsTol=1e-9);
                test.verifyEqual(fit,[15,0,curvature],AbsTol=1e-9);
                test.verifyLessThan(cert.radii(2),1e-8);
            end
        end

        function constantSpeedUsesTheSameConditionalChain(test)
            [s,d,limits,truth]=localArc(15,0,-.008,-.4);
            limits(:,2)=0;
            [point,~,cert]=covariantHighGain.decode(s,d,limits,false);
            test.verifyEqual(point,truth,AbsTol=1e-9);
            test.verifyLessThan(cert.radii(2),1e-9);
        end

        function straightMotionCanLoseRankWhileThePointRemainsFinite(test)
            [s,d,limits,truth]=localArc(12,0,0,0);
            s.z(1,:)=s.fix(1)-12*(1:d.order)/d.bandwidth;
            [point,~,cert]=covariantHighGain.decode(s,d,limits,false);
            test.verifyTrue(cert.usedMomentIdentity);
            test.verifyEqual(point,truth,AbsTol=1e-10);
            test.verifyTrue(all(isfinite(cert.radii)));
        end

        function noisyMomentsCoverPhysicalMotionAndAnAmbiguousStop(test)
            [s,d,limits,truth]=localArc(12,-1,.007,.8);
            e=[.013,-.009,.011,-.004;-.007,.005,.002,.003];
            s.z=s.z+e;s.P=2*(e.'*e)+eye(4)*1e-9;
            s.fix=s.fix+[.01;-.02];s.fixRadius=.023;
            [point,~,cert]=covariantHighGain.decode(s,d,limits,true);
            test.verifyLessThanOrEqual(vecnorm(reshape(point-truth,2,3)).',cert.radii+1e-12);
            test.verifyGreaterThanOrEqual(cert.radii(2),norm(point(3:4)));
            test.verifyGreaterThanOrEqual(cert.radii(3),norm(point(5:6)));
        end

        function radarChordHasUnitSteadyStateGainInEachChannel(test)
            [s,d]=localArc(12,0,0,0);
            h=d.samplePeriod;radius=.04;
            d.domain.accelerationNormBound=0;
            s.fixRadius=radius;s.channelRadius(:)=radius;
            steady=covariantHighGain.advanceTarget(s,s.fix,radius,h,d);
            test.verifyEqual(steady.channelRadius,radius*ones(d.order,1),AbsTol=1e-14);
            s.channelRadius(:)=0;
            step=covariantHighGain.advanceTarget(s,s.fix,radius,h,d);
            test.verifyEqual(step.channelRadius,radius*gammainc(h*d.bandwidth,(1:d.order).'),AbsTol=1e-14);
        end

        function rotatingGaugeAndCommonRadarRemainInTheJointEllipsoid(test)
            [s,d,~,~]=localArc(12,0,0,0);h=.02;
            s.P=eye(d.order)*1e-6;
            exact=s.z;p=s.fix;v=[12;0];R=covariantHighGain.rotate(-.012,eye(2));
            for i=1:100
                sensor=.04*[cos(2*i);sin(2*i)];
                shift=[-.18;.02];rot=covariantHighGain.rotate(.001,eye(2))*R;
                base=rot*exact+shift+[.0001;0];p=rot*p+shift+[.0001;0];v=rot*v;
                s=covariantHighGain.transport(s,R,shift,zeros(2,1),.0001,2*sin(.001/2));
                mass=1-d.F*ones(d.order,1);
                exact=base*d.F.'+p*(mass-d.right).'+(p+h*v)*d.right.';
                p=p+h*v;s=covariantHighGain.advanceTarget(s,p+sensor,.04,h,d);
                error=s.z-exact;
                error=complex(error(1,:),error(2,:)).';
                test.verifyLessThanOrEqual(abs(error),s.channelRadius+1e-12);
                test.verifyLessThanOrEqual(real(error'*(s.P\error)),1+1e-9);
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

        function jointShapeCoversAnAbsorbingStopInsideTheSample(test)
            d=covariantHighGain.parameters(nrmmTrackingConfig()).target;
            j=(1:d.order).';l=d.bandwidth;h=.4;stop=.2;
            % p(t)=-[stop-t]_+^2. After the stop the error-free history
            % decays under the homogeneous Jordan flow, with zero input.
            z0=-stop^2-2*stop*j/l-j.*(j+1)/l^2;
            s=covariantHighGain.initializeTarget([-stop^2;0],.01,d);
            e=s.z(1,:).'-z0;
            test.verifyLessThanOrEqual(real(e'*(s.P\e)),1);
            s.z(1,:)=z0.';s.P(:)=0;
            d.domain.accelerationNormBound=2;
            next=covariantHighGain.advanceTarget(s,[0;0],.01,h,d);
            F=covariantHighGain.stepMatrices(l,d.order,h-stop);
            e=next.z(1,:).'+F*(j.*(j+1)/l^2);
            test.verifyLessThanOrEqual(real(e'*(next.P\e)),1+1e-10);
        end

        function brakingHistoryContinuesAcrossAnAbsorbingStop(test)
            cfg=nrmmTrackingConfig();d=covariantHighGain.parameters(cfg).target;
            rho=[8;-1];accel=-2;h=.4;l=d.bandwidth;j=1:d.order;
            state=covariantHighGain.initializeTarget(rho,0,d);
            state.z(1,:)=rho(1)+accel*j.*(j+1)/(2*l^2);
            next=covariantHighGain.advanceTarget(state,rho,0,h,d);
            expected=zeros(1,d.order);
            for k=1:d.order
                kernel=@(t) l*exp(-l*t).*(l*t).^(k-1)/factorial(k-1);
                expected(k)=integral(@(t) kernel(t).*accel.*(t-h).^2/2,h,60/l);
            end
            test.verifyEqual(next.z(1,:),rho(1)+expected,AbsTol=1e-10);
        end

        function sampledEgoCommutesWithAChangeOfWorldFrame(test)
            c=nrmmTrackingConfig();R=covariantHighGain.rotate(.9,eye(2));shift=[450;-31];
            p=[2;-4];v=[12;.3];yaw=.21;a=[-.8;.35];h=.05;
            one=covariantHighGain.initializeEgo(p,yaw,v,0,0,0,c);
            two=covariantHighGain.initializeEgo(R*p+shift,yaw+.9,v,0,0,0,c);
            hold=struct('acceleration',3,'bodyAccelerationRate',2);
            fix=p+h*one.w+covariantHighGain.rotate(yaw,a)*h^2/2;
            one=covariantHighGain.advanceEgo(one,fix,a,h,.01,.002,hold,c);
            two=covariantHighGain.advanceEgo(two,R*fix+shift,a,h,.01,.002,hold,c);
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

        function lateralCueCorrectsYawWithoutAcceleration(test)
            c=nrmmTrackingConfig();s=covariantHighGain.initializeEgo([0;0],0,[12;0],0,.6,0,c);
            hold=struct('acceleration',0,'bodyAccelerationRate',0);h=.02;
            for j=1:400
                p=covariantHighGain.rotate(.6,[12*h*j;0]);
                s=covariantHighGain.advanceEgo(s,p,[0;0],h,0,0,hold,c,[12;0],0);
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
    ego=covariantHighGain.initializeEgo([0;0],0,[0;0],0,yaw,0,cfg);
    hold=struct('acceleration',norm(acceleration),'bodyAccelerationRate',0);
    world=covariantHighGain.rotate(yaw,acceleration);
    error=zeros(size(times));radius=error;
    for j=1:numel(times)
        ego=covariantHighGain.advanceEgo(ego,world*times(j)^2/2,acceleration,h,0,0,hold,cfg);
        error(j)=yaw-ego.yaw;radius(j)=ego.angleRadius;
    end
end


function [s,d,limits,truth]=localArc(v,a,k,heading)
    cfg=nrmmTrackingConfig();design=covariantHighGain.parameters(cfg);d=design.target;
    rho=[6;-3];s=covariantHighGain.initializeTarget(rho,0,d);s.P(:)=0;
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

function model=localProjectionModel(gram,fix,radius)
    cell=struct('pair',[0;0],'width',[0;0],'physical',[0;0],'gram',gram,'resolved',true);
    model=struct('origin',0,'fix',fix,'fixRadius',radius,'bandwidth',1,'speed',10, ...
        'unresolved',false,'tailSpeed',0,'rest',false,'cells',cell);
end
