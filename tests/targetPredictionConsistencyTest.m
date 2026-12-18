classdef targetPredictionConsistencyTest < matlab.unittest.TestCase
    properties (TestParameter)
        slipInterval={[-.2,.17],[-.2,-.05],[.03,.17]}
    end
    methods (TestClassSetup)
        function preparePaths(testCase)
            root=fileparts(fileparts(mfilename('fullpath')));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root,'src','controller')));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root,'src','estimator')));
        end
    end
    methods (Test)
        function theCenterRangeIncludesTranslationOfTheOrbitOrigin(testCase)
            root=[4;-2;.7;0;0;0;1.6;2.4;1;0;0];
            radius=.028;
            for speed=[0,8]
                root(4)=speed;limits=[0,-.02;0,.02];times=[0,.15,1,4];
                motion=struct('speed',[speed;speed],'headingRadius',0,'courseOffsets',limits(:,2));
                [original,displacement]=predictiveSafetyGeometry.targetMotionEnvelope(root,limits,times,[],struct,motion);
                motion.positionRadius=radius;
                [footprint,centers]=predictiveSafetyGeometry.targetMotionEnvelope(root,limits,times,[],struct,motion);
                testCase.verifyEqual(footprint,original);
                testCase.verifyEqual(centers,displacement+radius*[-1;1;-1;1],AbsTol=2e-14);
                for angle=[0,.8,2.5]
                    member=root;member(1:2)=member(1:2)+radius*[cos(angle);sin(angle)];
                    truth=predictiveSafetyGeometry.predictTarget(member,times);
                    testCase.verifyLessThanOrEqual(max(predictiveSafetyGeometry.targetEnvelopeRange( ...
                        truth,footprint(1:3,:),centers)),1e-12);
                end
            end
        end
        function aShortStoppingArcCannotAcquireTheTurnOfALongerArc(testCase)
            root=[3;-4;.8;10;0;0;1.6;2;1;0;0];
            limits=[-4,-.016;3,.016];time=6;
            motion=struct('speed',[5;10],'headingRadius',0,'courseOffsets',limits(:,2));
            box=predictiveSafetyGeometry.targetMotionEnvelope(root,limits,time,[],struct,motion);
            box=predictiveSafetyGeometry.restrictToTargetArcs(box,root,limits,motion,time,struct);
            axis=[cos(root(3));sin(root(3))];
            origin=axis.'*(box(1:2)-root(1:2));
            testCase.verifyGreaterThan(origin+box(10)-box(8),1.0);
            for speed=[5,7.5,10]
                for acceleration=[-4,0,3]
                    for slip=[-.016,0,.016]
                        member=root;member(4:6)=[speed;acceleration;slip];
                        truth=predictiveSafetyGeometry.predictTarget(member,time);
                        localVerifyCornerContainment(testCase,truth,box,0);
                    end
                end
            end
        end

        function aBoundOnYawRateLimitsTheSweptFootprintBeforeHandoff(testCase)
            root=[0;0;0;7;0;.01;1.6;2;1;0;0];
            limits=[-4,-.016;3,.016];motion=struct('speed',[5;10], ...
                'headingRadius',0,'courseOffsets',limits(:,2));time=18;
            wide=root;wide(8:9)=1000;
            box=predictiveSafetyGeometry.restrictToTargetArcs(wide,root,limits,motion,time, ...
                struct('yawRateMaximum',.06));
            testCase.verifyGreaterThan(box(10)-box(8),1);
            truth=predictiveSafetyGeometry.predictTarget(root,time);
            localVerifyCornerContainment(testCase,truth,box,0);
            root(5)=-4;
            stopped=predictiveSafetyGeometry.predictTarget(root,time);
            localVerifyCornerContainment(testCase,stopped,box,0);
        end

        function highGainSpeedAndBodyHeadingEncloseTheMovingCorners(testCase)
            q=[4;-2;pi-.02;5;-1;.05;1.6;2.2;.9;.32;-.12];
            t=[0,.1,1,3,8];limits=[-2,-.06;0,.09];
            motion=struct('speed',[2;7],'headingRadius',.22,'courseOffsets',limits(:,2)+[-.22;.22]);
            box=predictiveSafetyGeometry.targetMotionEnvelope(q,limits,t,[],struct,motion);
            for speed=motion.speed.'
                for yaw=q(3)+[-motion.headingRadius,0,motion.headingRadius]
                    for beta=limits(:,2).'
                        target=q;target(3:6)=[yaw;speed;-2;beta];
                        truth=predictiveSafetyGeometry.predictTarget(target,t);
                        localVerifyCornerContainment(testCase,truth,box,zeros(size(t)));
                    end
                end
            end
        end

        function newFootprintSupportsStayInsideTheInheritedRectangle(testCase)
            q=[8;-3;pi-.04;4;0;0;1.6;2;.8;.15;-.21];
            old=q;old(8:9)=old(8:9)+.5;
            fresh=q;fresh(1:3)=fresh(1:3)+[.1;-.15;.12];
            fresh(8:9)=fresh(8:9)+.65;
            [cut,compatible]=predictiveSafetyGeometry.restrictFootprints(old,fresh);
            testCase.verifyTrue(compatible);
            localVerifyCornerContainment(testCase,q,cut,0);
            localVerifyCornerContainment(testCase,cut,old,0);
            fresh(1)=100;
            [~,compatible]=predictiveSafetyGeometry.restrictFootprints(old,fresh);
            testCase.verifyFalse(compatible);
        end

        function aRotatedObservationPreservesACertifiedRangeExit(testCase)
            % The whole prior box lies past the 50 m perception boundary.
            prior=[53;0;0;4;0;0;1.6;1;5;0;0];
            measured=prior;measured(1:3)=[54;1;pi/4];measured(8:9)=[8;8];
            [cut,compatible]=predictiveSafetyGeometry.restrictFootprints(prior,measured,true);
            testCase.assertTrue(compatible);
            testCase.verifyEqual(cut(1:3),prior(1:3));
            localVerifyCornerContainment(testCase,cut,prior,0);
            truth=prior;truth(8:9)=[.5;1];
            localVerifyCornerContainment(testCase,truth,cut,0);
            centers=cut([10,10,11,11])+[-1;1;-1;1].*cut([8,8,9,9]);
            range=predictiveSafetyGeometry.targetEnvelopeRange([0;0],cut,centers);
            testCase.verifyGreaterThan(range,50);
            measured(1)=80;
            [~,compatible]=predictiveSafetyGeometry.restrictFootprints(prior,measured,true);
            testCase.verifyFalse(compatible);
        end

        function theTerminalClockAgreesAcrossAnOverlappingForecast(testCase)
            root=[18;4;.1;5;-2;.04;1.6;2;.9;.2;.1];
            limits=[-3,-.02;-.5,.07];
            motion=struct('speed',[3;7],'clock',[3,7,4;-3,-1,-.5], ...
                'headingRadius',.05,'courseOffsets',[-.08;.13]);
            domain=struct('speedMaximum',12,'yawRateMaximum',.07);
            times=.35+(0:40)*.25;bridge=14;
            [boxes,centers,clock]=predictiveSafetyGeometry.targetMotionEnvelope(root,limits,times,[],domain,motion);
            for nodes={1:bridge,bridge:numel(times)}
                idx=nodes{1};
                [q,c]=predictiveSafetyGeometry.targetMotionEnvelope(root,limits,times(idx),[],domain,motion);
                [lo,hi,vmin,vmax]=predictiveSafetyGeometry.clockBounds(root,limits,motion,times(idx));
                testCase.verifyEqual(boxes(:,idx),q,AbsTol=1e-12);
                testCase.verifyEqual(centers(:,idx),c,AbsTol=1e-12);
                testCase.verifyEqual(clock(:,idx),[lo;hi;vmin;vmax],AbsTol=1e-12);
            end
            motion.speed(:)=0;motion.clock=[0;-2];motion.headingRadius=0;root(4)=0;
            [~,~,clock]=predictiveSafetyGeometry.targetMotionEnvelope(root,limits,times,[],domain,motion);
            testCase.verifyEqual(clock,zeros(4,numel(times)));
        end

        function movingVelocityBoxKeepsTheCourseAcrossTheAngleCut(testCase)
            q=[2;0;pi-.01;5;0;0;1.6;2;.9;0;0];
            track=struct('state',[2;0;-5;0;0;0],'speedUpper',8, ...
                'errorBound',struct('targetComponents',[.5;3;1]),'velocityBounds',[-5.1,-4.9;-.1,.1]);
            obs=nrmmControllerErrorBounds('footprintObservation',track,q,zeros(2),struct);
            testCase.verifyEqual(obs.speed,[4.9;hypot(5.1,.1)],AbsTol=1e-12);
            testCase.verifyGreaterThanOrEqual(obs.headingRadius,.01+atan(.1/4.9)-1e-12);
            testCase.verifyLessThan(obs.headingRadius,.031);
        end
        function declaredTurnRateEnclosesTheAdmissibleConstantCurvatureArc(testCase)
            q=[2;-5;.7;3;1;.015;1.6;2.4;.95;0;0];times=[0,1,2,4];
            bounds=[-2,-.05;3,.05];
            domain=struct('speedMaximum',12,'yawRateMaximum',.07);
            [box,centers]=predictiveSafetyGeometry.targetMotionEnvelope(q,bounds,times,[],domain);
            truth=predictiveSafetyGeometry.predictTarget(q,times);
            ego=[-3;12]+zeros(2,numel(times));
            lower=predictiveSafetyGeometry.targetEnvelopeRange(ego,box,centers);
            testCase.verifyLessThanOrEqual(lower,vecnorm(ego-truth(1:2,:))+1e-10);
            testCase.verifyLessThanOrEqual(abs(box(3,:)-q(3)),domain.yawRateMaximum*times+1e-12);
        end

        function aTurningCellRemainsBoundedAfterSeveralRevolutions(testCase)
            root=[0;0;.3;15;1;.09;1.6;2.4;.95;0;0];
            limits=[.5,.08;1.5,.10];time=[20,40];
            [~,center]=predictiveSafetyGeometry.targetMotionEnvelope(root,limits,time);
            nominal=predictiveSafetyGeometry.predictTarget(root,time);
            diameter=2*root(7)/sin(limits(1,2));
            testCase.verifyLessThanOrEqual(center(2,:)-center(1,:),2*diameter+1e-8);
            testCase.verifyLessThanOrEqual(center(4,:)-center(3,:),2*diameter+1e-8);
            singleton=repmat(root(5:6).',2,1);
            box=predictiveSafetyGeometry.targetMotionEnvelope(root,singleton,time);
            testCase.verifyEqual(box,nominal,AbsTol=1e-8);
        end

        function valueOnlyDistanceAgreesWithTheDualWitnessEvaluation(testCase)
            rngStream=RandStream('mt19937ar',Seed=1523);
            n=300;ego=randn(rngStream,3,n);q=zeros(11,n);
            q(1:3,:)=4*randn(rngStream,3,n);q(8:9,:)=.1+2*rand(rngStream,2,n);
            q(10:11,:)=randn(rngStream,2,n);
            shape=[2.1;.9;.37;-.13];
            value=predictiveSafetyGeometry.rectangleClearance(ego,q,shape);
            [withWitness,gradient]=predictiveSafetyGeometry.rectangleClearance(ego,q,shape);
            [interpreted,referenceGradient]=predictiveSafetyGeometry.rectangleClearanceNumeric(ego,q,shape);
            testCase.verifyEqual(withWitness,interpreted,AbsTol=1e-12);
            testCase.verifyEqual(gradient,referenceGradient,AbsTol=1e-8);
            testCase.verifyGreaterThan(max(value),0);
            testCase.verifyLessThan(min(value),0);
            testCase.verifyEqual(value,withWitness,AbsTol=1e-12);
        end

        function continuousArcEnvelopeContainsInteriorFootprintsThroughStopping(testCase,slipInterval)
            root=[12;-4;2.8;4;-.5;.03;1.6;2.4;.95;.35;-.21];
            root(6)=mean(slipInterval);
            times=[0,.1,1,2,4,12];limits=[[-3;1],slipInterval(:)];
            [box,centers]=predictiveSafetyGeometry.targetMotionEnvelope(root,limits,times);
            ego=[7;8]+zeros(2,numel(times));
            d=predictiveSafetyGeometry.targetEnvelopeRange(ego,box,centers);
            vertices=root(10:11)+root(8:9).*[-1,1,1,-1;-1,-1,1,1];
            for acceleration=linspace(limits(1,1),limits(2,1),5)
                for slip=linspace(limits(1,2),limits(2,2),7)
                    trial=root;trial(5:6)=[acceleration;slip];
                    pose=predictiveSafetyGeometry.predictTarget(trial,times);
                    testCase.verifyLessThanOrEqual(d,vecnorm(ego-pose(1:2,:))+1e-10);
                    for j=1:numel(times)
                        yaw=pose(3,j);basis=box(3,j);
                        world=pose(1:2,j)+[cos(yaw),-sin(yaw);sin(yaw),cos(yaw)]*vertices;
                        local=[cos(basis),sin(basis);-sin(basis),cos(basis)]*(world-box(1:2,j));
                        extent=max(abs(local-box(10:11,j)),[],2);
                        testCase.verifyLessThanOrEqual(extent,box(8:9,j)+1e-10);
                    end
                end
            end
            exact=predictiveSafetyGeometry.predictTarget(root,times);
            singleton=repmat(root(5:6).',2,1);
            box=predictiveSafetyGeometry.targetMotionEnvelope(root,singleton,times);
            testCase.verifyEqual(box,exact,AbsTol=1e-10);
            root(4)=0;
            box=predictiveSafetyGeometry.targetMotionEnvelope(root,limits,times);
            testCase.verifyEqual(box,repmat(root,1,numel(times)));
        end

        function conditionedFamilySupportsContainMovingAndStoppedTargets(testCase)
            q=[3;-2;.4;8;-1;.02;1.6;2.4;.95;.2;-.1];
            kappa=sin(q(6))/q(7);course=q(3)+q(6);
            intervals=[7,-3,kappa-.025,course-.15;9,1,kappa+.025,course+.15];
            family=struct('epochTime',0,'lower',intervals(1,:).','upper',intervals(2,:).','available',true);
            uncertainty=struct('positionRadius',.04,'courseRadius',.15,'speedRadius',1, ...
                'accelerationRadius',2,'curvatureRadius',.025,'sideslipRadius',.05, ...
                'speedInterval',intervals(:,1),'accelerationInterval',intervals(:,2), ...
                'curvatureInterval',intervals(:,3),'family',family,'familyTime',0,'familyYawRadius',0);
            stream=RandStream('mt19937ar',Seed=35);
            for time=[0,.1,2,5]
                data=predictiveSafetyGeometry.targetSupportData(q,uncertainty,time);
                nominal=predictiveSafetyGeometry.predictTarget(q,time);
                for angle=linspace(-pi,pi,9)
                    n=1.7*[cos(angle);sin(angle)];
                    bound=predictiveSafetyGeometry.targetDirectionalSupport(q,uncertainty,time,n);
                    positionBound=predictiveSafetyGeometry.targetSupportFromData(data,1,n.');
                    for sample=1:20
                        parameter=intervals(1,:).'+diff(intervals,1,1).'.*rand(stream,4,1);
                        trial=q;trial(4:5)=parameter(1:2);trial(6)=asin(q(7)*parameter(3));
                        trial(3)=parameter(4)-trial(6);
                        actual=predictiveSafetyGeometry.targetDirectionalSupport(trial,[],time,n);
                        pose=predictiveSafetyGeometry.predictTarget(trial,time);
                        testCase.verifyLessThanOrEqual(actual,bound+1e-11);
                        testCase.verifyLessThanOrEqual(n.'*(pose(1:2)-nominal(1:2)),positionBound+1e-11);
                    end
                end
            end
        end
        function directionalTargetSupportContainsCurvedAndStoppedParameterFamilies(testCase)
            q=[3;-2;.4;8;-1;.02;1.6;2.4;.95;.2;-.1];
            error=struct('positionRadius',.04,'courseRadius',.2,'speedRadius',1, ...
                'accelerationRadius',2,'curvatureRadius',.03,'sideslipRadius',.06, ...
                'speedInterval',[7;9],'accelerationInterval',[-3;1],'curvatureInterval',[-.02;.04]);
            stream=RandStream('mt19937ar',Seed=34);
            for time=[0,.1,2,5]
                for angle=linspace(-pi,pi,9)
                    n=[cos(angle);sin(angle)];
                    bound=predictiveSafetyGeometry.targetDirectionalSupport(q,error,time,n);
                    for sample=1:30
                        a=2*rand(stream,6,1)-1;trial=q;
                        trial(1:2)=q(1:2)+error.positionRadius*a(1:2)/max(1,norm(a(1:2)));
                        trial(4)=8+a(3);trial(5)=-1+2*a(4);
                        trial(6)=asin(q(7)*(.01+.03*a(5)));
                        trial(3)=q(3)+q(6)+error.courseRadius*a(6)-trial(6);
                        actual=predictiveSafetyGeometry.targetDirectionalSupport(trial,[],time,n);
                        testCase.verifyLessThanOrEqual(actual,bound+1e-12);
                    end
                end
            end
        end
        function targetPositionAndTravelErrorsRemainIndependent(testCase)
            target=[10;0;pi;1;0;0;1.6;2.4;.95;0;0];
            error=struct('positionRadius',1,'courseRadius',0,'curvatureRadius',0,'sideslipRadius',0);
            image=predictiveSafetyGeometry.targetArcSet(target,error,[0,2]);[lo,hi]=bounds(image);
            testCase.verifyLessThanOrEqual(lo(1),7);
            testCase.verifyGreaterThanOrEqual(hi(1),11);
            testCase.verifyLessThanOrEqual(lo(2),-1);
            testCase.verifyGreaterThanOrEqual(hi(2),1);
        end
        function spatialArcImagesRetainBackwardProgressAndContainParameterCorners(testCase)
            [image,samples]=localSpatialArcSamples();[lo,hi]=bounds(image);
            testCase.verifyLessThan(hi(1),25);
            testCase.verifyGreaterThanOrEqual(samples,repmat(lo,1,size(samples,2))-1e-11);
            testCase.verifyLessThanOrEqual(samples,repmat(hi,1,size(samples,2))+1e-11);
        end
        function nonlinearTargetImagesRetainAsymmetricPhysicalIntervals(testCase)
            target=[0;0;0;.9;0;0;1.6;2.4;.95;0;0];
            error=struct('positionRadius',0,'courseRadius',0,'speedRadius',.9, ...
                'accelerationRadius',1,'curvatureRadius',.05,'sideslipRadius',.1, ...
                'speedInterval',[0;1],'accelerationInterval',[0;0],'curvatureInterval',[0;0]);
            pose=predictiveSafetyGeometry.targetPoseSet(target,error,1);[lo,hi]=bounds(pose);
            testCase.verifyEqual(lo,[0;0;0],AbsTol=1e-12);
            testCase.verifyEqual(hi,[1;0;0],AbsTol=1e-12);
        end
        function currentPointUpdatesAreNotFrozenByAnOlderAdmissiblePoint(testCase)
            [q,prior,u,memory]=localFixture();
            [selected,~,next,info]=predictiveSafetyGeometry.reconcileTarget(q,prior,u,memory,.05);
            testCase.verifyEqual(selected,q,AbsTol=1e-12);
            testCase.verifyTrue(info.parameterIntersection);
            testCase.verifyEqual(info.observed,q);
            testCase.verifyEqual(next.accelerationInterval,[-.1;.1]);
        end
        function recenteringRetainsTheCurrentPositionAndCourseEnclosure(testCase)
            [q,prior,u,memory]=localFixture();
            [selected,recentered]=predictiveSafetyGeometry.reconcileTarget(q,prior,u,memory,.05);
            distance=norm(selected(1:2)-q(1:2));
            testCase.verifyEqual(recentered.target.positionRadius,u.predictionSet.positionRadius+distance,AbsTol=1e-12);
            change=abs(atan2(sin(sum(selected([3,6]))-sum(q([3,6]))),cos(sum(selected([3,6]))-sum(q([3,6])))));
            testCase.verifyEqual(recentered.target.courseRadius,u.predictionSet.courseRadius+change,AbsTol=1e-12);
            testCase.verifyGreaterThanOrEqual(recentered.target.sideslipRadius, ...
                max(abs(asin(u.predictionSet.curvatureInterval*q(7))-selected(6))));
        end
        function newEvidenceCanForceARealCurvatureUpdate(testCase)
            [q,prior,u,memory]=localFixture();
            u.predictionSet.curvatureInterval=[.02;.03];
            [selected,~,next]=predictiveSafetyGeometry.reconcileTarget(q,prior,u,memory,.05);
            testCase.verifyEqual(sin(selected(6))/selected(7),.03,AbsTol=1e-12);
            testCase.verifyEqual(next.curvatureInterval,[.02;.03]);
            testCase.verifyEqual(selected(3)+selected(6),q(3)+q(6),AbsTol=1e-12);
        end
        function theSpeedIntervalPropagatesBeforeIntersectingTheNewMeasurement(testCase)
            [q,prior,u,memory]=localFixture();
            memory.speedInterval=[4;5];memory.accelerationInterval=[-1;-.5];
            u.predictionSet.accelerationInterval=[-2;0];u.predictionSet.speedInterval=[3;6];
            [~,~,next]=predictiveSafetyGeometry.reconcileTarget(q,prior,u,memory,.2);
            testCase.verifyEqual(next.speedInterval,[3.8;4.9],AbsTol=1e-12);
        end
        function contradictoryConstantParameterSetsAreNotSilentlyDiscarded(testCase)
            [q,prior,u,memory]=localFixture();
            memory.curvatureInterval=[-.1;-.05];u.predictionSet.curvatureInterval=[.01;.02];
            testCase.verifyError(@()predictiveSafetyGeometry.reconcileTarget(q,prior,u,memory,.05), ...
                'collisionAvoidanceController:inconsistentTargetPredictionSet');
        end
        function theDeclaredTargetStopResetIsNotAParameterContradiction(testCase)
            [q,prior,u,memory]=localFixture();
            memory.speedInterval=[.02;.02];memory.accelerationInterval=[-1;-1];
            u.predictionSet.speedInterval=[0;0];u.predictionSet.accelerationInterval=[0;0];
            q(4:5)=0;prior(4:5)=0;
            [selected,~,next]=predictiveSafetyGeometry.reconcileTarget(q,prior,u,memory,.05);
            testCase.verifyEqual(selected(4:5),[0;0]);
            testCase.verifyEqual(next.speedInterval,[0;0]);
            testCase.verifyEqual(next.accelerationInterval,[0;0]);
        end
        function aPartiallyStoppedFamilyRetainsBothAccelerationBranches(testCase)
            [q,prior,u,memory]=localFixture();
            memory.speedInterval=[0;.2];memory.accelerationInterval=[-1;-.5];
            u.predictionSet.speedInterval=[0;.2];u.predictionSet.accelerationInterval=[-1;0];
            [~,~,next]=predictiveSafetyGeometry.reconcileTarget(q,prior,u,memory,.05);
            testCase.verifyEqual(next.speedInterval,[0;.175],AbsTol=1e-12);
            testCase.verifyEqual(next.accelerationInterval,[-1;0]);
        end
        function unavailableEnclosuresDoNotFreezeAnUnsupportedPrediction(testCase)
            [q,prior,u,memory]=localFixture();u=rmfield(u,'predictionSet');
            [selected,~,next,info]=predictiveSafetyGeometry.reconcileTarget(q,prior,u,memory,.05);
            testCase.verifyEqual(selected,q);
            testCase.verifyEmpty(next);
            testCase.verifyFalse(info.available);
        end
    end
end

function [q,prior,u,memory]=localFixture()
    prior=[0;0;0;4;0;0;1.6;2.4;.95;0;0];
    q=prior;q(1:6)=[.03;.02;-.03;4.03;.08;.05];
    set=struct('positionRadius',.1,'courseRadius',.1,'speedInterval',[3.8;4.2], ...
        'accelerationInterval',[-.2;.2],'curvatureInterval',[-.1;.1], ...
        'courseCenter',sum(q([3,6])),'referenceEgoPose',[0;0;0]);
    u=struct('predictionSet',set);
    memory=struct('time',0,'speedInterval',[3.9;4.1], ...
        'accelerationInterval',[-.1;.1],'curvatureInterval',[-.1;.1]);
end

function [image,samples]=localSpatialArcSamples()
    target=[25;0;pi;8;0;0;1.6;2.4;.95;0;0];
    error=struct('positionRadius',.1,'courseRadius',.3,'speedRadius',2, ...
        'accelerationRadius',1.65,'curvatureRadius',.0344,'sideslipRadius',.056, ...
        'speedInterval',[6;10],'accelerationInterval',[-1.65;1.65], ...
        'curvatureInterval',[-.0344;.0344]);
    image=predictiveSafetyGeometry.targetPoseSet(target,error,2.45);samples=zeros(3,81);index=0;
    for speed=[6,8,10]
        for acceleration=[-1.65,0,1.65]
            for curvature=[-.0344,0,.0344]
                for course=pi+[-.3,0,.3]
                    sample=target;sample(6)=asin(1.6*curvature);sample(3)=course-sample(6);
                    sample(4:5)=[speed;acceleration];value=predictiveSafetyGeometry.predictTarget(sample,2.45);
                    index=index+1;samples(:,index)=value(1:3);
                end
            end
        end
    end
end

function corners=localCorners(q)
    x=q(8,:).*[-1;1;1;-1]+q(10,:);y=q(9,:).*[-1;-1;1;1]+q(11,:);
    corners=complex(q(1,:),q(2,:))+exp(1i*q(3,:)).*complex(x,y);
end

function localVerifyCornerContainment(testCase,target,box,radius)
    w=(localCorners(target)-complex(box(1,:),box(2,:))).*exp(-1i*box(3,:));
    dx=max(0,abs(real(w)-box(10,:))-box(8,:));
    dy=max(0,abs(imag(w)-box(11,:))-box(9,:));
    testCase.verifyLessThanOrEqual(max(hypot(dx,dy),[],1),radius+1e-10);
end
