classdef velocityObstacleGuideTest < matlab.unittest.TestCase
    properties (TestParameter)
        crossingSpeed={8,15};
    end
    methods (TestClassSetup)
        function prepare(testCase)
            root=fileparts(fileparts(mfilename('fullpath')));
            for directory=["src/controller","src/config","scripts"]
                testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root,directory)));
            end
        end
    end
    methods (Test)
        function theControllerReceivesTheSameFieldInputsAsTheDiagnosticRollout(testCase,crossingSpeed)
            model=localModel("crossing",crossingSpeed);
            holds=[1,2,1,3,2];
            guide=predictiveSafetyGeometry.avoidanceGuide(model,numel(holds),holds);
            inputs=predictiveSafetyGeometry.avoidanceInputs(model,numel(holds),holds);
            testCase.verifyEqual(inputs,guide.inputs);
        end
        function anAbsorbingStopPreservesTheGuide(testCase)
            model=localModel("crossing",8);
            model.cfg.referenceSpeed=1.5;
            model.nominalReference=struct('state',[0;0;0;1.5;0;0],'curvature',0);
            model.initialState=[7.7;-.8;-.5;.3;0;0];
            model.target=[12;-2.1;-pi/2;0;-.06;0;1.6;2.4;.95;0;0];
            stopped=predictiveSafetyGeometry.avoidanceGuide(model,40);
            model.target(4)=1e-9;
            stopping=predictiveSafetyGeometry.avoidanceGuide(model,40);
            testCase.verifyEqual(stopped.inputs,stopping.inputs,AbsTol=1e-6);
            testCase.verifyEqual(stopped.states,stopping.states,AbsTol=1e-6);
            testCase.verifyEqual(stopped.candidateCount,1);
        end
        function aRetainedInitializerDoesNotAssumeFutureTargetMeasurements(testCase)
            model=localModel("headOn",8);model.target(1:6)=[-30;10;pi;8;0;0];
            model.uncertainty.target=struct('positionRadius',.04,'courseRadius',.02, ...
                'speedRadius',.2,'accelerationRadius',.2,'curvatureRadius',.002,'sideslipRadius',.01);
            point=predictiveSafetyGeometry.avoidanceGuide(model,20);
            model.uncertainty.jointPrediction=struct();
            retained=predictiveSafetyGeometry.avoidanceGuide(model,20);
            % The nonthreatening reference stays the same. Its uncertainty
            % diagnostics must nevertheless include the full elapsed time.
            testCase.verifyEqual(retained.states,point.states,AbsTol=1e-10);
            testCase.verifyLessThan(retained.gaps(end),point.gaps(end));
            testCase.verifyEqual(retained.nominalGaps,point.nominalGaps,AbsTol=1e-10);
        end
        function aSafeSeedFollowsTheChosenRoute(testCase)
            model=localModel("headOn",8);
            model.target(1:6)=[-30;0;0;2;0;0];
            model.road.boundaryObservation=struct('chains',struct([]));
            original=predictiveSafetyGeometry.avoidanceGuide(model,40);
            model.lane=struct('referenceCurve',struct('origin',[0;4], ...
                'heading',0,'curvature',0,'length',100));
            changed=predictiveSafetyGeometry.avoidanceGuide(model,40);
            testCase.verifyEqual(original.states(2,:),zeros(1,41),AbsTol=1e-10);
            testCase.verifyGreaterThan(changed.states(2,end),1);
            testCase.verifyLessThan(changed.states(2,end),4);
            testCase.verifyFalse(changed.fieldActive);
        end
        function freeMotionRecoversCruiseSpeedAndLateralOffset(testCase)
            model=localModel("headOn",8);model.initialState=[0;3;0;12;0;0];
            model.target(1:6)=[-30;0;0;2;0;0];
            guide=predictiveSafetyGeometry.avoidanceGuide(model,16);
            testCase.verifyLessThan(guide.states(2,end),2.7);
            testCase.verifyLessThan(guide.states(4,end),11);
            testCase.verifyLessThan(guide.inputs(1,1),0);
            testCase.verifyFalse(guide.fieldActive);
        end
        function aSeparatedPassDoesNotEvadeAnOffPathTarget(testCase)
            model=localModel("headOn",8);model.target(1:6)=[15;5;0;0;0;0];
            guide=predictiveSafetyGeometry.avoidanceGuide(model,60);
            testCase.verifyGreaterThan(guide.minimumGap,0);
            testCase.verifyEqual(guide.states(2,:),zeros(1,61),AbsTol=1e-10);
            testCase.verifyEqual(guide.states(4,:),8*ones(1,61),AbsTol=1e-10);
            testCase.verifyFalse(guide.fieldActive);
        end
        function relativeMotionChangesTheFieldWithoutATrajectoryDecision(testCase)
            model=localModel("headOn",8);target=model.target;target(1:6)=[15;5;0;0;0;0];
            preferred=zeros(2,1);inflation=0;
            straight=predictiveSafetyGeometry.velocityObstacleField(model.initialState,target,model.cfg,preferred,inflation,[]);
            toward=model.initialState;toward(3)=atan2(5,15);
            approaching=predictiveSafetyGeometry.velocityObstacleField(toward,target,model.cfg,preferred,inflation,[]);
            testCase.verifyEqual(straight,zeros(2,1),AbsTol=1e-12);
            testCase.verifyGreaterThan(norm(approaching),1);
        end
        function fieldInfluenceVanishesContinuouslyAtAGrazingPass(testCase)
            model=localModel("headOn",8);target=model.target;
            preferred=zeros(2,1);inflation=0;
            width=model.cfg.vehicle.width/2+target(9)+model.cfg.outputFeedback.clearanceMeters;
            target(1:6)=[15;width-1e-4;0;0;0;0];
            inside=predictiveSafetyGeometry.velocityObstacleField(model.initialState,target,model.cfg,preferred,inflation,[]);
            target(2)=width+1e-4;
            outside=predictiveSafetyGeometry.velocityObstacleField(model.initialState,target,model.cfg,preferred,inflation,[]);
            testCase.verifyEqual(outside,zeros(2,1),AbsTol=1e-12);
            testCase.verifyGreaterThan(norm(inside),0);
            testCase.verifyLessThan(norm(inside-outside),1e-2);
        end
        function observerUncertaintyChangesTheFieldDirectly(testCase)
            model=localModel("headOn",8);model.target(1:6)=[0;2;0;8;0;0];
            model.uncertainty.collisionGenerator=diag([0,.2,0,0,0,0]);
            guide=predictiveSafetyGeometry.avoidanceGuide(model,16);
            testCase.verifyLessThan(guide.minimumGap,0);
            testCase.verifyTrue(guide.fieldActive);
        end
        function anApproachingObstacleReducesForwardVelocity(testCase)
            model=localModel("headOn",8);model.target(1:6)=[12;.2;0;0;0;0];
            guide=predictiveSafetyGeometry.avoidanceGuide(model,32);
            testCase.verifyLessThan(guide.inputs(2,1),0);
            testCase.verifyLessThan(min(guide.states(4,:)),model.initialState(4));
            testCase.verifyGreaterThan(abs(guide.inputs(1,1)),1e-3);
        end
        function aRecedingTargetDoesNotPullTheVehicleIntoAnOrbit(testCase)
            model=localModel("headOn",8);target=model.target;target(1:6)=[-30;0;0;2;0;0];
            preferred=[.2;0];inflation=0;
            [a,f]=predictiveSafetyGeometry.velocityObstacleField(model.initialState,target,model.cfg,preferred,inflation,[]);
            testCase.verifyEqual(a,preferred,AbsTol=1e-12);
            testCase.verifyFalse(f.active);
        end
        function parallelWallSlowsOutwardMotionBeforeReachingTheWall(testCase)
            model=localModel("headOn",8);width=model.cfg.planner.guideHalfWidthMeters;
            x=model.initialState;x(2)=width-2;x(5)=3;
            [a,active]=predictiveSafetyGeometry.wallGuidance(x,[1;100],model);
            testCase.verifyTrue(active);testCase.verifyLessThan(a(2),0);
            testCase.verifyEqual(a(1),1,AbsTol=1e-12);
            % Ideal acceleration realization only: a persistent outward
            % request approaches the wall without crossing it.
            [~,z]=ode45(@(t,z)localWallMotion(z,model),[0,6],[width-2;3], ...
                odeset('RelTol',1e-9,'AbsTol',1e-11));
            testCase.verifyLessThan(max(z(:,1)),width);
            testCase.verifyGreaterThan(z(end,1),width-.1);
        end
        function aWallDoesNotResistAnAlreadyInwardAcceleration(testCase)
            model=localModel("headOn",8);x=model.initialState;x(2)=8;x(5)=-1;
            [a,active]=predictiveSafetyGeometry.wallGuidance(x,[1;-1],model);
            testCase.verifyFalse(active);testCase.verifyEqual(a,[1;-1],AbsTol=0);
        end
        function projectedVelocityGrazesTheBufferedFrozenFootprints(testCase)
            model=localModel("headOn",8);x=model.initialState;
            target=model.target;target(1:6)=[12;.4;0;0;0;0];
            [~,field]=predictiveSafetyGeometry.velocityObstacleField(x,target,model.cfg,zeros(2,1),0,[]);
            testCase.assertTrue(field.active);
            shape=[model.cfg.vehicle.length/2;model.cfg.vehicle.width/2;model.cfg.vehicle.rectangleOffset];
            minGap=Inf;
            for t=linspace(0,3,301)
                pose=x(1:3)+[t*field.projected;0];
                minGap=min(minGap,predictiveSafetyGeometry.rectangle(pose,shape,target(1:3),target(8:11)));
            end
            testCase.verifyGreaterThanOrEqual(minGap,model.cfg.outputFeedback.clearanceMeters-1e-10);
            testCase.verifyLessThan(minGap,model.cfg.outputFeedback.clearanceMeters+.002);
        end
        function anExpandingOccupiedRectangleCanThreatenZeroRelativeSpeed(testCase)
            model=localModel("headOn",8);target=model.target;target(1:6)=[12;0;0;8;0;0];
            offsets=[1,1,-1,-1;1,-1,1,-1];
            [~,f]=predictiveSafetyGeometry.velocityObstacleField(model.initialState,target,model.cfg,zeros(2,1),0,offsets);
            testCase.verifyEqual(f.desired,[0;0],AbsTol=1e-12);
            testCase.verifyTrue(f.active);
            testCase.verifyLessThan(f.projected(1),0);
            testCase.verifyEqual(f.projected(2),0,AbsTol=1e-12);
        end
        function exactSymmetryDoesNotInventAPassingSide(testCase)
            model=localModel("headOn",8);model.target(1:6)=[12;0;0;0;0;0];
            preferred=zeros(2,1);inflation=0;
            [a,f]=predictiveSafetyGeometry.velocityObstacleField(model.initialState,model.target,model.cfg,preferred,inflation,[]);
            testCase.verifyEqual(a(2),0,AbsTol=1e-10);
            testCase.verifyEqual(f.projected,zeros(2,1),AbsTol=1e-10);
            guide=predictiveSafetyGeometry.avoidanceGuide(model,16);
            testCase.verifyEqual(guide.states(:,1),model.initialState,AbsTol=0);
            testCase.verifyEqual(guide.states(2,:),zeros(1,17),AbsTol=1e-10);
            testCase.verifyFalse(guide.robustCertificate);
            testCase.verifyEqual(guide.inputs(1,:),zeros(1,16),AbsTol=1e-10);
        end
        function returnedStatesComeFromTheActualHeldInputModel(testCase)
            model=localModel("crossing",8);model.cfg.model.brakingRatioRateMaximum=1;
            guide=predictiveSafetyGeometry.avoidanceGuide(model,50);
            testCase.verifyEqual(guide.candidateCount,1);
            testCase.verifySize(guide.inputs,[2,50]);
            testCase.verifySize(guide.states,[6,51]);
            for k=1:size(guide.inputs,2)
                next=nonlinearBicycleModel.sample(guide.states(:,k),guide.inputs(:,k),model.cfg);
                testCase.verifyEqual(guide.states(:,k+1),next,AbsTol=1e-12);
            end
            testCase.verifyLessThanOrEqual(max(abs(diff([model.previousInput(2),guide.inputs(2,:)]))),model.cfg.controller.sampleTime+1e-12);
            testCase.verifyTrue(all(isfinite([guide.states(:);guide.inputs(:)])));
        end
        function aNonterminalEndpointIsReturnedWithoutExtendingTheSeed(testCase)
            model=localModel("headOn",8);
            model.target(1:2)=model.initialState(1:2);model.targetEpoch=model.target;
            guide=predictiveSafetyGeometry.avoidanceGuide(model,1);
            testCase.verifySize(guide.inputs,[2,1]);
            testCase.verifySize(guide.states,[6,2]);
            testCase.verifyEqual(guide.time,[0,model.cfg.controller.sampleTime]);
            target=predictiveSafetyGeometry.predictTarget(model.target,guide.time(end));
            testCase.verifyGreaterThan(terminalSafeSet.movingValue(guide.states(:,end),target,model.cfg),0);
            testCase.verifyTrue(all(isfinite(guide.states),'all'));
            testCase.verifyFalse(guide.robustCertificate);
        end
        function aStationarySeedStillCoversTheRequestedPredictionTimes(testCase)
            model=localModel("headOn",8);model.initialState(4:6)=0;
            model.target(4:6)=0;model.targetEpoch=model.target;
            guide=predictiveSafetyGeometry.avoidanceGuide(model,8);
            testCase.verifySize(guide.inputs,[2,8]);
            testCase.verifySize(guide.target,[11,9]);
            testCase.verifyEqual(guide.states(:,1),model.initialState);
            testCase.verifyTrue(all(isfinite(guide.inputs),'all'));
        end
        function aSmallPositiveRectangleGapDoesNotTriggerDiskAvoidance(testCase)
            model=localModel("headOn",8);model.target(1:6)=[0;2.01;0;8;0;0];
            guide=predictiveSafetyGeometry.avoidanceGuide(model,16);
            testCase.verifyEqual(guide.nominalMinimumGap,.11,AbsTol=1e-6);
            testCase.verifyFalse(guide.fieldActive);
            testCase.verifyTrue(isnan(guide.conflictStartSeconds));
        end
        function anUnknownTargetYawDoesNotRequireTwoRotationDiameters(testCase)
            model=localModel("headOn",8);model.target(1:6)=[0;4;0;0;0;0];
            model.targetEpoch=model.target;
            model.uncertainty.target=struct('positionRadius',0,'courseRadius',pi, ...
                'speedRadius',0,'accelerationRadius',0,'curvatureRadius',0,'sideslipRadius',0);
            guide=predictiveSafetyGeometry.avoidanceGuide(model,16);
            testCase.verifyGreaterThan(guide.minimumGap,0);
            testCase.verifyFalse(guide.fieldActive);
            testCase.verifyTrue(isnan(guide.conflictStartSeconds));
        end
        function crossingMotionGeneratesATransverseTrajectoryWithoutASideInput(testCase)
            model=localModel("intersectionCrossing",8);
            guide=predictiveSafetyGeometry.avoidanceGuide(model,40);
            testCase.verifyGreaterThan(abs(guide.inputs(1,1)),1e-6);
            testCase.verifyEqual(guide.candidateCount,1);
        end
        function compactGuideReflectsWithTheCrossingTarget(testCase)
            model=localModel("intersectionCrossing",8);
            original=predictiveSafetyGeometry.avoidanceGuide(model,40);
            model.target([2,3,6,11])=-model.target([2,3,6,11]);
            mirrored=predictiveSafetyGeometry.avoidanceGuide(model,40);
            testCase.verifyGreaterThan(max(abs(original.states(2,:))),0.1);
            testCase.verifyEqual(mirrored.states,[1;-1;-1;1;-1;-1].*original.states,AbsTol=1e-8);
            testCase.verifyEqual(mirrored.inputs,[-1;1].*original.inputs,AbsTol=1e-8);
        end
        function oppositeOffsetsProduceReflectedCorrections(testCase)
            model=localModel("headOn",8);model.target(1:6)=[12;1e-6;0;0;0;0];
            preferred=zeros(2,1);inflation=0;
            a=predictiveSafetyGeometry.velocityObstacleField(model.initialState,model.target,model.cfg,preferred,inflation,[]);
            model.target(2)=-model.target(2);
            b=predictiveSafetyGeometry.velocityObstacleField(model.initialState,model.target,model.cfg,preferred,inflation,[]);
            testCase.verifyEqual(a(2),-b(2),AbsTol=1e-10);
            testCase.verifyGreaterThan(abs(a(2)),0);
        end
        function mirroredTargetMotionMirrorsTheAvoidanceForce(testCase)
            model=localModel("intersectionCrossing",8);
            preferred=zeros(2,1);inflation=0;
            left=predictiveSafetyGeometry.velocityObstacleField(model.initialState,model.target,model.cfg,preferred,inflation,[]);
            mirrored=model.target;mirrored([2,3,6,11])=-mirrored([2,3,6,11]);
            right=predictiveSafetyGeometry.velocityObstacleField(model.initialState,mirrored,model.cfg,preferred,inflation,[]);
            testCase.verifyGreaterThan(abs(left(2)),1e-6);
            testCase.verifyEqual(right,[left(1);-left(2)],AbsTol=1e-10);
        end
        function aTargetThatClearsBeforeArrivalDoesNotLeaveAVirtualWall(testCase)
            model=localModel("intersectionCrossing",8);
            model.target(4)=30;
            preferred=zeros(2,1);inflation=0;
            [force,field]=predictiveSafetyGeometry.velocityObstacleField(model.initialState,model.target,model.cfg,preferred,inflation,[]);
            testCase.verifyEqual(force,zeros(2,1),AbsTol=1e-12);
            testCase.verifyFalse(field.active);
        end
        function laterOccupancyCannotChangeEarlierFieldInputs(testCase)
            model=localModel("intersectionCrossing",8);
            count=40;time=(0:count)*model.cfg.controller.sampleTime;
            [boxes,centers]=predictiveSafetyGeometry.targetMotionEnvelope(model.target,[],time);
            model.motionCover=struct('boxes',boxes,'centers',centers);
            original=predictiveSafetyGeometry.avoidanceInputs(model,count);
            % Preserve the first six occupied rectangles, including acquisition.
            firstChanged=7;
            model.motionCover.boxes(2,firstChanged:end)=model.motionCover.boxes(2,firstChanged:end)+60;
            changed=predictiveSafetyGeometry.avoidanceInputs(model,count);
            testCase.verifyEqual(original(:,1:firstChanged-1),changed(:,1:firstChanged-1));
            testCase.verifyGreaterThan(norm(original(:,firstChanged:end)-changed(:,firstChanged:end),'fro'),0);
        end
        function guideRangeUsesTheAxesOfTheReferencePointEnclosure(testCase)
            model=localModel("intersectionCrossing",8);
            model.target(1:2)=model.initialState(1:2)+[48;0];
            q=repmat(model.target,1,3);q(1,2:end)=model.initialState(1)+51;
            q(3,:)=pi/2;q(8:9,:)=8;q(10:11,:)=0;
            pose=q(1:3,:);pose(3,:)=0;
            model.motionCover=struct('boxes',q,'rangePose',pose,'centers',repmat([-5;0;0;0],1,3));
            [~,inside]=predictiveSafetyGeometry.avoidanceInputs(model,2);
            testCase.verifyTrue(isfinite(inside.gaps(2)));
            model.motionCover.rangePose(3,:)=pi/2;
            [~,outside]=predictiveSafetyGeometry.avoidanceInputs(model,2);
            testCase.verifyEqual(outside.gaps(2),Inf);
        end
        function frozenGuideUsesOnlyPresentVelocity(testCase)
            model=localModel("intersectionCrossing",8);model.target(4)=16;
            preferred=zeros(2,1);inflation=0;
            [~,steady]=predictiveSafetyGeometry.velocityObstacleField(model.initialState,model.target,model.cfg,preferred,inflation,[]);
            model.target(5)=-16^2/(2*17.6);
            [~,braking]=predictiveSafetyGeometry.velocityObstacleField(model.initialState,model.target,model.cfg,preferred,inflation,[]);
            testCase.verifyEqual(braking.projected,steady.projected);
        end
        function localGuidanceDoesNotDependOnTheWorldCoordinateFrame(testCase)
            model=localModel("turningCrossing",8);
            model.target(10:11)=[.3;-.2];model.cfg.vehicle.rectangleOffset=[.2;.1];
            preferred=[.2;-.1];inflation=.1;
            [original,field]=predictiveSafetyGeometry.velocityObstacleField(model.initialState,model.target,model.cfg,preferred,inflation,[]);
            angle=.7;rotation=[cos(angle),-sin(angle);sin(angle),cos(angle)];shift=[30;-20];
            x=model.initialState;x(1:2)=rotation*x(1:2)+shift;x(3)=x(3)+angle;
            target=model.target;target(1:2)=rotation*target(1:2)+shift;target(3)=target(3)+angle;
            preferred=rotation*preferred;
            [transformed,other]=predictiveSafetyGeometry.velocityObstacleField(x,target,model.cfg,preferred,inflation,[]);
            testCase.verifyEqual(transformed,rotation*original,AbsTol=1e-10);
            testCase.verifyEqual(other.active,field.active);
            testCase.verifyEqual(other.projected,rotation*field.projected,AbsTol=1e-10);
        end
        function aLongerRolloutExtendsExactlyTheSameFieldMotion(testCase,crossingSpeed)
            model=localModel("intersectionCrossing",crossingSpeed);
            model.uncertainty.collisionGenerator=diag([.05,.05,.01,0,0,0]);
            short=predictiveSafetyGeometry.avoidanceGuide(model,8);
            extended=predictiveSafetyGeometry.avoidanceGuide(model,64);
            testCase.verifyEqual(extended.states(:,1:9),short.states,AbsTol=1e-12);
            testCase.verifyEqual(extended.inputs(:,1:8),short.inputs,AbsTol=1e-12);
            testCase.verifyEqual(extended.candidateCount,1);
        end
        function anOverlappingSeedIsFiniteAndNeverCertified(testCase)
            model=localModel("headOn",8);model.target(1:2)=model.initialState(1:2);
            guide=predictiveSafetyGeometry.avoidanceGuide(model,16);
            testCase.verifyTrue(guide.initialConflict);
            testCase.verifyLessThanOrEqual(guide.nominalMinimumGap,0);
            testCase.verifyFalse(guide.robustCertificate);
            testCase.verifyTrue(all(isfinite([guide.states(:);guide.inputs(:)])));
        end
    end
end

function derivative=localWallMotion(z,model)
    x=model.initialState;x(2)=z(1);x(5)=z(2);
    a=predictiveSafetyGeometry.wallGuidance(x,[0;100],model);
    derivative=[z(2);a(2)];
end

function model=localModel(name,speed)
    [x,target,road,cfg]=collisionThreatScenario(name,struct('referenceSpeed',speed));
    raw=struct('position',x(1:2),'yaw',x(3),'speed',x(4),'lateralVelocity',x(5),'yawRate',x(6));
    [~,lane,road]=readControllerInputs(raw,[],road,cfg);
    frame=predictiveSafetyGeometry.roadFrame(lane,road);
    model=struct('cfg',cfg,'initialState',x,'target',target,'targetEpoch',target, ...
        'targetEpochIndex',0,'sampleIndex',0,'targetOnset',true,'previousInput',[0;0], ...
        'lane',lane,'road',road,'nominalReference',nonlinearBicycleModel.cruise(cfg,frame(4)), ...
        'uncertainty',struct('collisionGenerator',zeros(6),'egoGenerator',zeros(6),'target',[]));
end
