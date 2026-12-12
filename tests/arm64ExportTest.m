classdef arm64ExportTest < matlab.unittest.TestCase
    methods (Test)
        function exportedHoldUsesTheSameTwoChainsAsTheRuntime(testCase)
            root=fileparts(fileparts(mfilename('fullpath')));
            for folder=["config","estimator","scripts/native"]
                testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root,folder)));
            end
            cfg=nrmmTrackingConfig();cfg.ego.yaw.singleTrackYawRateMismatchMaximum=Inf;
            initial=struct('egoInitialPosition',[1;2],'egoInitialBodyVelocity',[9;0], ...
                'targetInitialState',[30;2;0;0;0;0]);
            rt=onlineNrmmTrackingRuntime("initialize",cfg,initial);
            frame=struct('time',0,'xGps',1,'yGps',2,'longitudinalAcceleration',.2, ...
                'lateralAcceleration',.1,'yawRateMeasured',.02,'radarRelativePosition',[30;2]);
            x=[rt.ego.b;rt.ego.m;0;30+2i;0;0;0;1+2i;30+2i];
            h=cfg.runtime.samplePeriod;
            projected=nrmmHighGainInterval(x,[.2;.1],.02,NaN,true,rt.observerDesign.highGain, ...
                h,ceil(h/cfg.runtime.integrationStepMaximum));
            rt=onlineNrmmTrackingRuntime("step",rt,frame);
            testCase.verifyEqual(projected(1:9),[rt.ego.b;rt.ego.m;rt.ego.yaw;rt.targetChain.x],AbsTol=1e-13);
            testCase.verifyEqual([real(projected(11));imag(projected(11))],rt.targetChain.fix,AbsTol=1e-13);
        end

        function theExportedUpdateMatchesTheOnlineObserverAcrossADropout(testCase)
            root=fileparts(fileparts(mfilename('fullpath')));
            for folder=["config","estimator","controller","scripts/native"]
                testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root,folder)));
            end
            cfg=collisionAvoidanceControllerConfig();
            [design,kernel,settings,bound]=onlineNrmmTrackingRuntime("targetDesign",cfg);
            p=struct('cfg',cfg,'design',design,'kernel',kernel,'settings',settings,'bound',bound);
            radius=.01;heading=.25;
            [track,~]=onlineNrmmTrackingRuntime("targetPoint",[],0,[20;1],heading,cfg,NaN,radius);
            exported=track;
            for k=1:16
                t=k*cfg.outputFeedback.sensorPeriod;
                pos=[20+9*t;1+.5*t];
                if ismember(k,[8,9]),pos=[];end
                [track,motion]=onlineNrmmTrackingRuntime("targetPoint",track,t,pos,heading,cfg,NaN,radius);
                [exported,other]=nrmmTargetSample(exported,t,pos,heading,NaN,radius,p);
                testCase.verifyEqual(other,motion,'AbsTol',1e-10);
                testCase.verifyEqual(exported.state,track.state,'AbsTol',1e-10);
                testCase.verifyEqual(exported.motionBounds,track.motionBounds,'AbsTol',1e-10);
            end
            testCase.verifyTrue(exported.initialized);
        end
    end
end
