classdef observerComparisonCampaignTest < matlab.unittest.TestCase
    methods (Test)
        function covariantDesignMatchesEachDistinctSensorPeriod(testCase)
            % Exercise only the campaign interface and aggregation. The
            % fixture provides fixed metrics without generating trajectories.
            import matlab.unittest.fixtures.*
            root = fileparts(fileparts(mfilename('fullpath')));
            testCase.applyFixture(PathFixture(fullfile(root,'scripts')));
            testCase.applyFixture(PathFixture(fullfile(root,'src','config')));
            testCase.applyFixture(PathFixture(fullfile(root,'src','estimator')));
            tmp = testCase.applyFixture(TemporaryFolderFixture);
            file = fullfile(tmp.Folder,'runObserverComparisonScenario.m');
            writelines(scenarioStub(),file);
            testCase.applyFixture(CurrentFolderFixture(tmp.Folder));
            testCase.assertEqual(which('runObserverComparisonScenario'),file);
            campaign = runObserverComparisonCampaign(OutputDirectory=string(tmp.Folder), ...
                Scenarios="straightOncoming",Estimators="covariant",Seeds=[1 2], ...
                Variants=["sample25Hz","sample100Hz","noise2x"],Report=false);
            testCase.verifyEqual(campaign.designs.SamplePeriod,[.04;.01;.02]);
            testCase.verifyEqual(campaign.environment.referenceEstimator,"covariant");
            testCase.verifyEqual(height(campaign.trials),6);
            testCase.verifyTrue(all(isnan(campaign.designs.TargetGain1)));
            testCase.verifyEmpty(campaign.ratios);
            paired = runObserverComparisonCampaign(OutputDirectory=string(tmp.Folder), ...
                Scenarios="straightOncoming",Estimators=["sharmaMatchedHold","covariant"], ...
                Seeds=[1 2],Variants="noise2x",Report=false);
            testCase.verifyEqual(paired.environment.referenceEstimator,"covariant");
            testCase.verifyEqual(paired.ratios.RhoRmseM,2);
            testCase.verifyEqual(paired.wins.WinsRhoRmseM,2);
        end
    end
end

function lines = scenarioStub()
    names = ["relativePositionRmse","relativePositionMax","targetVelocityRmse", ...
        "targetVelocityInertialRmse","targetAccelerationRmse","targetSpeedRmse", ...
        "targetSpeedMax","relativeSpeedRmse","relativeSpeedMax","courseRmseDeg", ...
        "courseMaxDeg","egoPositionRmse","egoVelocityRmse","egoYawRmseDeg","egoYawMaxDeg", ...
        "egoSideslipRmseDeg","peakTransientPositionError","peakTransientVelocityError", ...
        "peakTransientAccelerationError","convergenceTime","meanStepMilliseconds", ...
        "maximumStepMilliseconds","integrationStep","egoBodyJerkMaximum", ...
        "egoYawAccelerationMaximum","relativeRangeMaximum","steadyStateStart", ...
        "steadyRelativePositionRmse","steadyTargetVelocityRmse","steadyTargetSpeedRmse", ...
        "steadyRelativeSpeedRmse","steadyCourseRmseDeg","steadyEgoYawRmseDeg"];
    lines = [
        "function result=runObserverComparisonScenario(varargin)"
        "args=struct(varargin{:});"
        "cfg=nrmmTrackingConfig();"
        "cfg.runtime.samplePeriod=args.SamplePeriod;"
        "run=args.Estimators;"
        "if ~isstruct(run),run=prepareObserverComparisonEstimators(run,cfg);end"
        "ref=run([run.name]==string('covariant'));assert(isequaln(ref.design,covariantHighGain.parameters(cfg)));"
        "m=struct('completed',true,'diverged',false);"
        "m.failureMessage=string('');"
        "m."+names.'+"=1;"
        "for j=1:numel(run)"
        "run(j).metrics=m;"
        "if run(j).name~=string('covariant'),run(j).metrics.relativePositionRmse=2;end"
        "end"
        "result=struct('runs',run,'truthDomainValid',true);"
        "end"
    ];
end
