function campaign = runCollisionThreatValidation(options)
%runCollisionThreatValidation Run raw-sensor encounters requiring steering.
    arguments
        options.Frames (1,1) double {mustBeInteger,mustBePositive} = 160
        options.Speeds (1,:) double {mustBePositive,mustBeFinite} = 8
        options.Scenarios (1,:) string = ["headOn","acceleratingHeadOn","trafficHeadOn"]
        options.RandomSeed (1,1) double {mustBeInteger,mustBeNonnegative} = 20261107
        options.OutputDirectory (1,1) string = string(tempname)
        options.ControllerConfiguration (1,1) struct = struct()
    end
    config=options.ControllerConfiguration;
    if ~isfield(config,'outputFeedback') || ~isfield(config.outputFeedback,'earlyHandoff')
        config.outputFeedback.earlyHandoff=true;
    end
    % An explicit capacity limit for this campaign (12 s at 50 ms).
    if ~isfield(config,'controller') || ~isfield(config.controller,'maximumHorizonSteps') || ...
            isequal(config.controller.maximumHorizonSteps,Inf)
        config.controller.maximumHorizonSteps=240;
    end
    campaign=runJointOutputFeedbackScenario(Scenarios=options.Scenarios,Speeds=options.Speeds, ...
        Frames=options.Frames,ControllerConfiguration=config,RandomSeed=options.RandomSeed,RequireSteering=true, ...
        OutputDirectory=options.OutputDirectory);
end
