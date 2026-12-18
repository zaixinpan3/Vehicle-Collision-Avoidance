function results = runPcbfSearchDeadlineStudy(outputDirectory)
%runPcbfSearchDeadlineStudy Compare continuation search deadlines in brakingLead.
% Each driver JSON contains whole-call timings, the applied prefix and its
% sampled clearances. The scenario saves the rejected state for replay.
    arguments
        outputDirectory (1,1) string = string(tempname)
    end
    root = fileparts(fileparts(mfilename('fullpath')));
    addpath(fullfile(root,'src','controller'),fullfile(root,'src','config'),fullfile(root,'src','estimator'));
    cfg = collisionAvoidanceControllerConfig();
    cfg.target.observerDomain = collisionThreatContract(strings(1,0),[8,15,20], ...
        WindowSeconds=20,ControllerConfiguration=cfg);
    cfg.outputFeedback.initializationSolveSeconds = 8;
    caps = [1e-6,.1];
    rows = cell(numel(caps),1);
    for i = 1:numel(caps)
        cfg.outputFeedback.maximumSolveSeconds = caps(i);
        run = runJointOutputFeedbackScenario(Scenarios="brakingLead",Speeds=8,Frames=60, ...
            ControllerConfiguration=cfg,RandomSeed=20261107, ...
            OutputDirectory=fullfile(outputDirectory,sprintf('search-%g',caps(i))));
        summary = run.results;
        rows{i} = struct('searchSeconds',caps(i),'outcome',summary.outcome, ...
            'executedFrames',summary.executedFrames,'minimumSampledMeters',summary.minimumReplayClearanceMeters, ...
            'deadlineMisses',summary.timing.deadlineMisses,'failure',summary.failure,'source',summary.source);
    end
    results = struct2table(vertcat(rows{:}));
end
