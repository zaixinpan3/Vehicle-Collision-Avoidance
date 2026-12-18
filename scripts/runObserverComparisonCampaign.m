function campaign = runObserverComparisonCampaign(options)
% runObserverComparisonCampaign Paired observer comparison over scenarios and variants.
%
% Runs runObserverComparisonScenario for every scenario, estimator, variant and
% seed, then writes trials.csv, summary.csv, ratios.csv, wins.csv, designs.csv,
% summary.json, summary.md, one figure per scenario and a summary figure into
% OutputDirectory. Truth, sensor draws and initial estimates are identical
% across the estimators of one trial; means exclude diverged trials and the
% number of diverged trials is reported separately.
%
% Variants (seeds are drawn from Seeds in order):
%   nominal      50 Hz sensing, declared noise bounds, unit initial offsets, all seeds
%   noiseFree    no sensor noise, one seed
%   sample25Hz   40 ms frames (close to the paper's 20 Hz radar), 3 seeds
%   sample100Hz  10 ms frames, 3 seeds
%   noise2x      every bounded draw doubled (outside the declared bounds), 3 seeds
%   largeOffset  three-fold initial estimate offsets, 3 seeds
%   radarDropout radar unavailable for 0.5 s from one third of the duration, 3 seeds
%
% Options: OutputDirectory (default a timestamped folder under simulation_output/),
% Scenarios, Estimators, Seeds (7:11), Variants, Report (print progress).

    arguments
        options.OutputDirectory (1, 1) string = ""
        options.Scenarios (1, :) string = ["straightOncoming", "circularCrossing", ...
            "circularFollowing", "avoidanceSwerve", "lowRelativeVelocity", "aggressiveEgo"]
        options.Estimators (1, :) string = ["covariant", "sharmaCertifiedHold", ...
            "sharmaCertifiedPredictor", "sharmaMatchedHold", "sharmaMatchedPredictor", ...
            "sharmaCorrectedMatchedHold", "sharmaCorrectedMatchedPredictor"]
        options.Seeds (1, :) double {mustBeInteger, mustBeNonnegative} = 7:11
        options.Variants (1, :) string = ["nominal", "noiseFree", "sample25Hz", "sample100Hz", ...
            "noise2x", "largeOffset", "radarDropout"]
        options.Report (1, 1) logical = true
    end

    repoRoot = fileparts(fileparts(mfilename("fullpath")));
    addpath(fullfile(repoRoot, "src","config"), fullfile(repoRoot, "src","estimator"), ...
        fullfile(repoRoot, "scripts"));
    if strlength(options.OutputDirectory) == 0
        options.OutputDirectory = fullfile(repoRoot, "simulation_output", ...
            "observer_sharma_comparison_" + string(datetime("now", Format="yyyyMMdd_HHmmss")));
    end
    outputDirectory = options.OutputDirectory;
    figureDirectory = fullfile(outputDirectory, "figures");
    if ~isfolder(figureDirectory)
        mkdir(figureDirectory);
    end
    variants = localVariants(options.Variants, options.Seeds);

    referenceName = options.Estimators(1);
    if any(options.Estimators=="covariant")
        referenceName = "covariant";
    elseif any(options.Estimators=="structured")
        referenceName = "structured";
    end
    rows = {};
    designRows = {};
    nominalResults = struct();
    startClock = tic;
    for scenarioName = options.Scenarios
        cache = configureDictionary("double","cell");
        for variant = variants
            for seed = variant.seeds
                arguments_ = {"Scenario", scenarioName, "Seed", seed, ...
                    "NoiseModel", variant.noiseModel, "NoiseScale", variant.noiseScale, ...
                    "SamplePeriod", variant.samplePeriod, ...
                    "InitialOffsetScale", variant.offsetScale, "Report", false};
                period = variant.samplePeriod;
                if ~isKey(cache, period)
                    result = runObserverComparisonScenario(arguments_{:}, ...
                        "Estimators", options.Estimators, ...
                        "DropoutIntervals", localDropout(variant, scenarioName));
                    cache(period) = {localPrepared(result.runs)};
                    designRows = [designRows; localDesignRows(scenarioName, period, result)]; %#ok<AGROW>
                else
                    result = runObserverComparisonScenario(arguments_{:}, ...
                        "Estimators", cache{period}, ...
                        "DropoutIntervals", localDropout(variant, scenarioName));
                end
                if ~result.truthDomainValid
                    error("runObserverComparisonCampaign:truthDomain", ...
                        "Scenario %s truth leaves the declared operating domain.", scenarioName);
                end
                if variant.name == "nominal" && seed == options.Seeds(1)
                    nominalResults.(scenarioName) = result;
                end
                for run = result.runs
                    rows(end+1, :) = localRow(scenarioName, variant, seed, run); %#ok<AGROW>
                end
            end
            if options.Report
                fprintf("[%6.0f s] %s / %s done (%d seeds x %d estimators)\n", toc(startClock), ...
                    scenarioName, variant.name, numel(variant.seeds), numel(options.Estimators));
            end
        end
    end

    trials = cell2table(rows, VariableNames=localRowNames());
    summary = localSummary(trials);
    ratios = localRatios(summary,referenceName);
    wins = localWins(trials,referenceName);
    designs = cell2table(designRows, VariableNames=["Scenario", "SamplePeriod", "Estimator", "EgoTheta", ...
        "EgoThetaThreshold", "TargetTheta", "TargetThetaThreshold", "TargetLipschitz", ...
        "TargetGain1", "TargetGain2", "TargetGain3", "SlowestTargetRate", "FastestTargetRate", ...
        "YawGain", "SampledRealization", "Variant"]);

    writetable(trials, fullfile(outputDirectory, "trials.csv"));
    writetable(summary, fullfile(outputDirectory, "summary.csv"));
    writetable(ratios, fullfile(outputDirectory, "ratios.csv"));
    writetable(wins, fullfile(outputDirectory, "wins.csv"));
    writetable(designs, fullfile(outputDirectory, "designs.csv"));
    figures = localFigures(nominalResults, summary, options, figureDirectory);
    environment = struct("referenceEstimator",referenceName,"matlabVersion", string(version), "date", string(datetime("now")), ...
        "elapsedSeconds", toc(startClock), "trialCount", height(trials), ...
        "gitCommit", localGitCommit(repoRoot), "hostname", string(getenv("HOSTNAME")));
    campaign = struct("options", options, "variants", variants, "trials", trials, "summary", summary, ...
        "ratios", ratios, "wins", wins, "designs", designs, "figures", figures, ...
        "nominalResults", nominalResults, "environment", environment);
    localWriteJson(fullfile(outputDirectory, "summary.json"), campaign);
    localWriteMarkdown(fullfile(outputDirectory, "summary.md"), campaign);
    save(fullfile(outputDirectory, "campaign.mat"), "campaign", "-v7.3");
    if options.Report
        fprintf("Campaign complete: %d trials in %.0f s -> %s\n", height(trials), ...
            environment.elapsedSeconds, outputDirectory);
    end
end

%% Variants and trial rows

function variants = localVariants(names, seeds)
    few = seeds(1:min(3, numel(seeds)));
    variants = struct([]);
    for name = names
        variant = struct("name", name, "samplePeriod", 0.02, "noiseModel", "boundedUniform", ...
            "noiseScale", 1.0, "offsetScale", 1.0, "dropout", false, "seeds", seeds);
        switch name
            case "nominal"
                % defaults
            case "noiseFree"
                variant.noiseModel = "none";
                variant.seeds = seeds(1);
            case "sample25Hz"
                variant.samplePeriod = 0.04;
                variant.seeds = few;
            case "sample100Hz"
                variant.samplePeriod = 0.01;
                variant.seeds = few;
            case "noise2x"
                variant.noiseScale = 2.0;
                variant.seeds = few;
            case "largeOffset"
                variant.offsetScale = 3.0;
                variant.seeds = few;
            case "radarDropout"
                variant.dropout = true;
                variant.seeds = few;
            otherwise
                error("runObserverComparisonCampaign:unknownVariant", "Unknown variant %s.", name);
        end
        if isempty(variants)
            variants = variant;
        else
            variants(end+1) = variant; %#ok<AGROW>
        end
    end
end

function intervals = localDropout(variant, scenarioName)
    intervals = zeros(0, 2);
    if ~variant.dropout
        return
    end
    durations = struct("straightOncoming", 6.0, "circularCrossing", 6.0, "circularFollowing", 12.0, ...
        "avoidanceSwerve", 6.5, "lowRelativeVelocity", 12.0, "aggressiveEgo", 12.0);
    start = durations.(scenarioName)/3.0;
    intervals = [start, start + 0.5];
end

function prepared = localPrepared(runs)
    prepared = struct([]);
    for run = runs
        entry = struct("name", run.name, "runtime", run.runtime, "design", run.design, ...
            "description", run.description);
        if isempty(prepared)
            prepared = entry;
        else
            prepared(end+1) = entry; %#ok<AGROW>
        end
    end
end

function names = localRowNames()
    names = ["Scenario", "Variant", "Estimator", "Seed", "SamplePeriod", "NoiseScale", ...
        "OffsetScale", "HasDropout", "Completed", "Diverged", "FailureMessage", ...
        "RhoRmseM", "RhoMaxM", "TargetVelocityRmseMps", "TargetVelocityInertialRmseMps", ...
        "TargetAccelerationRmseMps2", "TargetSpeedRmseMps", "TargetSpeedMaxMps", ...
        "RelativeSpeedRmseMps", "RelativeSpeedMaxMps", "CourseRmseDeg", "CourseMaxDeg", ...
        "EgoPositionRmseM", "EgoVelocityRmseMps", "EgoYawRmseDeg", "EgoYawMaxDeg", ...
        "EgoSideslipRmseDeg", "PeakTransientRhoM", "PeakTransientVelocityMps", ...
        "PeakTransientAccelerationMps2", "ConvergenceTimeS", "MeanStepMs", "MaxStepMs", ...
        "IntegrationStepS", "EgoBodyJerkMaxMps3", "EgoYawAccelerationMaxRadps2", "RangeMaxM", ...
        "SteadyStartS", "SteadyRhoRmseM", "SteadyTargetVelocityRmseMps", "SteadyTargetSpeedRmseMps", ...
        "SteadyRelativeSpeedRmseMps", "SteadyCourseRmseDeg", "SteadyEgoYawRmseDeg"];
end

function row = localRow(scenarioName, variant, seed, run)
    m = run.metrics;
    row = {scenarioName, variant.name, run.name, seed, variant.samplePeriod, variant.noiseScale, ...
        variant.offsetScale, variant.dropout, m.completed, m.diverged, m.failureMessage, ...
        m.relativePositionRmse, m.relativePositionMax, m.targetVelocityRmse, ...
        m.targetVelocityInertialRmse, m.targetAccelerationRmse, m.targetSpeedRmse, ...
        m.targetSpeedMax, m.relativeSpeedRmse, m.relativeSpeedMax, m.courseRmseDeg, ...
        m.courseMaxDeg, m.egoPositionRmse, m.egoVelocityRmse, m.egoYawRmseDeg, m.egoYawMaxDeg, ...
        m.egoSideslipRmseDeg, m.peakTransientPositionError, m.peakTransientVelocityError, ...
        m.peakTransientAccelerationError, m.convergenceTime, m.meanStepMilliseconds, ...
        m.maximumStepMilliseconds, m.integrationStep, m.egoBodyJerkMaximum, ...
        m.egoYawAccelerationMaximum, m.relativeRangeMaximum, m.steadyStateStart, ...
        m.steadyRelativePositionRmse, m.steadyTargetVelocityRmse, m.steadyTargetSpeedRmse, ...
        m.steadyRelativeSpeedRmse, m.steadyCourseRmseDeg, m.steadyEgoYawRmseDeg};
end

function rows = localDesignRows(scenarioName, period, result)
    rows = {};
    for run = result.runs
        design = run.design;
        if run.name == "covariant"
            g = design.highGain;
            rows(end+1, :) = {scenarioName, period, run.name, g.egoPole, NaN, ...
                g.targetPole, NaN, NaN, NaN, NaN, NaN, g.targetPole, g.targetPole, ...
                g.headingGain, "cascade", "covariant"}; %#ok<AGROW>
        elseif run.name == "structured"
            gains = design.target.innovationGains;
            poles = design.target.bandwidth*design.target.closedLoopPoles;
            rows(end+1, :) = {scenarioName, period, run.name, design.velocity.gain, NaN, ...
                design.target.bandwidth, NaN, design.target.lipschitzCertificate.phiVelocity, ...
                gains(1), gains(2), gains(3), min(abs(real(poles))), max(abs(real(poles))), ...
                design.yaw.correctionBandwidth, "outputPredictor", "structured"}; %#ok<AGROW>
        else
            gains = design.target.innovationGains;
            poles = design.target.physicalPoles;
            rows(end+1, :) = {scenarioName, period, run.name, design.ego.theta, design.ego.thetaThreshold, ...
                design.target.theta, design.target.thetaThreshold, design.target.lipschitz, ...
                gains(1), gains(2), gains(3), min(abs(real(poles))), max(abs(real(poles))), ...
                design.yaw.gain, design.sampledRealization, design.variant}; %#ok<AGROW>
        end
    end
end

%% Aggregation

function summary = localSummary(trials)
    metrics = localMetricNames();
    keys = unique(trials(:, ["Scenario", "Variant", "Estimator"]), "rows", "stable");
    rows = cell(height(keys), 5 + numel(metrics));
    for index = 1:height(keys)
        selected = trials.Scenario == keys.Scenario(index) & trials.Variant == keys.Variant(index) ...
            & trials.Estimator == keys.Estimator(index);
        valid = selected & ~trials.Diverged;
        rows(index, 1:5) = {keys.Scenario(index), keys.Variant(index), keys.Estimator(index), ...
            sum(selected), sum(selected & trials.Diverged)};
        for metricIndex = 1:numel(metrics)
            values = trials.(metrics(metricIndex))(valid);
            if isempty(values)
                rows{index, 5 + metricIndex} = NaN;
            else
                rows{index, 5 + metricIndex} = mean(values);
            end
        end
    end
    summary = cell2table(rows, VariableNames=["Scenario", "Variant", "Estimator", "Trials", ...
        "Diverged", metrics]);
end

function ratios = localRatios(summary,referenceName)
% localRatios Mean metric divided by the reference mean of the same scenario and variant.
    metrics = localMetricNames();
    rows = cell(0,4+numel(metrics));
    for index = 1:height(summary)
        if summary.Estimator(index) == referenceName
            continue
        end
        reference = summary(summary.Scenario == summary.Scenario(index) ...
            & summary.Variant == summary.Variant(index) & summary.Estimator == referenceName, :);
        if height(reference) ~= 1
            continue
        end
        row = {summary.Scenario(index), summary.Variant(index), summary.Estimator(index), ...
            summary.Diverged(index)};
        for metric = metrics
            row{end+1} = summary.(metric)(index)/reference.(metric); %#ok<AGROW>
        end
        rows(end+1, :) = row; %#ok<AGROW>
    end
    ratios = cell2table(rows, VariableNames=["Scenario", "Variant", "Estimator", "Diverged", metrics]);
end

function wins = localWins(trials,referenceName)
% localWins Seeds on which the reference observer has the smaller error (diverged counts as a loss).
    metrics = ["RhoRmseM", "TargetSpeedRmseMps", "RelativeSpeedRmseMps", "CourseRmseDeg", ...
        "EgoYawRmseDeg", "TargetVelocityRmseMps", "SteadyRhoRmseM", "SteadyTargetSpeedRmseMps", ...
        "SteadyRelativeSpeedRmseMps", "SteadyCourseRmseDeg", "SteadyEgoYawRmseDeg"];
    keys = unique(trials(trials.Estimator ~= referenceName, ["Scenario", "Variant", "Estimator"]), ...
        "rows", "stable");
    rows = cell(height(keys), 4 + numel(metrics));
    for index = 1:height(keys)
        other = trials(trials.Scenario == keys.Scenario(index) & trials.Variant == keys.Variant(index) ...
            & trials.Estimator == keys.Estimator(index), :);
        reference = trials(trials.Scenario == keys.Scenario(index) & trials.Variant == keys.Variant(index) ...
            & trials.Estimator == referenceName, :);
        rows(index, 1:4) = {keys.Scenario(index), keys.Variant(index), keys.Estimator(index), height(other)};
        for metricIndex = 1:numel(metrics)
            count = 0;
            for seed = other.Seed.'
                candidate = other(other.Seed == seed, :);
                base = reference(reference.Seed == seed, :);
                if isempty(base) || isempty(candidate)
                    continue
                end
                if ~base.Diverged && (candidate.Diverged || base.(metrics(metricIndex)) < candidate.(metrics(metricIndex)))
                    count = count + 1;
                end
            end
            rows{index, 4 + metricIndex} = count;
        end
    end
    wins = cell2table(rows, VariableNames=["Scenario", "Variant", "Estimator", "Seeds", ...
        "Wins" + metrics]);
end

function metrics = localMetricNames()
    metrics = ["RhoRmseM", "RhoMaxM", "TargetVelocityRmseMps", "TargetVelocityInertialRmseMps", ...
        "TargetAccelerationRmseMps2", "TargetSpeedRmseMps", "TargetSpeedMaxMps", ...
        "RelativeSpeedRmseMps", "RelativeSpeedMaxMps", "CourseRmseDeg", "CourseMaxDeg", ...
        "EgoPositionRmseM", "EgoVelocityRmseMps", "EgoYawRmseDeg", "EgoYawMaxDeg", ...
        "EgoSideslipRmseDeg", "PeakTransientRhoM", "PeakTransientVelocityMps", ...
        "PeakTransientAccelerationMps2", "ConvergenceTimeS", "MeanStepMs", "MaxStepMs", ...
        "SteadyRhoRmseM", "SteadyTargetVelocityRmseMps", "SteadyTargetSpeedRmseMps", ...
        "SteadyRelativeSpeedRmseMps", "SteadyCourseRmseDeg", "SteadyEgoYawRmseDeg"];
end

%% Figures and documents

function figures = localFigures(nominalResults, summary, options, figureDirectory)
    figures = strings(0, 1);
    for scenarioName = string(fieldnames(nominalResults)).'
        handle = plotObserverComparison(nominalResults.(scenarioName), Visible=false);
        file = fullfile(figureDirectory, scenarioName + "_nominal_seed" ...
            + string(options.Seeds(1)) + ".png");
        exportgraphics(handle, file, Resolution=130);
        close(handle);
        figures(end+1, 1) = file; %#ok<AGROW>
    end
    nominal = summary(summary.Variant == "nominal", :);
    if isempty(nominal)
        return
    end
    metrics = ["RhoRmseM", "TargetSpeedRmseMps", "CourseRmseDeg", "EgoYawRmseDeg"];
    labels = ["relative position RMSE (m)", "target speed RMSE (m/s)", ...
        "course RMSE (deg)", "ego yaw RMSE (deg)"];
    handle = figure(Visible=false, Position=[100, 100, 1400, 800], Theme="light");
    layout = tiledlayout(handle, 2, 2, TileSpacing="compact", Padding="compact");
    title(layout, "Nominal variant: mean over seeds, diverged trials excluded (log scale)");
    scenarios = unique(nominal.Scenario, "stable");
    estimators = options.Estimators;
    for metricIndex = 1:numel(metrics)
        axesHandle = nexttile(layout);
        values = NaN(numel(scenarios), numel(estimators));
        for scenarioIndex = 1:numel(scenarios)
            for estimatorIndex = 1:numel(estimators)
                selected = nominal.Scenario == scenarios(scenarioIndex) ...
                    & nominal.Estimator == estimators(estimatorIndex);
                if any(selected)
                    values(scenarioIndex, estimatorIndex) = nominal.(metrics(metricIndex))(selected);
                end
            end
        end
        bar(axesHandle, categorical(scenarios, scenarios), values);
        set(axesHandle, "YScale", "log");
        grid(axesHandle, "on");
        ylabel(axesHandle, labels(metricIndex));
        if metricIndex == 1
            legend(axesHandle, estimators, Location="best", Interpreter="none");
        end
    end
    file = fullfile(figureDirectory, "nominal_summary.png");
    exportgraphics(handle, file, Resolution=130);
    close(handle);
    figures(end+1, 1) = file;
end

function localWriteJson(file, campaign)
    payload = struct("environment", campaign.environment, "options", campaign.options, ...
        "variants", campaign.variants, "summary", table2struct(campaign.summary), ...
        "ratios", table2struct(campaign.ratios), "wins", table2struct(campaign.wins), ...
        "designs", table2struct(campaign.designs), "figures", campaign.figures);
    text = jsonencode(payload, PrettyPrint=true);
    identifier = fopen(file, "w");
    closeFile = onCleanup(@() fclose(identifier));
    fprintf(identifier, "%s\n", text);
end

function localWriteMarkdown(file, campaign)
    identifier = fopen(file, "w");
    closeFile = onCleanup(@() fclose(identifier));
    environment = campaign.environment;
    fprintf(identifier, "# Observer comparison campaign (machine-generated)\n\n");
    fprintf(identifier, "MATLAB %s, %s, commit %s, %d trials in %.0f s.\n\n", environment.matlabVersion, ...
        environment.date, environment.gitCommit, environment.trialCount, environment.elapsedSeconds);
    summary = campaign.summary;
    metrics = ["RhoRmseM", "TargetSpeedRmseMps", "RelativeSpeedRmseMps", "CourseRmseDeg", ...
        "EgoYawRmseDeg", "TargetAccelerationRmseMps2", "ConvergenceTimeS", "MeanStepMs", ...
        "SteadyRhoRmseM", "SteadyTargetSpeedRmseMps", "SteadyRelativeSpeedRmseMps", ...
        "SteadyCourseRmseDeg", "SteadyEgoYawRmseDeg"];
    estimators = campaign.options.Estimators;
    for variant = campaign.variants
        fprintf(identifier, "## Variant %s\n\n", variant.name);
        fprintf(identifier, "Sample period %.3g s, noise %s x%.2g, offsets x%.2g, dropout %d, seeds %s.\n\n", ...
            variant.samplePeriod, variant.noiseModel, variant.noiseScale, variant.offsetScale, ...
            variant.dropout, mat2str(variant.seeds));
        for metric = metrics
            fprintf(identifier, "### %s (mean over non-diverged seeds; d = diverged count)\n\n", metric);
            fprintf(identifier, "| Scenario | %s |\n", strjoin(estimators, " | "));
            fprintf(identifier, "| --- |%s\n", repmat(' ---: |', 1, numel(estimators)));
            for scenario = campaign.options.Scenarios
                fprintf(identifier, "| %s |", scenario);
                for estimator = estimators
                    selected = summary.Scenario == scenario & summary.Variant == variant.name ...
                        & summary.Estimator == estimator;
                    if ~any(selected)
                        fprintf(identifier, " n/a |");
                        continue
                    end
                    value = summary.(metric)(selected);
                    diverged = summary.Diverged(selected);
                    if diverged > 0
                        fprintf(identifier, " %.4g (d%d) |", value, diverged);
                    else
                        fprintf(identifier, " %.4g |", value);
                    end
                end
                fprintf(identifier, "\n");
            end
            fprintf(identifier, "\n");
        end
    end
    fprintf(identifier, "## Designs\n\n");
    designs = campaign.designs;
    fprintf(identifier, "| Scenario | Period (s) | Estimator | ego rate (threshold) | target rate (threshold) | gamma_C | target gains | slowest/fastest target rate (1/s) | yaw gain |\n");
    fprintf(identifier, "| --- | ---: | --- | ---: | ---: | ---: | --- | --- | ---: |\n");
    for index = 1:height(designs)
        fprintf(identifier, "| %s | %.4g | %s | %.4g (%.4g) | %.4g (%.4g) | %.4g | [%.4g, %.4g, %.4g] | %.3g / %.3g | %.4g |\n", ...
            designs.Scenario(index), designs.SamplePeriod(index), designs.Estimator(index), designs.EgoTheta(index), ...
            designs.EgoThetaThreshold(index), designs.TargetTheta(index), ...
            designs.TargetThetaThreshold(index), designs.TargetLipschitz(index), ...
            designs.TargetGain1(index), designs.TargetGain2(index), designs.TargetGain3(index), ...
            designs.SlowestTargetRate(index), designs.FastestTargetRate(index), designs.YawGain(index));
    end
    fprintf(identifier, "\n## Figures\n\n");
    for figureFile = campaign.figures.'
        [~, name, extension] = fileparts(figureFile);
        fprintf(identifier, "- figures/%s%s\n", name, extension);
    end
end

function commit = localGitCommit(repoRoot)
    [status, text] = system(sprintf("git -C ""%s"" rev-parse HEAD", repoRoot));
    if status == 0
        commit = strtrim(string(text));
    else
        commit = "unknown";
    end
end
