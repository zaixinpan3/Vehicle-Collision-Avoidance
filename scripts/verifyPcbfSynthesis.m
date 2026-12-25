function report = verifyPcbfSynthesis()
%verifyPcbfSynthesis Compare two gain solvers and audit both frame decisions.
% Use the repository vehicle parameters and the synthetic two-hold maneuver.
% Report wall times in seconds, including model assembly for the SDP.
    c = innovationTubeConfig(true);
    near = verifyInnovationTube(c,true);
    c.rangeM = c.rangeM+0.10;
    far = verifyInnovationTube(c,true);
    p = near.problem;
    direct = near.design;
    reference = designJointTube(p,true);
    assert(direct.method=="Riccati" && abs(direct.objective-direct.lowerBound)<1e-10);
    assert(abs(direct.objective-reference.objective)<1e-6);
    riccatiS = medianTime(p,false,100);
    sdpS = medianTime(p,true,5);
    frames = [near.frames;far.frames];
    frames.rangeM = repelem(c.rangeM+[-0.10;0],2);
    assert(all(near.frames.solvedFresh) && ~any(far.frames.solvedFresh));
    % Compare sampled separation in the conservative support direction
    % to the lower bound claimed by the plan on each replayed hold.
    checks = near.checks;
    checks.gapAboveBoundM = checks.minimumSampledGapM-(c.margin-checks.slackM);
    terminalReserveM = near.first.lastProjectionM-c.terminalSupportM-c.margin;
    report = struct('direct',direct,'reference',reference,'riccatiS',riccatiS, ...
        'sdpS',sdpS,'minimumEigenvalue',near.minimumEigenvalue, ...
        'terminalReserveM',terminalReserveM,'checks',checks,'frames',frames);
end

function seconds = medianTime(problem,forceSdp,count)
    samples = zeros(1,count);
    for j = 1:count
        clock = tic;
        designJointTube(problem,forceSdp);
        samples(j) = toc(clock);
    end
    seconds = median(samples);
end
