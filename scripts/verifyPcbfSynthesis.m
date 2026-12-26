function report = verifyPcbfSynthesis()
%verifyPcbfSynthesis Compare two offline gain solvers on a fixed matrix sequence.
% Use the repository vehicle parameters and the synthetic two-hold maneuver.
% Report wall times in seconds, including model assembly for the SDP.
    c = innovationTubeConfig(true);
    near = verifyInnovationTube(c);
    p = near.problem;
    direct = near.design;
    reference = designJointTube(p,true);
    assert(direct.method=="Riccati" && abs(direct.objective-direct.lowerBound)<1e-10);
    assert(abs(direct.objective-reference.objective)<1e-6);
    riccatiS = medianTime(p,false,100);
    sdpS = medianTime(p,true,5);
    report = struct('direct',direct,'reference',reference,'riccatiS',riccatiS, ...
        'sdpS',sdpS,'minimumEigenvalue',near.minimumEigenvalue);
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
