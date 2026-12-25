function [selected,solvedFresh,lowerM,freshM] = selectPcbfFrame(inherited,fresh,solveFresh)
%selectPcbfFrame Screen a fresh SOCP after solving in the inherited frame.
% The projection, footprint and acceleration bound all use the fresh axes.
% upperM and lowerGuardM allow for one-sided numerical error allowances.
    assert(fresh.lowerGuardM>=0 && isfinite(fresh.lowerGuardM));
    lowerM = max(0,fresh.marginM+fresh.supportM+fresh.holdS^2*fresh.accelerationMps2/8 ...
        -fresh.projectionM-fresh.lowerGuardM);
    selected = inherited;
    freshM = NaN;
    solvedFresh = ~isfinite(inherited.upperM) || inherited.upperM>lowerM;
    if solvedFresh
        candidate = solveFresh();
        freshM = candidate.slackM;
        if freshM<inherited.slackM
            selected = candidate;
        end
    end
end
