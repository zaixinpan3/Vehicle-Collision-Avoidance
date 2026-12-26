function [clearanceM,lossM] = pcbfHoldClearance(leftM,rightM,supportM,curvatureM, ...
        savingM,extraCurvatureM)
%pcbfHoldClearance Exact minimum of the stronger pointwise bound in metres.
% supportM includes the target disk. The optional savings and curvature
% increment are fixed for the hold. Loss is relative to the lower endpoint.
    arguments
        leftM double {mustBeReal,mustBeFinite}
        rightM double {mustBeReal,mustBeFinite}
        supportM (1,1) double {mustBeReal,mustBeFinite}
        curvatureM (1,1) double {mustBeNonnegative,mustBeFinite}
        savingM (1,2) double {mustBeNonnegative,mustBeFinite} = [0,0]
        extraCurvatureM (1,1) double {mustBeNonnegative,mustBeFinite} = 0
    end
    if extraCurvatureM<=sum(sqrt(savingM))^2
        leftM = leftM+savingM(1);
        rightM = rightM+savingM(2);
        curvatureM = curvatureM+extraCurvatureM;
    elseif any(savingM)
        % A minimum of the upper envelope occurs at a stationary point,
        % a crossing or an endpoint. Factor the discriminant near tangency.
        a = extraCurvatureM;
        disc = (a-sum(sqrt(savingM))^2)*(a-diff(sqrt(savingM))^2);
        q = (a-diff(savingM)+sqrt(disc))/2;
        pointM = curvatureM+a;
        envelope = @(s) (1-s).*leftM+s.*rightM-curvatureM*s.*(1-s) ...
            +max(0,(1-s)*savingM(1)+s*savingM(2)-a*s.*(1-s));
        lowestM = min(leftM+savingM(1),rightM+savingM(2));
        bestM = min(lowestM,min(envelope(savingM(1)/q),envelope(q/a)));
        clip = @(s) min(1,max(0,s));
        if curvatureM>0
            bestM = min(bestM,envelope(clip(0.5+(leftM-rightM)/(2*curvatureM))));
        end
        bestM = min(bestM,envelope(clip(0.5+(leftM-rightM-diff(savingM))/(2*pointM))));
        clearanceM = bestM-supportM;
        lossM = lowestM-bestM;
        return
    end
    lossM = max(0,curvatureM-abs(rightM-leftM));
    if curvatureM>0
        lossM = 0.25*lossM.*(lossM/curvatureM);
    end
    clearanceM = min(leftM,rightM)-supportM-lossM;
end
