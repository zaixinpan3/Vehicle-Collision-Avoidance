function requiredM = pcbfProjectionRequirement(deltaM,supportM,curvatureM, ...
        savingM,extraCurvatureM)
%pcbfProjectionRequirement Required left projection for an entire arc.
% deltaM is the right projection minus the left one. At each time use
% the smaller requirement from the disk and material-point inequalities.
% The slack is max(0,requiredM-leftM). All inputs and outputs are in metres.
    arguments
        deltaM double {mustBeReal,mustBeFinite}
        supportM (1,1) double {mustBeReal,mustBeFinite}
        curvatureM (1,1) double {mustBeNonnegative,mustBeFinite} = 0
        savingM (1,2) double {mustBeNonnegative,mustBeFinite} = [0,0]
        extraCurvatureM (1,1) double {mustBeReal,mustBeFinite} = 0
    end
    a = extraCurvatureM;
    assert(curvatureM+a>=0,'pcbf:curvature', ...
        'The rectangle interpolation coefficient must be nonnegative.');
    peak = @(v) supportM-v.*deltaM+curvatureM*v.*(1-v) ...
        -max(0,(1-v)*savingM(1)+v*savingM(2)-a*v.*(1-v));
    clip = @(v) min(1,max(0,v));
    % A maximum of the lower envelope occurs at an endpoint, at the
    % vertex of an active quadratic, or where the quadratics cross.
    requiredM = max(peak(0),peak(1));
    if curvatureM>0
        requiredM = max(requiredM,peak(clip(0.5-0.5*deltaM/curvatureM)));
    end
    if any(savingM) || a<0
        if curvatureM+a>0
            v = clip(0.5-0.5*(deltaM+diff(savingM))/(curvatureM+a));
            requiredM = max(requiredM,peak(v));
        end
        if a>sum(sqrt(savingM))^2
            % Factor the discriminant near tangency. The product of
            % the roots supplies the smaller one without cancellation.
            disc = (a-sum(sqrt(savingM))^2)*(a-diff(sqrt(savingM))^2);
            q = (a-diff(savingM)+sqrt(disc))/2;
            requiredM = max(requiredM,max(peak(clip(savingM(1)/q)),peak(clip(q/a))));
        end
    end
    assert(all(isfinite(requiredM),'all'),'pcbf:projection','Nonfinite projection bound.');
end
