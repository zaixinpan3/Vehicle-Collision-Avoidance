function bound = innovationPathBudget(coefficients,decay,source,level)
%innovationPathBudget Support of the discounted innovation budgets.
% The final coefficient multiplies the square root of the observer level.
% The result has the projected row's units (m or m/s for the vehicle).
    arguments
        coefficients (:,1) double {mustBeNonempty,mustBeFinite,mustBeNonnegative}
        decay (1,1) double {mustBePositive,mustBeLessThanOrEqual(decay,1)}
        source (1,1) double {mustBeFinite,mustBeNonnegative}
        level (1,1) double {mustBeFinite,mustBeNonnegative}
    end
    count = numel(coefficients)-1;
    if count==0
        bound = coefficients(end)*sqrt(level);
        return
    end
    % The last innovation and terminal error draw on the same energy.
    weight = coefficients(1:count);
    weight(end) = hypot(weight(end),coefficients(end));
    if source==0 || count==1
        for i = count-1:-1:1
            weight(i) = hypot(weight(i),sqrt(decay)*weight(i+1));
        end
        bound = weight(1)*sqrt(decay*level+source);
        return
    end

    % Work in logs so that neither inverse decay powers nor ratios overflow.
    logPower = (0:count-1)'*log(decay);
    logWeight = 2*log(weight)+logPower;
    logEnergy = log(source)-logPower;
    logEnergy(1) = log(decay*level+source);
    top = 0;
    for i = 1:count
        top = top+1;
        logWeight(top) = logWeight(i);
        logEnergy(top) = logEnergy(i);
        % A larger right ratio moves available energy to later holds.
        while top>1 && logWeight(top-1)-logEnergy(top-1)<logWeight(top)-logEnergy(top)
            top = top-1;
            logWeight(top) = logSum(logWeight(top),logWeight(top+1));
            logEnergy(top) = logSum(logEnergy(top),logEnergy(top+1));
        end
    end
    bound = sum(exp((logWeight(1:top)+logEnergy(1:top))/2));
end

function total = logSum(a,b)
    % A strict increase ensures at least one nonzero weight in a merge.
    total = max(a,b)+log1p(exp(-abs(a-b)));
end
