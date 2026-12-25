function [weights,factor] = pcbfSlackWeights(horizon,factor)
%pcbfSlackWeights Largest positive stage weights for a given shift factor.
% The horizon counts all holds, including the terminal continuation.
    arguments
        horizon (1,1) double {mustBeInteger,mustBePositive,mustBeFinite}
        factor (1,1) double {mustBeNonnegative,mustBeLessThan(factor,1)} = 1-1/horizon
    end
    weights = cumprod([1;repmat(factor,horizon-1,1)]);
    assert(weights(end)>0,'pcbfSlackWeights:zeroWeight', ...
        'Every stage weight must be positive, including after rounding.');
end
