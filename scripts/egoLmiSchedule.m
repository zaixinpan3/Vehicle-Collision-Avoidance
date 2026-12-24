function [rate,weights,b] = egoLmiSchedule(metric,level,imuBounds,limits)
%egoLmiSchedule Solve the observer LMI for the current information matrix.
% imuBounds is [accelerometer error in m/s^2; gyro error in rad/s].
% limits gives the lower and upper forgetting rates in 1/s. The weights
% correspond to the normalized channels with strictly positive bounds.
    validateattributes(level,{'double'},{'real','finite','scalar','nonnegative'});
    validateattributes(imuBounds,{'double'},{'real','finite','numel',2,'nonnegative'});
    validateattributes(limits,{'double'},{'real','finite','numel',2,'positive','nondecreasing'});
    assert(isequal(size(metric),[3,3]) && norm(metric-metric','fro') ...
        <=1e-12*norm(metric,'fro'),'Expected a Hermitian information matrix.');
    [~,flag] = chol(metric);
    assert(flag==0,'Expected positive definite information.');
    channels = [zeros(1,2);diag(imuBounds)];
    channels = channels(:,imuBounds>0);
    sums = sum(abs(channels'*metric*channels),2);
    b = sum(sums);
    if isempty(sums)
        rate = limits(1);
    elseif level==0
        rate = limits(2);
    else
        rate = min(limits(2),max(limits(1),sqrt(b/level)));
    end
    weights = diag(sums/rate);
end
