function [centerMps,radiusMps,tBracket] = egoBodyVelocityDisk(cHatMps,qHat,shapeCq)
%egoBodyVelocityDisk Smallest body velocity disk from the ego ellipsoid.
% shapeCq is the (c,q) principal block of level times the inverse metric.
% c is inertial velocity in m/s and q is the dimensionless heading phasor.
% tBracket brackets t = 1 - x in real arithmetic. This double-precision
% calculation does not provide directed rounding of the data or the root.
    validateattributes(cHatMps,{'double'},{'scalar','finite'});
    validateattributes(qHat,{'double'},{'scalar','finite'});
    validateattributes(shapeCq,{'double'},{'size',[2,2],'finite'});
    assert(norm(shapeCq-shapeCq','fro')<=1e-12*norm(shapeCq,'fro'), ...
        'egoBodyVelocityDisk:shape','Expected a Hermitian shape.');
    r = abs(qHat);
    if ~any(shapeCq(:))
        assert(r==1,'egoBodyVelocityDisk:empty','Zero level requires a unit heading.');
        centerMps = conj(qHat)*cHatMps;
        radiusMps = 0;
        tBracket = [0,0];
        return
    end

    % Reorder to (q,c). The lower diagonal gives sqrt(C) and sqrt(S).
    shapeCq = (shapeCq+shapeCq')/2;
    [factor,flag] = chol(shapeCq([2,1],[2,1]),'lower');
    assert(flag==0,'egoBodyVelocityDisk:shape','Expected a positive definite shape.');
    c = real(shapeCq(2,2));
    span = c-(1-r)^2;
    assert(span>=0,'egoBodyVelocityDisk:empty','No unit heading meets the bound.');
    rootC = factor(1,1);
    rootSMps = factor(2,2);
    bMps = factor(2,1)/rootC;
    if r==0
        centerMps = bMps;
        radiusMps = abs(cHatMps)+rootSMps*sqrt(span/c);
        tBracket = [1,1];
        return
    end

    projectedMps = conj(qHat/r)*cHatMps;
    armMps = abs(projectedMps-r*bMps);
    lower = 0;
    upper = min(1,span/(2*r));
    if armMps==0
        upper = 0;
    end
    % Compare derivative terms without dividing by either endpoint radical.
    for j = 1:55
        t = (lower+upper)/2;
        if t==lower || t==upper
            break
        end
        left = armMps*(1-t)*sqrt(max(0,span-2*r*t));
        right = rootSMps*(r/rootC)*sqrt(t*(2-t));
        if left>right
            lower = t;
        else
            upper = t;
        end
    end
    tBracket = [lower,upper];
    mid = (lower+upper)/2;
    % Avoid subtracting two large b terms when q is very tightly known.
    centerMps = (1-mid)*projectedMps+((1-r)+r*mid)*bMps;
    radiusMps = armMps*(sqrt(upper*(2-upper))+(upper-lower)/2) ...
        +rootSMps*sqrt(max(0,span-2*r*lower)/c);
end
