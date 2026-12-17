function cfg = nrmmEllipsoidConfig()
% Illustrative SI bounds for the standalone sampled observer.
% Replace these with covering bounds for the actual sensors and encounter.
    cfg = struct('positionError',0.04,'radarError',0.05, ... % m
        'accelerationError',0.03,'yawRateError',0.002, ... % m/s^2, rad/s
        'targetSpeedMax',20,'targetAccelerationMax',3, ... % m/s, m/s^2
        'curvatureMax',0.04,'rearDistance',1.6, ... % 1/m, m
        'relativeWeights',[0.85 0.08 0.07],'egoWeights',[0.85 0.08 0.07], ...
        'nonlinear',true,'allowStop',true);
end
