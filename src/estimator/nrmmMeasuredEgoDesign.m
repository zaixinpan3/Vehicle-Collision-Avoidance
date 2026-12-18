function compact=nrmmMeasuredEgoDesign(design)
% Keep only numeric calibration used by the shared measured-interval equations.
    domain=design.target.domain;
    if isfield(domain,'regularizationSpeedMinimum')
        domain.speedMinimum=domain.regularizationSpeedMinimum;
        domain=rmfield(domain,'regularizationSpeedMinimum');
    end
    course=design.yaw.courseModel;op=design.operatingDomain;
    course=struct('rearAxleDistance',course.rearAxleDistance,'sideslipDomainMaximum',course.sideslipDomainMaximum, ...
        'singleTrackYawRateMismatchMaximum',course.singleTrackYawRateMismatchMaximum);
    operating=struct('egoSpeedMaximum',op.egoSpeedMaximum,'egoYawRateMaximum',op.egoYawRateMaximum);
    compact=struct('velocity',struct('gain',design.velocity.gain),'position',struct('gain',design.position.gain), ...
        'target',struct('domain',domain,'innovationGains',design.target.innovationGains), ...
        'yaw',struct('courseModel',course,'correctionBandwidth',design.yaw.correctionBandwidth), ...
        'sensors',design.sensors,'operatingDomain',operating, ...
        'egoModel',design.egoModel,'positionVelocity',struct('bandwidth',design.positionVelocity.bandwidth));
end
