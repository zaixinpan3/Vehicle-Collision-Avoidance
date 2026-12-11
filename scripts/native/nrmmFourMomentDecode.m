function [point,fit,certificate]=nrmmFourMomentDecode(z,gram,fix,radius,jet,bandwidth,limits,rest,parameters,channelRadius)
%#codegen
    state=struct('z',z,'P',gram,'fix',fix,'fixRadius',radius,'channelRadius',channelRadius);
    domain=struct('speedMaximum',parameters(1),'scalarAccelerationMaximum',parameters(2), ...
        'sideslipMaximum',parameters(3),'rearAxleDistance',parameters(4), ...
        'yawRateMaximum',parameters(5),'accelerationNormBound',parameters(6));
    design=struct('domain',domain,'order',4,'jet',jet,'bandwidth',bandwidth);
    [point,fit,certificate]=kklTargetObserver.decodeMoments(state,design,limits,rest);
end
