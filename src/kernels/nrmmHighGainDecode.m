function [point,fit,certificate]=nrmmHighGainDecode(z,gram,fix,radius,settings,bandwidth,limits,rest,parameters,channelRadius)
%#codegen
    state=struct('z',z,'P',gram,'fix',fix,'fixRadius',radius,'channelRadius',channelRadius);
    domain=struct('speedMaximum',parameters(1),'scalarAccelerationMaximum',parameters(2), ...
        'sideslipMaximum',parameters(3),'rearAxleDistance',parameters(4), ...
        'yawRateMaximum',parameters(5),'accelerationNormBound',parameters(6));
    design=struct('domain',domain,'turnLimit',settings(1),'iterations',settings(2),'bandwidth',bandwidth);
    [point,fit,certificate]=covariantHighGain.decodeMoments(state,design,limits,rest);
end
