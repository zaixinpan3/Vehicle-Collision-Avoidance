function [s,states,errors,increments,measuredLimits,last] = nrmmEgoSensorBlock( ...
        s,readings,input,straight,heading,base,data,settings,design,step,substeps)
% Consecutive synchronized readings under one held input. Every column has its
% own GNSS, IMU and gyro correction before the next predictor interval.
    N=size(readings,2);
    assert(N>0);
    states=zeros(6,N);errors=states;increments=zeros(2,N);measuredLimits=zeros(3,N);
    dt=s.filter.samplePeriod;noise=design.sensors;vmax=design.operatingDomain.egoSpeedMaximum;
    j=1;
    while true
        t=readings(1,j);p=readings(2:3,j);acceleration=readings(4:5,j);rate=readings(6,j);
        assert(abs(t-s.time)<=64*eps(max([1,abs(t),abs(s.time),dt])), ...
            'onlineNrmmTrackingRuntime:offSampleGrid','The sample time must equal the observer time.');
        [limits,s.cone,rolling]=nrmmRollingBounds.hold(s.momentum.body,2*dt,base,data,settings,vmax,s.cone);
        [increment,measured]=nrmmRollingBounds.increment(s.momentum.body,t-s.momentum.time,s.gyro.rate,rate, ...
            noise.gyroscopeNoiseMaximum,input,limits,base,data,settings.wheelbase,design.egoModel.parameterUncertainty, ...
            vmax,rolling,@nrmmRollingBounds.interval);
        increments(:,j)=increment;
        measuredLimits(:,j)=[measured.acceleration;measured.bodyAccelerationRate;measured.yawAcceleration];
        arc=nrmmYawSet("propagate",s.gyro.orientation,increment(1),increment(2));
        orientation=nrmmYawSet("intersect",s.orientation,arc);
        filter=nrmmObserverVectorField("positionVelocity","measure",s.filter,p,noise.positionNoiseMaximum);
        s.state(5:6)=p;
        vel=filter.point(3:4);design.sensors.velocityNoiseMaximum=filter.velocityRadius;
        [next,current,lateral]=nrmmMeasuredEgoInterval(s.state,orientation,s.bodyRadius,s.valid,t,vel, ...
            filter.velocityRadius,acceleration,rate,input,s.cone,limits,design,step,substeps);
        s.filter=nrmmObserverVectorField("positionVelocity","boundedPredict",filter,acceleration,s.state(15),current.yaw,design,limits);
        ego=[s.state(3:4);s.state(15);s.state(1:2);rate];
        published=current;
        if straight
            assert(abs(rate)<=noise.gyroscopeNoiseMaximum+1e-9 && abs(acceleration(2))<=noise.accelerometerNoiseMaximum+1e-9, ...
                'onlineNrmmTrackingRuntime:inconsistentStraightMotion','Measurements contradict straight motion.');
            ego(3)=heading;ego(5)=0;published.yaw=0;
            published.orientationSet=nrmmYawSet("initialize",heading,0);
        end
        obs=struct('gnssPosition',p,'gnssVelocity',vel,'yawRate',rate,'courseGeometry',struct('lateralMeasurement',lateral));
        out=struct('egoPositionInertial',ego(1:2),'egoBodyVelocity',ego(4:5),'egoYaw',ego(3));
        pub=struct('yaw',published.yaw,'orientationSet',published.orientationSet,'egoValid',current.egoValid, ...
            'bodyVelocity',current.bodyVelocity,'holdBounds',limits);
        bounds=nrmmControllerErrorBounds("egoBounds",out,pub,obs,design,0);
        if straight,ego(6)=0;bounds([3,5,6])=0;end
        assert(all(isfinite(bounds)),'collisionAvoidanceController:egoBoundUnavailable', ...
            'The ego observer could not enclose its current state.');
        s.gyro=struct('rate',ego(6),'orientation',pub.orientationSet);
        body=ego(4:6);box=body+bounds(4:6)*[-1,1];
        s.momentum=nrmmRollingBounds.momentum(s.momentum,true,t,box,true,input,acceleration,data,limits,design.egoModel.parameterUncertainty);
        errors(:,j)=bounds;
        errors(4:5,j)=min(bounds(4:5),max(abs(s.momentum.body(1:2,:)-body(1:2)),[],2));
        states(:,j)=ego;
        s.state=next.state;s.orientation=next.orientationSet;s.bodyRadius=next.bodyVelocity;s.valid=current.egoValid;s.time=t+dt;
        % Reconstruct the public certificate at the last reading only.
        last=struct('velocity',vel,'noise',filter.velocityRadius,'current',published,'lateral',lateral, ...
            'hold',limits,'yaw',next.yaw,'gyroError',next.lastGyroscopeHoldError);
        if j==N,break;end
        j=j+1;
    end
end
