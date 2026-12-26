function varargout = onlineNrmmTrackingRuntime(action, varargin)
% GNSS/IMU and radar tracking. Prepare cfg offline with nrmmContinuousDesign.
% The continuous path integrates on each completed IMU interval. Supply
% frame.fixes = [GNSS positions; radar positions] (4xN) and matching
% endpoint fields. Prepare the common metric before admission.
% Complex x+iy denotes a plane in SI units.
% X = [relative position; inertial velocity difference; target acceleration]
% in current ego axes. Z = [ego position; inertial velocity; heading phasor]
% in world axes. Initial radii cover the three component errors separately.
    switch string(action)
        case "ellipsoidPrepare"
            varargout{1} = localPrepare(varargin{:});
        case "ellipsoidInitialize"
            assert(numel(varargin)==6,'nrmmEllipsoid:prior','Expected six initialization arguments.');
            varargout{1} = localEllipsoidInitialize(varargin{:});
        case "ellipsoidStep"
            [varargout{1:nargout}] = localEllipsoidStep(varargin{:});
        case "ellipsoidOutput"
            varargout{1} = localEllipsoidOutput(varargin{:});
        otherwise
            error('nrmmEllipsoid:action','Unknown continuous observer action.');
    end
end

function state = localPrepare(frame,relative,radii,cfg)
    % Two GNSS endpoints and reconstructed IMU holds. No initial speed or
    % heading is supplied. The radar prior refers to the right endpoint.
    validateattributes(frame.startTime,{'double'},{'scalar','real','finite'});
    validateattributes(frame.time,{'double'},{'scalar','real','finite','>',frame.startTime});
    for key = ["startPosition","position","relativePosition"]
        validateattributes(frame.(key),{'double'},{'size',[2 1],'real','finite'});
    end
    validateattributes(relative,{'double'},{'size',[2 1],'finite'});
    validateattributes(radii,{'double'},{'size',[2 1],'real','finite','positive'});
    duration = frame.time-frame.startTime;
    [theta,i0,i1] = localPreintegrate(frame,duration,frame.startTime);
    assert(all(vecnorm(frame.acceleration)<=cfg.imuAccelerationMax), ...
        'nrmmFlow:imu','Preparation IMU exceeds the declared domain.');
    moment = exp(-1i*theta)*(i0-i1/duration);
    point = @(v) complex(v(1),v(2));
    average = point(frame.position-frame.startPosition)/duration;
    radius = 2*cfg.positionError/duration+duration*cfg.accelerationError/2 ...
        +duration^2*cfg.imuAccelerationMax*cfg.yawRateError/6;
    state = localEllipsoidInitialize(frame.time,[point(frame.relativePosition);relative], ...
        [cfg.radarError;radii],[point(frame.position);average;0], ...
        [cfg.positionError;radius;1],cfg,moment);
end

function state = localEllipsoidInitialize(time,x,rx,z,rz,cfg,moment)
    arguments
        time (1,1) double {mustBeReal,mustBeFinite}
        x (3,1) double {mustBeFinite}
        rx (3,1) double {mustBeReal,mustBeFinite,mustBePositive}
        z (3,1) double {mustBeFinite}
        rz (3,1) double {mustBeReal,mustBeFinite,mustBePositive}
        cfg (1,1) struct
        moment (1,1) double {mustBeFinite} = 0
    end
    for name = ["positionError","radarError","rearDistance"]
        validateattributes(cfg.(name),{'double'},{'real','scalar','finite','positive'});
    end
    for name = ["accelerationError","yawRateError","targetSpeedMax", ...
            "targetAccelerationMax","curvatureMax"]
        validateattributes(cfg.(name),{'double'},{'real','scalar','finite','nonnegative'});
    end
    assert(isfield(cfg,'flow'),'nrmmEllipsoid:design','Prepare the continuous observer before admission.');
    state = nrmmContinuousObserver.initialize(time,x,rx,z,rz,cfg,moment);
end

function [state,out,increment] = localEllipsoidStep(state,frame)
    cfg = state.cfg;
    validateattributes(frame.time,{'double'},{'scalar','real','finite','>',state.time});
    h = frame.time-state.time;
    % The common metric and sensor reconstruction bounds cover every
    % shorter interval. A live reading ends the current integration.
    assert(h<=cfg.sampleTime+32*eps(max(1,abs(frame.time))), ...
        'nrmmEllipsoid:period','Observation interval exceeds the design window.');
    [theta,i0,i1] = localPreintegrate(frame,h,state.time);
    state = nrmmContinuousObserver.step(state,frame,theta,i0,i1);
    out = localEllipsoidOutput(state);
    % Completed hold, in axes frozen at its start. Displacement excludes
    % the common initial tangent used in the target prediction.
    increment = struct('yawRadians',theta,'velocityMps',i0,'displacementMeters',i1);
end

function out = localEllipsoidOutput(state)
    cfg = state.cfg;
    out.x = state.x;
    out.p = state.p;
    out.rx = sqrt(diag(state.p));
    out.rz = [state.translationRadii;state.headingRadius];
    out.egoBound = state.egoBound;
    if isfield(state,'freeCenter')
        out.normalizedInnovation = state.normalizedInnovation;
        out.windowBudget = state.windowBudget;
        out.schedule = state.schedule;
        out.freeCenter = state.freeCenter;
    end
    out.tau = state.tau;
    out.egoTau = state.egoTau;
    out.egoPosition = state.z(1);
    out.egoVelocity = state.z(2);
    out.relativePosition = state.x(1);
    out.relativeVelocity = state.x(2);
    out.targetAcceleration = state.x(3);
    [out.v,out.rv,out.heading,out.headingChord] = localVelocity(state);
    out.w = out.v+out.relativeVelocity;
    out.rw = out.rv+out.rx(2);
    out.speed = abs(out.w);
    out.speedLower = max(0,out.speed-out.rw);
    if out.speedLower > cfg.targetSpeedMax
        error("nrmmEllipsoid:speed","Speed conflicts with the physical bounds.");
    end
    out.resolved = out.speedLower > 0;
    out.parameterBox = nrmmTargetParameters.observe(out,cfg);
    out.ratio = NaN;
    out.ratioRadius = NaN;
    out.course = NaN;
    out.courseError = NaN;
    out.curvature = NaN;
    out.curvatureRadius = NaN;
    out.tangential = NaN;
    out.tangentialRadius = NaN;
    out.sideslip = [NaN NaN];
    out.relativeYaw = [NaN NaN];
    if ~out.resolved
        return
    end
    out.ratio = out.targetAcceleration/out.w;
    out.ratioRadius = (out.rx(3)+abs(out.ratio)*out.rw)/out.speedLower;
    out.course = angle(out.w);
    out.courseError = asin(out.rw/out.speed);
    out.curvature = imag(out.ratio)/out.speed;
    out.curvatureRadius = (out.ratioRadius+abs(out.curvature)*out.rw)/out.speedLower;
    out.tangential = out.speed*real(out.ratio);
    out.tangentialRadius = out.rx(3)+2*abs(out.targetAcceleration)*sin(out.courseError/2);
    if abs(out.tangential)>cfg.targetAccelerationMax+out.tangentialRadius
        error("nrmmEllipsoid:acceleration","Tangential acceleration conflicts with the physical bounds.");
    end
    limits = [max(-cfg.curvatureMax,out.curvature-out.curvatureRadius), ...
        min(cfg.curvatureMax,out.curvature+out.curvatureRadius)];
    if limits(1) > limits(2)
        error("nrmmEllipsoid:curvature","Curvature conflicts with the physical bounds.");
    end
    out.sideslip = asin(cfg.rearDistance*limits);
    % Unwrapped interval around the estimated course, modulo 2*pi.
    out.relativeYaw = out.course+[-1 1]*out.courseError-fliplr(out.sideslip);
end

function [v,rv,heading,chord] = localVelocity(state)
    heading = state.z(3);
    chord = state.headingRadius;
    v = conj(heading)*state.zE(2)+state.u(2);
    rv = state.velocityRadius;
end

function [theta,i0,i1] = localPreintegrate(frame,h,start)
    dt = frame.durations;
    validateattributes(dt,{'double'},{'row','real','positive','finite','nonempty'});
    validateattributes(frame.yawRate,{'double'},{'real','finite','size',size(dt)});
    validateattributes(frame.acceleration,{'double'},{'real','finite','size',[2,numel(dt)]});
    if abs(sum(dt)-h) > 32*eps(max([1 abs(start) h]))*numel(dt)
        error("nrmmEllipsoid:interval","IMU holds must span the completed interval.");
    end
    a = complex(frame.acceleration(1,:),frame.acceleration(2,:));
    theta = 0;
    i0 = 0;
    i1 = 0;
    for k = 1:numel(dt)
        z = 1i*dt(k)*frame.yawRate(k);
        if abs(z) < 1e-3
            phi1 = 1+z*(1/2+z*(1/6+z*(1/24+z/120)));
            phi2 = 1/2+z*(1/6+z*(1/24+z*(1/120+z/720)));
        else
            phi1 = expm1(z)/z;
            phi2 = (expm1(z)-z)/z^2;
        end
        change = exp(1i*theta)*a(k)*dt(k);
        i1 = i1+dt(k)*(i0+change*phi2);
        i0 = i0+change*phi1;
        theta = theta+imag(z);
    end
end
