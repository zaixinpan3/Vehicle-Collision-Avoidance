classdef nrmmContinuousObserver
% Numerical realization of continuous injection on reconstructed sensor signals.
% The ODE tolerances do not certify floating-point or integration error.
    methods (Static)
        function state = initialize(time,x,rx,z,rz,cfg)
            assert(isequaln(rmfield(cfg,{'flow','designInputs'}),cfg.designInputs), ...
                'nrmmFlow:design','Regenerate the design after changing the sensor or model bounds.');
            r = cfg.flow.radar;
            e = cfg.flow.ego;
            assert(abs(x(1))<=cfg.rangeMax+cfg.radarError && ...
                abs(x(2))<=cfg.relativeSpeedMax+rx(2), ...
                'nrmmFlow:domain','Admission conflicts with the observer domain.');
            state.cfg = cfg;
            state.time = time;
            state.x = x;
            state.admissionTime = time;
            state.initialRadar = initialScale(r,rx);
            state.p = state.initialRadar*r.p;
            state.translationBound = initialScale(e,rz(1:2));
            state.egoBound = max(e.noiseConstant,state.translationBound);
            state.zE = z(1:2);
            state.u = zeros(2,1);
            state.cPsi = 0;
            state.lastFix = [z(1);x(1)];
            % Admission centers for the two positions are the measured fixes.
            magnitude = abs(z(3));
            assert(abs(1-magnitude)<=rz(3),'nrmmEllipsoid:heading','Inconsistent heading prior.');
            theta = pi;
            if magnitude>0
                theta = 2*asin(min(1,sqrt((rz(3)^2-(1-magnitude)^2)/magnitude)/2));
            end
            cue = struct('center',exp(1i*angle(z(3))),'chord',2*sin(theta/2));
            state = readHeading(state,cue);
            o = onlineNrmmTrackingRuntime("ellipsoidOutput",state);
            state.initialSpeedLower = max(o.speedLower, ...
                abs(o.w)-rx(2)-rz(2)-abs(z(2))*state.headingRadius);
        end

        function state = step(state,frame,freeCenter)
            cfg = state.cfg;
            dt = frame.durations;
            count = numel(dt);
            if isfield(frame,'fixes')
                fixes = frame.fixes;
            else
                assert(count==1,'nrmmFlow:fixes','Supply GNSS and radar for every IMU interval.');
                fixes = [frame.position;frame.relativePosition];
            end
            validateattributes(fixes,{'double'},{'size',[4 count],'real','finite'});
            assert(isequal(fixes(:,end),[frame.position;frame.relativePosition]), ...
                'nrmmFlow:fixes','Endpoint and last synchronized fix disagree.');
            assert(all(vecnorm(fixes(3:4,:))<=cfg.rangeMax+cfg.radarError), ...
                'nrmmFlow:domain','Radar fix conflicts with the design range.');
            a = complex(frame.acceleration(1,:),frame.acceleration(2,:));
            assert(all(abs(a)<=cfg.imuAccelerationMax),'nrmmFlow:imu','IMU exceeds its declared domain.');
            old = onlineNrmmTrackingRuntime("ellipsoidOutput",state);
            r = cfg.flow.radar;
            y = [state.x;state.zE;state.u;state.cPsi];
            options = odeset('RelTol',1e-9,'AbsTol',1e-12);
            tire = tireDomain(frame,old,cfg,dt,a);
            for j = 1:count
                endpoint = complex(fixes([1 3],j),fixes([2 4],j));
                input = struct('rate',frame.yawRate(j),'a',a(j),'left',state.lastFix, ...
                    'right',endpoint,'dt',dt(j),'cfg',cfg);
                [times,values] = ode45(@(t,y) flow(t,y,input),[0 dt(j)],y,options);
                assert(times(end)==dt(j) && all(isfinite(values(end,:))), ...
                    'nrmmFlow:integration','Incomplete continuous observer update.');
                y = values(end,:).';
                state.lastFix = endpoint;
            end
            state.time = frame.time;
            state.x = y(1:3);
            state.zE = y(4:5);
            state.u = y(6:7);
            state.cPsi = y(8);
            elapsed = state.time-state.admissionTime;
            factor = 1+(state.initialRadar-1)*exp(-r.alpha*elapsed);
            % The executable absorbing-stop extension permits at most
            % one acceleration jump since admission. Its contribution
            % to the stacked error and window norm is at most ||jump||_W.
            if cfg.allowStop && state.initialSpeedLower<=elapsed*cfg.targetAccelerationMax
                factor = (sqrt(factor)+cfg.targetAccelerationMax*sqrt(r.w(3,3)))^2;
            end
            state.p = factor*r.p;
            state.freeCenter = freeCenter;
            state.supportFactor = factor;
            correction = r.reference*(state.x-state.freeCenter);
            state.normalizedInnovation = correction/(r.s0*sqrt(factor));
            assert(abs(state.normalizedInnovation)<=1, ...
                'nrmmFlow:inconsistent','Incompatible matched correction or integration error.');
            cue = tireCue(tire,state.zE,state.u,state.translationBound,input);
            state = readHeading(state,cue);
        end
    end
end

function bound = initialScale(design,radii)
    bound = max(1,max(eig(diag(radii)*design.w*diag(radii)))*numel(radii));
end

function dy = flow(t,y,input)
    cfg = input.cfg;
    e = cfg.flow.ego;
    r = cfg.flow.radar;
    rotation = 1i*input.rate;
    f = t/input.dt;
    position = (1-f)*input.left(1)+f*input.right(1);
    radar = (1-f)*exp(-rotation*t)*input.left(2) ...
        +f*exp(rotation*(input.dt-t))*input.right(2);
    x = y(1:3);
    z = y(4:5);
    u = y(6:7);
    nu = radar-x(1);
    residual = position-z(1);
    dx = [x(2);x(3)-input.a;0]-rotation*x+r.gain*nu;
    dz = e.f*z+e.gain*position;
    du = e.f*u-rotation*u+[0;input.a];
    dc = (-2*e.alpha+rotation)*y(8)+e.chi*conj(u(1))*residual;
    dy = [dx;dz;du;dc];
end

function tire = tireDomain(frame,old,cfg,dt,a)
    % Only use the force balance on a whole hold in the dynamic regime.
    tire = [];
    if ~isfield(frame,'tire'),return;end
    model = frame.tire;
    rotation = min(2,sum(dt.*(abs(frame.yawRate)+cfg.yawRateError)));
    drift = old.rv+rotation*abs(old.v)+sum(dt.*(abs(a)+cfg.accelerationError));
    forward = real(old.v)-drift;
    lateral = abs(imag(old.v))+drift+model.lf*(max(abs(frame.yawRate))+cfg.yawRateError);
    % The accepted slab also gives a forward sideslip cone throughout
    % execution. It can establish the force regime before yaw is known.
    inertialLower = abs(old.egoVelocity)-old.rz(2)-sum(dt.*(abs(a)+cfg.accelerationError));
    forward = max(forward,inertialLower*cos(model.sideslip));
    if forward>model.minimum && abs(model.steer)<pi/2 && ...
            forward>lateral*abs(tan(model.steer)) && model.capacity>0 && model.stiffness>0
        tire = model;
    end
end

function cue = tireCue(model,z,u,scale,input)
    cue = [];
    if isempty(model),return;end
    cfg = input.cfg;
    force = model.mass*(abs(imag(input.a))+cfg.accelerationError) ...
        +model.front*abs(sin(model.steer));
    if force>=model.capacity,return;end
    slip = 3*model.capacity/model.stiffness*(1-(1-force/model.capacity)^(1/3));
    if slip>=tan(pi/2-1e-6),return;end
    rb = sqrt(scale*cfg.flow.ego.p(2,2));
    speed = abs(z(2))+abs(u(2))+rb;
    rate = abs(input.rate)+cfg.yawRateError;
    vy = max(model.lf*rate+speed*abs(tan(model.steer)),model.lr*rate+speed*slip);
    hy = vy+abs(imag(u(2)))+rb;
    hx = abs(real(u(2)))+rb;
    if abs(z(2))<=hypot(hx,hy),return;end
    cue.center = z(2)/abs(z(2));
    cue.chord = 2*sin(asin(hy/abs(z(2)))/2);
end

function state = readHeading(state,cue)
    % A tire direction is an independent instantaneous fallback. It
    % never drives the regression or changes the fixed joint bound.
    s = abs(state.cPsi);
    q = 1;
    chord = 2;
    if s>0
        q = state.cPsi/s;
        chord = min(2,sqrt(state.egoBound/s));
    end
    if ~isempty(cue) && cue.chord<chord
        q = cue.center;
        chord = cue.chord;
    end
    state.headingRadius = chord;
    state.z = [state.zE+q*state.u;q];
    p = state.cfg.flow.ego.p;
    lever = abs([state.u;state.zE(2)]);
    weights = diag(p([1 2 2],[1 2 2]));
    bounds = sqrt(state.translationBound*weights)+chord*lever;
    if s>0
        joint = sqrt(state.egoBound*(weights+lever.^2/s))+lever*abs(q-state.cPsi/s);
        bounds = min(bounds,joint);
    end
    state.translationRadii = bounds(1:2);
    state.velocityRadius = bounds(3);
end
