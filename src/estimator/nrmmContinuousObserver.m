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
            state.tau = initialScale(r,rx);
            state.p = state.tau*r.p;
            state.egoTau = initialScale(e,rz(1:2));
            state.translationScale = state.egoTau;
            state.zE = z(1:2);
            state.u = zeros(2,1);
            state.cPsi = 0;
            state.sPsi = state.egoTau;
            state.lastFix = [z(1);x(1)];
            % Admission centers for the two positions are the measured fixes.
            magnitude = abs(z(3));
            assert(abs(1-magnitude)<=rz(3),'nrmmEllipsoid:heading','Inconsistent heading prior.');
            theta = pi;
            if magnitude>0
                theta = 2*asin(min(1,sqrt((rz(3)^2-(1-magnitude)^2)/magnitude)/2));
            end
            state.arc = nrmmYawSet("initialize",angle(z(3)),theta);
            state = readHeading(state,0,0,[]);
            o = onlineNrmmTrackingRuntime("ellipsoidOutput",state);
            state.parameterBox = nrmmTargetParameters.observe(o,cfg,[]);
        end

        function state = step(state,frame)
            cfg = state.cfg;
            h = cfg.sampleTime;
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
            e = cfg.flow.ego;
            % The common rotation preserves norms. Use a whole-hold upper
            % bound so an integration stage never assumes its own coverage.
            rate = max(abs(a))+cfg.accelerationError+cfg.flow.lc;
            speed = abs(state.x(2))+old.rx(2);
            range = abs(state.x(1))+old.rx(1)+h*speed+rate*h^2/2;
            er = cfg.yawRateError;
            [schedule,prior] = nrmmTargetParameters.hold(state.parameterBox,old,cfg);
            state.schedule = schedule;
            b = [er*min(range,cfg.rangeMax); ...
                cfg.accelerationError+er*min(speed+h*rate,cfg.relativeSpeedMax);...
                schedule.bound+er*cfg.flow.lc];
            omega = supply(r,b);
            decay = exp(-r.alpha*h);
            budget = decay*state.tau-expm1(-r.alpha*h)*omega/r.alpha;
            % A possible acceleration jump changes the weighted error
            % norm by at most its W norm. Stack past residual energy with
            % the error and apply the triangle inequality at the jump.
            if cfg.allowStop && old.speedLower<=h*cfg.targetAccelerationMax
                budget = (sqrt(budget)+cfg.targetAccelerationMax*sqrt(r.w(3,3)))^2;
            end
            % x, GNSS filter, IMU filter, c, s, residual energy,
            % constant-kernel innovation moment and injection-free center.
            y = [state.x;state.zE;state.u;state.cPsi;state.sPsi;0;0;state.x];
            options = odeset('RelTol',1e-9,'AbsTol',1e-12);
            turn = sum(dt.*frame.yawRate);
            tire = tireDomain(frame,old,cfg,dt,a);
            for j = 1:count
                endpoint = complex(fixes([1 3],j),fixes([2 4],j));
                input = struct('generator',schedule.center,'rate',frame.yawRate(j),'a',a(j),'left',state.lastFix, ...
                    'right',endpoint,'dt',dt(j),'tire',tire,'cfg',cfg, ...
                    'translationScale',state.translationScale);
                [times,values] = ode45(@(t,y) flow(t,y,input),[0 dt(j)],y,options);
                assert(times(end)==dt(j) && all(isfinite(values(end,:))), ...
                    'nrmmFlow:integration','Incomplete continuous observer update.');
                y = values(end,:).';
                state.translationScale = 1+exp(-e.alpha*dt(j))*(state.translationScale-1);
                state.lastFix = endpoint;
            end
            state.time = frame.time;
            state.x = y(1:3);
            state.zE = y(4:5);
            state.u = y(6:7);
            state.cPsi = y(8);
            state.sPsi = real(y(9));
            state.egoTau = state.sPsi+2*abs(state.cPsi);
            state.tau = budget-real(y(10));
            state.p = state.tau*r.p;
            state.windowBudget = budget;
            state.freeCenter = y(12:14);
            state.normalizedInnovation = y(11)/sqrt(budget);
            assert(state.tau>0 && state.egoTau>0 && abs(state.normalizedInnovation)<=1, ...
                'nrmmFlow:inconsistent','Incompatible residual energy or integration error.');
            cue = tireCue(tire,state.zE,state.u,state.translationScale,input);
            state = readHeading(state,turn,h*er,cue);
            o = onlineNrmmTrackingRuntime("ellipsoidOutput",state);
            state.parameterBox = nrmmTargetParameters.observe(o,cfg,prior);
        end
    end
end

function tau = initialScale(design,radii)
    tau = max(eig(diag(radii)*design.w*diag(radii)))*numel(radii);
    tau = tau+1e-10*max(1,tau);
end

function value = supply(d,b)
    assert(all(b<=d.limits),'nrmmFlow:channel','Process channel exceeds its design limit.');
    on = d.limits>0;
    value = d.gamma+sum(d.beta(on).*(b(on)./d.limits(on)).^2);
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
    dx = [x(2);x(3)-input.a;input.generator*x(3)]-rotation*x+r.gain*nu;
    dz = e.f*z+e.gain*position;
    du = e.f*u-rotation*u+[0;input.a];
    er = cfg.yawRateError;
    omega = supply(e,er*abs(u)+[0;cfg.accelerationError]);
    dc = (-2*e.alpha+rotation)*y(8)+e.chi*conj(u(1))*residual;
    ds = -e.alpha*y(9)+omega+2*hypot(e.alpha,er)*abs(y(8)) ...
        -e.chi*(abs(residual)^2+abs(u(1))^2);
    scale = 1+exp(-e.alpha*t)*(input.translationScale-1);
    cue = tireCue(input.tire,z,u,scale,input);
    if ~isempty(cue)
        weight = e.alpha*max(0,1-cue.chord^2);
        dc = dc+weight*cue.center;
        ds = ds+weight*(cue.chord^2-2);
    end
    energy = -r.alpha*y(10)+r.chi*abs(nu)^2;
    moment = (-r.alpha/2-rotation)*y(11)+sqrt(r.chi/cfg.sampleTime)*nu;
    free = [y(13);y(14)-input.a;input.generator*y(14)]-rotation*y(12:14);
    dy = [dx;dz;du;dc;ds;energy;moment;free];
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

function state = readHeading(state,turn,error,cue)
    arc = nrmmYawSet("propagate",state.arc,turn,error);
    s = abs(state.cPsi);
    if s>0
        theta = 2*asin(min(1,sqrt(state.egoTau/s)/2));
        arc = nrmmYawSet("intersect",arc,nrmmYawSet("initialize",angle(state.cPsi),theta));
    end
    if ~isempty(cue)
        tire = nrmmYawSet("initialize",angle(cue.center),2*asin(cue.chord/2));
        arc = nrmmYawSet("intersect",arc,tire);
    end
    assert(arc.valid,'nrmmFlow:heading','Heading constraints have empty intersection.');
    state.headingSet = arc;
    state.arc = nrmmYawSet("initialize",arc.heading,arc.radius);
    q = exp(1i*arc.heading);
    chord = 2*sin(arc.radius/2);
    state.headingRadius = chord;
    state.z = [state.zE+q*state.u;q];
    p = state.cfg.flow.ego.p;
    lever = abs([state.u;state.zE(2)]);
    weights = diag(p([1 2 2],[1 2 2]));
    bounds = sqrt(state.translationScale*weights)+chord*lever;
    if s>0
        joint = sqrt(state.egoTau*(weights+lever.^2/s))+lever*abs(q-state.cPsi/s);
        bounds = min(bounds,joint);
    end
    state.translationRadii = bounds(1:2);
    state.velocityRadius = bounds(3);
end
