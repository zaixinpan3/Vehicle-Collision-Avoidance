function [summary,holds,design] = verifyRetainedPcbf(readoutScale)
%verifyRetainedPcbf Paired numerical experiment for the manuscript controller.
% All truth variables remain in this simulator. The optimizer receives
% sensor-derived quantities only. Run from the repository root.
% Pass 2 to double the readout error allowances with unchanged sensor data.
% The two radius columns are relative ellipsoid supports in metres at
% admission. Jerk and readout allowances are added separately in projection.
    if nargin<1,readoutScale = 1;end
    validateattributes(readoutScale,{'double'},{'scalar','finite','real','>=',1});
    oldPath = path;
    cleanup = onCleanup(@() path(oldPath)); %#ok<NASGU>
    root = fileparts(fileparts(mfilename('fullpath')));
    addpath(fullfile(root,'src','config'),fullfile(root,'src','controller'), ...
        fullfile(root,'src','estimator'));
    c = retainedPcbfConfig();
    c.readout = readoutScale*c.readout;
    design = predictiveSafetyGeometry.fixedTube(c);
    design.observer = c.observer;
    % Name, target origin (m), velocity (m/s), hold and terminal normals.
    side = exp(1i*(pi/2-.004));
    cross = [1i*ones(5,1);-ones(c.steps-5,1)];
    cases = {
        "lead30",30,10,1,1
        "rearNear",-4.88,-5,-1,-1
        "rearMiddle",-4.98,-5,-1,-1
        "rearClear",-6,-5,-1,-1
        "parallelNear",10+2.2i,10,side,side
        "parallelFar",10+8i,10,side,side
        "parallelRight",10-8i,10,conj(side),conj(side)
        "crossNear",-2+3.5i,-.1+.5i,cross,-1
        "crossMiddle",-2+3.7i,-.1+.5i,cross,-1
        "crossClear",-2+4i,-.1+.5i,cross,-1};
    summary = table;
    holds = table;
    for disturbed = [false true]
        for i=1:size(cases,1)
            for useEgo = [false true]
                c.useEgo = useEgo;
                [row,log] = simulate(c,design,disturbed,cases{i,:});
                summary = [summary;row]; %#ok<AGROW>
                holds = [holds;log]; %#ok<AGROW>
            end
        end
    end
    if nargout==0
        disp(summary)
        disp(design.radius.')
        disp(design.correction.')
        disp([min(holds.sampleGap) max(holds.tubeRatio) max(holds.shiftResidual) max(holds.qpResidual)])
    end
end

function [summary,log] = simulate(c,tube,disturbed,name,position,velocity,normal,terminal)
    cfg = c.cfg;
    h = c.h;
    stepCount = 32;
    dt = h/stepCount;
    shape = [cfg.vehicle.length/2;cfg.vehicle.width/2;cfg.vehicle.rectangleOffset(:)];
    obstacle = [cfg.target.defaultLength/2;cfg.target.defaultWidth/2;0;0];
    % A straight approach, optionally accelerated until the last
    % alignment window. No initial heading enters the ego observer.
    accel = .2*disturbed;
    bias = disturbed*c.noise/2;
    origin = @(t) c.speed*t+accel*min(0,t+c.alignmentSeconds).^2/2;
    fix = @(t) origin(t)+1i*bias(1)*sin(5*t);
    radar = @(t) position+velocity*t-origin(t)+bias(4);
    t = -c.historySeconds;
    assert(abs(velocity-c.speed)+accel*c.historySeconds<=c.relativeSpeed && ...
        abs(position)+abs(velocity-c.speed)*c.historySeconds+accel*c.historySeconds^2/2<=c.range && ...
        c.speed>=c.alignmentSpeedFloor && accel<=c.egoAcceleration && h<=c.alignmentSeconds)
    initial = (fix(t)-fix(t-c.alignmentSeconds))/c.alignmentSeconds;
    observer = retainedMotionObserver.initialize(fix(t),radar(t),initial, ...
        2*c.noise(1)/c.alignmentSeconds+accel*c.alignmentSeconds/2,c);
    count = round(c.historySeconds/.01);
    delta = c.historySeconds/count;
    for j=1:count
        t = (j-1-count)*delta;
        a = accel*(t+delta/2 < -c.alignmentSeconds);
        rate = @(time,s) retainedMotionObserver.derivative(s,fix(time),radar(time), ...
            a+1i*bias(2),bias(3),c);
        observer = advance(rate,t,observer,delta);
    end
    angle0 = angle(fix(0)-fix(-c.alignmentSeconds));
    v0 = (fix(0)-fix(-h))/h;
    readout = [0;0;angle0;real(v0);imag(v0);bias(3)];
    x = [0;0;0;c.speed;0;0];
    prior = [];
    previous = tube.input;
    directions = [normal(:).*ones(c.steps,1);terminal];
    initialClearance = NaN;
    log = table;
    for k=1:c.steps
        time = (k-1)*h;
        [p,rho,~,r] = measure(x,previous,position+velocity*time,cfg);
        truth = [x(1:3);real(exp(1i*x(3))*complex(x(4),x(5))); ...
            imag(exp(1i*x(3))*complex(x(4),x(5)));r];
        assert(all(abs(readout-truth)<=c.readout+1e-10))
        relative = [rho;exp(-1i*x(3))*velocity-complex(x(4),x(5));0]-observer(1:3);
        radarEnergy = real(relative'*c.observer.relative.w*relative);
        assert(radarEnergy<=observer(4)+1e-12)
        if c.useEgo
            q = exp(1i*x(3));
            e = [p;q*complex(x(4),x(5))]-observer(5:6)-q*observer(7:8);
            assert(real(e'*c.observer.ego.w*e)+c.observer.sigma*abs(q-observer(9))^2 ...
                <=observer(10)+1e-11)
        end
        forecast = retainedMotionObserver.project(observer,readout,directions(k),0,c);
        if k==1
            direct = forecast.direct;
            t = c.steps*h;
            rows = [1 0 0;1 t t^2/2];
            radii = sqrt(observer(4)*diag(rows*c.observer.relative.p*rows.'));
            egoOnly = NaN;
            if c.useEgo,egoOnly = forecast.ego;end
        end
        proposal = tube.input+[.001*(-1)^k;-.006];
        request = struct('design',c,'normals',directions,'index',k,'held',previous, ...
            'observer',observer,'readout',readout,'proposal',proposal,'previousState',prior);
        out = solvePredictiveControl("retained",request);
        if ~out.admitted
            assert(k==1,'A strictly feasible shift was lost.')
            break
        end
        u = out.command;
        plan = out.plan;
        if k==1
            initialClearance = plan.clearance;
        else
            assert(out.info.shiftClearance>=log.tailClearance(end)-c.resolution)
        end
        applied = plan.controls(:,1)+tube.gain*(readout-plan.nominal(:,1));
        assert(norm(u-applied,inf)<=c.resolution)
        assert(all(abs(u-previous)<=h*c.slew+c.resolution))
        assert(all(abs(u-tube.input)<=c.inputWidth+c.resolution))
        assert(plan.clearance>0 && plan.tailClearance>=plan.clearance && plan.terminalGap>=plan.tailClearance)
        assert(all(tube.faces*(truth-plan.nominal(:,1))<=tube.room+c.resolution))
        % Integrate plant, continuous observers, gyro and a single IMU
        % moment on the same RK4 stages. Only the latter two form the readout.
        s = [x;observer;readout(3);0];
        flow = @(a,z) coupled(a,z,u,position+velocity*(time+a),time+a,bias,c);
        gap = zeros(1,stepCount+1);
        for j=0:stepCount
            elapsed = dt*j;
            if j>0,s = advance(flow,elapsed-dt,s,dt);end
            x = real(s(1:6));
            target = position+velocity*(time+elapsed);
            [~,rho,acc,~] = measure(x,u,target,cfg);
            assert(abs(acc)<=c.egoAcceleration && abs(rho)<=c.range && ...
                abs(exp(-1i*x(3))*velocity-complex(x(4),x(5)))<=c.relativeSpeed)
            gap(j+1) = predictiveSafetyGeometry.rectangleNumeric(x(1:3),shape, ...
                [real(target);imag(target);angle(velocity)],obstacle);
        end
        observer = s(7:end-2);
        measured = complex(x(1),x(2))+1i*bias(1)*sin(5*(time+h));
        vel = (measured-complex(readout(1),readout(2))+s(end))/h;
        readout = [real(measured);imag(measured);real(s(end-1));real(vel);imag(vel);x(6)+bias(3)];
        error = [x(1:3);real(exp(1i*x(3))*complex(x(4),x(5))); ...
            imag(exp(1i*x(3))*complex(x(4),x(5)));x(6)]-plan.nominal(:,2);
        tubeRatio = max(tube.faces*error./tube.room);
        tau = (0:stepCount)/stepCount;
        certificate = interp1(plan.lambda,plan.certificate,tau);
        assert(tubeRatio<=1+1e-7 && all(gap>0) && all(gap>=certificate-c.resolution) && ...
            min(certificate)>=plan.clearance-c.resolution)
        log = [log;table(name,disturbed,c.useEgo,k,plan.clearance,plan.tailClearance,out.info.shiftClearance, ...
            out.info.shiftResidual,out.info.residual,tubeRatio,min(gap),min(certificate), ...
            forecast.position-forecast.direct,norm(u-proposal),numel(plan.lambda),out.info.status,out.info.qpFlag, ...
            'VariableNames',{'trial','disturbed','ego','node','clearance','tailClearance','shiftClearance', ...
            'shiftResidual','qpResidual','tubeRatio','sampleGap','certificate', ...
            'egoGain','correction','knots','status','qpFlag'})]; %#ok<AGROW>
        prior = out.state;
        previous = u;
    end
    if ~isempty(log)
        coast = solvePredictiveControl("retained",struct('previousState',prior, ...
            'index',c.steps+1,'held',previous));
        assert(all(abs(previous)<=h*c.slew+c.resolution) && coast.info.clearance>0 && ...
            coast.info.status=="neutral" && all(coast.command==0))
    end
    summary = table(name,disturbed,c.useEgo,direct,egoOnly,initialClearance,height(log),radii(1),radii(2), ...
        'VariableNames',{'trial','disturbed','ego','direct','egoOnly','clearance','holds', ...
            'currentRadius','handoffRadius'});
end

function ds = coupled(t,s,u,target,time,bias,c)
    x = real(s(1:6));
    [p,rho,a,r] = measure(x,u,target,c.cfg);
    p = p+1i*bias(1)*sin(5*time);
    rho = rho+bias(4);
    a = a+1i*bias(2);
    r = r+bias(3);
    ds = [nonlinearBicycleModel.fialaDerivative(x,u,c.cfg); ...
        retainedMotionObserver.derivative(s(7:end-2),p,rho,a,r,c);r;t*exp(1i*s(end-1))*a];
end

function [p,rho,a,r] = measure(x,u,target,cfg)
    p = complex(x(1),x(2));
    rho = exp(-1i*x(3))*(target-p);
    r = x(6);
    dx = nonlinearBicycleModel.fialaDerivative(x,u,cfg);
    a = complex(dx(4),dx(5))+1i*r*complex(x(4),x(5));
end

function next = advance(flow,t,s,dt)
    k1 = flow(t,s);
    k2 = flow(t+dt/2,s+dt*k1/2);
    k3 = flow(t+dt/2,s+dt*k2/2);
    k4 = flow(t+dt,s+dt*k3);
    next = s+dt*(k1+2*k2+2*k3+k4)/6;
end
