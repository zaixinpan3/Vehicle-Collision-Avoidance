function [region,replay,model,history] = verifyLmiTracking()
%verifyLmiTracking Reproduce the finite-horizon tracking example.
% Inputs use radians and force ratios. Gap is measured beyond both supports.
% The analytical bounds cover the stated example. The RK4 replay is a
% separate numerical check on finitely many physical trajectories.
    c = lmiTrackingConfig();
    verifyDomain(c);
    [model,history] = trackingBounds(c);
    region = admission(c,model);
    if nargout >= 2
        replay = nonlinearReplay(c,model,region);
    end
end

function verifyDomain(c)
    % The friction circle bounds both acceleration and yaw acceleration for
    % this symmetric vehicle with m = Iz numerically and 1 m axle distances.
    t = 2*c.h;
    v = c.initialSpeed;
    g = c.gravity;
    dv = c.velocityRadius + g*t;
    theta = c.angleBound;
    assert(c.gyroError*t+g*t^2/2 <= theta && c.gyroError+g*t <= c.rateBound);
    assert(dv <= c.transverseBound);
    lower = v*cos(theta)-dv;
    lateral = v*sin(theta)+dv;
    assert(lower > 5.4 && atan((lateral+c.rateBound)/lower)+max(c.commandMax(1,:)) < pi/2);
    assert(hypot(lateral,c.rateBound) <= c.lateralBound && c.lateralBound <= lower*c.cone);
    % Neutral Fiala force at the cone edge gives the lower secant.
    edge = sqrt(2)*c.cone;
    force = nonlinearBicycleModel.tireForces(atan(edge)*ones(2,1),0,c.plant);
    decay = (2*min(abs(force))/(edge*c.plant.vehicle.m)-v^2/2)/v;
    assert(decay >= c.decay);
    % Identical rectangles with a straight, longitudinally aligned target.
    % Integrate the yaw-rate decay after the maneuver to bound the ego turn.
    body = c.plant.vehicle;
    yawRad = theta+c.lateralBound/(sqrt(body.Iz/body.m)*c.decay);
    egoM = pcbfFootprintSupport(1,body.length/2,body.width/2,0,yawRad);
    targetM = pcbfFootprintSupport(-1,body.length/2,body.width/2,0,0);
    assert(egoM+targetM <= c.support);
    % Sensing domain of the sweep for gap <= 1 m and closing speed <= 0.35 m/s.
    assert(0.35+dv <= 2 && c.support+1+c.positionRadius+2*t <= 10);
end

function [m,history] = trackingBounds(c)
    h = c.h;
    g = c.gravity;
    % State order is bx, by, dbx, dby, angle, yaw rate.
    a = eye(6);
    a([1,2,5],[3,4,6]) = h*eye(3);
    b = zeros(6,3);
    b([1,2,5],:) = h^2/2*eye(3);
    b([3,4,6],:) = h*eye(3);
    m = repmat(struct('A',a),1,2);
    for i = 1:2
        center = c.ratioCenter(i);
        m(i).G = b*[0,g; g*center/2,0; g*center/2,0];
        delta = c.commandMax(1,i);
        ratio = abs(c.commandMax(2,i));
        spread = max(abs([c.commandMin(2,i),c.commandMax(2,i)]-center));
        dx = g*(c.angleBound+delta/2);
        dy = g*(c.angleBound+sqrt(1-ratio^2)+spread*delta/2+delta^3/12);
        m(i).residual = [dx;dy;dy];
        m(i).box = b*m(i).residual;
        elapsed = (i-1)*h;
        noise = [c.accelError*elapsed^2/2+g*c.gyroError*elapsed^3/6; ...
            c.accelError*elapsed+g*c.gyroError*elapsed^2/2; ...
            c.gyroError*elapsed;c.gyroError];
        m(i).noise = noise;
        m(i).readout = @(rows) [vecnorm(rows(:,1:2),2,2),vecnorm(rows(:,3:4),2,2), ...
            abs(rows(:,5:6))]*noise;
    end
    % Column maps for the initial yaw rate, two residual boxes and the
    % second IMU readout. The disk columns within a block stay together.
    empty = zeros(6,19);
    d.initial = empty;
    d.initial(6,1) = c.gyroError;
    d.blocks = [1,ones(1,12),2,2,1,1];
    d.A = {a,a};
    d.G = {m.G};
    d.disturbance = {empty,empty};
    d.disturbance{1}(:,2:7) = diag(m(1).box);
    d.disturbance{2}(:,8:13) = diag(m(2).box);
    d.readout = {empty,empty};
    d.readout{2}(:,14:19) = diag(m(2).noise([1,1,2,2,3,4]));
    d.stateRows = {zeros(8,6),zeros(8,6),[eye(6);zeros(2,6)]};
    d.inputRows = {zeros(8,2),[zeros(6,2);eye(2)]};
    d.weights = c.weights;
    [gains,history] = designDirectionalGains(d,2,c.movePenalty);

    % Independently pull back any requested row through both holds.
    prior = @(rows) c.gyroError*abs(rows(:,6));
    for i = 1:2
        m(i).K = gains{i};
        readoutMap = m(i).G*m(i).K;
        closed = a+readoutMap;
        m(i).F = closed;
        box = m(i).box;
        readout = m(i).readout;
        m(i).support = @(rows) prior(rows*closed)+readout(rows*readoutMap)+abs(rows)*box;
        prior = m(i).support;
    end
end

function result = admission(c,m)
    % The lowest feasible ratios minimize all longitudinal position and speed rows.
    position = [1,zeros(1,5)];
    speedRow = [0,0,1,0,0,0];
    firstPositionM = m(1).support(position);
    positionM = m(2).support(position);
    speedMps = m(2).support(speedRow);
    correction = m(1).support(m(2).K)+m(2).readout(m(2).K);
    uncertainty = [zeros(2,1),correction];
    nominal = [c.steering;c.commandMin(2,:)+uncertainty(2,:)];
    assert(all(nominal-uncertainty >= c.commandMin-1e-12 & ...
        nominal+uncertainty <= c.commandMax,'all'));
    steps = abs(diff([c.previous,nominal,zeros(2,1)],1,2));
    slew = steps+[uncertainty,zeros(2,1)]+[zeros(2,1),uncertainty];
    assert(all(slew <= c.commandStep+1e-12,'all'));
    z1 = m(1).G*nominal(:,1);
    z2 = m(2).A*z1+m(2).G*nominal(:,2);
    % Bound the entry energy speed by the constant longitudinal target speed.
    speed = c.initialSpeed+c.velocityRadius+z2(3)+speedMps;
    closingMaxMps = c.initialSpeed-norm([speed,c.transverseBound,c.rateBound]);
    % Each endpoint requires its offset plus elapsed time times closing speed.
    % The final active row already includes the terminal gap and the chord loss.
    gapOffsetsM = c.positionRadius+(0:2)*c.h*c.velocityRadius+[0,z1(1),z2(1)] ...
        +[0,firstPositionM,positionM]+c.margin+c.h^2*c.gravity/8;
    steeringRad = correction(1);
    forceRatio = correction(2);
    nominalRatio = nominal(2,2);
    result = table(firstPositionM,positionM,speedMps,steeringRad,forceRatio, ...
        nominalRatio,gapOffsetsM,closingMaxMps);
end

function replay = nonlinearReplay(c,m,certificate)
    % Four cardinal velocity and acceleration errors, both gyro signs.
    directions = [eye(2),-eye(2)];
    [v,a,r] = ndgrid(1:4,1:4,[-1,1]);
    values = zeros(numel(v),8);
    assert(c.closingSpeed <= certificate.closingMaxMps);
    assert(c.gap >= max(certificate.gapOffsetsM+(0:2)*c.h*c.closingSpeed));
    for j = 1:numel(v)
        velocity = [c.initialSpeed;0]+c.velocityRadius*directions(:,v(j));
        noise = [c.accelError*directions(:,a(j));c.gyroError*r(j)];
        values(j,:) = simulate(c,m,velocity,noise,certificate.nominalRatio);
    end
    replay = array2table(values,'VariableNames',{'minGapM','peakSteerStepRad', ...
        'peakRatioStep','frontUtilization','peakAxisErrorM', ...
        'finalEnergySpeedMps','peakSteerCorrectionRad','peakRatioCorrection'});
end

function row = simulate(c,m,velocity,noise,secondRatio)
    % The measured initial yaw rate is zero. Integrate the physical state
    % and five IMU increments together, with constant sensor offsets.
    state = [zeros(3,1);velocity;-noise(3);zeros(5,1)];
    z = zeros(6,1);
    plan = [c.steering;c.commandMin(2,1),secondRatio];
    commands = zeros(2,2);
    dt = c.h/c.substeps;
    minGap = Inf;
    utilization = 0;
    axisError = 0;
    tire = nonlinearBicycleModel.tireParameters(c.plant);
    for i = 1:2
        readout = [state(7:11);state(6)+noise(3)];
        command = plan(:,i)+m(i).K*(readout-z);
        commands(:,i) = command;
        assert(all(command >= c.commandMin(:,i)-1e-12 & command <= c.commandMax(:,i)+1e-12));
        field = @(x) augmentedField(x,command,noise,c.plant);
        for j = 0:c.substeps
            t = (i-1)*c.h+j*dt;
            gap = c.gap-c.positionRadius+(c.initialSpeed-c.closingSpeed)*t-state(1);
            minGap = min(minGap,gap);
            slip = atan(([state(5)+state(6);state(5)-state(6)])/state(4))-[command(1);0];
            force = nonlinearBicycleModel.tireForces(slip,command(2),c.plant);
            limit = tire.longitudinalForceScale*sqrt(1-command(2)^2);
            utilization = max(utilization,abs(force(1))/limit(1));
            assert(all(abs(force) <= limit+1e-8));
            body = nonlinearBicycleModel.fialaDerivative(state(1:6),command,c.plant);
            inertial = rotatePair(state(3),body(4:5)+state(6)*[-state(5);state(4)]);
            observed = [inertial;body(6)];
            approx = (m(i).G([3,4,6],:)*command)/c.h;
            assert(all(abs(observed-approx) <= m(i).residual+1e-10));
            if j == c.substeps
                break
            end
            k1 = field(state);
            k2 = field(state+dt*k1/2);
            k3 = field(state+dt*k2/2);
            k4 = field(state+dt*k3);
            state = state+dt*(k1+2*k2+2*k3+k4)/6;
        end
        z = m(i).A*z+m(i).G*plan(:,i);
        actual = [state(1:2)-t*velocity;rotatePair(state(3),state(4:5))-velocity;state([3,6])];
        e = actual-z;
        assert(all(abs(e) <= m(i).support(eye(6))+1e-10));
        axisError = max(axisError,abs(e(1)));
    end
    steps = max(abs(diff([c.previous,commands,zeros(2,1)],1,2)),[],2);
    row = [minGap,steps',utilization,axisError,norm(state(4:6)), ...
        abs(commands(:,2)-plan(:,2))'];
end

function dx = augmentedField(x,u,noise,plant)
    trueField = nonlinearBicycleModel.fialaDerivative(x(1:6),u,plant);
    accel = trueField(4:5)+x(6)*[-x(5);x(4)];
    dx = [trueField;x(9:10);rotatePair(x(11),accel+noise(1:2));x(6)+noise(3)];
end

function out = rotatePair(angle,in)
    out = [cos(angle),-sin(angle);sin(angle),cos(angle)]*in;
end
