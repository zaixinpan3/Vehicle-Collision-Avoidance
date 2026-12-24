function [region,replay,model] = verifyRiccatiTracking()
%verifyRiccatiTracking Reproduce the finite-horizon tracking example.
% Inputs use radians and force ratios. Gap is measured beyond both supports.
% The analytical bounds cover the stated example. The RK4 replay is a
% separate numerical check on finitely many physical trajectories.
    c = riccatiTrackingConfig();
    verifyDomain(c);
    model = trackingBounds(c);
    region = [admission(c,model,false); admission(c,model,true)];
    if nargout >= 2
        replay = nonlinearReplay(c,model,region(2,:));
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
    assert(hypot(c.plant.vehicle.length,c.plant.vehicle.width) <= c.support);
    % Sensing domain of the sweep for gap <= 1 m and closing speed <= 0.3 m/s.
    assert(0.3+dv <= 2 && c.support+1+c.positionRadius+2*t <= 10);
end

function m = trackingBounds(c)
    h = c.h;
    g = c.gravity;
    % State order is bx, by, dbx, dby, angle, yaw rate.
    a = eye(6);
    a([1,2,5],[3,4,6]) = h*eye(3);
    b = zeros(6,3);
    b([1,2,5],:) = h^2/2*eye(3);
    b([3,4,6],:) = h*eye(3);
    p = c.Q;
    for i = 2:-1:1
        center = c.ratioCenter(i);
        input = b*[0,g; g*center/2,0; g*center/2,0];
        [gain,metric] = predictiveSafetyGeometry.incrementalFeedback(a,input,p,c.Q,c.R);
        m(i).A = a;
        m(i).G = input;
        m(i).K = gain;
        m(i).F = a+input*gain;
        m(i).H = c.R+input'*p*input;
        m(i).P = metric;
        m(i).next = p;
        % The state-only operator norm omits the simultaneous control effort.
        m(i).rho = sqrt(max(eig(metric-c.Q,metric)));
        delta = c.commandMax(1,i);
        ratio = abs(c.commandMax(2,i));
        spread = max(abs([c.commandMin(2,i),c.commandMax(2,i)]-center));
        dx = g*(c.angleBound+delta/2);
        dy = g*(c.angleBound+sqrt(1-ratio^2)+spread*delta/2+delta^3/12);
        m(i).residual = [dx;dy;dy];
        m(i).box = b*m(i).residual;
        vertices = (2*(dec2bin(0:63,6)-'0')-1).*m(i).box';
        m(i).omega = max(vecnorm(vertices*chol(p)',2,2));
        p = metric;
    end

    % No correction on the first hold. The only initial error is yaw rate.
    m(1).radius = c.gyroError*norm(chol(m(1).next)*a(:,6))+m(1).omega;
    m(1).direct = @(rows) c.gyroError*abs(rows*a(:,6))+abs(rows)*m(1).box;
    radii = [c.accelError*h^2/2+g*c.gyroError*h^3/6, ...
        c.accelError*h+g*c.gyroError*h^2/2, c.gyroError*h, c.gyroError];
    readout = @(rows) [vecnorm(rows(:,1:2),2,2), vecnorm(rows(:,3:4),2,2), ...
        abs(rows(:,5:6))]*radii';
    matrix = chol(m(2).H)*m(2).K;
    beta = [norm(matrix(:,1:2)),norm(matrix(:,3:4)), ...
        norm(matrix(:,5)),norm(matrix(:,6))]*radii';
    m(2).radius = hypot(m(2).rho*m(1).radius,beta)+m(2).omega;
    m(2).direct = @(rows) m(1).radius*vecnorm(rows*m(2).F/chol(m(2).P),2,2) ...
        +readout(rows*m(2).G*m(2).K)+abs(rows)*m(2).box;
    m(2).readout = readout;
end

function result = admission(c,m,directional)
    % At the fixed steering choice the most negative admissible ratios
    % minimize every longitudinal row. Check all box and slew constraints.
    radii = zeros(6,2);
    selectors = {[eye(6);m(2).K],eye(6)};
    for i = 1:2
        rows = selectors{i};
        limits = m(i).radius*vecnorm(rows/chol(m(i).next),2,2);
        if directional
            limits = m(i).direct(rows);
        end
        radii(:,i) = limits(1:6);
        if i == 1
            correction = limits(7:8)+m(2).readout(m(2).K);
        end
    end
    uncertainty = [zeros(2,1),correction];
    nominal = [c.steering;c.commandMin(2,:)+uncertainty(2,:)];
    assert(all(nominal-uncertainty >= c.commandMin-1e-12 & ...
        nominal+uncertainty <= c.commandMax,'all'));
    steps = abs(diff([c.previous,nominal,zeros(2,1)],1,2));
    slew = steps+[uncertainty,zeros(2,1)]+[zeros(2,1),uncertainty];
    assert(all(slew <= c.commandStep+1e-12,'all'));
    z1 = m(1).G*nominal(:,1);
    z2 = m(2).A*z1+m(2).G*nominal(:,2);
    speed = c.initialSpeed+c.velocityRadius+z2(3)+radii(3,2);
    closingMaxMps = c.initialSpeed-norm([speed,c.transverseBound,c.rateBound]);
    % Minimum gap for the zero set is intercept + 2*h*closing speed.
    interceptM = c.positionRadius+2*c.h*c.velocityRadius+z2(1)+radii(1,2) ...
        +c.margin+c.lateralBound/c.decay;
    active = c.positionRadius+(0:2)*c.h*c.velocityRadius+[0,z1(1),z2(1)] ...
        +[0,radii(1,:)]+c.margin+c.h^2*c.gravity/8;
    assert(all(active <= interceptM));  % Terminal clearance dominates for d >= 0.
    firstPositionM = radii(1,1);
    positionM = radii(1,2);
    speedMps = radii(3,2);
    steeringRad = correction(1);
    forceRatio = correction(2);
    nominalRatio = nominal(2,2);
    result = table(directional,firstPositionM,positionM,speedMps,steeringRad,forceRatio, ...
        nominalRatio,interceptM,closingMaxMps);
end

function replay = nonlinearReplay(c,m,certificate)
    % Four cardinal velocity and acceleration errors, both gyro signs.
    directions = [eye(2),-eye(2)];
    [v,a,r] = ndgrid(1:4,1:4,[-1,1]);
    values = zeros(numel(v),9);
    assert(c.closingSpeed <= certificate.closingMaxMps);
    assert(c.gap >= certificate.interceptM+2*c.h*c.closingSpeed);
    for j = 1:numel(v)
        velocity = [c.initialSpeed;0]+c.velocityRadius*directions(:,v(j));
        noise = [c.accelError*directions(:,a(j));c.gyroError*r(j)];
        values(j,:) = simulate(c,m,velocity,noise,certificate.nominalRatio);
    end
    replay = array2table(values,'VariableNames',{'minGapM','peakSteerStepRad', ...
        'peakRatioStep','frontUtilization','peakAxisErrorM','peakEnergyFraction', ...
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
    energy = 0;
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
        assert(all(abs(e) <= m(i).direct(eye(6))+1e-10));
        axisError = max(axisError,abs(e(1)));
        energy = max(energy,norm(chol(m(i).next)*e)/m(i).radius);
    end
    steps = max(abs(diff([c.previous,commands,zeros(2,1)],1,2)),[],2);
    row = [minGap,steps',utilization,axisError,energy,norm(state(4:6)), ...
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
