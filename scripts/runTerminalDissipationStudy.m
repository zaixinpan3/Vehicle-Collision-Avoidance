function results = runTerminalDissipationStudy(speeds, lateralBounds, stiffnessScales)
%runTerminalDissipationStudy Screen neutral rolling handoffs for two vehicles.
% V+ and Y have units m/s. Stiffness scales multiply both nominal axles.
% All other parameters of the Pacifica case come from the controller defaults
% except mass, yaw inertia, axle distances, footprint size and axle stiffness.
% The parallel-lane test uses a parked 4.8-by-1.9 m target at lateral
% offset 3.6 m and the same longitudinal coordinate and heading. The ego
% speed is 0.95 V+, lateral energy radius Y, and previous command neutral.
% The reported radius is the available isotropic target position margin.
% The energy-metric columns are a comparison. weightedParallelHandoff
% queries the controller at v_y=Y, r=0, where both norms agree. It uses
% the scanned speed limit. Rows outside the configured domain are diagnostic.
    arguments
        speeds (1,:) double {mustBeReal,mustBeFinite,mustBePositive} = [4 8 12 15 18 20 22]
        lateralBounds (1,:) double {mustBeReal,mustBeFinite,mustBePositive} = [.1 .5 1 2]
        stiffnessScales (1,:) double {mustBeReal,mustBeFinite,mustBePositive} = [.8 1 1.2]
    end
    root = fileparts(fileparts(mfilename('fullpath')));
    addpath(fullfile(root,'src','config'),fullfile(root,'src','controller'));
    base = collisionAvoidanceControllerConfig();
    pacifica = mncavVehicleConfig();
    configs = {base,base};
    cfg = base;
    cfg.vehicle.m = pacifica.mass;
    cfg.vehicle.Iz = pacifica.yawInertia;
    cfg.vehicle.lf = pacifica.frontAxleDistance;
    cfg.vehicle.lr = pacifica.rearAxleDistance;
    cfg.vehicle.wheelbase = pacifica.wheelbase;
    cfg.vehicle.length = pacifica.length;
    cfg.vehicle.width = pacifica.width;
    cfg.tire.corneringStiffness = [pacifica.frontCorneringStiffness; pacifica.rearCorneringStiffness];
    configs{2} = cfg;
    names = ["controller","Pacifica"];
    rows = cell(2*numel(speeds)*numel(lateralBounds)*numel(stiffnessScales),1);
    index = 0;
    for model = 1:2
        for scale = stiffnessScales
            cfg = configs{model};
            cfg.tire.corneringStiffness = scale*cfg.tire.corneringStiffness;
            for speed = speeds
                for bound = lateralBounds
                    timer = tic;
                    row = evaluate(cfg,speed,bound);
                    row.vehicle = names(model);
                    row.stiffnessScale = scale;
                    row.seconds = toc(timer);
                    index = index+1;
                    rows{index} = row;
                end
            end
        end
    end
    results = struct2table(vertcat(rows{:}));
end

function row = evaluate(cfg,v,y)
    car = cfg.vehicle;
    d = sqrt(car.Iz/car.m);
    arms = [car.lf;-car.lr];
    p = y*hypot(1,arms/d);
    force = nonlinearBicycleModel.tireForces(atan(p/v),0,cfg);
    axleRows = [ones(2,1),arms];
    stiffness = axleRows.'*diag(cfg.tire.corneringStiffness)*axleRows;
    ceiling = sqrt(2/car.m*(sqrt(stiffness(1,1)*stiffness(2,2))-stiffness(1,2)));
    damping = axleRows.'*diag(-force./p)*axleRows;
    metric = diag([car.m,car.Iz]);
    atRest = min(eig(damping,metric));
    atSpeed = min(eig(damping+car.m*v/2*[0 1;1 0],metric));
    rate = min([atRest,atSpeed,1/cfg.model.kinematicLagSeconds]);

    % tanh(v/s)/v <= 1/s, and tanh(v/s) <= 1 for v >= 0.
    road = cfg.roadLoad;
    drag = road.airDensity*road.dragCoefficient*road.frontalArea/(2*car.m);
    ell = car.gravity*(road.rollingCoefficient/road.rollingTransitionSpeed ...
        + road.rollingSpeedCoefficient + road.rollingQuarticCoefficient*v^3) + drag*v;
    feasible = rate>0 && 2*rate>ell;
    cone = feasible && rate>=ell;
    reason = "passes";
    if rate<=0
        reason = "noPositiveDissipation";
    elseif ~feasible
        reason = "insufficientLongitudinalDecayMargin";
    elseif ~cone
        reason = "insufficientSideslipConeRate";
    end
    % Sector endpoint support for parallel rectangles. While the angle is
    % below pi/2 the positive side is the better of the two common signs.
    entry = reason;
    radius = NaN;
    if cone
        c = 1/(2*d);
        speed = .95*v;
        upperS = speed+c*y^2/(2*rate);
        lowerQ = speed-c*y^2/(2*rate-ell);
        gamma = y/(d*rate);
        if v>cfg.model.speedMaximum
            entry = "outsideSpeedDomain";
        elseif upperS>v || lowerQ<=0
            entry = "speedRegion";
        elseif y>tan(cfg.model.sideslipMaximum)*lowerQ || ...
                y>cfg.model.lateralVelocityMaximum || y/d>cfg.model.yawRateMaximum
            entry = "physicalDomain";
        elseif gamma>=pi/2
            entry = "headingSector";
        else
            egoRadius = hypot(car.length,car.width)/2;
            sweep = (v/(d*rate)+hypot(1,egoRadius/d))*y/rate;
            gap = (3.6-(car.width+cfg.target.defaultWidth)/2)*cos(gamma) ...
                -(car.length+cfg.target.defaultLength)/2*sin(gamma);
            radius = gap-sweep-cfg.outputFeedback.clearanceMeters;
            if radius<0
                entry = "terminalSeparation";
            end
        end
    end
    % Evaluate the same parallel encounter with the online rolling test.
    probe = cfg;
    probe.model.speedMaximum = v;
    ego = [0;0;0;.95*v;y;0];
    shape = [car.length/2;car.width/2;car.rectangleOffset];
    box = [0;3.6;0;0;0;0;cfg.target.rearAxleDistance; ...
        cfg.target.defaultLength/2;cfg.target.defaultWidth/2;0;0];
    tail = struct('straight',true,'stopped',true,'travel',0);
    weighted = terminalSafeSet.rollingSeparation(ego,shape,zeros(3,1),0,ones(4,1),box,tail,1,probe);
    row = struct('speedBound',v,'lateralBound',y,'linearSpeedCeiling',ceiling, ...
        'lambdaAtZero',atRest,'lambdaAtSpeed',atSpeed,'lambda',rate,'ell',ell, ...
        'rateFeasible',feasible,'coneRateFeasible',cone,'rateDiagnosis',reason, ...
        'withinSpeedDomain',v<=cfg.model.speedMaximum,'weightedParallelHandoff',weighted, ...
        'parallelHandoffDiagnosis',entry,'targetPositionMarginMeters',radius);
end
