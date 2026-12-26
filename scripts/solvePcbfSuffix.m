function plan = solvePcbfSuffix(c,o,s,start,measured,level,previous)
%solvePcbfSuffix One control SOCP for the active holds start through numel(s).
% Optimize the signed minimum gap (m) and report its shortfall separately.
% The caller supplies the current forecasts in the common axes and affine
% terminal entry rows. This replay uses longitudinal separating normals.
    count = numel(s)-start+1;
    assert(start>=1 && start==fix(start) && count>0,'pcbf:inactive', ...
        'A decision must be on an active hold before handoff.');
    % Condition the projection rows before constructing the conic program.
    rows = zeros(4*count,6);
    pathLoss = zeros(4,count);
    shift = zeros(4,count);
    for j = 1:count
        [rows(4*j-3:4*j,:),pathLoss(:,j),shift(:,j)] = innovationPathProjection( ...
            s(start:start+j-1),o,level,eye(4,6),o.variance);
    end
    nominal = c.inputScale*sdpvar(2,count,'full');
    % Substitute the nominal dynamics to avoid redundant equality rows.
    nodes = cell(1,count+1);
    nodes{1} = c.stateScale*sdpvar(6,1);
    for j = 1:count
        step = s(start+j-1);
        nodes{j+1} = step.A*nodes{j}+step.G*nominal(:,j);
    end
    center = [nodes{:}];
    radius = sdpvar(1,count+1,'full');
    distanceM = sdpvar(1);
    initial = chol(s(start).shape,'lower')\(measured-center(:,1));
    offset = shift+reshape(rows*(measured-center(:,1)),4,count);
    pathCenter = center(1:4,2:end)+offset;
    constraints = [norm([initial;sqrt(c.gamma*level)])<=radius(1), ...
        radius<=2, abs(center(:))<=2];
    last = previous;
    prior = zeros(2,1);
    forecast = @(i) eye(4,6)*o.transition^(i-1)*o.track;
    limit = repelem([c.rangeLimitM-c.h*c.relativeSpeedLimitMps; ...
        c.relativeSpeedLimitMps-c.h*c.gravity]/sqrt(2),2);
    estimate = forecast(start)-measured(1:4);
    loss = sqrt(level*o.variance)+gyroAllowance(c,start);
    assert(all(abs(estimate)+loss<=limit),'Current sensing bounds exceeded.');
    endpoints = cell(1,count+1);
    endpoints{1} = estimate(1)-loss(1);
    for j = 1:count
        i = start+j-1;
        step = s(i);
        delta = sqrt(diag(step.K*step.shape*step.K'))*radius(j);
        supply = sqrt(c.supply+c.gamma*o.source);
        constraints = [constraints, ...
            norm([sqrt(c.contraction)*radius(j);supply])<=radius(j+1), ...
            nominal(:,j)-delta>=c.commandMin(:,i), ...
            nominal(:,j)+delta<=c.commandMax(:,i), ...
            abs(nominal(:,j)-last)+prior+delta<=c.commandStep]; %#ok<AGROW>
        last = nominal(:,j);
        prior = delta;
        % Reuse each node for both adjacent clearances and the sensing test.
        if j>1
            constraints = [constraints, abs(estimate)+loss<=limit]; %#ok<AGROW>
        end
        estimate = forecast(i+1)-pathCenter(:,j);
        loss = pathLoss(:,j)+gyroAllowance(c,i+1);
        endpoints{j+1} = estimate(1)-loss(1);
        demand = c.support+distanceM;
        geometry = step.geometry;
        constraints = [constraints,pcbfHoldCone(endpoints{j}-demand, ...
            endpoints{j+1}-demand,geometry.diskCurvatureM,geometry.savingM, ...
            geometry.extraCurvatureM)]; %#ok<AGROW>
    end
    % The clearance objective cannot relax the terminal condition.
    terminal = struct('estimate',estimate,'loss',loss,'center',center(:,end), ...
        'radius',radius(end),'last',last,'spread',prior);
    constraints = [constraints,s(end).entryRows(c,terminal)];
    status = optimize(constraints,-distanceM,sdpsettings('solver','sedumi','verbose',0));
    assert(status.problem==0,'jointTube:predict','%s',status.info);
    % Compare both signs of every path row with the joint tube on this plan.
    tubeGain = [s(start:end).axisScale].*value(radius(2:end))-abs(value(offset))-pathLoss;
    assert(all(tubeGain>=-1e-8,'all'),'A path projection weakened the tube bound.');
    firstCenter = value(center(:,2))+(s(start).A+s(start).G*s(start).K) ...
        *(measured-value(center(:,1)));
    % Independently evaluate the worst time on each remaining hold.
    projectionM = value([endpoints{:}]);
    clearanceM = zeros(1,count);
    lossM = zeros(1,count);
    for j = 1:count
        geometry = s(start+j-1).geometry;
        [clearanceM(j),lossM(j)] = pcbfHoldClearance(projectionM(j),projectionM(j+1), ...
            c.support,geometry.diskCurvatureM,geometry.savingM,geometry.extraCurvatureM);
    end
    minimumClearanceM = min(clearanceM);
    assert(abs(minimumClearanceM-value(distanceM))<1e-7,'Hold cone and minimum disagree.');
    activeShortfallM = c.margin-minimumClearanceM;
    command = value(nominal(:,1))+s(start).K*(measured-value(center(:,1)));
    plan = struct('command',command,'minimumClearanceM',minimumClearanceM, ...
        'slackM',max(0,activeShortfallM),'z',value(center), ...
        'nominal',value(nominal),'radius',value(radius),'lastProjectionM',projectionM(end), ...
        'projectionM',projectionM,'clearanceM',clearanceM,'interpolationLossM',lossM, ...
        'activeShortfallM',activeShortfallM, ...
        'firstCenter',firstCenter,'firstLoss',pathLoss(:,1),'pathCenter',value(pathCenter), ...
        'pathLoss',pathLoss,'tubeGain',tubeGain);
end

function loss = gyroAllowance(c,i)
    rotation = min(2,(i-1)*c.h*c.gyroError);
    loss = repelem([c.rangeLimitM;c.relativeSpeedLimitMps]*rotation,2);
end
