function plan = solvePredictiveControl(d,reading,prior)
%solvePredictiveControl One fixed-length SOCP for all sensor histories.
% Centers are deviations from d.trim. The two actuator states are continuous.
% Rate decisions parameterize z. Feedback is evaluated on live observations.
    arguments
        d (1,1) struct
        reading (1,1) struct
        prior = []
    end
    count = d.steps;
    center = sdpvar(8,count+1,'full');
    rate = sdpvar(2,count,'full');
    slackM = sdpvar(1);
    [entry,weight] = initialRows(d,reading,prior,center(:,1));
    hard = d.hard;
    limit = d.rateLimit-d.rateMargin;
    finite = isfinite(limit);
    % The diagonal has zero nominal rate and free relative position.
    % It is a translated straight trim. Its flow and rate rows are the
    % ordinary rows with the last column included.
    arc = [center;[rate,zeros(2,1)]];
    operating = hard.map*arc;
    room = repmat(hard.room,1,count+1);
    % Each column defines one successor cone in the joint storage metric.
    shift = d.factor*(center(:,2:end)-d.phi*center(:,1:end-1)-d.input*rate);
    successor = cone([repmat(d.returnRoom,1,count);shift]);
    constraints = [entry,slackM>=0,successor, ...
        -room(:)<=operating(:),operating(:)<=room(:)];
    if any(finite)
        bound = repmat(limit(finite),1,count);
        selected = rate(finite,:);
        constraints = [constraints,-bound(:)<=selected(:),selected(:)<=bound(:)];
    end
    projection = d.normal'*center(1:2,:)+d.normal'*d.trim(1:2)-d.projectionM;
    constraints = [constraints,terminalSafeSet.diagonal(d,center(:,end),projection(end))];
    [left,right,curvatureM] = endpointDeficits(d,reading,center,rate,projection);
    for j = 1:numel(curvatureM)
        constraints = [constraints,pcbfHoldCone(slackM-left(j),slackM-right(j), ...
            curvatureM(j))]; %#ok<AGROW>
    end
    status = optimize(constraints,slackM,sdpsettings('solver','sedumi','verbose',0));
    assert(status.problem==0,'pcbf:noCertificate','%s',status.info);
    plan = evaluatePlan(d,reading,prior,value(center),value(rate),value(weight),value(slackM));
end

function [rows,weight] = initialRows(d,m,prior,c0)
    % A convex combination of two valid inclusions. Weight one always
    % represents the predicted center, even for nonnested sensor updates.
    radius = sqrt(1-d.gamma*m.level);
    rows = [];
    if isempty(prior)
        weight = 0;
        previous = zeros(8,1);
    else
        previous = prior.center;
        assert(entranceDistance(d,m,previous)<=radius,'pcbf:inconsistent', ...
            'The new observation and the predicted enclosure are disjoint.');
        weight = sdpvar(1);
        rows = [weight>=0,weight<=1];
    end
    for v = m.vertices
        shift = v+weight*(previous-v)-c0;
        rows = [rows,cone(d.factor*shift,(1-weight)*(radius-1e-7))]; %#ok<AGROW>
    end
end

function distance = entranceDistance(d,m,previous)
    % Course and yaw rate are the only uncertain coordinates of the
    % measured state. Project onto their box in the joint metric.
    base = d.factor*(m.value-previous);
    map = d.factor(:,5:6);
    half = max(abs(m.vertices(5:6,:)-m.value(5:6)),[],2);
    point = -(map\base);
    if all(abs(point)<=half)
        distance = norm(base+map*point);
        return
    end
    distance = Inf;
    for i = 1:2
        j = 3-i;
        direction = map(:,j);
        for side = [-1,1]
            offset = base+map(:,i)*(side*half(i));
            free = -(direction'*offset)/(direction'*direction);
            distance = min(distance,norm(offset+direction*min(half(j),max(-half(j),free))));
        end
    end
end

function [left,right,curvatureM] = endpointDeficits(d,m,c,p,projection)
    % Project z(T) itself on the observed arc. A future arc only knows
    % its successor enclosure, whose center may differ from z(T).
    g = d.geometry;
    nominalEnd = d.phi*c(:,1)+d.input*p(:,1);
    firstM = d.normal'*(nominalEnd(1:2)+d.trim(1:2))-m.firstLossM;
    leftM = projection(1:d.steps);
    rightM = projection(2:d.steps+1);
    leftM(1) = m.liveM;
    rightM(1) = firstM;
    rightM = rightM-d.rotationM;
    % One row per material corner, one column per segment. Each observed
    % bound tightens its own row, including both endpoint supports.
    supportsM = min(g.cornerSupportM,m.geometry.cornerSupportM);
    firstCurvatureM = min(g.cornerCurvatureM,m.geometry.cornerCurvatureM);
    curvatureM = [firstCurvatureM,repmat(g.cornerCurvatureM,1,d.steps-1)];
    copies = ones(size(supportsM,1),1);
    left = g.egoSupportM+[supportsM(:,1),repmat(g.cornerSupportM(:,1),1,d.steps-1)]-copies*leftM;
    right = g.egoSupportM+[supportsM(:,2),repmat(g.cornerSupportM(:,2),1,d.steps-1)]-copies*rightM;
end

function plan = evaluatePlan(d,m,prior,c,p,weight,objectiveM)
    assert(all(isfinite([c(:);p(:);weight;objectiveM])),'pcbf:numerics','Nonfinite policy.');
    eta = max(0,min(1,weight));
    old = zeros(8,1);
    if ~isempty(prior)
        old = prior.center;
    end
    % Check the optimizer's entrance itself against the joint inclusion.
    c(3:8,end) = 0;
    mismatch = c(:,2:end)-d.phi*c(:,1:end-1)-d.input*p;
    diagonal = d.phi*c(:,end)-c(:,end);
    assert(all(vecnorm(d.factor*[mismatch,diagonal],2,1)<=d.returnRoom), ...
        'pcbf:transition','A successor shift exceeds the joint storage bound.');
    initial = eta*old+(1-eta)*m.vertices-c(:,1);
    assert(all(vecnorm(d.factor*initial)<=(1-eta)*sqrt(1-d.gamma*m.level)), ...
        'pcbf:entry','The returned center does not cover the entrance.');
    rows = d.hard;
    assert(all(abs(rows.map*[c;[p,zeros(2,1)]])<=rows.room,'all') && ...
        all(abs(p)+d.rateMargin<=d.rateLimit,'all'), ...
        'pcbf:hardRows','A physical or sensing row failed verification.');
    projection = d.normal'*(c(1:2,:)+d.trim(1:2))-d.projectionM;
    assert(projection(end)>=d.diagonalM,'pcbf:extension','No zero-slack repeatable segment.');
    [left,right,curvatureM] = endpointDeficits(d,m,c,p,projection);
    cornerPeakM = pcbfProjectionRequirement(left,right,curvatureM);
    strict = projection(end)>d.diagonalM && all(cornerPeakM<0,'all');
    arcSlackM = max(0,max(cornerPeakM,[],1));
    requiredM = max(arcSlackM);
    % The numerical tolerance compares two evaluations of the objective.
    % It never enters a body projection or the strict execution check.
    assert(abs(requiredM-objectiveM)<=1e-7 && all(isfinite(arcSlackM)), ...
        'pcbf:slack','The verified slack disagrees with the conic program.');
    plan = struct('center',c,'nominalRate',p,'slackM',requiredM, ...
        'cornerPeakM',cornerPeakM,'arcSlackM',arcSlackM,'strict',strict);
end
