function plan = solvePredictiveControl(d,reading,prior)
%solvePredictiveControl One fixed-length SOCP for all sensor histories.
% Centers are deviations from d.trim. The two actuator states are continuous.
% Only the first rate is evaluated. Future rates require future observations.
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
    actuator = repmat(hard.actuatorRoom,1,count+1);
    inputs = center(7:8,:);
    shift = d.factor*(center(:,2:end)-d.phi*center(:,1:end-1)-d.input*rate);
    constraints = [entry,slackM>=0, ...
        -d.centerRoom<=shift(:),shift(:)<=d.centerRoom, ...
        -room(:)<=operating(:),operating(:)<=room(:), ...
        -actuator(:)<=inputs(:),inputs(:)<=actuator(:)];
    if any(finite)
        bound = repmat(limit(finite),1,count);
        selected = rate(finite,:);
        constraints = [constraints,-bound(:)<=selected(:),selected(:)<=bound(:)];
    end
    projection = d.normal'*center(1:2,:)+d.normal'*d.trim(1:2)-d.projectionM;
    constraints = [constraints,terminalSafeSet.diagonal(d,center(:,end),projection(end))];
    for j = 1:count
        [left,right,g] = endpoints(d,reading,projection,j);
        offsetM = slackM-g.totalDiskSupportM;
        constraints = [constraints,pcbfHoldCone(left+offsetM,right+offsetM, ...
            g.diskCurvatureM,g.savingM,g.extraCurvatureM)]; %#ok<AGROW>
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

function [left,right,g] = endpoints(d,m,projection,j)
    left = projection(j);
    right = projection(j+1)-d.rotationM;
    g = d.geometry;
    if j==1
        % Joint inclusion implies the live bound dominates the planned left endpoint.
        left = m.liveM;
        % Conditioning on the measured observer level sharpens the
        % forecast without changing any conic coefficient on a decision.
        right = right+d.projectionM-m.firstLossM;
        % Endpoint savings and the coefficient form a single majorant.
        % Keep the savings fixed when conditioning the four corner bounds.
        g.extraCurvatureM = pcbfCornerMajorant(g,m.geometry)-g.diskCurvatureM;
    end
end

function plan = evaluatePlan(d,m,prior,c,p,weight,objectiveM)
    assert(all(isfinite([c(:);p(:);weight;objectiveM])),'pcbf:numerics','Nonfinite policy.');
    count = d.steps;
    eta = max(0,min(1,weight));
    old = zeros(8,1);
    if ~isempty(prior)
        old = prior.center;
    end
    % Preserve an inherited endpoint exactly when the solver is at that face.
    if ~isempty(prior) && eta>1-1e-8
        eta = 1;
        c(:,1) = old;
    end
    c(3:8,end) = 0;
    mismatch = c(:,2:end)-d.phi*c(:,1:end-1)-d.input*p;
    diagonal = d.phi*c(:,end)-c(:,end);
    assert(all(abs(d.factor*[mismatch,diagonal])<=d.centerRoom,'all'),'pcbf:transition', ...
        'Successor center is outside the certified translation box.');
    initial = eta*old+(1-eta)*m.vertices-c(:,1);
    assert(all(vecnorm(d.factor*initial)<=(1-eta)*sqrt(1-d.gamma*m.level)), ...
        'pcbf:entry','The returned center does not cover the entrance.');
    rows = d.hard;
    assert(all(abs(rows.map*[c;[p,zeros(2,1)]])<=rows.room,'all') && ...
        all(abs(c(7:8,:))<=rows.actuatorRoom,'all') && ...
        all(abs(p)+d.rateMargin<=d.rateLimit,'all'), ...
        'pcbf:hardRows','A physical or sensing row failed verification.');
    projection = d.normal'*(c(1:2,:)+d.trim(1:2))-d.projectionM;
    assert(projection(end)>=d.diagonalM,'pcbf:extension','No zero-slack repeatable segment.');
    arcSlackM = zeros(1,count);
    % Clipping to zero discards the distinction between contact and
    % strict separation. Retain the strict comparison on every row.
    strict = projection(end)>d.diagonalM;
    for j = 1:count
        [left,right,g] = endpoints(d,m,projection,j);
        requiredLeftM = pcbfProjectionRequirement(right-left,g.totalDiskSupportM, ...
            g.diskCurvatureM,g.savingM,g.extraCurvatureM);
        arcSlackM(j) = max(0,requiredLeftM-left);
        strict = strict && left>requiredLeftM;
    end
    requiredM = max(arcSlackM);
    % The numerical tolerance compares two evaluations of the objective.
    % It never enters a body projection or the strict execution check.
    assert(abs(requiredM-objectiveM)<=1e-7 && all(isfinite(arcSlackM)), ...
        'pcbf:slack','The verified slack disagrees with the conic program.');
    plan = struct('center',c,'nominalRate',p,'rate',[],'slackM',requiredM, ...
        'arcSlackM',arcSlackM,'strict',strict);
    if ~strict, return; end
    firstRate = p(:,1)+d.gain*(m.value-c(:,1));
    assert(all(abs(firstRate)<=d.rateLimit),'pcbf:actuation','Rate limit exceeded.');
    plan.rate = firstRate;
end
