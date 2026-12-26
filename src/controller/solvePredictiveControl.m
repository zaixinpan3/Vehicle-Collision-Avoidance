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
    constraints = [entry,slackM>=0, ...
        terminalSafeSet.segmentRows(d,center(:,1:end-1),rate,center(:,2:end)), ...
        terminalSafeSet.membership(d.terminal,center(:,end))];
    [left,right,curvatureM] = endpointDeficits(d,reading,center,rate);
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

function [left,right,curvatureM] = endpointDeficits(d,m,c,p)
    [left,right,curvatureM] = terminalSafeSet.deficits(d,c(:,1:end-1),p);
    % Only the first segment has an observed entrance and innovation budget.
    g = d.geometry;
    finish = d.phi*c(:,1)+d.input*p(:,1);
    projectedM = d.normal'*(finish(1:2)+d.trim(1:2))-m.firstLossM-d.rotationM;
    supportM = min(g.cornerSupportM,m.geometry.cornerSupportM);
    left(:,1) = g.egoSupportM+supportM(:,1)-m.liveM;
    right(:,1) = g.egoSupportM+supportM(:,2)-projectedM;
    curvatureM(:,1) = min(g.cornerCurvatureM,m.geometry.cornerCurvatureM);
end

function plan = evaluatePlan(d,m,prior,c,p,weight,objectiveM)
    assert(all(isfinite([c(:);p(:);weight;objectiveM])),'pcbf:numerics','Nonfinite policy.');
    eta = max(0,min(1,weight));
    old = zeros(8,1);
    if ~isempty(prior)
        old = prior.center;
    end
    % Check the optimizer's entrance itself against the joint inclusion.
    terminalSafeSet.verifySegments(d,c(:,1:end-1),p,c(:,2:end));
    [terminalRate,terminalPeakM] = terminalSafeSet.extension(d,c(:,end));
    initial = eta*old+(1-eta)*m.vertices-c(:,1);
    assert(all(vecnorm(d.factor*initial)<=(1-eta)*sqrt(1-d.gamma*m.level)), ...
        'pcbf:entry','The returned center does not cover the entrance.');
    [left,right,curvatureM] = endpointDeficits(d,m,c,p);
    cornerPeakM = pcbfProjectionRequirement(left,right,curvatureM);
    strict = all(terminalPeakM<0,'all') && all(cornerPeakM<0,'all');
    arcSlackM = max(0,max(cornerPeakM,[],1));
    requiredM = max(arcSlackM);
    % The numerical tolerance compares two evaluations of the objective.
    % It never enters a body projection or the strict execution check.
    assert(abs(requiredM-objectiveM)<=1e-7 && all(isfinite(arcSlackM)), ...
        'pcbf:slack','The verified slack disagrees with the conic program.');
    plan = struct('center',c,'nominalRate',p,'slackM',requiredM, ...
        'terminalRate',terminalRate,'terminalPeakM',terminalPeakM, ...
        'cornerPeakM',cornerPeakM,'arcSlackM',arcSlackM,'strict',strict);
end
