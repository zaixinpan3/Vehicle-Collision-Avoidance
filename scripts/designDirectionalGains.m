function [gains,history] = designDirectionalGains(d,order,penalty)
%designDirectionalGains Offline LMI updates for the manuscript's finite models.
% Each source occupies one block of a shared column map. Intervals use one
% column. Unit disks use two. State and command rows include their SI scales.
% The first law is fixed. The matrices in d are indexed starting at 1.
    validateattributes(penalty,{'double'},{'scalar','positive','finite'});
    count = numel(d.A);
    assert(all(ismember(order,2:count)),'The initial feedback gain must stay zero.');
    assert(sum(d.blocks)==size(d.initial,2) && all(d.blocks>=1) && ...
        all(d.blocks==fix(d.blocks)),'Invalid uncertainty blocks.');
    assert(all(isfinite(d.weights) & d.weights>0) && iscolumn(d.weights));
    gains = cellfun(@(g) zeros(size(g,2),size(g,1)),d.G,'UniformOutput',false);
    history = zeros(numel(order)+1,3);
    history(1,1) = marginCost(d,gains);
    if isempty(order), return; end
    options = sdpsettings('solver','sedumi','verbose',0);
    for j = 1:numel(order)
        i = order(j);
        current = gains{i};
        next = sdpvar(size(current,1),size(current,2),'full');
        gains{i} = next;
        response = rowResponse(d,gains);
        t = sdpvar(size(response,1),numel(d.blocks),'full');
        s = sdpvar(1);
        delta = next(:)-current(:);
        constraints = [s,delta';delta,eye(numel(delta))]>=0;
        offset = 0;
        for b = 1:numel(d.blocks)
            width = d.blocks(b);
            block = response(:,offset+(1:width));
            if width==1
                constraints = [constraints, -t(:,b)<=block, block<=t(:,b)]; %#ok<AGROW>
            else
                for l = 1:size(response,1)
                    x = block(l,:);
                    constraints = [constraints, ...
                        [t(l,b),x;x',t(l,b)*eye(width)]>=0]; %#ok<AGROW>
                end
            end
            offset = offset+width;
        end
        result = optimize(constraints,d.weights'*sum(t,2)+penalty*s,options);
        assert(result.problem==0,'pcbfLmi:solve','%s',result.info);
        gains{i} = value(next);
        cost = marginCost(d,gains);
        move = penalty*norm(gains{i}-current,'fro')^2;
        % Re-evaluate the supports from the returned gain, independently of t.
        assert(cost+move<=history(j,1)+1e-7*max(1,history(j,1)), ...
            'pcbfLmi:descent','Gain update exceeds the objective tolerance.');
        history(j+1,:) = [cost,move,i];
    end
end

function rows = rowResponse(d,gains)
    state = d.initial;
    rows = d.stateRows{1}*state;
    for i = 1:numel(gains)
        correction = gains{i}*(state+d.readout{i});
        state = d.A{i}*state+d.G{i}*correction+d.disturbance{i};
        rows = rows+d.inputRows{i}*correction+d.stateRows{i+1}*state;
    end
end

function cost = marginCost(d,gains)
    response = rowResponse(d,gains);
    margins = zeros(size(response,1),1);
    offset = 0;
    for width = d.blocks(:)'
        margins = margins+vecnorm(response(:,offset+(1:width)),2,2);
        offset = offset+width;
    end
    cost = d.weights'*margins;
end
