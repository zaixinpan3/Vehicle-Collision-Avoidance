function design = designJointTube(p,forceSdp)
%designJointTube Minimize the weighted squared row margins in scaled axes.
% Q and terminal are positive semidefinite row Gramians. W contains all
% fixed additive terms in the shape recursion, including any reserve.
% Check the normalized shape limits at every node. forceSdp is for comparison.
    arguments
        p (1,1) struct
        forceSdp (1,1) logical = false
    end
    [n,m,count] = size(p.G);
    assert(p.lambda>0 && p.lambda<1 && p.floor>=0 && p.ceiling>=p.floor);
    assert(isPositive(p.initial) && min(eig(p.initial))>=p.floor ...
        && max(eig(p.initial))<=p.ceiling,'Invalid initial shape.');
    k = zeros(m,n,count);
    s = p.terminal;
    constant = 0;
    valid = true;
    for i = count:-1:1
        map = [p.A(:,:,i),p.G(:,:,i)];
        h = p.Q(:,:,i)+map'*s*map/p.lambda;
        h = (h+h')/2;
        uu = h(n+1:end,n+1:end);
        [r,flag] = chol(uu);
        if flag~=0 || rcond(r)<sqrt(eps)
            valid = false;
            break
        end
        k(:,:,i) = -(r\(r'\h(n+1:end,1:n)));
        constant = constant+trace(s*p.W(:,:,i));
        u = [eye(n);k(:,:,i)];
        s = u'*h*u;
    end
    lower = NaN;
    if valid
        lower = trace(s*p.initial)+constant;
        x = zeros(n,n,count+1);
        x(:,:,1) = p.initial;
        for i = 1:count
            f = p.A(:,:,i)+p.G(:,:,i)*k(:,:,i);
            next = f*x(:,:,i)*f'/p.lambda+p.W(:,:,i);
            x(:,:,i+1) = (next+next')/2;
            spectrum = eig(x(:,:,i+1));
            if min(spectrum)<=0 || min(spectrum)<p.floor || max(spectrum)>p.ceiling
                valid = false;
                break
            end
        end
    end
    if forceSdp || ~valid
        [k,x] = solveSdp(p);
        method = "SDP";
    else
        method = "Riccati";
    end

    % Check returned shapes directly, including any slack required by limits.
    cost = trace(p.terminal*x(:,:,end));
    minimum = Inf;
    maximum = 0;
    residual = Inf;
    for j = 1:count+1
        spectrum = eig(x(:,:,j));
        minimum = min(minimum,min(spectrum));
        maximum = max(maximum,max(spectrum));
        if j<=count
            u = [eye(n);k(:,:,j)];
            cost = cost+trace((u'*p.Q(:,:,j)*u)*x(:,:,j));
            f = p.A(:,:,j)+p.G(:,:,j)*k(:,:,j);
            gap = x(:,:,j+1)-p.W(:,:,j)-f*x(:,:,j)*f'/p.lambda;
            residual = min(residual,min(eig((gap+gap')/2)));
        end
    end
    tol = 1e-7*max(1,maximum);
    assert(minimum>0 && minimum>=p.floor-tol && maximum<=p.ceiling+tol ...
        && residual>=-tol,'designJointTube:invalid','Failed the shape or propagation test.');
    design = struct('K',k,'X',x,'objective',cost,'lowerBound',lower, ...
        'method',method,'candidateFeasible',valid,'minimum',minimum, ...
        'maximum',maximum,'propagationReserve',residual);
end

function ok = isPositive(matrix)
    [~,flag] = chol(matrix);
    ok = flag==0;
end

function [gain,shape] = solveSdp(p)
    [n,m,count] = size(p.G);
    x = cell(1,count+1);
    y = cell(1,count);
    x{1} = p.initial;
    cost = 0;
    rows = [];
    for i = 1:count
        x{i+1} = sdpvar(n,n,'symmetric');
        y{i} = sdpvar(m,n,'full');
        t = sdpvar(m,m,'symmetric');
        l = p.A(:,:,i)*x{i}+p.G(:,:,i)*y{i};
        block = [x{i},y{i}';y{i},t];
        rows = [rows,block>=0,x{i+1}>=p.floor*eye(n), ...
            [p.lambda*x{i},l';l,x{i+1}-p.W(:,:,i)]>=0]; %#ok<AGROW>
        if isfinite(p.ceiling)
            rows = [rows,x{i+1}<=p.ceiling*eye(n)]; %#ok<AGROW>
        end
        cost = cost+trace(p.Q(:,:,i)*block);
    end
    cost = cost+trace(p.terminal*x{end});
    status = optimize(rows,cost,sdpsettings('solver','sedumi','verbose',0));
    assert(status.problem==0,'designJointTube:solver','%s',status.info);
    shape = zeros(n,n,count+1);
    shape(:,:,1) = p.initial;
    gain = zeros(m,n,count);
    for i = 1:count
        shape(:,:,i+1) = value(x{i+1});
        gain(:,:,i) = value(y{i})/shape(:,:,i);
    end
end
