classdef predictiveSafetyGeometry
    %predictiveSafetyGeometry Target prediction, uncertainty tubes and polygon geometry.
    methods (Static)
        function margin = tubeSupport(rows,widths,link)
            % Support of each row on a product of unit Euclidean balls.
            assert(all(widths>=1 & widths==fix(widths)) && sum(widths)==size(rows,2), ...
                'tubePcbf:blocks','Every error column must belong to one block.');
            group = repelem(1:numel(widths),widths);
            incidence = sparse(1:numel(group),group,1,numel(group),numel(widths));
            margin = sum(sqrt((rows.^2)*incidence),2);
            if nargin<3 || isempty(link),return;end
            % Sweep backwards. Every depth and both link models give
            % complete bounds. Never mix separate channel minima.
            paired = rows;
            cost = 0;
            jointCost = 0;
            pairNorm = @(a) hypot(a(:,1:2:end),a(:,2:2:end));
            while ~isempty(link)
                cols = 1:size(link.difference,2);
                lambda = rows(:,link.columns)/link.factor;
                rows(:,cols) = rows(:,cols)-lambda*link.difference;
                cost = cost+pairNorm(lambda)*link.radius;
                margin = min(margin,sum(sqrt((rows.^2)*incidence),2)+cost);
                if ~isfield(link,'joint'),break;end

                % In coordinates [target response, measured response] the
                % common residual enters only the first chain. The difference
                % g-lambda is taken BEFORE forming any disk support.
                data = link.joint;
                lambda = paired(:,link.columns)/link.factor;
                paired(:,cols) = paired(:,cols)-lambda*data.difference;
                [paired,g,other] = predictiveSafetyGeometry.extractPlant(paired,data);
                jointCost = jointCost+other+pairNorm(lambda)*data.radius ...
                    +pairNorm([g-lambda lambda])*data.shared;
                margin = min(margin,sum(sqrt((paired.^2)*incidence),2)+jointCost);
                link = link.previous;
            end
        end

        function radius = sharedResponse(gain,drift,h,mismatch)
            % Planar norm comparison for [X_F, y] due to d_C alone.
            % Imaginary diagonal terms rotate each pair without work.
            a = [0 1 0;0 0 1;0 0 real(drift)];
            injection = gain*[1 0 0];
            f = a-injection;
            comparison = [a zeros(3);abs(injection) abs(f)-diag(abs(diag(f)))+diag(diag(f))];
            flow = expm(h*[comparison [0;0;mismatch;0;0;0];zeros(1,7)]);
            radius = max(0,flow(1:6,end));
        end

        function [rows,g,other] = extractPlant(rows,data)
            % Recover the signed coefficient of the integrated residual.
            % A zero-width coordinate has identically zero contribution.
            g = zeros(size(rows,1),6);
            active = data.error>0;
            g(:,active) = rows(:,data.columns(active))./data.error(active).';
            rows(:,data.columns) = 0;
            other = abs(g)*data.other;
        end

        function margin = adverseSupport(rows,widths,link,state)
            % Signed clearance rows may use an asymmetric velocity bound.
            % The radar link has no coefficient in velocity columns 7:8.
            if nargin<3,link = [];end
            margin = predictiveSafetyGeometry.tubeSupport(rows,widths,link);
            if nargin<4 || isempty(state) || state.velocityRadius==0,return;end
            lever = state.zE(2);
            c = state.cPsi;
            s = abs(c);
            budget = min(state.egoTau,state.egoBound);
            p = state.cfg.flow.ego.p(2,2);
            q = state.z(3);
            theta = 2*asin(state.headingRadius/2);
            % Support of Re(y*a) for y=conj(qTrue) on the paired heading arc.
            arc = @(a) abs(a).*cos(max(0,abs(angle(conj(q)*a))-theta));
            coeff = complex(rows(:,7),-rows(:,8));
            disk = abs(coeff);
            a = exp(1i*angle(coeff))*lever;
            center = real(conj(q)*a);
            bound = sqrt(state.translationScale*p)+arc(a)-center;
            % Each positive multiplier gives a valid joint storage bound.
            t = .5*sqrt(p/budget);
            if s>0
                t = [t .5*sqrt((p+abs(lever)^2/s)/budget)];
            end
            joint = t*(budget-2*s)+p./(4*t)+arc(a+2*c*t)-center;
            bound = max(0,min(bound,min(joint,[],2)));
            margin = max(0,margin-disk.*max(0,1-bound/state.velocityRadius));
        end

        function [blend,weights] = tubeNodes()
            % Breakpoints of min(s,1/4,1-s) and exact chord integrals.
            s = [0;.25;.75;1];
            blend = [1-s s];
            weights = [1;3;3;1]/8;
        end

        function averages = shortfallMean(density)
            % Keep the sampled comparator's linear two-endpoint envelope.
            if size(density,2)==2
                averages = sum(density,2)/2;
            else
                [~,weights] = predictiveSafetyGeometry.tubeNodes();
                averages = density*weights;
            end
        end

        function faces = tubeAreaRows(deficit)
            % One set of 16 affine faces per hold. Column one is the offset.
            [~,weights] = predictiveSafetyGeometry.tubeNodes();
            subsets = (dec2bin(0:15,4)-'0').*weights.';
            faces = kron(speye(size(deficit,1)/4),sparse(subsets))*deficit;
        end

        function sharp = quadraticShortfall(signed,bend)
            % Each row stores the four UNCLIPPED deficits and c=A^+ h^2/2.
            % Integrate in normalized time. At a clipped maximum the two
            % tails have the form peak - slope*x - c*x^2 with slope >= 0.
            validateattributes(signed,{'double'},{'real','finite','ncols',4});
            validateattributes(bend,{'double'},{'real','finite','nonnegative','size',[size(signed,1) 1]});
            nodes = [0 .25 .75 1];
            span = diff(nodes);
            tangent = [0 .5 1];
            slope = diff(signed,1,2)./span;
            a = nodes(1:3);
            b = nodes(2:4);
            denom = 2*bend;
            denom(bend==0) = 1;
            x = min(b,max(a,tangent+slope./denom));
            linear = bend==0;
            x(linear,:) = a+span.*(slope(linear,:)>0);
            fraction = (x-a)./span;
            peak = (1-fraction).*signed(:,1:3)+fraction.*signed(:,2:4)-bend.*(x-tangent).^2;
            derivative = slope-2*bend.*(x-tangent);
            value = max(0,peak);
            area = tail(x-a,max(0,derivative))+tail(b-x,max(0,-derivative));
            sharp = struct('signed',signed,'bend',bend,'maximum',max(peak,[],2),'average',sum(area,2));

            function integral = tail(lengths,rate)
                % Rationalized positive root, also valid for a descending line.
                divisor = rate/2+hypot(rate/2,sqrt(bend).*sqrt(value));
                cut = divisor>0;
                lengths(cut) = min(lengths(cut),value(cut)./divisor(cut));
                lengths(value==0) = 0;
                endpoint = max(0,value-lengths.*(rate+bend.*lengths));
                integral = lengths.*((value+endpoint)/2+bend.*lengths.^2/6);
            end
        end

        function [area,peak] = planCost(plan)
            % Keep the original certificate and advance the stored knot index.
            if isfield(plan,'sharp')
                remaining = plan.first:numel(plan.sharp.average);
                area = sum(plan.sharp.average(remaining));
                peak = max([0;reshape(plan.sharp.maximum(remaining),[],1)]);
            else
                area = sum(predictiveSafetyGeometry.shortfallMean(plan.density));
                peak = max([0;plan.density(:)]);
            end
        end

        function rows = radarRows(plan,tau)
            % Offline only. Rebuild raw radar maps in the original plan frame.
            % One cell per node, one scaled six-column row per radar block.
            steps = plan.tube.steps;
            m = numel(steps);
            validateattributes(tau,{'double'},{'real','positive','finite','vector','numel',m});
            weights = repelem(sqrt(tau(:).'),6);
            response = [eye(6);zeros(4,6)];
            rows = cell(4*m,1);
            for i = 1:m
                step = steps(i);
                readout = response(1:6,:);
                if i>1
                    readout = [readout eye(6)]; %#ok<AGROW>
                    response(:,end+1:end+6) = 0;
                end
                next = step.phi*response+step.gamma*plan.gains(:,:,i)*readout;
                pair = -[step.normal.'*response(1:2,:);step.normal.'*next(1:2,:)];
                nodes = plan.tube.blend*pair.*weights(1:6*i);
                for j = 1:4
                    rows{4*i-4+j} = reshape(nodes(j,:),6,[]).';
                end
                response = next;
            end
        end

        function gap = scalarHoldGap(g0,g1,c)
            % Sharp scalar certificate for a common normal, c = A^+ h^2/2.
            validateattributes(c,{'double'},{'scalar','real','nonnegative','finite'});
            gap = min(g0,g1);
            if c>0
                gap = gap-max(0,c-abs(g1-g0)).^2/(4*c);
            end
        end

        function values = cornerIntercept(shape,n,yaw,slope)
            % Maximize each projected corner minus slope*yaw on a lifted
            % interval. Only the first or last stationary maximum can win.
            corners = shape(3:4)+shape(1:2).*[-1 1 1 -1;-1 -1 1 1];
            a = n*corners;
            b = n*[-corners(2,:);corners(1,:)];
            f = @(t) a.*cos(t)+b.*sin(t)-slope*t;
            values = max(f(yaw(1)),f(yaw(2)));
            radius = hypot(a,b);
            valid = radius>abs(slope);
            phase = atan2(b,a);
            phase(valid) = phase(valid)-asin(slope./radius(valid));
            if slope>=0
                theta = phase+2*pi*ceil((yaw(1)-phase)/(2*pi));
            else
                theta = phase+2*pi*floor((yaw(2)-phase)/(2*pi));
            end
            valid = valid & theta>=yaw(1) & theta<=yaw(2);
            candidate = f(theta);
            values(valid) = max(values(valid),candidate(valid));
        end

        function padding = jointPadding(rows,turn,yaw,shape,n,target,c,widths,link,state,arc)
            % Each column of the result is a complete bound at one slope
            % pair. The nominal yaw contribution is added on candidate replay.
            blend = predictiveSafetyGeometry.tubeNodes();
            scale = sum(turn.^2,2);
            cancel = -sum(rows.*turn,2)./max(realmin,scale);
            slope = zeros(2,1);
            for j = 1:2
                center = mean(yaw(j,:));
                [~,~,corners] = predictiveSafetyGeometry.rotationSupport(shape,center,0,n);
                [~,~,derivative] = predictiveSafetyGeometry.rotationSupport(shape,center,0,[n(2) -n(1)]);
                [~,active] = max(corners);
                slope(j) = derivative(active);
            end
            slopes = [zeros(2,1) cancel slope];
            base = max(blend*target,[],2)+c*[0;.25;.25;0];
            bounds = zeros(4,size(slopes,2));
            for k = 1:size(slopes,2)
                intercept = zeros(2,4);
                for j = 1:2
                    intercept(j,:) = predictiveSafetyGeometry.cornerIntercept(shape,n,yaw(j,:),slopes(j,k));
                end
                row = blend*(rows+slopes(:,k).*turn);
                support = predictiveSafetyGeometry.adverseSupport(row,widths,link,state);
                if ~isempty(arc)
                    support = min(support,predictiveSafetyGeometry.arcSupport(row,widths,arc));
                end
                bounds(:,k) = base+max(blend*intercept,[],2)+support;
            end
            padding = struct('slopes',slopes,'bounds',bounds);
        end

        function [map,error] = arcMap(t,z,half)
            % Complex coefficients of target displacement, velocity and
            % acceleration per unit initial velocity. One ratio box per column.
            u = 1+t*real(z);
            distance = t*(1+t*real(z)/2);
            phase = imag(z).*distance;
            spin = exp(1i*phase);
            factor = ones(size(z));
            active = phase~=0;
            factor(active) = expm1(1i*phase(active))./(1i*phase(active));
            acc = real(z)+1i*imag(z).*u.^2;
            map = [distance.*factor;u.*spin;acc.*spin];
            du = t*half(1);
            ds = t*du/2;
            angleWidth = half(2)*(abs(distance)+ds)+abs(imag(z))*ds;
            upper = abs(u)+du;
            error = [ds+abs(distance).*min(2,angleWidth/2); ...
                du+abs(u).*min(2,angleWidth); ...
                half(1)+half(2)*upper.^2+abs(imag(z))*du.*(upper+abs(u)) + ...
                abs(acc).*min(2,angleWidth)];
        end

        function margin = arcSupport(rows,widths,arc)
            % The exact defect on hold i is (R_{i+1}-Phi_i R_i)w_0.
            % Accumulate signed coefficients at common knots first.
            count = numel(arc.plants);
            coeff = zeros(size(rows,1),6*(count+1));
            cost = 0;
            for i = 1:count
                plant = arc.plants{i};
                [rows,g,other] = predictiveSafetyGeometry.extractPlant(rows,plant);
                cost = cost+other;
                j = 6*(i-1)+(1:6);
                coeff(:,j) = coeff(:,j)-g*plant.phi;
                coeff(:,j+6) = coeff(:,j+6)+g;
            end
            coeff = complex(coeff(:,1:2:end),-coeff(:,2:2:end));
            target = coeff*arc.map;
            remainder = abs(coeff)*arc.error;
            velocity = arc.initial(3:4,:)+arc.initial(8:9,:);
            acceleration = arc.initial(5:6,:);
            margin = -Inf(size(rows,1),1);
            for k = 1:numel(arc.z)
                z = arc.z(k);
                map = [real(target(:,k)) -imag(target(:,k))];
                lifted = rows;
                lifted(:,1:9) = lifted(:,1:9)+map*velocity;
                value = predictiveSafetyGeometry.tubeSupport(lifted,widths);
                % Second multiplier cancels the two fresh acceleration columns.
                mu = lifted(:,5:6)/acceleration(:,5:6);
                residual = acceleration-[real(z) -imag(z);imag(z) real(z)]*velocity;
                lifted(:,1:9) = lifted(:,1:9)-mu*residual;
                offset = z*arc.w-arc.a;
                alternate = predictiveSafetyGeometry.tubeSupport(lifted,widths) ...
                    +mu*[real(offset);imag(offset)]+arc.vmax*norm(arc.half)*vecnorm(mu,2,2);
                value = min(value,alternate)+real(target(:,k)*arc.w)+arc.vmax*remainder(:,k);
                margin = max(margin,value);
            end
            margin = margin+cost;
        end

        function padding = tubeClearance(rows,widths,ego,target,c,link,state)
            % Two adverse projection rows in the same padded error columns.
            % Each column of a 2-by-4 support array names one physical corner.
            if nargin<6,link = [];end
            if nargin<7,state = [];end
            blend = predictiveSafetyGeometry.tubeNodes();
            projection = predictiveSafetyGeometry.adverseSupport(blend*rows,widths,link,state);
            penalty = c*min([blend,.25*ones(4,1)],[],2);
            padding = projection+max(blend*ego,[],2)+max(blend*target,[],2)+penalty;
        end

        function [ceiling,spin] = targetAccelerationCeiling(tube,i,axis)
            % The unwrapped course is monotone on each constant-curvature
            % arc. Enclose the rotating [A;kappa*V^2] over this entire hold.
            k = max(abs(tube.curvature));
            a = max(abs(tube.acceleration));
            high = max(tube.speed(2,i:i+1));
            low = min(tube.speed(1,i:i+1));
            spin = k*a+(k*high)^2;
            ceiling = hypot(a,k*high^2);
            if low<=0,return;end
            course = tube.course(i:i+1);
            spread = tube.courseRadius(i:i+1);
            angles = [min(course-spread),max(course+spread)];
            lateral = tube.curvature(:)*[low^2 high^2];
            box = [tube.acceleration;min(lateral,[],'all') max(lateral,[],'all')];
            shape = [diff(box,1,2)/2;mean(box,2)];
            ceiling = min(ceiling,predictiveSafetyGeometry.rotationSupport( ...
                shape,mean(angles),diff(angles)/2,axis.'));
        end

        function plan = tubeReadout(plan,x)
            % Evaluate only the prefix known now. Keep the original knot,
            % frame, nominal centers, gains and all error columns.
            j = plan.first;
            m = size(plan.originalInputs,2);
            if j>m
                plan.inputs = zeros(2,0);
                return
            end
            measurement = exp(1i*plan.gyroAngle)*x;
            realPairs = reshape([real(measurement).';imag(measurement).'],[],1);
            update = plan.gains(:,:,j)*(realPairs-plan.nominal(1:6,j));
            last = j;
            while last<m && ~any(plan.gains(:,:,last+1),'all')
                last = last+1;
            end
            plan.inputs = plan.originalInputs(:,j:last);
            plan.inputs(:,1) = plan.inputs(:,1)+update;
        end

        function stored = ellipsoidSuffix(stored,observer,yawRate,previous)
            % Keep the original frame, root, entry sets, normals and handoff.
            if isfield(stored,'terminal') && isfield(stored.terminal,'envelope')
                % The first row is spent. Resolve only the next observable
                % branch and retain the remaining rank bounds on its subtree.
                [stored.inputs,stored.terminal] = terminalSafeSet.feedbackCommand( ...
                    stored.terminal,observer,yawRate,previous);
                j = stored.terminal.lastCell;
                depth = stored.terminal.rank(j);
                if isfield(stored.terminal,'neutral'),depth = 1;end
                stored.density = stored.density(2:depth+1,:);
                stored.density(1,:) = stored.terminal.loss(j);
                stored.first = stored.first+1;
            elseif ~isempty(stored.inputs)
                stored.inputs = stored.inputs(:,2:end);
                stored.density = stored.density(2:end,:);
                stored.first = stored.first+1;
            end
        end

        function better = ellipsoidBetter(left,right,nominal,cfg)
            margin = cfg.outputFeedback.clearanceMeters;
            a = key(left);
            b = key(right);
            index = find(a~=b,1);
            better = ~isempty(index) && a(index)<b(index);
            function value = key(plan)
                % Zero padding is only for comparing prefixes on a common
                % cruise grid. A terminal policy uses future measurements.
                u = zeros(size(nominal));
                u(:,1:size(plan.inputs,2)) = plan.inputs;
                tracking = (u-nominal)./[cfg.outputFeedback.steeringMaximum;1];
                [area,peak] = predictiveSafetyGeometry.planCost(plan);
                value = [peak>=margin,area,sum(tracking.^2,'all')];
            end
        end

        function tube = ellipsoidForecast(state,time)
            % Target center minus initial ego tangent in current decision axes.
            % Subtract the ego acceleration integral and add its error separately.
            validateattributes(time,{'double'},{'real','row','finite','nonnegative','nonempty'});
            o = onlineNrmmTrackingRuntime("ellipsoidOutput",state);
            cfg = state.cfg;
            a = cfg.targetAccelerationMax;
            k = cfg.curvatureMax;
            v = min(cfg.targetSpeedMax,o.speed+o.rw);
            vmax = v+a*time;
            if isfield(cfg,'flow')
                [coef,loss] = nrmmTargetParameters.prediction(o,cfg,time,0);
            else
                coef = time.^2/2;
                jerk = k*vmax.*hypot(k*vmax.^2,3*a);
                loss = jerk.*time.^3/6+a*(o.speedLower<=a*time).*coef;
            end
            root = chol(state.p);
            tube.observerRadius = zeros(size(time));
            tube.center = zeros(size(time));
            tube.radius = inf(size(time));
            for j = 1:size(coef,1)
                l = [ones(size(time));time;coef(j,:)];
                support = vecnorm(root*l);
                radius = support+loss(j,:);
                use = radius<tube.radius;
                tube.observerRadius(use) = support(use);
                tube.center(use) = state.x.'*l(:,use);
                tube.radius(use) = radius(use);
            end
            tube.yaw = zeros(size(time));
            tube.yawRadius = pi*ones(size(time));
            tube.speed = [zeros(size(time));vmax];
            tube.acceleration = [-a a];
            tube.curvature = [-k k];
            tube.course = zeros(size(time));
            tube.courseRadius = pi*ones(size(time));
            if ~o.resolved
                return
            end
            acceleration = [max(-a,o.tangential-o.tangentialRadius), ...
                min(a,o.tangential+o.tangentialRadius)];
            curvature = [max(-k,o.curvature-o.curvatureRadius), ...
                min(k,o.curvature+o.curvatureRadius)];
            if o.speedLower > v || acceleration(1) > acceleration(2)
                error("nrmmEllipsoid:motion","Inconsistent speed or acceleration bounds.");
            end
            tube.acceleration = acceleration;
            tube.curvature = curvature;
            speeds = [o.speedLower;v];
            tube.speed = max(0,speeds+acceleration(:)*time);
            arc = zeros(2,numel(time));
            for i = 1:2
                arc(i,:) = localForwardTravel(speeds(i),acceleration(i),time);
            end
            turns = [curvature(1)*arc;curvature(2)*arc];
            tube.course = o.course+(min(turns)+max(turns))/2;
            tube.courseRadius = min(pi,o.courseError+(max(turns)-min(turns))/2);
            tube.yaw = tube.course-mean(o.sideslip);
            tube.yawRadius = min(pi,tube.courseRadius+diff(o.sideslip)/2);

            % Bound the common arc by the course chord, then add unmatched travel.
            nominal = localForwardTravel(o.speed,o.tangential,time);
            halfTurn = o.curvature*nominal/2;
            factor = ones(size(time));
            nz = halfTurn~=0;
            factor(nz) = sin(halfTurn(nz))./halfTurn(nz);
            arcCenter = state.x(1)-time*o.v+nominal.*factor.*exp(1i*(o.course+halfTurn));
            shared = min(nominal,arc(2,:));
            linear = shared;
            if o.curvatureRadius > 0
                linear = min(shared,(2-o.courseError)/o.curvatureRadius);
            end
            mismatch = linear.*(o.courseError+o.curvatureRadius*linear/2)+2*(shared-linear);
            arcRadius = o.rx(1)+time*o.rv+max(abs(arc-nominal),[],1)+mismatch;
            useArc = arcRadius < tube.radius;
            tube.center(useArc) = arcCenter(useArc);
            tube.radius(useArc) = arcRadius(useArc);
        end

        function [density,gap] = ellipsoidSegment(center,radius,yaw,spread,shapes,normal,h,acceleration,margin)
            % Columns are endpoints. Both use exactly the same unit dual normal.
            validateattributes(normal,{'double'},{'real','finite','size',[2,1]});
            assert(isfinite(norm(normal)) && norm(normal)>0,'ellipsoidPcbf:normal','Supply a nonzero dual direction.');
            validateattributes(center,{'double'},{'finite','row','numel',2});
            validateattributes(radius,{'double'},{'real','finite','row','numel',2,'nonnegative'});
            validateattributes(yaw,{'double'},{'real','finite','size',[2,2]});
            validateattributes(spread,{'double'},{'real','finite','size',[2,2],'nonnegative'});
            validateattributes(acceleration,{'double'},{'real','finite','scalar','nonnegative'});
            validateattributes(h,{'double'},{'real','finite','scalar','positive'});
            n = normal/norm(normal);
            gap = n.'*[real(center);imag(center)]-radius;
            for m = 1:2
                gap(m) = gap(m)-predictiveSafetyGeometry.rotationSupport( ...
                    shapes(:,1),yaw(1,m),spread(1,m),n.') ...
                    -predictiveSafetyGeometry.rotationSupport( ...
                    shapes(:,2),yaw(2,m),spread(2,m),-n.');
            end
            density = max(0,margin-gap+acceleration*h^2/8);
        end

        function pose = targetPoseSet(target,errorSet,time)
            % One persistent NRMM family, propagated from its actual epoch.
            % Interval arc length uses monotonicity in initial speed and A,
            % including forward-only stopping. No future measurement reset.
            if isempty(errorSet)
                q=predictiveSafetyGeometry.predictTarget(target,time);pose=nrmmSet(q(1:3));return;
            end
            arc=predictiveSafetyGeometry.targetArcInterval(target,errorSet,time);
            pose=predictiveSafetyGeometry.targetArcSet(target,errorSet,arc);
        end

        function arc = targetArcInterval(target,errorSet,time)
            speed=max(0,target(4)+[-1,1]*errorSet.speedRadius);
            acceleration=target(5)+[-1,1]*errorSet.accelerationRadius;
            if isfield(errorSet,'speedInterval'),speed=errorSet.speedInterval(:).';end
            if isfield(errorSet,'accelerationInterval'),acceleration=errorSet.accelerationInterval(:).';end
            arc=zeros(1,2);
            for j=1:2
                duration=time;
                if acceleration(j)<0,duration=min(time,-speed(j)/acceleration(j));end
                arc(j)=speed(j)*duration+.5*acceleration(j)*duration^2;
            end
        end

        function pose = targetArcSet(target,errorSet,arc)
            % A spatial image of the SAME constant-curvature family. This
            % also represents every stopping location in an arc interval.
            assert(numel(arc)==2 && 0<=arc(1) && arc(1)<=arc(2));
            if isempty(errorSet)
                errorSet=struct('positionRadius',0,'courseRadius',0,'curvatureRadius',0,'sideslipRadius',0);
            end
            q=nrmmSet([target(1:2);target(3)+target(6);sin(target(6))/target(7);target(6)], ...
                diag([errorSet.positionRadius;errorSet.positionRadius;errorSet.courseRadius; ...
                    errorSet.curvatureRadius;errorSet.sideslipRadius]));
            if isfield(errorSet,'curvatureInterval')
                interval=errorSet.curvatureInterval;
                q(4)=nrmmSet(mean(interval),[zeros(1,3),diff(interval)/2,0]);
                % Curvature and body/course offset are the SAME constant
                % beta parameter, rather than two independent disturbances.
                q(5)=asin(target(7)*q(4));
            end
            % Arc uncertainty is independent of initial position. Give it
            % its own signed column; reusing column 1 would falsely link
            % travelled distance to the target's initial x-position error.
            s=nrmmSet(mean(arc),[zeros(1,size(q.generator,2)),diff(arc)/2]);half=q(4)*s/2;
            position=q(1:2)+s*sinc(half)*[cos(q(3)+half);sin(q(3)+half)];
            % Intersect the signed affine image with a direct trigonometric
            % range. The latter retains, for example, that an oncoming arc
            % initially travels backwards in x; a symmetric Taylor radius
            % can otherwise invent forward displacement at the same time.
            [kl,kh]=bounds(q(4));turn=[kl,kh].'*arc/2;
            turn=[min(turn,[],'all'),max(turn,[],'all')];
            maximum=max(abs(turn));minimum=max(0,max(turn(1),-turn(2)));
            sincRange=[-1,1];
            if maximum<=pi
                sincRange=[1,1];
                if maximum>0,sincRange(1)=sin(maximum)/maximum;end
                if minimum>0,sincRange(2)=sin(minimum)/minimum;end
            end
            amplitude=arc.'*sincRange;
            amplitude=[min(amplitude,[],'all'),max(amplitude,[],'all')];
            [cl,ch]=bounds(q(3));angle=[cl+turn(1),ch+turn(2)];
            lower=zeros(2,1);upper=lower;
            for coordinate=1:2
                phase=angle-(coordinate-1)*pi/2;
                if coordinate==1,values=cos(angle);else,values=sin(angle);end
                if ceil(phase(1)/(2*pi))<=floor(phase(2)/(2*pi)),values(end+1)=1;end
                if ceil((phase(1)-pi)/(2*pi))<=floor((phase(2)-pi)/(2*pi)),values(end+1)=-1;end
                product=amplitude.'*[min(values),max(values)];
                lower(coordinate)=target(coordinate)-errorSet.positionRadius+min(product,[],'all');
                upper(coordinate)=target(coordinate)+errorSet.positionRadius+max(product,[],'all');
            end
            guard=128*eps(max(1,max(abs([lower;upper]))));
            lower=lower-guard;upper=upper+guard;
            position=nrmmSet.intersectRange(position,lower,upper);
            pose=[position;q(3)+2*half-q(5)];
        end

        function acceleration=routeAcceleration(x,projection,model)
            % A course field converges to the path without prescribing waypoints or
            % an avoidance/return schedule. The existing initialization gains set its
            % lookahead, course response and speed recovery; no CLF row is introduced.
            cfg=model.cfg;p=cfg.nominalClf;speed=hypot(x(4),x(5));
            course=x(3)+atan2(x(5),x(4));
            error=atan2(sin(course-projection.heading),cos(course-projection.heading));
            lateral=projection.lateralPosition;
            referenceSpeed=hypot(model.nominalReference.state(4),model.nominalReference.state(5));
            lookahead=max(p.minimumLookaheadMeters,p.lookaheadSeconds*referenceSpeed);
            desired=-atan(lateral/lookahead);
            desiredRate=-lookahead/(lookahead^2+lateral^2)*speed*sin(error);
            courseError=atan2(sin(error-desired),cos(error-desired));
            curvature=model.nominalReference.curvature;
            courseRate=curvature*speed*cos(error)/max(1-curvature*lateral,.1) ...
                +desiredRate-p.courseGain*courseError;
            forward=[cos(course);sin(course)];normal=[-forward(2);forward(1)];
            acceleration=p.speedGain*(referenceSpeed-speed)*forward+speed*courseRate*normal;
        end

        function guide = avoidanceGuide(model,count,holds)
            if nargin<3,holds=ones(1,count);end
            [~,guide]=predictiveSafetyGeometry.avoidanceInputs(model,count,holds);
        end

        function c=fieldConfiguration(cfg)
            c=struct('solver',cfg.solver,'referenceSpeed',cfg.referenceSpeed,'controller',cfg.controller, ...
                'model',cfg.model,'vehicle',cfg.vehicle,'collision',cfg.collision,'planner',cfg.planner, ...
                'actuation',cfg.actuation,'roadLoad',cfg.roadLoad,'tire',cfg.tire, ...
                'nominalClf',cfg.nominalClf,'nonlinear',cfg.nonlinear, ...
                'outputFeedback',struct('steeringMaximum',cfg.outputFeedback.steeringMaximum, ...
                'clearanceMeters',cfg.outputFeedback.clearanceMeters));
        end

        function [inputs,guide] = avoidanceInputs(model,count,holds)
            % The field supplies the held controls for one initialization.
            % Request the second output to inspect the field trajectory.
            if nargin<3,holds=ones(1,count);end
            cfg=model.cfg;durations=holds*cfg.controller.sampleTime;
            time=[0,cumsum(holds)]*cfg.controller.sampleTime;
            target=predictiveSafetyGeometry.predictTarget(model.target,time);
            shape=[cfg.vehicle.length/2;cfg.vehicle.width/2;cfg.vehicle.rectangleOffset];
            generator=model.uncertainty.collisionGenerator;
            reserve=sum(vecnorm(generator(1:2,:),2,1));
            % Guide and optimizer must use the same persistent target family
            % whenever joint prediction is selected.
            holdTime=[0,durations];
            jointTarget=isfield(model.uncertainty,'jointPrediction') ...
                && (cfg.controller.jointAffinePrediction || cfg.controller.jointNonlinearPrediction);
            jointTarget=jointTarget || (~isempty(model.uncertainty.target) && isfield(model.uncertainty.target,'family'));
            if jointTarget
                holdTime=time;
            end
            starts=target;
            if ~isempty(model.uncertainty.target)
                starts=predictiveSafetyGeometry.predictTarget(model.target,max(0,time-holdTime));
            end
            [support,ball]=predictiveSafetyGeometry.targetSupportData(starts,model.uncertainty.target,holdTime);
            if isempty(ball)
                tube=predictiveSafetyGeometry.targetErrorTube(starts,model.uncertainty.target,holdTime);
            else
                tube=ball;
            end
            data=struct('target',target,'shape',shape,'reserve',reserve, ...
                'generator',generator,'egoYawRadius',sum(abs(generator(3,:))), ...
                'support',support,'targetYawRadius',tube.yawRadius);
            best=localVelocityObstacleRollout(model,data,durations,nargout>1);
            inputs=best.inputs;
            if nargout<2,return;end
            total=1;diagnostics=localCandidateSummary(best);
            conflict=best.gaps<=0;first=NaN;last=NaN;
            if any(conflict),first=time(find(conflict,1));last=time(find(conflict,1,'last'));end
            guide=best;
            guide.time=time;
            guide.target=target;
            guide.position=best.states(1:2,:);guide.velocity=zeros(2,size(best.states,2));
            for index=1:size(best.states,2)
                angle=best.states(3,index);rotation=[cos(angle),-sin(angle);sin(angle),cos(angle)];
                guide.velocity(:,index)=rotation*best.states(4:5,index);
            end
            guide.acceleration=[diff(guide.velocity,1,2)./durations,zeros(2,1)];
            % Record transverse excursion relative to the initial motion,
            % independently of the displacement to the cruise route.
            course=model.initialState(3)+atan2(model.initialState(5),model.initialState(4));
            lateral=[-sin(course);cos(course)];
            transverse=lateral.'*(guide.position-model.initialState(1:2));
            [~,furthest]=max(abs(transverse));
            % A displacement observed AFTER integration, not a turn command.
            guide.direction=transverse(furthest)*lateral;
            guide.candidateCount=total;guide.candidates=diagnostics;
            guide.conflictStartSeconds=first;guide.conflictEndSeconds=last;
            guide.minimumGap=min(best.gaps);guide.nominalMinimumGap=min(best.nominalGaps);
            guide.initialConflict=conflict(1);guide.robustCertificate=false;
        end

        function [acceleration,active] = wallGuidance(x,acceleration,model)
            % Perceived boundary guidance, with a parallel-wall fallback.
            % The fallback clips transverse acceleration and anticipates outward speed.
            % Exact realization would enforce second-order wall inequalities;
            % Fiala tracking and optimized commands still need replay validation.
            if isfield(model.road,'boundaryObservation')
                [acceleration,active]=predictiveSafetyGeometry.roadBoundaryGuidance(x,acceleration,model);return;
            end
            width=model.cfg.planner.guideHalfWidthMeters;active=false;
            if isinf(width),return;end
            projection=predictiveSafetyGeometry.project(x(1:2),model.lane);
            tangent=[cos(projection.heading);sin(projection.heading)];normal=[-tangent(2);tangent(1)];
            rotation=[cos(x(3)),-sin(x(3));sin(x(3)),cos(x(3))];velocity=rotation*x(4:5);
            along=tangent.'*velocity;across=normal.'*velocity;e=projection.lateralPosition;
            frame=predictiveSafetyGeometry.roadFrame(model.lane,model.road);curvature=frame(4);
            feedforward=curvature*along^2/max(1-curvature*e,.1);
            rate=model.cfg.planner.wallRate;
            center=feedforward-2*rate*across-rate^2*e;
            requested=normal.'*acceleration;
            limited=min(center+rate^2*width,max(center-rate^2*width,requested));
            acceleration=acceleration+(limited-requested)*normal;
            active=limited~=requested;
        end

        function [acceleration,active,info] = roadBoundaryGuidance(x,preferred,model)
            % Local signed distance to the observed road boundary UNION.
            % A chain's left side is only a local orientation, not a global
            % halfspace containing every drivable component. Query the
            % nearest boundary at the footprint points instead of requiring
            % membership on the left of every chain (separate carriageways
            % and islands otherwise impose contradictory conditions).
            % Range-cut ends retain their tangent continuation. No unobserved
            % map geometry or hard controller road constraint is introduced.
            acceleration=preferred;active=false;
            info=struct('normal',zeros(0,2),'lower',zeros(0,1),'distance',zeros(0,1), ...
                'compatible',true,'maximumDeficit',0);
            if ~isfield(model.road,'boundaryObservation'),return;end
            chains=model.road.boundaryObservation.chains;
            if isempty(chains),return;end
            rows=zeros(5*numel(chains),2);lower=zeros(size(rows,1),1);
            distances=zeros(size(lower));count=0;
            rotation=[cos(x(3)),-sin(x(3));sin(x(3)),cos(x(3))];velocity=rotation*x(4:5);
            cfg=model.cfg;shape=cfg.vehicle.rectangleOffset+[cfg.vehicle.length/2;cfg.vehicle.width/2].*[1,1,-1,-1;1,-1,1,-1];
            vertices=rotation*shape;rate=cfg.planner.wallRate;
            queries=x(1:2)+[zeros(2,1),vertices];
            for point=1:size(queries,2)
                values=zeros(numel(chains),1);normals=zeros(2,numel(chains));hessians=zeros(2,2,numel(chains));
                for j=1:numel(chains)
                    [values(j),normals(:,j),hessians(:,:,j)]=localBoundaryDistance(queries(:,point),chains(j));
                end
                nearest=min(abs(values));
                % Retain all ties at medial axes; no arbitrary side choice.
                selected=find(abs(values)<=nearest+1e-9*max(1,nearest));
                for j=selected.'
                    normal=normals(:,j);hessian=hessians(:,:,j);
                    count=count+1;rows(count,:)=normal.';distances(count)=values(j);
                    lower(count)=-velocity.'*hessian*velocity-2*rate*(normal.'*velocity)-rate^2*values(j);
                end
            end
            rows=rows(1:count,:);lower=lower(1:count);distances=distances(1:count);
            [acceleration,compatible]=localAccelerationProjection(preferred,rows,lower);
            active=norm(acceleration-preferred)>1e-10;
            info.normal=rows;info.lower=lower;info.distance=distances;
            info.compatible=compatible;info.maximumDeficit=max([0;lower-rows*acceleration]);
        end

        function [input,next,active] = boundaryReferenceInput(x,input,previous,model)
            % Modify a warm/nominal seed only, never an optimized command.
            active=false;cfg=model.cfg;
            if isfield(model.road,'boundaryObservation')
                derivative=nonlinearBicycleModel.derivative(x,input,cfg);
                rotation=[cos(x(3)),-sin(x(3));sin(x(3)),cos(x(3))];
                preferred=rotation*[derivative(4)-x(6)*x(5);derivative(5)+x(6)*x(4)];
                [acceleration,active]=predictiveSafetyGeometry.roadBoundaryGuidance(x,preferred,model);
                if active,input=nonlinearBicycleModel.accelerationGuidance(x,acceleration,previous,cfg);end
            end
            if nargout>1,next=nonlinearBicycleModel.sample(x,input,cfg);end
        end

        function [acceleration,field] = velocityObstacleField(x,target,cfg,preferred,inflation,velocityOffsets)
            % Nearest relative velocity outside the frozen footprint cone.
            tau=cfg.planner.velocityResponseSeconds;
            E=[cos(x(3)),-sin(x(3));sin(x(3)),cos(x(3))];
            T=[cos(target(3)),-sin(target(3));sin(target(3)),cos(target(3))];
            J=[0,-1;1,0];
            armE=E*cfg.vehicle.rectangleOffset;armT=T*target(10:11);
            w=E*x(4:5)+x(6)*J*armE-target(4)*predictiveSafetyGeometry.direction(target(3)+target(6)) ...
                -target(4)*sin(target(6))/target(7)*J*armT;
            desired=w+tau*preferred;
            center=x(1:2)+armE-target(1:2)-armT;
            half=[cfg.vehicle.length;cfg.vehicle.width]/2;
            margin=cfg.outputFeedback.clearanceMeters+inflation;
            signs=[1,1,-1,-1;1,-1,1,-1];
            e=E*(half.*signs);t=T*(target(8:9).*signs);
            if isempty(velocityOffsets) && target(4)*sin(target(6))~=0
                velocityOffsets=(target(4)*sin(target(6))/target(7))*J*t;
            end
            chosen=desired;interior=false;
            axes=[E,T];
            support=half.'*abs(E.'*axes)+target(8:9).'*abs(T.'*axes);
            if max(abs(center.'*axes)-support)<=margin
                [gap,n]=localSignedNormal(center,half,target(8:9),x(3),target(3));
                if gap<=margin
                    interior=true;
                    chosen=desired+max(0,(margin-gap)/tau-n.'*desired)*n;
                end
            end
            if ~interior && (any(desired) || ~isempty(velocityOffsets))
                rays=reshape(reshape(t,2,4,1)-reshape(e,2,1,4),2,16)-center;
                axis=atan2(-center(2),-center(1));
                angles=atan2(rays(2,:),rays(1,:))-axis;
                angles=atan2(sin(angles),cos(angles));
                spread=asin(min(1,margin./max(realmin,vecnorm(rays))));
                lo=axis+min(angles-spread);hi=axis+max(angles+spread);
                normals=[sin(lo),-sin(hi);-cos(lo),cos(hi)];
                if ~isempty(velocityOffsets)
                    edges=velocityOffsets(:,[2,3])-velocityOffsets(:,1);
                    caps=[-edges(2,:);edges(1,:)];
                    caps=[caps,-caps];lengths=vecnorm(caps);
                    caps=caps(:,lengths>eps)./lengths(lengths>eps);
                    tangent=[cos([lo,hi]);sin([lo,hi])];
                    normals=[normals,caps(:,all(tangent.'*caps<=16*eps,1))];
                    bounds=max(normals.'*velocityOffsets,[],2);
                else
                    bounds=zeros(size(normals,2),1);
                end
                correction=bounds-normals.'*desired;
                [smallest,k]=min(correction);
                if smallest>0
                    chosen=desired+smallest*normals(:,k);
                    tied=abs(correction-smallest)<=16*eps(max(1,norm(desired)));
                    if any(normals(:,k).'*normals(:,tied)<1-32*eps)
                        % The bisector of the two extreme tied normals also
                        % belongs to the polar cone. Its opening half-plane
                        % gives a reflection-equivariant command at a tie.
                        tiedNormals=normals(:,tied);
                        angle=atan2(tiedNormals(2,:),tiedNormals(1,:))-axis-pi;
                        angle=atan2(sin(angle),cos(angle));
                        middle=axis+pi+(min(angle)+max(angle))/2;
                        n=[cos(middle);sin(middle)];bound=0;
                        if ~isempty(velocityOffsets),bound=max(n.'*velocityOffsets);end
                        chosen=desired+max(0,bound-n.'*desired)*n;
                    end
                end
            end
            acceleration=preferred+(chosen-desired)/tau;
            if nargout>1
                field=struct('active',any(chosen~=desired),'relativeVelocity',w,'desired',desired, ...
                    'projected',chosen,'relativeCenter',center);
            end
        end

        function [gap,normal]=congruentClearance(delta,angleE,angleT,half)
            % Fold the centered Minkowski difference into its first quadrant.
            angle=mod(angleE-angleT+pi/2,pi)-pi/2;
            theta=angleT+angle/2;R=[cos(theta),-sin(theta);sin(theta),cos(theta)];
            local=R.'*delta;point=abs(local);c=cos(angle/2);s=abs(sin(angle/2));
            Q=2*c*half;P=[Q(1)+2*half(2)*s;0];S=[0;Q(2)+2*half(1)*s];
            [d1,z1]=localPointSegment(point,P,Q);[d2,z2]=localPointSegment(point,Q,S);
            if d1<=d2,dist=d1;z=z1;face=[c;s];else,dist=d2;z=z2;face=[s;c];end
            side=1;if max([c,s;s,c]*(point-Q))<0,side=-1;end
            gap=side*dist;
            if nargout>1
                if dist>0,face=side*(point-z)/dist;end
                parity=sign(local);parity(parity==0)=1;
                normal=R*(parity.*face);
            end
        end

        function [support,inflation,byCorner] = rotationSupport(shape,yaw,yawRadius,normal)
            % Exact directional support of a rectangle over a yaw interval.
            % Each offset vertex contributes a*cos(delta)+b*sin(delta).
            % Its maximum is at an endpoint or its interior angular maximum.
            % Includes reference-point offsets, wrapped angles and full yaw
            % uncertainty; normal rows need not be normalized.
            rotation=[cos(yaw),-sin(yaw);sin(yaw),cos(yaw)];
            vertices=rotation*(shape(3:4)+shape(1:2).*[-1,1,1,-1;-1,-1,1,1]);
            a=normal*vertices;nominal=max(a,[],2);
            radius=min(pi,yawRadius);
            if radius==0,support=nominal;inflation=zeros(size(nominal));byCorner=a;return;end
            b=normal*[-vertices(2,:);vertices(1,:)];
            values=a*cos(radius)+abs(b)*sin(radius);
            interior=abs(atan2(b,a))<=radius;
            magnitude=hypot(a,b);values(interior)=magnitude(interior);
            byCorner=max(a,values);
            support=max(byCorner,[],2);
            inflation=max(0,support-nominal);
        end

        function [q,uncertainty,memory,info] = reconcileTarget(q,prior,uncertainty,memory,time)
            % The observer point and a nominal predictor need not coincide.
            % Intersect the declared constant-A/constant-curvature intervals
            % across samples. Propagate the speed interval with that family.
            % Center the predictor on the CURRENT observer point, projected
            % into the intersected parameter intervals. Keeping an old point
            % merely because it remains possible delays observed acceleration
            % and unnecessarily enlarges position/course balls. This is a
            % box/ball outer enclosure,
            % not a nonlinear cross-horizon recursive-safety certificate.
            info=struct('available',false,'reason',"observerSetUnavailable", ...
                'observed',q,'nominal',q,'parameterIntersection',false,'courseIntersection',false);
            if isempty(q) || ~isfield(uncertainty,'predictionSet')
                memory=[];return;
            end
            set=uncertainty.predictionSet;
            acceleration=set.accelerationInterval;curvature=set.curvatureInterval;speed=set.speedInterval;
            reused=~isempty(memory) && ~isempty(prior);
            if reused
                elapsed=time-memory.time;
                assert(elapsed>=0,'collisionAvoidanceController:invalidTargetPredictionTime', ...
                    'A target enclosure cannot be propagated backward.');
                propagatedAcceleration=memory.accelerationInterval;
                mayStop=memory.speedInterval(1)+elapsed*propagatedAcceleration(1)<=0 ...
                    && propagatedAcceleration(1)<=0;
                allStop=memory.speedInterval(2)+elapsed*propagatedAcceleration(2)<=0 ...
                    && propagatedAcceleration(2)<=0;
                if allStop
                    propagatedAcceleration(:)=0;
                elseif mayStop
                    % predictTarget resets A to zero on the stopped branch.
                    % Retain both branches in the interval hull when only
                    % some members have stopped; this does not invent a
                    % change of the moving target's constant acceleration.
                    propagatedAcceleration(2)=max(0,propagatedAcceleration(2));
                end
                acceleration=localIntervalIntersection(acceleration,propagatedAcceleration);
                curvature=localIntervalIntersection(curvature,memory.curvatureInterval);
                startAcceleration=acceleration;
                if mayStop,startAcceleration=memory.accelerationInterval;end
                propagated=max(0,memory.speedInterval+elapsed*startAcceleration);
                speed=localIntervalIntersection(speed,propagated);
            end
            observed=q;preferred=q;
            relativeCourse=set.courseCenter+[-1;1]*set.courseRadius;
            q(4)=min(speed(2),max(speed(1),preferred(4)));
            q(5)=min(acceleration(2),max(acceleration(1),preferred(5)));
            kappa=min(curvature(2),max(curvature(1),sin(preferred(6))/preferred(7)));
            q(6)=asin(kappa*q(7));
            center=mean(relativeCourse);
            measured=center+atan2(sin(set.courseCenter-center),cos(set.courseCenter-center));
            selected=min(relativeCourse(2),max(relativeCourse(1),measured));
            q(3)=set.referenceEgoPose(3)+selected-q(6);
            offset=preferred(1:2)-observed(1:2);distance=norm(offset);
            if distance>set.positionRadius,offset=offset*(set.positionRadius/distance);end
            q(1:2)=observed(1:2)+offset;
            uncertainty.target=struct('positionRadius',set.positionRadius+norm(offset), ...
                'courseRadius',min(pi,max(abs(relativeCourse-selected))), ...
                'speedRadius',max(abs(speed-q(4))), ...
                'accelerationRadius',max(abs(acceleration-q(5))), ...
                'curvatureRadius',max(abs(curvature-kappa)), ...
                'sideslipRadius',max(abs(asin(curvature*q(7))-q(6))), ...
                'speedInterval',speed,'accelerationInterval',acceleration,'curvatureInterval',curvature);
            memory=struct('time',time,'speedInterval',speed, ...
                'accelerationInterval',acceleration,'curvatureInterval',curvature, ...
                'relativeCourseInterval',relativeCourse);
            info.available=true;info.reason="observerEnclosureContinuation";
            info.nominal=q;info.parameterIntersection=reused;
        end

        function generator = egoErrorGenerator(state,uncertainty)
            % Evaluate the published measurement geometry at this nominal
            % velocity. Primitive sensor/residual budgets are retained;
            % only the rotation sensitivity and its remainder change.
            % This is a scheduled observer contract, not a certificate that
            % unknown future innovations obey the present residual budget.
            generator=uncertainty.egoGenerator;
            if ~isfield(uncertainty,'velocityGeometry'),return;end
            geometry=uncertainty.velocityGeometry;
            if size(generator,2)~=8,return;end
            velocity=state(4:5);
            residual=abs(geometry.measurementOffset);
            generator(4:5,:)=0;
            generator(4:5,3)=[velocity(2);-velocity(1)]*geometry.yawRadius;
            generator(4:5,4:5)=geometry.noiseRadius*eye(2);
            % Future residual signs are unknown. Bound the rotation of
            % their entire box, rather than reusing the present signed
            % residual as a fictitious future measurement.
            remainder=norm(velocity)*geometry.yawRadius^2/2 ...
                +norm(residual)*min(geometry.yawRadius,2);
            generator(4:5,6:7)=diag(residual+remainder);
        end

        function tube = targetErrorTube(q,errorSet,time)
            % Exact analytic enclosure of constant-A, constant-beta paths.
            % Split the arc-length endpoint error from the course/curvature
            % error on the nominal arc. No future observer decay is assumed.
            % Braking that ends at rest keeps the arc-length error bound:
            % the speed max(0, V + A t) is 1-Lipschitz in (V, A t) for
            % targets that travel forward (targetArc).
            % q may hold one column per time (each time from its own start).
            time=reshape(time,1,[]);
            tube=struct('positionRadius',zeros(size(time)),'yawRadius',zeros(size(time)), ...
                'courseRadius',zeros(size(time)),'speedRadius',zeros(size(time)));
            if isempty(errorSet),return;end
            arc=predictiveSafetyGeometry.targetArc(q,time);
            arcError=errorSet.speedRadius*abs(time)+.5*errorSet.accelerationRadius*time.^2;
            curvature=abs(sin(q(6,:))./q(7,:));
            tube.positionRadius=errorSet.positionRadius+arcError+abs(arc)*errorSet.courseRadius ...
                +.5*arc.^2*errorSet.curvatureRadius;
            tube.courseRadius=min(pi,errorSet.courseRadius+abs(arc)*errorSet.curvatureRadius ...
                +(curvature+errorSet.curvatureRadius).*arcError);
            tube.yawRadius=min(pi,tube.courseRadius+errorSet.sideslipRadius);
            tube.speedRadius=errorSet.speedRadius+errorSet.accelerationRadius*abs(time);
            if isfield(errorSet,'family')
                image=nrmmMotionImage(errorSet.family,errorSet.familyTime, ...
                    errorSet.familyTime+time,errorSet.familyYawRadius);
                half=sin(q(6,:))./q(7,:).*arc/2;
                scale=ones(size(half));active=half~=0;scale(active)=sin(half(active))./half(active);
                displacement=(arc.*scale).*predictiveSafetyGeometry.direction(q(3,:)+q(6,:)+half);
                cells=size(errorSet.family.lower,2);
                extent=max(abs(reshape(image.lower,2,cells,[])-reshape(displacement,2,1,[])), ...
                    abs(reshape(image.upper,2,cells,[])-reshape(displacement,2,1,[])));
                radius=reshape(max(sqrt(sum(extent.^2,1)),[],2),1,[]);
                tube.positionRadius=min(tube.positionRadius,errorSet.positionRadius+radius);
            end
        end

        function support = targetDirectionalSupport(q,errorSet,time,normal)
            % Upper support of the complete constant-NRMM target family.
            normal=normal(:);magnitude=norm(normal);angle=atan2(normal(2),normal(1));
            signs=[-1,1,1,-1;-1,-1,1,1];vertices=q(10:11)+q(8:9).*signs;
            if isempty(errorSet)
                pose=predictiveSafetyGeometry.predictTarget(q,time);
                support=normal.'*pose(1:2)+max(magnitude*vecnorm(vertices).* ...
                    cos(pose(3)+atan2(vertices(2,:),vertices(1,:))-angle));return;
            end
            arc=predictiveSafetyGeometry.targetArcInterval(q,errorSet,time);
            curve=sin(q(6))/q(7)+[-1,1]*errorSet.curvatureRadius;
            if isfield(errorSet,'curvatureInterval'),curve=errorSet.curvatureInterval(:).';end
            course=q(3)+q(6)+[-1,1]*errorSet.courseRadius;
            kl=curve(1);kh=curve(2);sl=arc(1);sh=arc(2);
            cl=course(1);ch=course(2);
            product=[kl.*sl,kl.*sh,kh.*sl,kh.*sh]/2;
            hl=min(product,[],2);hh=max(product,[],2);
            far=max(abs([hl,hh]),[],2);near=max(0,max(hl,-hh));
            sincLow=-ones(size(far));sincHigh=ones(size(far));inside=far<=pi;
            sincLow(inside)=1;nonzero=inside & far>0;sincLow(nonzero)=sin(far(nonzero))./far(nonzero);
            nonzero=inside & near>0;sincHigh(nonzero)=sin(near(nonzero))./near(nonzero);
            product=[sl.*sincLow,sl.*sincHigh,sh.*sincLow,sh.*sincHigh];
            al=min(product,[],2);ah=max(product,[],2);
            [lo,hi]=localCosRange(cl+hl-angle,ch+hh-angle);
            displacement=max([al.*lo,al.*hi,ah.*lo,ah.*hi],[],2);
            if isfield(errorSet,'curvatureInterval')
                betaLow=asin(max(-1,min(1,q(7)*kl)));betaHigh=asin(max(-1,min(1,q(7)*kh)));
            else
                betaLow=q(6)-errorSet.sideslipRadius;betaHigh=q(6)+errorSet.sideslipRadius;
            end
            yawLow=cl+2*hl-betaHigh;yawHigh=ch+2*hh-betaLow;
            vertexUpper=-Inf(size(displacement));
            for k=1:4
                offset=atan2(vertices(2,k),vertices(1,k))-angle;
                [~,hi]=localCosRange(yawLow+offset,yawHigh+offset);
                vertexUpper=max(vertexUpper,norm(vertices(:,k))*hi);
            end
            support=normal.'*q(1:2)+magnitude*(errorSet.positionRadius+max(displacement+vertexUpper));
            if isfield(errorSet,'family')
                image=nrmmMotionImage(errorSet.family,errorSet.familyTime, ...
                    errorSet.familyTime+time,errorSet.familyYawRadius);
                position=sum(max(normal.*image.lower,normal.*image.upper),1);
                yawLow=image.courseLower-asin(max(-1,min(1,q(7)*image.curvatureUpper)));
                yawHigh=image.courseUpper-asin(max(-1,min(1,q(7)*image.curvatureLower)));
                footprint=-Inf(size(position));
                for k=1:4
                    offset=atan2(vertices(2,k),vertices(1,k))-angle;
                    [~,hi]=localCosRange(yawLow+offset,yawHigh+offset);
                    footprint=max(footprint,magnitude*norm(vertices(:,k))*hi);
                end
                conditioned=normal.'*q(1:2)+magnitude*errorSet.positionRadius+max(position+footprint);
                support=min(support,conditioned);
            end
            support=support+256*eps(max(1,abs(support)));
        end

        function [data,ball] = targetSupportData(q,errorSet,time)
            % Batch the parameter-family support coefficients once per frame.
            time=reshape(time,1,[]);count=numel(time);
            data=struct('positionRadius',0,'direction',zeros(2,count),'arcError',zeros(1,count), ...
                'courseDerivative',zeros(2,count),'curvatureDerivative',zeros(2,count), ...
                'courseRadius',0,'curvatureRadius',0,'remainder',zeros(1,count),'ballRadius',zeros(1,count));
            ball=[];if isempty(errorSet),return;end
            arc=predictiveSafetyGeometry.targetArc(q,time);kappa=sin(q(6,:))./q(7,:);
            ds=errorSet.speedRadius*abs(time)+.5*errorSet.accelerationRadius*time.^2;
            dg=errorSet.courseRadius;dk=errorSet.curvatureRadius;
            course=q(3,:)+q(6,:);theta=course+kappa.*arc;
            half=kappa.*arc/2;scale=ones(size(half));nonzero=half~=0;
            scale(nonzero)=sin(half(nonzero))./half(nonzero);
            displacement=(arc.*scale).*predictiveSafetyGeometry.direction(course+half);
            a=kappa.*arc;small=abs(a)<1e-3;
            realPart=-a/3+a.^3/30-a.^5/840;
            imaginaryPart=.5-a.^2/8+a.^4/144-a.^6/5760;
            curvatureDerivative=arc.^2.*[cos(course).*realPart-sin(course).*imaginaryPart; ...
                sin(course).*realPart+cos(course).*imaginaryPart];
            large=~small;denominator=kappa;
            if isscalar(denominator),denominator=repmat(denominator,1,count);end
            if any(large)
                curvatureDerivative(:,large)=(arc(large).*predictiveSafetyGeometry.direction(theta(large)) ...
                    -displacement(:,large))./denominator(large);
            end
            seriesPadding=zeros(1,count);seriesPadding(small)=abs(arc(small)).^2.*abs(a(small)).^7/45360;
            length=abs(arc);
            remainder=.5*length*dg^2+.5*length.^2*dg*dk+length.^3*dk^2/6 ...
                +ds.*(dg+length*dk)+.5*(abs(kappa)+dk).*ds.^2+dk*seriesPadding;
            ball=predictiveSafetyGeometry.targetErrorTube(q,errorSet,time);
            data.positionRadius=errorSet.positionRadius;
            data.direction=predictiveSafetyGeometry.direction(theta);data.arcError=ds;
            data.courseDerivative=[-displacement(2,:);displacement(1,:)];
            data.curvatureDerivative=curvatureDerivative;
            data.courseRadius=dg;data.curvatureRadius=dk;
            data.remainder=remainder;data.ballRadius=ball.positionRadius;
        end

        function support = targetSupportFromData(data,index,normal)
            magnitude=vecnorm(normal,2,2);
            support=data.positionRadius*magnitude ...
                +abs(normal*data.direction(:,index))*data.arcError(index) ...
                +abs(normal*data.courseDerivative(:,index))*data.courseRadius ...
                +abs(normal*data.curvatureDerivative(:,index))*data.curvatureRadius ...
                +magnitude*data.remainder(index);
            support=min(support,magnitude*data.ballRadius(index));
        end

        function q = target(observation,raw,~)
            % q = [X;Y;psi;V;A;beta;lr;halfLength;halfWidth;offsetX;offsetY].
            % V is signed tangential velocity; A and beta remain constant.
            q=zeros(11,0);if isempty(observation),return;end
            headingKnown=false;
            for name=["targetYawInertial","targetHeadingInertial","targetYawRelative", ...
                    "targetYawAngle","targetYaw","yawAngle","yaw","heading","relativeYaw","relativeHeading"]
                headingKnown=headingKnown || (isfield(raw,name) && ~isempty(raw.(name)));
            end
            if ~headingKnown
                error('collisionAvoidanceController:missingBodyHeading', ...
                    'A rotating target rectangle requires an explicit body heading, separate from its velocity course.');
            end
            speed=norm(observation.velocity);beta=0;
            if speed>0,beta=atan2(sin(atan2(observation.velocity(2),observation.velocity(1))-observation.yaw), ...
                    cos(atan2(observation.velocity(2),observation.velocity(1))-observation.yaw));end
            if abs(beta)>pi/2,beta=beta-sign(beta)*pi;end
            offset=zeros(2,1);
            if isfield(raw,'targetRectangleOffset'),offset=raw.targetRectangleOffset;end
            validateattributes(offset,{'double'},{'size',[2,1],'real','finite'});
            if isfield(raw,'targetSideslip') && ~isempty(raw.targetSideslip)
                beta=raw.targetSideslip;
            end
            validateattributes(beta,{'double'},{'scalar','real','finite','>',-pi/2,'<',pi/2});
            tangent=predictiveSafetyGeometry.direction(observation.yaw+beta);
            speed=tangent.'*observation.velocity;
            if norm(observation.velocity-speed*tangent)>1e-10*max(1,abs(speed))
                error('collisionAvoidanceController:inconsistentTargetMotion','Velocity direction and supplied sideslip disagree.');
            end
            acceleration=observation.tangentialAcceleration;
            if isempty(acceleration),acceleration=tangent.'*observation.acceleration;end
            q=[observation.position;observation.yaw;speed;acceleration;beta;observation.rearAxleDistance; ...
                observation.length/2;observation.width/2;offset];
        end

        function [gap,gradient]=jointWitnessGap(x,target,fresh,shape,n,tube,nodes)
            % Recheck the inherited dual direction on the current enclosures. Each
            % source bounds the same target, so its smaller upper support suffices.
            n=n./vecnorm(n);e=[cos(x(3,:));sin(x(3,:))];side=[-e(2,:);e(1,:)];
            along=sum(n.*e,1);across=sum(n.*side,1);
            arm=e.*(shape(3)-shape(1)*sign(along))+side.*(shape(4)-shape(2)*sign(across));
            ego=sum(n.*(x(1:2,:)+arm),1);gradient=[n;n(2,:).*arm(1,:)-n(1,:).*arm(2,:)];
            support=min(upper(target),upper(fresh));
            gap=ego-support;
            if ~isempty(tube)
                gap=gap-tube.poseDisk(nodes);
                if iscell(tube.translation)
                    for k=1:numel(nodes)
                        gap(k)=gap(k)-sum(abs(n(:,k).'*tube.translation{nodes(k)}));
                    end
                else
                    support=pagemtimes(reshape(n,1,2,[]),tube.translation(:,:,nodes));
                    gap=gap-reshape(sum(abs(support),2),1,[]);
                end
            end
            function value=upper(q)
                c=cos(q(3,:));s=sin(q(3,:));a=c.*n(1,:)+s.*n(2,:);b=c.*n(2,:)-s.*n(1,:);
                value=sum(n.*q(1:2,:),1)+a.*q(10,:)+b.*q(11,:)+abs(a).*q(8,:)+abs(b).*q(9,:);
            end
        end

        function [box,compatible]=restrictFootprints(previous,current,keepPreviousOrigin)
            % Intersect supports on both axes of each inherited rectangle.
            % The result contains the physical intersection and lies in the
            % old rectangle. The caller can retain the inherited origin as well.
            d=current(1:2,:)-previous(1:2,:);
            c=cos(previous(3,:));s=sin(previous(3,:));
            shift=[c.*d(1,:)+s.*d(2,:);-s.*d(1,:)+c.*d(2,:)];
            angle=current(3,:)-previous(3,:);c=cos(angle);s=sin(angle);
            offset=current(10:11,:);half=current(8:9,:);
            center=shift+[c.*offset(1,:)-s.*offset(2,:);s.*offset(1,:)+c.*offset(2,:)];
            extent=[abs(c).*half(1,:)+abs(s).*half(2,:);abs(s).*half(1,:)+abs(c).*half(2,:)];
            pad=64*eps(max([ones(1,size(d,2));abs(previous(1:2,:));abs(current(1:2,:));abs(center)+extent],[],1));
            lo=max(previous(10:11,:)-previous(8:9,:),center-extent-pad);
            hi=min(previous(10:11,:)+previous(8:9,:),center+extent+pad);
            compatible=all(lo<=hi,'all');
            if nargin>2 && keepPreviousOrigin
                box=previous;
                box(10:11,:)=(hi+lo)/2;
            else
                box=current;
                box(3,:)=previous(3,:);
                box(10:11,:)=(hi+lo)/2-shift;
            end
            box(8:9,:)=(hi-lo)/2;
        end

        function [arcLow,arcHigh,vLow,vHigh]=clockBounds(root,limits,motion,time)
            slow=root;fast=root;
            slow(4:5)=[motion.speed(1);limits(1,1)];fast(4:5)=[motion.speed(2);limits(2,1)];
            [arcLow,vLow]=predictiveSafetyGeometry.targetArc(slow,time);
            [arcHigh,vHigh]=predictiveSafetyGeometry.targetArc(fast,time);
            if motion.speed(1)==0,arcLow(:)=0;vLow(:)=0;end
            if motion.speed(2)==0,arcHigh(:)=0;vHigh(:)=0;end
            if ~isfield(motion,'clock') || isempty(motion.clock),return;end
            v=max(0,motion.clock(1,:)).';a=motion.clock(2,:).';
            duration=repmat(time,numel(v),1);
            brake=a<0;
            if any(brake),duration(brake,:)=min(duration(brake,:),-v(brake)./a(brake));end
            % The integral of positive-part affine speed is convex in (V,A).
            % Its maximum is attained at a vertex; its untruncated integral
            % is an affine lower bound, also on arcs ending at a stop.
            upper=max(v.*duration+a.*duration.^2/2,[],1);
            lower=min(motion.clock(1,:).'*time+a*(time.^2/2),[],1);
            speed=motion.clock(1,:).'+a*time;
            guard=128*eps(max([ones(size(time));upper;max(abs(speed),[],1)],[],1)).*(1+time);
            arcHigh=min(arcHigh,upper+guard);arcLow=max(arcLow,max(0,lower-guard));
            vLow=max(vLow,max(0,min(speed,[],1)-guard));
            vHigh=min(vHigh,max(0,max(speed,[],1))+guard);
        end

        function [box,centers,clock] = targetMotionEnvelope(root,limits,time,nominal,domain,initialMotion)
            % Enclose the continuous constant-A, constant-beta footprint in
            % axes centered on the possible body headings at each node.
            time=reshape(time,1,[]);
            pointForecast=isempty(limits) && nargin<6;
            if isempty(limits),limits=repmat(root(5:6).',2,1);end
            if nargin<6
                initialMotion=struct('speed',[root(4);root(4)],'headingRadius',0,'courseOffsets',limits(:,2));
            end
            % Keep the raw clock separate from the geometric domain tightening.
            % The terminal speed bounds and arc supports use this same clock.
            if nargout>2
                [arcLow,arcHigh,vLow,vHigh]=predictiveSafetyGeometry.clockBounds(root,limits,initialMotion,time);
                clock=[arcLow;arcHigh;vLow;vHigh];
            end
            originRadius=0;
            if isfield(initialMotion,'positionRadius'),originRadius=initialMotion.positionRadius;end
            centerPadding=originRadius*[-1;1;-1;1];
            if initialMotion.speed(2)==0 && initialMotion.headingRadius==0
                box=repmat(root,1,numel(time));centers=repmat(centerPadding,1,numel(time));return
            end
            if nargin<4 || isempty(nominal),nominal=predictiveSafetyGeometry.predictTarget(root,time);end
            box=nominal;
            centers=zeros(4,numel(time));
            if pointForecast,return;end
            if nargout<3
                [arcLow,arcHigh]=predictiveSafetyGeometry.clockBounds(root,limits,initialMotion,time);
            end
            curvature=sin(limits(:,2))/root(7);
            if nargin>=5 && isstruct(domain) && isfield(domain,'yawRateMaximum')
                % On a persistent-curvature arc, |kappa|*V is the physical
                % yaw rate. Bound distance traveled before constructing its
                % Cartesian image, including times far beyond the handoff.
                speedLimit=Inf;
                if isfield(domain,'speedMaximum'),speedLimit=domain.speedMaximum;end
                if prod(curvature)>0
                    speedLimit=min(speedLimit,domain.yawRateMaximum/min(abs(curvature)));
                end
                if isfinite(speedLimit),arcHigh=min(arcHigh,speedLimit*time);end
                arcLow=min(arcLow,arcHigh);
            end
            turns=[curvature(1)*arcLow;curvature(1)*arcHigh;curvature(2)*arcLow;curvature(2)*arcHigh];
            halfLow=min(turns,[],1)/2;halfHigh=max(turns,[],1)/2;
            if nargin>=5 && isstruct(domain) && isfield(domain,'yawRateMaximum')
                halfTurnLimit=domain.yawRateMaximum*time/2;
                halfLow=max(-halfTurnLimit,min(halfTurnLimit,halfLow));
                halfHigh=max(-halfTurnLimit,min(halfTurnLimit,halfHigh));
            end
            far=max(abs(halfLow),abs(halfHigh));near=max(0,max(halfLow,-halfHigh));
            sincLow=-ones(size(time));sincHigh=ones(size(time));
            short=far<=pi;sincLow(short)=1;
            use=short & far>0;sincLow(use)=sin(far(use))./far(use);
            use=short & near>0;sincHigh(use)=sin(near(use))./near(use);
            products=[arcLow.*sincLow;arcHigh.*sincLow;arcLow.*sincHigh;arcHigh.*sincHigh];
            chordLow=min(products,[],1);chordHigh=max(products,[],1);
            % On a turning interval the chord is also 2*sin(half turn)/curvature.
            % This bounds its radius through arbitrarily many revolutions.
            if any(~short) && curvature(1)*curvature(2)>0 && min(abs(curvature))>eps
                [low,high]=localCosRange(halfLow-pi/2,halfHigh-pi/2);
                chords=2*[low/curvature(1);low/curvature(2);high/curvature(1);high/curvature(2)];
                % At small curvature the sinc form avoids cancellation.
                use=far>pi;
                chordLow(use)=max(chordLow(use),min(chords(:,use),[],1));
                chordHigh(use)=min(chordHigh(use),max(chords(:,use),[],1));
            end
            midHeading=halfLow+halfHigh;
            box(3,:)=root(3)+midHeading;
            headingRadius=initialMotion.headingRadius;
            courseLo=initialMotion.courseOffsets(1);courseHi=initialMotion.courseOffsets(2);
            courseLow=courseLo+halfLow-midHeading;courseHigh=courseHi+halfHigh-midHeading;
            yawLow=2*halfLow-midHeading-headingRadius;yawHigh=2*halfHigh-midHeading+headingRadius;
            vertices=root(10:11)+root(8:9).*[-1,1,1,-1;-1,-1,1,1];
            vertexAngles=atan2(vertices(2,:),vertices(1,:)).';
            radii=vecnorm(vertices).';
            axes=[cos(box(3,:));sin(box(3,:))];
            offset=nominal(1:2,:)-root(1:2);
            padding=64*eps(max([1;abs(root(1:2));root(8:9);abs(root(10:11))])+arcHigh).*(1+far);
            direct=isfield(initialMotion,'moments');
            if direct
                position=complex(nominal(1,:),nominal(2,:));
                if isfield(initialMotion,'nativeMoments') && initialMotion.nativeMoments && exist('nrmmForecastRadiusMex','file')==3
                    centerRadius=nrmmForecastRadiusMex(initialMotion.moments,time,position);
                else
                    centerRadius=jordanMomentConsistency.forecastRadius(initialMotion.moments,time,position);
                end
                physical=root(10:11)+initialMotion.physicalHalfSize.*[-1,1,1,-1;-1,-1,1,1];
                physicalAngles=atan2(physical(2,:),physical(1,:)).';physicalRadii=vecnorm(physical).';
            end
            for k=1:2
                phase=(k-1)*pi/2;
                [low,high]=localCosRange(courseLow-phase,courseHigh-phase);
                projections=[chordLow.*low;chordLow.*high;chordHigh.*low;chordHigh.*high]-sum(axes.*offset,1);
                row=2*k-1;
                lowerCenter=min(projections,[],1);
                upperCenter=max(projections,[],1);
                % Project the same circular arc using the difference of its
                % endpoint sines. This keeps the signed position on a turn
                % bounded even when the arc spans several revolutions.
                if curvature(1)*curvature(2)>0
                    alpha=midHeading+phase;
                    [sl,sh]=localCosRange(courseLo+2*halfLow-alpha-pi/2,courseHi+2*halfHigh-alpha-pi/2);
                    [il,ih]=localCosRange(courseLo-alpha-pi/2,courseHi-alpha-pi/2);
                    q=[(sl-ih)/curvature(1);(sl-ih)/curvature(2); ...
                        (sh-il)/curvature(1);(sh-il)/curvature(2)]-sum(axes.*offset,1);
                    lo=max(lowerCenter,min(q,[],1));hi=min(upperCenter,max(q,[],1));
                    consistent=lo<=hi;
                    lowerCenter(consistent)=lo(consistent);upperCenter(consistent)=hi(consistent);
                end
                centers(row,:)=lowerCenter-padding;
                centers(row+1,:)=upperCenter+padding;
                [vl,vh]=localCosRange(yawLow+vertexAngles-phase,yawHigh+vertexAngles-phase);
                lower=centers(row,:)+min(radii.*vl,[],1);
                upper=centers(row+1,:)+max(radii.*vh,[],1);
                if direct
                    [vl,vh]=localCosRange(yawLow+physicalAngles-phase,yawHigh+physicalAngles-phase);
                    lo=max(lower,-centerRadius+min(physicalRadii.*vl,[],1)-padding);
                    hi=min(upper,centerRadius+max(physicalRadii.*vh,[],1)+padding);
                    use=lo<=hi;lower(use)=lo(use);upper(use)=hi(use);
                end
                box(7+k,:)=(upper-lower)/2;
                box(9+k,:)=(upper+lower)/2;
                axes=[-axes(2,:);axes(1,:)];
            end
            % Footprint vertices already include root translation. The center
            % interval separately encloses the absolute center in the box axes.
            centers=centers+centerPadding;
            if direct
                % The same absolute disk bounds both center projections.
                % Keep the prior on a numerically unresolved intersection.
                lo=max(centers([1,3],:),-centerRadius-padding);
                hi=min(centers([2,4],:),centerRadius+padding);
                use=all(lo<=hi,1);
                centers([1,3],use)=lo(:,use);
                centers([2,4],use)=hi(:,use);
            end
        end

        function lower=momentFootprintLower(root,limits,motion,time,normal)
            % Project the center and the physical corners separately in
            % the forecast frame, without rotating either into a box.
            lower=jordanMomentConsistency.forecastLower(motion.moments,time,normal);
            if ~any(isfinite(lower)),return;end
            [near,far]=predictiveSafetyGeometry.clockBounds(root,limits,motion,time);
            curvature=sin(limits(:,2))/root(7);
            if motion.moments.rest,near(:)=0;end
            turn=[curvature.*near;curvature.*far];
            body=root(10:11)+motion.physicalHalfSize.*[-1,1,1,-1;-1,-1,1,1];
            phase=root(3)+atan2(body(2,:),body(1,:)).'-angle(normal);
            lo=phase+min(turn,[],1)-motion.headingRadius;
            hi=phase+max(turn,[],1)+motion.headingRadius;
            corner=min(vecnorm(body).'.*localCosRange(lo,hi),[],1);
            lower=lower+corner-256*eps*(1+abs(lower)+max(vecnorm(body)).*(1+max(abs(turn),[],1)));
            lower(~isfinite(lower))=-Inf;
        end

        function [boxes,evaluated]=restrictToMomentFootprint(boxes,root,limits,motion,time)
            % Directional Schur sections, queried only on a witness recheck.
            % Each square covers part of the normalized complex velocity disk.
            evaluated=false;
            if ~isfield(motion,'moments'),return;end
            model=motion.moments;
            if model.unresolved || model.tailSpeed>0 || isempty(model.cells) || ~all([model.cells.resolved])
                return
            end
            vertices=root(10:11)+motion.physicalHalfSize.*[-1,1,1,-1;-1,-1,1,1];
            corners=complex(vertices(1,:),vertices(2,:));
            base=complex(boxes(1,:),boxes(2,:));
            axes=exp(1i*boxes(3,:)).*[1;1i];
            lower=inf(2,numel(time));upper=-lower;
            if model.rest
                position=real(conj(axes).*(model.fix-base));
                extent=model.fixRadius+max(abs(corners));
                lower=position-extent;upper=position+extent;
            end
            half=.25;centers=(-1+half):2*half:(1-half);
            [x,y]=ndgrid(centers);u=complex(x(:),y(:));
            nearest=hypot(max(0,abs(real(u))-half),max(0,abs(imag(u))-half));
            tau=model.bandwidth*time;
            for k=1:numel(model.cells)
                cell=model.cells(k);gram=cell.gram;v=real(gram(2,2));
                if v<=sqrt(eps)*max(realmin,norm(gram,1)),return;end
                sigma=sqrt(v);s=gram(1,2)/sigma;
                residual=sqrt(max(0,real(gram(1,1))-abs(s)^2)+256*eps*norm(gram,1)) ...
                    *sqrt(max(0,1-nearest.^2));
                w=cell.physical(2)+sigma*u;
                spread=sqrt(2)*half*sigma;
                courseRadius=pi*ones(size(u));away=abs(w)>spread;
                courseRadius(away)=asin(min(1,spread./abs(w(away))));
                b=cell.pair(1);o=cell.pair(2);db=cell.width(1);do=cell.width(2);
                arc=localMomentArc(b,tau);
                chord=arc;if o~=0,chord=expm1(1i*o*arc)/(1i*o);end
                center=model.origin+cell.physical(1)+chord*cell.physical(2)-base;
                slope=s+sigma*chord;
                chordError=(tau.^2*db+arc.^2*do)*(model.speed/(2*model.bandwidth));
                arcLo=localMomentArc(b-db,tau);arcHi=localMomentArc(b+db,tau);
                turns=[(o-do)*arcLo;(o-do)*arcHi;(o+do)*arcLo;(o+do)*arcHi];
                % Beta is fixed by o/|W|. Near zero retain the sideslip prior.
                betaLo=repmat(limits(1,2),size(u));betaHi=repmat(limits(2,2),size(u));
                wLo=abs(w(away))-spread;wHi=abs(w(away))+spread;
                ratios=root(7)*[(o-do)./wLo,(o+do)./wLo,(o-do)./wHi,(o+do)./wHi];
                betaLo(away)=max(betaLo(away),asin(max(-1,min(1,min(ratios,[],2)))));
                betaHi(away)=min(betaHi(away),asin(max(-1,min(1,max(ratios,[],2)))));
                % Keep a conservative angular range on inconsistent tiles.
                empty=betaLo>betaHi;betaLo(empty)=limits(1,2);betaHi(empty)=limits(2,2);
                phaseLo=min(turns,[],1)-betaHi;phaseHi=max(turns,[],1)-betaLo;
                yawLo=angle(w)-courseRadius+phaseLo;
                yawHi=angle(w)+courseRadius+phaseHi;
                % Project rho+(D+C)*W in one row. Freeze only the modulus
                % and the turn-minus-sideslip phase of C on this tile.
                radial=[abs(w)-spread,abs(w)+spread];
                if isfield(motion,'speed')
                    radial(:,1)=max(radial(:,1),motion.speed(1)/model.bandwidth);
                    radial(:,2)=min(radial(:,2),motion.speed(2)/model.bandwidth);
                end
                % A square wholly outside the measured speed annulus
                % cannot contribute a corner. Keep roundoff tangencies.
                excluded=radial(:,1)>radial(:,2)+256*eps*(1+abs(w)+spread);
                use=away & radial(:,1)<=radial(:,2);
                r=mean(radial,2);r(~use)=1;
                rotation=exp(1i*(phaseLo+phaseHi)/2)./r;
                rotationError=diff(radial,1,2)./(2*r)+2*sin(min(pi,(phaseHi-phaseLo)/2)/2);
                rotationError(~use,:)=Inf; % Keep the independent angular bound near zero.
                for axis=1:2
                    dir=axes(axis,:);coefficient=conj(dir).*slope;
                    position=real(conj(dir).*center)+real(u.*coefficient);
                    radius=residual+chordError+half*(abs(real(coefficient))+abs(imag(coefficient)));
                    tileLo=inf(size(position));tileHi=-tileLo;
                    for corner=corners
                        phase=angle(corner)-angle(dir);
                        [lo,hi]=localCosRange(yawLo+phase,yawHi+phase);
                        lo=position-radius+abs(corner)*lo;
                        hi=position+radius+abs(corner)*hi;
                        if corner~=0
                            C=corner*conj(dir).*rotation;
                            row=coefficient+sigma*C;
                            p=position+real(C.*w);
                            bound=residual+chordError+abs(corner)*rotationError ...
                                +half*(abs(real(row))+abs(imag(row)));
                            lo=max(lo,p-bound);hi=min(hi,p+bound);
                        end
                        tileLo=min(tileLo,lo);tileHi=max(tileHi,hi);
                    end
                    tileLo(excluded,:)=Inf;tileHi(excluded,:)=-Inf;
                    lower(axis,:)=min(lower(axis,:),min(tileLo,[],1));
                    upper(axis,:)=max(upper(axis,:),max(tileHi,[],1));
                end
            end
            if ~all(isfinite(lower) & isfinite(upper),'all'),return;end
            pad=512*eps*(1+abs(base)+abs(model.origin)+abs(lower)+abs(upper));
            lo=max(boxes(10:11,:)-boxes(8:9,:),lower-pad);
            hi=min(boxes(10:11,:)+boxes(8:9,:),upper+pad);
            evaluated=true;
            widths=boxes(8:9,:);offsets=boxes(10:11,:);
            valid=lo<=hi & isfinite(lo) & isfinite(hi) & (lo>offsets-widths | hi<offsets+widths);
            widths(valid)=(hi(valid)-lo(valid))/2;offsets(valid)=(hi(valid)+lo(valid))/2;
            boxes(8:9,:)=widths;boxes(10:11,:)=offsets;
        end

        function boxes=restrictToTargetArcs(boxes,root,limits,motion,time,domain)
            % A short stopping arc cannot acquire the heading of a longer arc.
            % Tighten existing footprint supports in their own axes. The
            % translated root and each material point follow the same arc.
            [arcLow,arcHigh]=predictiveSafetyGeometry.clockBounds(root,limits,motion,time);
            curvature=max(abs(sin(limits(:,2))))/root(7);
            heading=boxes(3,:)-root(3);
            vertices=root(10:11)+root(8:9).*[-1,1,1,-1;-1,-1,1,1];
            vertexAngle=atan2(vertices(2,:),vertices(1,:)).';
            radius=vecnorm(vertices).';
            rotationRate=curvature*max(radius);
            turn=pi*ones(size(time));
            if isfield(domain,'yawRateMaximum') && isfinite(domain.yawRateMaximum)
                turn=min(turn,domain.yawRateMaximum*time);
            end
            guard=128*eps(max([1;abs(root(1:2));max(radius)])+arcHigh).*(1+curvature*arcHigh);
            offset=boxes(1:2,:)-root(1:2);
            for axis=1:2
                angle=heading+(axis-1)*pi/2;
                course=mean(motion.courseOffsets)-angle;
                deviation=abs(atan2(sin(course),cos(course)));
                widths=min(pi,[deviation;pi-deviation]+diff(motion.courseOffsets)/2);
                % Concavity puts the minimum over arc length at an endpoint.
                ceiling=min(pi,widths+turn);
                first=localArcProjectionLower(widths,ceiling,arcLow,curvature)-rotationRate*arcLow;
                last=localArcProjectionLower(widths,ceiling,arcHigh,curvature)-rotationRate*arcHigh;
                advance=min(first,last);
                [low,high]=localCosRange(vertexAngle-angle-motion.headingRadius, ...
                    vertexAngle-angle+motion.headingRadius);
                origin=sum(predictiveSafetyGeometry.direction(root(3)+angle).*offset,1);
                center=boxes(9+axis,:);half=boxes(7+axis,:);
                lower=max(center-half,min(radius.*low,[],1)+advance(1,:)-origin-guard);
                upper=min(center+half,max(radius.*high,[],1)-advance(2,:)-origin+guard);
                use=lower<=upper & (lower>center-half | upper<center+half);
                boxes(7+axis,use)=(upper(use)-lower(use))/2;
                boxes(9+axis,use)=(upper(use)+lower(use))/2;
            end
        end

        function range=targetEnvelopeRange(ego,target,centers)
            % Distance to the box of possible dynamics reference points.
            d=ego(1:2,:)-target(1:2,:);c=cos(target(3,:));s=sin(target(3,:));
            relative=[c.*d(1,:)+s.*d(2,:);-s.*d(1,:)+c.*d(2,:)];
            nearest=max(0,max(centers([1,3],:)-relative,relative-centers([2,4],:)));
            range=vecnorm(nearest);
        end

        function next = predictTarget(q,time)
            % Sharma NRMM (2026), Eq. (17), in inertial coordinates:
            % Vdot=A, betadot=0, psidot=V*sin(beta)/lr, with braking that
            % ends at rest (targetArc): a speed that reaches zero stays zero
            % and the state's A becomes 0 there. Constant curvature makes
            % the position integral elementary even when A is nonzero.
            if isempty(q),next=q;return;end
            time=reshape(time,1,[]);[arc,speed,rest]=predictiveSafetyGeometry.targetArc(q,time);
            curvature=sin(q(6))/q(7);a=curvature*arc/2;scale=ones(size(a));
            nonzero=a~=0;scale(nonzero)=sin(a(nonzero))./a(nonzero);
            next=repmat(q,1,numel(time));
            next(1:2,:)=q(1:2)+(arc.*scale).*predictiveSafetyGeometry.direction(q(3)+q(6)+a);
            next(3,:)=q(3)+curvature*arc;next(4,:)=speed;next(5,rest)=0;
        end

        function [arc,speed,rest] = targetArc(q,time)
            % Signed arc length and speed of the targets q (one column, or one
            % per time) after 'time'. The speed is V + A t until it reaches
            % zero and zero from then on: braking ends at rest and never turns
            % the target back. A target at rest moves off only forward
            % (A > 0). For V >= 0 the speed is max(0, V + A t), so the arc
            % length is 1-Lipschitz in (V, A) per unit of (t, t^2/2) among
            % forward targets. rest marks the times at rest after a stop.
            % Negative times run the motion backward and may not pass
            % through rest (a stop is not reversible).
            V=q(4,:);A=q(5,:);
            speed=V+A.*time;arc=V.*time+.5*A.*time.^2;
            if any(time<0 & ((V>=0 & speed<0) | (V<0 & speed>0)))
                error('collisionAvoidanceController:irreversibleTargetStop', ...
                    'A target forecast cannot be run backward through rest.');
            end
            braking=V.*A<0;stopped=V==0 & A<=0;
            rest=time>0 & ((braking & time>=-V./A) | stopped);
            restArc=zeros(size(V));restArc(braking)=-V(braking).^2./(2*A(braking));
            restArc=restArc+zeros(size(time));
            arc(rest)=restArc(rest);speed(rest)=0;
        end

        function tangent = direction(angle)
            % Exact cardinal directions avoid a fictitious transverse drift
            % over an infinite horizon. Nearby physical angles remain nonzero.
            tangent=[cospi(angle/pi);sinpi(angle/pi)];
        end

        function [gaps,gradient,activeProjection] = rectangleAxisGaps(poseE,shapeE,poseT,shapeT,smoothing)
            % Signed projection gaps on both rectangles' edge normals.
            % A positive maximum is a lower bound on Euclidean clearance.
            % Positive smoothing lowers the center projection and increases
            % support radii, so each returned gap remains conservative.
            if nargin<5,smoothing=0;end
            ce=cos(poseE(3,:));se=sin(poseE(3,:));ct=cos(poseT(3,:));st=sin(poseT(3,:));
            delta=poseE(1:2,:)-poseT(1:2,:) ...
                +[ce.*shapeE(3,:)-se.*shapeE(4,:);se.*shapeE(3,:)+ce.*shapeE(4,:)] ...
                -[ct.*shapeT(3,:)-st.*shapeT(4,:);st.*shapeT(3,:)+ct.*shapeT(4,:)];
            projection=[ce.*delta(1,:)+se.*delta(2,:);-se.*delta(1,:)+ce.*delta(2,:); ...
                ct.*delta(1,:)+st.*delta(2,:);-st.*delta(1,:)+ct.*delta(2,:)];
            angle=poseE(3,:)-poseT(3,:);
            c=sqrt(cos(angle).^2+smoothing^2);s=sqrt(sin(angle).^2+smoothing^2);
            support=[shapeE(1,:)+shapeT(1,:).*c+shapeT(2,:).*s; ...
                shapeE(2,:)+shapeT(1,:).*s+shapeT(2,:).*c; ...
                shapeT(1,:)+shapeE(1,:).*c+shapeE(2,:).*s; ...
                shapeT(2,:)+shapeE(1,:).*s+shapeE(2,:).*c];
            gaps=sqrt(projection.^2+smoothing^2)-smoothing-support;
            if nargout>1
                % One signed, attaining facet of the penetration distance.
                % At a centered projection either sign attains the same gap.
                [~,facet]=max(gaps,[],1);
                index=sub2ind(size(gaps),facet,1:numel(facet));
                batch=zeros(size(facet));
                ce=ce+batch;se=se+batch;ct=ct+batch;st=st+batch;
                nx=[ce;-se;ct;-st];ny=[se;ce;st;ct];
                activeProjection=projection(index);
                if smoothing==0
                    side=ones(size(facet));side(activeProjection<0)=-1;
                    dc=-sin(angle).*sign(cos(angle));ds=cos(angle).*sign(sin(angle));
                else
                    side=activeProjection./hypot(activeProjection,smoothing);
                    product=sin(angle).*cos(angle);dc=-product./c;ds=product./s;
                end
                normal=side.*[nx(index);ny(index)];
                offsetYaw=[-se.*shapeE(3,:)-ce.*shapeE(4,:);ce.*shapeE(3,:)-se.*shapeE(4,:)];
                % Ego axes rotate with yaw; axes belonging to the target stay fixed.
                projectionYaw=sum(normal.*offsetYaw,1)+(facet<=2).*(normal(1,:).*delta(2,:)-normal(2,:).*delta(1,:));
                dc=dc+batch;ds=ds+batch;
                supportYaw=[shapeT(1,:).*dc+shapeT(2,:).*ds;shapeT(1,:).*ds+shapeT(2,:).*dc; ...
                    shapeE(1,:).*dc+shapeE(2,:).*ds;shapeE(1,:).*ds+shapeE(2,:).*dc];
                gradient=[normal;projectionYaw-supportYaw(index)];
            end
        end

        function [clearance,gradient] = rectangleClearance(states,targets,shape)
            % Batched closest-feature evaluation of the rectangle distance dual.
            if coder.target('MATLAB') && size(states,2)==size(targets,2) ...
                    && size(targets,1)==11 && isequal(size(shape),[4,1]) ...
                    && isa(states,'double') && isa(targets,'double') && isa(shape,'double')
                kernel=localClearanceKernel();
                if ~isempty(kernel)
                    [clearance,gradient]=kernel(states(1:3,:),targets,shape,nargout>1);
                    return
                end
            end
            if nargout>1
                [clearance,gradient]=predictiveSafetyGeometry.rectangleClearanceNumeric(states,targets,shape);
            else
                clearance=predictiveSafetyGeometry.rectangleClearanceNumeric(states,targets,shape);
            end
        end

        function [clearance,gradient] = rectangleClearanceNumeric(states,targets,shape)
            ce=cos(states(3,:));se=sin(states(3,:));ct=cos(targets(3,:));st=sin(targets(3,:));
            signs=[-1,1,1,-1;-1,-1,1,1];ego=cell(1,4);target=cell(1,4);
            for j=1:4
                e=shape(3:4)+shape(1:2).*signs(:,j);
                t=targets(10:11,:)+targets(8:9,:).*signs(:,j);
                ego{j}=states(1:2,:)+[ce*e(1)-se*e(2);se*e(1)+ce*e(2)];
                target{j}=targets(1:2,:)+[ct.*t(1,:)-st.*t(2,:);st.*t(1,:)+ct.*t(2,:)];
            end
            if nargout<2
                % For disjoint rectangles at least one closest pair contains
                % a vertex. Project all eight vertices onto the opposite box.
                % For overlap the signed dual attains a face normal.
                penetration=max(predictiveSafetyGeometry.rectangleAxisGaps(states(1:3,:),shape,targets(1:3,:),targets(8:11,:)),[],1);
                clearance=penetration;
                if ~any(penetration>0),return;end
                squared=Inf(size(clearance));
                for j=1:4
                    d=ego{j}-targets(1:2,:);
                    u=max(0,abs(ct.*d(1,:)+st.*d(2,:)-targets(10,:))-targets(8,:));
                    v=max(0,abs(-st.*d(1,:)+ct.*d(2,:)-targets(11,:))-targets(9,:));
                    squared=min(squared,u.^2+v.^2);
                    d=target{j}-states(1:2,:);
                    u=max(0,abs(ce.*d(1,:)+se.*d(2,:)-shape(3))-shape(1));
                    v=max(0,abs(-se.*d(1,:)+ce.*d(2,:)-shape(4))-shape(2));
                    squared=min(squared,u.^2+v.^2);
                end
                outside=penetration>0;clearance(outside)=sqrt(squared(outside));return
            end
            square=Inf(1,size(states,2));closest=zeros(2,size(states,2));difference=closest;
            for j=1:4
                for k=1:4
                    next=mod(k,4)+1;
                    edge=target{next}-target{k};offset=ego{j}-target{k};
                    t=max(0,min(1,sum(offset.*edge,1)./sum(edge.^2,1)));
                    delta=offset-edge.*t;distance=sum(delta.^2,1);selected=distance<square;
                    square(selected)=distance(selected);
                    if nargout>1,closest(:,selected)=ego{j}(:,selected);difference(:,selected)=delta(:,selected);end
                    edge=ego{next}-ego{k};offset=target{j}-ego{k};
                    t=max(0,min(1,sum(offset.*edge,1)./sum(edge.^2,1)));
                    delta=edge.*t-offset;distance=sum(delta.^2,1);selected=distance<square;
                    square(selected)=distance(selected);
                    if nargout>1
                        point=ego{k}+edge.*t;closest(:,selected)=point(:,selected);difference(:,selected)=delta(:,selected);
                    end
                end
            end
            clearance=sqrt(square);
            [gaps,facetGradient,projection]=predictiveSafetyGeometry.rectangleAxisGaps(states(1:3,:),shape,targets(1:3,:),targets(8:11,:));
            gap=max(gaps,[],1);
            overlap=gap<=0;clearance(overlap)=gap(overlap);
            if nargout>1
                normal=difference./max(sqrt(square),eps);arm=closest-states(1:2,:);
                gradient=[normal;normal(2,:).*arm(1,:)-normal(1,:).*arm(2,:)];
                % A centered difference across |projection| can cancel the two
                % separating normals. Differentiate one attaining facet in that stencil.
                step=1e-5;
                crossesZero=overlap & abs(projection)<=step;
                gradient(:,crossesZero)=facetGradient(:,crossesZero);
                regular=overlap & ~crossesZero;
                if any(regular)
                    x=states(1:3,regular);q=targets(:,regular);
                    for j=1:3
                        plus=x;minus=x;plus(j,:)=plus(j,:)+step;minus(j,:)=minus(j,:)-step;
                        a=max(predictiveSafetyGeometry.rectangleAxisGaps(plus,shape,q(1:3,:),q(8:11,:)),[],1);
                        b=max(predictiveSafetyGeometry.rectangleAxisGaps(minus,shape,q(1:3,:),q(8:11,:)),[],1);
                        gradient(j,regular)=(a-b)/(2*step);
                    end
                end
            end
        end

        function [distance,certificate] = rectangle(poseE,shapeE,poseT,shapeT)
            if isequal(shapeE(1:2),shapeT(1:2))
                E=[cos(poseE(3)),-sin(poseE(3));sin(poseE(3)),cos(poseE(3))];
                T=[cos(poseT(3)),-sin(poseT(3));sin(poseT(3)),cos(poseT(3))];
                delta=poseE(1:2)+E*shapeE(3:4)-poseT(1:2)-T*shapeT(3:4);
                [distance,normal]=predictiveSafetyGeometry.congruentClearance(delta,poseE(3),poseT(3),shapeE(1:2));
                if distance<=0,distance=0;normal=zeros(2,1);end
            else
                kernel=localKernel();
                if isempty(kernel),[distance,normal]=predictiveSafetyGeometry.rectangleNumeric(poseE,shapeE,poseT,shapeT);
                else,[distance,normal]=kernel.rectangle(poseE(1:3),shapeE(:),poseT(1:3),shapeT(:));end
            end
            if nargout>1
                re=[cos(poseE(3)),-sin(poseE(3));sin(poseE(3)),cos(poseE(3))];
                rt=[cos(poseT(3)),-sin(poseT(3));sin(poseT(3)),cos(poseT(3))];
                sE=-re.'*normal;sT=rt.'*normal;
                mu=[max(sE,0);max(-sE,0)];lambda=[max(sT,0);max(-sT,0)];
                hE=[shapeE(1:2)+shapeE(3:4);shapeE(1:2)-shapeE(3:4)];
                hT=[shapeT(1:2)+shapeT(3:4);shapeT(1:2)-shapeT(3:4)];
                certificate=struct('normal',normal,'mu',mu,'lambda',lambda, ...
                    'value',normal.'*(poseE(1:2)-poseT(1:2))-hE.'*mu-hT.'*lambda, ...
                    'normalConvention',"targetToEgo");
            end
        end

        function [distance,normal] = rectangleNumeric(poseE,shapeE,poseT,shapeT)
            % Distance and target-to-ego witness normal. This numeric part
            % is what scripts/buildControllerKernels.m compiles.
            re=[cos(poseE(3)),-sin(poseE(3));sin(poseE(3)),cos(poseE(3))];
            rt=[cos(poseT(3)),-sin(poseT(3));sin(poseT(3)),cos(poseT(3))];
            signs=[-1,1,1,-1;-1,-1,1,1];
            e=poseE(1:2)+re*(shapeE(3:4)+shapeE(1:2).*signs);
            t=poseT(1:2)+rt*(shapeT(3:4)+shapeT(1:2).*signs);
            axes=[re,rt];separated=false;
            for j=1:4
                pe=axes(:,j).'*e;pt=axes(:,j).'*t;
                separated=separated || min(pe)>max(pt) || min(pt)>max(pe);
            end
            distance=0;normal=zeros(2,1);
            if separated
                distance=Inf;
                for j=1:4
                    for k=1:4
                        [d,p]=localPointSegment(e(:,j),t(:,k),t(:,mod(k,4)+1));
                        if d<distance,distance=d;normal=(e(:,j)-p)/d;end
                        [d,p]=localPointSegment(t(:,j),e(:,k),e(:,mod(k,4)+1));
                        if d<distance,distance=d;normal=(p-t(:,j))/d;end
                    end
                end
            end
        end

        function rows = dualLinearization(poseE,shapeE,poseT,shapeT)
            % The same ordinary-distance dual optimum
            % constructed from the exact closest-feature normal of rectangles.
            [primal,certificate]=predictiveSafetyGeometry.rectangle(poseE,shapeE,poseT,shapeT);
            [values,jacobian]=predictiveSafetyGeometry.fixedDualRows(poseE,shapeE,poseT,shapeT,certificate.lambda);
            gap=primal-min(values);
            assert(min(certificate.lambda)>=0 && norm(certificate.normal)<=1+1e-8 && abs(gap)<=1e-6);
            rows=struct('value',values,'jacobian',jacobian,'normal',certificate.normal, ...
                'lambda',certificate.lambda,'distance',min(values),'exitFlag',1,'dualityGap',gap);
        end

        function [value,jacobian] = separationWitnessRows(poseE,shapeE,poseT,shapeT,witness,reserve,reserveDerivative)
            % A continuous unit normal and a relative plane offset describe
            % ONE nonlinear separating-plane constraint, without angle bins.
            % Columns: ego X, Y, yaw, normal angle, plane offset. The first
            % four rows admit collision slack; the target support rows do not.
            if nargin<6,reserve=0;end
            if nargin<7,reserveDerivative=0;end
            normal=[cos(witness(1));sin(witness(1))];tangent=[-normal(2);normal(1)];
            signs=[-1,1,1,-1;-1,-1,1,1];
            re=[cos(poseE(3)),-sin(poseE(3));sin(poseE(3)),cos(poseE(3))];
            rt=[cos(poseT(3)),-sin(poseT(3));sin(poseT(3)),cos(poseT(3))];
            body=shapeE(3:4)+shapeE(1:2).*signs;
            ego=poseE(1:2)-poseT(1:2)+re*body;
            target=rt*(shapeT(3:4)+shapeT(1:2).*signs);
            value=[(normal.'*ego-witness(2)-reserve).'; ...
                (witness(2)-normal.'*target).'];
            jacobian=zeros(8,5);
            jacobian(1:4,1:2)=repmat(normal.',4,1);
            jacobian(1:4,3)=(normal.'*re*[0,-1;1,0]*body).';
            jacobian(1:4,4)=(tangent.'*ego-reserveDerivative).';
            jacobian(1:4,5)=-1;
            jacobian(5:8,4)=-(tangent.'*target).';jacobian(5:8,5)=1;
        end

        function rows = supportLinearization(poseE,shapeE,poseT,shapeT)
            rows=predictiveSafetyGeometry.dualLinearization(poseE,shapeE,poseT,shapeT);
            if norm(rows.normal)>0,return;end
            % Ordinary distance has a zero optimal dual at overlap. Select
            % another feasible dual on the least-penetrated rectangle axis.
            % Its negative support gap retains a useful escape derivative;
            % requiring that gap to be positive is still sufficient separation.
            re=[cos(poseE(3)),-sin(poseE(3));sin(poseE(3)),cos(poseE(3))];
            rt=[cos(poseT(3)),-sin(poseT(3));sin(poseT(3)),cos(poseT(3))];
            centers=poseE(1:2)+re*shapeE(3:4)-poseT(1:2)-rt*shapeT(3:4);
            axes=[re,rt];offset=centers.'*axes;
            gap=abs(offset)-shapeE(1:2).'*abs(re.'*axes)-shapeT(1:2).'*abs(rt.'*axes);
            [~,index]=max(gap);orientation=1;
            if abs(offset(index))>1e-8
                if offset(index)<0,orientation=-1;end
            elseif axes(:,index).'*re(:,2)<0
                % At a symmetric overlap, roundoff must not select opposite
                % escape sides at adjacent prediction nodes. Break the tie
                % in the ego lateral frame, invariant to world rotation.
                orientation=-1;
            end
            normal=orientation*axes(:,index);body=rt.'*normal;
            lambda=[max(body,0);max(-body,0)];
            [values,jacobian]=predictiveSafetyGeometry.fixedDualRows(poseE,shapeE,poseT,shapeT,lambda);
            rows.value=values;rows.jacobian=jacobian;rows.normal=normal;rows.lambda=lambda;
            rows.dualityGap=rows.distance-min(values);
        end

        function [values,jacobian] = fixedDualRows(poseE,shapeE,poseT,shapeT,lambda)
            % Evaluate Eq. (13) with the supplied multipliers held fixed.
            % Four rows implement the minimum over the rectangular S(x).
            re=[cos(poseE(3)),-sin(poseE(3));sin(poseE(3)),cos(poseE(3))];
            rt=[cos(poseT(3)),-sin(poseT(3));sin(poseT(3)),cos(poseT(3))];
            body=shapeE(3:4)+shapeE(1:2).*[-1,1,1,-1;-1,-1,1,1];
            relative=poseE(1:2)-poseT(1:2)+re*body;
            targetA=[eye(2);-eye(2)]*rt.';
            targetB=[shapeT(1:2)+shapeT(3:4);shapeT(1:2)-shapeT(3:4)];
            normal=targetA.'*lambda;
            values=(normal.'*relative-targetB.'*lambda).';
            yaw=(normal.'*re*[0,-1;1,0]*body).';
            jacobian=[repmat(normal.',4,1),yaw];
        end

        function [rows,bounds] = conservativeRotationRows(rows,bounds,yawMap,vertexReach,yawRadius)
            % Inner approximation for the rotating vertices. On |dpsi|<=eta,
            % |g-g_affine| <= reach*eta*|dpsi|/2. Globally the derivative
            % difference is <=2*reach, giving a valid unbounded-domain fall-
            % back. Both reserves vanish at dpsi=0. No new safety distance.
            validateattributes(yawRadius,{'double'},{'scalar','nonnegative','nonnan'});
            slope=vertexReach(:)*min(yawRadius/2,2);
            correction=slope*yawMap(:).';
            rows=[rows+correction;rows-correction];bounds=[bounds;bounds];
        end

        function area=densityIntegral(rows,interval)
            % Rows [constant,linear,quadratic,cap] on the original unit hold.
            % Integrate the maximum of the clipped label polynomials.
            if nargin<2,interval=[0,1];end
            rows=rows(rows(:,4)>0,:);
            if isempty(rows) || interval(1)==interval(2),area=0;return;end
            % Additional column pairs are affine corrections to the hull
            % polynomial for the same label. Its best witness minimizes
            % deficit. Switches within a label therefore solve linear equations.
            if size(rows,2)>4 && any(rows(:,5:end)~=0,'all')
                offset=[zeros(size(rows,1),1),rows(:,5:2:end)];
                slope=[zeros(size(rows,1),1),rows(:,6:2:end)];
                cuts=interval;
                for k=2:size(offset,2)
                    for j=1:k-1
                        ds=slope(:,k)-slope(:,j);
                        dc=offset(:,j)-offset(:,k);
                        cross=dc(ds~=0)./ds(ds~=0);
                        cuts=[cuts,cross(cross>interval(1) & cross<interval(2)).']; %#ok<AGROW>
                    end
                end
                cuts=unique(cuts);area=0;
                for k=1:numel(cuts)-1
                    piece=cuts(k:k+1);
                    [~,active]=min(offset+mean(piece)*slope,[],2);
                    idx=sub2ind(size(offset),(1:size(rows,1)).',active);
                    selected=rows(:,1:4);
                    selected(:,1:2)=selected(:,1:2)+[offset(idx),slope(idx)];
                    area=area+predictiveSafetyGeometry.densityIntegral(selected,piece);
                end
                return
            end
            rows=rows(:,1:4);
            cap=max(rows(:,4));width=diff(interval);
            if all(rows(:,2:3)==0,'all')
                area=width*max(min(rows(:,4),max(0,rows(:,1))));return
            end
            % A switch is a crossing between two quadratics or between a
            % quadratic and any constant piece (including the zero piece).
            polynomials=unique([rows(:,1:3);zeros(1,3);rows(:,4),zeros(size(rows,1),2)],'rows');
            cuts=interval;
            for i=1:size(polynomials,1)
                for j=1:i-1
                    delta=polynomials(i,:)-polynomials(j,:);
                    scale=max(abs(delta));delta=delta/scale;
                    a=delta(3);b=delta(2);c=delta(1);
                    if a==0
                        if b==0,continue;end
                        cross=-c/b;
                    else
                        discriminant=b*b-4*a*c;
                        if discriminant<0,continue;end
                        signB=1;if b<0,signB=-1;end
                        q=-(b+signB*sqrt(discriminant))/2;
                        if q==0,cross=-b/(2*a);else,cross=[q/a,c/q];end
                    end
                    cuts=[cuts,cross(cross>interval(1) & cross<interval(2))]; %#ok<AGROW>
                end
            end
            cuts=unique(cuts);area=0;
            for i=1:numel(cuts)-1
                dt=cuts(i+1)-cuts(i);mid=cuts(i)+dt/2;
                values=rows(:,1)+mid*(rows(:,2)+mid*rows(:,3));
                [value,winner]=max(min(rows(:,4),max(0,values)));
                if value==0,continue;end
                if values(winner)<rows(winner,4),value=value+rows(winner,3)*dt^2/12;end
                area=area+value*dt;
            end
            % A clipped positive constant remains an independent upper bound.
            area=min(cap*width,max(0,area)+256*eps*width*max(abs(rows),[],'all'));
        end

        function order=compareDeficit(peak,area,otherPeak,otherArea,margin)
            % Compare eligible certificates. Negative favors the first plan.
            % Only equal separation classes and areas need a cruise comparison.
            order=double(peak>=margin)-double(otherPeak>=margin);
            if order==0
                order=sign(area-otherArea);
            end
        end

        function peak=peakDeficit(density)
            % Maximize the same clipped density that commonDensity integrates.
            % Max over holds and labels commutes with max over local time.
            % An empty driving suffix has just the zero-deficit continuation.
            peak=0;
            if isempty(density),return;end
            caps=density(:,4,:);
            if any(~isfinite(caps) | caps<0,'all'),peak=Inf;return;end
            if ~any(caps,'all'),return;end
            rows=reshape(permute(density,[1,3,2]),[],size(density,2));
            for j=find(caps(:)>0).'
                row=rows(j,:);
                if row(4)<=peak,continue;end
                if any(~isfinite(row)),peak=Inf;return;end
                % Witnesses share one curvature. On each piece the maximum
                % is at an endpoint, a crossing or a quadratic vertex.
                a=[0,row(5:2:end)];
                b=[0,row(6:2:end)];
                c=row(3);
                t=[0,1];
                if c<0,t=[t,-(row(2)+b)/(2*c)];end
                for k=2:numel(a)
                    slope=b(k)-b(1:k-1);
                    offset=a(1:k-1)-a(k);
                    t=[t,offset(slope~=0)./slope(slope~=0)]; %#ok<AGROW>
                end
                t=t(t>=0 & t<=1);
                value=max(row(1)+t.*(row(2)+c*t)+min(a(:)+b(:)*t,[],1));
                % Keep the original pointwise cap and round the polynomial
                % bound upward. Equality at the contact threshold must fail.
                upper=value+256*eps*sum(abs(row));
                peak=max(peak,min(row(4),upper));
            end
        end

        function [root,rateLimit]=deficitRateLimit(density,remaining,margin)
            % Evaluate each clipped density at the start of the first hold.
            % The peak bound excludes contact if a uniform clearance rate L
            % exists through recovery and L*remaining + root^2/2 < margin^2.
            row=density(1,:,:);
            correction=min(cat(2,zeros(1,1,size(row,3)),row(:,5:2:end,:)),[],2);
            root=max(min(row(:,4,:),max(0,row(:,1,:)+correction)),[],3);
            if remaining==0
                rateLimit=Inf;
            else
                rateLimit=max(0,(margin^2-root^2/2)/remaining);
            end
        end

        function result=commonDensity(density)
            % Each hold and label stores its hull polynomial, cap and optional witness corrections.
            constant=min(density(:,4,:),max(0,density(:,1,:)));
            varying=any(density(:,[2:3,5:end],:)~=0,2);
            caps=density(:,4,:);constant(varying)=caps(varying);
            result=max(constant,[],3);
            changing=find(result>0 & any(varying,3));
            if isempty(changing),return;end
            if size(density,3)==1 && size(density,2)==8
                result(changing)=localSingleLabelIntegral(density(changing,:));
                return
            end
            for j=changing.'
                rows=reshape(permute(density(j,:,:),[3,2,1]),[],size(density,2));
                result(j)=predictiveSafetyGeometry.densityIntegral(rows);
            end
        end

        function lower=projectedHoldLowerBound(first,last,chordReserve)
            % Exact minimum of the quadratic interpolation bound for one
            % common unit normal. chordReserve is M2*h^2/8 on this hold.
            scale=4*chordReserve;
            scale(scale==0)=1;
            fraction=max(0,1-abs(last-first)./scale);
            lower=min(first,last)-chordReserve.*fraction.^2;
        end

        function [gap,left,right]=sweptRectangleBatch(x,q,shape,indices)
            kernel=localSweptKernel();
            if ~isempty(kernel)
                [gap,left,right]=kernel(x(1:3,:),q,shape,indices);
                return
            end
            gap=zeros(size(indices));left=zeros(3,numel(indices));right=left;
            for j=1:numel(indices)
                cols=indices(j)+(0:1);
                [gap(j),left(:,j),right(:,j)]=predictiveSafetyGeometry.sweptRectangleDual(x(:,cols),q(:,cols),shape);
            end
        end

        function witness=diskClearance(centers,radii,first,last)
            % Common signed dual for admission disks and two collision polygons.
            % Columns are planar points in one frozen frame, in meters. The
            % endpoint gaps precede the segment acceleration allowance.
            arguments
                centers (2,:) double {mustBeReal,mustBeFinite,mustBeNonempty}
                radii (1,:) double {mustBeReal,mustBeFinite,mustBeNonnegative}
                first (2,:) double {mustBeReal,mustBeFinite,mustBeNonempty}
                last (2,:) double {mustBeReal,mustBeFinite,mustBeNonempty}
            end
            count=size(centers,2);
            assert(numel(radii)==count,'Supply one radius per disk.');
            vertices=[first,last];
            hull=localVertexHull(vertices);
            assert(numel(hull)>=4,'Collision polygon must have interior.');
            base=vertices(:,hull(1:end-1));
            edges=diff(vertices(:,hull),1,2);
            faces=[edges(2,:);-edges(1,:)]./vecnorm(edges);
            best=-Inf;
            witness=struct();
            active=false(1,count);
            [~,next]=min(radii);
            feasible=false;
            tol=64*eps(max([1,abs(centers(:).'),radii]));
            for step=1:count
                i=next;
                consider(i,i,0,radii(i),normalAt(centers(:,i)));
                checkPoint(centers(:,i));
                for j=find(active)
                    delta=centers(:,j)-centers(:,i);
                    d=norm(delta);
                    total=radii(i)+radii(j);
                    difference=radii(i)-radii(j);
                    if d<=abs(difference),continue;end % Nested or identical.
                    if d>total
                        error('diskClearance:inconsistent','No common position resolved.');
                    end
                    % The lens vertices are c_i + a*u +/- h*v. For a
                    % supporting normal n at a vertex, the weighted center
                    % lies on both its normal ray and the line of centers.
                    u=delta/d;
                    v=[-u(2);u(1)];
                    a=(d+difference*total/d)/2;
                    h=sqrt((total-d)*(total+d))*sqrt((d-difference)*(d+difference))/(2*d);
                    mid=centers(:,i)+a*u;
                    checkPoint(mid+h*v);
                    checkPoint(mid-h*v);
                    if h==0
                        consider(i,j,a/d,0,normalAt(mid));
                        continue
                    end
                    % Between polygon faces a lens corner can maximize
                    % only on its ray from the closest polygon point.
                    directions=[faces,normalAt(mid+h*v),normalAt(mid-h*v)];
                    side=abs(v.'*directions);
                    n=directions(:,side>0);
                    t=(a+h*(u.'*n)./side(side>0))/d;
                    keep=t>0 & t<1;
                    consider(i,j,t(keep),hypot(d*t(keep)-a,h),n(:,keep));
                end
                active(i)=true;
                % A feasible nearest point matches the dual lower bound.
                p=witness.center-witness.radius*witness.normal;
                violation=vecnorm(centers-p)-radii;
                if best>=0 && all(violation<=0),return;end
                violation(active)=-Inf;
                [~,next]=max(violation);
            end
            if ~feasible
                error('diskClearance:inconsistent','No common position resolved.');
            end

            function checkPoint(point)
                % A nonempty intersection contains a disk center or a
                % pair vertex. This diagnostic never authorizes pruning.
                if feasible,return;end
                feasible=all(vecnorm(centers-point)<=radii+tol);
            end

            function direction=normalAt(point)
                offset=point-base;
                [depth,k]=max(sum(faces.*offset,1));
                direction=faces(:,k);
                if depth<=0,return;end
                fraction=max(0,min(1,sum(offset.*edges,1)./sum(edges.^2,1)));
                residual=offset-edges.*fraction;
                [distance,k]=min(vecnorm(residual));
                if distance>0,direction=residual(:,k)/distance;end
            end

            function consider(left,right,weight,radius,normal)
                if isempty(weight),return;end
                center=centers(:,left)+(centers(:,right)-centers(:,left))*weight;
                lower=sum(normal.*center,1)-radius;
                gaps=[lower-max(first.'*normal,[],1);lower-max(last.'*normal,[],1)];
                [value,k]=max(min(gaps,[],1));
                if value<=best,return;end
                best=value;
                witness=struct('indices',[left,right],'weights',[1-weight(k),weight(k)], ...
                    'center',center(:,k),'radius',radius(k),'normal',normal(:,k), ...
                    'endpointGaps',gaps(:,k),'gap',value);
            end
        end

        function [gap,left,right]=sweptRectangleDual(x,q,shape)
            % Signed distance from zero to the convex hull of the two relative
            % footprint sets. Each of its vertices is a material corner pair.
            signs=[-1,1,1,-1;-1,-1,1,1];
            body=shape(3:4)+shape(1:2).*signs;
            vertices=zeros(2,32);arms=zeros(2,32);
            for k=1:2
                e=[cos(x(3,k)),-sin(x(3,k));sin(x(3,k)),cos(x(3,k))]*body;
                T=[cos(q(3,k)),-sin(q(3,k));sin(q(3,k)),cos(q(3,k))];
                t=T*(q(10:11,k)+q(8:9,k).*signs);
                cols=(k-1)*16+(1:16);
                vertices(:,cols)=x(1:2,k)-q(1:2,k)+reshape(reshape(e,2,4,1)-reshape(t,2,1,4),2,16);
                arms(:,cols)=repmat(e,1,4);
            end
            if coder.target('MATLAB')
                hull=convhull(vertices(1,:),vertices(2,:));
            else
                hull=localVertexHull(vertices);
            end
            i=hull(1:end-1);j=hull(2:end);
            edge=vertices(:,j)-vertices(:,i);base=vertices(:,i);
            fraction=min(1,max(0,-sum(base.*edge,1)./sum(edge.^2,1)));
            delta=base+edge.*fraction;
            [gap,k]=min(vecnorm(delta,2,1));
            inside=all(edge(1,:).*base(2,:)-edge(2,:).*base(1,:)<=0);
            if inside,gap=-gap;end
            if nargout>1
                if abs(gap)>eps,normal=delta(:,k)/gap;
                else,normal=[-edge(2,k);edge(1,k)]/norm(edge(:,k));end
                nodes=[i(k),j(k)];weights=[1-fraction(k),fraction(k)];
                derivative=[repmat(normal,1,2);normal(2)*arms(1,nodes)-normal(1)*arms(2,nodes)].*weights;
                left=sum(derivative(:,nodes<=16),2);right=sum(derivative(:,nodes>16),2);
            end
        end

        function check = intervalClearance(first,last,shape,targetEpoch,time,duration,margin)
            % Certify positive distance on a linear ego-pose interpolant.
            % The target retains its exact prescribed motion. Adaptive midpoint
            % cuts resolve a Lipschitz lower bound down to half the sampled
            % margin. The other half supplies a finite refinement reserve.
            % This concerns the nominal interpolant, not the continuous plant.
            start=predictiveSafetyGeometry.predictTarget(targetEpoch,time);
            finish=predictiveSafetyGeometry.predictTarget(targetEpoch,time+duration);
            middle=predictiveSafetyGeometry.predictTarget(targetEpoch,time+duration/2);
            speed=max(abs([start(4),finish(4)]));curvature=abs(sin(start(6))/start(7));
            relative=(last(1:2)-first(1:2))/duration ...
                -middle(4)*predictiveSafetyGeometry.direction(middle(3)+middle(6));
            translation=norm(relative)+(abs(start(5))+speed^2*curvature)*duration/2;
            reach=norm(shape(1:2))+norm(shape(3:4));
            targetReach=norm(start(8:9))+norm(start(10:11));
            lipschitz=translation+abs(last(3)-first(3))/duration*reach+speed*curvature*targetReach;
            lipschitz=lipschitz+64*eps(max(1,lipschitz));
            left=predictiveSafetyGeometry.rectangle(first,shape,start(1:3),start(8:11));
            right=predictiveSafetyGeometry.rectangle(last,shape,finish(1:3),finish(8:11));
            check=struct('certified',false,'fractions',zeros(1,0), ...
                'minimumSampledClearance',min(left,right),'lowerBound',Inf,'lipschitz',lipschitz);
            if min(left,right)<margin || min(left,right)<=0,check.lowerBound=0;return;end
            pending=[0,1,left,right];
            while ~isempty(pending)
                row=pending(end,:);pending(end,:)=[];
                bound=min([row(3:4),(row(3)+row(4)-lipschitz*duration*(row(2)-row(1)))/2]);
                bound=bound-64*eps(max([1,row(3:4)]));
                if bound>margin/2,check.lowerBound=min(check.lowerBound,bound);continue;end
                fraction=(row(1)+row(2))/2;
                if fraction==row(1) || fraction==row(2),check.lowerBound=0;return;end
                pose=(1-fraction)*first+fraction*last;
                target=predictiveSafetyGeometry.predictTarget(targetEpoch,time+fraction*duration);
                value=predictiveSafetyGeometry.rectangle(pose,shape,target(1:3),target(8:11));
                check.fractions(end+1)=fraction;
                check.minimumSampledClearance=min(check.minimumSampledClearance,value);
                if value<margin || value<=0,check.lowerBound=0;return;end
                pending=[pending;row(1),fraction,row(3),value;fraction,row(2),value,row(4)]; %#ok<AGROW>
            end
            check.certified=true;
        end

        function frame = roadFrame(lane,~)
            if isfield(lane,'referenceCurve')
                curve=lane.referenceCurve;origin=curve.origin;heading=curve.heading;k=curve.curvature;
            else
                if any(abs(lane.segmentCurvature)>1e-12)
                    error('collisionAvoidanceController:unsupportedReference','Polyline corners cannot define a smooth lane reference.');
                end
                origin=lane.segmentStart(1,:).';heading=atan2(lane.tangent(1,2),lane.tangent(1,1));k=0;
            end
            % Only the given path enters control; optional road widths are metadata.
            frame=[origin;heading;k];
        end

        function curve = validateReferenceCurve(curve)
            required = ["origin", "heading", "curvature", "length"];
            if ~isstruct(curve) || ~isscalar(curve) || ~all(isfield(curve, required))
                error("collisionAvoidanceController:invalidReferenceCurve", ...
                    "A reference curve needs origin, heading, curvature and length.");
            end
            validateattributes(curve.origin, {'double'}, {'real','finite','numel',2});
            validateattributes(curve.heading, {'double'}, {'real','finite','scalar'});
            validateattributes(curve.curvature, {'double'}, {'real','finite','scalar'});
            validateattributes(curve.length, {'double'}, {'real','finite','scalar','positive'});
            if isfield(curve,'curvatureProfile') && ~isempty(curve.curvatureProfile)
                error('collisionAvoidanceController:unsupportedReference','Use a straight or constant-curvature reference.');
            end
            if abs(curve.curvature)*curve.length >= 2*pi
                error("collisionAvoidanceController:invalidReferenceCurve", ...
                    "The finite arc must have less than one complete revolution.");
            end
            curve.origin = curve.origin(:);
        end

        function [position, heading] = referencePose(station, lateral, curve)
            heading = curve.heading+curve.curvature*station;
            if curve.curvature == 0
                position = curve.origin+[cos(curve.heading);sin(curve.heading)]*station;
            else
                position = curve.origin+[sin(heading)-sin(curve.heading); ...
                    cos(curve.heading)-cos(heading)]/curve.curvature;
            end
            position = position+[-sin(heading);cos(heading)].*lateral;
        end

        function projection = projectReferenceCurve(position, curve, stationHint)
            if nargin<3,stationHint=[];end
            if curve.curvature == 0
                station = [cos(curve.heading),sin(curve.heading)]*(position-curve.origin);
            else
                center = curve.origin+[-sin(curve.heading);cos(curve.heading)]/curve.curvature;
                radial = position-center;
                heading = atan2(curve.curvature*radial(1,:),-curve.curvature*radial(2,:));
                middle = curve.heading+curve.curvature*curve.length/2;
                station = curve.length/2+atan2(sin(heading-middle),cos(heading-middle))/curve.curvature;
                if ~isempty(stationHint)
                    period=2*pi/abs(curve.curvature);
                    station=station+period*round((stationHint-station)/period);
                end
            end
            % The analytic reference continues beyond the display arc. On a
            % circle the optional station hint unwraps the projected coordinate.
            [point,heading] = predictiveSafetyGeometry.referencePose(station,0,curve);
            lateral = sum([-sin(heading);cos(heading)].*(position-point),1);
            projection = struct("point",point,"heading",heading, ...
                "station",station,"lateralPosition",lateral);
        end

        function projection = project(position, lane, stationHint)
            if nargin<3,stationHint=[];end
        % predictiveSafetyGeometry.project Project one point or columns of points onto a lane polyline.
        %
        % lane is the parsed centerline structure (segment starts, segments,
        % lengths, unit tangents, per-segment curvature and the cumulative
        % station of every segment start). Returns the closest polyline point
        % with the path heading there, the STATION s of the projection along
        % the centerline, and the signed left-positive lateral offset d - the
        % path coordinates (s, d) of the point.

            if isfield(lane, "referenceCurve")
                projection = predictiveSafetyGeometry.projectReferenceCurve(reshape(position,2,[]),lane.referenceCurve,stationHint);
                return;
            end
            if all(abs(lane.tangent-lane.tangent(1,:))<1e-12,'all')
                tangent=lane.tangent(1,:).';lateral=[-tangent(2);tangent(1)];
                station=tangent.'*(reshape(position,2,[])-lane.segmentStart(1,:).');
                point=lane.segmentStart(1,:).'+tangent*station;
                projection=struct('point',point,'heading',atan2(tangent(2),tangent(1))+zeros(size(station)), ...
                    'station',station,'lateralPosition',lateral.'*(reshape(position,2,[])-point));
                return;
            end
            position=reshape(position,2,[]);values=zeros(5,size(position,2));
            for pointIdx=1:size(position,2)
                values(:,pointIdx)=localProjection(position(:,pointIdx),lane);
            end
            projection = struct("point", values(1:2, :), "heading", values(3, :), ...
                "station", values(4, :), "lateralPosition", values(5, :));
        end



    end
end

function projection=localArcProjectionLower(angle,ceiling,arc,curvature)
    % A tangent at arc coordinate s has projection at least
    % cos(min(ceiling,angle+curvature*s)). Its integral is concave in s.
    if curvature==0
        projection=cos(angle).*arc;
        return
    end
    lengthToLimit=min(arc,(ceiling-angle)/curvature);
    halfTurn=curvature*lengthToLimit/2;
    sincValue=ones(size(halfTurn));moving=halfTurn~=0;
    sincValue(moving)=sin(halfTurn(moving))./halfTurn(moving);
    projection=lengthToLimit.*sincValue.*cos(angle+halfTurn)+(arc-lengthToLimit).*cos(ceiling);
end

function arc=localMomentArc(b,tau)
    duration=tau;
    if b<0,duration=min(duration,-1/b);end
    arc=duration.*(1+b*duration/2);
end

function [lo,hi]=localCosRange(a,b)
    lo=min(cos(a),cos(b));hi=max(cos(a),cos(b));
    hi(ceil(a/(2*pi))<=floor(b/(2*pi)))=1;
    lo(ceil((a-pi)/(2*pi))<=floor((b-pi)/(2*pi)))=-1;
end

function area=localSingleLabelIntegral(rows)
    % The hull and the two endpoint witnesses share one quadratic term.
    % Their lower envelope changes only at the three affine crossings.
    n=size(rows,1);
    offset=[zeros(n,1),rows(:,[5,7])];slope=[zeros(n,1),rows(:,[6,8])];
    pairs=[1,1,2];other=[2,3,3];
    cuts=(offset(:,pairs)-offset(:,other))./(slope(:,other)-slope(:,pairs));
    cuts(~(cuts>0 & cuts<1))=1;
    edges=[zeros(n,1),sort(cuts,2),ones(n,1)];
    left=edges(:,1:end-1);right=edges(:,2:end);
    mid=(left+right)/2;
    [~,winner]=min(reshape(offset,n,1,3)+mid.*reshape(slope,n,1,3),[],3);
    index=(1:n).'+(winner-1)*n;
    constant=rows(:,1)+offset(index);linear=rows(:,2)+slope(index);
    quadratic=rows(:,3);cap=rows(:,4);
    % Split each winning piece at its crossings with zero and the cap.
    % Use the stable quadratic formula, including linear and double roots.
    c=cat(3,constant,constant-cap);
    scale=max(max(abs(linear),abs(quadratic)),abs(c));
    scale(scale==0)=1;
    a=quadratic./scale;b=linear./scale;c=c./scale;
    discriminant=b.^2-4*a.*c;
    signB=ones(size(b));signB(b<0)=-1;
    q=-(b+signB.*sqrt(max(0,discriminant)))/2;
    first=q./a;second=c./q;
    second(q==0)=0;
    roots=cat(3,first,second);
    realRoots=discriminant>=0;
    roots(~(cat(3,realRoots,realRoots) & roots>left & roots<right))=Inf;
    edges=cat(3,left,sort(min(roots,right),3),right);
    dt=diff(edges,1,3);mid=edges(:,:,1:end-1)+dt/2;
    value=constant+mid.*(linear+mid.*quadratic);
    % The exact quadratic mean on a piece is its midpoint value plus
    % curvature * width^2 / 12. Constant clipped pieces need no correction.
    meanValue=min(cap,max(0,value))+(value>0 & value<cap).*quadratic.*dt.^2/12;
    guard=256*eps*max(max(abs(constant),abs(linear)),max(abs(quadratic),cap));
    guard(linear==0 & quadratic==0)=0;
    pieces=max(0,sum(meanValue.*dt,3))+guard.*(right-left);
    area=sum(min(cap.*(right-left),pieces),2);
end

function interval=localIntervalIntersection(first,second)
    interval=[max(first(1),second(1));min(first(2),second(2))];
    tolerance=64*eps(max(1,max(abs([first(:);second(:)]))));
    assert(interval(1)<=interval(2)+tolerance, ...
        'collisionAvoidanceController:inconsistentTargetPredictionSet', ...
        'Successive observer enclosures contradict the constant-parameter target model.');
    if interval(1)>interval(2),interval(:)=mean(interval);end
end

function [distance,normal,hessian]=localBoundaryDistance(position,chain)
    points=chain.points;starts=points(1:end-1,:);segments=diff(points);lengths=vecnorm(segments,2,2);
    tangent=segments./lengths;projection=sum((position.'-starts).*tangent,2);
    low=zeros(size(lengths));high=lengths;
    if chain.extendStart,low(1)=-Inf;end
    if chain.extendEnd,high(end)=Inf;end
    along=min(high,max(low,projection));
    nearest=starts+along.*tangent;delta=position.'-nearest;
    [squared,index]=min(sum(delta.^2,2));magnitude=sqrt(squared);
    inward=[-tangent(index,2);tangent(index,1)];
    endpoint=abs(along(index))<1e-10 || abs(along(index)-lengths(index))<1e-10;
    vertex=[];
    if abs(along(index))<1e-10,vertex=index;
    elseif abs(along(index)-lengths(index))<1e-10,vertex=index+1;end
    adjacent=[];
    if ~isempty(vertex) && vertex>1 && vertex<size(points,1)
        adjacent=vertex-1:vertex;
    elseif ~isempty(vertex) && norm(points(1,:)-points(end,:))<1e-10
        adjacent=[size(tangent,1),1];
    end
    if ~isempty(adjacent)
        inward=[-sum(tangent(adjacent,2));sum(tangent(adjacent,1))];
        if norm(inward)>1e-10,inward=inward/norm(inward);else,inward=[-tangent(index,2);tangent(index,1)];end
    end
    signDistance=sign(delta(index,:)*inward);if signDistance==0,signDistance=1;end
    distance=signDistance*magnitude;normal=inward;hessian=zeros(2);
    if endpoint && magnitude>1e-8
        radial=delta(index,:).'/magnitude;normal=signDistance*radial;
        hessian=signDistance*(eye(2)-radial*radial.')/magnitude;
    end
end

function [best,compatible]=localAccelerationProjection(preferred,normal,lower)
    % Exact Euclidean projection onto compatible 2-D halfplanes. Enumerate
    % zero, one or two active lines, not trajectory candidates or an NLP.
    best=preferred;compatible=all(normal*preferred>=lower-1e-9);
    if compatible,return;end
    bestCost=Inf;leastDeficit=max([0;lower-normal*preferred]);least=preferred;
    count=size(normal,1);
    for i=1:count
        candidate=preferred+(lower(i)-normal(i,:)*preferred)*normal(i,:).';
        consider(candidate,true);
        for j=i+1:count
            pair=normal([i,j],:);
            if abs(det(pair))>1e-6,consider(pair\lower([i,j]),false);end
        end
    end
    compatible=isfinite(bestCost);if ~compatible,best=least;end
    function consider(candidate,individual)
        deficit=max([0;lower-normal*candidate]);cost=sum((candidate-preferred).^2);
        % An intersection of nearly parallel incompatible lines can be
        % arbitrarily far away. Such a pair is useful only when it actually
        % satisfies ALL rows; it cannot become an infeasible fallback.
        if individual && deficit<leastDeficit,leastDeficit=deficit;least=candidate;end
        if deficit<=1e-8 && cost<bestCost,best=candidate;bestCost=cost;end
    end
end

function hull=localVertexHull(vertices)
    % Build the CCW hull of the two endpoint difference sets. The input
    % contains many collinear material-point pairs. Keep only the outer
    % endpoints of each collinear run, with their original vertex indices.
    [~,order]=sortrows(vertices.');
    count=numel(order);
    chain=zeros(2*count,1);
    used=0;
    for pass=1:2
        first=used+1;
        for step=1:count
            if pass==1
                vertex=order(step);
            else
                vertex=order(count+1-step);
            end
            while used>first
                a=vertices(:,chain(used-1));
                ab=vertices(:,chain(used))-a;
                ac=vertices(:,vertex)-a;
                if ab(1)*ac(2)>ab(2)*ac(1),break;end
                used=used-1;
            end
            used=used+1;
            chain(used)=vertex;
        end
        if pass==1,used=used-1;end
    end
    hull=chain(1:used);
end

function kernel=localSweptKernel()
    persistent handle checked
    if isempty(checked)
        checked=true;
        folder=fullfile(fileparts(fileparts(fileparts(mfilename('fullpath')))),'solver','controller');
        if isfile(fullfile(folder,['sweptHullBatchKernelMex.',mexext]))
            previous=addpath(folder);cleanup=onCleanup(@()path(previous));
            candidate=@sweptHullBatchKernelMex;
            shape=[2.4;.95;.3;-.1];x=[0,1,4;0,.2,.3;.2,-.3,.1];
            q=zeros(11,3);q(1:3,:)=[-2,4,9;-1,.3,2;-.2,.1,.4];q(8:11,:)=repmat(shape,1,3);
            try
                [gap,left,right]=candidate(x,q,shape,1:2);
                for j=1:2
                    cols=j+(0:1);
                    [d,g0,g1]=predictiveSafetyGeometry.sweptRectangleDual(x(:,cols),q(:,cols),shape);
                    residual=[gap(j)-d;left(:,j)-g0;right(:,j)-g1];
                    if any(~isfinite(residual)) || max(abs(residual))>1e-10,kernel=[];return;end
                end
                handle=candidate;
            catch
                % Keep the scalar evaluation when the binary is incompatible.
            end
        end
    end
    kernel=handle;
end

function kernel=localClearanceKernel()
    % The build compiles this same dual evaluation one pose pair at a time.
    persistent handle checked
    if isempty(checked)
        checked=true;handle=[];
        folder=fullfile(fileparts(fileparts(fileparts(mfilename('fullpath')))),'solver','controller');
        if isfile(fullfile(folder,['clearanceBatchKernelMex.',mexext]))
            previous=addpath(folder);cleanup=onCleanup(@()path(previous));
            candidate=@clearanceBatchKernelMex;
            shape=[2.4;.95;.3;-.1];
            x=[0,0,1;0,0,1;0,0,.3];
            q=zeros(11,3);q(1:3,:)=[1,10,6;.1,-3,2;0,0,-.2];q(8:11,:)=repmat(shape,1,3);
            [expected,gradient]=predictiveSafetyGeometry.rectangleClearanceNumeric(x,q,shape);
            values=predictiveSafetyGeometry.rectangleClearanceNumeric(x,q,shape);
            try
                [d,g]=candidate(x,q,shape,true);
                if isequal(d,expected) && isequal(g,gradient) && isequal(candidate(x,q,shape,false),values)
                    handle=candidate;
                end
            catch
                % An incompatible binary leaves the MATLAB implementation active.
            end
        end
    end
    kernel=handle;
end

function kernel=localKernel()
    % Load the distance kernel for geometric evaluations.
    persistent handles checked
    if isempty(checked)
        checked=true;handles=[];
        native=fullfile(fileparts(fileparts(fileparts(mfilename('fullpath')))),'solver','controller');
        if isfile(fullfile(native,['rectangleKernelMex.',mexext]))
            previous=addpath(native);candidate=struct('rectangle',@rectangleKernelMex);
            shape=[2.4;.95;.3;-.1];same=true;
            for poseT=[[9;4;2.1],[1.5;.8;.6],[-30;12;-1.3]]
                poseE=[.4;-.3;.25];
                [d,n]=predictiveSafetyGeometry.rectangleNumeric(poseE,shape,poseT,shape);
                [dk,nk]=candidate.rectangle(poseE,shape,poseT,shape);
                same=same && isequal({d,n},{dk,nk});
            end
            path(previous);
            if same,handles=candidate;
            else
                warning('collisionAvoidanceController:staleGeometryKernel', ...
                    'The compiled geometry kernels differ from the source and are not used. Rebuild them with buildControllerKernels.');
            end
        end
    end
    kernel=handles;
end

function [distance,point]=localPointSegment(vertex,first,last)
    edge=last-first;alpha=min(1,max(0,(vertex-first).'*edge/(edge.'*edge)));
    point=first+alpha*edge;distance=norm(vertex-point);
end

function candidate=localVelocityObstacleRollout(model,data,durations,collectDiagnostics)
    cfg=model.cfg;h=cfg.controller.sampleTime;count=numel(durations);
    candidate=struct('states',zeros(6,count+1),'inputs',zeros(2,count), ...
        'gaps',zeros(1,count+1),'nominalGaps',zeros(1,count+1), ...
        'releaseNode',NaN,'stateViolation',0,'fieldActive',false, ...
        'maximumDeviation',0,'completion',"requestedHorizon");
    candidate.states(:,1)=model.initialState;
    hasCover=isfield(model,'motionCover') && ~isempty(model.motionCover) && ~isempty(model.motionCover.boxes);
    nodes=1+round([0,cumsum(durations)]/h);
    boxes=zeros(11,0);velocities=zeros(2,4,0);
    if hasCover
        boxes=model.motionCover.boxes(:,nodes);co=cos(boxes(3,:));si=sin(boxes(3,:));
        sign=[1,-1,1,-1;1,1,-1,-1];
        velocities=zeros(2,4,count);
        for k=1:4
            body=boxes(10:11,:)+sign(:,k).*boxes(8:9,:);
            points=boxes(1:2,:)+[co.*body(1,:)-si.*body(2,:);si.*body(1,:)+co.*body(2,:)];
            velocities(:,k,:)=reshape(diff(points,1,2)./durations,2,1,count);
        end
    end
    prior=model.previousInput;encounterEnded=false;
    for index=1:count+1
        if mod(index,8)==1,localPlannerDeadline(model);end
        x=candidate.states(:,index);target=data.target(:,index);
        if hasCover
            node=nodes(index);
            target=boxes(:,index);
            pose=target(1:3);
            if isfield(model.motionCover,'rangePose'),pose=model.motionCover.rangePose(:,node);end
            range=predictiveSafetyGeometry.targetEnvelopeRange(x,pose,model.motionCover.centers(:,node));
            outside=range>cfg.collision.encounterRangeMeters;
        else
            outside=norm(x(1:2)-target(1:2))-data.reserve-data.support.ballRadius(index)>cfg.collision.encounterRangeMeters;
        end
        if index>1 && outside && norm(model.initialState(1:2)-model.target(1:2))<=cfg.collision.encounterRangeMeters
            encounterEnded=true;
        end
        % The route attracts the seed; road boundaries also shape it.
        projection=predictiveSafetyGeometry.project(x(1:2),model.lane);
        if collectDiagnostics
            if encounterEnded
                gap=Inf;nominal=Inf;
            else
                [gap,nominal]=localPlannerGap(x,target,data,index);
            end
            candidate.gaps(index)=gap;candidate.nominalGaps(index)=nominal;
            candidate.stateViolation=max(candidate.stateViolation,localPlannerStateViolation(x,model));
            candidate.maximumDeviation=max(candidate.maximumDeviation,abs(projection.lateralPosition));
        end
        if index>count,break;end
        % Route attraction is the preferred acceleration BEFORE obstacle
        % and boundary correction. Never overwrite longitudinal obstacle
        % acceleration with a cruise-speed request afterwards.
        acceleration=predictiveSafetyGeometry.routeAcceleration(x,projection,model);
        if ~encounterEnded
            margin=data.reserve+data.support.ballRadius(index);offsets=zeros(2,0);
            if hasCover && index>1
                vt=target(4)*predictiveSafetyGeometry.direction(target(3)+target(6));
                arm=[cos(target(3)),-sin(target(3));sin(target(3)),cos(target(3))]*target(10:11);
                vt=vt+target(4)*sin(target(6))/target(7)*[-arm(2);arm(1)];
                offsets=velocities(:,:,index-1)-vt;
            end
            [acceleration,field]=predictiveSafetyGeometry.velocityObstacleField(x,target,cfg,acceleration,margin,offsets);
            active=field.active;
            candidate.fieldActive=candidate.fieldActive || active;
            if ~active && candidate.fieldActive && isnan(candidate.releaseNode),candidate.releaseNode=index-1;end
        end
        if ~isfield(model.road,'boundaryObservation')
            acceleration=predictiveSafetyGeometry.wallGuidance(x,acceleration,model);
        end
        if isfield(model.road,'boundaryObservation')
            acceleration=predictiveSafetyGeometry.roadBoundaryGuidance(x,acceleration,model);
        end
        u=nonlinearBicycleModel.accelerationGuidance(x,acceleration,prior,cfg,1,true,true);
        u(1)=min(cfg.outputFeedback.steeringMaximum,max(-cfg.outputFeedback.steeringMaximum,u(1)));
        candidate.inputs(:,index)=u;
        if index==count && ~collectDiagnostics,break;end
        next=nonlinearBicycleModel.sample(x,u,cfg,[],durations(index));
        candidate.states(:,index+1)=next;prior=u;
    end
end

function violation=localPlannerStateViolation(x,model)
    cfg=model.cfg;
    violation=max([0,cfg.model.speedMinimum-x(4),x(4)-cfg.model.speedMaximum, ...
        abs(x(5))-cfg.model.lateralVelocityMaximum,abs(x(6))-cfg.model.yawRateMaximum]);
    if x(4)>cfg.model.brakeHoldSpeed
        violation=max(violation,abs(x(5))-tan(cfg.model.sideslipMaximum)*x(4));
    end
    if ~isempty(model.road.lateralClearance)
        body=cfg.vehicle.rectangleOffset+[cfg.vehicle.length/2;cfg.vehicle.width/2].*[1,1,-1,-1;1,-1,1,-1];
        rotation=[cos(x(3)),-sin(x(3));sin(x(3)),cos(x(3))];
        projection=predictiveSafetyGeometry.project(x(1:2)+rotation*body,model.lane);
        violation=max([violation,max(projection.lateralPosition)-model.road.lateralClearance(2), ...
            -min(projection.lateralPosition)-model.road.lateralClearance(1)]);
    end
end

function [gap,nominal]=localPlannerGap(x,target,data,index)
    re=[cos(x(3)),-sin(x(3));sin(x(3)),cos(x(3))];
    rt=[cos(target(3)),-sin(target(3));sin(target(3)),cos(target(3))];
    center=x(1:2)+re*data.shape(3:4)-target(1:2)-rt*target(10:11);
    [nominal,n]=localSignedNormal(center,data.shape(1:2),target(8:9),x(3),target(3));
    normal=n.';
    targetReserve=predictiveSafetyGeometry.targetSupportFromData(data.support,index,normal);
    egoSupport=predictiveSafetyGeometry.rotationSupport(data.shape,x(3),data.egoYawRadius,-normal);
    targetSupport=predictiveSafetyGeometry.rotationSupport(target(8:11),target(3),data.targetYawRadius(index),normal);
    gap=normal*(x(1:2)-target(1:2))-egoSupport-targetSupport ...
        -sum(abs(normal*data.generator(1:2,:)),2)-targetReserve;
end

function [gap,n]=localSignedNormal(delta,half,other,angleE,angleT)
    if isequal(half,other)
        [gap,n]=predictiveSafetyGeometry.congruentClearance(delta,angleE,angleT,half);
    else
        q=zeros(11,1);q(3)=angleT;q(8:9)=other;
        [gap,g]=predictiveSafetyGeometry.rectangleClearance([delta;angleE],q,[half;0;0]);
        n=g(1:2);
    end
end

function summary=localCandidateSummary(candidate)
    summary=struct( ...
        'minimumGap',min(candidate.gaps),'nominalMinimumGap',min(candidate.nominalGaps), ...
        'stateViolation',candidate.stateViolation, ...
        'releaseNode',candidate.releaseNode,'maximumDeviation',candidate.maximumDeviation, ...
        'completion',candidate.completion);
end

function localPlannerDeadline(model)
    if isfield(model,'solveTimer') && toc(model.solveTimer)>=model.solveTimeLimitSeconds
        error('collisionAvoidanceController:timeBudgetExceeded','The velocity-obstacle guide exhausted its time budget.');
    end
end


function values = localProjection(position, lane)
    offset = position(:).'-lane.segmentStart;
    fraction = sum(offset.*lane.segment, 2)./lane.segmentLength.^2;
    fraction = min(max(fraction, 0.0), 1.0);
    projectedPoint = lane.segmentStart+fraction.*lane.segment;
    delta = position(:).'-projectedPoint;
    distanceSquared = sum(delta.^2, 2);
    [~, segmentIdx] = min(distanceSquared);
    tangent = lane.tangent(segmentIdx, :);
    selectedDelta = delta(segmentIdx, :);
    values = [projectedPoint(segmentIdx, :).'; atan2(tangent(2), tangent(1)); ...
        lane.segmentStation(segmentIdx)+fraction(segmentIdx)*lane.segmentLength(segmentIdx); ...
        tangent(1)*selectedDelta(2)-tangent(2)*selectedDelta(1)];
end

function distance = localForwardTravel(speed,acceleration,time)
    if acceleration < 0
        time = min(time,-speed/acceleration);
    end
    distance = time.*(speed+acceleration*time/2);
end
