classdef terminalSafeSet
%terminalSafeSet Collision-free terminal continuation and shared CLF and geometry utilities.
    methods (Static)
        function proof = ellipsoidHandoff(ego,tube,center,radius,shapes,contract,cfg)
            % Conditional neutral model. For each state in terminalDomain
            % [relative ego yaw;vx;vy;r], the caller assumes admissibility
            % forever and a footprint projection <= egoSupport + egoSlope*t
            % relative to the handoff ego center along the supplied normal.
            [n,slope,cost] = terminalSafeSet.neutralPlane(tube,shapes,contract);
            [lo,hi] = bounds(ego(3:6));
            domain = all(lo>=contract.terminalDomain(:,1) & hi<=contract.terminalDomain(:,2));
            % Check the necessary instantaneous part of the assumed envelope.
            current = predictiveSafetyGeometry.rotationSupport(shapes(:,1), ...
                (lo(1)+hi(1))/2,(hi(1)-lo(1))/2,n.');
            domain = domain && current<=contract.egoSupport;
            projection = n.'*[real(center);imag(center)]-radius;
            gap = projection-cost;
            [lb,ub] = nonlinearBicycleModel.inputBounds(cfg);
            domain = domain && all(lb<=0 & ub>=0);
            proof = struct('valid',domain && isfinite(gap) && gap>=cfg.outputFeedback.clearanceMeters, ...
                'input',terminalSafeSet.continuationControl(cfg,true),'normal',n, ...
                'gap',gap,'domain',contract.terminalDomain,'egoSupport',contract.egoSupport, ...
                'egoSlope',slope);
        end

        function [n,slope,cost] = neutralPlane(tube,shapes,contract)
            % Constant part of the terminal dual row, in the original frame.
            n = contract.normal/norm(contract.normal);
            slope = 0;
            if isfield(contract,'egoSlope')
                slope = contract.egoSlope;
                validateattributes(slope,{'double'},{'scalar','real','finite','nonnegative'});
            end
            support = predictiveSafetyGeometry.rotationSupport(shapes(:,2), ...
                tube.yaw(end),tube.yawRadius(end),-n.');
            speed = tube.speed(2,end);
            a = tube.acceleration(2);
            k = max(abs(tube.curvature));
            arm = norm(shapes(1:2,2))+norm(shapes(3:4,2));
            travel = Inf;
            if speed==0
                travel = 0;
            elseif a<0
                travel = speed^2/(-2*a);
            end
            if prod(tube.curvature)>0
                travel = min(travel,2/min(abs(tube.curvature)));
            end
            if slope>0
                % A straight target must keep up with the moving support
                % plane even at its least favorable speed and course.
                loss = Inf;
                if k==0 && tube.acceleration(1)>=0 && tube.speed(1,end)>0
                    angleError = abs(angle(exp(1i*(tube.course(end)-atan2(n(2),n(1)))))) ...
                        +tube.courseRadius(end);
                    if angleError<pi/2 && tube.speed(1,end)*cos(angleError)>=slope
                        loss = 0;
                    end
                end
            elseif isfinite(travel)
                % The circle diameter bounds center displacement only.
                rotation = pi;
                if a<0,rotation = min(pi,k*speed^2/(-2*a));end
                if speed==0 || k==0,rotation = 0;end
                loss = travel+2*arm*sin(rotation/2);
            elseif k==0 && abs(angle(exp(1i*(tube.course(end)-atan2(n(2),n(1)))))) ...
                    +tube.courseRadius(end)<=pi/2
                loss = 0;
            else
                loss = Inf;
            end
            cost = support+loss+contract.egoSupport;
        end

        function [n,slope,cost,entrySupport] = tubeNeutralPlane(tube,shapes,contract)
            % Use the same neutral law and preserve the original sufficient
            % plane whenever the tighter time-dependent bound is unavailable.
            [n,slope,cost] = terminalSafeSet.neutralPlane(tube,shapes,contract);
            transient = 0;
            decay = 1;
            if isfield(contract,'egoTransient')
                transient = contract.egoTransient(1);
                decay = contract.egoTransient(2);
            end
            entrySupport = contract.egoSupport-transient;
            speed = tube.speed(1,end);
            acceleration = tube.acceleration(1);
            if speed<=0 || acceleration<0,return;end
            direction = tube.course(end)-atan2(n(2),n(1));
            if all(tube.curvature==0)
                angleError = abs(angle(exp(1i*direction)))+tube.courseRadius(end);
                if angleError>=pi/2,return;end
                cosine = cos(angleError);
                reserve = terminalSafeSet.straightReserve(slope-cosine*speed, ...
                    cosine*acceleration,transient,decay);
                support = predictiveSafetyGeometry.rotationSupport(shapes(:,2), ...
                    tube.yaw(end),tube.yawRadius(end),-n.');
                cost = min(cost,entrySupport+support+reserve);
            elseif slope==0 && prod(tube.curvature)>0
                % For each fixed turn radius, enclose the center projection
                % and the largest corner radius about that center separately.
                turn = sign(tube.curvature(1));
                angleError = abs(angle(exp(1i*(direction+turn*pi/2))))+tube.courseRadius(end);
                cosine = cos(min(pi,angleError));
                radius = 1./abs(tube.curvature(:));
                shape = shapes(:,2);
                vertices = shape(3:4)+shape(1:2).*[-1,1,1,-1;-1,-1,1,1];
                [~,~,opposite] = predictiveSafetyGeometry.rotationSupport(shape, ...
                    tube.yaw(end)-tube.course(end),tube.yawRadius(end)+tube.courseRadius(end),[0 -turn]);
                arms = sqrt(max(0,radius.^2+sum(vertices.^2,1)+2*radius*opposite));
                % The projected floor is concave in radius. Check both ends.
                floorProjection = min(radius*cosine-max(arms,[],2));
                cost = min(cost,contract.egoSupport-floorProjection);
            end
        end

        function cost = arcHandoff(tube,shapes,contract,clearance)
            % Optional contract from transfer onward: positive speed along
            % the same curvature, and the whole ego footprint in a fixed disk.
            % The target orbit stays outside the inflated disk even at k=0.
            reach = contract.arcHandoff(1);
            range = contract.arcHandoff(2);
            cost = Inf;
            if tube.speed(1,end)<=0 || reach<norm(shapes(1:2,1)+abs(shapes(3:4,1)))
                return
            end
            n = contract.normal/norm(contract.normal);
            lateral = tube.course(end)+pi/2;
            angleError = abs(angle(exp(1i*(lateral-atan2(n(2),n(1))))));
            angleError = min(angleError,pi-angleError)+tube.courseRadius(end);
            chord = 2*sin(min(pi,angleError)/2);
            arm = norm(shapes(1:2,2)+abs(shapes(3:4,2)));
            inflated = reach+arm+clearance;
            k = max(abs(tube.curvature));
            % With |p|<=range and |p|>=inflated at entry, the adverse
            % sign of curvature costs k*(range^2-inflated^2)/2.
            if range<inflated || k*inflated>=1,return;end
            cost = reach+arm+chord*range+k*(range^2-inflated^2)/2;
        end

        function [axes,loss] = directionalHandoff(tube,shapes,contract,clearance)
            % Entry contract [forward m, lateral plus footprint m, range m,
            % post-transfer yaw center rad, yaw half-width rad].
            a = contract.directionalHandoff;
            axes = [];
            loss = Inf;
            k = max(abs(tube.curvature));
            radius = vecnorm(shapes(1:2,:)+abs(shapes(3:4,:)));
            d = a(2)+radius(2)+clearance;
            spread = tube.courseRadius(end);
            if tube.speed(1,end)<=0 || a(2)<radius(1) || a(3)<d || k*d>=1 || ...
                    spread>=pi/2 || a(5)>=pi/2 || any(abs(contract.terminalDomain(1,:)-a(4))>a(5))
                return
            end
            lateral = tube.course(end)+pi/2;
            if [cos(lateral) sin(lateral)]*contract.normal(:)<0
                lateral = lateral+pi;
            end
            angles = lateral+[-spread spread];
            normals = repmat([cos(angles);sin(angles)],1,3);
            vertices = a(1)*exp(1i*a(4))*[0 1+1i*tan(a(5)) 1-1i*tan(a(5))];
            q = repelem([real(vertices);imag(vertices)],1,2);
            axes = normals+k*q;
            loss = (sum(normals.*q,1)+a(2)+radius(2)+k/2*(a(3)^2+sum(q.^2,1)-d^2)).';
        end

        function reserve = straightReserve(b,a,transient,decay)
            % Supremum of b*t-a*t^2/2 + transient*(1-exp(-decay*t)).
            if b+transient*decay<=0
                reserve = 0;
            elseif a==0
                if b>0
                    reserve = Inf;
                elseif b==0
                    reserve = transient;
                else
                    t = log(-transient*decay/b)/decay;
                    reserve = b*t-transient*expm1(-decay*t);
                end
            elseif transient==0
                reserve = b^2/(2*a);
            else
                % A tangent to the transient gives an upper bound at every
                % iterate. Evaluating at an approximate maximizer alone does not.
                lo = 0;
                hi = (b+transient*decay)/a;
                for j = 1:40
                    t = (lo+hi)/2;
                    if b-a*t+transient*decay*exp(-decay*t)>0
                        lo = t;
                    else
                        hi = t;
                    end
                end
                slope = transient*decay*exp(-decay*t);
                reserve = -transient*expm1(-decay*t)-slope*t+max(0,b+slope)^2/(2*a);
            end
        end

        function law = directionalLaw(observer,contract,shapes,cfg)
            % Freeze the axis for a hold or for the entire policy.
            f = contract.feedback;
            assert(~isfield(f,'windows') || isfield(f,'neutral'), ...
                'ellipsoidPcbf:layers','Innovation windows require a ranked policy.');
            h = cfg.controller.sampleTime;
            validateattributes(f.lambda,{'double'},{'scalar','real','finite','>=',h});
            validateattributes(f.eta,{'double'},{'scalar','real','finite','>=',0,'<',1});
            validateattributes(f.accelerationBound,{'double'},{'scalar','real','finite','nonnegative'});
            validateattributes(f.actions,{'double'},{'2d','nrows',2,'nonempty','real','finite'});
            count = size(f.cells,1);
            assert(count==12 || (count==13 && isfield(observer.cfg,'flow')), ...
                'ellipsoidPcbf:feedback','Signed acceleration requires the continuous observer.');
            validateattributes(f.cells,{'double'},{'size',[count 2 size(f.actions,2)],'real','finite'});
            law.signed = count==13;
            assert(all(f.cells(:,1,:)<=f.cells(:,2,:),'all') && isa(f.enclose,'function_handle'), ...
                'ellipsoidPcbf:feedback','Require ordered cells and a joint reach enclosure.');
            o = onlineNrmmTrackingRuntime("ellipsoidOutput",observer);
            n = contract.normal/norm(contract.normal);
            law.resetBodyAxis = false;
            if isfield(f,'resetBodyAxis')
                validateattributes(f.resetBodyAxis,{'logical'},{'scalar'});
                law.resetBodyAxis = f.resetBodyAxis;
            end
            law.normal = complex(n(1),n(2));
            if ~law.resetBodyAxis
                law.normal = o.heading*law.normal;
            end
            law.lambda = f.lambda;
            law.eta = f.eta;
            law.accelerationBound = f.accelerationBound;
            law.distance = cfg.outputFeedback.clearanceMeters ...
                +predictiveSafetyGeometry.rotationSupport(shapes(:,1),0,pi,n.') ...
                +predictiveSafetyGeometry.rotationSupport(shapes(:,2),0,pi,-n.');
            law.threshold = law.distance+f.lambda*h*f.accelerationBound/2;
            law.h = h;
            law.innovationFloor = observer.cfg.innovationFloor;
            law.continuous = isfield(observer.cfg,'flow');
            law.moment = f.lambda*h+h^2/2;
            law.rows = [1 0 0;1 f.lambda 0;1-f.eta f.lambda*(1-f.eta)+h law.moment];
            c = observer.cfg;
            a = c.targetAccelerationMax;
            omega = c.curvatureMax*c.targetSpeedMax;
            lateral = omega*c.targetSpeedMax;
            law.targetBound = hypot(a,lateral);
            law.jerkLoss = omega*hypot(3*a,lateral)*(f.lambda*h^2/2+h^3/6);
            law.cells = f.cells;
            law.actions = f.actions;
        end

        function [summary,targetLower] = directionalSummary(observer,yawRate,previous,law)
            % Enclose the axis rotation separately from the joint row support.
            o = onlineNrmmTrackingRuntime("ellipsoidOutput",observer);
            % In reset mode the actual physical axis is R_E(t_i)*m.
            % Entry is retested in this frame at every successor.
            if law.resetBodyAxis
                n = law.normal;
                axisChord = 0;
            else
                n = conj(o.heading)*law.normal;
                axisChord = o.headingChord;
            end
            rows = law.rows;
            a = observer.cfg.targetAccelerationMax;
            jump = a*(o.speedLower<=a*law.h);
            targetLower = -law.targetBound;
            if isfield(observer.cfg,'flow')
                [coef,loss] = nrmmTargetParameters.prediction(o,observer.cfg,law.h,law.lambda);
                rows = [rows(1:2,:);repmat(rows(3,:),numel(coef),1)];
                rows(3:end,3) = coef;
                signed = nrmmTargetParameters.signedAcceleration(o.parameterBox,o, ...
                    o.upcoming,law.h,n,axisChord,law.targetBound);
                targetLower = max(signed,real(conj(n)*o.x(3))-axisChord*abs(o.x(3)) ...
                    -o.rx(3)-observer.cfg.flow.jerk*law.h-jump);
            else
                loss = law.jerkLoss+jump*law.moment;
            end
            nominal = rows*observer.x;
            support = vecnorm(chol(observer.p)*rows.').';
            low = real(conj(n)*nominal)-axisChord*abs(nominal)-support;
            % Maximize complete lower bounds, including each row's offset.
            low = [low(1:2);max(low(3:end)-loss(:))-(1-law.eta)*law.threshold];
            summary = [low;real(o.v);imag(o.v);o.rv;yawRate;real(n);imag(n);axisChord;previous];
            if isfield(law,'signed') && law.signed
                summary(13) = targetLower;
            end
        end

        function proof = feedbackHandoff(plan,contract,shapes,cfg)
            % enclose(ctx,0) covers every possible terminal observation.
            % enclose(ctx,j) covers every successor from the entire jth
            % information cell under its action. Each page bounds
            % directionalSummary in row order. Soundness of this supplied
            % reach map, including sensing availability, is a premise.
            assert(~isfield(contract.feedback,'maxLoss') || isfield(contract.feedback,'neutral'), ...
                'ellipsoidPcbf:layers','Predictive feedback requires a neutral successor certificate.');
            law = terminalSafeSet.directionalLaw(plan.root,contract,shapes,cfg);
            proof = struct('valid',false,'law',law);
            [lo,hi] = bounds(plan.entries{end}(3:6));
            % A one-step branching root need not yet meet the neutral domain.
            if ~isfield(contract.feedback,'maxLoss') && ...
                    any(lo<contract.terminalDomain(:,1) | hi>contract.terminalDomain(:,2))
                return
            end
            count = size(law.actions,2);
            ctx = struct('prefix',plan,'law',law,'configuration',cfg, ...
                'parameterRadius',contract.parameterRadius);
            if isfield(contract.feedback,'neutral')
                proof = terminalSafeSet.layeredHandoff(ctx,contract,shapes);
                return
            end
            enclose = contract.feedback.enclose;
            proof.images = cell(1,count+1);
            for j = 0:count
                if j==0
                    applied = plan.inputs(:,end);
                else
                    applied = law.actions(:,j);
                    if ~terminalSafeSet.feedbackHold(law,j,plan.root.cfg,contract.parameterRadius,cfg)
                        return
                    end
                end
                images = enclose(ctx,j);
                if isempty(images),return;end
                validateattributes(images,{'double'},{'size',[size(law.cells,1) 2 NaN],'real','finite'});
                for k = 1:size(images,3)
                    box = images(:,:,k);
                    if any(box(:,1)>box(:,2)) || any(box(11:12,:)~=applied,'all') || ...
                            isempty(terminalSafeSet.feedbackCell(law.cells,box))
                        return
                    end
                end
                proof.images{j+1} = images;
            end
            proof.valid = true;
            proof.lastCell = 0;
        end

        function bounds = futureGuardBounds(rows,shape,physical,magnitude,axisChord)
            % Uniform observer row bounds before the next measurement.
            % physical encloses the true projected rows. magnitude bounds
            % their planar norms. Subtract model offsets separately.
            n = size(rows,1);
            validateattributes(rows,{'double'},{'2d','ncols',3,'finite','nonempty'});
            validateattributes(shape,{'double'},{'size',[3 3],'real','finite'});
            assert(issymmetric(shape),'ellipsoidPcbf:guard','Require a symmetric error shape.');
            validateattributes(physical,{'double'},{'size',[n 2],'real','finite'});
            validateattributes(magnitude,{'double'},{'size',[n 1],'real','nonnegative','finite'});
            validateattributes(axisChord,{'double'},{'scalar','real','>=',0,'<=',2});
            assert(all(physical(:,1)<=physical(:,2)), ...
                'ellipsoidPcbf:guard','Inverted physical guard bounds.');
            support = vecnorm(chol(shape)*rows.').';
            bounds = [physical(:,1)-2*support-2*axisChord*(magnitude+support) physical(:,2)];
        end

        function [rows,lower] = continuousInnovationRows(center,design,h,normal,l,offset,budget,generator)
            % Common matched projection for all physical rows of a branch.
            % Use the completed hold, even when the next drift differs.
            validateattributes(center,{'double'},{'size',[3 1],'finite'});
            validateattributes(normal,{'double'},{'scalar','finite','nonzero'});
            validateattributes(l,{'double'},{'2d','ncols',3,'finite'});
            validateattributes(offset,{'double'},{'size',[size(l,1) 1],'real','finite'});
            validateattributes(budget,{'double'},{'row','real','finite','>',0,'nonempty'});
            assert(isequal(h,design.duration) && numel(budget)<=2 && budget(1)<=budget(end), ...
                'ellipsoidPcbf:innovation','Require the design window and ordered budget bounds.');
            [gram,s0] = nrmmContinuousObserver.innovationWindow(design,generator);
            slope = real(l*gram*design.reference')/s0;
            % Evaluate the orthogonal residual separately to retain the
            % full physical support even for a nearly matched row.
            orthogonal = real(sum((l*gram).*conj(l),2))-slope.^2;
            width = sqrt(budget(end)*(real(sum((l*design.p).*conj(l),2))+max(0,orthogonal)));
            c = real(conj(normal/abs(normal))*(l*center))-offset;
            a = slope*sqrt(budget);
            rows = [c min(a,[],2) max(a,[],2) width];
            lower = c-hypot(a(:,end),width);
        end

        function [rows,lower] = innovationRows(center,m,noise,normal,l,offset,budget,floorValue)
            % Fixed radar prior and noise term epsilon^2/gamma. Supply
            % the exact prior scale or [lower upper] over the whole family
            % and one known body axis. For a range, rows bound the slope
            % and width separately. To keep their dependence, intersect
            % the tests from two scalar calls at the endpoints instead.
            % offset may include a uniform bound
            % on heading loss, model error and the contraction threshold.
            validateattributes(center,{'double'},{'size',[3 1],'finite'});
            validateattributes(m,{'double'},{'size',[3 3],'real','finite'});
            assert(issymmetric(m),'ellipsoidPcbf:innovation','Require a symmetric prior shape.');
            validateattributes(noise,{'double'},{'scalar','real','positive','finite'});
            validateattributes(normal,{'double'},{'scalar','finite','nonzero'});
            validateattributes(l,{'double'},{'2d','ncols',3,'real','finite'});
            validateattributes(offset,{'double'},{'size',[size(l,1) 1],'real','finite'});
            validateattributes(budget,{'double'},{'row','real','finite','positive','nonempty'});
            assert(numel(budget)<=2 && budget(1)<=budget(end),'ellipsoidPcbf:innovation', ...
                'Expected a scale or ordered pair of scale bounds.');
            validateattributes(floorValue,{'double'},{'scalar','real','>=',0,'<=',1});
            s = m(1,1)+noise;
            gain = m(:,1)/s;
            residual = eye(3)-gain*[1 0 0];
            posterior = residual*m*residual'+noise*(gain*gain');
            sigma = sqrt(budget(end))*vecnorm(chol(posterior)*l.').';
            c = real(conj(normal/abs(normal))*(l*center))-offset;
            a = (l*gain)*sqrt(s*budget);
            rows = [c min(a,[],2) max(a,[],2) sigma];
            lower = c-max(sqrt(budget(end))*vecnorm(chol(m)*l.').',abs(a(:,end))+sqrt(floorValue)*sigma);
        end

        function intervals = innovationIntervals(rows,threshold,window,floorValue)
            % Intersect all inequalities on the SAME projected innovation.
            % Columns bound c from below, a from both sides and sigma above.
            validateattributes(rows,{'double'},{'2d','ncols',4,'real','finite'});
            validateattributes(threshold,{'double'},{'size',[size(rows,1) 1],'real','finite'});
            validateattributes(window,{'double'},{'size',[1 2],'real','finite','>=',-1,'<=',1});
            validateattributes(floorValue,{'double'},{'scalar','real','finite','>=',0,'<=',1});
            assert(all(rows(:,2)<=rows(:,3) & rows(:,4)>=0) && window(1)<=window(2), ...
                'ellipsoidPcbf:innovation','Invalid innovation enclosure.');
            intervals = window;
            for k = 1:size(rows,1)
                % The minimum over an interval of slopes is the smaller
                % of the two endpoint lines, also for negative innovations.
                for a = unique(rows(k,2:3))
                    intervals = terminalSafeSet.restrictInnovation(intervals, ...
                        rows(k,1)-threshold(k),a,rows(k,4),floorValue);
                    if isempty(intervals),return;end
                end
            end
        end

        function parts = restrictInnovation(parts,b,a,sigma,floorValue)
            % Keep the sign condition when squaring. A positive quadratic
            % removes at most one open interval. Tangencies remain eligible.
            scale = max(abs([b a sigma]));
            if scale==0,return;end
            if ~isfinite(scale),parts = zeros(0,2);return;end
            b = b/scale;
            a = a/scale;
            sigma = sigma/scale;
            cut = sigma*sqrt(floorValue)-b;
            if a>0
                parts(:,1) = max(parts(:,1),cut/a);
            elseif a<0
                parts(:,2) = min(parts(:,2),cut/a);
            elseif cut>0
                parts = zeros(0,2);
                return
            end
            parts = parts(parts(:,1)<=parts(:,2),:);
            if isempty(parts) || sigma==0,return;end
            den = a^2+sigma^2;
            if den<=b^2,return;end
            delta = sigma*sqrt(den-b^2);
            % Recover the root near zero by the product of the roots.
            numerator = -a*b-delta;
            if a*b<0,numerator = -a*b+delta;end
            if numerator==0,parts = zeros(0,2);return;end
            roots = sort([numerator/den,(b-sigma)*(b+sigma)/numerator]);
            left = roots(1);
            right = roots(2);
            parts = [parts(:,1) min(parts(:,2),left);max(parts(:,1),right) parts(:,2)];
            parts = parts(parts(:,1)<=parts(:,2),:);
        end

        function ok = coversInnovations(parts)
            % Closed intervals must cover both endpoints and every interior
            % point. Never use a tolerance to bridge a gap.
            if isempty(parts),ok = false;return;end
            parts = sortrows(parts,1);
            ok = parts(1,1)<=-1 && max(parts(:,2))>=1 && ...
                all(parts(2:end,1)<=cummax(parts(1:end-1,2)));
        end

        function proof = layeredHandoff(ctx,contract,shapes)
            % A leaf covers the entire post-action physical image, without
            % another measurement. Other edges cover observer updates.
            f = contract.feedback;
            cfg = ctx.configuration;
            law = ctx.law;
            count = size(law.actions,2);
            windows = repmat([-1 1],count,1);
            if isfield(f,'windows'),windows = f.windows;end
            validateattributes(windows,{'double'},{'size',[count 2],'real','finite','>=',-1,'<=',1});
            assert(all(windows(:,1)<=windows(:,2)) && isa(f.neutral,'function_handle'), ...
                'ellipsoidPcbf:layers','Invalid action windows or neutral reach map.');
            ctx.windows = windows;
            proof = struct('valid',false,'law',law,'lastCell',0,'rank',inf(1,count), ...
                'windows',windows,'images',{cell(1,count+1)},'leaves',{cell(1,count)});
            rate = law.h*[cfg.outputFeedback.steeringRateMaximum;cfg.model.brakingRatioRateMaximum];
            branching = isfield(f,'maxLoss');
            limit = 0;
            if branching
                limit = f.maxLoss;
                validateattributes(limit,{'double'},{'scalar','real','finite','nonnegative'});
                validateattributes(contract.steps,{'double'},{'scalar','integer','positive', ...
                    '<=',cfg.controller.maximumHorizonSteps});
                % The root has one known observation and one held command.
                plan = ctx.prefix;
                validateattributes(plan.inputs,{'double'},{'size',[2 1],'real','finite'});
                root = law;
                % The current information is available even with a legacy
                % 12-row table for future branches.
                root.signed = law.continuous;
                point = terminalSafeSet.directionalSummary(plan.root,plan.rootYawRate,plan.previous,root);
                root.cells = [point point];
                root.actions = plan.inputs;
                [~,rootLoss] = terminalSafeSet.feedbackHold(root,1,plan.root.cfg,ctx.parameterRadius,cfg);
                if rootLoss>limit,return;end
                proof.seedDepth = 0;
                if isfield(f,'terminalSteps')
                    validateattributes(f.terminalSteps,{'double'},{'scalar','integer','nonnegative','finite'});
                    proof.seedDepth = min(count,f.terminalSteps);
                end
                proof.loss = inf(1,count);
                proof.lossByDepth = inf(1,contract.steps);
                % Early transfer directly from the root needs no future fix.
                if all(abs(plan.inputs)<=rate)
                    witness = terminalSafeSet.ellipsoidHandoff(plan.entries{end},plan.forecast, ...
                        plan.center(end),plan.radius(end),shapes,contract,cfg);
                    if witness.valid
                        proof.valid = true;
                        proof.neutral = witness;
                        proof.lossByDepth(:) = rootLoss;
                        proof.envelope = rootLoss;
                        return
                    end
                end
                if contract.steps==1 && proof.seedDepth==0,return;end
            end
            for j = 1:count
                [~,loss] = terminalSafeSet.feedbackHold(law,j,ctx.prefix.root.cfg,ctx.parameterRadius,cfg);
                if loss>limit,continue;end
                if branching,proof.loss(j) = loss;end
                action = law.actions(:,j);
                if all(abs(action)<=rate)
                    leaf = f.neutral(ctx,j);
                    if ~isempty(leaf)
                        validateattributes(leaf,{'struct'},{'scalar'});
                        validateattributes(leaf.center,{'double'},{'finite','scalar'});
                        validateattributes(leaf.radius,{'double'},{'real','finite','nonnegative','scalar'});
                        witness = terminalSafeSet.ellipsoidHandoff(leaf.ego,leaf.tube, ...
                            leaf.center,leaf.radius,shapes,contract,cfg);
                        if witness.valid
                            witness.image = leaf;
                            proof.leaves{j} = witness;
                            continue
                        end
                    end
                end
                proof.images{j+1} = f.enclose(ctx,j);
            end
            proof.images{1} = f.enclose(ctx,0);
            if branching
                proof = terminalSafeSet.predictiveLayers(proof,plan.inputs,rootLoss, ...
                    cfg.outputFeedback.clearanceMeters);
            else
                proof.rank = terminalSafeSet.growLayers(proof,true(1,count),count);
                proof.valid = terminalSafeSet.layerCovered(proof.images{1},ctx.prefix.inputs(:,end), ...
                    law.cells,windows,isfinite(proof.rank),law.innovationFloor);
            end
        end

        function rank = growLayers(proof,eligible,depthLimit,seed)
            % A pass uses only witnesses established before it started.
            law = proof.law;
            rank = inf(size(eligible));
            offset = 0;
            if nargin==4
                rank = seed;
                offset = proof.seedDepth;
            end
            for depth = 1:min(depthLimit,numel(eligible))
                previous = rank;
                for j = find(eligible & isinf(previous))
                    if ~isempty(proof.leaves{j}) || terminalSafeSet.layerCovered(proof.images{j+1},law.actions(:,j), ...
                            law.cells,proof.windows,isfinite(previous),law.innovationFloor)
                        rank(j) = offset+depth;
                    end
                end
                if isequal(rank,previous),break;end
            end
        end

        function proof = predictiveLayers(proof,command,rootLoss,margin)
            % Fixed table and root. Only the local guard thresholds can
            % change eligibility as Delta grows. First freeze the zero-loss
            % layers B_m independently of the horizon and trial loss.
            n = numel(proof.lossByDepth);
            m = proof.seedDepth;
            seed = terminalSafeSet.growLayers(proof,proof.loss==0,m);
            levels = unique(max(rootLoss,proof.loss(isfinite(proof.loss))));
            best = [Inf Inf];
            for delta = levels(:).'
                rank = terminalSafeSet.growLayers(proof,proof.loss<=delta,n-1,seed);
                for depth = unique(rank(isfinite(rank)))
                    if ~terminalSafeSet.layerCovered(proof.images{1},command, ...
                            proof.law.cells,proof.windows,rank<=depth,proof.law.innovationFloor)
                        continue
                    end
                    % Retain the shortest witness for this threshold. At
                    % hold i the rank is at most depth+1-i. Include every
                    % cell of that rank or lower, including early exits.
                    envelope = zeros(depth+1,1);
                    envelope(1) = rootLoss;
                    for i = 1:depth
                        envelope(1+i) = max([0 proof.loss(rank<=depth+1-i)]);
                    end
                    peak = max(envelope);
                    % Entries at ranks 1:m have zero density. Retain those
                    % rows for dispatch without charging the terminal holds.
                    charged = 1+max(0,depth-m);
                    proof.lossByDepth(charged:end) = min(proof.lossByDepth(charged:end),peak);
                    key = [peak>=margin sum(envelope)];
                    if key(1)<best(1) || (key(1)==best(1) && key(2)<best(2))
                        best = key;
                        proof.rank = rank;
                        proof.rank(rank>depth) = Inf;
                        proof.envelope = envelope;
                        proof.valid = true;
                    end
                    break
                end
            end
        end

        function covered = layerCovered(images,previous,cells,windows,eligible,floorValue)
            covered = false;
            if isempty(images) || ~any(eligible),return;end
            for k = 1:numel(images)
                box = images(k).box;
                validateattributes(box,{'double'},{'size',[size(cells,1) 2],'real','finite'});
                if any(box(:,1)>box(:,2)) || any(box(11:12,:)~=previous,'all'),return;end
                % Every hidden prior family must pass independently.
                parts = cell(1,numel(eligible));
                for j = find(eligible)
                    cellBox = cells(:,:,j);
                    if any(box(:,2)>cellBox(:,2)) || any(box(4:end,1)<cellBox(4:end,1))
                        continue
                    end
                    needed = box(1:3,1)<cellBox(1:3,1);
                    if ~any(needed)
                        parts{j} = windows(j,:);
                    elseif isfield(images,'rows') && ~isempty(images(k).rows)
                        rows = images(k).rows;
                        validateattributes(rows,{'double'},{'size',[3 4],'real','finite'});
                        parts{j} = terminalSafeSet.innovationIntervals(rows(needed,:), ...
                            cellBox(needed,1),windows(j,:),floorValue);
                    end
                end
                if ~terminalSafeSet.coversInnovations(vertcat(parts{:})),return;end
            end
            covered = true;
        end

        function j = layeredCell(proof,point,observer)
            % Avoid choosing a branch by an unobservable prior label.
            incoming = proof.images{proof.lastCell+1};
            boxes = cat(3,incoming.box);
            j = [];
            if isempty(terminalSafeSet.feedbackCell(boxes,[point point])),return;end
            n = complex(point(8),point(9));
            x = real(conj(n)*observer.normalizedInnovation);
            ceiling = Inf;
            if proof.lastCell>0,ceiling = proof.rank(proof.lastCell);end
            for k = find(proof.rank<ceiling)
                if proof.rank(k)<ceiling && x>=proof.windows(k,1) && x<=proof.windows(k,2) && ...
                        ~isempty(terminalSafeSet.feedbackCell(proof.law.cells(:,:,k),[point point]))
                    j = k;
                    ceiling = proof.rank(k);
                end
            end
        end

        function index = feedbackCell(cells,box)
            % One command must work on the whole box, even at overlaps.
            index = find(all(cells(:,1,:)<=box(:,1) & cells(:,2,:)>=box(:,2),1),1);
        end

        function [command,proof] = feedbackCommand(proof,observer,yawRate,previous)
            assert(proof.valid,'ellipsoidPcbf:feedback','Missing invariant policy certificate.');
            law = proof.law;
            matched = isfield(proof,'rank') && law.continuous;
            point = terminalSafeSet.directionalSummary(observer,yawRate,previous,law);
            if matched
                normal = complex(point(8),point(9));
                proof.witness = struct('normal',normal,'center',observer.freeCenter, ...
                    'budget',observer.windowBudget,'generator',observer.schedule.center, ...
                    'lower',point(1:3), ...
                    'x',real(conj(normal)*observer.normalizedInnovation));
            end
            if isfield(proof,'rank')
                j = terminalSafeSet.layeredCell(proof,point,observer);
            else
                box = [point point];
                j = terminalSafeSet.feedbackCell(law.cells,box);
                incoming = proof.images{proof.lastCell+1};
                if isempty(terminalSafeSet.feedbackCell(incoming,box)),j = [];end
            end
            assert(~isempty(j), ...
                'ellipsoidPcbf:outsidePolicy','Observation violates the certified information transition.');
            command = law.actions(:,j);
            proof.lastCell = j;
            if isfield(proof,'rank') && ~isempty(proof.leaves{j})
                proof.neutral = proof.leaves{j};
            end
        end

        function [valid,loss] = feedbackHold(law,j,sensors,parameterRadius,cfg)
            % Verify the full cell before admitting the policy. Enclose the
            % signed acceleration in the fixed inertial direction throughout
            % the physical hold, including rotation after the sample.
            valid = false;
            loss = Inf;
            l = law.cells(:,1,j);
            u = law.cells(:,2,j);
            h = cfg.controller.sampleTime;
            action = law.actions(:,j);
            rate = h*[cfg.outputFeedback.steeringRateMaximum;cfg.model.brakingRatioRateMaximum];
            [lb,ub] = nonlinearBicycleModel.inputBounds(cfg);
            ub(1) = cfg.outputFeedback.steeringMaximum;
            lb(1) = -ub(1);
            if l(6)<0 || l(10)<0 || ...
                    any(action<lb | action>ub | action-l(11:12)>rate | u(11:12)-action>rate)
                return
            end
            spread = [u(6);u(6);sensors.yawRateError];
            low = [zeros(3,1);l([4 5 7])-spread];
            high = [zeros(3,1);u([4 5 7])+spread];
            ego = nrmmSet((low+high)/2,diag((high-low)/2));
            parameters = nrmmSet(zeros(4,1),[zeros(4,6),diag(parameterRadius)]);
            options = struct('maximumStep',min(0.001,h/cfg.outputFeedback.validationSubsteps));
            try
                motion = nrmmJointEnclosure("exactPlant",ego,nrmmSet(action),parameters,cfg,h,options);
            catch exception
                if startsWith(string(exception.identifier),["nrmmJointEnclosure:","nrmmSet:"])
                    return
                end
                rethrow(exception)
            end
            [lo,hi] = bounds(motion.slab);
            if ~terminalSafeSet.admissibleSlab(lo,hi,cfg),return;end
            [al,ah] = bounds(motion.acceleration);
            % |R(psi)-I| <= min(2,|psi|). Include only the initial axis chord.
            chord = min(2,u(10)+max(abs([lo(3),hi(3)])));
            nl = max(-1,l(8:9)-chord);
            nh = min(1,u(8:9)+chord);
            if any(nl>nh),return;end
            upper = sum(max([nl.*al,nl.*ah,nh.*al,nh.*ah],[],2));
            if ~isfinite(upper),return;end
            threshold = law.threshold;
            target = -law.targetBound;
            if numel(l)==13
                % All realizations in this action cell must meet its floor.
                target = max(target,l(13));
                if target>law.targetBound,return;end
                threshold = law.distance+law.lambda*h*max(0,upper-target)/2;
            end
            if upper-target>law.accelerationBound,return;end
            % Undo the common row-3 reference, then use the same local
            % threshold for both the entry and the contraction test.
            loss = max([0,law.distance-l(1),threshold-l(2), ...
                (law.moment*upper-l(3))/(1-law.eta)+(threshold-law.threshold)]);
            valid = loss==0;
        end

        function ok = admissibleSlab(lo,hi,cfg)
            maximum = max(abs(lo),abs(hi));
            ok = lo(4)>cfg.model.brakeHoldSpeed/5 && hi(4)<=cfg.model.speedMaximum && ...
                maximum(5)<=min(cfg.model.lateralVelocityMaximum,lo(4)*tan(cfg.model.sideslipMaximum)) && ...
                maximum(6)<=cfg.model.yawRateMaximum;
        end

        function input=movingControl(cfg)
            gain=nonlinearBicycleModel.tireAccelerationGain(cfg);
            trim=nonlinearBicycleModel.roadLoad(cfg.referenceSpeed,cfg)/(cfg.vehicle.m*gain);
            input=[0;min(cfg.actuation.brakingRatioMaximum,max(cfg.actuation.brakingRatioMinimum,trim))];
        end

        function input=continuationControl(cfg,encounter)
            if encounter
                % Neutral steering and drive preserve a parked ego.
                input=zeros(2,1);
            else
                input=terminalSafeSet.movingControl(cfg);
            end
        end

        function [value,normal,gradient,exitSteps]=movingValue(x,q,cfg)
            % Constant-velocity handoff for one known target.
            R=cfg.collision.encounterRangeMeters;
            value=-R;normal=zeros(2,1);gradient=zeros(1,6);exitSteps=0;
            if isempty(q) || norm(q(1:2)-x(1:2))>R,return;end
            % Relative angles retain equivalence under full revolutions.
            direction=predictiveSafetyGeometry.direction(x(3));
            basis=[direction,[-direction(2);direction(1)]];
            targetVelocity=basis*(q(4)*predictiveSafetyGeometry.direction(rem(q(3)-x(3)+q(6),2*pi)));
            [value,normal,gradient,exitSteps]=terminalSafeSet.separatingMotion(x,q,targetVelocity,0,0,cfg);
            if isfinite(exitSteps)
                % Exact first outside node on the frozen relative line.
                offset=q(1:2)-x(1:2);relative=targetVelocity-x(4)*direction;
                speed=norm(relative);along=offset.'*(relative/speed);
                residual=(R-norm(offset))*(R+norm(offset));
                root=sqrt(along^2+residual);travel=root-along;
                if along>0,travel=residual/(root+along);end
                exitSteps=floor(travel/(speed*cfg.controller.sampleTime))+1;
            end
        end

        function [value,normal,gradient,exitSteps]=separatingMotion(x,boxes,velocity,radius,positionRadius,cfg)
            % For each occupied box choose a supporting plane whose gap can
            % never decrease under the handoff velocity disk.
            h=cfg.controller.sampleTime;R=cfg.collision.encounterRangeMeters;
            shape=[cfg.vehicle.length/2;cfg.vehicle.width/2;cfg.vehicle.rectangleOffset];
            e=predictiveSafetyGeometry.direction(x(3));J=[0,-1;1,0];
            w=x(4)*e-velocity;speed=vecnorm(w);
            normal=zeros(2,1);gradient=zeros(1,6);exitSteps=Inf;
            drift=speed-radius;
            if x(4)<0
                value=max(2*cfg.outputFeedback.nlpTolerance,-x(4));gradient(4)=-1;return
            end
            [slow,k]=min(drift);
            if slow<0
                value=2*cfg.outputFeedback.nlpTolerance-h*slow;
                if speed(k)>0
                    gradient(3:4)=-h*w(:,k).'/speed(k)*[x(4)*J*e,e];
                else
                    gradient(4)=-h;
                end
                return
            end
            pose=repmat(x(1:3),1,size(boxes,2));
            [gap,g]=predictiveSafetyGeometry.rectangleClearance(pose,boxes,shape);
            % A penetrating handoff is infeasible for every separating plane.
            % Its rectangle dual still supplies a local improvement direction.
            adjust=gap>0 & sum(g(1:2,:).*w,1)<radius;
            gradients=[g;zeros(1,size(g,2))];normals=g(1:2,:);
            if any(adjust)
                axis=w(:,adjust)./speed(adjust);
                cosine=radius(adjust)./speed(adjust);
                sine=sqrt((drift(adjust)./speed(adjust)).*(1+cosine));
                right=axis.*cosine-J*axis.*sine;left=axis.*cosine+J*axis.*sine;
                target=boxes(:,adjust);
                c=cos(target(3,:));s=sin(target(3,:));
                lateral=J*e;
                targetCenter=target(1:2,:)+[c.*target(10,:)-s.*target(11,:);s.*target(10,:)+c.*target(11,:)];
                delta=x(1:2)+[e,lateral]*shape(3:4)-targetCenter;
                [first,firstGradient]=support(right,-1);
                [second,secondGradient]=support(left,1);
                use=second>first;first(use)=second(use);
                firstGradient(:,use)=secondGradient(:,use);right(:,use)=left(:,use);
                gap(adjust)=first;gradients(:,adjust)=firstGradient;normals(:,adjust)=right;
            end
            [least,k]=min(gap);value=cfg.outputFeedback.clearanceMeters-least;
            gradient(1:4)=-gradients(:,k).';normal=normals(:,k);
            % A finite upper bound on the exit index, without time marching.
            if slow>0
                offset=x(1:2)-boxes(1:2,:);
                exitSteps=1+floor(max((R+vecnorm(offset)+positionRadius)./(h*drift)));
            end

            function [projection,derivative]=support(n,side)
                ne=e.'*n;nl=lateral.'*n;
                nt=c.*n(1,:)+s.*n(2,:);nb=-s.*n(1,:)+c.*n(2,:);
                projection=sum(n.*delta,1)-shape(1)*abs(ne)-shape(2)*abs(nl) ...
                    -target(8,:).*abs(nt)-target(9,:).*abs(nb);
                egoArm=e.*(shape(3)-shape(1)*sign(ne))+lateral.*(shape(4)-shape(2)*sign(nl));
                tLong=target(8,:).*sign(nt);tLat=target(9,:).*sign(nb);
                witness=x(1:2)+egoArm-targetCenter-[c.*tLong-s.*tLat;s.*tLong+c.*tLat];
                % Angle of n is angle(w) +/- acos(radius/|w|).
                % At tangency the admissible arc is a single normal. Use
                % its tangential derivative along the boundary |w|=radius.
                turnDerivative=zeros(size(sine));
                interior=sine>0;
                turnDerivative(interior)=cosine(interior)./sine(interior);
                phi=(J*axis+side*axis.*turnDerivative)./speed(adjust);
                nTerm=sum((J*n).*witness,1);
                derivative=[n;sum(n.*(J*egoArm),1)+nTerm.*(x(4)*lateral.'*phi);nTerm.*(e.'*phi)];
            end
        end

        function value=velocitySupport(sector,n)
            projection=localSectorCosine(n,sector);
            value=max(sector.minimum*projection,sector.maximum*projection);
        end

        function sector=velocitySector(minimum,maximum,course,halfWidth)
            % Extreme velocities and face normals of the convex hull of the
            % continuous radial sector. Its outer circular arc is exact.
            halfWidth=min(pi,halfWidth);
            axis=predictiveSafetyGeometry.direction(course);
            edges=predictiveSafetyGeometry.direction(course+[-halfWidth,halfWidth]);
            J=[0,-1;1,0];
            sector=struct('minimum',minimum,'maximum',maximum,'axis',axis, ...
                'halfWidth',halfWidth,'cosine',cospi(halfWidth/pi),'edges',edges, ...
                'corners',[minimum*edges,maximum*edges], ...
                'faces',[-axis,-J*edges(:,1),J*edges(:,2)]);
        end

        function [value,normal,gradient,exitSteps]=sectorSeparation(x,box,sector,positionRadius,cfg)
            % Maximize the rectangle gap over normals with nonclosing motion
            % for every velocity in the sector. One box belongs to one member.
            if sector.halfWidth==pi || sector.maximum==0
                [value,normal,gradient,exitSteps]=terminalSafeSet.separatingMotion( ...
                    x,box,zeros(2,1),sector.maximum,positionRadius,cfg);
                return
            end
            J=[0,-1;1,0];e=predictiveSafetyGeometry.direction(x(3));
            velocity=x(4)*e;
            gradient=zeros(1,6);normal=zeros(2,1);exitSteps=Inf;
            tol=cfg.outputFeedback.nlpTolerance;h=cfg.controller.sampleTime;
            if x(4)<0
                value=max(2*tol,-x(4));gradient(4)=-1;return
            end
            shape=[cfg.vehicle.length/2;cfg.vehicle.width/2;cfg.vehicle.rectangleOffset];
            [gap,g]=predictiveSafetyGeometry.rectangleClearance(x(1:3),box,shape);
            value=cfg.outputFeedback.clearanceMeters-gap;normal=g(1:2);gradient(1:3)=-g.';
            if gap<=0,return;end

            % Minimum relative speed bounds the exit time for frozen velocities.
            % A finite exit time is optional for terminal membership.
            projection=localSectorCosine(e,sector);
            nearest=min(sector.maximum,max(sector.minimum,x(4)*projection));
            speed=sqrt((x(4)-nearest)^2+2*x(4)*nearest*max(0,1-projection));
            if speed>0
                exitSteps=1+floor((cfg.collision.encounterRangeMeters+norm(x(1:2)-box(1:2))+positionRadius)/(h*speed));
            end
            roundoff=32*eps(max([1,x(4),sector.maximum]));
            if localSectorOpening(normal,velocity,sector)>=-roundoff,return;end

            % At an endpoint of the admissible normal arc the support line
            % through the ego velocity touches a sector corner or the outer
            % circle. Fixed face normals include coincident corner cases.
            relative=velocity-sector.corners;
            lengths=vecnorm(relative);use=lengths>0;
            relative=relative(:,use);lengths=lengths(use);
            perpendicular=J*(relative./lengths);
            directions=[perpendicular,-perpendicular,sector.faces];
            angleGradient=[perpendicular./lengths,perpendicular./lengths,zeros(2,size(sector.faces,2))];
            if x(4)>=sector.maximum
                cosine=sector.maximum/x(4);sine=sqrt((1-cosine)*(1+cosine));
                directions=[directions,cosine*e+sine*(J*e),cosine*e-sine*(J*e)];
                turn=0;
                if sine>0,turn=cosine/sine;end
                angleGradient=[angleGradient,(J*e+turn*e)/x(4),(J*e-turn*e)/x(4)];
            end
            opening=localSectorOpening(directions,velocity,sector);
            allowed=opening>=-roundoff;
            if ~any(allowed)
                % Inside the convex velocity hull, nearest escape is through
                % a straight face or the circular boundary.
                faces=[sector.faces,e];
                [best,j]=max(localSectorOpening(faces,velocity,sector));
                value=2*tol-h*best;normal=zeros(2,1);gradient(:)=0;
                gradient(3:4)=-h*faces(:,j).'*[x(4)*J*e,e];return
            end

            directions=directions(:,allowed);angleGradient=angleGradient(:,allowed);
            egoCorners=localCorners(x(1:3),shape);targetCorners=localCorners(box(1:3),box(8:11));
            [egoSupport,i]=min(egoCorners.'*directions,[],1);
            [targetSupport,j]=max(targetCorners.'*directions,[],1);
            [gap,k]=max(egoSupport-targetSupport);normal=directions(:,k);
            egoPoint=egoCorners(:,i(k));targetPoint=targetCorners(:,j(k));
            angleSlope=(egoPoint-targetPoint).'*(J*normal);
            frameSlope=normal.'*J*(egoPoint-x(1:2));
            value=cfg.outputFeedback.clearanceMeters-gap;
            gradient(1:4)=-[normal.',[frameSlope,0]+angleSlope*angleGradient(:,k).'*[x(4)*J*e,e]];
        end

        function [safe,normal]=rollingSeparation(x,shape,bodyError,yawError,scales,box,tail,j,cfg)
            % Sufficient neutral handoff for the continuous blended bicycle.
            % The sampled rollout and its first-variation tube remain assumptions.
            safe=false;normal=zeros(2,1);
            d=4;k=min(.03,tan(cfg.model.sideslipMaximum));
            rate=min(2,1/cfg.model.kinematicLagSeconds);
            cap=min(24,cfg.model.speedMaximum);
            y=hypot(abs(x(5))+bodyError(2),d*(abs(x(6))+bodyError(3)));
            speed=x(4)+bodyError(1)+y^2/(4*d*rate);
            if x(4)<=bodyError(1) || y>k*(x(4)-bodyError(1)) || speed>cap ...
                    || y>min(cfg.model.lateralVelocityMaximum,d*cfg.model.yawRateMaximum) ...
                    || cfg.model.speedMinimum>0,return;end
            car=cfg.vehicle;road=cfg.roadLoad;
            loadRate=.5*road.airDensity*road.dragCoefficient*road.frontalArea*cap/car.m ...
                +car.gravity*(road.rollingCoefficient/road.rollingTransitionSpeed ...
                +road.rollingSpeedCoefficient+road.rollingQuarticCoefficient*cap^3);
            if loadRate+k^2*cap/(2*d)>rate,return;end

            % Fiala secants bound the two slopes in the relative slip cone.
            % Check the symmetric part in coordinates [v_y; d*r] at all
            % vertices of the (front slope, rear slope, v_x^2) box.
            cfg.tire.corneringStiffness=cfg.tire.corneringStiffness(:).*scales(1:2);
            cfg.tire.frictionCoefficient=cfg.tire.frictionCoefficient(:).*scales(3:4);
            slip=k*hypot(1,[car.lf;car.lr]/d);
            slopes=[-nonlinearBicycleModel.tireForces(atan(slip),0,cfg)./slip,cfg.tire.corneringStiffness];
            [front,rear,v2]=ndgrid(slopes(1,:),slopes(2,:),[0,cap^2]);
            p=(front+rear)/car.m-rate*cap;
            t=(car.lf^2*front+car.lr^2*rear)/car.Iz-rate*cap;
            q=((car.lf*front-car.lr*rear)*(1/(car.m*d)+d/car.Iz)+v2/d)/2;
            if ~all(p>0 & t>0 & p.*t>q.^2,'all'),return;end

            arm=norm(shape(1:2))+norm(shape(3:4));
            required=cfg.outputFeedback.clearanceMeters+hypot(1,arm/d)*y/rate;
            width=yawError+y/(d*rate);
            % Normals in this file point toward the ego. For a straight
            % target compare minimum progress against maximum ego progress.
            if tail.straight && ~tail.stopped(j)
                [gap,g]=predictiveSafetyGeometry.rectangleClearance(x(1:3),box,shape);
                if gap<required,return;end
                normal=g(1:2)/norm(g(1:2));
                ego=terminalSafeSet.velocitySector(0,speed,x(3),width);
                target=terminalSafeSet.velocitySector(1,1,tail.course,tail.courseWidth);
                toward=-terminalSafeSet.velocitySupport(target,normal);
                safe=toward>=0 && toward*tail.minSpeed(j)>=terminalSafeSet.velocitySupport(ego,-normal);
                if safe,return;end
            end
            if isfinite(tail.travel(j))
                % Reverse the ego cone to require zero forward projection.
                % Subtract the full remaining target material-point travel.
                [gap,normal]=terminalSafeSet.parkedStraightProjection(x(1:3),shape,box,x(3)+pi,width);
                safe=gap>=required+tail.travel(j);
            end
        end

        function swept=neutralCoastFootprint(x,shape,bodyError,yawError,cfg)
            % The low-speed coast dissipates each signed longitudinal speed.
            % With w = [+-v_x]_+ + tau*|v_y*r|/2, D+w <= -a*tanh([+-v_x]_+/v0).
            % Since z/tanh(z/v0) <= z+v0, F(w)=(w^2/2+v0*w)/a
            % bounds the remaining travel in the respective body direction.
            lag=cfg.model.kinematicLagSeconds;
            lateral=abs(x(5))+bodyError(2);yawRate=abs(x(6))+bodyError(3);
            coupling=lag*lateral*yawRate/2;
            w=max(0,[x(4);-x(4)]+bodyError(1))+coupling;
            a=cfg.vehicle.gravity*cfg.roadLoad.rollingCoefficient;
            travel=w.*(.5*w+cfg.roadLoad.rollingTransitionSpeed)/a;
            angle=min(pi,yawError+lag*yawRate);sine=sin(min(angle,pi/2));
            cross=lag*lateral*sine;reverse=max(0,-cos(angle));
            longitudinal=travel+reverse*flipud(travel)+cross;
            across=lag*lateral+sum(travel)*sine;
            arm=norm(shape(1:2))+norm(shape(3:4));
            rotation=2*arm*sin(angle/2);
            swept=shape+[sum(longitudinal)/2+rotation;across+rotation; ...
                (longitudinal(1)-longitudinal(2))/2;0];
        end

        function band=orbitBand(root,beta,course,width)
            % All material points of a persistent-curvature target conserve
            % F(p) = (J e_course)'(p-p0) - kappa*||p-p0||^2/2. In the
            % initial body frame the normal is J e_beta. No circle center
            % or division by curvature is needed at the straight limit.
            band.origin=root(1:2);band.curvature=sin(beta(:))/root(7);
            band.normal=predictiveSafetyGeometry.direction(course+pi/2);
            band.width=width;
            corners=localCorners(zeros(3,1),root(8:11));
            band.arm=max(vecnorm(corners));
            closest=max(0,abs(root(10:11))-root(8:9));
            n=predictiveSafetyGeometry.direction(mean(beta)+pi/2);
            band.level=localOrbitLevels(corners,closest,n,diff(beta)/2,band.curvature);

        end

        function [gap,gradient]=orbitClearance(pose,shape,band)
            % Disjoint level intervals separate both complete rectangles
            % for every future target phase. The divided level difference
            % bounds distance by the norm of the mean of the two gradients.
            [g,side]=max(bound(pose));gap=g;
            if nargout<2,return;end
            gradient=zeros(3,1);
            for k=1:3
                step=zeros(3,1);step(k)=1e-6;
                plus=bound(pose+step);minus=bound(pose-step);
                gradient(k)=(plus(side)-minus(side))/(2*step(k));
            end
            function values=bound(p)
                points=localCorners(p,shape)-band.origin;
                arm=max(vecnorm(points));axes=predictiveSafetyGeometry.direction(p(3));
                rotation=[axes,[-axes(2);axes(1)]];
                closest=max(0,abs(rotation.'*(band.origin-p(1:2))-shape(3:4))-shape(1:2));
                level=localOrbitLevels(points,closest,band.normal,band.width,band.curvature);
                lower=level(1);upper=level(2);
                slope=1+max(abs(band.curvature))*(band.arm+arm)/2;
                values=[lower-band.level(2);band.level(1)-upper]/slope;
            end
        end

        function [gap,normal,gradient]=parkedStraightProjection(pose,shape,box,course,halfWidth)
            % A straight target translates its entire terminal footprint by a
            % nonnegative distance along a course in the given sector.
            gap=-Inf;normal=zeros(2,1);gradient=zeros(1,3);
            guard=64*eps(pi);
            width=pi/2-halfWidth-guard;
            if width<=0,return;end
            [~,dual]=predictiveSafetyGeometry.rectangleClearance(pose,box,shape);
            % Normals here point from the target to the ego, so their support
            % against every target travel direction must be nonpositive.
            axis=atan2(-sin(course),-cos(course));
            directions=predictiveSafetyGeometry.direction(axis+[-width,width]);
            free=dual(1:2);
            if norm(free)>0
                free=free/norm(free);
                offset=atan2(free(2),free(1))-axis;
                if abs(atan2(sin(offset),cos(offset)))<=width
                    directions=[directions,free];
                end
            end
            ego=localCorners(pose,shape);target=localCorners(box(1:3),box(8:11));
            [low,vertex]=min(ego.'*directions,[],1);
            [gap,best]=max(low-max(target.'*directions,[],1));
            normal=directions(:,best);
            arm=ego(:,vertex(best))-pose(1:2);
            gradient=[normal.',normal.'*[-arm(2);arm(1)]];
        end

        function [distance,witness,track] = parkedClearance(context,pose,q)
            % Least distance between the ego rectangle parked at 'pose' and the
            % target rectangle over the target's remaining track from its
            % state q until it first leaves the range about the parked
            % reference point or comes to rest, and the target state
            % attaining it (witness).
            % Exact when the two are apart at q: the distance is continuous
            % along the track, and while the rectangles are apart it is the
            % least distance from a vertex of one to an edge of the other, so
            % the least distance over the track is the least distance from a
            % vertex path (segment or arc) to an edge (localTrackDistance).
            [lower,upper,full,exitSeconds]=localTrack(q,pose(1:2),context.range);
            if isinf(upper) && sin(q(6))==0
                direction=predictiveSafetyGeometry.direction(q(3)+q(6));
                ego=localCorners(pose,context.shape);body=localCorners(q(1:3),q(8:11));
                upper=max(0,max(direction.'*ego)-min(direction.'*body));
            end
            [distance,sigma]=localTrackDistance(pose,context.shape,q,lower,upper,full);
            witness=localAlong(q,sigma);
            track=struct('lower',lower,'upper',upper,'fullCircle',full,'exitSeconds',exitSeconds,'witnessArcLength',sigma);
        end

        function [middle,next] = holdStates(x,u,cfg)
            % The hold's midpoint and endpoint exactly as nonlinearBicycleModel.hold
            % forms them, without tangents.
            half=cfg.controller.sampleTime/2;
            if nonlinearBicycleModel.meshCount(cfg)==1
                next=nonlinearBicycleModel.sample(x,u,cfg);middle=(x+next)/2;
            else
                middle=nonlinearBicycleModel.sample(x,u,cfg,[],half);
                next=nonlinearBicycleModel.sample(middle,u,cfg,[],half);
            end
        end

        function [input,next,ok,value,middle] = cruiseInput(x,model)
            % One hold of the CLF's certified cruise controller u = u* + K e(x),
            % the gain certified offline together with P. On
            % the certified level set the hold satisfies V(next) <= rho V(x)
            % and the input bound. ok evaluates the decrease and the hard rows
            % on this hold. The anchor appends it while its endpoint stays in
            % the terminal set.
            cfg=model.cfg;reference=model.nominalReference;lane=model.lane;
            e=nonlinearBicycleModel.error(x,lane,reference);
            input=reference.input+reference.gain*e;
            [lower,upper]=nonlinearBicycleModel.inputBounds(cfg,true);low=lower(2);high=upper(2);
            input(2)=min(high,max(low,input(2)));
            bound=reference.contraction*sum((reference.factor*e).^2)*(1+1e-9)+1e-12;
            next=[];middle=[];ok=false;value=Inf;
            try
                [middle,next]=terminalSafeSet.holdStates(x,input,cfg);
            catch exception
                if startsWith(string(exception.identifier),"collisionAvoidanceController:"),return;end
                rethrow(exception);
            end
            value=nonlinearBicycleModel.nominalValue(next,lane,reference);
            ok=value<=bound && terminalSafeSet.admissible(x,middle,next,input,model);
        end

        function level = stateLevel(reference,cfg)
            % Largest c with {e : e'Pe <= c} inside the linear state rows g'e <= b:
            % c = min b^2/(g' inv(P) g). Part of the cruise controller's certificate.
            x=reference.state;tire=nonlinearBicycleModel.tireParameters(cfg);
            k=3*tire.longitudinalForceScale(2)/tire.corneringStiffness(2);
            t=tan(cfg.model.sideslipMaximum);lr=cfg.vehicle.lr;
            low=max(cfg.model.speedMinimum,cfg.model.scheduleSpeedFloor+1e-4);
            braking=min(1,abs(reference.input(2))+cfg.clf.certificationBrakingRatio);
            adhesion=k*sqrt(1-braking^2);
            % e = [lateral; heading; vx-vx*; vy-vy*; r-r*]
            g=[0,0,1,0,0;0,0,-1,0,0;0,0,0,1,0;0,0,0,-1,0;0,0,0,0,1;0,0,0,0,-1; ...
                0,0,-t,1,0;0,0,-t,-1,0;0,0,-adhesion,1,-lr;0,0,-adhesion,-1,lr];
            w=x(5)-lr*x(6);
            b=[cfg.model.speedMaximum-x(4);x(4)-low;cfg.model.lateralVelocityMaximum-x(5); ...
                cfg.model.lateralVelocityMaximum+x(5);cfg.model.yawRateMaximum-x(6);cfg.model.yawRateMaximum+x(6); ...
                t*x(4)-x(5);t*x(4)+x(5);adhesion*x(4)-w;adhesion*x(4)+w];
            spread=sum((g/reference.matrix).*g,2);
            level=min(max(b,0).^2./spread);
        end

        function [a,b,plus] = jacobians(reference,cfg,errors,inputs,duration)
            % Jacobians of the sampled error map at the states x(e) on the
            % trim's own lane: for the columns e of errors and du of inputs,
            % e(s) = g(e, du) over the first 'duration' seconds of a hold with
            % the input u* + du, a = dg/de (5x5xn) and b = dg/ddu (5x2xn), from
            % the RK4 variational equations and the error chart, and plus =
            % g(e, du) itself (5xn); NaN where the model's domain is left.
            % scripts/synthesizeClfMatrices encloses their ray averages
            % (rayJacobians) over the certified set.
            if nargin<5,duration=cfg.controller.sampleTime;end
            curve=struct('origin',[0;0],'heading',0,'curvature',reference.curvature,'length',200);
            lane=struct('referenceCurve',curve);
            [~,heading]=predictiveSafetyGeometry.referencePose(50,0,curve);
            chart=[[-sin(heading);cos(heading)],zeros(2,4);zeros(4,1),eye(4)];
            n=size(errors,2);a=nan(5,5,n);b=nan(5,2,n);plus=nan(5,n);
            for j=1:n
                e=errors(:,j);
                [position,yaw]=predictiveSafetyGeometry.referencePose(50,e(1),curve);
                x=[position;yaw+reference.state(3)+e(2);reference.state(4:6)+e(3:5)];
                try
                    [next,ax,bx]=nonlinearBicycleModel.sample(x,reference.input+inputs(:,j),cfg,[],duration);
                catch exception
                    if startsWith(string(exception.identifier),"collisionAvoidanceController:"),continue;end
                    rethrow(exception);
                end
                [plus(:,j),jacobian]=nonlinearBicycleModel.errorLinearization(next,lane,reference);
                a(:,:,j)=jacobian*ax*chart;b(:,:,j)=jacobian*bx;
            end
        end

        function [a,b,gap] = rayJacobians(reference,cfg,errors,inputs,duration,nodes)
            % Ray-averaged Jacobians of the sampled error map,
            %   Gbar(e, du) = integral_0^1 G(t e, t du) dt,
            % by Gauss-Legendre quadrature with 'nodes' nodes (a = 5x5xn,
            % b = 5x2xn), and gap = g(e, du) - Gbar [e; du] (5xn), the
            % residual of the exact identity g(e, du) = Gbar [e; du] (the trim
            % is a fixed point of the map) that the quadrature leaves. For
            % the saturating tire the ray averages spread like the secants of
            % its curve, not like its tangents, which is why the certificate
            % encloses them. NaN where the model's domain is
            % left.
            if nargin<5 || isempty(duration),duration=cfg.controller.sampleTime;end
            if nargin<6,nodes=8;end
            beta=.5./sqrt(1-(2*(1:nodes-1)).^(-2));tridiagonal=diag(beta,1)+diag(beta,-1);
            [vectors,values]=eig(tridiagonal);[points,order]=sort(diag(values));
            weights=vectors(1,order).^2;points=(points.'+1)/2;
            n=size(errors,2);a=zeros(5,5,n);b=zeros(5,2,n);
            for q=1:nodes
                [aq,bq]=terminalSafeSet.jacobians(reference,cfg,points(q)*errors,points(q)*inputs,duration);
                a=a+weights(q)*aq;b=b+weights(q)*bq;
            end
            [~,~,plus]=terminalSafeSet.jacobians(reference,cfg,errors,inputs,duration);
            gap=nan(5,n);
            for j=1:n,gap(:,j)=plus(:,j)-a(:,:,j)*errors(:,j)-b(:,:,j)*inputs(:,j);end
        end

        function result = certificate(reference,cfg,errors,subdivisions)
            % Sampled check of the cruise controller on the trim's own lane.
            % For each column e of errors (transverse errors), one hold from
            % x(e) under u = u* + K e gives
            %   contraction  V(x+) / V(x);
            %   remainder    ||F (e(x+) - (A0 + B0 K) e)|| / ||F e||, F = chol(P),
            %                the departure from the trim's Jacobian in CLF units;
            %   holdFactor   max over s in (0, h] of exp(s/T) sqrt(V(x(s)) / V(x)),
            %                the excess of the CLF radius inside the hold;
            %   rows         state and handling rows at the hold's midpoint and
            %                endpoint;
            % NaN where the model's domain is left. The certificate itself is
            % the robust LMI of scripts/synthesizeClfMatrices over the enclosure
            % of the Jacobians; these samples test it
            % independently.
            if nargin<4,subdivisions=10;end
            curve=struct('origin',[0;0],'heading',0,'curvature',reference.curvature,'length',200);
            lane=struct('referenceCurve',curve);
            f=reference.factor;closed=reference.nominalA+reference.nominalB*reference.gain;
            h=cfg.controller.sampleTime;T=cfg.clf.convergenceTimeConstantSeconds;
            n=size(errors,2);
            result=struct('contraction',nan(1,n),'remainder',nan(1,n),'holdFactor',nan(1,n), ...
                'rows',false(1,n),'input',nan(2,n));
            for j=1:n
                e=errors(:,j);value=sum((f*e).^2);
                [position,heading]=predictiveSafetyGeometry.referencePose(50,e(1),curve);
                x=[position;heading+reference.state(3)+e(2);reference.state(4:6)+e(3:5)];
                u=reference.input+reference.gain*e;result.input(:,j)=u;
                try
                    [middle,next]=terminalSafeSet.holdStates(x,u,cfg);
                    factor=0;
                    for s=h*(1:subdivisions)/subdivisions
                        y=nonlinearBicycleModel.sample(x,u,cfg,[],s);
                        factor=max(factor,exp(s/T)*sqrt(nonlinearBicycleModel.nominalValue(y,lane,reference)/value));
                    end
                catch exception
                    if startsWith(string(exception.identifier),"collisionAvoidanceController:"),continue;end
                    rethrow(exception);
                end
                plus=nonlinearBicycleModel.error(next,lane,reference);
                result.contraction(j)=sum((f*plus).^2)/value;
                result.remainder(j)=norm(f*(plus-closed*e))/sqrt(value);
                result.holdFactor(j)=factor;
                result.rows(j)=terminalSafeSet.stateRows(next,cfg) && terminalSafeSet.stateRows(middle,cfg) ...
                    && terminalSafeSet.handlingRows(x,u,cfg) && terminalSafeSet.handlingRows(next,u,cfg);
            end
        end

        function ok = admissible(x,middle,next,u,model)
            % Hard rows of one hold on the nonlinear model.
            cfg=model.cfg;
            ok=terminalSafeSet.stateRows(next,cfg) && terminalSafeSet.stateRows(middle,cfg) ...
                && terminalSafeSet.handlingRows(x,u,cfg) && terminalSafeSet.handlingRows(next,u,cfg) ...
                && terminalSafeSet.roadMargin(next,model)>=-1e-6 && terminalSafeSet.roadMargin(middle,model)>=-1e-6;
        end

        function ok = stateRows(x,cfg)
            % State limits of each column of x.
            low=[cfg.model.speedMinimum;-cfg.model.lateralVelocityMaximum;-cfg.model.yawRateMaximum];
            high=[cfg.model.speedMaximum;cfg.model.lateralVelocityMaximum;cfg.model.yawRateMaximum];
            ok=all(x(4:6,:)>=low-1e-9 & x(4:6,:)<=high+1e-9,1);
        end

        function ok = handlingRows(x,u,cfg)
            % Shared observer sideslip domain and physical input magnitude.
            % Fiala dynamics already account for saturation at either axle.
            ok=abs(u(2,:))<=1+1e-9 ...
                & (x(4,:)<=cfg.model.brakeHoldSpeed | abs(x(5,:))<=tan(cfg.model.sideslipMaximum)*x(4,:)*(1+1e-9));
        end

        function margin = roadMargin(x,model)
            % Smallest distance of an ego corner inside the road (negative
            % outside), for each column of x, in one projection.
            margin=Inf(1,size(x,2));
            if isempty(model.road.lateralClearance),return;end
            cfg=model.cfg;clearance=model.road.lateralClearance;
            corners=cfg.vehicle.rectangleOffset+[cfg.vehicle.length;cfg.vehicle.width]/2.*[1,1,-1,-1;1,-1,1,-1];
            n=size(x,2);c=cos(x(3,:));s=sin(x(3,:));points=zeros(2,4,n);
            for corner=1:4
                points(:,corner,:)=reshape(x(1:2,:)+[c*corners(1,corner)-s*corners(2,corner); ...
                    s*corners(1,corner)+c*corners(2,corner)],2,1,n);
            end
            projection=predictiveSafetyGeometry.project(reshape(points,2,[]),model.lane);
            lateral=reshape(projection.lateralPosition,4,n);
            margin=min([clearance(2)-lateral;clearance(1)+lateral],[],1);
        end
    end
end

function level=localOrbitLevels(points,closest,axis,width,k)
    radii2=sum(points.^2,1);radius=sqrt(radii2);
    along=axis.'*points;across=abs([-axis(2),axis(1)]*points);
    width=min(pi,width);c=cos(width);s=sin(width);
    hi=along*c+across*s;lo=along*c-across*s;
    inside=along>=radius*c;hi(inside)=radius(inside);
    inside=-along>=radius*c;lo(inside)=-radius(inside);
    % A concave quadratic attains its minimum at a vertex. For the other
    % curvature sign the nearest point bounds its positive quadratic term.
    lowerRadius=radii2;upperRadius=radii2;
    if k(2)<0,lowerRadius=sum(closest.^2);end
    if k(1)>0,upperRadius=sum(closest.^2);end
    level=[min(lo-k(2)*lowerRadius/2);max(hi-k(1)*upperRadius/2)];
end

function projection=localSectorCosine(normals,sector)
    projection=max(sector.edges.'*normals,[],1);
    projection(sector.axis.'*normals>=sector.cosine)=1;
end

function opening=localSectorOpening(normals,velocity,sector)
    support=terminalSafeSet.velocitySupport(sector,normals);
    opening=velocity.'*normals-support;
end

function [lower,upper,full,exitSeconds] = localTrack(q,centre,range)
    % The stretch [lower, upper] of arc length along the target's track
    % (relative to its position in q) that its reference point sweeps from q
    % on until it first leaves the disk of radius 'range' about 'centre';
    % full when it sweeps its whole circle; and the time of that exit (Inf
    % when it never leaves). The speed is V + A t until it reaches zero:
    % braking ends at rest at the arc length -V^2/(2A). Zero speed is absorbing.
    V=q(4);A=q(5);k=sin(q(6))/q(7);course=q(3)+q(6);full=false;exitSeconds=Inf;
    if V==0,lower=0;upper=0;return;end
    % The arc-length interval [a, b] (a <= 0 <= b) within range.
    if k==0
        u=predictiveSafetyGeometry.direction(course);w=q(1:2)-centre;
        p=u.'*w;c=w.'*w-range^2;root=sqrt(max(p^2-c,0));
        a=min(0,-p-root);b=max(0,-p+root);
    else
        middle=q(1:2)+[-sin(course);cos(course)]/k;rho=1/abs(k);
        d=middle-centre;w=q(1:2)-middle;dd=norm(d);C=Inf;
        if dd>0,C=(range^2-dd^2-rho^2)/(2*rho*dd);end
        if C>=1
            a=-Inf;b=Inf;
        else
            % Out of range where |y| < alpha, y the angle of the target about
            % its centre measured from the side facing away from 'centre'.
            alpha=acos(max(-1,C));angle=atan2(w(2),w(1))-atan2(d(2),d(1));
            y=atan2(sin(angle),cos(angle));
            if y>=0,up=2*pi-alpha-y;down=y-alpha;else,up=-alpha-y;down=2*pi-alpha+y;end
            up=max(up,0);down=max(down,0);
            if k>0,a=-down/k;b=up/k;else,a=up/k;b=-down/k;end
        end
    end
    direction=sign(V);
    leave=Inf;
    if V*A>=0
        if direction>0,lower=0;upper=b;leave=b;else,lower=a;upper=0;leave=a;end
    else
        rest=-V^2/(2*A);
        if direction>0 && b<rest,lower=0;upper=b;leave=b;
        elseif direction<0 && a>rest,lower=a;upper=0;leave=a;
        elseif direction>0,lower=0;upper=rest;
        else,lower=rest;upper=0;
        end
    end
    full=k~=0 && (upper-lower)*abs(k)>=2*pi;
    if isfinite(leave),exitSeconds=localFirstTime(V,A,leave);end
end

function t = localFirstTime(V,A,s)
    % Least t >= 0 with V t + A t^2/2 = s.
    if A==0,t=s/V;return;end
    r=roots([A/2,V,-s]);r=real(r(abs(imag(r))<=1e-9*max(1,abs(r)) & real(r)>=0));
    t=min([r(:);Inf]);
end

function [distance,sigma] = localTrackDistance(pose,shape,q,lower,upper,full)
    % Least vertex-to-edge distance between the fixed rectangle at 'pose' and
    % the target rectangle over arc lengths [lower, upper] of its track (the
    % whole circle when full), and the arc length attaining it. A straight
    % track translates the target: its vertices sweep segments against the
    % fixed edges, and the fixed vertices sweep the opposite segments in the
    % target's frame. A circular track rotates the target about the circle's
    % centre: the paths are arcs about that centre (localArcSegment).
    % The physical stop can lie between checked samples. Explicitly reject
    % initial overlap, including containment with no boundary crossing.
    distance=predictiveSafetyGeometry.rectangle(pose,shape,q(1:3),q(8:11));sigma=0;
    if distance<=0 || lower==upper,return;end
    E=localCorners(pose,shape);B=localCorners(q(1:3),q(8:11));next=[2,3,4,1];
    distance=Inf;sigma=0;k=sin(q(6))/q(7);course=q(3)+q(6);
    if k==0
        u=predictiveSafetyGeometry.direction(course);
        for i=1:4
            for j=1:4
                [d,t]=localSegmentSegment(B(:,i)+lower*u,B(:,i)+upper*u,E(:,j),E(:,next(j)));
                if d<distance,distance=d;sigma=lower+t*(upper-lower);end
                [d,t]=localSegmentSegment(E(:,i)-upper*u,E(:,i)-lower*u,B(:,j),B(:,next(j)));
                if d<distance,distance=d;sigma=upper-t*(upper-lower);end
            end
        end
        return;
    end
    centre=q(1:2)+[-sin(course);cos(course)]/k;
    if full,span=[0,2*pi];else,span=sort(k*[lower,upper]);end
    for i=1:4
        b=B(:,i)-centre;e=E(:,i)-centre;
        angleB=atan2(b(2),b(1));angleE=atan2(e(2),e(1));
        for j=1:4
            [d,phi]=localArcSegment(centre,norm(b),angleB+span(1),angleB+span(2),E(:,j),E(:,next(j)));
            if d<distance,distance=d;sigma=(phi-angleB)/k;end
            [d,phi]=localArcSegment(centre,norm(e),angleE-span(2),angleE-span(1),B(:,j),B(:,next(j)));
            if d<distance,distance=d;sigma=(angleE-phi)/k;end
        end
    end
end

function q = localAlong(q,sigma)
    % The target state at arc length sigma along its track (pose only).
    k=sin(q(6))/q(7);half=k*sigma/2;scale=1;if half~=0,scale=sin(half)/half;end
    q(1:2)=q(1:2)+sigma*scale*predictiveSafetyGeometry.direction(q(3)+q(6)+half);
    q(3)=q(3)+k*sigma;
end

function corners = localCorners(pose,shape)
    rotation=[cos(pose(3)),-sin(pose(3));sin(pose(3)),cos(pose(3))];
    corners=pose(1:2)+rotation*(shape(3:4)+shape(1:2).*[-1,1,1,-1;-1,-1,1,1]);
end

function [distance,t] = localPointSegment(p,a,b)
    d=b-a;length2=d.'*d;t=0;
    if length2>0,t=min(1,max(0,((p-a).'*d)/length2));end
    distance=norm(p-a-t*d);
end

function [distance,t] = localSegmentSegment(p1,p2,q1,q2)
    % Least distance between the segments [p1,p2] and [q1,q2], and the
    % parameter t on the first where it is attained.
    d1=p2-p1;d2=q2-q1;cross=d1(1)*d2(2)-d1(2)*d2(1);
    if abs(cross)>1e-14*max(1,norm(d1)*norm(d2))
        tu=[d1,-d2]\(q1-p1);
        if all(tu>=0 & tu<=1),distance=0;t=tu(1);return;end
    end
    [distance,~]=localPointSegment(p1,q1,q2);t=0;
    [d,~]=localPointSegment(p2,q1,q2);if d<distance,distance=d;t=1;end
    [d,s]=localPointSegment(q1,p1,p2);if d<distance,distance=d;t=s;end
    [d,s]=localPointSegment(q2,p1,p2);if d<distance,distance=d;t=s;end
end

function [distance,angle] = localArcSegment(centre,radius,first,last,a,b)
    % Least distance between the arc of 'radius' about 'centre' over the
    % angles [first, last] (last - first <= 2 pi) and the segment [a, b], and
    % the arc angle (in [first, last]) where it is attained. Candidates: the
    % arc's ends against the segment, the segment's ends against the arc (the
    % point-to-arc distance: | |p - centre| - radius | when the arc passes
    % the point's angle), and the segment's line against the circle (the
    % circle point nearest the line, or an intersection).
    span=last-first;full=span>=2*pi-1e-12;
    p=centre+radius*[cos(first);sin(first)];distance=localPointSegment(p,a,b);angle=first;
    p=centre+radius*[cos(last);sin(last)];d=localPointSegment(p,a,b);
    if d<distance,distance=d;angle=last;end
    if radius==0,return;end
    for p=[a,b]
        w=p-centre;[inside,phi]=localWithin(atan2(w(2),w(1)),first,span,full);
        if inside
            d=abs(norm(w)-radius);if d<distance,distance=d;angle=phi;end
        end
    end
    direction=b-a;length2=direction.'*direction;
    if length2==0,return;end
    t=((centre-a).'*direction)/length2;foot=a+t*direction;w=foot-centre;height=norm(w);
    if height>=radius
        if t>=0 && t<=1
            [inside,phi]=localWithin(atan2(w(2),w(1)),first,span,full);
            if inside && height-radius<distance,distance=height-radius;angle=phi;end
        end
    else
        offset=sqrt(radius^2-height^2)/sqrt(length2);
        for s=[t-offset,t+offset]
            if s>=0 && s<=1
                w=a+s*direction-centre;[inside,phi]=localWithin(atan2(w(2),w(1)),first,span,full);
                if inside,distance=0;angle=phi;return;end
            end
        end
    end
end

function [inside,angle] = localWithin(angle,first,span,full)
    % Is 'angle' on the arc [first, first + span]; the same angle unwrapped
    % into it.
    offset=mod(angle-first,2*pi);inside=full || offset<=span*(1+1e-12)+1e-12;
    angle=first+offset;
end
