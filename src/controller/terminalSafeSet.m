classdef terminalSafeSet
%terminalSafeSet Common successor enclosures and shared observer and CLF utilities.
    methods (Static)
        function terminal = design(d)
            % Columns are the common center, eight positive and eight
            % negative vertices. The metric coordinates are dimensionless.
            [~,singular,basis] = svd(d.factor);
            root = basis*singular*basis';
            directions = root\[zeros(8,1),eye(8),-eye(8)];
            b = sdpvar(8,1);
            radius = sdpvar(1);
            rate = sdpvar(2,17,'full');
            exit = repmat(b,1,17);
            start = exit+radius*directions;
            rows = [radius>=0,terminalSafeSet.segmentRows(d,start,rate,exit)];
            [left,right,curvature] = terminalSafeSet.deficits(d,start,rate);
            for j = 1:numel(curvature)
                rows = [rows,pcbfHoldCone(-left(j),-right(j),curvature(j))]; %#ok<AGROW>
            end
            status = optimize(rows,-radius,sdpsettings('solver','sedumi','verbose',0));
            assert(status.problem==0,'pcbf:terminal','%s',status.info);
            % Move the vertices slightly inward along certified segments.
            % No tolerance is added to any physical or projection bound.
            scale = 1-1e-5;
            terminal.center = value(b);
            terminal.radius = scale*value(radius);
            terminal.root = root;
            profiles = value(rate);
            core = mean(profiles,2);
            terminal.rate = [core,core+scale*(profiles(:,2:end)-core)];
            assert(isfinite(terminal.radius) && terminal.radius>0 && ...
                all(isfinite([terminal.center;terminal.rate(:)])), ...
                'pcbf:terminal','A finite, positive terminal radius is required.');
            exit = repmat(terminal.center,1,17);
            start = exit+terminal.radius*directions;
            terminalSafeSet.verifySegments(d,start,terminal.rate,exit);
            [left,right,curvature] = terminalSafeSet.deficits(d,start,terminal.rate);
            terminal.peakM = pcbfProjectionRequirement(left,right,curvature);
            assert(all(terminal.peakM<=0,'all'),'pcbf:terminal', ...
                'A terminal vertex or the common center requires positive slack.');
        end

        function rows = membership(terminal,last)
            v = sdpvar(8,1);
            offset = terminal.root*(last-terminal.center);
            rows = [-v<=offset,offset<=v,sum(v)<=terminal.radius];
        end

        function [rate,peakM] = extension(d,last)
            % Evaluate the explicit nominal law at the final center and
            % check both the extension and its repeatable successor.
            t = d.terminal;
            h = t.root*(last-t.center)/t.radius;
            mass = norm(h,1);
            assert(mass<=1,'pcbf:terminal','The final center is outside the terminal set.');
            rate = t.rate*[1-mass;max(h,0);max(-h,0)];
            start = [last,t.center];
            profiles = [rate,t.rate(:,1)];
            terminalSafeSet.verifySegments(d,start,profiles,[t.center,t.center]);
            [left,right,curvature] = terminalSafeSet.deficits(d,start,profiles);
            peakM = pcbfProjectionRequirement(left,right,curvature);
            assert(all(peakM<=0,'all'),'pcbf:extension','Terminal continuation needs slack.');
        end

        function rows = segmentRows(d,start,rate,exit)
            % Each column represents one full entrance enclosure.
            count = size(start,2);
            shift = d.factor*(exit-d.phi*start-d.input*rate);
            operating = d.hard.map*[start;rate];
            room = repmat(d.hard.room,1,count);
            rows = [cone([repmat(d.returnRoom,1,count);shift]), ...
                -room(:)<=operating(:),operating(:)<=room(:)];
            limit = d.rateLimit-d.rateMargin;
            finite = isfinite(limit);
            if any(finite)
                bound = repmat(limit(finite),1,count);
                selected = rate(finite,:);
                rows = [rows,-bound(:)<=selected(:),selected(:)<=bound(:)];
            end
        end

        function verifySegments(d,start,rate,exit)
            shift = d.factor*(exit-d.phi*start-d.input*rate);
            assert(all(vecnorm(shift,2,1)<=d.returnRoom), ...
                'pcbf:transition','A successor shift exceeds the joint storage bound.');
            assert(all(abs(d.hard.map*[start;rate])<=d.hard.room,'all') && ...
                all(abs(rate)+d.rateMargin<=d.rateLimit,'all'), ...
                'pcbf:hardRows','A physical or sensing row failed verification.');
        end

        function [left,right,curvature] = deficits(d,start,rate)
            % Projection deficits in metres for the full entrance enclosure.
            % Choosing a successor changes none of these corner rows.
            g = d.geometry;
            finish = d.phi*start+d.input*rate;
            baseM = g.egoSupportM-d.normal'*d.trim(1:2);
            count = size(start,2);
            copies = ones(size(g.cornerSupportM,1),1);
            left = repmat(g.cornerSupportM(:,1),1,count) ...
                +copies*(baseM+d.projectionM-d.normal'*start(1:2,:));
            right = repmat(g.cornerSupportM(:,2),1,count) ...
                +copies*(baseM+d.exitLossM+d.rotationM-d.normal'*finish(1:2,:));
            curvature = repmat(g.cornerCurvatureM,1,count);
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

        function ok = admissibleSlab(lo,hi,cfg)
            maximum = max(abs(lo),abs(hi));
            ok = lo(4)>0 && hi(4)<=cfg.model.speedMaximum && ...
                maximum(5)<=min(cfg.model.lateralVelocityMaximum,lo(4)*tan(cfg.model.sideslipMaximum)) && ...
                maximum(6)<=cfg.model.yawRateMaximum;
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
    end
end
