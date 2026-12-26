classdef nrmmTargetParameters
% Current-readout bounds for (A/V,kappa*V). No box survives as a prior.
% Complex multiplication represents aI+bJ in the frozen decision frame.
    methods (Static)
        function box = observe(o,cfg)
            turn = cfg.curvatureMax*min(cfg.targetSpeedMax,o.speed+o.rw);
            box = [-Inf Inf;-turn turn];
            if o.resolved
                limit = cfg.targetAccelerationMax/o.speedLower;
                box(1,:) = [-limit limit];
                % Young's inequality on the joint ellipsoid support plus
                % |z|*Rv. The choice below maximizes the quadratic coefficient.
                t = o.rx(2)/o.rw;
                u = o.speedLower*(o.speed+o.rw);
                center = (conj(o.w)*o.x(3)-o.p(2,3)/t)/u;
                radius2 = abs(center)^2+(o.p(3,3)/t-abs(o.x(3))^2)/u;
                assert(radius2>=0,'nrmmFlow:parameters','Empty joint motion disk.');
                mid = [real(center);imag(center)];
                box = intersectBox(box,mid+sqrt(radius2)*[-1 1]);
            end
        end

        function [coef,loss] = heldMoment(schedule,time,lambda)
            % A single frozen generator and its matching model residual.
            validateattributes(time,{'double'},{'real','finite','nonnegative','<=',schedule.duration});
            validateattributes(lambda,{'double'},{'scalar','real','finite','nonnegative'});
            x = schedule.center*time;
            coef = lambda*time.*phi(x,1)+time.^2.*phi(x,2);
            loss = schedule.bound*(lambda*time.^2.*phi(real(x),2)+time.^3.*phi(real(x),3));
        end

        function lower = signedAcceleration(box,o,schedule,h,n,chord,limit)
            % Bound the projection for every time, including uncertain axes.
            % All intervals below enclose the whole hold, with no time grid.
            lower = -limit;
            if ~schedule.forward || h>schedule.duration,return;end
            angleError = 2*asin(min(1,chord/2));
            a = conj(n)*o.x(3);
            ra = o.rx(3);
            x = schedule.center*h;
            base = projectedMinimum(a,sort([0 imag(x)]),angleError)-ra;
            drift = min(base,base*exp(real(x)))-schedule.bound*h*phi(real(x),1);

            % Direct arc. For fixed phase and initial acceleration the
            % projection is affine in 2*t+sigma*t^2. Test both endpoints.
            mid = mean(box,2);
            width = max(diff(box,1,2))/2;
            ratio = crossRatio(mid(1),mid(2));
            turns = productRange(box(2,:),[0 h*(1+box(1,2)*h/2)]);
            extent = 2*h+box(1,2)*h^2;
            factor = 1+1i*extent*ratio;
            first = projectedMinimum(a,turns,angleError)-ra;
            last = projectedMinimum(a*factor,turns,angleError)-abs(factor)*ra ...
                -extent*width*min(limit,abs(a)+ra);
            lower = max([lower drift min(first,last)]);
        end

        function [coef,error,velocity,velocityError] = moment(box,time,lambda)
            % Row coefficient and a uniform operator radius over the box.
            assert(all(isfinite(box),'all') && all(1+box(1,1)*time>0), ...
                'nrmmFlow:motion','A positive-speed parameter box is required.');
            mid = mean(box,2);
            width = diff(box,1,2)/2;
            s = mid(1);
            w = mid(2);
            base = time.*(lambda+time/2);
            if all(box(2,:)==0)
                coef = base;
                error = zeros(size(time));
                velocity = time;
                velocityError = error;
                return
            end
            dist = time.*(1+s*time/2);
            phi = w*dist;
            % (exp(i*phi)-1)/(i*phi)-1 without cancellation at zero.
            small = abs(phi)<1e-3;
            x = 1i*phi;
            tail = zeros(size(time));
            tail(~small) = expm1(x(~small))./x(~small)-1;
            y = x(small);
            tail(small) = y.*(1/2+y.*(1/6+y.*(1/24+y.*(1/120+y/720))));
            if s==0 && w==0
                coef = base;
                velocity = time;
            else
                velocity = (s*time+(1+s*time).*expm1(x))/(s+1i*w);
                coef = (s*base+dist.*tail+lambda*(1+s*time).*expm1(x))/(s+1i*w);
            end
            % a(t)/a(0) = exp(i*phi)*(1+i*(2t+s*t^2)*s*w/(s+i*w)).
            % The cross ratio is 1-Lipschitz in the infinity norm.
            ratio = abs(crossRatio(s,w));
            angleError = width(2)*time+time.^2/2* ...
                (abs(w)*width(1)+(abs(s)+width(1))*width(2));
            shapeError = (2*time+max(abs(box(1,:)))*time.^2)*max(width) ...
                +time.^2*width(1)*ratio;
            accelerationError = shapeError+min(2,angleError).*(1+(2*time+abs(s)*time.^2)*ratio);
            velocityError = time.*accelerationError;
            error = base.*accelerationError;
            if s~=0 || w~=0
                % Integrated exponential Taylor remainder for the small-angle branch.
                error(small) = error(small)+abs(dist(small)).*abs(y).^6/(5040*hypot(s,w));
            end
        end
    end
end

function value = crossRatio(s,w)
    value = 0;
    if w~=0
        value = (s/(s+1i*w))*w;
    end
end

function result = intersectBox(a,b)
    result = [max(a(:,1),b(:,1)) min(a(:,2),b(:,2))];
    assert(all(result(:,1)<=result(:,2)),'nrmmFlow:parameters','Empty motion intersection.');
end

function range = productRange(a,b)
    values = a.'*b;
    range = [min(values,[],'all') max(values,[],'all')];
end

function value = projectedMinimum(vector,turns,angleError)
    % The greatest angular deviation from the projection axis is capped at pi.
    center = vector*exp(1i*mean(turns));
    deviation = abs(angle(center))+diff(turns)/2+angleError;
    value = abs(vector)*cos(min(pi,deviation));
end

function value = phi(x,order)
    % Power series near zero avoids cancellation through the cubic term.
    persistent coefficients
    if isempty(coefficients)
        coefficients = 1./cumprod(1:19);
    end
    small = abs(x)<0.5;
    y = x(small);
    z = x(~small);
    value = zeros(size(x));
    if ~isempty(y)
        series = ones(size(y))*coefficients(16+order);
        for j = 15:-1:0
            series = coefficients(j+order)+y.*series;
        end
        value(small) = series;
    end
    if ~isempty(z)
        direct = expm1(z)./z;
        for j = 1:order-1
            direct = (direct-coefficients(j))./z;
        end
        value(~small) = direct;
    end
end
