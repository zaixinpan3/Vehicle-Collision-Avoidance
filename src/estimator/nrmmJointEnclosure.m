function [value,acceleration]=nrmmJointEnclosure(x,u,parameters,cfg)
    % Bound the bicycle field and body acceleration with shared affine generators.
    [xl,xh]=bounds(x);[ul,uh]=bounds(u);
    if xl(4)<-cfg.model.brakeHoldSpeed || ul(2)<-1 || uh(2)>1
        error('nrmmJointEnclosure:domain','The whole admitted set must lie in the plant domain.');
    end
    [pl,~]=bounds(parameters);
    if any(pl<=-1),error('nrmmJointEnclosure:domain','Nonpositive physical tire parameters.');end
    mass=cfg.vehicle.m;lf=cfg.vehicle.lf;lr=cfg.vehicle.lr;
    normal=mass*cfg.vehicle.gravity/(lf+lr)*[lr;lf];
    scale=cfg.tire.frictionCoefficient.*(1+parameters(3:4)).*normal;
    stiffness=cfg.tire.corneringStiffness.*(1+parameters(1:2));
    range=cfg.model.kinematicSpeedRange;
    if xl(4)>=range(2)
        [body,acceleration]=localFiala(x,u,scale,stiffness,cfg);
    elseif xh(4)<=range(1)
        [body,acceleration]=localKinematic(x,u,scale,cfg);
    elseif xl(4)>cfg.model.scheduleSpeedFloor
        s=(x(4)-range(1))/(range(2)-range(1));
        weight=smoothstep(s);
        [fiala,fialaAcceleration]=localFiala(x,u,scale,stiffness,cfg);
        [kinematic,kinematicAcceleration]=localKinematic(x,u,scale,cfg);
        body=kinematic+weight.*(fiala-kinematic);
        acceleration=kinematicAcceleration+weight.*(fialaAcceleration-kinematicAcceleration);
    else
        % Intersect the two branch domains before evaluating them. An
        % invalid Fiala branch below its floor is never evaluated or dropped.
        low=x;high=x;
        low(4)=nrmmSet.range(xl(4),min(xh(4),range(1)),size(x.generator,2));
        high(4)=nrmmSet.range(range(1),xh(4),size(x.generator,2));
        [a,aa]=localKinematic(low,u,scale,cfg);
        s=(high(4)-range(1))/(range(2)-range(1));weight=smoothstep(s);
        [fiala,fa]=localFiala(high,u,scale,stiffness,cfg);
        [kinematic,ka]=localKinematic(high,u,scale,cfg);
        b=kinematic+weight.*(fiala-kinematic);ba=ka+weight.*(fa-ka);
        [al,ah]=bounds(a);[bl,bh]=bounds(b);
        body=nrmmSet.range(min(al,bl),max(ah,bh),size(a.generator,2));
        [al,ah]=bounds(aa);[bl,bh]=bounds(ba);
        acceleration=nrmmSet.range(min(al,bl),max(ah,bh),size(aa.generator,2));
    end
    value=[x(4)*cos(x(3))-x(5)*sin(x(3)); ...
        x(4)*sin(x(3))+x(5)*cos(x(3));x(6);body];
end

function [body,acceleration]=localFiala(x,u,scale,stiffness,cfg)
    [lo,~]=bounds(x(4));
    if lo<=cfg.model.scheduleSpeedFloor,error('nrmmJointEnclosure:domain','Fiala speed domain is not enclosed.');end
    slip=[atan((x(5)+cfg.vehicle.lf*x(6))/x(4))-u(1);atan((x(5)-cfg.vehicle.lr*x(6))/x(4))];
    [al,ah]=bounds(slip);
    if any(al<=-pi/2 | ah>=pi/2),error('nrmmJointEnclosure:domain','The slip-angle chart is not enclosed.');end
    capacity=scale.*sqrt(max(0,1-u(2)^2));
    lateral=(x(5)+cfg.vehicle.lf*x(6))/x(4);cosine=cos(u(1));sine=sin(u(1));
    tangent=[(lateral*cosine-sine)/(cosine+lateral*sine); ...
        (x(5)-cfg.vehicle.lr*x(6))/x(4)];
    fy=localTires(tangent,stiffness,capacity,true);fx=u(2).*scale;
    frontX=fx(1)*cos(u(1))-fy(1)*sin(u(1));frontY=fx(1)*sin(u(1))+fy(1)*cos(u(1));
    acceleration=[(frontX+fx(2)-localRoadLoad(x(4),cfg))/cfg.vehicle.m;(frontY+fy(2))/cfg.vehicle.m];
    body=[acceleration(1)+x(5)*x(6);acceleration(2)-x(4)*x(6); ...
        (cfg.vehicle.lf*frontY-cfg.vehicle.lr*fy(2))/cfg.vehicle.Iz];
end

function force=localTires(slip,stiffness,capacity,isTangent)
    if nargin<4,isTangent=false;end
    force=nrmmSet(zeros(2,1));
    for i=1:2
        [cl,ch]=bounds(capacity(i));
        if ch==0,force(i)=nrmmSet(0);continue;end
        if cl<=0
            % The force has a finite range at full braking although its
            % input derivative is singular. Use the actual range there.
            [al,ah]=bounds(slip(i));
            if al>=0,lo=-ch;hi=0;elseif ah<=0,lo=0;hi=ch;else,lo=-ch;hi=ch;end
            force(i)=nrmmSet.range(lo,hi,size(capacity.generator,2));
        else
            tangent=slip(i);if ~isTangent,tangent=tan(tangent);end
            value=nrmmSet.fialaForce(stiffness(i)*tangent,capacity(i));
            % This is an exact range of the Fiala formula, not an added
            % tire-force constraint. It prevents polynomial interval
            % dependency from inventing forces beyond its own saturation.
            force(i)=nrmmSet.intersectRange(value,-ch,ch);
        end
    end
end

function [body,acceleration]=localKinematic(x,u,scale,cfg)
    wheelbase=cfg.vehicle.lf+cfg.vehicle.lr;lag=cfg.model.kinematicLagSeconds;
    force=(max(u(2),0)+min(u(2),0)*tanh(x(4)/cfg.model.brakeHoldSpeed)) ...
        *(scale(1)*cos(u(1))+scale(2));
    rate=x(4)*tan(u(1))/wheelbase;
    longitudinal=(force-localRoadLoad(x(4),cfg))/cfg.vehicle.m;
    lateral=(cfg.vehicle.lr*rate-x(5))/lag;
    body=[longitudinal+x(5)*x(6);lateral;(rate-x(6))/lag];
    acceleration=[longitudinal;lateral+x(4)*x(6)];
end

function force=localRoadLoad(speed,cfg)
    r=cfg.roadLoad;magnitude=abs(speed);
    coefficient=r.rollingCoefficient+r.rollingSpeedCoefficient*magnitude+r.rollingQuarticCoefficient*magnitude^4;
    force=.5*r.airDensity*r.dragCoefficient*r.frontalArea*speed*magnitude ...
        +cfg.vehicle.m*cfg.vehicle.gravity*coefficient*tanh(speed/r.rollingTransitionSpeed);
end
