function L=kklMovingChartBound(domain,omega)
% Upper bound on Lip(Q*T-I) in Euclidean coordinates scaled by 1 m,
% 1 m/s and 1 m/s^2. Only positive-speed charts admit this argument.
    v=domain.speedMaximum;floorSpeed=domain.speedMinimum;
    validateattributes(omega,{'double'},{'real','scalar','finite','positive'});
    if floorSpeed<=0,L=Inf;return;end
    A=domain.scalarAccelerationMaximum;k=sin(domain.sideslipMaximum)/domain.rearAxleDistance;
    f=hypot(A,k*v^2);
    ld=1/floorSpeed;la=1+f*ld;lk=la/floorSpeed^2+2*f/floorSpeed^3;
    % Choose a common moving segment. For each pair, bound variation
    % of the coefficients and the rotated course in the backward jerk.
    T=1;
    if A>0,T=min(T,floorSpeed/(2*A));end
    V=v+A*T;s=v*T+A*T^2/2;
    lv=1+T*la;ls=T+T^2*la/2;
    course=ld+k*ls+s*lk;
    jerk=(k^2*V^3+3*A*k*V)*course ...
        +2*k*V^3*lk+3*k^2*V^2*lv+3*(la*k*V+A*lk*V+A*k*lv);
    % On the tail the remainder after subtracting the quadratic jet has
    % Lipschitz bound ls(t)+s(t)*ld+s(t)^2*lk/2+t+t^2/2.
    tail=[0,2+v*ld,(la+A*ld+v^2*lk+1)/2,v*A*lk/2,A^2*lk/8];
    poles=omega./(1:3);remainder=jerk./poles.^3;
    for j=1:3
        l=poles(j);
        for n=1:4
            moment=factorial(n)/l^n*gammainc(l*T,n+1,'upper');
            remainder(j)=remainder(j)+tail(n+1)*moment;
        end
    end
    Q=diag([1,omega,omega^2])*[3,-3,1;2.5,-4,1.5;.5,-1,.5];
    L=norm(abs(Q)*remainder.');
end
