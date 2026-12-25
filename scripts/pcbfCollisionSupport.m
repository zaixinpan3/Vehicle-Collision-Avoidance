function [supportM,pointM,fraction] = pcbfCollisionSupport( ...
        normal,bodyPointM,startPointM,endPointM,accelPointMps2,holdS)
%pcbfCollisionSupport Support and witness of the continuous hold cover.
% Use complex points exposing the swept body difference and the relative
% acceleration set along normal, and the endpoint sets along -normal.
% A scalar point can be shared by all directions. The acceleration set
% contains zero. The signed clearance along the unit normal is -supportM.
    arguments
        normal double {mustBeFinite,mustBeNonzero}
        bodyPointM double {mustBeFinite}
        startPointM double {mustBeFinite}
        endPointM double {mustBeFinite}
        accelPointMps2 double {mustBeFinite}
        holdS (1,1) double {mustBeFinite,mustBePositive}
    end
    for point = {bodyPointM,startPointM,endPointM,accelPointMps2}
        assert(isscalar(point{1}) || isequal(size(point{1}),size(normal)), ...
            'pcbfCollisionSupport:Size','Each point must be scalar or match normal.');
    end
    n = normal./abs(normal);
    curvatureM = (holdS^2/2)*real(conj(n).*accelPointMps2);
    assert(all(curvatureM>=0,'all'),'pcbfCollisionSupport:Acceleration', ...
        'The relative acceleration support must be nonnegative.');
    changeM = real(conj(n).*(endPointM-startPointM));
    % The exposed time is the lower endpoint or the interior minimum.
    fraction = double(changeM<0);
    interior = abs(changeM)<curvatureM;
    fraction(interior) = 0.5*(1-changeM(interior)./curvatureM(interior));
    alphaS2 = (holdS^2/2)*fraction.*(1-fraction);
    pointM = bodyPointM-(1-fraction).*startPointM-fraction.*endPointM ...
        +alphaS2.*accelPointMps2;
    supportM = real(conj(n).*pointM);
end
