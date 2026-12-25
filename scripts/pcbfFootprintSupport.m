function [supportM,pointM,criticalRad] = pcbfFootprintSupport( ...
        normal,halfLengthM,halfWidthM,headingRad,halfAngleRad,radiusM)
%pcbfFootprintSupport Swept centered rectangle plus a disk in complex axes.
% pointM attains the support for each unit direction. criticalRad is
% the least arc half-width for which the convex sweep becomes a disk.
    arguments
        normal double {mustBeFinite,mustBeNonzero}
        halfLengthM (1,1) double {mustBeFinite,mustBePositive}
        halfWidthM (1,1) double {mustBeFinite,mustBePositive}
        headingRad (1,1) double {mustBeFinite,mustBeReal}
        halfAngleRad (1,1) double {mustBeFinite,mustBeNonnegative}
        radiusM (1,1) double {mustBeFinite,mustBeNonnegative} = 0
    end
    n = normal(:)./abs(normal(:));
    x = halfLengthM*[1,1,-1,-1];
    y = halfWidthM*[1,-1,1,-1];
    cornersM = complex(x,y);
    centeredM = exp(1i*headingRad)*cornersM;
    turnRad = angle(n.*conj(centeredM));
    turnRad = min(halfAngleRad,max(-halfAngleRad,turnRad));
    candidatesM = centeredM.*exp(1i*turnRad);
    [bestM,index] = max(real(conj(n).*candidatesM),[],2);
    supportM = reshape(bestM+radiusM,size(normal));
    if nargout>1
        selected = sub2ind(size(candidatesM),(1:numel(n))',index);
        pointM = reshape(candidatesM(selected)+radiusM*n,size(normal));
    end
    if nargout>2
        % Half the largest angular gap between consecutive corners.
        criticalRad = atan2(max(halfLengthM,halfWidthM),min(halfLengthM,halfWidthM));
    end
end
