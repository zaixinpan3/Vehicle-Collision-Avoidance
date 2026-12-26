function [supportM,pointM,cornerSupportM,cornerM] = pcbfFootprintSupport( ...
        normal,halfLengthM,halfWidthM,headingRad,halfAngleRad)
%pcbfFootprintSupport Project a centered rectangle over a heading interval.
% The interval is headingRad +/- halfAngleRad in rad. Each column of
% cornerSupportM lists the four corner projections for one direction
% and interval. Each row keeps its body coordinate across all columns.
    arguments
        normal double {mustBeFinite,mustBeNonzero}
        halfLengthM (1,1) double {mustBeFinite,mustBePositive}
        halfWidthM (1,1) double {mustBeFinite,mustBePositive}
        headingRad double {mustBeFinite,mustBeReal}
        halfAngleRad double {mustBeFinite,mustBeNonnegative}
    end
    cornerM = complex(halfLengthM*[1;1;-1;-1],halfWidthM*[1;-1;1;-1]);
    n = normal./abs(normal);
    % Each corner has period 2*pi. Its projection is largest at alignment
    % or at the nearer end of the allowed heading interval.
    % Reserve the first dimension for corners during array expansion.
    relative = conj(n).*exp(1i*headingRad);
    turnRad = angle(cornerM.*shiftdim(relative,-1));
    residualRad = max(0,abs(turnRad)-shiftdim(halfAngleRad,-1));
    projectionsM = abs(cornerM).*cos(residualRad);
    [bestM,index] = max(projectionsM,[],1);
    supportM = shiftdim(bestM,1);
    cornerSupportM = reshape(projectionsM,4,[]);
    if nargout>1
        pointsM = abs(cornerM).*exp(1i*sign(turnRad).*residualRad);
        selected = index(:).'+4*(0:numel(index)-1);
        pointM = n.*reshape(pointsM(selected),size(supportM));
    end
end
