function [supportM,radiusM,pointM] = pcbfDiskSupport(normal,ego, ...
        egoYawRad,egoHalfAngleRad,targetLengthM,targetWidthM)
%pcbfDiskSupport Swept ego rectangle and target disk about their mass centers.
% The observer position uncertainty belongs to the endpoint projections.
    arguments
        normal double {mustBeFinite,mustBeNonzero}
        ego (1,1) struct
        egoYawRad (1,1) double {mustBeFinite,mustBeReal}
        egoHalfAngleRad (1,1) double {mustBeFinite,mustBeNonnegative}
        targetLengthM (1,1) double {mustBeFinite,mustBePositive}
        targetWidthM (1,1) double {mustBeFinite,mustBePositive}
    end
    radiusM = hypot(targetLengthM,targetWidthM)/2;
    [supportM,pointM] = pcbfFootprintSupport(normal,ego.length/2,ego.width/2, ...
        egoYawRad,egoHalfAngleRad,radiusM);
end
