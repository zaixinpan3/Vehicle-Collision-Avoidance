function [supportM,radiusM,pointM] = pcbfDiskSupport(normal,ego, ...
        egoYawRad,egoHalfAngleRad,targetLengthM,targetWidthM,targetCenterOffsetM)
%pcbfDiskSupport Ego rectangle swept over yaw plus one tracked target disk.
% Both offsets run from reference point to center in the respective body
% axes. The complex target offset uses longitudinal and lateral metres.
% The observer position uncertainty belongs to the endpoint projections.
    arguments
        normal double {mustBeFinite,mustBeNonzero}
        ego (1,1) struct
        egoYawRad (1,1) double {mustBeFinite,mustBeReal}
        egoHalfAngleRad (1,1) double {mustBeFinite,mustBeNonnegative}
        targetLengthM (1,1) double {mustBeFinite,mustBePositive}
        targetWidthM (1,1) double {mustBeFinite,mustBePositive}
        targetCenterOffsetM (1,1) double {mustBeFinite}
    end
    radiusM = hypot(targetLengthM/2+abs(real(targetCenterOffsetM)), ...
        targetWidthM/2+abs(imag(targetCenterOffsetM)));
    offsetM = complex(ego.rectangleOffset(1),ego.rectangleOffset(2));
    [supportM,pointM] = pcbfFootprintSupport(normal,ego.length/2,ego.width/2, ...
        offsetM,egoYawRad,egoHalfAngleRad,radiusM);
end
