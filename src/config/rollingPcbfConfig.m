function c = rollingPcbfConfig(observer,steps,relativePositionM,speedMps, ...
        halfWidth,courseErrorRad,normal,parameterRadius)
%rollingPcbfConfig Fixed-horizon relative prediction contract in SI units.
% The speed band and course readout bound must cover every segment.
% The box is centered at straight, speed-matched travel. Its half widths
% apply to [rhoHat (m); sHat (m/s); course (rad); r (rad/s); steer (rad); ratio].
    arguments
        observer (1,1) struct
        steps (1,1) double {mustBeInteger,mustBePositive,mustBeFinite}
        relativePositionM (2,1) double {mustBeReal,mustBeFinite}
        speedMps (1,2) double {mustBePositive,mustBeFinite}
        halfWidth (8,1) double {mustBePositive,mustBeFinite}
        courseErrorRad (1,1) double {mustBeNonnegative,mustBeFinite}
        normal (2,1) double {mustBeReal,mustBeFinite}
        parameterRadius (4,1) double {mustBeNonnegative,mustBeFinite} = zeros(4,1)
    end
    c = struct('steps',steps,'observer',observer,'relativePositionM',relativePositionM, ...
        'speedMps',speedMps,'halfWidth',halfWidth,'courseErrorRad',courseErrorRad, ...
        'normal',normal,'parameterRadius',parameterRadius,'levelCap',1);
end
