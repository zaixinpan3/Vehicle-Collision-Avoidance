classdef nrmmSensorFrame
    % Shared sensor validation, initialization and timestamps for experiments.
    methods (Static)
        function runtime = recordMeasurementTimes(runtime, observerInput)
            runtime.lastInputSampleTime = observerInput.time;
            runtime.lastGnssTime = observerInput.time;
            runtime.lastImuTime = observerInput.time;
            runtime.lastGyroscopeTime = observerInput.time;
            if observerInput.radarDetectionAvailable,runtime.lastRadarTime=observerInput.time;end
        end

        function observerInput = synchronizedInput(frame, runtime)
            [radarRelativePosition, radarDetectionAvailable] = ...
                nrmmSensorFrame.radarPosition(frame, runtime);
            observerInput = struct( ...
                "time", nrmmSensorFrame.requiredFrameScalar(frame, "time"), ...
                "gnssPosition", [ ...
                    nrmmSensorFrame.requiredFrameScalar(frame, "xGps"); ...
                    nrmmSensorFrame.requiredFrameScalar(frame, "yGps")], ...
                "bodyAcceleration", [ ...
                    nrmmSensorFrame.requiredFrameScalar(frame, "longitudinalAcceleration"); ...
                    nrmmSensorFrame.requiredFrameScalar(frame, "lateralAcceleration")], ...
                "yawRate", nrmmSensorFrame.requiredFrameScalar(frame, "yawRateMeasured"), ...
                "radarRelativePosition", radarRelativePosition, ...
                "radarDetectionAvailable", radarDetectionAvailable, ...
                "radarTargetIdentifier", runtime.targetIdentifier);
            tolerance = nrmmSensorFrame.timeTolerance([observerInput.time; ...
                runtime.currentTime; runtime.samplePeriod]);
            if abs(observerInput.time-runtime.currentTime) > tolerance
                error("onlineNrmmTrackingRuntime:offSampleGrid", ...
                    "The synchronized frame time must equal the observer time.");
            end

            observerInput.heldInput=[];
            if isfield(frame,'heldSteeringAngle') && isfield(frame,'heldBrakingRatio')
                observerInput.heldInput=[nrmmSensorFrame.requiredFrameScalar(frame,'heldSteeringAngle'); ...
                    nrmmSensorFrame.requiredFrameScalar(frame,'heldBrakingRatio')];
            end
        end

        function [radar, available] = radarPosition(frame, runtime)
            if ~isstruct(frame) || ~isscalar(frame) || ~isfield(frame,"radarRelativePosition") ...
                    || isempty(frame.radarRelativePosition)
                error("onlineNrmmTrackingRuntime:missingSynchronizedRadar", ...
                    "Every observer frame must contain a synchronized radar position.");
            end
            radar=double(frame.radarRelativePosition);
            available=true;
            if isfield(frame,"radarDetectionAvailable") && ~isempty(frame.radarDetectionAvailable)
                available=frame.radarDetectionAvailable;
                if ~isscalar(available) || ~(islogical(available) || ...
                        (isnumeric(available) && isfinite(available) && any(available==[0,1])))
                    error("onlineNrmmTrackingRuntime:invalidRadarDetectionAvailability", ...
                        "radarDetectionAvailable must be a logical scalar.");
                end
                available=logical(available);
            end
            if ~isvector(radar) || numel(radar)~=2
                error("onlineNrmmTrackingRuntime:invalidSynchronizedRadar", ...
                    "radarRelativePosition must be a two-vector.");
            end
            radar=radar(:);
            if (available && any(~isfinite(radar))) || (~available && any(~isnan(radar)))
                error("onlineNrmmTrackingRuntime:invalidSynchronizedRadar", ...
                    "A detected position must be finite; an unavailable position must be NaN.");
            end
            if isfield(frame,"radarTargetIdentifier") && ~isempty(frame.radarTargetIdentifier)
                identifier=string(frame.radarTargetIdentifier);
                if ~isscalar(identifier) || ismissing(identifier) || strlength(identifier)==0
                    error("onlineNrmmTrackingRuntime:invalidRadarTargetIdentifier", ...
                        "radarTargetIdentifier must be nonempty scalar text.");
                end
                if identifier~=runtime.targetIdentifier
                    error("onlineNrmmTrackingRuntime:unknownRadarTargetIdentifier", ...
                        "The measurement identifier must match the initialized target.");
                end
            end
        end

        function targetState = initialTarget(options)
            targetState=nrmmSensorFrame.requiredOptionVector(options,"targetInitialState",6);
        end

        function identifier = targetIdentifier(options)
            identifier="";
            if ~isfield(options,"targetIdentifier") || isempty(options.targetIdentifier),return;end
            identifier=string(options.targetIdentifier);
            if ~isscalar(identifier) || ismissing(identifier) || strlength(identifier)==0
                error("onlineNrmmTrackingRuntime:invalidTargetIdentifier", ...
                    "options.targetIdentifier must be nonempty scalar text.");
            end
        end

        function value = optionFiniteScalar(options, fieldName, defaultValue)
            if isfield(options, fieldName) && ~isempty(options.(fieldName))
                value = double(options.(fieldName));
            else
                value = defaultValue;
            end
            if ~isscalar(value) || ~isfinite(value)
                error("onlineNrmmTrackingRuntime:invalidOption", ...
                    "options.%s must be a finite scalar.", fieldName);
            end
        end

        function value = requiredOptionScalar(options, fieldName)
            if ~isfield(options, fieldName) || isempty(options.(fieldName))
                error("onlineNrmmTrackingRuntime:missingInitialState", ...
                    "options.%s is required.", fieldName);
            end
            value = double(options.(fieldName));
            if ~isscalar(value) || ~isfinite(value)
                error("onlineNrmmTrackingRuntime:invalidInitialState", ...
                    "options.%s must be a finite scalar.", fieldName);
            end
        end

        function value = requiredOptionVector(options, fieldName, count)
            if ~isfield(options, fieldName) || isempty(options.(fieldName))
                error("onlineNrmmTrackingRuntime:missingInitialState", ...
                    "options.%s is required.", fieldName);
            end
            value = double(options.(fieldName));
            if ~isequal(size(value), [count, 1]) || any(~isfinite(value))
                error("onlineNrmmTrackingRuntime:invalidInitialState", ...
                    "options.%s must be a finite %d-by-1 vector.",fieldName,count);
            end
        end

        function value = requiredFrameScalar(frame, fieldName)
            if ~isstruct(frame) || ~isscalar(frame) ...
                    || ~isfield(frame, fieldName) || isempty(frame.(fieldName))
                error("onlineNrmmTrackingRuntime:missingSynchronizedSignal", ...
                    "Every observer frame must contain %s.", fieldName);
            end
            value = double(frame.(fieldName));
            if ~isscalar(value) || ~isfinite(value)
                error("onlineNrmmTrackingRuntime:invalidSynchronizedSignal", ...
                    "frame.%s must be a finite scalar.", fieldName);
            end
        end

        function rotation = rotation(yaw)
            rotation = [cos(yaw), -sin(yaw); sin(yaw), cos(yaw)];
        end

        function value = wrapToPi(value)
            value = mod(value+pi, 2.0*pi)-pi;
        end

        function tolerance = timeTolerance(time)
            tolerance = 64.0*eps(max(1.0, max(abs(time))));
        end

        function addProjectPaths()
            % Avoid changing MATLAB's search path on every observer publication.
            % Detect an external path reset instead of caching availability forever.
            persistent preparedPath
            currentPath=path;
            if isequal(currentPath,preparedPath),return;end
            estimatorRoot=fileparts(mfilename("fullpath"));repoRoot=fileparts(estimatorRoot);
            required={char(fullfile(repoRoot,'config')),char(estimatorRoot)};
            nativePath=char(fullfile(fileparts(repoRoot),'solver','nrmm'));
            if isfolder(nativePath),required{end+1}=nativePath;end
            entries=strsplit(currentPath,pathsep);missing=required(~ismember(required,entries));
            if ~isempty(missing),addpath(missing{:});end
            preparedPath=path;
        end
    end
end
