function set = nrmmYawSet(action, varargin)
%nrmmYawSet Propagate and intersect closed orientation sets on the circle.
% initialize(center,radius), propagate(set,integralMeasuredRate,errorRadius),
% intersect(set,measurementSet), radiusAbout(set,estimate). Intervals are a
% union in [0,2*pi]. radiusAbout returns the maximum circular distance from
% the supplied estimate, including pi when its antipode belongs to the set. The
% representative is the center of a smallest covering arc (largest gap's
% complement). An empty intersection stays empty and has infinite radius.
% Propagation requires a certified integral-error radius, including hold error
% when the measured rate is sampled. The yaw observer is maintained separately.

    switch string(action)
        case "initialize"
            center = varargin{1};
            radius = varargin{2};
            validateattributes(center, {'double'}, {'real','finite','scalar'});
            validateattributes(radius, {'double'}, {'real','scalar','nonnegative','nonnan'});
            set = localSet(localArc(center-radius,center+radius),center);
        case "propagate"
            previous = varargin{1};
            increment = varargin{2};
            radius = varargin{3};
            validateattributes(increment, {'double'}, {'real','finite','scalar'});
            validateattributes(radius, {'double'}, {'real','scalar','nonnegative','nonnan'});
            if size(previous.intervals,1)==1
                arc=previous.intervals+increment+[-radius,radius];
                set=localSet(localArc(arc(1),arc(2)),previous.heading+increment);
                return
            end
            intervals = zeros(0,2);
            for index = 1:size(previous.intervals,1)
                arc = previous.intervals(index,:)+increment+[-radius,radius];
                intervals = [intervals;localArc(arc(1),arc(2))]; %#ok<AGROW>
            end
            set = localSet(intervals,previous.heading+increment);
        case "intersect"
            previous = varargin{1};
            measurement = varargin{2};
            a=previous.intervals;b=measurement.intervals;tolerance=256*eps(2*pi);
            if size(a,1)==1 && size(b,1)==1 && ...
                    a(1)>b(2)-2*pi+tolerance && a(2)<b(1)+2*pi-tolerance
                lo=max(a(1),b(1));hi=min(a(2),b(2));
                intervals=zeros(0,2);
                if lo<=hi+tolerance,intervals=localArc(min(lo,hi),max(lo,hi));end
                set=localSet(intervals,previous.heading);return
            end
            % Include shifted copies so 0 and 2*pi denote the same point.
            intervals = zeros(0,2);
            for first = 1:size(previous.intervals,1)
                for second = 1:size(measurement.intervals,1)
                    for shift = [-2*pi,0,2*pi]
                        lower = max(previous.intervals(first,1),measurement.intervals(second,1)+shift);
                        upper = min(previous.intervals(first,2),measurement.intervals(second,2)+shift);
                        tolerance = 256*eps(2*pi);
                        if lower <= upper+tolerance
                            intervals = [intervals;localArc(min(lower,upper),max(lower,upper))]; %#ok<AGROW>
                        end
                    end
                end
            end
            set = localSet(intervals,previous.heading);
        case "radiusAbout"
            orientation = varargin{1};
            heading = varargin{2};
            validateattributes(heading, {'double'}, {'real','finite','scalar'});
            set = Inf;
            if ~isempty(orientation.intervals)
                antipode = mod(heading+pi,2*pi);
                tolerance = 256*eps(2*pi);
                endpoints = orientation.intervals;
                antipodes = antipode+[-2*pi,0,2*pi];
                containsAntipode = any(antipodes >= endpoints(:,1)-tolerance ...
                    & antipodes <= endpoints(:,2)+tolerance,"all");
                set = min(pi,max(abs(mod(endpoints-heading+pi,2*pi)-pi),[],"all") ...
                    + tolerance);
                if containsAntipode
                    set = pi;
                end
            end
        otherwise
            error("nrmmYawSet:unknownAction","Unknown orientation-set action.");
    end
end

function intervals = localArc(lower,upper)
    width = upper-lower;
    if width >= 2*pi || ~isfinite(width)
        intervals = [0,2*pi];
        return
    end
    lower = mod(lower,2*pi);
    upper = lower+width;
    if upper <= 2*pi
        intervals = [lower,upper];
    else
        intervals = [0,upper-2*pi;lower,2*pi];
    end
end

function set = localSet(intervals,fallback)
    if size(intervals,1)==1
        gap=(intervals(1)+2*pi)-intervals(2);
        radius=min(pi,max(0,(2*pi-gap)/2));heading=fallback;
        if gap>0,heading=intervals(2)+gap+radius;end
        set=struct("intervals",intervals,"valid",true,"heading",mod(heading+pi,2*pi)-pi,"radius",radius);
        return
    end
    if size(intervals,1)>1 && any(diff(intervals(:,1))<0)
        [~,order]=sort(intervals(:,1));
        intervals=intervals(order,:);
    end
    merged = zeros(size(intervals));count=0;
    for index = 1:size(intervals,1)
        if count==0 || intervals(index,1) > merged(count,2)+256*eps(2*pi)
            count=count+1;merged(count,:) = intervals(index,:);
        else
            merged(count,2) = max(merged(count,2),intervals(index,2));
        end
    end
    merged=merged(1:count,:);
    heading = fallback;
    radius = Inf;
    if ~isempty(merged)
        gaps = [merged(2:end,1);merged(1,1)+2*pi]-merged(:,2);
        gap = max(gaps);
        radius = min(pi,max(0,(2*pi-gap)/2));
        if gap > 0
            centers = mod(merged(gaps==gap,2)+gap+radius,2*pi);
            heading = min(centers);
        end
    end
    set = struct("intervals",merged,"valid",~isempty(merged), ...
        "heading",mod(heading+pi,2*pi)-pi,"radius",radius);
end
