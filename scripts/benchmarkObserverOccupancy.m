function result=benchmarkObserverOccupancy()
%benchmarkObserverOccupancy Compare revisions on identical target-position samples.
% Use the same script in each revision. The ego frame is fixed and known.
% Each forecast is a fresh one-second box, before any controller horizon shift or intervention.
% Areas are normalized by the physical rectangle area. The marginal column
% queries the same estimate before intersecting with the direct moment disk.
% Joint columns measure the optional Schur footprint recheck separately.
% A revision without that query leaves these columns unavailable.
% The synthetic detector supplies body heading below 1 m/s.
    rootDirectory=fileparts(fileparts(mfilename('fullpath')));
    addpath(fullfile(rootDirectory,'src','estimator'),fullfile(rootDirectory,'src','controller'),fullfile(rootDirectory,'src','config'));
    cfg=collisionAvoidanceControllerConfig();
    cfg.target.observerDomain=struct('scalarAccelerationMaximum',5,'sideslipMaximum',.06);
    design=onlineNrmmTrackingRuntime('prepareTarget',cfg);
    stream=RandStream('mt19937ar','Seed',20261104);
    period=cfg.outputFeedback.sensorPeriod;
    time=(0:period:3).';
    radius=.02;
    noise=radius*sqrt(rand(stream,1,numel(time))).*exp(2i*pi*rand(stream,1,numel(time)));
    % Each row supplies the admission speed, acceleration and sideslip.
    cases=[15,0,0;15,-.6,.01;2,-2,-.012;0,0,0];
    records=cell(size(cases,1),1);
    canRecheck=ismethod('predictiveSafetyGeometry','restrictToMomentFootprint');
    for scenario=1:size(cases,1)
        initial=[20;4;.7;cases(scenario,:).';1.6;2.4;.95;0;0];
        track=[];values=NaN(numel(time),3);boxes=NaN(numel(time),5);
        marginalAreaRatio=NaN(numel(time),1);refined=NaN(numel(time),3);
        evaluated=false(numel(time),1);
        for k=1:numel(time)
            now=predictiveSafetyGeometry.predictTarget(initial,time(k));
            position=now(1:2)+[real(noise(k));imag(noise(k))];
            heading=NaN;
            if now(4)<1,heading=now(3);end
            timer=tic;
            [track,motion]=onlineNrmmTrackingRuntime('targetPoint',track,time(k), ...
                position,0,cfg,heading,radius);
            if ~isempty(motion)
                root=[mean(track.positionBounds,2);motion(:);initial(7:11)];
                limits=track.motionBounds;
                observation=nrmmControllerErrorBounds('footprintObservation',track,root,limits,design.domain);
                if isfield(track,'clockSize')
                    observation.clock=track.clock(:,1:track.clockSize);
                    if track.restCompatible,observation.clock(:,end+1)=[0;0];end
                end
                if isfield(track,'targetChain') && ~track.targetChain.fresh && size(track.targetChain.z,2)>=4 && observation.speed(2)>0
                    motionLimits=[observation.speed,limits(:,1),sin(limits(:,2))/root(7)];
                    observation.moments=jordanMomentConsistency.predictionModel(track.targetChain,design.bandwidth, ...
                        motionLimits,design.domain.yawRateMaximum,track.restCompatible);
                    observation.physicalHalfSize=root(8:9);
                end
                root(8:9)=root(8:9)+norm(diff(track.positionBounds,1,2))/2;
                box=predictiveSafetyGeometry.targetMotionEnvelope(root,limits,1,[],design.domain,observation);
                values(k,3)=toc(timer);
                values(k,1)=prod(box(8:9))/prod(initial(8:9));
                % Reuse the same observer state and physical priors for the
                % marginal comparison. Exclude this second query from timing.
                marginalAreaRatio(k)=values(k,1);
                if isfield(observation,'moments')
                    marginal=rmfield(observation,'moments');
                    prior=predictiveSafetyGeometry.targetMotionEnvelope(root,limits,1,[],design.domain,marginal);
                    marginalAreaRatio(k)=prod(prior(8:9))/prod(initial(8:9));
                end
                truth=predictiveSafetyGeometry.predictTarget(initial,time(k)+1);
                rotor=@(a) [cos(a),-sin(a);sin(a),cos(a)];
                boxCenter=box(1:2)+rotor(box(3))*box(10:11);
                boxes(k,:)=[boxCenter;box(3);box(8:9)].';
                corners=truth(1:2)+rotor(truth(3))*(truth(10:11)+truth(8:9).*[-1,1,1,-1;-1,-1,1,1]);
                local=rotor(-box(3))*(corners-box(1:2))-box(10:11);
                values(k,2)=max(abs(local)-box(8:9),[],'all');
                % Force the optional witness query here to isolate its
                % contribution on every sample (outside ordinary step timing).
                if canRecheck
                    timer=tic;
                    [joint,evaluated(k)]=predictiveSafetyGeometry.restrictToMomentFootprint(box,root,limits,observation,1);
                    refined(k,3)=toc(timer);
                    local=rotor(-joint(3))*(corners-joint(1:2))-joint(10:11);
                    refined(k,1:2)=[prod(joint(8:9))/prod(initial(8:9)),max(abs(local)-joint(8:9),[],'all')];
                end
            else
                values(k,3)=toc(timer);
            end
        end
        records{scenario}=table(repmat(scenario,numel(time),1),time,values(:,1),values(:,2),values(:,3), ...
            boxes(:,1),boxes(:,2),boxes(:,3),boxes(:,4),boxes(:,5),marginalAreaRatio,refined(:,1),refined(:,2),refined(:,3),evaluated, ...
            'VariableNames',{'scenario','ageSeconds','areaRatio','maximumCornerExcessMeters','stepSeconds', ...
            'centerX','centerY','heading','halfLength','halfWidth','marginalAreaRatio','jointAreaRatio', ...
            'jointCornerExcessMeters','recheckSeconds','evaluatedVelocityTiles'});
    end
    result=vertcat(records{:});
end
