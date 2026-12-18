function [results,certificates]=benchmarkHoldSeparationDirections()
% Compare integrated certificates on identical open-loop test trajectories.
% The intersecting trajectories exercise positive deficits, including overlap.
    root=fileparts(fileparts(mfilename('fullpath')));
    addpath(fullfile(root,'src','config'),fullfile(root,'src','estimator'),fullfile(root,'src','controller'));
    setupJointNlpSolver;
    cfg=collisionAvoidanceControllerConfig(struct('referenceSpeed',8,'outputFeedback',struct('nlpJit',false)));
    member=struct('ego',[0;0;0;8;0;0],'target',[],'parameters',ones(4,1),'sensorBias',zeros(7,1));
    % Initial target x, y (m), body heading (rad), and speed (m/s).
    poses=[10,3.4,pi,8;6,5,-pi/2,8;6,-5,pi/2,8;7,3,-pi/4,5;7,0,.4,0;14,3,pi,8];
    measures=zeros(size(poses,1),4);
    certificates=cell(size(poses,1),1);
    for k=1:size(poses,1)
        member.target=[poses(k,:).';0;0;1.6;2.4;.95;0;0];
        request=struct('operation',"validateInputSequence",'cfg',cfg,'hypotheses',member, ...
            'input',zeros(2,1),'inputs',zeros(2,32));
        replay=solvePredictiveControl("outputFeedback",request);
        rows=replay.trajectories{1}.density;
        hull=predictiveSafetyGeometry.commonDensity(rows(:,1:4));
        multiple=predictiveSafetyGeometry.commonDensity(rows);
        certificates{k}=struct('rows',rows,'integral',multiple);
        assert(all(multiple<=hull+1e-10));
        measures(k,:)=[nnz(hull>0),nnz(hull-multiple>1e-9),cfg.controller.sampleTime*[sum(hull),sum(multiple)]];
    end
    results=array2table([poses,measures],'VariableNames',{'xMeters','yMeters','headingRadians','speedMps', ...
        'positiveHolds','tightenedHolds','hullMeterSeconds','multipleMeterSeconds'});
end
