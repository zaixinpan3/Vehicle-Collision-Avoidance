function [rows,loss,shift] = innovationPathProjection(stages,observer,level,rows,variance)
%innovationPathProjection Condition each endpoint row on the current readout.
% Input stages run from the decision through the hold before the endpoint.
% Subtract rows*eCurrent + shift + loss from the nominal projection.
% The third output separates the known signed shift from the symmetric
% residual loss. With two outputs the shift is included in loss.
% The gyro allowance is separate. Rows select position (m) or speed (m/s).
    arguments
        stages struct
        observer (1,1) struct
        level (1,1) double {mustBeFinite,mustBeNonnegative}
        rows (:,:) double {mustBeFinite,mustBeReal}
        variance (:,1) double {mustBeFinite,mustBeNonnegative}
    end
    count = size(rows,1);
    assert(numel(variance)==count,'Provide one observer variance per direction.');
    coefficients = zeros(count,numel(stages)+1);
    coefficients(:,end) = sqrt(variance);
    loss = zeros(count,1);
    shift = zeros(count,1);
    hasCenter = isfield(stages,'residualCenter');
    for i = numel(stages):-1:1
        step = stages(i);
        coefficients(:,i) = vecnorm(rows*observer.correction,2,2);
        if hasCenter
            shift = shift+rows*step.residualCenter;
        end
        loss = loss+step.support(rows);
        rows = rows*(step.A+step.G*step.K);
    end
    if nargout<3
        loss = loss+shift;
    end
    for k = 1:count
        loss(k) = loss(k)+innovationPathBudget(coefficients(k,:)', ...
            observer.decay,observer.source,level);
    end
end
