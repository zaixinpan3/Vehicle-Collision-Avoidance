function coefficientM = pcbfCornerMajorant(base,update)
%pcbfCornerMajorant Least common quadratic coefficient in metres.
% Columns are the two endpoints. Each row refers to the same body
% corner in both inputs. The arc and its normal must agree.
    arguments
        base (1,1) struct
        update (1,1) struct = base
    end
    % Fix the original endpoint supports. Refining either corner bound
    % then decreases the required coefficient or leaves it unchanged.
    supportM = min(base.cornerSupportM,update.cornerSupportM);
    curvatureM = min(base.cornerCurvatureM,update.cornerCurvatureM);
    deficitM = base.supportM-supportM;
    coefficientM = max(0,max(curvatureM-sum(sqrt(deficitM),2).^2));
end
