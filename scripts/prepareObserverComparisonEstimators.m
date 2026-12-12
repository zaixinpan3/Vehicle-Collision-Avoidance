function estimators = prepareObserverComparisonEstimators(names, cfg)
% prepareObserverComparisonEstimators Build the paired estimator table for one configuration.
%
% names selects "covariant", the optional "structured" comparator and Sharma
% variants named sharma[Corrected](Certified|Matched)(Hold|Predictor):
%   Corrected  restores the ego-velocity term omitted from eqs. (62)-(63);
%   Certified  theta above the Theorem 1 threshold, Matched scales theta so the
%              slowest Sharma pole matches the reference position-feedback chain;
%   Hold       zero-order-held GPS/radar samples, Predictor the output-predictor
%              sampled realization the comparator uses.
% cfg is the nrmmTrackingConfig-style configuration of the scenario. Every entry
% carries the runtime function handle, the synthesized design and a description.
% The comparator design is synthesized once and shared by the matched variants.

    arguments
        names (1, :) string
        cfg (1, 1) struct
    end

    reference = covariantHighGain.parameters(cfg);
    if any(names=="structured")
        structuredDesign = synthesizeNrmmObserverGains(cfg);
        if ~any(names=="covariant"),reference=structuredDesign;end
    end
    estimators = struct([]);
    for name = names
        switch name
            case "covariant"
                estimator = struct("name",name,"runtime",@onlineNrmmTrackingRuntime, ...
                    "design",reference,"description","Covariant high-gain observer");
            case "structured"
                estimator = struct("name", name, "runtime", @structuredObserverComparison, ...
                    "design", structuredDesign, ...
                    "description", "structured NRMM research comparator");
            otherwise
                estimator = localSharmaEstimator(name, cfg, reference);
        end
        if isempty(estimators)
            estimators = estimator;
        else
            estimators(end+1) = estimator; %#ok<AGROW>
        end
    end
end

function estimator = localSharmaEstimator(name, cfg, reference)
% localSharmaEstimator Decode sharma<Corrected><Certified|Matched><Hold|Predictor>.
    label = string(name);
    if ~startsWith(label, "sharma")
        error("prepareObserverComparisonEstimators:unknownEstimator", ...
            "Unknown estimator %s.", label);
    end
    remainder = extractAfter(label, "sharma");
    variant = "published";
    variantText = "as published";
    if startsWith(remainder, "Corrected")
        variant = "corrected";
        variantText = "with the omitted ego-velocity term restored";
        remainder = extractAfter(remainder, "Corrected");
    end
    if startsWith(remainder, "Certified")
        theta = "certified";
        thetaText = "theta above the Theorem 1 threshold";
        remainder = extractAfter(remainder, "Certified");
    elseif startsWith(remainder, "Matched")
        theta = "matched";
        thetaText = "theta matched to the reference observer";
        remainder = extractAfter(remainder, "Matched");
    else
        error("prepareObserverComparisonEstimators:unknownEstimator", ...
            "Unknown estimator %s.", label);
    end
    switch remainder
        case "Hold"
            realization = "zeroOrderHold";
            realizationText = "zero-order-held samples";
        case "Predictor"
            realization = "outputPredictor";
            realizationText = "output-predictor samples";
        otherwise
            error("prepareObserverComparisonEstimators:unknownEstimator", ...
                "Unknown estimator %s.", label);
    end
    design = sharmaMultistageObserver("design",cfg, Variant=variant, Theta=theta, ...
        ReferenceDesign=reference, SampledRealization=realization);
    estimator = struct("name", label, "runtime", @sharmaMultistageObserver, ...
        "design", design, "description", sprintf("Sharma 2026 %s, %s, %s", ...
            variantText, thetaText, realizationText));
end
