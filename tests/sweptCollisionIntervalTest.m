classdef sweptCollisionIntervalTest < matlab.unittest.TestCase
    % Continuous separation of the declared nominal pose interpolant.
    methods (TestClassSetup)
        function prepare(testCase)
            root=fileparts(fileparts(mfilename('fullpath')));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root,'src','controller')));
        end
    end
    methods (Test)
        function densitySwitchesBeforeIntegrationAndRetainsTheHoldClock(testCase)
            % The two active deficits cross midway. Each label alone has
            % area 1/4 while their pointwise maximum has area 1/2.
            rows=[1,-2,0,1;-1,2,0,1];
            cost=@(interval)predictiveSafetyGeometry.densityIntegral(rows,interval);
            testCase.verifyEqual(cost([0,1]),.5,AbsTol=1e-12);
            testCase.verifyEqual(cost([0,.37])+cost([.37,1]),cost([0,1]),AbsTol=1e-12);
            testCase.verifyEqual(predictiveSafetyGeometry.densityIntegral([0,4,-4,1]),2/3,AbsTol=1e-12);
            % Concave parabola crosses a constant cap twice.
            testCase.verifyEqual(predictiveSafetyGeometry.densityIntegral([0,4,-4,.75]),7/12,AbsTol=1e-12);
            testCase.verifyEqual(predictiveSafetyGeometry.densityIntegral([-.25,1,-1,2]),0,AbsTol=1e-12);
            testCase.verifyEqual(predictiveSafetyGeometry.densityIntegral(rows,[.5,.5]),0);
        end

        function bestDirectionIsChosenWithinEachPersistentLabel(testCase)
            % Hull deficit is one. Endpoint witnesses give 2*t and 2-2*t.
            first=[1,0,0,1,-1,2,1,-2];
            second=[.5,0,0,.5,0,0,0,0];
            cost=@(r,i)predictiveSafetyGeometry.densityIntegral(r,i);
            testCase.verifyEqual(cost(first,[0,1]),.5,AbsTol=1e-12);
            rows=[first;second];
            testCase.verifyEqual(cost(rows,[0,1]),5/8,AbsTol=1e-12);
            testCase.verifyEqual(cost(rows,[0,.37])+cost(rows,[.37,1]),5/8,AbsTol=1e-12);
            density=permute(rows,[3,2,1]);
            testCase.verifyEqual(predictiveSafetyGeometry.commonDensity(density),5/8,AbsTol=1e-12);
            testCase.verifyEqual(predictiveSafetyGeometry.commonDensity(density(:,1:4,:)),1);
            % The two witnesses have equal curvature even when the vehicle
            % accelerates. This adds t*(1-t) to the triangular deficit.
            first(2:4)=[1,-1,2];
            testCase.verifyEqual(cost(first,[0,1]),2/3,AbsTol=1e-12);
        end

        function oneLabelIntegratesAllHoldsWithTheSameWitnessSwitches(testCase)
            % Include simultaneous switches, a repeated root, a linear
            % crossing and a constant clipped interval in the same batch.
            rows=[1,0,0,1,-1,2,1,-2; ...
                  1,1,-1,2,-1,2,1,-2; ...
                  0,4,-4,.75,0,0,0,0; ...
                  -.25,1,-1,2,0,0,0,0; ...
                  1,-2,0,1,0,0,0,0; ...
                  2,0,0,.6,0,0,0,0];
            actual=predictiveSafetyGeometry.commonDensity(rows);
            testCase.verifyEqual(actual,[.5;2/3;7/12;0;.25;.6],AbsTol=1e-12);
            testCase.verifyEqual(predictiveSafetyGeometry.commonDensity(rows(1,:)),.5,AbsTol=1e-12);
        end

        function aPeakCanOccurAtAnInteriorVertexOrWitnessChange(testCase)
            % First hold peaks at t=.25. The second is min(2t,1-t),
            % which peaks at t=1/3 even though both endpoints vanish.
            vertex=[0,2,-4,1,0,0,0,0];
            crossing=[1,0,0,1,-1,2,0,-1];
            clipped=[0,4,-4,.5,0,0,0,0];
            peak=@predictiveSafetyGeometry.peakDeficit;
            testCase.verifyEqual(peak(vertex(:,1:4)),.25,AbsTol=1e-12);
            testCase.verifyEqual(peak(crossing),2/3,AbsTol=1e-12);
            testCase.verifyEqual(peak(clipped),.5,AbsTol=1e-12);
            testCase.verifyEqual(peak([vertex;crossing;clipped]),2/3,AbsTol=1e-12);
        end

        function onlySurvivingLabelsAndUnspentHoldsSetThePeak(testCase)
            density=cat(3,[1,0,0,1;.5,0,0,.5],[.7,0,0,.7;.9,0,0,.9]);
            peak=@predictiveSafetyGeometry.peakDeficit;
            testCase.verifyEqual(peak(density),1,AbsTol=1e-12);
            testCase.verifyEqual(peak(density(2:end,:,:)),.9,AbsTol=1e-12);
            testCase.verifyEqual(peak(density(2:end,:,1)),.5,AbsTol=1e-12);
            testCase.verifyEqual(peak(density(3:end,:,:)),0,AbsTol=1e-12);
        end

        function peakBoundUsesCurrentWitnessesAndTheCommonRemainingArea(testCase)
            density=permute([1,0,0,1,-1,2,1,-2;.9,0,0,.5,0,0,0,0],[3,2,1]);
            [root,limit]=predictiveSafetyGeometry.deficitRateLimit(density,5/8,1);
            testCase.verifyEqual(root,.5);
            testCase.verifyEqual(limit,1.4,AbsTol=1e-14);
            [~,limit]=predictiveSafetyGeometry.deficitRateLimit(density(:,1:4,:),1,.5);
            testCase.verifyEqual(limit,0);
            [root,limit]=predictiveSafetyGeometry.deficitRateLimit(zeros(1,4),0,1);
            testCase.verifyEqual([root,limit],[0,Inf]);
        end

        function batchedSweepsPreserveDistanceAndBothPoseDerivatives(testCase)
            shape=[2.4;.9;.2;-.1];
            x=[0,1,3,4;0,.3,.5,.6;.1,-.3,.2,.4];
            q=zeros(11,4);q(1:3,:)=[-2,4,9,11;-1,.3,2,1;-.2,.1,.4,-.3];
            q(8:11,:)=repmat(shape,1,4);
            order=[3,1,2,1];
            [gap,left,right]=predictiveSafetyGeometry.sweptRectangleBatch(x,q,shape,order);
            for j=1:numel(order)
                cols=order(j)+(0:1);
                [d,g0,g1]=predictiveSafetyGeometry.sweptRectangleDual(x(:,cols),q(:,cols),shape);
                testCase.verifyEqual([gap(j);left(:,j);right(:,j)],[d;g0;g1],AbsTol=1e-10);
            end
        end
        function batchPreservesPenetrationForNearlyCollinearCornerPairs(testCase)
            shape=[2.4;.95;.12;-.05];
            x=[-1.4281702617416026,-1.3014956103445521; ...
                3.4004194499854381,3.8459429154501916; ...
                4.2373984618463867,4.199578312007044];
            q=zeros(11,2);
            q(3,:)=[4.8607429742598889,4.9050926954128018];
            q(8:11,:)=repmat(shape,1,2);
            gap=predictiveSafetyGeometry.sweptRectangleBatch(x,q,shape,1);
            testCase.verifyEqual(gap,-.230639579872316,AbsTol=1e-12);
        end
        function sweptDualFindsOverlapAndGivesAnEndpointGradient(testCase)
            shape=[.2;.1;.025;-.01];target=repmat([0;0;.17;0;0;0;1.6;.15;.09;.02;-.01],1,2);
            x=[-1,1;.03,-.02;-.2,.4];d=predictiveSafetyGeometry.sweptRectangleDual(x,target,shape);
            testCase.verifyLessThan(d,0);
            for k=1:2
                testCase.verifyGreaterThan(predictiveSafetyGeometry.rectangle(x(:,k),shape,target(1:3,k),target(8:11,k)),0);
            end
            x(2,:)=x(2,:)+.8;
            [d,left,right]=predictiveSafetyGeometry.sweptRectangleDual(x,target,shape);
            step=1e-6;direction=[.3,-.2;-.2,.4;.4,.11];
            plus=predictiveSafetyGeometry.sweptRectangleDual(x+step*direction,target,shape);
            minus=predictiveSafetyGeometry.sweptRectangleDual(x-step*direction,target,shape);
            testCase.verifyGreaterThan(d,0);
            testCase.verifyEqual(sum([left,right].*direction,'all'),(plus-minus)/(2*step),AbsTol=1e-7);
        end
        function separatedEndpointsDoNotAuthorizeAnIntersampleCollision(testCase)
            shape=[.1;.1;0;0];target=[0;0;0;0;0;0;1.6;shape];
            result=predictiveSafetyGeometry.intervalClearance([-1;0;0],[1;0;0],shape,target,0,.05,.006);
            testCase.verifyFalse(result.certified);
            testCase.verifyEqual(result.minimumSampledClearance,0);
            testCase.verifyGreaterThan(numel(result.fractions),0);
        end
        function commonTranslationPreservesATightSafeGap(testCase)
            shape=[2.4;.95;0;0];target=[5;0;0;8;0;0;1.6;shape];
            result=predictiveSafetyGeometry.intervalClearance([0;0;0],[.4;0;0],shape,target,0,.05,.006);
            testCase.verifyTrue(result.certified);
            testCase.verifyGreaterThan(result.lowerBound,.19);
        end
        function aCloseSafePassIsResolvedByAdaptiveRefinement(testCase)
            shape=[.1;.1;0;0];target=[0;0;0;0;0;0;1.6;shape];
            result=predictiveSafetyGeometry.intervalClearance([-.5;.2062;0],[.5;.2062;0],shape,target,0,1,.006);
            testCase.verifyTrue(result.certified);
            testCase.verifyGreaterThan(result.lowerBound,0);
            testCase.verifyGreaterThanOrEqual(result.minimumSampledClearance,.006);
            testCase.verifyGreaterThan(numel(result.fractions),0);
        end
        function touchingIsRejectedEvenWithoutAnAddedBuffer(testCase)
            shape=[.1;.1;0;0];target=[0;0;0;0;0;0;1.6;shape];
            result=predictiveSafetyGeometry.intervalClearance([.2;0;0],[.4;0;0],shape,target,0,.05,0);
            testCase.verifyFalse(result.certified);
        end
        function rotatingAcceleratingTargetRespectsTheIntervalBound(testCase)
            shape=[.2;.1;.02;-.01];target=[2;2;pi;5;1;.1;1.6;shape];
            first=[0;0;0];last=[.3;.1;.15];duration=.05;
            result=predictiveSafetyGeometry.intervalClearance(first,last,shape,target,0,duration,.006);
            testCase.verifyTrue(result.certified);
            for fraction=linspace(0,1,101)
                pose=(1-fraction)*first+fraction*last;
                q=predictiveSafetyGeometry.predictTarget(target,fraction*duration);
                gap=predictiveSafetyGeometry.rectangle(pose,shape,q(1:3),q(8:11));
                testCase.verifyGreaterThanOrEqual(gap,result.lowerBound-1e-12);
            end
        end
    end
end
