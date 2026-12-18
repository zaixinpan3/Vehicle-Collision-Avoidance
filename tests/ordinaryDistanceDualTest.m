classdef ordinaryDistanceDualTest < matlab.unittest.TestCase
    % Ordinary finite-body distance and the fixed-multiplier trajectory rows.
    properties (TestParameter)
        targetPose = struct('separated',[10;3;-.2], ...
            'oblique',[3;8;1.3],'overlapping',[.5;.2;.4], ...
            'touching',[4.8;0;0],'coincident',[0;0;0]);
        shapeOffset = {[0;0],[.3;-.1]};
        poseCoordinate = {1,2,3};
    end
    methods (TestClassSetup)
        function prepare(testCase)
            root=fileparts(fileparts(mfilename('fullpath')));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root,'src','controller')));
        end
    end
    methods (Test)
        function aRecheckedNormalCancelsTranslationAlongItsTangent(testCase)
            x=[8;7;.27];shape=[2.4;.95;.2;-.1];
            q=[0;0;-.13;0;0;0;1.6;shape];wide=q;wide(8:9)=wide(8:9)+1;
            n=[3;4]/5;shift=[-4;3]/5;
            tube=struct('translation',{{shift}},'poseDisk',0);
            [gap,gradient]=predictiveSafetyGeometry.jointWitnessGap(x,wide,q,shape,n,tube,1);
            signs=[1,1,-1,-1;1,-1,1,-1];
            corners=@(p,s)p(1:2)+[cos(p(3)),-sin(p(3));sin(p(3)),cos(p(3))]*(s(3:4)+s(1:2).*signs);
            E=corners(x,shape);T=corners(q(1:3),q(8:11));
            for a=[-1,0,1]
                testCase.verifyEqual(gap,min(n.'*(E+a*shift))-max(n.'*T),AbsTol=1e-12);
            end
            tube.translation={n};
            changed=predictiveSafetyGeometry.jointWitnessGap(x,q,wide,shape,n,tube,1);
            testCase.verifyEqual(changed,gap-1,AbsTol=1e-12);
            dx=[0;0;1e-6];
            f=@(state)predictiveSafetyGeometry.jointWitnessGap(state,wide,q,shape,n,tube,1);
            testCase.verifyEqual(gradient(3),(f(x+dx)-f(x-dx))/(2e-6),AbsTol=1e-8);
        end

        function batchedTranslationProjectsTheSameJointGenerators(testCase)
            shape=[2.4;.95;.2;-.1];
            q=repmat([0;0;.3;0;0;0;1.6;shape],1,3);
            x=[8,6,4;7,-3,2;.27,-.2,1.1];
            n=[3,1,-2;4,-2,0];nodes=[3,1,3];
            pages=reshape(sin(1:18),2,3,3);
            tube=struct('translation',pages,'poseDisk',[.1,.2,.3]);
            [gap,gradient]=predictiveSafetyGeometry.jointWitnessGap(x,q,q,shape,n,tube,nodes);
            for k=1:numel(nodes)
                normal=n(:,k)/norm(n(:,k));
                [base,poseGradient]=predictiveSafetyGeometry.jointWitnessGap(x(:,k),q(:,k),q(:,k),shape,normal,[],1);
                width=sum(abs(normal.'*pages(:,:,nodes(k))));
                testCase.verifyEqual(gap(k),base-width-tube.poseDisk(nodes(k)),AbsTol=1e-12);
                testCase.verifyEqual(gradient(:,k),poseGradient,AbsTol=1e-12);
            end
        end

        function foldedCongruentRectanglesAgreeWithTheGeneralSignedDual(testCase)
            half=[2.4;.95];shape=[half;0;0];positions=[-7,-2.5,.25,0,3,5.8;3,2,-.3,0,-2,-4];
            for angle=[-pi/2,-.3,0,.41,pi/2,pi]
                q=repmat([0;0;.23;0;0;0;1.6;shape],1,size(positions,2));
                x=[positions;repmat(.23+angle,1,size(positions,2))];
                expected=predictiveSafetyGeometry.rectangleClearanceNumeric(x,q,shape);
                for k=1:size(x,2)
                    [d,n]=predictiveSafetyGeometry.congruentClearance(x(1:2,k),x(3,k),q(3,k),half);
                    testCase.verifyEqual(d,expected(k),AbsTol=1e-12);
                    testCase.verifyEqual(norm(n),1,AbsTol=1e-12);
                end
            end
        end

        function optimizedDualEqualsIndependentRectangleDistance(testCase,targetPose,shapeOffset)
            pose=[0;0;0];shape=[2.4;.95;shapeOffset];
            rows=predictiveSafetyGeometry.dualLinearization(pose,shape,targetPose,shape);
            expected=predictiveSafetyGeometry.rectangleNumeric(pose,shape,targetPose,shape);
            testCase.verifyEqual(rows.distance,expected,AbsTol=1e-5);
            testCase.verifyGreaterThanOrEqual(rows.lambda,-1e-9*ones(4,1));
            testCase.verifyLessThanOrEqual(norm(rows.normal),1+1e-8);
            testCase.verifyLessThanOrEqual(abs(rows.dualityGap),1e-6);
        end
        function distantRecoveryGeometryDoesNotDependOnConicPrecision(testCase)
            shape=[2.4;.95;0;0];pose=[100.2370617530728;-1.0322098338241903;-.05532038315761686];
            target=[67.769375;0;0];
            rows=predictiveSafetyGeometry.dualLinearization(pose,shape,target,shape);
            testCase.verifyEqual(rows.distance,27.633427417605073,AbsTol=1e-11);
            testCase.verifyLessThanOrEqual(abs(rows.dualityGap),1e-11);
            testCase.verifyGreaterThanOrEqual(rows.lambda,zeros(4,1));
        end
        function fixedMultiplierRowsRespectFullEgoSize(testCase)
            shape=[2;1;0;0];target=[10;0;0];lambda=[0;0;1;0];
            values=predictiveSafetyGeometry.fixedDualRows([0;0;0],shape,target,shape,lambda);
            % Front corners are at x=2; target rear face is at x=8.
            testCase.verifyEqual(values,[10;6;6;10],AbsTol=1e-12);
            testCase.verifyEqual(min(values),6,AbsTol=1e-12);
        end
        function fixedMultiplierYawTangentMatchesFiniteDifferences(testCase,poseCoordinate)
            pose=[1;.2;.3];shape=[2.4;.95;.2;-.1];target=[10;3;-.2];
            rows=predictiveSafetyGeometry.dualLinearization(pose,shape,target,shape);
            delta=zeros(3,1);delta(poseCoordinate)=1e-6;
            high=predictiveSafetyGeometry.fixedDualRows(pose+delta,shape,target,shape,rows.lambda);
            low=predictiveSafetyGeometry.fixedDualRows(pose-delta,shape,target,shape,rows.lambda);
            testCase.verifyEqual((high-low)/(2e-6),rows.jacobian(:,poseCoordinate),AbsTol=3e-9);
        end
        function zeroMultipliersRemainZeroAfterMovingTheEgo(testCase)
            shape=[2.4;.95;0;0];
            [value,jacobian]=predictiveSafetyGeometry.fixedDualRows([30;5;.7],shape, ...
                [0;0;0],shape,zeros(4,1));
            testCase.verifyEqual(value,zeros(4,1),AbsTol=0);
            testCase.verifyEqual(jacobian,zeros(4,3),AbsTol=0);
        end
        function overlappingRectanglesHaveAFeasibleDualEscapeDirection(testCase)
            shape=[2.4;.95;0;0];pose=[0;0;0];target=[.5;.2;.4];
            rows=predictiveSafetyGeometry.supportLinearization(pose,shape,target,shape);
            testCase.verifyEqual(norm(rows.normal),1,AbsTol=1e-12);
            testCase.verifyGreaterThanOrEqual(rows.lambda,zeros(4,1));
            testCase.verifyLessThan(min(rows.value),0);
            translation=-min(rows.value)+.2;
            moved=pose+[translation*rows.normal;0];
            value=predictiveSafetyGeometry.fixedDualRows(moved,shape,target,shape,rows.lambda);
            distance=predictiveSafetyGeometry.rectangleNumeric(moved,shape,target,shape);
            testCase.verifyEqual(min(value),.2,AbsTol=1e-12);
            testCase.verifyGreaterThanOrEqual(distance,min(value)-1e-12);
        end
        function symmetricOverlapDoesNotReverseEscapeDirectionAlongTheHorizon(testCase)
            shape=[2.4;.95;0;0];pose=[0;0;0];
            for longitudinal=[-1.2,-.8,0,.8,1.2]
                for roundoff=[-1e-14,0,1e-14]
                    target=[longitudinal;roundoff;pi];
                    rows=predictiveSafetyGeometry.supportLinearization(pose,shape,target,shape);
                    testCase.verifyGreaterThan(rows.normal(2),.99);
                    angle=.7;rotation=[cos(angle),-sin(angle);sin(angle),cos(angle)];
                    movedE=[rotation*pose(1:2);angle];movedT=[rotation*target(1:2);target(3)+angle];
                    moved=predictiveSafetyGeometry.supportLinearization(movedE,shape,movedT,shape);
                    testCase.verifyEqual(moved.normal,rotation*rows.normal,AbsTol=1e-12);
                end
            end
        end
        function optimizedMultipliersAreInvariantToWorldTranslation(testCase)
            pose=[1;.2;.3];target=[10;3;-.2];shape=[2.4;.95;.2;-.1];offset=[100;-70;0];
            first=predictiveSafetyGeometry.dualLinearization(pose,shape,target,shape);
            translated=predictiveSafetyGeometry.dualLinearization(pose+offset,shape,target+offset,shape);
            testCase.verifyEqual(translated.distance,first.distance,AbsTol=1e-5);
            testCase.verifyEqual(translated.normal,first.normal,AbsTol=2e-6);
        end
    end
end
