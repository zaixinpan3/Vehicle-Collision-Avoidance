classdef geometricObserverTest < matlab.unittest.TestCase
    methods (TestClassSetup)
        function useProject(test)
            root=fileparts(fileparts(mfilename('fullpath')));
            test.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root,'estimator')));
            test.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root,'controller')));
            test.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root,'config')));
        end
    end

    methods (Test)
        function straightCruiseNeedsAHeadingCueAndKeepsTheEgoStageIndependent(test)
            root = fileparts(fileparts(mfilename('fullpath')));
            test.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root,'scripts')));

            [~,trials] = benchmarkCovariantHighGain("straight");
            clean = trials(trials.seed==0,:);
            ego = {'egoVelocityRmse','egoYawRmse'};

            % At constant velocity the accelerometer cannot remove the
            % scenario's initial 0.03 rad heading offset.
            test.verifyEqual(clean.egoYawRmse(clean.method=="withoutLateralCue"), ...
                0.03,AbsTol=1e-12);
            test.verifyLessThan(clean.egoYawRmse(clean.method=="joint"),0.005);
            test.verifyEqual(trials{trials.method=="sameMoments",ego}, ...
                trials{trials.method=="current",ego});
            test.verifyLessThan(clean.center1sRmse(clean.method=="joint"),0.05);
        end

        function nativeFourMomentDecodePreservesTheEstimateAndUncertainty(test)
            root=fileparts(fileparts(mfilename('fullpath')));
            test.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root,'solver','nrmm')));
            test.assumeEqual(exist('nrmmFourMomentDecodeV2Mex','file'),3);
            [s,d,limits]=localArc(12,-.6,.008,.3);
            z=complex(s.z(1,:),s.z(2,:)).';s.P=.0001*(eye(4)+z*z');
            for rest=[true,false]
                [p,fit,c]=kklTargetObserver.decode(s,d,limits,rest);
                [expected,parameters,bounds]=kklTargetObserver.decodeMoments(s,d,limits,rest);
                test.verifyEqual(p,expected,AbsTol=1e-11);
                test.verifyEqual(fit,parameters,AbsTol=1e-11);
                test.verifyEqual(c,bounds,AbsTol=1e-10);
            end
        end
        function compiledForecastPreservesTheMomentEnvelope(test)
            root=fileparts(fileparts(mfilename('fullpath')));
            test.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root,'solver','nrmm')));
            test.assumeEqual(exist('nrmmForecastModelMex','file'),3);
            test.assumeEqual(exist('nrmmForecastRadiusMex','file'),3);
            [s,d,wide]=localArc(4,-2,.08,.6);
            time=[0,.05,.5,1,2,4];
            arc=4*min(time,2)-min(time,2).^2;
            truth=6-3i+exp(.6i)*expm1(1i*.08*arc)/(1i*.08);
            nominal=truth+.2i;
            for covariance=[0,.001]
                s.P=covariance*eye(4);
                for limits={repmat([4,-2,.08],2,1),wide}
                    expected=jordanMomentConsistency.predictionModel(s,d.bandwidth,limits{1},1,true);
                    actual=nrmmForecastModelMex(s.z,complex(s.P),s.fix,s.fixRadius,d.bandwidth,limits{1},1,true);
                    test.verifyEqual(actual.acceleration,max(abs(limits{1}(:,2))));
                    test.verifyEqual([actual.unresolved,actual.rest],[expected.unresolved,expected.rest]);
                    test.verifyEqual([actual.tailSpeed,actual.tailAcceleration], ...
                        [expected.tailSpeed,expected.tailAcceleration],AbsTol=1e-12);
                    test.verifyEqual(numel(actual.cells),numel(expected.cells));
                    radii=nrmmForecastRadiusMex(actual,time,nominal);
                    test.verifyEqual(radii,jordanMomentConsistency.forecastRadius(expected,time,nominal), ...
                        AbsTol=1e-10,RelTol=1e-10);
                    test.verifyGreaterThanOrEqual(radii,abs(truth-nominal)-1e-12);
                end
            end
        end

        function complexYawSupportPreservesPhaseAndOrdersBothShapes(test)
            [s,d]=localArc(11,1,.03,.6);
            s.P=eye(4);R=invariantEgoObserver.rotate(.4,eye(2));origin=[-3;4];
            moved=kklTargetObserver.transport(s,R,[1;2],origin,.04,.1);
            v=s.z-origin;v=complex(v(1,:),v(2,:)).';
            test.verifyEqual(moved.transportYaw,.01*(v*v'),AbsTol=1e-12);
            old=.02*real(v*v');
            test.verifyEqual(old-moved.transportYaw,.01*(conj(v)*v.'),AbsTol=1e-12);
            s=kklTargetObserver.advance(moved,moved.fix,.04,.05,d);
            test.verifyEqual(s.P,s.P',AbsTol=1e-13);
            test.verifyGreaterThan(norm(imag(s.P)),1e-4);
            data=jordanMomentConsistency.coefficients(s.z,s.P);
            z=complex(s.z(1,:),s.z(2,:)).';
            for b=[-.3,.02,.7]
                for o=[-.2,.11]
                    [~,row]=jordanMomentConsistency.affineRows(b,o,0,0);
                    polynomial=b.^(0:4)*data.quadratic*[o^2;o;1];
                    test.verifyEqual(polynomial,abs(row*z)^2-real(row*s.P*row'),AbsTol=2e-10);
                end
            end
        end

        function fullHistorySubspaceAddsAnIndependentConstraint(test)
            [s,d]=localArc(8,-1.4,.03,.45);l=d.bandwidth;
            b=-1.4/(8*l);o=.03*8/l;
            [a,da]=jordanMomentConsistency.historyColumn(b,o,[0;0]);
            truth=[6-3i;8*exp(.45i)/l];H=[ones(4,1),a];
            z=complex(s.z(1,:),s.z(2,:)).';P=diag([1,2,3,4])*.01;
            test.verifyLessThanOrEqual(abs(z-H*truth),abs(truth(2))*da+1e-12);
            [center,shape,used,ok]=jordanMomentConsistency.physicalSection(z,P,H,da,8/l);
            test.verifyTrue(used && ok);
            delta=truth-center;test.verifyLessThanOrEqual(real(delta'*(shape\delta)),1);
            [~,c]=jordanMomentConsistency.affineRows(b,o,0,0);
            direction=null([H';c]);falseMoments=z+direction(:,1);
            test.verifyLessThan(abs(c*falseMoments),1e-10);
            [~,~,used,ok]=jordanMomentConsistency.physicalSection(falseMoments,P,H,da,8/l);
            test.verifyTrue(used);test.verifyFalse(ok);
            [~,~,used,ok]=jordanMomentConsistency.physicalSection(z,zeros(4),H,da,8/l);
            test.verifyFalse(used);test.verifyTrue(ok);
        end

        function directQueryContainsCurvedBrakingAndAbsorbedTargets(test)
            [s,d]=localArc(4,-2,.08,.6);s.P=.001*eye(4);
            limits=repmat([4,-2,.08],2,1);
            model=jordanMomentConsistency.predictionModel(s,d.bandwidth,limits,1,false);
            test.assertNotEmpty(model.cells);test.verifyTrue(any([model.cells.resolved]));
            time=[0,1,2,3];travel=4*min(time,2)-min(time,2).^2;
            truth=6-3i+exp(.6i)*expm1(1i*.08*travel)/(1i*.08);
            nominal=truth+.2i;
            radius=jordanMomentConsistency.forecastRadius(model,time,nominal);
            test.verifyGreaterThanOrEqual(radius,abs(truth-nominal)-1e-12);
            test.verifyLessThan(max(radius),1);
            model.rest=true;
            radius=jordanMomentConsistency.forecastRadius(model,time,nominal);
            test.verifyGreaterThanOrEqual(radius,abs(nominal-model.fix));
            model.unresolved=true;
            radius=jordanMomentConsistency.forecastRadius(model,time,nominal);
            test.verifyGreaterThanOrEqual(radius,abs(truth-nominal));
        end

        function predictiveFootprintRetainsTheTruthAndTightensTheMarginalBox(test)
            [s,d]=localArc(12,-1,.02,.4);s.fixRadius=.08;
            v=[1;1i;-1;-1i];s.P=.0001*eye(4)+.0004*(v*v');
            for fraction=[1,.5,.25,.125,0]
                limits=[12,-1,.02]+fraction*[-.6,-.5,-.005;.6,.5,.005];
                lr=1.6;beta=asin(.02*lr);
                root=[s.fix;.4-beta;12;-1;beta;lr;2.4;.95;.1;0];
                padded=root;padded(8:9)=root(8:9)+s.fixRadius;
                bounds=[limits(:,2),asin(lr*limits(:,3))];
                % Cover the complete declared cell, including the true 0.24 rad/s.
                d.domain.sideslipMaximum=max(abs(bounds(:,2)));
                d.domain.yawRateMaximum=limits(2,1)*max(abs(limits(:,3)));
                motion=struct('speed',limits(:,1),'headingRadius',.2,'courseOffsets',beta+[-.2;.2]);
                time=[0,.5,1,2];
                prior=predictiveSafetyGeometry.targetMotionEnvelope(padded,bounds,time,[],d.domain,motion);
                motion.moments=jordanMomentConsistency.predictionModel(s,d.bandwidth,limits,d.domain.yawRateMaximum,false);
                motion.physicalHalfSize=root(8:9);
                bounded=predictiveSafetyGeometry.targetMotionEnvelope(padded,bounds,time,[],d.domain,motion);
                test.verifyLessThan(prod(bounded(8:9,2:end),1),prod(prior(8:9,2:end),1));
                joint=predictiveSafetyGeometry.restrictToMomentFootprint(bounded,padded,bounds,motion,time);
                test.verifyLessThanOrEqual(joint(8:9,:),bounded(8:9,:)+1e-12);
                if fraction<=.25
                    test.verifyLessThan(prod(joint(8:9,3)),prod(bounded(8:9,3)));
                end
                truth=predictiveSafetyGeometry.predictTarget(root,time);
                corners=root(10:11)+root(8:9).*[-1,1,1,-1;-1,-1,1,1];
                for j=1:numel(time)
                    world=truth(1:2,j)+invariantEgoObserver.rotate(truth(3,j),corners);
                    local=invariantEgoObserver.rotate(-bounded(3,j),world-bounded(1:2,j));
                    test.verifyLessThanOrEqual(max(abs(local-bounded(10:11,j)),[],2),bounded(8:9,j)+1e-10);
                    local=invariantEgoObserver.rotate(-joint(3,j),world-joint(1:2,j));
                    test.verifyLessThanOrEqual(max(abs(local-joint(10:11,j)),[],2),joint(8:9,j)+1e-10);
                end
            end
        end

        function fixedSpeedCancelsCorrelatedCornerTranslation(test)
            % At speed 4 and bandwidth 2, |W|=2. Here rho=2-W, so
            % the body point at longitudinal offset 2 is exactly fixed.
            factor=[-.5;.5];
            cell=struct('physical',[0;2],'gram',factor*factor','resolved',true, ...
                'pair',[0;0],'width',[0;0]);
            model=struct('origin',0,'speed',4,'bandwidth',2,'unresolved',false, ...
                'tailSpeed',0,'rest',false,'cells',cell);
            root=[0;0;0;4;0;0;1.6;.1;.1;2;0];
            motion=struct('physicalHalfSize',root(8:9),'moments',model,'speed',[4;4]);
            box=root;box(8:9)=5;
            tight=predictiveSafetyGeometry.restrictToMomentFootprint(box,root,zeros(2),motion,0);
            test.verifyLessThanOrEqual(tight(8:9)+abs(tight(10:11)-[2;0]),.151*ones(2,1));
            test.verifyGreaterThanOrEqual(tight(8:9)-abs(tight(10:11)-[2;0]),.1*ones(2,1));
        end

        function jointFootprintRecheckCoversConditionalCornersAcrossAStop(test)
            % The physical section is an outer image on this whole cell.
            % Exercise both sides of the turn-rate and acceleration intervals.
            lambda=2;w0=2+.1i;sigma=.36;s=-.65+.3i;position=5+2i;
            factor=[s,.12;sigma,0];pair=[-.22;.09];width=[.01;.015];
            cell=struct('physical',[position;w0],'gram',factor*factor','resolved',true, ...
                'pair',pair,'width',width);
            model=struct('origin',-2+.3i,'fix',2+2i,'fixRadius',.15,'speed',5, ...
                'bandwidth',lambda,'unresolved',false,'tailSpeed',0,'rest',false,'cells',cell);
            root=[0;0;0;4;-2;.05;1.6;2.4;.95;.3;-.1];
            motion=struct('physicalHalfSize',root(8:9),'moments',model);
            limits=[-3,-.15;0,.15];time=[0,.5,1,3,4];
            boxes=repmat(root,1,numel(time));boxes(3,:)=.38;boxes(8:9,:)=30;
            tight=predictiveSafetyGeometry.restrictToMomentFootprint(boxes,root,limits,motion,time);
            test.verifyLessThan(max(tight(8:9,:),[],'all'),12);
            vertices=root(10:11)+root(8:9).*[-1,1,1,-1;-1,-1,1,1];
            corners=complex(vertices(1,:),vertices(2,:)).';
            for u=[0,.8i,-.9i,.68+.68i,-.7-.7i,exp(.53i)]
                w=w0+sigma*u;
                for b=pair(1)+[-width(1),width(1)]
                    duration=min(lambda*time,-1/b);arc=duration.*(1+b*duration/2);
                    for o=pair(2)+[-width(2),width(2)]
                        yaw=angle(w)+o*arc-asin(root(7)*o/abs(w));
                        for phase=[0,pi/2,pi,3*pi/2]
                            rho=model.origin+position+s*u+.12*sqrt(max(0,1-abs(u)^2))*exp(1i*phase);
                            points=rho+w*expm1(1i*o*arc)/(1i*o)+corners.*exp(1i*yaw);
                            local=points.*exp(-1i*tight(3,:));
                            test.verifyLessThanOrEqual(max(abs(real(local)-tight(10,:)),[],1),tight(8,:)+1e-12);
                            test.verifyLessThanOrEqual(max(abs(imag(local)-tight(11,:)),[],1),tight(9,:)+1e-12);
                        end
                    end
                end
            end
            motion.moments.tailSpeed=.02;
            test.verifyEqual(predictiveSafetyGeometry.restrictToMomentFootprint(boxes,root,limits,motion,time),boxes);
            motion.moments.tailSpeed=0;motion.moments.rest=true;motion.moments.fix=-15-3i;
            combined=predictiveSafetyGeometry.restrictToMomentFootprint(boxes,root,limits,motion,time);
            extent=motion.moments.fixRadius+max(abs(corners));
            center=motion.moments.fix*exp(-.38i);
            test.verifyGreaterThanOrEqual(combined(8,:),abs(real(center)-combined(10,:))+extent-1e-11);
        end

        function fourChirpMomentsRecoverAnAcceleratingTurn(test)
            [s,d,limits,truth]=localArc(15,1.5,.008,.3);
            [point,fit,cert]=kklTargetObserver.decode(s,d,limits,false);
            test.verifyTrue(cert.usedMomentIdentity);
            test.verifyEqual(point,truth,AbsTol=1e-8);
            test.verifyEqual(fit,[15,1.5,.008],AbsTol=1e-8);
        end

        function fifthMomentResolvesTheConstantTurnRankResonance(test)
            lambda=1;speed=3;course=exp(.42i);orders=1:5;
            for omega=[-sqrt(2),-1,-sqrt(.5),-sqrt(.4),.4,sqrt(1/3),1,sqrt(2)]
                offsets=complex(zeros(1,5));
                for j=orders
                    kernel=@(x) exp(-x).*x.^(j-1)/factorial(j-1);
                    offsets(j)=-course*integral(@(x) kernel(x).* ...
                        localChord(x,speed,0,omega/speed),0,80,AbsTol=1e-13,RelTol=1e-13);
                end
                p=lambda/(lambda+1i*omega);
                test.verifyEqual(offsets,speed*course*(p.^orders-1)/(1i*omega),AbsTol=2e-12);
                rows=(1:4).'/lambda;
                angular=[-1i*offsets(1:4).',1i*rows.*offsets(2:5).'];
                reduced=diff(angular,2,1);
                test.verifyEqual(imag(reduced(:,2)./reduced(:,1)), ...
                    ((1:2).'*omega^2-2*lambda^2)/(omega*(lambda^2+omega^2)),AbsTol=2e-11);
                inc=diff([0,offsets]);indices=2:3;
                left=inc(indices)./inc(indices+1)-1;
                right=inc(indices+2)./inc(indices+1)-1;
                slopes=real(-1-(indices+1).*left-left.*(indices+1).*conj(2+right));
                test.verifyEqual(slopes,(indices*omega^2-1)/(1+omega^2),AbsTol=2e-11);
                test.verifyGreaterThanOrEqual(max(abs(slopes)),1/7-2e-11);
                realRows=[-ones(4,1),-1i*ones(4,1),rows,1i*rows,angular];
                four=realRows(1:3,:);
                test.verifyEqual(rank([real(four);imag(four)],1e-10),6-(abs(omega)==sqrt(2)));
                test.verifyEqual(rank([real(realRows);imag(realRows)],1e-10),6);
            end
        end

        function fourMomentsAloneRecoverMotionOnThePhysicalChart(test)
            lambda=6;bound=1/30;
            for b=bound*[-1,-.4,0,.4,1]
                for o=bound*[-1,-.5,0,.5,1]
                    speed=15;acceleration=lambda*b*speed;curvature=lambda*o/speed;
                    s=localArc(speed,acceleration,curvature,.8);
                    shift=13-7i;moments=complex(s.z(1,:),s.z(2,:))+shift;
                    inc=diff(moments);
                    left=inc(1)/inc(2)-1;right=inc(3)/inc(2)-1;
                    n=[-1-3*left,left];k=[6+6*right,-6-3*right,1];
                    cubic=real(conv(n,conj(k)));
                    candidates=roots(cubic);
                    candidates=real(candidates(abs(imag(candidates))<1e-9 & ...
                        abs(real(candidates))<=bound+1e-10));
                    test.assertNumElements(candidates,1);
                    x=candidates(1);rate=imag(polyval(n,x)/polyval(k,x));
                    centered=moments-moments(1);
                    H=(inc(1)-1i*rate*(2*x*centered(3)-centered(2)))/(2*x-1);
                    D1=(x-1)*H+1i*rate*x*centered(2);
                    W=H-1i*rate*D1;
                    test.verifyEqual([x,rate,moments(1)-D1,lambda*W], ...
                        [b,o,6-3i+shift,speed*exp(.8i)],AbsTol=1e-9);
                    % The secant from the physical root is quadratic.
                    % Evaluate its maximum over the entire admissible interval.
                    [secant,remainder]=deconv(cubic,[1,-b]);
                    test.verifyLessThan(norm(remainder),1e-10);
                    vertex=-secant(2)/(2*secant(1));
                    points=[-bound,bound,max(-bound,min(bound,vertex))];
                    test.verifyLessThan(max(polyval(secant,points)),-1/3);
                end
            end
        end

        function twoRowDecoderCoversBothIndividualRowSingularities(test)
            v=1.4;heading=.37;o=-.021;lambda=6;
            for b=[-1.7,0,1/3,5/13,.5]
                s=localArc(v,b*lambda*v,o*lambda/v,heading);
                z=complex(s.z(1,:),s.z(2,:)).';
                [L,c]=jordanMomentConsistency.affineRows(b,o,0,0);
                test.verifyEqual(L*ones(4,1),[1;0],AbsTol=1e-12);
                test.verifyEqual(c*z,0,AbsTol=4e-11);
                test.verifyEqual(L*z,[6-3i;v*exp(1i*heading)/lambda],AbsTol=5e-10);
            end
            [s,d,limits,truth]=localArc(15,-.6,.008,heading);
            s.fix=s.fix+[1;-2];s.fixRadius=3;
            limits(:,:)=repmat([15,-.6,.008],2,1);
            [point,~,cert]=kklTargetObserver.decode(s,d,limits,false);
            test.verifyEqual(point,truth,AbsTol=1e-8);
            test.verifyLessThan(cert.radii(1),3);
        end

        function conditionedJointImageMatchesWhitenedNullSpace(test)
            G=[.2,.8,.3;.1,-.3,.6;.7,.5,-.1;-.4,.2,.9];P=G*G.';
            z=[.2-.1i;.01+.13i;.12+.04i;-.08i];
            [L,c]=jordanMomentConsistency.affineRows(.22,-.8,0,0);
            [center,shape,~,valid]=jordanMomentConsistency.sectionImage(z,P,L,c,0,0);
            row=c*G;u=-pinv(row)*(c*z);basis=null(row);
            map=sqrt(1-norm(u)^2)*L*G*basis;
            test.verifyTrue(valid);
            test.verifyEqual(center,L*(z+G*u),AbsTol=1e-12);
            test.verifyEqual(shape,map*map',AbsTol=1e-12);
            % Attain the boundary in a direction mixing position and speed.
            select=[1+.3i,-.4i];v=(select*map)'/norm(select*map);
            test.verifyEqual(abs(select*map*v)^2,real(select*shape*select'),AbsTol=1e-12);
            [point,small,~,ok]=jordanMomentConsistency.sectionImage([1;0;0;0],eye(4),L,[1,0,0,0],0,0);
            test.verifyTrue(ok);test.verifyEqual(small,zeros(2));test.verifyEqual(point,zeros(2,1));
            for offset=[0,1]
                z0=[0;offset;0;0];P0=diag([1,0,0,0]);
                [point,full,~,ok]=jordanMomentConsistency.sectionImage(z0,P0,L,[0,1,0,0],0,0);
                test.verifyEqual(ok,offset==0);
                if ok
                    test.verifyEqual(point,L*z0);test.verifyEqual(full,L*P0*L');
                end
            end
        end

        function parameterCellDisksCoverOffCenterMotion(test)
            P=diag([.002,.001,.003,.002])+1.2*ones(4);
            lambda=6;v=2.3;pair=[.41;-.17];width=[.11;.04];
            for b=pair(1)+[-1,.18,1]*width(1)
                for o=pair(2)+[-1,.2,1]*width(2)
                    s=localArc(v,lambda*b*v,o*lambda/v,.63);
                    z=complex(s.z(1,:),s.z(2,:)).'+20-11i;
                    z=z+sqrtm(P)*[.5i;-.3;.6;.19i];
                    [center,radius]=jordanMomentConsistency.cellDisks(z,P,pair,width);
                    test.verifyLessThanOrEqual(abs([26-14i;v*exp(.63i)/lambda]-center),radius);
                end
            end
        end

        function projectedMomentDiskContainsThePhysicalPair(test)
            lambda=6;course=.7;
            for v=[.08,12]
                for a=[-1.6,0,1.6]
                    for k=[-.008,.008]
                        [s,d,limits]=localArc(v,a,k,course);
                        b=a/(lambda*v);o=k*v/lambda;
                        noise=[.002,.005,-.002,.003;.001,-.004,-.002,.001];
                        P=2*(noise.'*noise);
                        [bp,op]=jordanMomentConsistency.prior(lambda,limits,d.domain.yawRateMaximum);
                        data=jordanMomentConsistency.coefficients(s.z+noise,P);
                        abc=([1,b,b^2,b^3,b^4]*data.quadratic);
                        test.verifyLessThanOrEqual(polyval(abc,o),1e-13);
                        [br,orr]=jordanMomentConsistency.project(data,bp,op);
                        test.verifyLessThanOrEqual([br(1),orr(1)],[b,o]);
                        test.verifyGreaterThanOrEqual([br(2),orr(2)],[b,o]);
                        [~,~,cert]=kklTargetObserver.decode(s,d,limits,false);
                        test.verifyLessThanOrEqual(cert.movingBounds(1,:),[v,a,k]+1e-10);
                        test.verifyGreaterThanOrEqual(cert.movingBounds(2,:),[v,a,k]-1e-10);
                    end
                end
            end
        end

        function complexMomentProjectionAttainsItsRadiusAtSingularShape(test)
            q=[.3,-1.2,.8,0];p=[0,.45,-.6,.7];o=-.27;
            H=[.1,-.3;.4,.8;.7,-.1;.15,-.5];P=H*H.';
            L=kron(q,eye(2))-o*kron(p,[0,-1;1,0]);
            radius=sqrt(q*P*q.'+o^2*p*P*p.');
            map=L*kron(H,eye(2));
            test.verifyEqual(map*map.',radius^2*eye(2),AbsTol=1e-14);
            direction=[cos(.8);sin(.8)];
            witness=map.'*direction/radius;
            test.verifyEqual(norm(witness),1,AbsTol=1e-14);
            test.verifyEqual(map*witness,radius*direction,AbsTol=1e-14);
        end

        function quadraticSectionsKeepBothTailsTangenciesAndZeroIncrements(test)
            hull=@jordanMomentConsistency.quadraticHull;
            test.verifyEqual(hull(-1,0,1,-2,3),[-2;3]);
            test.verifyEqual(hull(-1,0,1,0,2),[1;2],AbsTol=1e-12);
            test.verifyEqual(hull(1,-2,1,-2,3),[1;1],AbsTol=1e-12);
            test.verifyEqual(hull(0,2,-1,-2,3),[-2;.5],AbsTol=1e-12);
            test.verifyEqual(hull(0,0,1,-2,3),[Inf;-Inf]);
            z=[2,4,4,-1;-5,3,3,2];b=.2;o=-.28;
            data=jordanMomentConsistency.coefficients(z,zeros(4));
            moments=complex(z(1,:),z(2,:)).';
            N=[3*b-1,2-5*b,2*b-1,0]*moments;
            K=[0,3*b-1,1-6*b^2,-3*b*(1-2*b)]*moments;
            test.verifyEqual(polyval([1,b,b^2,b^3,b^4]*data.quadratic,o),abs(N-1i*o*K)^2,AbsTol=1e-12);
            data=jordanMomentConsistency.coefficients(repmat(z(:,1),1,4),zeros(4));
            [br,orr]=jordanMomentConsistency.project(data,[-Inf;Inf],[-1;1]);
            test.verifyEqual(br,[-Inf;Inf]);test.verifyEqual(orr,[-1;1]);
        end

        function fixedSpeedAndAccelerationIdentifyTurnRateInThePresenceOfCommonShift(test)
            [s,d,limits]=localArc(12,0,.008,-.4);
            s.P=9*ones(4);s.z=s.z+[25;-43];s.fix=s.fix+[25;-43];
            data=jordanMomentConsistency.coefficients(s.z,s.P);
            [br,orr]=jordanMomentConsistency.project(data,[0;0],[-1;1]);
            o=.008*12/d.bandwidth;
            test.verifyEqual(br,[0;0]);
            test.verifyLessThanOrEqual(orr(1),o);
            test.verifyGreaterThanOrEqual(orr(2),o);
            test.verifyLessThan(diff(orr),1e-4);
            limits(:,1)=12;limits(:,2)=0;
            [~,~,cert]=kklTargetObserver.decode(s,d,limits,false);
            test.verifyLessThan(diff(cert.movingBounds(:,3)),diff(limits(:,3)));
        end

        function aConstantStraightAccelerationGivesTheExactNominalSpeed(test)
            cfg=nrmmTrackingConfig();alpha=cfg.geometric.filterPole;t=1.2;
            v=[9;.3];acc=-.8*v/norm(v);yaw=.7;
            s=invariantEgoObserver.initialize([0;0],yaw,v,0,0,0,cfg);
            s.mass=-expm1(-alpha*t);c=s.mass/alpha;
            firstMoment=(c-t*exp(-alpha*t))/alpha;
            s.b=c*v-firstMoment*acc;s.speedDefect=firstMoment*norm(acc);
            fix=invariantEgoObserver.rotate(yaw,s.b);
            [interval,nominal]=invariantEgoObserver.speedInterval(s,fix,0,cfg,acc);
            test.verifyEqual(nominal,norm(v),AbsTol=1e-12);
            test.verifyLessThanOrEqual(interval(1),nominal);
            test.verifyGreaterThanOrEqual(interval(2),nominal);
        end

        function displacementSpeedIntervalCoversMeasuredInitializationAndAcceleration(test)
            cfg=nrmmTrackingConfig();alpha=cfg.geometric.filterPole;ep=.15;v0=12;
            cfg.measurement.gps.positionNoiseMaximum=ep;
            cfg.measurement.imu.noiseMaximum=0;
            h=.05;hold=struct('acceleration',1.2,'bodyAccelerationRate',0);
            for e0=[0,ep]
                s=invariantEgoObserver.initialize([e0;0],0,[v0;0],e0,0,0,cfg);
                s.previousFix=[ep;0];s.previousFixRadius=ep;
                test.verifyEqual(invariantEgoObserver.speedInterval(s,s.previousFix,ep,cfg),[0;cfg.ego.domain.speedMaximum]);
                for j=1:50
                    t=j*h;v=v0+hold.acceleration*t;
                    fix=[v0*t+hold.acceleration*t^2/2+(-1)^j*ep;0];
                    s=invariantEgoObserver.advance(s,fix,[hold.acceleration;0],h,0,0,hold,cfg);
                    interval=invariantEgoObserver.speedInterval(s,fix,ep,cfg);
                    expected=hold.acceleration*((1-exp(-alpha*t))/alpha^2-t*exp(-alpha*t)/alpha);
                    test.verifyEqual(s.speedDefect,expected,AbsTol=1e-12);
                    test.verifyLessThanOrEqual(interval(1),v);
                    test.verifyGreaterThanOrEqual(interval(2),v);
                end
            end
        end

        function ratioDecodesBothTurningDirectionsAndStraightCruise(test)
            for curvature=[-.008,0,.008]
                [s,d,limits,truth]=localArc(15,0,curvature,-.4);
                limits(:,2)=0;
                [point,fit,cert]=kklTargetObserver.decode(s,d,limits,false);
                test.verifyEqual(point,truth,AbsTol=1e-9);
                test.verifyEqual(fit,[15,0,curvature],AbsTol=1e-9);
                test.verifyLessThan(cert.radii(2),1e-8);
            end
        end

        function declaredConstantSpeedRunsWithTwoComplexStates(test)
            [s,~,limits,truth]=localArc(15,0,-.008,-.4);
            cfg=nrmmTrackingConfig();cfg.target.domain.scalarAccelerationMaximum=0;
            cfg.geometric.targetOrder=2;d=geometricObserverDesign(cfg).target;
            state=kklTargetObserver.initialize(s.fix,0,d);
            state.z=s.z(:,1:2);state.P(:)=0;limits(:,2)=0;
            [point,~,cert]=kklTargetObserver.decode(state,d,limits,false);
            test.verifyEqual(point,truth,AbsTol=1e-9);
            test.verifyLessThan(cert.radii(2),1e-9);
        end

        function straightMotionCanLoseRankWhileThePointRemainsFinite(test)
            [s,d,limits,truth]=localArc(12,0,0,0);
            s.z(1,:)=s.fix(1)-12*(1:d.order)/d.bandwidth;
            [point,~,cert]=kklTargetObserver.decode(s,d,limits,false);
            test.verifyTrue(cert.usedMomentIdentity);
            test.verifyEqual(point,truth,AbsTol=1e-10);
            test.verifyTrue(all(isfinite(cert.radii)));
        end

        function noisyMomentsCoverPhysicalMotionAndAnAmbiguousStop(test)
            [s,d,limits,truth]=localArc(12,-1,.007,.8);
            e=[.013,-.009,.011,-.004;-.007,.005,.002,.003];
            s.z=s.z+e;s.P=2*(e.'*e)+eye(4)*1e-9;
            s.fix=s.fix+[.01;-.02];s.fixRadius=.023;
            [point,~,cert]=kklTargetObserver.decode(s,d,limits,true);
            test.verifyLessThanOrEqual(vecnorm(reshape(point-truth,2,3)).',cert.radii+1e-12);
            test.verifyGreaterThanOrEqual(cert.radii(2),norm(point(3:4)));
            test.verifyGreaterThanOrEqual(cert.radii(3),norm(point(5:6)));
        end

        function radarChordHasUnitSteadyStateGainInEachChannel(test)
            [s,d]=localArc(12,0,0,0);
            h=d.samplePeriod;radius=.04;
            d.domain.accelerationNormBound=0;
            s.fixRadius=radius;s.channelRadius(:)=radius;
            steady=kklTargetObserver.advance(s,s.fix,radius,h,d);
            test.verifyEqual(steady.channelRadius,radius*ones(d.order,1),AbsTol=1e-14);
            s.channelRadius(:)=0;
            step=kklTargetObserver.advance(s,s.fix,radius,h,d);
            test.verifyEqual(step.channelRadius,radius*gammainc(h*d.bandwidth,(1:d.order).'),AbsTol=1e-14);
        end

        function rotatingGaugeAndCommonRadarRemainInTheJointEllipsoid(test)
            [s,d,~,~]=localArc(12,0,0,0);h=.02;
            s.P=eye(d.order)*1e-6;
            exact=s.z;p=s.fix;v=[12;0];R=invariantEgoObserver.rotate(-.012,eye(2));
            for i=1:100
                sensor=.04*[cos(2*i);sin(2*i)];
                shift=[-.18;.02];rot=invariantEgoObserver.rotate(.001,eye(2))*R;
                base=rot*exact+shift+[.0001;0];p=rot*p+shift+[.0001;0];v=rot*v;
                s=kklTargetObserver.transport(s,R,shift,zeros(2,1),.0001,2*sin(.001/2));
                mass=1-d.F*ones(d.order,1);
                exact=base*d.F.'+p*(mass-d.right).'+(p+h*v)*d.right.';
                p=p+h*v;s=kklTargetObserver.advance(s,p+sensor,.04,h,d);
                error=s.z-exact;
                error=complex(error(1,:),error(2,:)).';
                test.verifyLessThanOrEqual(abs(error),s.channelRadius+1e-12);
                test.verifyLessThanOrEqual(real(error'*(s.P\error)),1+1e-9);
            end
        end

        function acceleratingChirpUsesASignedVirtualHistory(test)
            [s,d,~,~]=localArc(.25,1.5,.008,0);l=d.bandwidth;j=(1:3).';
            D=complex(s.z(1,:)-s.fix(1),s.z(2,:)-s.fix(2)).';
            lhs=l*[D(1);diff(D(1:3))];
            rhs=-1i*(.008*.25)*D(1:3)+1i*(.008*1.5)*j/l.*D(2:4)-.25+j/l*1.5;
            test.verifyEqual(lhs,rhs,AbsTol=1e-11);
            clipped=@(t) localChord(min(t,.25/1.5),.25,1.5,.008);
            clippedMoment=-integral(@(t) l*exp(-l*t).*clipped(t),0,60/l);
            test.verifyGreaterThan(abs(clippedMoment-D(1)),.005);
        end

        function brakingHistoryContinuesAcrossAnAbsorbingStop(test)
            cfg=nrmmTrackingConfig();d=geometricObserverDesign(cfg).target;
            rho=[8;-1];accel=-2;h=.4;l=d.bandwidth;j=1:d.order;
            state=kklTargetObserver.initialize(rho,0,d);
            state.z(1,:)=rho(1)+accel*j.*(j+1)/(2*l^2);
            next=kklTargetObserver.advance(state,rho,0,h,d);
            expected=zeros(1,d.order);
            for k=1:d.order
                kernel=@(t) l*exp(-l*t).*(l*t).^(k-1)/factorial(k-1);
                expected(k)=integral(@(t) kernel(t).*accel.*(t-h).^2/2,h,60/l);
            end
            test.verifyEqual(next.z(1,:),rho(1)+expected,AbsTol=1e-10);
        end

        function sampledEgoCommutesWithAChangeOfWorldFrame(test)
            c=nrmmTrackingConfig();R=invariantEgoObserver.rotate(.9,eye(2));shift=[450;-31];
            p=[2;-4];v=[12;.3];yaw=.21;a=[-.8;.35];h=.05;
            one=invariantEgoObserver.initialize(p,yaw,v,0,0,0,c);
            two=invariantEgoObserver.initialize(R*p+shift,yaw+.9,v,0,0,0,c);
            hold=struct('acceleration',3,'bodyAccelerationRate',2);
            fix=p+h*one.w+invariantEgoObserver.rotate(yaw,a)*h^2/2;
            one=invariantEgoObserver.advance(one,fix,a,h,.01,.002,hold,c);
            two=invariantEgoObserver.advance(two,R*fix+shift,a,h,.01,.002,hold,c);
            test.verifyEqual(two.w,R*one.w,AbsTol=1e-10);
            test.verifyEqual(two.p,R*one.p+shift,AbsTol=1e-10);
            test.verifyEqual(two.yaw,one.yaw+.9,AbsTol=1e-10);
            test.verifyEqual(two.angleRadius,one.angleRadius,AbsTol=1e-10);
        end

        function matchedAccelerationRecoversAnInitialHeadingOffset(test)
            [error,radius]=localHeadingTrace([1;0]);
            test.verifyLessThan(abs(error(end)),.003);
            test.verifyLessThanOrEqual(abs(error),radius+1e-10);
        end

        function unexcitedMotionPreservesTheHeadingPrior(test)
            [error,radius]=localHeadingTrace([0;0]);
            test.verifyEqual(error,.6*ones(size(error)),AbsTol=1e-12);
            test.verifyEqual(radius,.6*ones(size(radius)),AbsTol=1e-12);
        end

        function cruisingDisplacementCorrectsYawWithoutAcceleration(test)
            c=nrmmTrackingConfig();s=invariantEgoObserver.initialize([0;0],0,[12;0],0,.6,0,c);
            hold=struct('acceleration',0,'bodyAccelerationRate',0);h=.02;
            for j=1:400
                p=invariantEgoObserver.rotate(.6,[12*h*j;0]);
                s=invariantEgoObserver.advance(s,p,[0;0],h,0,0,hold,c,[12;0],0);
            end
            test.verifyLessThan(abs(s.yaw-.6),.003);
            test.verifyEqual(s.v,[12;0],AbsTol=1e-12);
        end
    end
end

function [error,radius]=localHeadingTrace(acceleration)
    cfg=nrmmTrackingConfig();cfg.ego.domain.yawRateMaximum=0;
    cfg.measurement.gps.positionNoiseMaximum=0;
    cfg.measurement.imu.noiseMaximum=0;
    yaw=.6;h=.02;times=h*(1:400);
    ego=invariantEgoObserver.initialize([0;0],0,[0;0],0,yaw,0,cfg);
    hold=struct('acceleration',norm(acceleration),'bodyAccelerationRate',0);
    world=invariantEgoObserver.rotate(yaw,acceleration);
    error=zeros(size(times));radius=error;
    for j=1:numel(times)
        ego=invariantEgoObserver.advance(ego,world*times(j)^2/2,acceleration,h,0,0,hold,cfg);
        error(j)=yaw-ego.yaw;radius(j)=ego.angleRadius;
    end
end


function [s,d,limits,truth]=localArc(v,a,k,heading)
    cfg=nrmmTrackingConfig();design=geometricObserverDesign(cfg);d=design.target;
    rho=[6;-3];s=kklTargetObserver.initialize(rho,0,d);s.P(:)=0;
    course=exp(1i*heading);
    for j=1:d.order
        fun=@(t) localChord(t,v,a,k).*d.bandwidth.*exp(-d.bandwidth*t) ...
            .*(d.bandwidth*t).^(j-1)/factorial(j-1);
        moment=-course*integral(fun,0,60/d.bandwidth,AbsTol=5e-14,RelTol=5e-14);
        s.z(:,j)=rho+[real(moment);imag(moment)];
    end
    w=v*course;f=(a+1i*k*v^2)*course;
    truth=[rho;real(w);imag(w);real(f);imag(f)];
    maxK=sin(d.domain.sideslipMaximum)/d.domain.rearAxleDistance;
    limits=[0,-2,-maxK;20,2,maxK];
end

function z=localChord(t,v,a,k)
    arc=v*t-a*t.^2/2;
    if k==0,z=arc;else,z=-expm1(-1i*k*arc)/(1i*k);end
end
