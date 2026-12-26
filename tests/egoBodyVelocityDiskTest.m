classdef egoBodyVelocityDiskTest < matlab.unittest.TestCase
    % Check both containment and the diameter lower bound in SI units.
    methods (TestClassSetup)
        function addVerificationPath(testCase)
            root = fileparts(fileparts(mfilename('fullpath')));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root,'scripts')));
        end
    end

    methods (Test)
        function allSlicesCoveredAndOppositePointsReachable(testCase)
            stream = RandStream('mt19937ar','Seed',26);
            excess = -Inf;
            worstEnergyError = 0;
            worstRowDifference = -Inf;
            for j = 1:150
                r = 0.1+1.8*rand(stream);
                u = exp(2i*pi*rand(stream));
                qHat = r*u;
                b = randn(stream)+1i*randn(stream);
                w = 2*randn(stream)+2i*randn(stream);
                cHat = u*w+b*qHat;
                c = (1-r)^2+10^(4*rand(stream)-2);
                s = 0.2+rand(stream);
                shape = [s+c*abs(b)^2,b*c;conj(b)*c,c];
                [center,radius] = egoBodyVelocityDisk(cHat,qHat,shape);

                % Test every point of each sampled conditional disk.
                halfAngle = acos(max(-1,(1+r^2-c)/(2*r)));
                headings = u*exp(1i*linspace(-halfAngle,halfAngle,401));
                slice = conj(headings).*(cHat+b*(headings-qHat));
                width = sqrt(s*max(0,1-abs(headings-qHat).^2/c));
                excess = max(excess,max(abs(slice-center)+width)-radius);

                % Lift both endpoints of a diameter to the full ellipsoid.
                % The position error minimizes the energy for its (c,q) pair.
                x = real((center-b)/w);
                q = u*(x+[1i,-1i]*sqrt(max(0,1-x^2)));
                v = center+[-1i,1i]*w/abs(w)*radius;
                errors = [q.*v-cHat;q-qHat];
                row = [0.3i,0.7];
                lift = [row*errors;errors];
                fullShape = [1+row*shape*row',row*shape;shape*row',shape];
                energies = diag(lift'*(fullShape\lift));
                worstEnergyError = max(worstEnergyError,max(abs(energies-1)));

                % Minimize the old row radius over its symmetry axis.
                old = @(y) abs(abs(w)-r*y)+sqrt(s+c*y.^2);
                [~,best] = fminbnd(old,0,abs(w)/r);
                best = min([best,old(0),old(abs(w)/r)]);
                worstRowDifference = max(worstRowDifference,radius-best);
            end
            testCase.verifyLessThanOrEqual(excess,1e-10);
            testCase.verifyLessThan(worstEnergyError,1e-9);
            testCase.verifyLessThanOrEqual(worstRowDifference,1e-10);
        end

        function inconsistentDataAreRejected(testCase)
            testCase.verifyError(@() egoBodyVelocityDisk(1,0,zeros(2)), ...
                'egoBodyVelocityDisk:empty');
            testCase.verifyError(@() egoBodyVelocityDisk(1,0.5,0.1*eye(2)), ...
                'egoBodyVelocityDisk:empty');
            testCase.verifyError(@() egoBodyVelocityDisk(1,1,[1,2;2,1]), ...
                'egoBodyVelocityDisk:shape');
        end
    end
end
