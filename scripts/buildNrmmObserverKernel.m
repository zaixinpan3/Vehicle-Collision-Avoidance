function information = buildNrmmObserverKernel()
%buildNrmmObserverKernel Compile the NRMM observer integration kernel.
    root = fileparts(fileparts(mfilename("fullpath")));
    addpath(fullfile(root,"estimator"));
    output = fullfile(root,"solver","nrmm");
    if ~isfolder(output),mkdir(output);end
    addpath(output);
    addpath(fullfile(root,'scripts','native'));
    types = nrmmObserverIntervalTypes();
    settings = coder.config("mex");settings.GenerateReport = false;settings.EnableOpenMP = false;
    integrationWrapper = fullfile(output,"nrmmObserverIntegrationKernelV2.m");
    localWriteWrapper(integrationWrapper, ...
        "function [states,firstDerivatives] = nrmmObserverIntegrationKernelV2(state,measurement,design,step,count)\n" ...
        + "[states,firstDerivatives] = nrmmObserverVectorField('integrate',state,measurement,design,step,count);\nend\n");
    clear nrmmObserverIntegrationKernelV2Mex;
    codegen("-config",settings,integrationWrapper, ...
        "-args",types,"-o",fullfile(output,"nrmmObserverIntegrationKernelV2Mex"), ...
        "-d",fullfile(output,"generated"));
    rehash;
    information = struct("binary",fullfile(output,"nrmmObserverIntegrationKernelV2Mex."+mexext), ...
        "matlabVersion",string(version),"algorithmSource","estimator/nrmmObserverVectorField.m");

end

function localWriteWrapper(path, text)
    file = fopen(path,"w");
    assert(file>=0,"buildNrmmObserverKernel:writeFailed","Cannot create generated adapter %s.",path);
    cleanup = onCleanup(@() fclose(file));
    fprintf(file,"%s",compose(text));
    clear cleanup;
end
