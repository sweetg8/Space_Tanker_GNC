function main(overrides)
%MAIN One-command simulation, tests, Monte Carlo, plots, video and cross-check.
% main(); main(struct('makeVideo',false,'monteCarloRuns',5));
root=fileparts(mfilename('fullpath')); addpath(root,fullfile(root,'tests'));
c=config();
if nargin>0
 keys=fieldnames(overrides);
 for j=1:numel(keys)
  assert(isfield(c,keys{j}),'Unknown config field: %s',keys{j}); c.(keys{j})=overrides.(keys{j});
 end
end
c.n=sqrt(c.mu/c.orbitRadius^3);
assert(c.dt>0 && c.duration>=c.dt && c.approachTime>0);
assert(c.cameraPeriod>=c.dt && c.lidarPeriod>=c.dt);
periods=[c.cameraPeriod c.lidarPeriod c.gnssPeriod c.starPeriod];
assert(all(periods>=c.dt) && all(abs(periods/c.dt-round(periods/c.dt))<1e-10),'Sensor periods must be integer multiples of dt');
assert(all([c.gnssPositionSigma c.gnssVelocitySigma c.starSigma c.gyroSigma c.accelerometerSigma]>0));
assert(numel(c.starOutage)==2 && c.starOutage(2)>=c.starOutage(1));
assert(c.monteCarloRuns>=1 && mod(c.monteCarloRuns,1)==0);
assert(c.attitudeSubsteps>=1 && mod(c.attitudeSubsteps,1)==0);
if ~isfolder(c.outputDir), mkdir(c.outputDir); end
writejson(fullfile(c.outputDir,'config.json'),c);
% Regression uses default mission settings, independently of user overrides.
tests=run_tests(); writejson(fullfile(c.outputDir,'matlab_tests.json'),tests);
for scenario={'nominal','failure'}
 fprintf('Simulating %s ...\n',scenario{1});
 s=gnc.simulate(c,scenario{1},c.seed); gnc.export_run(s,c);
 fprintf('RMSE %.4f m; minimum range %.3f m; success %d\n',s.positionRMSE,s.minRange,s.success);
end
gnc.monte_carlo(c);
if c.runPython
 command=sprintf('"%s" "%s" --results "%s"',c.pythonExecutable,fullfile(root,'python','cross_validate.py'),c.outputDir);
 [status,output]=system(command); fprintf('%s\n',output);
 if status~=0, error('GNC:PythonValidation','Python cross-validation failed. Set config.pythonExecutable and install python/requirements.txt. MATLAB outputs are retained.'); end
end
fprintf('Complete. Results: %s\n',c.outputDir);
end
function writejson(path,value)
fid=fopen(path,'w'); assert(fid~=-1,'Cannot write %s',path); cleaner=onCleanup(@()fclose(fid));
fprintf(fid,'%s',jsonencode(value,'PrettyPrint',true));
end
