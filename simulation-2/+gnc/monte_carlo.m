function T = monte_carlo(c,scenarioIds)
if nargin<2, scenarioIds=1:numel(c.scenarios); end
rows=zeros(numel(scenarioIds)*c.monteCarloRuns,20); idx=0;
for scenarioId=scenarioIds
 name=c.scenarios{scenarioId};
 for j=1:c.monteCarloRuns
  s=gnc.simulate(c,name,c.mcSeed+j); idx=idx+1; cap=nan(1,5);
  if isfinite(s.captureTime), k=find(s.t>=s.captureTime,1); cap=s.captureTruth(k,2:6); end
  if mod(j,5)==0, fprintf('  %s %d/%d complete\n',name,j,c.monteCarloRuns); end
  rows(idx,:)=[scenarioId-1 j s.seed s.positionRMSE s.finalCaptureError s.finalRetreatError s.minRange s.abortTime s.deltaV s.success s.attitudeRMSE*180/pi s.captureTime s.budgetRemaining s.captureVerified cap s.finalSpeed];
 end
 fprintf('Monte Carlo %s: %d/%d successful\n',name,sum(rows(idx-c.monteCarloRuns+1:idx,10)),c.monteCarloRuns);
end
names={'scenario_id','run','seed','position_RMSE_m','capture_endpoint_error_m','retreat_error_m','minimum_range_m','abort_time_s','deltaV_mps','success','attitude_RMSE_deg','capture_time_s','budget_remaining_mps','capture_truth_verified','capture_lateral_m','capture_attitude_rad','capture_axial_speed_mps','capture_lateral_speed_mps','capture_relative_rate_radps','final_speed_mps'};
T=array2table(rows,'VariableNames',names);
if ~isequal(scenarioIds,1:numel(c.scenarios))
 assert(isscalar(scenarioIds),'Partial output requires one scenario');
 writetable(T,fullfile(c.outputDir,sprintf('monte_carlo_%d.csv',scenarioIds)));
 return;
end
writetable(T,fullfile(c.outputDir,'monte_carlo.csv'));
gnc.plot_monte_carlo(T,c);
end
