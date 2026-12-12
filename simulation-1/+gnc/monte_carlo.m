function T = monte_carlo(c)
rows=zeros(2*c.monteCarloRuns,11); idx=0;
for scenario={'nominal','failure'}
 for j=1:c.monteCarloRuns
  s=gnc.simulate(c,scenario{1},c.mcSeed+j); idx=idx+1;
  rows(idx,:)=[strcmp(scenario{1},'failure') j s.seed s.positionRMSE s.finalGoalError s.finalRetreatError s.minRange s.abortTime s.deltaV s.success s.attitudeRMSE*180/pi];
 end
 fprintf('Monte Carlo %s: %d/%d successful\n',scenario{1},sum(rows(idx-c.monteCarloRuns+1:idx,10)),c.monteCarloRuns);
end
T=array2table(rows,'VariableNames',{'failure_scenario','run','seed','position_RMSE_m','goal_error_m','retreat_error_m','minimum_range_m','abort_time_s','deltaV_mps','success','attitude_RMSE_deg'});
writetable(T,fullfile(c.outputDir,'monte_carlo.csv'));
f=gnc.figure_window([50 50 1100 750]); tiledlayout(2,2);
nexttile; histogram(rows(rows(:,1)==0,4),10); hold on; histogram(rows(rows(:,1)==1,4),10); xlabel('Position RMSE (m)'); ylabel('Count'); legend('Nominal','Failure');
nexttile; histogram(rows(rows(:,1)==0,5),10); xlabel('Nominal final goal error (m)'); ylabel('Count');
nexttile; histogram(rows(rows(:,1)==1,6),10); xlabel('Failure final retreat error (m)'); ylabel('Count');
nexttile; scatter(rows(:,7),rows(:,9),30,rows(:,1),'filled'); xlabel('Minimum range (m)'); ylabel('Delta-v (m/s)'); grid on;
exportgraphics(f,fullfile(c.outputDir,'monte_carlo.png'),'Resolution',160); close(f);
end
