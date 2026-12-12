function export_capture(s,c,folder)
% Engineering acceptance is evaluated using truth independently of flight decisions.
names={'time_s','mode','gap_m','lateral_error_m','attitude_error_deg','axial_speed_mps','lateral_speed_mps','relative_rate_degps','truth_pass','estimate_pass'};
scale=[1 1 180/pi 1 1 180/pi];
writetable(array2table([s.t s.mode s.captureTruth.*scale s.capturePass],'VariableNames',names),fullfile(folder,'capture_envelope.csv'));
labels=gnc.mode_labels(); dv=zeros(8,1);
for j=1:8
 active=s.mode(1:end-1)==j; dv(j)=sum(vecnorm(s.u(active,:),2,2))*c.dt;
end
writetable(table((1:8)',labels',dv,'VariableNames',{'mode','phase','deltaV_mps'}),fullfile(folder,'phase_delta_v.csv'));
summary=struct('scenario',s.scenario,'success',logical(s.success),'capture_time_s',s.captureTime, ...
 'capture_truth_verified',logical(s.captureVerified),'abort_time_s',s.abortTime, ...
 'wet_mass_kg',c.wetMass,'max_command_force_N',max(vecnorm(s.force,2,2)), ...
 'mission_budget_mps',c.missionDV,'other_phases_allocated_mps',c.otherMissionDV, ...
 'proximity_used_mps',s.deltaV,'remaining_mps',s.budgetRemaining,'reserve_mps',c.reserveDV, ...
 'capture_limits_SI',c.captureLimits,'capture_gap_m',c.captureGap);
if isfinite(s.captureTime)
 idx=find(s.t>=s.captureTime,1); summary.capture_metrics_truth_SI=s.captureTruth(idx,:);
 summary.capture_metrics_estimated_SI=s.captureEstimate(idx,:);
 active=s.t>=s.captureTime-c.captureDwell & s.t<=s.captureTime;
 summary.capture_dwell_worst_truth_SI=max(s.captureTruth(active,2:6),[],1);
end
fid=fopen(fullfile(folder,'mission_summary.json'),'w'); assert(fid~=-1); cleaner=onCleanup(@()fclose(fid));
fprintf(fid,'%s',jsonencode(summary,'PrettyPrint',true));
f=gnc.figure_window([50 50 1250 950]); tiledlayout(3,2);
titles={'Port axial gap (m)','Lateral port error (m)','Relative attitude (deg)', ...
 'Absolute axial port speed (m/s)','Lateral port speed (m/s)','Relative angular rate (deg/s)'};
limits=[c.captureGap c.captureLimits']; limits=limits.*scale;
for j=1:6
 nexttile; plot(s.t,s.captureTruth(:,j)*scale(j),'LineWidth',1.2); hold on;
 plot(s.t,s.captureEstimate(:,j)*scale(j),'--'); yline(limits(j),'r:','Limit / target');
 if j==1, yline(c.captureGap-c.captureGapTolerance,'r:'); yline(c.captureGap+c.captureGapTolerance,'r:'); end
 grid on; title(titles{j}); xlabel('Time (s)'); xlim([c.approachTime c.duration]);
 if strcmp(s.scenario,'nominal')
  if j==1, ylim([0 6.5]); else, ylim([0 max(limits(j)*1.5,max(s.captureTruth(s.t>=c.approachTime,j))*scale(j)*1.05)]); end
 end
end
legend('Truth','Estimate','Location','best');
exportgraphics(f,fullfile(folder,'capture_envelope.png'),'Resolution',160); close(f);
f=gnc.figure_window([50 50 1200 800]); tiledlayout(2,2);
nexttile; plot(s.t,s.budget(:,1)); grid on; title('This proximity segment: cumulative delta-v'); ylabel('m/s'); xlabel('Time (s)');
nexttile; plot(s.t,s.budget(:,3)); hold on; yline(c.reserveDV,'r--','Reserve'); grid on; title('250 m/s budget remaining after other allocation'); ylabel('m/s'); xlabel('Time (s)');
nexttile; bar(dv); xticks(1:8); xticklabels(labels); xtickangle(30); ylabel('m/s'); title('Delta-v by phase'); grid on;
nexttile; plot(s.t,vecnorm(s.force,2,2)); hold on; yline(c.maxThrust,'r--','Thrust cap'); grid on; title(sprintf('Command thrust (fixed mass %.0f kg)',c.wetMass)); ylabel('N'); xlabel('Time (s)');
exportgraphics(f,fullfile(folder,'delta_v_budget.png'),'Resolution',160); close(f);
end
