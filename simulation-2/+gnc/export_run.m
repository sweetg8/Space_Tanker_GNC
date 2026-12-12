function export_run(s,c)
folder=fullfile(c.outputDir,s.scenario); if ~isfolder(folder), mkdir(folder); end
names={'time_s','x_m','y_m','z_m','vx_mps','vy_mps','vz_mps', ...
 'xhat_m','yhat_m','zhat_m','vxhat_mps','vyhat_mps','vzhat_mps', ...
 'q0','q1','q2','q3','wx_radps','wy_radps','wz_radps', ...
 'ux_mps2','uy_mps2','uz_mps2','tx_Nm','ty_Nm','tz_Nm', ...
 'sigma_x_m','sigma_y_m','sigma_z_m','sigma_vx_mps','sigma_vy_mps','sigma_vz_mps', ...
 'ref_x_m','ref_y_m','ref_z_m','camera_available','lidar_available', ...
 'camera_accepted','lidar_accepted','camera_NIS','lidar_NIS','mode','abort_reason','NEES'};
M=[s.t s.truth s.estimate s.q s.omega s.u s.torque s.sigma s.reference s.sensors s.nis s.mode s.reason s.nees];
extra={'qhat0','qhat1','qhat2','qhat3', ...
 'bg_true_x','bg_true_y','bg_true_z','ba_true_x','ba_true_y','ba_true_z', ...
 'bg_hat_x','bg_hat_y','bg_hat_z','ba_hat_x','ba_hat_y','ba_hat_z', ...
 'sigma_att_x','sigma_att_y','sigma_att_z','sigma_bg_x','sigma_bg_y','sigma_bg_z','sigma_ba_x','sigma_ba_y','sigma_ba_z', ...
 'gnss_x_m','gnss_y_m','gnss_z_m','gnss_vx_mps','gnss_vy_mps','gnss_vz_mps', ...
 'star_q0','star_q1','star_q2','star_q3','gyro_x_radps','gyro_y_radps','gyro_z_radps', ...
 'accel_x_mps2','accel_y_mps2','accel_z_mps2', ...
 'gnss_available','star_available','imu_available','gnss_accepted','star_accepted','gnss_NIS','star_NIS', ...
 'actual_ax_mps2','actual_ay_mps2','actual_az_mps2','attitude_estimation_error_rad'};
names=[names extra];
M=[M s.qEstimate s.biasTruth s.biasEstimate s.navSigma(:,7:15) s.measurements s.newStatus s.newNIS s.actualAccel s.attitudeError];
capNames={'gap_m','lateral_m','attitude_rad','axial_speed_mps','lateral_speed_mps','relative_rate_radps'};
names=[names strcat('port_true_',capNames) strcat('port_est_',capNames) ...
 {'capture_truth_pass','capture_estimate_pass','proximity_DV_mps','mission_committed_DV_mps', ...
 'mission_remaining_DV_mps','spendable_above_reserve_mps','force_x_N','force_y_N','force_z_N','alignment_retries'}];
M=[M s.captureTruth s.captureEstimate s.capturePass s.budget s.force s.retries];
% Full-rate replay audit and truth validation; public state history at 10 Hz.
writetable(array2table(M,'VariableNames',names),fullfile(folder,'replay_100hz.csv'));
ix=1:round(c.outputPeriod/c.dt):numel(s.t);
writetable(array2table(M(ix,:),'VariableNames',names),fullfile(folder,'trajectory.csv'));
flags=[s.sensors(:,1:2) s.newStatus(:,1:3)];
sensorNames={'camera','lidar','gnss','star','imu'};
for j=1:5
 sample=flags(:,j)>0;
 writetable(table(s.t(sample),'VariableNames',{'sample_time_s'}), ...
  fullfile(folder,[sensorNames{j} '_timestamps.csv']));
end
writematrix(s.noise,fullfile(folder,'noise.csv'));
writematrix(s.initial,fullfile(folder,'initial.csv'));
save(fullfile(folder,'simulation.mat'),'s','c');
f=gnc.figure_window([50 50 1200 800]);
tiledlayout(2,2);
nexttile; plot3(s.truth(:,1),s.truth(:,2),s.truth(:,3),'LineWidth',1.5); hold on;
plot3(s.reference(:,1),s.reference(:,2),s.reference(:,3),'--'); plot3(0,0,0,'rp','MarkerSize',12);
grid on; xlabel('Radial x (m)'); ylabel('Along-track y (m)'); zlabel('Normal z (m)'); title([s.scenario ' (axes scaled independently)']); view(35,25);
nexttile; plot(s.t,vecnorm(s.truth(:,1:3)-s.estimate(:,1:3),2,2)); hold on;
plot(s.t,3*sqrt(sum(s.sigma(:,1:3).^2,2)),'--'); grid on; xlabel('Time (s)'); ylabel('Position error (m)'); legend('Error norm','3 sqrt(trace(Ppos))','Location','best');
nexttile; plot(s.t,2*acos(min(1,abs(s.q(:,1))))*180/pi); grid on; xlabel('Time (s)'); ylabel('Attitude error (deg)');
nexttile; stairs(s.t,s.mode); ylim([0.5 8.5]); yticks(1:8); yticklabels(gnc.mode_labels()); grid on; xlabel('Time (s)'); title('Mission state');
exportgraphics(f,fullfile(folder,'overview.png'),'Resolution',160); close(f);
f=gnc.figure_window([50 50 1200 850]); tiledlayout(3,2);
nexttile; plot(s.t,s.truth(:,4:6)); grid on; title('Velocity (m/s)'); legend('x','y','z');
nexttile; plot(s.t,s.u); grid on; title('LVLH acceleration (m/s^2)');
nexttile; plot(s.t,s.torque); grid on; title('Body torque (N m)');
nexttile; stairs(s.t,s.sensors(:,1:2)); ylim([-0.1 1.1]); title('Measurement available'); legend('Camera','LiDAR');
nexttile; plot(s.t,s.nis); grid on; title('Normalized innovation squared'); legend('Camera (2 DOF)','LiDAR (1 DOF)');
nexttile; plot(s.t,s.nees); grid on; title('NEES (6 states; single realization)'); xlabel('Time (s)');
exportgraphics(f,fullfile(folder,'diagnostics.png'),'Resolution',160); close(f);
f=gnc.figure_window([50 50 1200 900]); tiledlayout(3,2);
nexttile; plot(s.t,s.attitudeError*180/pi); hold on;
plot(s.t,3*vecnorm(s.navSigma(:,7:9),2,2)*180/pi,'--'); grid on;
title('Attitude estimation error (deg)'); legend('Error','3 sqrt(trace(Patt))','Location','best');
nexttile; plot(s.t,vecnorm(s.measurements(:,1:3)-s.truth(:,1:3),2,2),'.'); hold on;
plot(s.t,vecnorm(s.estimate(:,1:3)-s.truth(:,1:3),2,2),'LineWidth',1.2); grid on;
title('GNSS raw vs fused position error (m)'); legend('GNSS','Fused');
nexttile; plot(s.t,(s.biasEstimate(:,1:3)-s.biasTruth(:,1:3))*180/pi); grid on;
title('Gyro bias estimation error (deg/s)'); legend('x','y','z');
nexttile; plot(s.t,s.biasEstimate(:,4:6)-s.biasTruth(:,4:6)); grid on;
title('Accelerometer bias estimation error (m/s^2)'); legend('x','y','z');
nexttile; hold on; flags=[s.sensors(:,1:2) s.newStatus(:,1:3)];
for j=1:5, valid=flags(:,j)>0; plot(s.t(valid),j*ones(sum(valid),1),'.','MarkerSize',3); end
ylim([0.5 5.5]); yticks(1:5); yticklabels({'Camera','LiDAR','GNSS','Star','IMU'}); grid on; title('Samples available'); xlabel('Time (s)');
nexttile; plot(s.t,s.newNIS(:,1),'.'); hold on; plot(s.t,s.newNIS(:,2),'.'); grid on;
title('New sensor NIS'); legend('GNSS (6 DOF)','Star (3 DOF)'); xlabel('Time (s)');
exportgraphics(f,fullfile(folder,'sensor_fusion.png'),'Resolution',160); close(f);
gnc.export_capture(s,c,folder);
if c.makeVideo, gnc.animate(s,c,folder); end
end
