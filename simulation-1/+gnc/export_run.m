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
writetable(array2table(M,'VariableNames',names),fullfile(folder,'trajectory.csv'));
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
nexttile; stairs(s.t,s.mode); ylim([0.5 4.5]); yticks(1:4); yticklabels({'APPROACH','HOLD','ABORT','RETREAT'}); grid on; xlabel('Time (s)'); title('Mission state');
exportgraphics(f,fullfile(folder,'overview.png'),'Resolution',160); close(f);
f=gnc.figure_window([50 50 1200 850]); tiledlayout(3,2);
nexttile; plot(s.t,s.truth(:,4:6)); grid on; title('Velocity (m/s)'); legend('x','y','z');
nexttile; plot(s.t,s.u); grid on; title('LVLH acceleration (m/s^2)');
nexttile; plot(s.t,s.torque); grid on; title('Body torque (N m)');
nexttile; stairs(s.t,s.sensors(:,1:2)); ylim([-0.1 1.1]); title('Measurement available'); legend('Camera','LiDAR');
nexttile; plot(s.t,s.nis); grid on; title('Normalized innovation squared'); legend('Camera (2 DOF)','LiDAR (1 DOF)');
nexttile; plot(s.t,s.nees); grid on; title('NEES (6 states; single realization)'); xlabel('Time (s)');
exportgraphics(f,fullfile(folder,'diagnostics.png'),'Resolution',160); close(f);
if c.makeVideo, gnc.animate(s,c,folder); end
end
