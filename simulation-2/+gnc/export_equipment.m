function export_equipment(c)
% Confirmed allocations, not manufacturer-validated performance or battery model.
names={c.equipment.camera;c.equipment.lidar;c.equipment.gnss;c.equipment.star;c.equipment.imu};
rate=c.sensorRateHz(:); fields=c.sensorFields(:);
payload=rate.*fields*c.payloadBitsPerValue;
power=c.sensorPowerW(:); peak=c.sensorPeakW(:);
energy=power*c.duration/3600; % all-on allocated energy, independent of sensor outages
T=table(names,rate,fields,payload,power,peak,energy,'VariableNames', ...
 {'equipment','processed_rate_Hz','fields_per_sample','payload_bps','allocated_W','peak_W','all_on_allocated_Wh'});
writetable(T,fullfile(c.outputDir,'equipment_budget.csv'));
budget=struct('sensor_allocated_W',sum(power),'processed_payload_bps',sum(payload), ...
 'all_on_sensor_allocated_Wh',sum(energy),'heater_included',false, ...
 'wheel_assembly_upper_W',c.wheelPowerUpperW, ...
 'sensor_plus_wheel_allocated_upper_W',sum(power)+c.wheelPowerUpperW, ...
 'note','Wheel bounds combined with nominal sensor allocation are NOT total peak bounds. No battery model. Sensor failure does not imply power off.');
fid=fopen(fullfile(c.outputDir,'equipment_budget.json'),'w'); assert(fid~=-1);
cleaner=onCleanup(@()fclose(fid)); fprintf(fid,'%s',jsonencode(budget,'PrettyPrint',true));
f=gnc.figure_window([50 50 1100 700]); tiledlayout(2,1);
nexttile; bar(power); xticks(1:5); xticklabels(names); ylabel('Allocated power (W)'); grid on;
title(sprintf('Sensor allocation %.1f W; heaters excluded',sum(power)));
nexttile; bar(payload/1000); xticks(1:5); xticklabels(names); ylabel('Processed payload (kbps)'); grid on;
title(sprintf('Total %.2f kbps; headers / timestamps excluded',sum(payload)/1000));
exportgraphics(f,fullfile(c.outputDir,'equipment_budget.png'),'Resolution',160); close(f);
end
