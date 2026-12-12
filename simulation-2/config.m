function c = config()
%CONFIG All physical, numerical, mission, sensor and output settings (SI).
c.seed = 42;
c.dt = 0.01; c.duration = 1400; % dynamics / IMU / navigation propagation: 100 Hz
c.controlPeriod=0.1; c.outputPeriod=0.1; % held control + mission logic, state CSV: 10 Hz
% USER CONFIRMED: equipment names, processed rates and whole-suite power allocations.
% These are not verified manufacturer accuracy specifications. Noise below remains
% independent PER SAMPLE, not a fixed spectral density when rate changes.
c.equipment=struct('camera','Infinity Leo2MP','lidar','muRVS LiDAR', ...
 'gnss','LEORIX GNSS','star','Auriga dual heads','imu','LN-200S IMU');
% One processed stream per sensor TYPE, including the dual-head star tracker.
c.sensorPowerW=[12 25 15 4.5 12]; c.sensorPeakW=[NaN 30 NaN NaN NaN];
c.sensorRateHz=[10 20 10 10 100]; c.sensorFields=[2 1 6 4 6];
c.payloadBitsPerValue=32; % payload accounting only; numerical simulation uses double
c.wheelPowerUpperW=[8 152 680]; % four-wheel assembly: idle, steady, acceleration
c.heatersIncluded=false; % user requested omission; no heater duty cycle assumed
% Power is allocation bookkeeping ONLY, no battery/discharge or wheel power dynamics.
% Camera suite 12 W is allocated as provided; processor inclusion is unspecified.
c.mu = 3.986004418e14; c.earthRadius = 6378137; c.orbitAltitude = 500e3;
c.orbitRadius = c.earthRadius+c.orbitAltitude;
c.n = sqrt(c.mu/c.orbitRadius^3);
% ASSUMPTION: circular SSO reference; first-order J2 inclination metadata.
% HCW remains unperturbed local dynamics, not a propagated J2/SSO orbit.
c.orbitType='Circular SSO reference (local HCW)'; c.J2=1.08262668e-3;
c.sunRate=2*pi/(365.2422*86400);
c.inclinationDeg=acos(-c.sunRate/(1.5*c.J2*c.n*(c.earthRadius/c.orbitRadius)^2))*180/pi;
c.raanDeg=0; c.epochUTC='2026-12-12T00:00:00Z'; % arbitrary, no LTAN claim
% ASSUMPTION: fixed 350 kg during short proximity simulation; no mass depletion.
c.wetMass=350; c.maxThrust=8.75; % N, ideal continuously variable multi-axis thrust
c.dryMassAssumed=310; c.specificImpulseAssumed=220; c.g0=9.80665;
% Dry mass/Isp are sizing metadata ONLY; no tank/feed-system model.
c.missionDV=250; c.otherMissionDV=200; c.reserveDV=20; c.retreatAllowanceDV=5;
% 200 m/s is allocated to other phases, NOT a simulated prior burn.
c.initialState = [8;-120;5;0;0;0];
c.initialSigma = [1;1;1;0.02;0.02;0.02];
c.initialEstimateSigma = [2;2;2;0.04;0.04;0.04];
c.accelNoise = 2e-5; % Independent constant acceleration per sample, m/s^2
c.filterAccelNoise = 5e-5;
c.maxAccel = 0.025;
c.positionGain = 0.0016; c.velocityGain = 0.08;
c.approachTime = 700; c.goal = [0;-8;0];
c.retreatPoint = [0;-150;0];
% ASSUMPTIONS: fixed LVLH target attitude; aligned body frames at capture.
% Target port outward normal -Y; chaser port outward normal +Y.
c.targetPort=[0;-1;0]; c.chaserPort=[0;1;0];
c.captureGap=0.20; c.captureGapTolerance=0.05; % m, pre-contact stand-off
c.captureLimits=[0.05;pi/180;0.05;0.01;0.1*pi/180];
% Limits: lateral port error(m), attitude(rad), |axial port speed|(m/s),
% lateral port speed(m/s), relative angular rate(rad/s).
c.holdDuration=30; c.holdPositionTol=0.15; c.holdSpeedTol=0.01;
c.alignmentDwell=20; c.alignmentTimeout=120; c.maxAlignmentRetries=2;
c.alignmentAngle=0.5*pi/180; c.alignmentLateral=0.03;
c.finalDuration=400; c.finalMaxClosingSpeed=0.03;
c.captureDwell=5; c.captureCheckTimeout=30;
c.corridorRadius=0.15; c.corridorAngle=3*pi/180;
c.hardBodySeparation=2.05; % assumed 1 m body extents + 5 cm hard guard
% 3 m keep-out entry is allowed ONLY in FINAL/CHECK/READY and safe corridor.
c.finalCameraFailTime=950; c.finalLidarFailTime=1050;
c.scenarios={'nominal','failure','final_failure'};
c.cameraSigma = 0.05*pi/180; % azimuth/elevation noise, rad
c.cameraPeriod = 0.1; c.cameraFov = 70*pi/180;
c.cameraRange = [0.1 300]; c.cameraGate = 13.82; % assumed near-field capability
c.lidarSigma = 0.05; c.lidarPeriod = 0.05;
c.lidarRange = [0.1 250]; c.lidarFov = 80*pi/180;
% Optical sensors at chaser COM observe target docking fiducial; no occlusion.
c.lidarGate = 10.83; % chi-square(1), 99.9%
c.cameraFailTime = 400; c.lidarFailTime = 600;
c.gnssEnabled = true; c.gnssPeriod = 0.1;
c.gnssPositionSigma = 0.25; c.gnssVelocitySigma = 0.01;
c.gnssGate = 22.46; c.gnssFailTime = 800;
c.starEnabled = true; c.starPeriod = 0.1;
c.starSigma = 10*pi/(180*3600); % rotation-vector sigma: 10 arcsec/axis
c.starGate = 16.27; c.starOutage = [450 550]; c.starFailTime = Inf;
c.imuEnabled = true; c.imuFailTime = Inf;
c.gyroSigma = 0.002*pi/180; % per sample, rad/s
c.accelerometerSigma = 2e-4; % per sample, m/s^2
c.gyroBiasSigma = 0.002*pi/180; c.accelBiasSigma = 1e-4;
c.gyroBiasWalk = 0.00001*pi/180; % rad/s / sqrt(s)
c.accelBiasWalk = 1e-7; % m/s^2 / sqrt(s)
c.initialAttitudeSigma = 0.25*pi/180;
c.gyroHoldSigma = 0.05*pi/180; % conservative zero-order gyro hold error, rad/s
c.attitudeRMSETolerance = 0.05*pi/180; % simulation acceptance criterion
c.imuFallbackAccelSigma = 0.002; c.imuFallbackGyroSigma = 0.02*pi/180;
c.imuTimeout = 1; c.maxAttitudeSigma = 2*pi/180;
c.requireOpticalNearTarget = true; c.opticalRequiredRange = 30;
c.sensorTimeout = 5; c.maxPositionSigma = 15;
c.keepOutRadius = 3; c.abortBrakeTime = 15;
c.J = diag([120 100 80]); % assumed kg m^2 inertia for preliminary 350 kg vehicle
c.attitudeKp = 0.06; c.attitudeKd = 0.5;
c.maxTorque = 0.8; c.torqueNoise = 1e-4;
% ASSUMPTION: ideal reaction-wheel-like attitude torque, no propulsive DV.
% Wheel momentum saturation/desaturation and electrical power are not modeled.
c.initialRotation = [6;-4;8]*pi/180; % axis-angle rotation vector
c.initialRate = [0.1;-0.08;0.06]*pi/180; % body/LVLH rate
c.attitudeSubsteps = 1;
c.monteCarloRuns = 30; c.mcSeed = 1000;
c.makeVideo = true; c.videoFrames = 180; c.videoFps = 24;
c.outputDir = fullfile(fileparts(mfilename('fullpath')),'results');
% Set an executable path here if Python is not available as "python".
c.pythonExecutable = 'python';
% Prefer a real interpreter over the Windows Store execution alias.
if ispc
 for version={'Python312','Python311'}
  candidate=fullfile(getenv('LOCALAPPDATA'),'Programs','Python',version{1},'python.exe');
  if isfile(candidate), c.pythonExecutable=candidate; break; end
 end
end
c.runPython = true; c.crossTolerance = 2e-8;
end
