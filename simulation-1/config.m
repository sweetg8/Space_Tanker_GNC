function c = config()
%CONFIG All physical, numerical, mission, sensor and output settings (SI).
c.seed = 42;
c.dt = 0.1; c.duration = 1000; % IMU / estimator / controller: 10 Hz
c.mu = 3.986004418e14; c.orbitRadius = 6378137 + 400e3;
c.n = sqrt(c.mu/c.orbitRadius^3);
c.initialState = [8;-120;5;0;0;0];
c.initialSigma = [1;1;1;0.02;0.02;0.02];
c.initialEstimateSigma = [2;2;2;0.04;0.04;0.04];
c.accelNoise = 2e-5; % Independent constant acceleration per sample, m/s^2
c.filterAccelNoise = 5e-5;
c.maxAccel = 0.025;
c.positionGain = 0.0016; c.velocityGain = 0.08;
c.approachTime = 700; c.goal = [0;-8;0];
c.retreatPoint = [0;-150;0];
c.capturePositionTolerance = 0.75; c.captureSpeedTolerance = 0.025;
c.cameraSigma = 0.05*pi/180; % azimuth/elevation noise, rad
c.cameraPeriod = 1; c.cameraFov = 70*pi/180;
c.cameraRange = [1 300]; c.cameraGate = 13.82; % chi-square(2), 99.9%
c.lidarSigma = 0.05; c.lidarPeriod = 0.5;
c.lidarRange = [1 250]; c.lidarFov = 80*pi/180;
c.lidarGate = 10.83; % chi-square(1), 99.9%
c.cameraFailTime = 400; c.lidarFailTime = 600;
c.gnssEnabled = true; c.gnssPeriod = 1;
c.gnssPositionSigma = 0.25; c.gnssVelocitySigma = 0.01;
c.gnssGate = 22.46; c.gnssFailTime = 800;
c.starEnabled = true; c.starPeriod = 1;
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
c.J = diag([120 100 80]); c.attitudeKp = 0.06; c.attitudeKd = 0.5;
c.maxTorque = 0.8; c.torqueNoise = 1e-4;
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
