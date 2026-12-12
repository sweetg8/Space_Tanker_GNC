function s = simulate(c,scenario,seed)
% Modes: APPROACH=1, HOLD=2, ABORT=3, RETREAT=4 (latched).
assert(any(strcmp(scenario,{'nominal','failure'})),'Unknown scenario');
rng(seed,'twister'); [A,~,F,G]=gnc.hcw(c); failure=strcmp(scenario,'failure');
t=(0:c.dt:c.duration)'; N=numel(t);
% Noise: accel 1:3, camera 4:5, lidar 6, torque 7:9, GNSS 10:15,
% star 16:18, gyro 19:21, accel measurement 22:24, bg RW 25:27, ba RW 28:30.
noise=randn(N,30);
x=c.initialState+c.initialSigma.*randn(6,1);
nav.x=x+c.initialEstimateSigma.*randn(6,1);
q=gnc.quat('rotvec',c.initialRotation+0.5*pi/180*randn(3,1));
w=gnc.quat('matrix',q)'*[0;0;c.n]+c.initialRate;
nav.q=gnc.quat('multiply',q,gnc.quat('rotvec',c.initialAttitudeSigma*randn(3,1)));
bg=c.gyroBiasSigma*randn(3,1); ba=c.accelBiasSigma*randn(3,1);
nav.bg=zeros(3,1); nav.ba=zeros(3,1);
nav.P=diag([c.initialEstimateSigma;repmat(c.initialAttitudeSigma,3,1); ...
 repmat(c.gyroBiasSigma,3,1);repmat(c.accelBiasSigma,3,1)].^2);
s.initial=[x;nav.x;q;w;nav.q;bg;ba]; s.noise=noise;
fields={'truth','estimate','q','omega','u','torque','sigma','reference','sensors','nis', ...
 'qEstimate','biasTruth','biasEstimate','navSigma','measurements','newStatus','newNIS','actualAccel'};
widths=[6 6 4 3 3 3 6 3 4 2 4 6 6 15 16 5 2 3];
for j=1:numel(fields), s.(fields{j})=zeros(N,widths(j)); end
s.mode=zeros(N,1); s.reason=zeros(N,1); s.nees=zeros(N,1); s.attitudeError=zeros(N,1);
mode=1; reason=0; abortTime=inf; lastCam=0; lastLidar=0; lastGNSS=0; lastIMU=0;
heldGyro=gnc.quat('matrix',nav.q)'*[0;0;c.n];
for k=1:N
 ns=noise(k,:)';
 imu=c.imuEnabled && ~(failure && t(k)>=c.imuFailTime);
 gnss=c.gnssEnabled && mod(k-1,round(c.gnssPeriod/c.dt))==0 && ~(failure && t(k)>=c.gnssFailTime);
 star=c.starEnabled && mod(k-1,round(c.starPeriod/c.dt))==0 && ...
  ~(failure && (t(k)>=c.starFailTime || (t(k)>=c.starOutage(1) && t(k)<c.starOutage(2))));
 ag=false; ast=false; ng=NaN; nst=NaN; zg=nan(6,1); zs=nan(4,1);
 if imu, gyro=w+bg+c.gyroSigma*ns(19:21); heldGyro=gyro; lastIMU=t(k); else, gyro=heldGyro; end
 if star
  % Attitude product transformed inertial -> known target LVLH.
  zs=gnc.quat('multiply',q,gnc.quat('rotvec',c.starSigma*ns(16:18)));
  [nav,ast,nst]=gnc.nav_update(nav,zs,'star',c);
 end
 if gnss
  zg=x+[repmat(c.gnssPositionSigma,3,1);repmat(c.gnssVelocitySigma,3,1)].*ns(10:15);
  [nav,ag,ng]=gnc.nav_update(nav,zg,'gnss',c); if ag, lastGNSS=t(k); end
 end
 cam=false; lidar=false; ac=false; al=false; nc=NaN; nl=NaN;
 if mod(k-1,round(c.cameraPeriod/c.dt))==0
  [z,~,vis]=gnc.measurement(x,q,'camera',c);
  cam=vis && ~(failure && t(k)>=c.cameraFailTime);
  if cam
   [nav,ac,nc]=gnc.nav_update(nav,z+c.cameraSigma*ns(4:5),'camera',c); if ac, lastCam=t(k); end
  end
 end
 if mod(k-1,round(c.lidarPeriod/c.dt))==0
  [z,~,vis]=gnc.measurement(x,q,'lidar',c);
  lidar=vis && ~(failure && t(k)>=c.lidarFailTime);
  if lidar
   [nav,al,nl]=gnc.nav_update(nav,z+c.lidarSigma*ns(6),'lidar',c); if al, lastLidar=t(k); end
  end
 end
 sig=sqrt(max(0,diag(nav.P))); xh=nav.x;
 if mode<3
  if t(k)-max([lastCam lastLidar lastGNSS])>=c.sensorTimeout, reason=1;
  elseif max(sig(1:3))>c.maxPositionSigma, reason=2;
  elseif norm(xh(1:3))<c.keepOutRadius, reason=3;
  elseif c.requireOpticalNearTarget && norm(xh(1:3))<c.opticalRequiredRange && t(k)-max(lastCam,lastLidar)>=c.sensorTimeout, reason=4;
  elseif t(k)-lastIMU>=c.imuTimeout, reason=5;
  elseif max(sig(7:9))>c.maxAttitudeSigma, reason=6;
  end
  if reason>0, mode=3; abortTime=t(k); end
 end
 if mode==3 && t(k)-abortTime>=c.abortBrakeTime, mode=4; end
 if mode<3
  [r,v,a]=gnc.reference(t(k),c); if t(k)>=c.approachTime, mode=2; end
  u=a-c.positionGain*(xh(1:3)-r)-c.velocityGain*(xh(4:6)-v)-A(4:6,:)*xh;
 elseif mode==3
  r=xh(1:3); u=-c.velocityGain*xh(4:6)-A(4:6,:)*xh;
 else
  r=c.retreatPoint; u=-c.positionGain*(xh(1:3)-r)-c.velocityGain*xh(4:6)-A(4:6,:)*xh;
 end
 if norm(u)>c.maxAccel, u=u*c.maxAccel/norm(u); end
 % Allocation uses estimated attitude; physical force uses actual attitude.
 R=gnc.quat('matrix',q); Rh=gnc.quat('matrix',nav.q);
 actualAccel=R*Rh'*u+c.accelNoise*ns(1:3);
 if imu, accel=R'*actualAccel+ba+c.accelerometerSigma*ns(22:24); else, accel=nan(3,1); end
 [qn,wn,tau]=gnc.attitude(q,w,c,c.torqueNoise*ns(7:9),nav.q,gyro-nav.bg);
 s.truth(k,:)=x'; s.estimate(k,:)=nav.x'; s.q(k,:)=q'; s.omega(k,:)=w';
 s.u(k,:)=u'; s.torque(k,:)=tau'; s.sigma(k,:)=sig(1:6)'; s.reference(k,:)=r';
 s.sensors(k,:)=[cam lidar ac al]; s.nis(k,:)=[nc nl]; s.mode(k)=mode; s.reason(k)=reason;
 e=x-nav.x; s.nees(k)=e'*(nav.P(1:6,1:6)\e);
 s.qEstimate(k,:)=nav.q'; s.biasTruth(k,:)=[bg;ba]'; s.biasEstimate(k,:)=[nav.bg;nav.ba]';
 s.navSigma(k,:)=sig'; s.newStatus(k,:)=[gnss star imu ag ast]; s.newNIS(k,:)=[ng nst];
 loggedGyro=gyro; if ~imu, loggedGyro(:)=NaN; end
 s.measurements(k,:)=[zg;zs;loggedGyro;accel]'; s.actualAccel(k,:)=actualAccel';
 s.attitudeError(k)=norm(gnc.quat('log',gnc.quat('multiply',gnc.quat('conjugate',nav.q),q)));
 if k<N
  x=F*x+G*actualAccel; nav=gnc.nav_predict(nav,gyro,accel,u,imu,c,F,G);
  bg=bg+c.gyroBiasWalk*sqrt(c.dt)*ns(25:27); ba=ba+c.accelBiasWalk*sqrt(c.dt)*ns(28:30);
  q=qn; w=wn;
 end
end
s.t=t; s.scenario=scenario; s.seed=seed;
s.positionRMSE=sqrt(mean(sum((s.truth(:,1:3)-s.estimate(:,1:3)).^2,2)));
s.attitudeRMSE=sqrt(mean(s.attitudeError.^2));
s.minRange=min(vecnorm(s.truth(:,1:3),2,2)); s.finalGoalError=norm(s.truth(end,1:3)'-c.goal);
s.finalRetreatError=norm(s.truth(end,1:3)'-c.retreatPoint); s.finalSpeed=norm(s.truth(end,4:6));
s.abortTime=abortTime; s.deltaV=sum(vecnorm(s.u(1:end-1,:),2,2))*c.dt;
s.success=(strcmp(scenario,'nominal') && mode==2 && s.finalGoalError<c.capturePositionTolerance && s.finalSpeed<c.captureSpeedTolerance) || ...
 (failure && mode==4 && s.finalRetreatError<5 && s.minRange>c.keepOutRadius);
s.success=s.success && s.attitudeRMSE<c.attitudeRMSETolerance;
end
