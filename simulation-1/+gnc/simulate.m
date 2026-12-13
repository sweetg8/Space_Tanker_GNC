function s = simulate(c,scenario,seed)
% Modes: 1 APPROACH, 2 HOLD, 3 ABORT (brake), 4 RETREAT (latched).
assert(any(strcmp(scenario,{'nominal','failure'})),'Unknown scenario');
rng(seed,'twister'); [A,~,F,G,Q]=gnc.hcw(c);
t=(0:c.dt:c.duration)'; N=numel(t);
% Pre-generated shared inputs permit pathwise Python/MATLAB replay.
noise=[randn(N,3) randn(N,2) randn(N,1) randn(N,3)];
x=c.initialState+c.initialSigma.*randn(6,1);
xh=x+c.initialEstimateSigma.*randn(6,1); P=diag(c.initialEstimateSigma.^2);
q=gnc.quat('rotvec',c.initialRotation+0.5*pi/180*randn(3,1));
w=gnc.quat('matrix',q)'*[0;0;c.n]+c.initialRate;
s.initial=[x;xh;q;w]; s.noise=noise;
fields={'truth','estimate','q','omega','u','torque','sigma','reference','sensors','nis'};
widths=[6 6 4 3 3 3 6 3 4 2];
for j=1:numel(fields), s.(fields{j})=zeros(N,widths(j)); end
s.mode=zeros(N,1); s.reason=zeros(N,1); s.nees=zeros(N,1);
mode=1; reason=0; abortTime=inf; lastCam=0; lastLidar=0;
for k=1:N
 cam=false; lidar=false; ac=false; al=false; nc=NaN; nl=NaN;
 if mod(k-1,round(c.cameraPeriod/c.dt))==0
  [z,~,vis]=gnc.measurement(x,q,'camera',c);
  cam=vis && ~(strcmp(scenario,'failure') && t(k)>=c.cameraFailTime);
  if cam
   [xh,P,ac,nc]=gnc.update(xh,P,z+c.cameraSigma*noise(k,4:5)',q,'camera',c);
   if ac, lastCam=t(k); end
  end
 end
 if mod(k-1,round(c.lidarPeriod/c.dt))==0
  [z,~,vis]=gnc.measurement(x,q,'lidar',c);
  lidar=vis && ~(strcmp(scenario,'failure') && t(k)>=c.lidarFailTime);
  if lidar
   [xh,P,al,nl]=gnc.update(xh,P,z+c.lidarSigma*noise(k,6),q,'lidar',c);
   if al, lastLidar=t(k); end
  end
 end
 sig=sqrt(max(0,diag(P)));
 if mode<3
  if t(k)-max(lastCam,lastLidar)>=c.sensorTimeout, reason=1;
  elseif max(sig(1:3))>c.maxPositionSigma, reason=2;
  elseif norm(xh(1:3))<c.keepOutRadius, reason=3;
  end
  if reason>0, mode=3; abortTime=t(k); end
 end
 if mode==3 && t(k)-abortTime>=c.abortBrakeTime, mode=4; end
 if mode<3
  [r,v,a]=gnc.reference(t(k),c);
  if t(k)>=c.approachTime, mode=2; end
  u=a-c.positionGain*(xh(1:3)-r)-c.velocityGain*(xh(4:6)-v)-A(4:6,:)*xh;
 elseif mode==3
  r=xh(1:3); u=-c.velocityGain*xh(4:6)-A(4:6,:)*xh;
 else
  r=c.retreatPoint; u=-c.positionGain*(xh(1:3)-r)-c.velocityGain*xh(4:6)-A(4:6,:)*xh;
 end
 if norm(u)>c.maxAccel, u=u*c.maxAccel/norm(u); end
 % Ideal multi-axis thruster allocation; command is LVLH acceleration.
 % Attitude affects sensor visibility; thrust allocation compensates R.
 [qn,wn,tau]=gnc.attitude(q,w,c,c.torqueNoise*noise(k,7:9)');
 s.truth(k,:)=x'; s.estimate(k,:)=xh'; s.q(k,:)=q'; s.omega(k,:)=w';
 s.u(k,:)=u'; s.torque(k,:)=tau'; s.sigma(k,:)=sig'; s.reference(k,:)=r';
 s.sensors(k,:)=[cam lidar ac al]; s.nis(k,:)=[nc nl];
 s.mode(k)=mode; s.reason(k)=reason; e=x-xh; s.nees(k)=e'*(P\e);
 if k<N
  x=F*x+G*(u+c.accelNoise*noise(k,1:3)');
  xh=F*xh+G*u; P=F*P*F'+Q; P=(P+P')/2;
  q=qn; w=wn;
 end
end
s.t=t; s.scenario=scenario; s.seed=seed;
s.positionRMSE=sqrt(mean(sum((s.truth(:,1:3)-s.estimate(:,1:3)).^2,2)));
s.minRange=min(vecnorm(s.truth(:,1:3),2,2));
s.finalGoalError=norm(s.truth(end,1:3)'-c.goal);
s.finalRetreatError=norm(s.truth(end,1:3)'-c.retreatPoint);
s.finalSpeed=norm(s.truth(end,4:6));
s.abortTime=abortTime;
s.deltaV=sum(vecnorm(s.u(1:end-1,:),2,2))*c.dt;
s.success=(strcmp(scenario,'nominal') && mode==2 && s.finalGoalError<c.capturePositionTolerance && s.finalSpeed<c.captureSpeedTolerance) || ...
 (strcmp(scenario,'failure') && mode==4 && s.finalRetreatError<5 && s.minRange>c.keepOutRadius);
end
