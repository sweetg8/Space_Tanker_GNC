function [m,r,v,a,metrics,pass]=mission_step(m,t,x,q,w,sigma,age,used,c)
% age=[external translation, optical, IMU]. Flight logic uses estimates only.
[metrics,pass]=gnc.capture_metrics(x,q,w,c);
epsilon=c.dt*1e-6; % stable tick boundaries across MATLAB/Python float arithmetic
live=~any(m.mode==[3 4]); corridor=any(m.mode==[6 7 8]) && ...
 metrics(1)>=c.captureGap/2 && metrics(2)<=c.corridorRadius && metrics(3)<=c.corridorAngle;
if live
 reason=0;
 if age(1)>=c.sensorTimeout, reason=1;
 elseif max(sigma(1:3))>c.maxPositionSigma, reason=2;
 elseif norm(x(1:3))<c.hardBodySeparation || (norm(x(1:3))<c.keepOutRadius && ~corridor), reason=3;
 elseif c.requireOpticalNearTarget && norm(x(1:3))<c.opticalRequiredRange && age(2)>=c.sensorTimeout, reason=4;
 elseif age(3)>=c.imuTimeout, reason=5;
 elseif max(sigma(7:9))>c.maxAttitudeSigma, reason=6;
 elseif c.missionDV-c.otherMissionDV-used<=c.reserveDV+c.retreatAllowanceDV, reason=7;
 elseif any(m.mode==[6 7 8]) && (~corridor || metrics(4)>c.captureLimits(3)), reason=8;
 end
 if reason>0, m=abort(m,t,reason); end
end
switch m.mode
 case 1
  if t>=c.approachTime, m=enter(m,2,t); end
 case 2
  settled=norm(x(1:3)-c.goal)<=c.holdPositionTol && norm(x(4:6))<=c.holdSpeedTol;
  m=stable(m,t,settled);
  if settled && t-m.stableSince>=c.holdDuration-epsilon, m=enter(m,5,t); end
 case 5
  aligned=norm(x(1:3)-c.goal)<=c.holdPositionTol && metrics(2)<=c.alignmentLateral && ...
   metrics(3)<=c.alignmentAngle && metrics(5)<=c.captureLimits(4) && metrics(6)<=c.captureLimits(5);
  m=stable(m,t,aligned);
  if aligned && t-m.stableSince>=c.alignmentDwell-epsilon
   m=enter(m,6,t); m.finalStart=t;
  elseif t-m.entered>=c.alignmentTimeout-epsilon
   m.retries=m.retries+1;
   if m.retries<=c.maxAlignmentRetries, m=enter(m,2,t); else, m=abort(m,t,9); end
  end
 case 6
  if t-m.finalStart>=c.finalDuration-epsilon, m=enter(m,7,t); end
 case 7
  m=stable(m,t,pass);
  if pass && t-m.stableSince>=c.captureDwell-epsilon
   m=enter(m,8,t); if isinf(m.captureTime), m.captureTime=t; end
  elseif t-m.entered>=c.captureCheckTimeout-epsilon, m=abort(m,t,10);
  end
 case 8
  if ~pass, m=enter(m,7,t); end % revoke readiness if envelope no longer holds
 case 3
  if t-m.abortTime>=c.abortBrakeTime-epsilon, m=enter(m,4,t); end
end
v=zeros(3,1); a=v;
switch m.mode
 case 1
  [r,v,a]=gnc.reference(t,c);
 case {2,5}
  r=c.goal;
 case {6,7,8}
  endpoint=c.targetPort-c.chaserPort-[0;c.captureGap;0];
  ss=min(1,max(0,(t-m.finalStart)/c.finalDuration)); d=endpoint-c.goal;
  b=10*ss^3-15*ss^4+6*ss^5;
  bd=(30*ss^2-60*ss^3+30*ss^4)/c.finalDuration;
  bdd=(60*ss-180*ss^2+120*ss^3)/c.finalDuration^2;
  r=c.goal+b*d; v=bd*d; a=bdd*d;
 case 3
  r=x(1:3); % brake only
 otherwise
  r=c.retreatPoint;
end
end
function m=enter(m,mode,t)
m.mode=mode; m.entered=t; m.stableSince=NaN;
end
function m=stable(m,t,condition)
if ~condition, m.stableSince=NaN; elseif isnan(m.stableSince), m.stableSince=t; end
end
function m=abort(m,t,reason)
m=enter(m,3,t); m.abortTime=t; m.reason=reason;
end
