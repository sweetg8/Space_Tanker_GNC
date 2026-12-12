function results = run_tests(c)
% Base MATLAB assertions: independent HCW solution, Jacobians, filter, safety.
root=fileparts(fileparts(mfilename('fullpath'))); addpath(root);
if nargin==0, c=config(); end
[A,~,F,G,Q]=gnc.hcw(c); n=c.n; dt=c.dt; sn=sin(n*dt); cs=cos(n*dt);
Phi=[4-3*cs 0 0 sn/n 2*(1-cs)/n 0;6*(sn-n*dt) 1 0 -2*(1-cs)/n (4*sn-3*n*dt)/n 0;0 0 cs 0 0 sn/n;3*n*sn 0 0 cs 2*sn 0;6*n*(cs-1) 0 0 -2*sn 4*cs-3 0;0 0 -n*sn 0 0 cs];
assert(norm(F-Phi,'fro')<1e-10,'HCW transition mismatch');
assert(norm(F*F-expm(A*2*dt),'fro')<1e-10);
assert(all(eig(Q)>-1e-15)); assert(all(size(G)==[6 3]));
q=gnc.quat('rotvec',[.1;-.2;.3]); R=gnc.quat('matrix',q);
assert(norm(R'*R-eye(3),'fro')<1e-12 && abs(det(R)-1)<1e-12);
x=[5;-100;3;0;0;0];
for kind={'camera','lidar'}
 [z,H]=gnc.measurement(x,q,kind{1},c); Hfd=zeros(size(H));
 for j=1:6
  dx=zeros(6,1); dx(j)=1e-4;
  Hfd(:,j)=(gnc.measurement(x+dx,q,kind{1},c)-gnc.measurement(x-dx,q,kind{1},c))/2e-4;
 end
 assert(norm(H-Hfd,'fro')<1e-8,'Measurement Jacobian mismatch');
 [~,P,accepted]=gnc.update(x,eye(6),z,q,kind{1},c);
 assert(accepted && min(eig(P))>0 && norm(P-P','fro')<1e-12);
 [~,~,accepted]=gnc.update(x,eye(6),z+100,q,kind{1},c); assert(~accepted,'Outlier not rejected');
end
s=gnc.simulate(c,'nominal',c.seed); f=gnc.simulate(c,'failure',c.seed);
% Verify actual multi-rate sampling and zero-order held control.
assert(all(diff(find(s.newStatus(:,1)))==round(c.gnssPeriod/c.dt)));
assert(all(diff(find(s.newStatus(:,2)))==round(c.starPeriod/c.dt)));
assert(all(diff(find(s.sensors(:,2)))==round(c.lidarPeriod/c.dt)));
held=mod((1:numel(s.t)-1)',round(c.controlPeriod/c.dt))~=0;
du=diff(s.u); dtorque=diff(s.torque);
assert(max(abs(du(held,:)),[],'all')<1e-12 && max(abs(dtorque(held,:)),[],'all')<1e-12);
assert(s.success,'Nominal approach did not settle'); assert(f.success,'Failure retreat unsuccessful');
assert(max(abs(vecnorm(s.q,2,2)-1))<1e-12);
assert(2*acos(min(1,abs(s.q(end,1))))<0.1*pi/180,'Attitude did not settle');
assert(s.minRange>c.hardBodySeparation && all(isfinite(s.estimate),'all'));
assert(max(vecnorm(s.u,2,2))<=c.maxAccel+1e-12);
assert(max(abs(s.torque),[],'all')<=c.maxTorque+1e-12);
assert(~any(ismember(s.mode,[3 4])) && s.mode(end)==8);
assert(all(ismember(s.mode(sqrt(sum(s.truth(:,1:3).^2,2))<c.keepOutRadius),[6 7 8])));
assert(all(ismember(f.mode(f.t>=f.abortTime),[3 4])));
assert(~any(f.sensors(f.t>=c.cameraFailTime,1)) && ~any(f.sensors(f.t>=c.lidarFailTime,2)));
assert(f.abortTime>=c.lidarFailTime && f.abortTime<=c.lidarFailTime+c.sensorTimeout);
assert(f.reason(find(f.mode==3,1))==4,'Near-field optical timeout must trigger despite live GNSS');
assert(max(abs(vecnorm(s.qEstimate,2,2)-1))<1e-12);
assert(s.attitudeRMSE<0.05*pi/180 && f.attitudeRMSE<0.1*pi/180);
assert(all(f.newStatus(f.t>=c.gnssFailTime,1)==0));
assert(all(f.newStatus(f.t>=c.starOutage(1) & f.t<c.starOutage(2),2)==0));
assert(any(f.newStatus(f.t>=c.starOutage(2),5)==1),'Star did not reacquire');
assert(all(s.newStatus(:,3)==1));
assert(all(isfinite(s.biasEstimate),'all') && all(s.navSigma>0,'all'));
% Camera orientation Jacobian checked independently by perturbing quaternion.
nav=struct('x',x,'q',q,'bg',zeros(3,1),'ba',zeros(3,1),'P',eye(15)*1e-4);
[~,Hx]=gnc.measurement(x,q,'camera',c); p=-R'*(x(1:3)-c.targetPort);
Htheta=(-Hx(:,1:3)*R)*gnc.skew(p); Hfd=zeros(2,3);
for j=1:3
 d=zeros(3,1); d(j)=1e-6;
 qp=gnc.quat('multiply',q,gnc.quat('rotvec',d)); qm=gnc.quat('multiply',q,gnc.quat('rotvec',-d));
 Hfd(:,j)=(gnc.measurement(x,qp,'camera',c)-gnc.measurement(x,qm,'camera',c))/2e-6;
end
assert(norm(Htheta-Hfd,'fro')<1e-8);
% Quaternion star q/-q equivalence, GNSS outlier rejection and covariance.
[np,ap]=gnc.nav_update(nav,q,'star',c); [nm,am]=gnc.nav_update(nav,-q,'star',c);
assert(ap && am && norm(np.q-nm.q)<1e-12);
[~,accepted]=gnc.nav_update(nav,x+100,'gnss',c); assert(~accepted);
[np,accepted]=gnc.nav_update(nav,x,'gnss',c); assert(accepted && min(eig(np.P))>0);
% IMU specific force zero: free-fall follows HCW (no spurious gravity input).
np=gnc.nav_predict(nav,zeros(3,1),zeros(3,1),zeros(3,1),true,c,F,G);
assert(norm(np.x-F*x)<1e-12 && min(eig(np.P))>0);
% Positive body accelerometer bias is subtracted before propagation.
nav.ba=[1e-3;0;0]; np=gnc.nav_predict(nav,zeros(3,1),nav.ba,zeros(3,1),true,c,F,G);
assert(norm(np.x-F*x)<1e-12);
% q and -q must generate identical physical attitude and torque.
w=R'*[0;0;c.n]; [qp,wp,tp]=gnc.attitude(q,w,c,zeros(3,1)); [qm,wm,tm]=gnc.attitude(-q,w,c,zeros(3,1));
assert(norm(qp+qm)<1e-12 && norm(wp-wm)<1e-12 && norm(tp-tm)<1e-12);
% Controller must depend on estimated attitude/rate, not the truth arguments.
[~,~,ta]=gnc.attitude(q,w,c,zeros(3,1),q,w);
[~,~,tb]=gnc.attitude([1;0;0;0],zeros(3,1),c,zeros(3,1),q,w);
assert(norm(ta-tb)<1e-12,'Truth attitude leaked into control');
% Independent triggers: covariance and keep-out, plus total loss from t=0.
ct=c; ct.duration=10; ct.maxPositionSigma=0.001;
st=gnc.simulate(ct,'nominal',1); assert(st.reason(1)==2);
ct=c; ct.duration=10; ct.keepOutRadius=200;
st=gnc.simulate(ct,'nominal',1); assert(st.reason(1)==3);
ct=c; ct.duration=30; ct.cameraFailTime=0; ct.lidarFailTime=0;
ct.gnssFailTime=0;
st=gnc.simulate(ct,'failure',1); assert(st.abortTime==c.sensorTimeout && st.mode(end)==4);
ct=c; ct.duration=20; ct.imuFailTime=0;
st=gnc.simulate(ct,'failure',1); assert(st.abortTime==c.imuTimeout && st.reason(end)==5);
assert(all(st.newStatus(:,3)==0) && all(isnan(st.measurements(:,11:16)),'all'));
assert(all(isfinite(st.estimate),'all'),'IMU fallback produced invalid states');
ct=c; ct.duration=10; ct.maxAttitudeSigma=1e-10;
st=gnc.simulate(ct,'nominal',1); assert(st.reason(1)==6);
ct=c; ct.duration=620; ct.requireOpticalNearTarget=false; ct.gnssFailTime=Inf;
st=gnc.simulate(ct,'failure',1); assert(all(st.mode<3),'GNSS did not maintain navigation');
% Regression: this seed exposed false star rejection during startup slew.
st=gnc.simulate(c,'nominal',1025);
assert(st.attitudeRMSE<0.02*pi/180 && sum(st.newStatus(:,5))/sum(st.newStatus(:,2))>0.98, ...
 'Star tracker gating became overconfident during gyro sample hold');
results=struct('passed',true,'HCW_error',norm(F-Phi,'fro'),'nominal_RMSE_m',s.positionRMSE,'failure_RMSE_m',f.positionRMSE,'abort_time_s',f.abortTime, ...
 'nominal_attitude_RMSE_deg',s.attitudeRMSE*180/pi,'failure_attitude_RMSE_deg',f.attitudeRMSE*180/pi,'error_state_dimension',15);
% Final approach, truth capture envelope, and delta-v accounting.
assert(s.captureVerified && all(s.capturePass(s.mode==8,1)));
assert(all(ismember([1 2 5 6 7 8],unique(s.mode))));
assert(abs(s.deltaV-sum(vecnorm(s.u(1:end-1,:),2,2))*c.dt)<1e-10);
assert(abs(s.budget(end,2)+s.budget(end,3)-c.missionDV)<1e-10);
assert(max(vecnorm(s.force,2,2))<=c.maxThrust+1e-10);
endpoint=c.targetPort-c.chaserPort-[0;c.captureGap;0];
[metrics,pass,port,pv]=gnc.capture_metrics([endpoint;zeros(3,1)],[1;0;0;0],[0;0;c.n],c);
assert(pass && norm(port-(c.targetPort-[0;c.captureGap;0]))<1e-12 && norm(pv)<1e-12);
for j=2:6
 bad=metrics; bad(j)=1.01*c.captureLimits(j-1); assert(~gnc.capture_pass(bad,c));
end
bad=metrics; bad(1)=c.captureGap+1.01*c.captureGapTolerance; assert(~gnc.capture_pass(bad,c));
edge=[c.captureGap;c.captureLimits]; assert(gnc.capture_pass(edge,c));
[~,~,~,pv]=gnc.capture_metrics([endpoint;zeros(3,1)],[1;0;0;0],[0;0;c.n+0.001],c);
assert(norm(pv-[-0.001;0;0])<1e-12,'Port rotational velocity missing');
ff=gnc.simulate(c,'final_failure',c.seed);
assert(ff.success && ff.abortTime>ff.t(find(ff.mode==6,1)) && ff.mode(end)==4);
assert(ff.reason(find(ff.mode==3,1))==4 && ~any(ff.mode==8));
% Exhausted total budget must stop commanded thrust, never allow negative budget.
[limited,~]=gnc.limit_command([1;0;0],c.missionDV-c.otherMissionDV,c); assert(norm(limited)==0);
[limited,~]=gnc.limit_command([1;0;0],c.missionDV-c.otherMissionDV-0.001,c);
assert(abs(norm(limited)*c.dt-min(0.001,min(c.maxAccel,c.maxThrust/c.wetMass)*c.dt))<1e-10);
% Flight-state rejection branches independent of simulation success scores.
sigma=ones(15,1)*1e-6; m=gnc.mission_init(); m.mode=7; m.finalStart=0;
[m,~,~,~]=gnc.mission_step(m,c.captureCheckTimeout+1,[endpoint+[0.08;0;0];zeros(3,1)], ...
 [1;0;0;0],[0;0;c.n],sigma,zeros(3,1),0,c); assert(m.mode==3 && m.reason==10);
m=gnc.mission_init(); m.mode=5;
[m,~,~,~]=gnc.mission_step(m,c.alignmentTimeout+1,[c.goal+[0.1;0;0];zeros(3,1)], ...
 [1;0;0;0],[0;0;c.n],sigma,zeros(3,1),0,c); assert(m.mode==2 && m.retries==1);
m=gnc.mission_init(); m.mode=5; m.retries=c.maxAlignmentRetries;
[m,~,~,~]=gnc.mission_step(m,c.alignmentTimeout+1,[c.goal+[0.1;0;0];zeros(3,1)], ...
 [1;0;0;0],[0;0;c.n],sigma,zeros(3,1),0,c); assert(m.mode==3 && m.reason==9);
m=gnc.mission_init(); m.mode=8; m.finalStart=0;
[m,~,~,~]=gnc.mission_step(m,0,[endpoint+[0.08;0;0];zeros(3,1)], ...
 [1;0;0;0],[0;0;c.n],sigma,zeros(3,1),0,c); assert(m.mode==7,'Readiness was not revoked');
m=gnc.mission_init(); m.mode=6;
[m,~,~,~]=gnc.mission_step(m,0,[c.goal+[0.2;0;0];zeros(3,1)],[1;0;0;0],[0;0;c.n],sigma,zeros(3,1),0,c);
assert(m.mode==3 && m.reason==8,'Final corridor breach not aborted');
m=gnc.mission_init();
[m,~,~,~]=gnc.mission_step(m,0,c.initialState,[1;0;0;0],[0;0;c.n],sigma,zeros(3,1), ...
 c.missionDV-c.otherMissionDV-c.reserveDV,c); assert(m.mode==3 && m.reason==7);
results.capture_time_s=s.captureTime; results.capture_verified=s.captureVerified;
results.final_failure_abort_s=ff.abortTime; results.proximity_DV_mps=s.deltaV;
fprintf('All MATLAB assertions passed.\n');
end
