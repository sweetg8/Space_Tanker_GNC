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
assert(s.success,'Nominal approach did not settle'); assert(f.success,'Failure retreat unsuccessful');
assert(max(abs(vecnorm(s.q,2,2)-1))<1e-12);
assert(2*acos(min(1,abs(s.q(end,1))))<0.1*pi/180,'Attitude did not settle');
assert(s.minRange>c.keepOutRadius && all(isfinite(s.estimate),'all'));
assert(max(vecnorm(s.u,2,2))<=c.maxAccel+1e-12);
assert(max(abs(s.torque),[],'all')<=c.maxTorque+1e-12);
assert(all(s.mode<3)); assert(all(f.mode(f.t>=f.abortTime)>=3));
assert(~any(f.sensors(f.t>=c.cameraFailTime,1)) && ~any(f.sensors(f.t>=c.lidarFailTime,2)));
assert(f.abortTime>=c.lidarFailTime && f.abortTime<=c.lidarFailTime+c.sensorTimeout);
% q and -q must generate identical physical attitude and torque.
w=R'*[0;0;c.n]; [qp,wp,tp]=gnc.attitude(q,w,c,zeros(3,1)); [qm,wm,tm]=gnc.attitude(-q,w,c,zeros(3,1));
assert(norm(qp+qm)<1e-12 && norm(wp-wm)<1e-12 && norm(tp-tm)<1e-12);
% Independent triggers: covariance and keep-out, plus total loss from t=0.
ct=c; ct.duration=10; ct.maxPositionSigma=0.001;
st=gnc.simulate(ct,'nominal',1); assert(st.reason(1)==2);
ct=c; ct.duration=10; ct.keepOutRadius=200;
st=gnc.simulate(ct,'nominal',1); assert(st.reason(1)==3);
ct=c; ct.duration=30; ct.cameraFailTime=0; ct.lidarFailTime=0;
st=gnc.simulate(ct,'failure',1); assert(st.abortTime==c.sensorTimeout && st.mode(end)==4);
results=struct('passed',true,'HCW_error',norm(F-Phi,'fro'),'nominal_RMSE_m',s.positionRMSE,'failure_RMSE_m',f.positionRMSE,'abort_time_s',f.abortTime);
fprintf('All MATLAB assertions passed.\n');
end
