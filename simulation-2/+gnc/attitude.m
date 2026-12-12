function [q,w,tau] = attitude(q,w,c,disturbance,qEstimate,wEstimate,heldTorque)
% Euler rigid-body dynamics, RK4. w is inertial body rate expressed in body.
if nargin<5, qEstimate=q; wEstimate=w; end % standalone dynamics tests
R=gnc.quat('matrix',qEstimate); wr=R'*[0;0;c.n]; rel=wEstimate-wr;
qe=qEstimate; if qe(1)<0, qe=-qe; end % shortest rotation; q_des = identity
alpha=-c.attitudeKp*qe(2:4)-c.attitudeKd*rel-cross(rel,wr);
tau=c.J*alpha+cross(wEstimate,c.J*wEstimate);
tau=max(-c.maxTorque,min(c.maxTorque,tau));
if nargin>=7, tau=heldTorque; end % commanded body torque held between control ticks
h=c.dt/c.attitudeSubsteps; y=[q;w];
for j=1:c.attitudeSubsteps
 k1=rhs(y,tau+disturbance,c); k2=rhs(y+h*k1/2,tau+disturbance,c);
 k3=rhs(y+h*k2/2,tau+disturbance,c); k4=rhs(y+h*k3,tau+disturbance,c);
 y=y+h*(k1+2*k2+2*k3+k4)/6; y(1:4)=y(1:4)/norm(y(1:4));
end
q=y(1:4); w=y(5:7);
end
function dy=rhs(y,tau,c)
q=y(1:4); w=y(5:7); R=gnc.quat('matrix',q);
rel=w-R'*[0;0;c.n];
dy=[0.5*gnc.quat('multiply',q,[0;rel]);c.J\(tau-cross(w,c.J*w))];
end
