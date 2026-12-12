function nav=nav_predict(nav,gyro,accel,u,imu,c,F,G)
% Accel is body specific force: HCW gravity/Coriolis are NOT IMU readings.
R=gnc.quat('matrix',nav.q); w=gyro-nav.bg;
if imu
 f=accel-nav.ba; a=R*f;
 as=c.accelerometerSigma; gs=hypot(c.gyroSigma,c.gyroHoldSigma);
else
 a=u; f=R'*u; as=c.imuFallbackAccelSigma; gs=c.imuFallbackGyroSigma;
end
Phi=eye(15); Phi(1:6,1:6)=F;
if imu
 Phi(1:6,7:9)=-G*R*gnc.skew(f); Phi(1:6,13:15)=-G*R;
end
Phi(7:9,7:9)=gnc.quat('matrix',gnc.quat('rotvec',-w*c.dt));
Phi(7:9,10:12)=-c.dt*eye(3);
Q=zeros(15); Q(1:6,1:6)=as^2*(G*G');
Q(7:9,7:9)=(gs*c.dt)^2*eye(3);
Q(10:12,10:12)=c.gyroBiasWalk^2*c.dt*eye(3);
Q(13:15,13:15)=c.accelBiasWalk^2*c.dt*eye(3);
nav.x=F*nav.x+G*a;
left=gnc.quat('rotvec',[0;0;-c.n*c.dt]); right=gnc.quat('rotvec',w*c.dt);
nav.q=gnc.quat('multiply',gnc.quat('multiply',left,nav.q),right); nav.q=nav.q/norm(nav.q);
nav.P=Phi*nav.P*Phi'+Q; nav.P=(nav.P+nav.P')/2;
end
