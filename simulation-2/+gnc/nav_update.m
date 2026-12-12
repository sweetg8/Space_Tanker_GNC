function [nav,accepted,nis] = nav_update(nav,z,kind,c)
% Coupled 15-state error EKF: [dr,dv,dtheta_body,dbg,dba].
% Nominal quaternion maps body to LVLH; right multiplicative error.
H=zeros(numel(z),15);
switch kind
 case 'gnss'
  H(:,1:6)=eye(6); residual=z-nav.x;
  V=diag([repmat(c.gnssPositionSigma^2,1,3) repmat(c.gnssVelocitySigma^2,1,3)]);
  gate=c.gnssGate;
 case 'star'
  residual=gnc.quat('log',gnc.quat('multiply',gnc.quat('conjugate',nav.q),z));
  H=zeros(3,15); H(:,7:9)=eye(3); V=c.starSigma^2*eye(3); gate=c.starGate;
 otherwise
  [h,Hx]=gnc.measurement(nav.x,nav.q,kind,c); H(:,1:6)=Hx;
  residual=z-h;
  if strcmp(kind,'camera')
   residual=atan2(sin(residual),cos(residual));
   R=gnc.quat('matrix',nav.q); p=-R'*(nav.x(1:3)-c.targetPort);
   D=-Hx(:,1:3)*R; H(:,7:9)=D*gnc.skew(p);
   V=c.cameraSigma^2*eye(2); gate=c.cameraGate;
  else
   V=c.lidarSigma^2; gate=c.lidarGate;
  end
end
S=H*nav.P*H'+V; nis=residual'*(S\residual); accepted=nis<=gate;
if ~accepted, return; end
K=(nav.P*H')/S; d=K*residual;
L=eye(15)-K*H; P=L*nav.P*L'+K*V*K';
nav.x=nav.x+d(1:6);
nav.q=gnc.quat('multiply',nav.q,gnc.quat('rotvec',d(7:9))); nav.q=nav.q/norm(nav.q);
nav.bg=nav.bg+d(10:12); nav.ba=nav.ba+d(13:15);
% First-order reset Jacobian for right multiplicative attitude injection.
T=eye(15); T(7:9,7:9)=eye(3)-0.5*gnc.skew(d(7:9));
nav.P=T*P*T'; nav.P=(nav.P+nav.P')/2;
end
