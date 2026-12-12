function [h,H,visible] = measurement(x,q,kind,c)
% Camera optical axis +body Y. LiDAR aligned with the same axis.
R=gnc.quat('matrix',q); relative=x(1:3)-c.targetPort; p=-R'*relative; d=norm(p);
rho=max(hypot(p(1),p(2)),1e-10); d2=max(d*d,1e-20);
angle=acos(max(-1,min(1,p(2)/max(d,1e-10))));
if strcmp(kind,'camera')
 h=[atan2(p(1),p(2));atan2(p(3),rho)];
 D=[p(2)/rho^2 -p(1)/rho^2 0;-p(3)*p(1)/(d2*rho) -p(3)*p(2)/(d2*rho) rho/d2];
 H=[-D*R' zeros(2,3)];
 visible=d>=c.cameraRange(1) && d<=c.cameraRange(2) && angle<c.cameraFov/2;
else
 h=d; H=[relative'/max(d,1e-10) zeros(1,3)];
 visible=d>=c.lidarRange(1) && d<=c.lidarRange(2) && angle<c.lidarFov/2;
end
end
