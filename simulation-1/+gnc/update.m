function [x,P,accepted,nis] = update(x,P,z,q,kind,c)
[h,H]=gnc.measurement(x,q,kind,c);
if strcmp(kind,'camera')
 V=c.cameraSigma^2*eye(2); gate=c.cameraGate;
 innovation=atan2(sin(z-h),cos(z-h));
else
 V=c.lidarSigma^2; gate=c.lidarGate; innovation=z-h;
end
S=H*P*H'+V; nis=innovation'*(S\innovation); accepted=nis<=gate;
if accepted
 K=(P*H')/S; x=x+K*innovation;
 L=eye(6)-K*H; P=L*P*L'+K*V*K'; P=(P+P')/2;
end
end
