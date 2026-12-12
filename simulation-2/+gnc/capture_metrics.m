function [v,pass,port,portVelocity]=capture_metrics(x,q,w,c)
% Port kinematics in target LVLH. Target port fixed; opposed port normals.
R=gnc.quat('matrix',q); relativeW=w-R'*[0;0;c.n];
port=x(1:3)+R*c.chaserPort;
portVelocity=x(4:6)+R*cross(relativeW,c.chaserPort);
delta=c.targetPort-port;
v=[delta(2);norm(delta([1 3]));norm(gnc.quat('log',q)); ...
 abs(portVelocity(2));norm(portVelocity([1 3]));norm(relativeW)];
pass=gnc.capture_pass(v,c);
end
