function out = quat(op,a,b)
% Scalar-first Hamilton quaternion; active rotation body -> LVLH.
switch op
 case 'multiply'
  out=[a(1)*b(1)-dot(a(2:4),b(2:4));a(1)*b(2:4)+b(1)*a(2:4)+cross(a(2:4),b(2:4))];
 case 'matrix'
  a=a/norm(a); s=a(1); v=a(2:4);
  V=[0 -v(3) v(2);v(3) 0 -v(1);-v(2) v(1) 0];
  out=(s*s-dot(v,v))*eye(3)+2*(v*v')+2*s*V;
 case 'rotvec'
  theta=norm(a); if theta<1e-14, out=[1;0;0;0]; else, out=[cos(theta/2);sin(theta/2)*a/theta]; end
 otherwise, error('Unknown quaternion operation.');
end
end
