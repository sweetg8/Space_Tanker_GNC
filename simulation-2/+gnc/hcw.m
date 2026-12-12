function [A,B,F,G,Q] = hcw(c)
% Exact zero-order hold discretization; x radial, y along-track, z normal.
n=c.n;
A=zeros(6); A(1:3,4:6)=eye(3);
A(4,1)=3*n^2; A(4,5)=2*n; A(5,4)=-2*n; A(6,3)=-n^2;
B=[zeros(3);eye(3)];
M=expm([A B;zeros(3,9)]*c.dt); F=M(1:6,1:6); G=M(1:6,7:9);
Q=G*(c.filterAccelNoise^2*eye(3))*G';
end
