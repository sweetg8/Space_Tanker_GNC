function [r,v,a] = reference(t,c)
s=min(1,max(0,t/c.approachTime));
b=10*s^3-15*s^4+6*s^5;
bd=(30*s^2-60*s^3+30*s^4)/c.approachTime;
bdd=(60*s-180*s^2+120*s^3)/c.approachTime^2;
delta=c.goal-c.initialState(1:3);
r=c.initialState(1:3)+b*delta; v=bd*delta; a=bdd*delta;
end
