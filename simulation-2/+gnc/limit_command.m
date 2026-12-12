function [u,force]=limit_command(u,used,c)
% Fixed-mass thrust cap and hard total mission allocation cap.
limit=min([c.maxAccel c.maxThrust/c.wetMass max(0,(c.missionDV-c.otherMissionDV-used)/c.dt)]);
if norm(u)>limit, u=u*limit/norm(u); end
force=c.wetMass*u;
end
