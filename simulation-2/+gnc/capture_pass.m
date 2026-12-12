function pass=capture_pass(metrics,c)
pass=abs(metrics(1)-c.captureGap)<=c.captureGapTolerance && all(metrics(2:6)<=c.captureLimits);
end
