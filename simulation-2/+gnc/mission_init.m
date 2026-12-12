function m=mission_init()
m=struct('mode',1,'reason',0,'entered',0,'abortTime',Inf,'finalStart',Inf, ...
 'captureTime',Inf,'stableSince',NaN,'retries',0);
end
