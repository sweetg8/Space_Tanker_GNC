function animate(s,c,folder)
% Global relative motion plus docking-port projection at physical scales.
f=gnc.figure_window([100 100 1200 680]); cleanup=onCleanup(@()close(f));
tiledlayout(1,2); ax=nexttile; hold(ax,'on'); grid(ax,'on'); axis(ax,'equal'); view(ax,35,25);
plot3(ax,s.truth(:,1),s.truth(:,2),s.truth(:,3),':','Color',[.7 .7 .7]);
[sx,sy,sz]=sphere(18); surf(ax,c.keepOutRadius*sx,c.keepOutRadius*sy,c.keepOutRadius*sz,'FaceAlpha',0.15,'EdgeColor','none','FaceColor',[.85 .2 .2]);
path=plot3(ax,NaN,NaN,NaN,'b-','LineWidth',2);
ship=plot3(ax,NaN,NaN,NaN,'bo','MarkerFaceColor','b','MarkerSize',6);
plot3(ax,0,0,0,'rp','MarkerSize',12,'MarkerFaceColor','r');
xlabel(ax,'Radial x (m)'); ylabel(ax,'Along-track y (m)'); zlabel(ax,'Normal z (m)');
xlim(ax,[-15 15]); ylim(ax,[-170 10]); zlim(ax,[-15 15]); title(ax,'Global trajectory (COM)');
az=nexttile; hold(az,'on'); grid(az,'on');
rectangle(az,'Position',[c.captureGap/2 -c.corridorRadius 6.4 2*c.corridorRadius],'EdgeColor',[.5 .5 .5],'LineStyle',':');
rectangle(az,'Position',[c.captureGap-c.captureGapTolerance -c.captureLimits(1) 2*c.captureGapTolerance 2*c.captureLimits(1)],'EdgeColor',[0 .6 0],'LineWidth',2);
xline(az,0,'r-','Target port plane');
trace=plot(az,NaN,NaN,'b-'); marker=plot(az,NaN,NaN,'bo','MarkerFaceColor','b');
xlim(az,[-0.1 6.6]); ylim(az,[-0.2 0.2]); xlabel(az,'Axial port gap (m)'); ylabel(az,'Radial port offset (m)');
labels=gnc.mode_labels();
portX=zeros(numel(s.t),1);
for k=1:numel(s.t)
 R=gnc.quat('matrix',s.q(k,:)'); point=s.truth(k,1:3)'+R*c.chaserPort; portX(k)=point(1)-c.targetPort(1);
end
writer=VideoWriter(fullfile(folder,'rendezvous.mp4'),'MPEG-4'); writer.FrameRate=c.videoFps; open(writer);
vcleanup=onCleanup(@()close(writer));
indices=unique([round(linspace(1,numel(s.t),c.videoFrames)) find(diff(s.mode)~=0)'+1]);
for k=indices
 r=s.truth(k,1:3); set(path,'XData',s.truth(1:k,1),'YData',s.truth(1:k,2),'ZData',s.truth(1:k,3));
 set(ship,'XData',r(1),'YData',r(2),'ZData',r(3));
 set(trace,'XData',s.captureTruth(1:k,1),'YData',portX(1:k));
 set(marker,'XData',s.captureTruth(k,1),'YData',portX(k));
 title(az,sprintf('Port gap %.3f m | true envelope pass %d',s.captureTruth(k,1),s.capturePass(k,1)));
 sgtitle(sprintf('%s | %.1f s | %s\nDelta-v used %.3f m/s | budget remaining %.3f m/s (reserve %.0f)', ...
 s.scenario,s.t(k),labels{s.mode(k)},s.budget(k,1),s.budget(k,3),c.reserveDV),'Interpreter','none');
 drawnow; frame=getframe(f); writeVideo(writer,frame);
 if k>1 && s.mode(k)~=s.mode(k-1)
  for repeat=1:5, writeVideo(writer,frame); end
 end
end
end
