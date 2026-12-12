function animate(s,c,folder)
% Base MATLAB MPEG-4 writer on Windows/macOS. Unsupported codec is an error.
f=gnc.figure_window([100 100 960 640]);
cleanup=onCleanup(@()close(f));
ax=axes(f); hold(ax,'on'); grid(ax,'on'); axis(ax,'equal'); view(ax,35,25);
plot3(ax,s.truth(:,1),s.truth(:,2),s.truth(:,3),':','Color',[.75 .75 .75]);
[sx,sy,sz]=sphere(18); surf(ax,c.keepOutRadius*sx,c.keepOutRadius*sy,c.keepOutRadius*sz,'FaceAlpha',0.2,'EdgeColor','none','FaceColor',[.85 .2 .2]);
path=plot3(ax,NaN,NaN,NaN,'b-','LineWidth',2);
ship=plot3(ax,NaN,NaN,NaN,'bo','MarkerFaceColor','b','MarkerSize',7);
body=gobjects(3,1); colors={'r','g','b'};
for j=1:3, body(j)=plot3(ax,[0 0],[0 0],[0 0],colors{j},'LineWidth',2); end
xlabel(ax,'Radial x (m)'); ylabel(ax,'Along-track y (m)'); zlabel(ax,'Normal z (m)');
xlim(ax,[-20 20]); ylim(ax,[min(-170,min(s.truth(:,2))-10) 15]); zlim(ax,[-20 20]);
v=VideoWriter(fullfile(folder,'rendezvous.mp4'),'MPEG-4'); v.FrameRate=c.videoFps; open(v);
vcleanup=onCleanup(@()close(v));
labels={'APPROACH','HOLD','ABORT','RETREAT'};
indices=unique(round(linspace(1,numel(s.t),c.videoFrames)));
for k=indices
 r=s.truth(k,1:3); R=gnc.quat('matrix',s.q(k,:)');
 set(path,'XData',s.truth(1:k,1),'YData',s.truth(1:k,2),'ZData',s.truth(1:k,3));
 set(ship,'XData',r(1),'YData',r(2),'ZData',r(3));
 for j=1:3
  tip=r+8*R(:,j)'; set(body(j),'XData',[r(1) tip(1)],'YData',[r(2) tip(2)],'ZData',[r(3) tip(3)]);
 end
 title(ax,sprintf('%s | t = %.1f s | %s | range = %.1f m',s.scenario,s.t(k),labels{s.mode(k)},norm(r)));
 drawnow; writeVideo(v,getframe(f));
end
end
