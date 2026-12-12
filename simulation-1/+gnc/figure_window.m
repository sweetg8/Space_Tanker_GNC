function f=figure_window(position)
% Reproducible light figures, independent of the desktop theme.
f=figure('Visible','off','Position',position,'Color','w');
if isprop(f,'Theme'), f.Theme='light'; end
set(f,'DefaultAxesColor','w','DefaultAxesXColor',[.15 .15 .15], ...
 'DefaultAxesYColor',[.15 .15 .15],'DefaultAxesZColor',[.15 .15 .15], ...
 'DefaultTextColor',[.1 .1 .1],'DefaultAxesFontSize',10);
end
