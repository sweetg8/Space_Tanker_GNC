function plot_monte_carlo(T,c)
rows=table2array(T);
f=gnc.figure_window([50 50 1150 800]); tiledlayout(2,2);
nexttile; hold on;
for j=1:numel(c.scenarios), histogram(rows(rows(:,1)==j-1,4),10); end
xlabel('Position RMSE (m)'); ylabel('Count'); legend(c.scenarios,'Interpreter','none');
nexttile; histogram(rows(rows(:,1)==0,5),10); xlabel('Nominal capture endpoint error (m)'); ylabel('Count');
nexttile; hold on;
for j=2:numel(c.scenarios), histogram(rows(rows(:,1)==j-1,6),10); end
xlabel('Final retreat error (m)'); ylabel('Count'); legend(c.scenarios(2:end),'Interpreter','none');
nexttile; hold on;
for j=1:numel(c.scenarios), scatter(rows(rows(:,1)==j-1,7),rows(rows(:,1)==j-1,9),25,'filled'); end
xlabel('Minimum COM range (m)'); ylabel('Delta-v (m/s)'); legend(c.scenarios,'Interpreter','none'); grid on;
exportgraphics(f,fullfile(c.outputDir,'monte_carlo.png'),'Resolution',160); close(f);
end
