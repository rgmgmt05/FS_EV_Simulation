function energyPlot(e,file)
figureHandle=figure('Visible','off','Color','white');
cleanup=onCleanup(@() close(figureHandle));
axesHandle=axes(figureHandle);
plot(axesHandle,e.Time_s,e.Residual_J,'LineWidth',1.2);
xlabel(axesHandle,'Time (s)');
ylabel(axesHandle,'Rotational energy residual (J)');
grid(axesHandle,'on');
exportgraphics(figureHandle,file,'Resolution',110);
end
