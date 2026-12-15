function resultados = demo_volumen(exportar)
% DEMO_VOLUMEN compara el modelo original con una hipótesis de volumen.
% demo_volumen(true) guarda también la figura para la defensa.
if nargin==0, exportar=false; end
m='ensayo_volumen';
if ~bdIsLoaded(m)
    load_system(m)
    cerrar=onCleanup(@() close_system(m,0));
else
    assert(strcmp(get_param(m,'Dirty'),'off'),'Guarde los cambios o cierre el modelo para usar la demo.')
end
mlPorMm=pi*77.5^2/4000;
V=[40*mlPorMm 266 70*mlPorMm 387]';
fluidos=["Agua","Azúcar 39 %","Glicerina 60 %"];
rho=[1 1.173 1153.8/998.2];
mu=[1 5.7 10.8/1.002];
ajuste=zeros(4,3);
original=zeros(4,3);
for j=1:3
    in=Simulink.SimulationInput(m);
    in=in.setBlockParameter([m '/Densidad relativa'],'Value',num2str(rho(j),16),...
        [m '/Viscosidad relativa'],'Value',num2str(mu(j),16));
    for k=1:4
        in=in.setBlockParameter([m '/Altura mm'],'Value',num2str(V(k)/mlPorMm,16));
        out=sim(in);
        ajuste(k,j)=out.limites(end,1);
        original(k,j)=out.limites(end,2);
    end
end
assert(max(abs(ajuste([2 4],1)-[3900;3600]))<0.01)
assert(isequal(round(original),repmat([3900 3129 3058],4,1)))
assert(max(abs(ajuste(2,:)-original(2,:)))<0.01)
assert(all(diff(ajuste)<0,'all'))
resultados=table(V/mlPorMm,V,ajuste(:,1),ajuste(:,2),ajuste(:,3),...
    'VariableNames',{'Altura_mm','Volumen_mL','Agua_rpm','Azucar_rpm','Glicerina_rpm'});
disp(resultados)
f=figure('Name','Volumen y desenganche','NumberTitle','off','Color','w',...
    'Position',[80 90 1080 600]);
ax=axes(f,'Position',[.105 .15 .85 .70],'FontSize',12,'Box','off',...
    'XColor',[.15 .22 .32],'YColor',[.15 .22 .32]);
hold(ax,'on')
ylim(ax,[2650 4250]); xlim(ax,[170 410])
patch(ax,[170 266 266 170],[2650 2650 4250 4250],[.95 .95 .96],...
    'EdgeColor','none','HandleVisibility','off')
grid(ax,'on')
ax.XTick=[189 225 266 300 330 360 387];
col=[.12 .23 .37;.68 .36 .04;.04 .47 .48];
for j=1:3
    plot(ax,V(1:2),ajuste(1:2,j),'--','LineWidth',2,'Color',col(j,:),...
        'HandleVisibility','off')
    plot(ax,V(2:4),ajuste(2:4,j),'LineWidth',2.6,'Color',col(j,:),...
        'DisplayName',fluidos(j))
end
plot(ax,V([2 4]),ajuste([2 4],1),'o','MarkerSize',9,'MarkerEdgeColor','w',...
    'MarkerFaceColor',col(1,:),'DisplayName','Calibración en agua')
plot(ax,V(3),ajuste(3,1),'o','MarkerSize',9,'LineWidth',2,'Color',col(1,:),...
    'MarkerFaceColor','w','HandleVisibility','off')
text(ax,V(3),ajuste(3,1)+115,sprintf('Agua a 70 mm   %.0f rpm',ajuste(3,1)),...
    'HorizontalAlignment','center','FontSize',12,'FontWeight','bold','Color',col(1,:))
plot(ax,V(1),original(1,3),'d','MarkerFaceColor','w','Color',col(3,:),...
    'LineWidth',2,'MarkerSize',8,'HandleVisibility','off')
text(ax,V(1)+6,3058,'3058  sin corrección','Color',col(3,:),'FontSize',11)
plot(ax,V(1),ajuste(1,3),'o','MarkerFaceColor',col(3,:),'Color',col(3,:),...
    'MarkerSize',6,'HandleVisibility','off')
plot(ax,V(1)*[1 1],[ajuste(1,3) 3380],':','Color',col(3,:),'HandleVisibility','off')
text(ax,V(1),3430,'3202 rpm en glicerina a 40 mm','Color',col(3,:),'FontSize',11)
plot(ax,V(1)*[1 1],[2900 3000],'-','LineWidth',6,'Color',[.7 .18 .26],...
    'HandleVisibility','off')
text(ax,V(1)+6,2930,'2900 a 3000  caída de carga','Color',[.7 .18 .26],'FontSize',11)
text(ax,218,4170,'Extrapolación','Color',[.32 .35 .41],'FontSize',12,...
    'HorizontalAlignment','center')
xlabel(ax,'Volumen de líquido [mL]'); ylabel(ax,'Umbral de desenganche [rpm]')
title(ax,'Efecto supuesto del volumen en una subida lenta','FontSize',17)
legend(ax,'Location','northoutside','Orientation','horizontal','Box','off')
if exportar
    exportgraphics(f,fullfile(fileparts(mfilename('fullpath')),'volumen_desenganche.png'),...
        'Resolution',150,'Padding',20)
end
end
