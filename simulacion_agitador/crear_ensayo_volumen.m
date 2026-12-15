function crear_ensayo_volumen()
% Regenera únicamente la demostración cuasiestática, sin tocar la planta.
m = 'ensayo_volumen';
assert(~bdIsLoaded(m),'Cierre ensayo_volumen antes de regenerarlo.')
load_system('simulink')
new_system(m)
cerrar = onCleanup(@() close_system(m,0));
set_param(m,'Solver','FixedStepDiscrete','FixedStep','1','StopTime','1',...
    'Location',[80 80 1210 690],'ReturnWorkspaceOutputs','on')
% A y B de la recta de agua a 266 mL, y exponente ajustado con azúcar.
offset = 0.4034076078345785 / 0.00070203227759713;
alpha = 0.06580305416276189;
formula = sprintf('%.12g+(u(1)-%.12g)/u(2)',offset,offset);
fuente('Altura mm','70',105)
fuente('Densidad relativa','1',270)
fuente('Viscosidad relativa','1',365)
bloque('User-Defined Functions/Fcn','Volumen mL',[215 105 340 145],...
    'Expr','u*4.7172977189')
bloque('User-Defined Functions/Fcn','Umbral agua rpm',[415 105 540 145],...
    'Expr','3900-300*(u-266)/121')
bloque('Signal Routing/Mux','Propiedades',[218 270 223 405],'Inputs','2')
bloque('User-Defined Functions/Fcn','Factor de carga',[285 310 455 365],...
    'Expr',sprintf('u(1)^%.12g*u(2)^%.12g',1-alpha,alpha))
bloque('Sources/Constant','Referencia fija rpm',[485 395 560 425],'Value','3900')
bloque('Signal Routing/Mux','Con volumen',[620 125 625 225],'Inputs','2')
bloque('Signal Routing/Mux','Original',[620 390 625 470],'Inputs','2')
bloque('User-Defined Functions/Fcn','Ajuste de volumen',[680 150 810 200],'Expr',formula)
bloque('User-Defined Functions/Fcn','Modelo original',[680 405 810 455],'Expr',formula)
visor('Volumen estimado mL',[385 25 515 60])
visor('Con volumen rpm',[885 155 1015 195])
visor('Sin corregir rpm',[885 410 1015 450])
bloque('Signal Routing/Mux','Resumen',[1050 210 1055 370],'Inputs','2')
bloque('Sinks/To Workspace','Registro',[1095 270 1170 310],...
    'VariableName','limites','SaveFormat','Array')
unir('Altura mm','Volumen mL',1)
unir('Volumen mL','Umbral agua rpm',1)
unir('Volumen mL','Volumen estimado mL',1)
unir('Densidad relativa','Propiedades',1)
unir('Viscosidad relativa','Propiedades',2)
unir('Propiedades','Factor de carga',1)
unir('Umbral agua rpm','Con volumen',1)
unir('Factor de carga','Con volumen',2)
unir('Referencia fija rpm','Original',1)
unir('Factor de carga','Original',2)
unir('Con volumen','Ajuste de volumen',1)
unir('Original','Modelo original',1)
unir('Ajuste de volumen','Con volumen rpm',1)
unir('Modelo original','Sin corregir rpm',1)
unir('Ajuste de volumen','Resumen',1)
unir('Modelo original','Resumen',2)
unir('Resumen','Registro',1)
nota(36,22,sprintf('SUBIDA LENTA   |   Vaso de diámetro 77,5 mm\nEditar los bloques amarillos y pulsar Run.'))
nota(32,475,sprintf(['Densidad y viscosidad relativas al agua a 20 °C\n' ...
    'Agua   1 y 1       Azúcar 39 %%   1.173 y 5.7       Glicerina 60 %%   1153.8/998.2 y 10.8/1.002']))
nota(670,32,sprintf('Hipótesis lineal ajustada con agua de 266 a 387 mL.\nFuera de ese rango se extrapola.'))
nota(680,305,sprintf('Referencia fija de 266 mL.\nLa altura no interviene en este cálculo.'))
set_param(m,'ZoomFactor','85')
save_system(m,fullfile(fileparts(mfilename('fullpath')),[m '.slx']))
    function bloque(tipo,nombre,pos,varargin)
        add_block(['simulink/' tipo],[m '/' nombre],'Position',pos,varargin{:});
    end
    function fuente(nombre,valor,y)
        bloque('Sources/Constant',nombre,[55 y 145 y+40],...
            'Value',valor,'BackgroundColor','yellow')
    end
    function visor(nombre,pos)
        bloque('Sinks/Display',nombre,pos,'BackgroundColor','lightBlue')
    end
    function unir(origen,destino,i)
        add_line(m,[origen '/1'],[destino '/' num2str(i)],'autorouting','on');
    end
    function nota(x,y,txt)
        a=Simulink.Annotation(m,txt);
        a.Position=[x y];
    end
end
