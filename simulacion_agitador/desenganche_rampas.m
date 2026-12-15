function [res, escalon, barrido] = desenganche_rampas(archivo, duracionFinal)
% s = desenganche_rampas([],8) simula solo 1200 rpm/s con 22 J2
% y mantiene 2800 rpm durante 8 s para estudiar la barra libre.
detalle = nargin == 2;
if detalle
    validateattributes(duracionFinal,{'numeric'},{'scalar','real','finite','positive'})
    assert(isempty(archivo) && nargout<=1,'Usar s = desenganche_rampas([],8)')
else
    duracionFinal = 1.5;
end
% DESENGANCHE_RAMPAS  Modelo no lineal con J2 geometrica y efectiva.
% Desde simulacion_agitador, regenerar los datos del informe con
% matlab -batch "desenganche_rampas('../tf_control_y_sistemas/informe/datos/rampas.dat')"
% [res, escalon, barrido] = desenganche_rampas() incluye las 18 rampas del informe.
% El PostLoadFcn inicializa parametros_modelo. Los cambios son solo en memoria.
mdl = 'modelado_agitador';
assert(~bdIsLoaded(mdl),'Ejecutar en una sesion nueva con el modelo cerrado.')
load_system(mdl)
cerrar = onCleanup(@() close_system(mdl,0));
set_param(mdl,'InitFcn','','SaveOutput','off','SaveTime','off')
par = @(nombre) evalin('base',nombre);
mec = [mdl '/Subsistema Mecanico'];
carga = [mdl '/b_fl step'];
b_exp = par('db_fl'); % B_agua - B_aire, medidos con 266 cm3 y en aire.
dt = par('dt_c');
rampas = [400 800 1200];
factores = [22 1];
if detalle
    rampas = 1200;
    factores = 22;
elseif nargout >= 3
    factores = [factores 18 20 24 30];
end
set_param([mec '/Integrator'],'InitialCondition','w_0')
set_param([mec '/Integrator1'],'InitialCondition','w_0')
set_param([mec '/Integrator2'],'InitialCondition','delta_eq')
set_param([mdl '/Subsistema Electrico/Integrator'],'InitialCondition','I_0')

% Consigna muestreada por el PI cada 2 ms.
ref = [mdl '/Stair Generator'];
pos = get_param(ref,'Position');
puertos = get_param(ref,'PortHandles');
dest = get_param(get_param(puertos.Outport,'Line'),'DstPortHandle');
delete_line(get_param(puertos.Outport,'Line'))
delete_block(ref)
add_block('simulink/Sources/From Workspace',ref,'Position',pos,...
    'VariableName','consigna','SampleTime','dt_c','Interpolate','on',...
    'OutputAfterFinalValue','Holding final value')
puertos = get_param(ref,'PortHandles');
add_line(mdl,puertos.Outport,dest)
for bloque = ["Angular Velocity"+newline+"Conversion","Radians"+newline+"to Degrees"]
    ph = get_param(mdl+"/"+bloque,'PortHandles');
    set_param(ph.Outport,'DataLogging','off')
end
ph = get_param(mec,'PortHandles');
nombres = {'rotor','barra','delta'};
for j = 1:3
    set_param(ph.Outport(j),'DataLogging','on','DataLoggingNameMode','Custom',...
        'DataLoggingName',nombres{j},'DataLoggingDecimateData','on','DataLoggingDecimation','90')
end

t0 = 6;
for i = 1:numel(factores)
    in = Simulink.SimulationInput(mdl);
    in = in.setBlockParameter([mec '/Gain1'],'Gain',sprintf('1/(%d*J2)',factores(i)),...
        carga,'Before',num2str(b_exp,17),carga,'After',num2str(b_exp,17));
    for j = 1:numel(rampas)
        a = rampas(j);
        tf = t0+1800/a+duracionFinal;
        t = (0:dt:tf)';
        entrada = [t 1000+min(1800,a*max(0,t-t0))];
        % Aproximar el duty de equilibrio hasta que el sensor acumule dos periodos.
        entrada(t<par('30*M_zc/(pares_polos*n_0)'),2) = par('d_0*u_max/Kp');
        in = in.setVariable('consigna',entrada);
        in = in.setModelParameter('StopTime',num2str(tf));
        fprintf('Simulando %d J2, %d rpm/s\n',factores(i),a)
        out = sim(in);
        w1 = out.logsout.get('rotor').Values;
        w2 = out.logsout.get('barra').Values;
        d = out.logsout.get('delta').Values;
        k = find(d.Time>=t0,1);
        s.t = d.Time(k:end)-t0;
        s.n1 = w1.Data(k:end)*30/pi;
        s.n2 = w2.Data(k:end)*30/pi;
        s.delta = rad2deg(d.Data(k:end));
        vuelta = find(abs(s.delta-s.delta(1))>=360,1);
        s.vuelta = NaN;
        if ~isempty(vuelta)
            s.vuelta = s.t(vuelta);
        end
        fprintf('Inicio %.2f %.2f %.2f, pico %.2f, vuelta %.4f, final %.2f %.2f\n',...
            s.n1(1),s.n2(1),s.delta(1),max(s.delta),s.vuelta,s.n1(end),s.n2(end))
        assert(abs(s.n1(1)-1000)<5 && abs(s.n2(1)-1000)<10 && abs(s.delta(1))<90,...
            'La barra debe partir acoplada a 1000 rpm.')
        s.factor = factores(i);
        s.rampa = a;
        barrido(i,j) = s; %#ok<AGROW>
    end
end
if detalle
    res = barrido;
    return
end
res = barrido(1:2,:);

% Escalon en lazo abierto con la carga original de 266 cm3.
elec = get_param([mdl '/Subsistema Electrico'],'PortHandles');
delete_line(get_param(elec.Inport(2),'Line'))
add_block('simulink/Sources/Step',[mdl '/Escalon duty'],'Time','0.1',...
    'Before','d_0','After','d_0+0.0491','SampleTime','dt_c')
add_line(mdl,'Escalon duty/1','Subsistema Electrico/2')
for i = 1:2
    in = Simulink.SimulationInput(mdl);
    in = in.setBlockParameter([mec '/Gain1'],'Gain',sprintf('1/(%d*J2)',factores(i)));
    in = in.setVariable('consigna',[0 1000;6 1000]);
    in = in.setModelParameter('StopTime','5.86');
    out = sim(in);
    w = out.logsout.get('rotor').Values;
    k = w.Time>=0.1;
    t = w.Time(k)-0.1;
    dn = (w.Data(k)-w.Data(1))*30/pi;
    t63 = t(find(dn>=(1-exp(-1))*dn(end),1));
    escalon(i) = struct('factor',factores(i),'t',t,'dn',dn,'t63',t63); %#ok<AGROW>
    fprintf('Escalon %d J2: incremento %.2f rpm, t63 %.4f s\n',factores(i),dn(end),t63)
end

if nargin > 0
    % Las figuras usan una muestra cada 10 ms. Los eventos se evalúan cada 0.5 ms.
    t_s = (0:0.01:6)';
    delta = nan(numel(t_s),3);
    for j = 1:3
        delta(:,j) = interp1(res(1,j).t,res(1,j).delta,t_s);
    end
    rapida = res(1,3);
    rotor = interp1(rapida.t,rapida.n1,t_s);
    barra = interp1(rapida.t,rapida.n2,t_s);
    dn22 = interp1(escalon(1).t,escalon(1).dn,t_s);
    dn1 = interp1(escalon(2).t,escalon(2).dn,t_s);
    datos = array2table(round([t_s delta rotor barra dn22 dn1],3),...
        'VariableNames',{'t_s','d400','d800','d1200','rotor1200','barra1200','dn22','dn1'});
    writetable(datos,archivo,'Delimiter',' ','FileType','text')
end
end
