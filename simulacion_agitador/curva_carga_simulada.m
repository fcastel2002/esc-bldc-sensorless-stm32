function res = curva_carga_simulada()
%CURVA_CARGA_SIMULADA Curva de carga del modelo no lineal contra la del banco.
%   Repite en modelado_agitador.slx el barrido en escalera del banco (informe,
%   apartado 5.4): el PI lleva la velocidad a cada escalon, se deja asentar y
%   se promedian velocidad, ciclo de trabajo y corriente en una ventana final.
%   Grafica la tension media d*V_dc simulada junto con la medida y con el
%   regimen que dan las ecuaciones del modelo sin simular. Si la simulacion no
%   cae sobre esa ultima curva, el error esta en el cableado del .slx, no en la
%   planta. Tambien grafica la ganancia estatica de cada tramo, dn/dd, que en
%   el modelo es la misma K del escalon.
%
%   Es una funcion y no un script porque el InitFcn del .slx corre
%   parametros_modelo en el workspace base antes de cada simulacion, y ese
%   script define t, T, y, archivo, carpeta...: pisaria las variables propias.
%
%   El .slx en disco no cambia. La consigna y la b_fl de cada escenario se
%   aplican solo durante la simulacion (Simulink.SimulationInput). Tres senales
%   quedan marcadas para registro en memoria; si guardas el modelo, quedan.
%
%   El modelo usa paso fijo 1/f_t (5,6 us): los dos barridos suman unos 70 s
%   de simulacion y pueden tardar varios minutos.
%
%   res = curva_carga_simulada() devuelve un struct por escenario (aire, agua).

mdl = 'modelado_agitador';
evalin('base', 'parametros_modelo');     % parametros en el workspace base
load_system(mdl);
par = @(nombre) evalin('base', nombre);

carpeta = fullfile(fileparts(mfilename('fullpath')), 'curvas_experimentales');

% Tiempos del barrido del banco (settle_ms y window_ms del barrido de la GUI)
t_arranque = 3.0;    % [s] extra en el primer escalon: el modelo arranca en reposo
t_asent    = 1.5;    % [s] asentamiento despues de cada cambio de consigna
t_ventana  = 2.0;    % [s] ventana de promedio al final de cada escalon

escenarios = struct( ...
    'nombre',    {'aire', 'agua'}, ...
    'b_fl',      {par('b_fl_0'), par('b_fl_0') + par('db_fl')}, ...
    'n_ref',     {1000:250:2000, [1000:250:3750 3900]}, ...
    'archivo',   {'curva-aire.csv', 'curva-agua-266-cm3-escalera.csv'}, ...
    'K_escalon', {par('K_aire')*30/pi, par('K_agua')*30/pi});

% Senales registradas, por el nombre de su linea en el .slx. Las continuas se
% diezman (el solver da un punto cada 5,6 us); duty_u ya es discreta (dt_c).
registro = {'PI discreto',          'duty_u',        '1'
            'Gain1',                'rpm_nonlinear', '90'
            'Subsistema Electrico', 'I',             '90'};
for k = 1:size(registro, 1)
    ph = get_param([mdl '/' registro{k,1}], 'PortHandles');
    set_param(ph.Outport(1), 'DataLogging', 'on', ...
        'DataLoggingDecimateData', 'on', 'DataLoggingDecimation', registro{k,3});
end

% Constantes del modelo para el regimen teorico
R     = par('R');     k_e = par('k_e');   k_t = par('k_t');
T_C   = par('T_C1') + par('T_C2');       w_0f = par('w_0f');
B_mec = par('b_1') + par('b_2');         c_fl = par('c_fl');
V_dc  = par('V_dc');

% Caida del puente: V_puente si parametros_modelo la define, si no 0
V_puente = 0;
if evalin('base', 'exist(''V_puente'', ''var'')')
    V_puente = par('V_puente');
end

res = struct([]);
for e = 1:numel(escenarios)
    esc = escenarios(e);
    N = numel(esc.n_ref);
    t_fin    = t_arranque + (1:N) * (t_asent + t_ventana);   % fin de cada escalon
    t_cambio = [0, t_fin(1:end-1)];                          % inicio de cada escalon

    % setBlockParameter recibe ternas (bloque, parametro, valor)
    escalera = [mdl '/Stair Generator'];
    carga    = [mdl '/b_fl step'];
    in = Simulink.SimulationInput(mdl);
    in = in.setBlockParameter(escalera, 'TimeInput',      mat2str(t_cambio), ...
                              escalera, 'AmplitudeInput', mat2str(esc.n_ref), ...
                              carga,    'Before',         num2str(esc.b_fl, 16), ...
                              carga,    'After',          num2str(esc.b_fl, 16));
    in = in.setModelParameter('StopTime', num2str(t_fin(end)));

    fprintf('Simulando %s: %d escalones, %.1f s de simulacion...\n', ...
        esc.nombre, N, t_fin(end));
    out = sim(in);

    n_ts = out.logsout.getElement('rpm_nonlinear').Values;
    d_ts = out.logsout.getElement('duty_u').Values;
    i_ts = out.logsout.getElement('I').Values;

    sim_n = nan(N, 1);  sim_d = sim_n;  sim_i = sim_n;  asentado = false(N, 1);
    for k = 1:N
        [sim_n(k), asentado(k)] = promedio_en_regimen(n_ts, t_fin(k), t_ventana);
        sim_d(k) = promedio_en_regimen(d_ts, t_fin(k), t_ventana);
        sim_i(k) = promedio_en_regimen(i_ts, t_fin(k), t_ventana);
    end

    % Curva medida: tension media aplicada, como en la figura del informe
    M = readtable(fullfile(carpeta, esc.archivo));
    med_n = M.rpm_mean;
    med_d = M.duty_pct / 100;

    % Regimen de las ecuaciones del .slx: k_t*i = par resistente y
    % d*V_dc = 2R*i + 2k_e*w + V_puente
    teo_n = linspace(esc.n_ref(1), esc.n_ref(end), 100)';
    w     = teo_n * pi/30;
    T_r   = T_C*tanh(w/w_0f) + (B_mec + esc.b_fl)*w + c_fl*w.*abs(w);

    res(e).nombre    = esc.nombre;
    res(e).sim_n     = sim_n;
    res(e).sim_d     = sim_d;
    res(e).sim_i     = sim_i;
    res(e).sim_Vm    = sim_d * V_dc;
    res(e).asentado  = asentado;
    res(e).med_n     = med_n;
    res(e).med_d     = med_d;
    res(e).med_Vm    = med_d .* M.bus_v;
    res(e).teo_n     = teo_n;
    res(e).teo_Vm    = 2*R*T_r/k_t + 2*k_e*w + V_puente;
    res(e).K_escalon = esc.K_escalon;

    fprintf('\n%s\n   n [rpm]  Vm sim [V]  Vm banco [V]  diferencia [V]\n', esc.nombre);
    % Las consignas son las mismas que en el banco: en los extremos solo se
    % extrapola una fraccion de rpm (con agua, 1000,7 simulado contra 1001 medido)
    Vm_banco = interp1(med_n, res(e).med_Vm, sim_n, 'linear', 'extrap');
    for k = 1:N
        aviso = '';
        if ~asentado(k), aviso = '  <- sin asentar'; end
        fprintf('%9.0f %11.3f %13.3f %15.3f%s\n', sim_n(k), res(e).sim_Vm(k), ...
            Vm_banco(k), Vm_banco(k) - res(e).sim_Vm(k), aviso);
    end
end

graficar(res);
end

function graficar(res)
colores = lines(numel(res));

figure('Name', 'Curva de carga: modelo y banco'); hold on; grid on
for e = 1:numel(res)
    c = colores(e, :);
    plot(res(e).med_n, res(e).med_Vm, 'o-', 'Color', c, ...
        'DisplayName', ['banco, ' res(e).nombre]);
    plot(res(e).sim_n, res(e).sim_Vm, 's', 'Color', c, 'MarkerFaceColor', c, ...
        'DisplayName', ['simulado, ' res(e).nombre]);
    plot(res(e).teo_n, res(e).teo_Vm, '--', 'Color', c, ...
        'DisplayName', ['ecuaciones, ' res(e).nombre]);
end
xlabel('n [rpm]'); ylabel('d \cdot V_{dc} [V]');
legend('Location', 'northwest');
title('Tension media aplicada en regimen');

% Ganancia estatica de cada tramo: dn/dd = V_bus / pendiente de d*V_bus
figure('Name', 'Ganancia estatica por tramo'); hold on; grid on
for e = 1:numel(res)
    c = colores(e, :);
    [n_med, K_med] = ganancia_por_tramo(res(e).med_n, res(e).med_d);
    [n_sim, K_sim] = ganancia_por_tramo(res(e).sim_n, res(e).sim_d);
    plot(n_med, K_med, 'o-', 'Color', c, 'DisplayName', ['banco, ' res(e).nombre]);
    plot(n_sim, K_sim, 's', 'Color', c, 'MarkerFaceColor', c, ...
        'DisplayName', ['simulado, ' res(e).nombre]);
    yline(res(e).K_escalon, ':', 'Color', c, ...
        'DisplayName', ['K del escalon, ' res(e).nombre]);
end
xlabel('n [rpm]'); ylabel('K [rpm por unidad de ciclo de trabajo]');
legend('Location', 'best');
title('Ganancia estatica entre escalones consecutivos');
end

function [n_medio, K] = ganancia_por_tramo(n, d)
n_medio = (n(1:end-1) + n(2:end)) / 2;
K = diff(n) ./ diff(d);
end

function [media, asentado] = promedio_en_regimen(ts, t_fin, t_ventana)
%PROMEDIO_EN_REGIMEN Promedio de una senal registrada al final de un escalon.
%   ts es un timeseries (ts.Time, ts.Data). La ventana es
%   [t_fin - t_ventana, t_fin). Devuelve el promedio y si la senal ya estaba
%   asentada en esa ventana.

tol_deriva = 2;     % [rpm] menos del 1 % de un escalon de 250 rpm

valores    = squeeze(ts.Data);                       % columna, aunque venga 1x1xN
en_ventana = ts.Time >= t_fin - t_ventana & ts.Time < t_fin;
valores    = valores(en_ventana);                    % solo las muestras de la ventana
media      = mean(valores);

% Asentado: la segunda mitad de la ventana no se aparta de la primera.
% Solo tiene sentido para la velocidad (la tolerancia esta en rpm).
mitad    = floor(numel(valores) / 2);
deriva   = mean(valores(mitad+1:end)) - mean(valores(1:mitad));
asentado = abs(deriva) < tol_deriva;
end
