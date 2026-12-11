function res = arranque_aceleraciones(guardar_dir)
%ARRANQUE_ACELERACIONES Simulacion de arranque desde 0 rpm y desenganche.
%   Evalua el rango de aceleraciones que mantienen enganchada la barra
%   agitadora (Tc = T_max * sin(delta)) al arrancar desde 0 rpm en 300 cm3
%   de agua (desenganche en regimen n_dec = 3550 rpm).
%
%   Genera tres analisis:
%     1) Modelo base (ec. 7, fluido cuasiestatico): barrido cinematico
%        w1(t) = alpha*t desde 0 rpm para obtener la frontera alpha_max(n_obj)
%        y trazas temporales justo antes y despues del desenganche.
%     2) Lazo cerrado desde 0 rpm a 2400 rpm (motor + PI discreto + zona
%        ciega + acople sin(delta)): comparacion entre el modelo base y la
%        variante con dinamica de giro del fluido (tau_fl * dw_fl/dt = gamma*w2 - w_fl)
%        ante escalon y rampas de 2000, 800 y 400 rpm/s.
%     3) Mapa de rampa maxima segura de consigna vs. velocidad objetivo
%        (con banda de sensibilidad en tau_fl) como guia para ensayos en banco.
%
%   Uso:
%     res = arranque_aceleraciones()
%     res = arranque_aceleraciones('ruta/para/png')  % tambien exporta PNGs

if nargin < 1
    guardar_dir = '';
end

% --- Parametros fisicos desde parametros_modelo.mlx ----------------------
evalin('base', 'parametros_modelo');
par = @(nombre) evalin('base', nombre);

p.V_dc     = par('V_dc');
p.V_puente = par('V_puente');
p.R_lazo   = par('R_lazo');
p.L_LL     = par('L_LL');
p.k_LL     = par('k_LL');
p.J1       = par('J1');
p.J2       = par('J2');
p.T_max    = par('T_max');         % 2.3e-3 N*m
p.Na       = par('Na');            % 1
p.T_C1     = par('T_C1');
p.T_C2     = par('T_C2');
p.w_0f     = par('w_0f');
p.b_1      = par('b_1');
p.b_2      = par('b_2');
p.Kp       = par('Kp');
p.Ki       = par('Ki');
p.dt_c     = par('dt_c');
p.u_min    = par('u_min');
p.u_max    = par('u_max');
p.n_ciego  = par('n_ciego');

% Referencia experimental para 300 cm3 de agua: desenganche en regimen a 3550 rpm
p.n_dec    = 3550;                 % [rpm]
p.w_dec    = p.n_dec * pi/30;      % [rad/s]

% Modelo base (fluido cuasiestatico lineal calibrado a n_dec = 3550 rpm)
p.b_fl_300 = (p.T_max - p.T_C2) / p.w_dec - p.b_2;

% Modelo con dinamica de giro del fluido (arrastre turbulento relativo)
%   T_fl = c_rel * (w2 - w_fl) * |w2 - w_fl|
%   tau_fl * dw_fl/dt = gamma * w2 - w_fl
% En regimen permanente w_fl = gamma*w2 y T_f(w_dec) = T_max.
p.gamma    = 0.45;                 % fraccion de giro del fluido en regimen
p.tau_fl   = 2.0;                  % [s] tiempo caracteristico de giro del fluido

% Techo de aceleracion del motor BLDC a d = 100 % desde reposo
i_max = min(2.0, (p.V_dc - p.V_puente) / p.R_lazo);
a_motor_max = ((p.k_LL * i_max - p.T_C1) / (p.J1 + p.J2)) * 30/pi; % [rpm/s]

fprintf('\n=== PARAMETROS DE ARRANQUE (300 cm3 agua, n_dec = %d rpm) ===\n', p.n_dec);
fprintf('T_max = %.2f mN.m | J1 = %.2e kg.m2 | J2 = %.2e kg.m2\n', ...
    1e3*p.T_max, p.J1, p.J2);
fprintf('f_r acople = %.1f Hz | T_max/J2 = %.0f rpm/s | techo motor ~ %.0f rpm/s\n', ...
    sqrt(p.T_max/p.J2)/(2*pi), (p.T_max/p.J2)*30/pi, a_motor_max);

% =========================================================================
%  1. BARRIDO CINEMATICO DEL ACOPLE (ec. 7 pura, fluido cuasiestatico)
% =========================================================================
n_grid = [600 1000 1500 2000 2400 2800 3000 3200 3350 3450 3500];
alpha_crit = nan(size(n_grid));

fprintf('\n--- 1. Frontera cinematica del acople (ec. 7, fluido cuasiestatico) ---\n');
for k = 1:numel(n_grid)
    alpha_crit(k) = buscar_alpha_crit_cinematico(p, n_grid(k));
    fprintf('  n_obj = %4d rpm -> alpha_max = %8.0f rpm/s\n', n_grid(k), alpha_crit(k));
end

% Trazas de ejemplo justo debajo y justo encima de alpha_max en n_obj = 3000 rpm
n_demo = 3000;
a_c_demo = buscar_alpha_crit_cinematico(p, n_demo);
tr_ok  = sim_cinematico(p, n_demo, 0.90 * a_c_demo);
tr_dec = sim_cinematico(p, n_demo, 1.10 * a_c_demo);

% =========================================================================
%  2. LAZO CERRADO DESDE 0 RPM A 2400 RPM (base vs. fluido con giro w_fl)
% =========================================================================
n_obj_2400 = 2400;
rampas_demo = [Inf, 2000, 800, 400];
etiquetas   = {'Escalon (sin rampa)', 'Rampa 2000 rpm/s', ...
               'Rampa 800 rpm/s', 'Rampa 400 rpm/s'};

base_step = sim_lazo_cerrado(p, n_obj_2400, Inf, false, p.gamma, p.tau_fl);
swirl_runs = cell(size(rampas_demo));

fprintf('\n--- 2. Arranque en lazo cerrado 0 -> %d rpm (PI Kp=%.1f, Ki=%.1f) ---\n', ...
    n_obj_2400, p.Kp, p.Ki);
fprintf('  [Modelo base, fluido cuasiestatico] Escalon: dec=%d, max|delta|=%.1f deg, n2_fin=%.0f rpm\n', ...
    base_step.dec, base_step.max_deg, base_step.n2(end));

for k = 1:numel(rampas_demo)
    swirl_runs{k} = sim_lazo_cerrado(p, n_obj_2400, rampas_demo(k), true, p.gamma, p.tau_fl);
    fprintf('  [Con giro fluido, gamma=%.2f, tau=%.1fs] %-20s -> dec=%d | max|delta|=%6.1f deg | n2_fin=%5.0f rpm\n', ...
        p.gamma, p.tau_fl, etiquetas{k}, swirl_runs{k}.dec, swirl_runs{k}.max_deg, swirl_runs{k}.n2(end));
end

% =========================================================================
%  3. MAPA DE RAMPA MAXIMA SEGURA EN LAZO CERRADO (guia para banco)
% =========================================================================
n_mapa   = [1600 1800 2000 2200 2400 2600 2800 3000 3200 3400];
taus_map = [1.5, 2.0, 2.5];
ramp_max = nan(numel(taus_map), numel(n_mapa));

fprintf('\n--- 3. Rampa maxima segura de consigna desde 0 rpm (gamma = %.2f) ---\n', p.gamma);
fprintf('  n_obj [rpm] | tau=1.5 s | tau=2.0 s | tau=2.5 s\n');
for j = 1:numel(n_mapa)
    for i = 1:numel(taus_map)
        ramp_max(i, j) = buscar_rampa_crit_lazo(p, n_mapa(j), p.gamma, taus_map(i));
    end
    fprintf('     %4d     |  %7s  |  %7s  |  %7s\n', n_mapa(j), ...
        fmt_rampa(ramp_max(1,j)), fmt_rampa(ramp_max(2,j)), fmt_rampa(ramp_max(3,j)));
end

% --- Empaquetar resultados -----------------------------------------------
res.p           = p;
res.a_motor_max = a_motor_max;
res.n_grid      = n_grid;
res.alpha_crit  = alpha_crit;
res.tr_ok       = tr_ok;
res.tr_dec      = tr_dec;
res.base_step   = base_step;
res.swirl_runs  = swirl_runs;
res.n_mapa      = n_mapa;
res.taus_map    = taus_map;
res.ramp_max    = ramp_max;

% =========================================================================
%  GRAFICAS
% =========================================================================
azul   = [0.122 0.227 0.373];
acento = [0.059 0.486 0.502];
rojo   = [0.698 0.227 0.282];
gris   = [0.373 0.420 0.478];
naranja = [0.850 0.450 0.120];

% --- Figura 1: Modelo base (ec. 7 pura) ----------------------------------
f1 = figure('Name', 'Arranque cinematico: acople Tc = Tmax*sin(delta)', ...
            'Position', [80 80 1060 440], 'Color', 'w');

subplot(1,2,1); hold on; grid on;
set(gca, 'YScale', 'log');
plot(n_grid, alpha_crit, 'o-', 'Color', azul, 'LineWidth', 1.8, ...
    'MarkerFaceColor', azul, 'DisplayName', '\alpha_{max} del acople (ec. 7)');
yline(a_motor_max, '--', 'Color', rojo, 'LineWidth', 1.4, ...
    'DisplayName', sprintf('Techo motor BLDC (~%.0f rpm/s)', a_motor_max));
xline(p.n_dec, ':', 'Color', gris, 'LineWidth', 1.2, ...
    'DisplayName', sprintf('n_{dec} = %d rpm (300 cm^3)', p.n_dec));
xlabel('Velocidad objetivo n_{obj} [rpm]');
ylabel('Aceleracion limite \alpha_{max} [rpm/s]');
title('Frontera cinematica del acople (fluido cuasiestatico)');
xlim([1800 3650]); ylim([3e3 2e5]);
legend('Location', 'southwest');

subplot(1,2,2); hold on; grid on;
plot(tr_ok.t*1e3, tr_ok.n1, '--', 'Color', gris, 'LineWidth', 1.1, ...
    'DisplayName', sprintf('Rotor n_1 (%.0f rpm/s)', 0.90*a_c_demo));
plot(tr_ok.t*1e3, tr_ok.n2, '-', 'Color', acento, 'LineWidth', 1.8, ...
    'DisplayName', sprintf('Barra n_2 enganchada (0.9 \\alpha_{max})'));
plot(tr_dec.t*1e3, tr_dec.n2, '-', 'Color', rojo, 'LineWidth', 1.8, ...
    'DisplayName', sprintf('Barra n_2 desenganchada (1.1 \\alpha_{max})'));
xlabel('t [ms]'); ylabel('Velocidad [rpm]');
title(sprintf('Arranque 0 \\rightarrow %d rpm (\\alpha_{max} \\approx %.0f rpm/s)', n_demo, a_c_demo));
xlim([0 250]); ylim([-600 3400]);
legend('Location', 'best');

% --- Figura 2: Lazo cerrado 0 -> 2400 rpm (base vs. giro del fluido) -----
f2 = figure('Name', 'Arranque en lazo cerrado 0 a 2400 rpm', ...
            'Position', [100 100 1000 600], 'Color', 'w');

cols = {rojo, naranja, acento, azul};
styles = {'-', '-.', '-', '--'};

subplot(2,1,1); hold on; grid on;
plot(base_step.t, base_step.n1, ':', 'Color', gris, 'LineWidth', 1.3, ...
    'DisplayName', 'Rotor n_1 (escalon)');
for k = 1:numel(rampas_demo)
    r = swirl_runs{k};
    estado = 'enganchada';
    if r.dec, estado = 'DESENGANCHADA'; end
    plot(r.t, r.n2, styles{k}, 'Color', cols{k}, 'LineWidth', 1.7, ...
        'DisplayName', sprintf('n_2: %s (%s)', etiquetas{k}, estado));
end
plot(base_step.t, base_step.n2, ':', 'Color', [0.2 0.2 0.2], 'LineWidth', 1.5, ...
    'DisplayName', 'n_2: Modelo base sin giro fluido (escalon)');
yline(n_obj_2400, '--', 'Color', [0.7 0.7 0.7], 'HandleVisibility', 'off');
ylabel('Velocidad [rpm]');
title(sprintf('Arranque 0 \\rightarrow %d rpm en lazo cerrado (300 cm^3 agua, \\gamma = %.2f, \\tau_{fl} = %.1f s)', ...
    n_obj_2400, p.gamma, p.tau_fl));
xlim([0 6.5]); ylim([-500 2800]);
legend('Location', 'northoutside', 'NumColumns', 2);

subplot(2,1,2); hold on; grid on;
for k = 1:numel(rampas_demo)
    r = swirl_runs{k};
    dl_plot = min(abs(r.delta_deg), 180);
    plot(r.t, dl_plot, styles{k}, 'Color', cols{k}, 'LineWidth', 1.7, ...
        'DisplayName', etiquetas{k});
end
plot(base_step.t, abs(base_step.delta_deg), ':', 'Color', [0.2 0.2 0.2], ...
    'LineWidth', 1.5, 'DisplayName', 'Modelo base (escalon)');
yline(90, '--', 'Color', rojo, 'LineWidth', 1.1, 'DisplayName', '\delta = 90^\circ (par maximo)');
xlabel('t [s]'); ylabel('|\delta| [deg] (acotado a 180^\circ)');
xlim([0 6.5]); ylim([0 190]);
legend('Location', 'east');

% --- Figura 3: Mapa de rampas seguras en lazo cerrado --------------------
f3 = figure('Name', 'Rampa maxima segura desde 0 rpm (guia de banco)', ...
            'Position', [120 120 820 440], 'Color', 'w');
hold on; grid on;

tau_cols = {acento, azul, rojo};
tau_mks  = {'s-', 'o-', 'd-'};
for i = 1:numel(taus_map)
    y_plot = ramp_max(i, :);
    % Marcar con marcador abierto donde incluso el escalon engancha (Inf -> tope grafico 6000)
    es_inf = isinf(y_plot);
    y_cap  = y_plot;
    y_cap(es_inf) = 6000;
    plot(n_mapa, y_cap, tau_mks{i}, 'Color', tau_cols{i}, 'LineWidth', 1.8, ...
        'MarkerFaceColor', tau_cols{i}, ...
        'DisplayName', sprintf('\\tau_{fl} = %.1f s (\\gamma = %.2f)', taus_map(i), p.gamma));
    if any(es_inf)
        plot(n_mapa(es_inf), y_cap(es_inf), 'o', 'Color', tau_cols{i}, ...
            'MarkerSize', 9, 'LineWidth', 1.5, 'HandleVisibility', 'off');
    end
end
yline(800, '--', 'Color', gris, 'LineWidth', 1.3, ...
    'DisplayName', 'Rampa usada en banco (800 rpm/s)');
xline(2400, ':', 'Color', gris, 'LineWidth', 1.1, ...
    'DisplayName', 'Prueba de referencia (2400 rpm)');
xlabel('Velocidad objetivo n_{obj} [rpm]');
ylabel('Rampa maxima segura [rpm/s]  (6000 = admite escalon)');
title('Rango seguro de rampas desde 0 rpm en 300 cm^3 de agua (n_{dec} = 3550 rpm)');
xlim([1550 3500]); ylim([0 6400]);
legend('Location', 'northeast');

if ~isempty(guardar_dir)
    if ~exist(guardar_dir, 'dir'), mkdir(guardar_dir); end
    exportgraphics(f1, fullfile(guardar_dir, 'fig1_cinematico_acople.png'), 'Resolution', 150);
    exportgraphics(f2, fullfile(guardar_dir, 'fig2_lazo_2400_fluido.png'), 'Resolution', 150);
    exportgraphics(f3, fullfile(guardar_dir, 'fig3_mapa_rampas_banco.png'), 'Resolution', 150);
end
end

% =========================================================================
%  FUNCIONES AUXILIARES
% =========================================================================
function a_crit = buscar_alpha_crit_cinematico(p, n_obj)
lo = 100;
hi = 300000;
if ~sim_cinematico(p, n_obj, hi).dec
    a_crit = Inf;
    return
end
for iter = 1:24
    mid = 0.5 * (lo + hi);
    if sim_cinematico(p, n_obj, mid).dec
        hi = mid;
    else
        lo = mid;
    end
end
a_crit = lo;
end

function out = sim_cinematico(p, n_obj, alpha_rpm_s)
% Integra ec. (7) imponiendo w1(t) = min(w_obj, alpha * t) desde reposo.
alpha = alpha_rpm_s * pi/30;
w_obj = n_obj * pi/30;
t_ramp = w_obj / alpha;
t_end  = t_ramp + 0.30;

opts = odeset('RelTol', 1e-6, 'AbsTol', 1e-8, 'MaxStep', 5e-4);
[t, Y] = ode45(@rhs, [0 t_end], [0; 0], opts);

w1 = min(w_obj, alpha * t);
w2 = Y(:, 1);
dl = Y(:, 2);

out.t         = t;
out.n1        = w1 * 30/pi;
out.n2        = w2 * 30/pi;
out.delta_deg = dl * 180/pi;
out.max_deg   = max(abs(out.delta_deg));
out.dec       = max(abs(dl)) > pi;

    function dy = rhs(tt, y)
        w1_t = min(w_obj, alpha * tt);
        w2_t = y(1);
        dl_t = y(2);
        Tc   = p.T_max * sin(p.Na * dl_t);
        Tf   = p.T_C2 * tanh(w2_t / p.w_0f) + (p.b_2 + p.b_fl_300) * w2_t;
        dy   = [(Tc - Tf) / p.J2; w1_t - w2_t];
    end
end

function r_crit = buscar_rampa_crit_lazo(p, n_obj, gamma, tau_fl)
% Verifica primero si el escalon puro (rampa = Inf) ya engancha
if ~sim_lazo_cerrado(p, n_obj, Inf, true, gamma, tau_fl, true).dec
    % Aunque el escalon no tiene sobrepaso por anti-windup, verificar rampa alta
    if ~sim_lazo_cerrado(p, n_obj, 5000, true, gamma, tau_fl, true).dec
        r_crit = Inf;
        return
    end
end
lo = 50;
hi = 5000;
if sim_lazo_cerrado(p, n_obj, lo, true, gamma, tau_fl, true).dec
    r_crit = 0;
    return
end
for iter = 1:14
    mid = 0.5 * (lo + hi);
    if sim_lazo_cerrado(p, n_obj, mid, true, gamma, tau_fl, true).dec
        hi = mid;
    else
        lo = mid;
    end
end
r_crit = lo;
end

function out = sim_lazo_cerrado(p, n_obj, ramp_rpm_s, con_swirl, gamma, tau_fl, parar_dec)
% Simula motor + acople sin(delta) + PI discreto (2 ms) + zona ciega (350 rpm).
% Estados: y = [i; w1; w2; delta; w_fl]
dt    = p.dt_c;
nsub  = 4;               % paso interno 500 us (RK4 estable para tau_e = 0.49 ms)
h     = dt / nsub;

if nargin < 7
    parar_dec = false;
end
t_min = 6.5;
if parar_dec, t_min = 4.0; end
if isinf(ramp_rpm_s)
    t_end = t_min;
else
    t_end = max(t_min, n_obj / ramp_rpm_s + 1.5);
end
N = ceil(t_end / dt);

c_rel = (p.T_max - p.T_C2 - p.b_2 * p.w_dec) / (((1 - gamma) * p.w_dec)^2);

t_arr  = (0:N)' * dt;
n1_arr = zeros(N+1, 1);
n2_arr = zeros(N+1, 1);
dl_arr = zeros(N+1, 1);
d_arr  = zeros(N+1, 1);

y = zeros(5, 1);
I_prev = 0;
e_prev = 0;
max_dl = 0;

for k = 1:N
    tk = (k - 1) * dt;
    if isinf(ramp_rpm_s)
        n_ref = n_obj;
    else
        n_ref = min(n_obj, ramp_rpm_s * tk);
    end

    n1_k = y(2) * 30/pi;
    if n1_k >= p.n_ciego
        n_med = n1_k;
    else
        n_med = 0;
    end

    e_k    = n_ref - n_med;
    P_k    = p.Kp * e_k;
    I_cand = I_prev + p.Ki * (dt/2) * (e_k + e_prev);
    I_k    = min(p.u_max - P_k, max(p.u_min - P_k, I_cand));
    u_k    = min(p.u_max, max(p.u_min, P_k + I_k));
    d_k    = u_k / p.u_max;

    I_prev = I_k;
    e_prev = e_k;

    for s = 1:nsub
        k1 = f_ode(y, d_k);
        k2 = f_ode(clip_i(y + 0.5*h*k1), d_k);
        k3 = f_ode(clip_i(y + 0.5*h*k2), d_k);
        k4 = f_ode(clip_i(y + h*k3), d_k);
        y  = clip_i(y + (h/6)*(k1 + 2*k2 + 2*k3 + k4));
        if abs(y(4)) > max_dl
            max_dl = abs(y(4));
        end
    end

    n1_arr(k+1) = y(2) * 30/pi;
    n2_arr(k+1) = y(3) * 30/pi;
    dl_arr(k+1) = y(4) * 180/pi;
    d_arr(k+1)  = d_k;

    if parar_dec && max_dl > pi
        t_arr  = t_arr(1:k+1);
        n1_arr = n1_arr(1:k+1);
        n2_arr = n2_arr(1:k+1);
        dl_arr = dl_arr(1:k+1);
        d_arr  = d_arr(1:k+1);
        break
    end
end

out.t         = t_arr;
out.n1        = n1_arr;
out.n2        = n2_arr;
out.delta_deg = dl_arr;
out.d         = d_arr;
out.max_deg   = max_dl * 180/pi;
out.dec       = max_dl > pi;

    function ys = clip_i(ys)
        if ys(1) < 0, ys(1) = 0; elseif ys(1) > 2.0, ys(1) = 2.0; end
    end

    function dy = f_ode(st, d_act)
        ii  = st(1);
        w1  = st(2);
        w2  = st(3);
        dl  = st(4);
        wfl = st(5);

        v  = d_act * p.V_dc - p.V_puente;
        di = (v - p.R_lazo * ii - p.k_LL * w1) / p.L_LL;
        if ii <= 0 && di < 0, di = 0; end

        Tc  = p.T_max * sin(p.Na * dl);
        Tf1 = p.T_C1 * tanh(w1 / p.w_0f) + p.b_1 * w1;
        if con_swirl
            wrel = w2 - wfl;
            Tf2  = p.T_C2 * tanh(w2 / p.w_0f) + p.b_2 * w2 + c_rel * wrel * abs(wrel);
            dwfl = (gamma * w2 - wfl) / tau_fl;
        else
            Tf2  = p.T_C2 * tanh(w2 / p.w_0f) + (p.b_2 + p.b_fl_300) * w2;
            dwfl = 0;
        end

        dw1 = (p.k_LL * ii - Tf1 - Tc) / p.J1;
        dw2 = (Tc - Tf2) / p.J2;
        dy  = [di; dw1; dw2; w1 - w2; dwfl];
    end
end

function s = fmt_rampa(val)
if isinf(val)
    s = 'escalon';
else
    s = sprintf('%5.0f', val);
end
end
