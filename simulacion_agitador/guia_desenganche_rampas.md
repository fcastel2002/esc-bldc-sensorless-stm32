# Cómo funciona `desenganche_rampas.m`

**La pregunta del ensayo** es por qué el motor llega a 2800 rpm en las tres rampas y la cápsula sólo lo sigue en dos. Para estudiarlo, [la función de MATLAB](desenganche_rampas.m) prepara las entradas, ejecuta [el modelo de Simulink](modelado_agitador.mdl) y analiza sus señales. Las ecuaciones del motor, el PI, el sensor y el acople están en el diagrama.

La comparación habitual hace ocho corridas. Para reproducir el barrido de la [tabla 6 del informe](../tf_control_y_sistemas/informe/informe_defensa.pdf#page=13), pedí la tercera salida. Así se ejecutan las 18 rampas y los dos escalones.

| Ensayo | Qué se impone | Qué se compara | Corridas |
|---|---|---|---|
| Rampa con 300 cm³ de agua | La consigna del PI sube de 1000 a 2800 rpm | Tres pendientes con dos o seis inercias | 6 o 18 |
| Escalón con 266 cm³ de agua | El ciclo de trabajo aumenta 4,91 puntos porcentuales | La rapidez de respuesta con ambas inercias | 2 |

Para seguir un caso de punta a punta, fijate en **`res(1,3)`**. Corresponde a la inercia efectiva y la rampa de 1200 rpm/s. En esa corrida el motor se aleja una vuelta completa de la cápsula.

## Probar una rampa con Play en Simulink

1. Abrí [`ensayo_rampas.slx`](ensayo_rampas.slx). Podés usarlo en una sesión nueva sin ejecutar el archivo de parámetros ni la función.
2. Hacé doble clic en el bloque amarillo **Aceleracion (rpm por s)**. En **Constant value** escribí `400`, `800` o `1200` y aceptá. El valor inicial es `800`.
3. Pulsá **Run (▶)**. El Scope **Resultados** se abre automáticamente. Si lo cerraste, hacé doble clic en el bloque para volver a verlo.
4. Arriba se superponen las velocidades del rotor y la barra. Abajo se ve el desfase en grados junto a la referencia de 90°. El eje vertical muestra hasta 180° para que puedas distinguir los transitorios. El ángulo sigue acumulándose aunque salga de escala.

**El reloj del Scope incluye los 6 s de estabilización.** En el informe se restan esos 6 s. Con 1200 rpm/s la rampa termina en el segundo 7,50 y la primera vuelta perdida ocurre en el 7,6835. Con 400 y 800 rpm/s la barra sigue al motor. La simulación dura 12 s, así que la rampa de 400 rpm/s termina a los 10,5 s. Si probás una pendiente inferior a 400 rpm/s, aumentá **Stop Time** a `6 + 1800/pendiente + 1.5` segundos, reemplazando `pendiente` por el valor elegido.

Dentro de **Consigna** se calcula la referencia con bloques de Simulink. **Agitador y PI** contiene una copia de la planta, el sensor virtual y el controlador de `modelado_agitador.mdl`. El bloque `Agitador y PI/Subsistema Mecanico/Gain1` aplica `1/(22*J2)`. Para las rampas de 300 cm³, `b_fl step` usa `B_agua-B_aire`, medido con 266 cm³. Los parámetros están guardados en el espacio de trabajo del modelo. Si modificás el modelo original o `parametros_modelo.mlx`, esta copia no se actualiza automáticamente.

## Cómo reproducir el barrido del informe

Desde `simulacion_agitador`, con `modelado_agitador` cerrado, pedí la tercera salida para ejecutar 18 rampas y dos escalones.

```matlab
[res, escalon, barrido] = desenganche_rampas();
factores = [barrido(:,1).factor]';
tiempos = reshape([barrido.vuelta],size(barrido));
picos = arrayfun(@(s) max(s.delta),barrido);
picos(isfinite(tiempos)) = NaN;
disp([factores picos tiempos])
coinciden = isnan(tiempos(:,1)) & isnan(tiempos(:,2)) & isfinite(tiempos(:,3));
assert(isequal(sort(factores(coinciden)),[20;22;24]))
```

Cada fila muestra el factor, tres picos en grados y tres tiempos en segundos. Cada grupo sigue el orden 400, 800 y 1200 rpm/s. Cuando se pierde una vuelta se informa el tiempo y se deja el pico en `NaN`. Si la barra permanece acoplada se informa el pico y se deja el tiempo en `NaN`. Las filas siguen el orden `[22 1 18 20 24 30]`. La comprobación identifica los factores que reproducen el banco. `res` conserva las primeras dos filas.

## Cómo ejecutar la función y ver qué está pasando

En MATLAB, ubicá la carpeta actual en `simulacion_agitador` y empezá con el modelo cerrado. Conviene usar una sesión nueva porque el archivo de parámetros escribe en el espacio de trabajo base y usa las figuras 1 y 2.

```matlab
[res, escalon] = desenganche_rampas();
```

Si querés ver el diagrama modificado **antes de simular**, poné un punto de interrupción en la línea 65, `out = sim(in);`. Para detenerte sólo en la rampa rápida con inercia efectiva, podés usar estos comandos **en lugar de** la llamada anterior.

```matlab
dbstop in desenganche_rampas at 65 if i==1 && j==3
[res, escalon] = desenganche_rampas();
```

Cuando MATLAB se detenga, ejecutá lo siguiente en la ventana de comandos.

```matlab
open_system(mdl)
open_system(mec)
disp(in.BlockParameters)
figure
plot(entrada(:,1),entrada(:,2))
xlabel('Tiempo de simulación [s]')
ylabel('Consigna [rpm]')
grid on
```

Vas a ver la fuente sustituida en el diagrama. **La ganancia temporal se consulta en `in.BlockParameters`**. Antes de `sim(in)`, el bloque todavía puede mostrar `1/J2`. Avanzá con F10 para ejecutar la corrida e inspeccioná `out.logsout`. Con `dbcont` completás la función. Para retirar ese punto de interrupción, usá `dbclear in desenganche_rampas at 65`.

> Los fragmentos numerados que siguen pertenecen a una misma función. Leelos en orden. Ejecutarlos sueltos en la consola saltearía el contexto local y podría dejar el diagrama modificado en memoria.

## A. Preparación del modelo

### 1. Entrada opcional y dos salidas

[Líneas 1–6](desenganche_rampas.m#L1-L6)

```matlab
function [res, escalon, barrido] = desenganche_rampas(archivo)
% DESENGANCHE_RAMPAS  Modelo no lineal con J2 geometrica y efectiva.
% Desde simulacion_agitador, regenerar los datos del informe con
% matlab -batch "desenganche_rampas('../tf_control_y_sistemas/informe/datos/rampas.dat')"
% [res, escalon, barrido] = desenganche_rampas() incluye las 18 rampas del informe.
% El PostLoadFcn inicializa parametros_modelo. Los cambios son solo en memoria.
```

Aunque solemos llamarlo *script*, la palabra `function` indica que tiene variables locales y devuelve dos resultados.

- `res` es una matriz de estructuras de 2 filas por 3 columnas. Cada elemento de la matriz se consulta con paréntesis, por ejemplo `res(1,3).delta`.
- `escalon` contiene las dos respuestas en lazo abierto. Por ejemplo, `escalon(2).t63` es el tiempo de respuesta con la inercia geométrica.
- `archivo` es la ruta de salida de la tabla del informe. Si la omitís, igual se ejecutan las ocho corridas. El comando con `matlab -batch` del comentario se ejecuta desde una terminal. Esa fue la forma usada para correr el modelo sin ventanas.

### 2. Cargar el diagrama y garantizar su cierre

[Líneas 7–12](desenganche_rampas.m#L7-L12)

```matlab
mdl = 'modelado_agitador';
assert(~bdIsLoaded(mdl),'Ejecutar en una sesion nueva con el modelo cerrado.')
load_system(mdl)
cerrar = onCleanup(@() close_system(mdl,0));
set_param(mdl,'InitFcn','','SaveOutput','off','SaveTime','off')
par = @(nombre) evalin('base',nombre);
```

1. `mdl` identifica el diagrama. `bdIsLoaded` pregunta si ya está cargado, aunque no tenga una ventana visible. El signo `~` invierte la respuesta. La comprobación protege cambios que pudieras tener abiertos.
2. `load_system` carga el modelo en memoria. Al cargarlo, su acción `PostLoadFcn` ejecuta [`parametros_modelo.mlx`](parametros_modelo.mlx).
3. `onCleanup` guarda una acción para cuando termine la función, incluso si falla una simulación. `close_system(mdl,0)` descarta los cambios al diagrama. Las variables creadas en el espacio base pueden permanecer.
4. `set_param` vacía `InitFcn` porque volvería a ejecutar el archivo de parámetros antes de cada corrida. También desactiva el guardado general de las salidas y el tiempo. Las señales seleccionadas se guardan por separado en `logsout`.
5. `par` es una función anónima. Por ejemplo, `par('T_max')` lee `T_max` en el espacio base. También puede evaluar una expresión completa, como hace más adelante para inicializar el PI.

### 3. Preparar la carga de 300 cm³

[Líneas 13–16](desenganche_rampas.m#L13-L16)

```matlab
mec = [mdl '/Subsistema Mecanico'];
carga = [mdl '/b_fl step'];
b_exp = par('db_fl'); % B_agua - B_aire, medidos con 266 cm3 y en aire.
dt = par('dt_c');
```

Los corchetes unen textos para formar rutas como `modelado_agitador/Subsistema Mecanico`. El bloque `b_fl step` determina el coeficiente viscoso del fluido. `dt` vale 0,002 s y corresponde al período del PI.

En [`parametros_modelo.mlx`](parametros_modelo.mlx) se calculan los coeficientes de rozamiento mecánico a partir de las ganancias del escalón en aire y en agua. Las ganancias expresadas en rpm por unidad de duty se multiplican por $\pi/30$ antes de aplicar

$
B=\frac{k V_{\mathrm{dc}}}{R_{\mathrm{lazo}}K}-\frac{k^2}{R_{\mathrm{lazo}}},\qquad
b_{\mathrm{exp}}=B_{\mathrm{agua}}-B_{\mathrm{aire}}\simeq 5{,}5343\times10^{-6}\ \mathrm{N\,m\,s/rad}.
$

La diferencia `db_fl` aísla el aporte del líquido. El rotor y la barra ya tienen sus propios términos de fricción. Se usa la misma diferencia en todo el barrido, suponiendo que la estimación con 266 cm³ sirve para aproximar los ensayos de 300 cm³.

### 4. Elegir los ensayos y fijar las condiciones iniciales

[Líneas 17–25](desenganche_rampas.m#L17-L25)

```matlab
rampas = [400 800 1200];
factores = [22 1];
if nargout >= 3
    factores = [factores 18 20 24 30];
end
set_param([mec '/Integrator'],'InitialCondition','w_0')
set_param([mec '/Integrator1'],'InitialCondition','w_0')
set_param([mec '/Integrator2'],'InitialCondition','delta_eq')
set_param([mdl '/Subsistema Electrico/Integrator'],'InitialCondition','I_0')
```

El orden de estos vectores determina cómo se leen los resultados.

| Inercia | 400 rpm/s | 800 rpm/s | 1200 rpm/s |
|---|---|---|---|
| $22J_2$ | `res(1,1)` | `res(1,2)` | `res(1,3)` |
| $J_2$ | `res(2,1)` | `res(2,2)` | `res(2,3)` |

Los integradores mecánicos arrancan con $\omega_1=\omega_2=\omega_0$ (1000 rpm) y $\delta=\delta_{\mathrm{eq}}$. El eléctrico arranca con $i=I_0$. Aunque ambas velocidades sean iguales, hace falta un ángulo de atraso para transmitir el par resistente.

`delta_eq` e `I_0` se calcularon con la carga nominal de 266 cm³. Los seis segundos iniciales permiten que el PI y el sensor se estabilicen antes de la rampa. Arrancar de cero introduciría otro ensayo, el salto hasta 1000 rpm, que ya puede soltar la barra con la inercia aumentada.

### 5. Recordar dónde estaba conectada la consigna

[Líneas 27–33](desenganche_rampas.m#L27-L33)

```matlab
% Consigna muestreada por el PI cada 2 ms.
ref = [mdl '/Stair Generator'];
pos = get_param(ref,'Position');
puertos = get_param(ref,'PortHandles');
dest = get_param(get_param(puertos.Outport,'Line'),'DstPortHandle');
delete_line(get_param(puertos.Outport,'Line'))
delete_block(ref)
```

`Position` guarda el rectángulo que ocupaba la fuente. `PortHandles` devuelve identificadores de sus puertos. La lectura anidada sigue la conexión desde `puertos.Outport` hasta el cable (`Line`) y de ahí al puerto de destino (`DstPortHandle`).

Sólo después de guardar el destino se quitan el cable y el generador de escalones. El resto de la cadena, incluido el muestreo antes del PI, queda en su lugar.

### 6. Conectar una rampa creada en MATLAB

[Líneas 34–38](desenganche_rampas.m#L34-L38)

```matlab
add_block('simulink/Sources/From Workspace',ref,'Position',pos,...
    'VariableName','consigna','SampleTime','dt_c','Interpolate','on',...
    'OutputAfterFinalValue','Holding final value')
puertos = get_param(ref,'PortHandles');
add_line(mdl,puertos.Outport,dest)
```

El bloque nuevo es de tipo `From Workspace`. Conserva la ruta `Stair Generator` porque se reutiliza `ref`. Esto explica por qué el nombre del bloque puede resultar confuso al inspeccionarlo.

Lee una matriz llamada `consigna`, muestrea cada `dt_c`, interpola entre los puntos y mantiene el último valor al finalizar los datos. Se consultan los puertos de nuevo porque pertenecen al bloque recién creado. `add_line` conecta su salida al destino anterior.

### 7. Elegir qué señales guardar

[Líneas 39–48](desenganche_rampas.m#L39-L48)

```matlab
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
```

El primer bucle desactiva el registro de dos conversiones de unidades. `newline` forma parte del nombre de esos bloques en el diagrama. El segundo bucle activa el registro directamente en las tres primeras salidas mecánicas. `nombres{j}` extrae el texto que se usará para recuperar cada señal.

| Puerto | Nombre en `logsout` | Magnitud | Unidad original |
|---|---|---|---|
| 1 | `rotor` | $\omega_1$, velocidad del motor | rad/s |
| 2 | `barra` | $\omega_2$, velocidad de la cápsula | rad/s |
| 3 | `delta` | $\theta_1-\theta_2$, ángulo acumulado | rad |

Hay cuatro intervalos de tiempo distintos. Conviene separarlos para entender la precisión de los resultados.

| Operación | Intervalo | De dónde sale |
|---|---:|---|
| Integración de Simulink | 5,56 µs | `ode4` con paso fijo `1/f_t`, donde `f_t = 180000` Hz |
| Registro de las señales mecánicas | 0,5 ms | Se conserva una muestra cada 90 pasos del solver |
| Actualización de la consigna y el PI | 2 ms | `dt_c` |
| Tabla para las figuras | 10 ms | Interpolación del último bloque de la función |

Guardar menos muestras reduce el tamaño de las trazas. El solver sigue integrando con el mismo paso.

## B. Las seis rampas en lazo cerrado

### 8. Aplicar la inercia efectiva sin cambiar el rotor

[Líneas 50–54](desenganche_rampas.m#L50-L54)

```matlab
t0 = 6;
for i = 1:numel(factores)
    in = Simulink.SimulationInput(mdl);
    in = in.setBlockParameter([mec '/Gain1'],'Gain',sprintf('1/(%d*J2)',factores(i)),...
        carga,'Before',num2str(b_exp,17),carga,'After',num2str(b_exp,17));
```

`t0` fija seis segundos de preparación. El índice `i` recorre dos factores por defecto o seis si se pidió `barrido`. Cada `Simulink.SimulationInput` agrupa ajustes que Simulink aplicará durante la corrida. Hay que conservar el objeto devuelto por `setBlockParameter`, de ahí la asignación `in = in...`.

El bloque `Gain1` del subsistema mecánico convierte el par neto de la cápsula en aceleración. `sprintf` sustituye `%d` por el entero de la fila actual. En la primera fila genera `1/(22*J2)` y en la segunda, `1/(1*J2)`. La ecuación implementada es

$$
\dot\omega_2=\frac{T_{\max}\sin\delta-T_f}{fJ_2},
\qquad \dot\delta=\omega_1-\omega_2,\qquad f\in\{22,1,18,20,24,30\}.
$$

Con el mismo par neto, multiplicar la inercia por 22 divide la aceleración instantánea por 22. Si el rotor se adelanta, $\delta$ aumenta. En el primer cuadrante eso aumenta el par, pero entre 90° y 180° el par disminuye al crecer el atraso. Ahí se entiende por qué importa el seno.

Con los parámetros del informe, 20, 22 y 24 veces la inercia geométrica reprodujeron los tres casos. Se eligió 22 como valor intermedio. Con $J_2=1{,}7\times10^{-7}\ \mathrm{kg\,m^2}$, el caso efectivo da $3{,}74\times10^{-6}\ \mathrm{kg\,m^2}$. La [sección 7.3 del informe](../tf_control_y_sistemas/informe/informe_v2.tex#L1072) explica la estimación. Al actuar sólo sobre `Gain1` se conserva $J_1$, que el archivo de parámetros calculó a partir de la inercia geométrica.

El bloque de carga es un escalón. Asignar `b_exp` tanto a `Before` como a `After` lo vuelve constante durante la corrida. `num2str(b_exp,17)` pasa el valor al bloque como texto con 17 cifras significativas.

### 9. Construir la consigna de 1000 a 2800 rpm

[Líneas 55–59](desenganche_rampas.m#L55-L59)

```matlab
    for j = 1:numel(rampas)
        a = rampas(j);
        tf = t0+1800/a+1.5;
        t = (0:dt:tf)';
        entrada = [t 1000+min(1800,a*max(0,t-t0))];
```

El índice `j` recorre las pendientes. `a` es la pendiente **pedida** en rpm/s. El PI y la planta determinan cuánto acelera realmente el rotor. No se impone su velocidad medida.

La diferencia entre las dos consignas es $2800-1000=1800$ rpm. Por eso el tiempo de subida es `1800/a`. En `(0:dt:tf)'` el apóstrofo transpone la secuencia para obtener una columna. La matriz `entrada` contiene el tiempo en la columna 1 y la consigna en la 2.

| Pendiente | Duración de la rampa | Tiempo total `tf` | Duración devuelta en `res` |
|---:|---:|---:|---:|
| 400 rpm/s | 4,50 s | 12,00 s | 6,00 s |
| 800 rpm/s | 2,25 s | 9,75 s | 3,75 s |
| 1200 rpm/s | 1,50 s | 9,00 s | 3,00 s |

Para leer la línea 59 de adentro hacia afuera, tomá `a = 1200` y `t = 6.5` s.

1. `max(0,t-t0)` da 0,5 s desde el inicio de la rampa. Antes de los 6 s daría cero.
2. `a*0.5` da un aumento de 600 rpm.
3. `min(1800,600)` deja pasar ese aumento y limita los posteriores a 1800 rpm.
4. Al sumar 1000, la consigna queda en **1600 rpm**. A los 7,5 s llega a 2800 rpm y se mantiene otros 1,5 s.

### 10. Evitar un tirón antes de que el sensor mida

[Líneas 60–63](desenganche_rampas.m#L60-L63)

```matlab
        % Aproximar el duty de equilibrio hasta que el sensor acumule dos periodos.
        entrada(t<par('30*M_zc/(pares_polos*n_0)'),2) = par('d_0*u_max/Kp');
        in = in.setVariable('consigna',entrada);
        in = in.setModelParameter('StopTime',num2str(tf));
```

La planta arranca girando, pero el sensor virtual todavía no ha registrado los cruces por cero necesarios para estimar la velocidad. Durante ese breve intervalo su lectura inicial es cero. Si el PI recibiera 1000 rpm de referencia, interpretaría un error de 1000 rpm.

Con `M_zc = 2`, `pares_polos = 2` y `n_0 = 1000`, el intervalo estimado es $30\cdot2/(2\cdot1000)=0{,}030$ s. El índice lógico `t<...` selecciona únicamente esas primeras filas. El `2` después de la coma selecciona la columna de consigna.

¿Cómo se elige la referencia inicial? Mientras la medición sea cero y el integrador aporte poco, $d\simeq K_p n_{\mathrm{ref}}/u_{\max}$. Para aproximar el duty de equilibrio $d_0$ se despeja $n_{\mathrm{ref}}\simeq d_0u_{\max}/K_p$. Es una ayuda de inicialización. Los 30 ms quedan dentro de los seis segundos de preparación.

`setVariable` entrega la matriz al bloque `From Workspace` con el nombre que espera. `setModelParameter` determina cuándo finaliza esta corrida.

### 11. Ejecutar Simulink y recuperar las tres señales

[Líneas 64–68](desenganche_rampas.m#L64-L68)

```matlab
        fprintf('Simulando %d J2, %d rpm/s\n',factores(i),a)
        out = sim(in);
        w1 = out.logsout.get('rotor').Values;
        w2 = out.logsout.get('barra').Values;
        d = out.logsout.get('delta').Values;
```

**`out = sim(in)` es la línea que resuelve el modelo.** `fprintf` sólo anuncia el caso en la consola. El código anterior había preparado la configuración. En este punto Simulink ejecuta el PI, el sensor virtual, el circuito eléctrico y la mecánica acoplada.

`out.logsout.get('rotor')` recupera la señal con el nombre asignado en el paso 7. `.Values` da la serie temporal. Por ejemplo, `w1.Time` contiene los instantes y `w1.Data` las velocidades angulares. La variable local `d` representa el desfase registrado. El ciclo de trabajo de equilibrio se llama `d_0`.

### 12. Cambiar el origen del tiempo y las unidades

[Líneas 69–73](desenganche_rampas.m#L69-L73)

```matlab
        k = find(d.Time>=t0,1);
        s.t = d.Time(k:end)-t0;
        s.n1 = w1.Data(k:end)*30/pi;
        s.n2 = w2.Data(k:end)*30/pi;
        s.delta = rad2deg(d.Data(k:end));
```

`find(...,1)` devuelve el primer índice que cumple la condición. `k:end` conserva desde ese índice hasta el final. Se aplica el mismo recorte a las tres señales, registradas con el mismo intervalo.

- El instante 6 s del modelo se convierte en 0 s de la gráfica.
- Multiplicar por $30/\pi$ convierte rad/s a rpm.
- `rad2deg` convierte radianes a grados y conserva las vueltas acumuladas.

En el caso rápido, a los 1,50 s de la gráfica la referencia ya alcanzó 2800 rpm. El rotor simulado está cerca de 2729 rpm y la barra cerca de 2684 rpm. La diferencia entre ambos todavía parece pequeña, pero el desfase acumulado ya ronda los 104°.

### 13. Detectar la primera vuelta relativa perdida

[Líneas 74–78](desenganche_rampas.m#L74-L78)

```matlab
        vuelta = find(abs(s.delta-s.delta(1))>=360,1);
        s.vuelta = NaN;
        if ~isempty(vuelta)
            s.vuelta = s.t(vuelta);
        end
```

Se estudia **cuánto cambió el ángulo desde el comienzo de la rampa**. Esto equivale a integrar la diferencia de velocidades desde ese instante.

$$
\delta(t)-\delta(0)=\int_0^t [\omega_1(u)-\omega_2(u)]\,du.
$$

`abs` permite detectar el deslizamiento en cualquiera de los dos sentidos. `vuelta` es el índice de la primera muestra donde la diferencia alcanza 360°. `s.vuelta` guarda su tiempo en segundos. Si `find` devuelve un vector vacío, queda `NaN`, que aquí significa que no se completó una vuelta relativa durante el intervalo simulado.

En `res(1,3)` el ángulo inicial fue aproximadamente 19,8°. Por eso, para esta subida, el umbral se alcanza alrededor de 379,8° acumulados.

| Tiempo desde el inicio de la rampa | Qué pasó en la simulación con $22J_2$ y 1200 rpm/s |
|---:|---|
| 1,4285 s | El desfase alcanzó los 90° del primer máximo de par. |
| 1,5000 s | La consigna llegó a 2800 rpm. El rotor seguía acelerando. |
| 1,6835 s | El rotor ganó una vuelta completa respecto de la barra. El informe redondea a 1,68 s. |

El cruce de 90° puede ser reversible. La vuelta completa es un criterio elegido para confirmar deslizamiento. El ensayo de banco confirmó que la barra se soltó, pero el CSV del motor no mide el instante de pérdida ni el ángulo de la barra.

### 14. Comprobar el inicio y guardar cada resultado

[Líneas 79–88](desenganche_rampas.m#L79-L88)

```matlab
        fprintf('Inicio %.2f %.2f %.2f, pico %.2f, vuelta %.4f, final %.2f %.2f\n',...
            s.n1(1),s.n2(1),s.delta(1),max(s.delta),s.vuelta,s.n1(end),s.n2(end))
        assert(abs(s.n1(1)-1000)<5 && abs(s.n2(1)-1000)<10 && abs(s.delta(1))<90,...
            'La barra debe partir acoplada a 1000 rpm.')
        s.factor = factores(i);
        s.rampa = a;
        barrido(i,j) = s; %#ok<AGROW>
    end
end
res = barrido(1:2,:);
```

La consola imprime las dos velocidades iniciales, el desfase inicial, el máximo de `delta`, el tiempo de la primera vuelta y las dos velocidades finales. Después de una pérdida de sincronismo, el ángulo puede seguir acumulando miles de grados. En ese caso tiene más sentido comparar `s.vuelta` que interpretar el máximo como si fuera un ángulo de equilibrio.

`assert` exige al inicio de la rampa un error menor que 5 rpm en el rotor, menor que 10 rpm en la barra y un desfase de módulo menor que 90°. Son tolerancias de la comprobación inicial. Si fallan, se interrumpe el barrido para evitar atribuirle a la rampa un problema que ya existía antes.

`barrido(i,j) = s` conserva la corrida antes de reutilizar `s`. El comentario `%#ok<AGROW>` silencia el aviso del analizador por agrandar la matriz dentro del bucle. Los dos `end` cierran primero el recorrido de las pendientes y luego el de las inercias.

## C. Los dos escalones en lazo abierto

### 15. Sustituir la salida del PI por un escalón de duty

[Líneas 90–95](desenganche_rampas.m#L90-L95)

```matlab
% Escalon en lazo abierto con la carga original de 266 cm3.
elec = get_param([mdl '/Subsistema Electrico'],'PortHandles');
delete_line(get_param(elec.Inport(2),'Line'))
add_block('simulink/Sources/Step',[mdl '/Escalon duty'],'Time','0.1',...
    'Before','d_0','After','d_0+0.0491','SampleTime','dt_c')
add_line(mdl,'Escalon duty/1','Subsistema Electrico/2')
```

Hasta acá el PI decidía qué ciclo de trabajo aplicar. Para comprobar si la inercia propuesta también explica la respuesta del motor a un cambio conocido de tensión media, se desconecta el cable del segundo puerto de entrada del subsistema eléctrico y se conecta un bloque `Step`.

El bloque mantiene `d_0` hasta 0,1 s y después aplica `d_0 + 0.0491`. Es un incremento de **4,91 puntos porcentuales**. Por ejemplo, en el banco el ciclo de trabajo pasó de 26,47 % a 31,38 %. La simulación parte de su propio equilibrio calculado. El PI sigue en el diagrama, pero su salida ya no gobierna el motor.

### 16. Volver a la carga de 266 cm³ y ejecutar los dos casos

[Líneas 96–102](desenganche_rampas.m#L96-L102)

```matlab
for i = 1:2
    in = Simulink.SimulationInput(mdl);
    in = in.setBlockParameter([mec '/Gain1'],'Gain',sprintf('1/(%d*J2)',factores(i)));
    in = in.setVariable('consigna',[0 1000;6 1000]);
    in = in.setModelParameter('StopTime','5.86');
    out = sim(in);
    w = out.logsout.get('rotor').Values;
```

Se crea un `SimulationInput` nuevo en cada iteración. Se vuelve a fijar la inercia y se deja el bloque `b_fl step` con sus valores nominales. El valor nominal coincide con `b_exp`. Sólo se repiten los escalones con los dos primeros factores, 22 y 1.

La fuente de referencia agregada en el paso 6 sigue necesitando una variable `consigna`. Se le dan dos puntos de 1000 rpm, aunque ahora el motor recibe el duty del escalón. De los 5,86 s simulados, 0,1 s son previos al salto y los otros 5,76 s corresponden a la respuesta.

### 17. Calcular cuánto tarda en alcanzar el 63,2 %

[Líneas 103–109](desenganche_rampas.m#L103-L109)

```matlab
    k = w.Time>=0.1;
    t = w.Time(k)-0.1;
    dn = (w.Data(k)-w.Data(1))*30/pi;
    t63 = t(find(dn>=(1-exp(-1))*dn(end),1));
    escalon(i) = struct('factor',factores(i),'t',t,'dn',dn,'t63',t63); %#ok<AGROW>
    fprintf('Escalon %d J2: incremento %.2f rpm, t63 %.4f s\n',factores(i),dn(end),t63)
end
```

Acá `k` es un vector lógico que selecciona todas las muestras desde el salto. En el paso 12 era un índice escalar. El código resta 0,1 s para que el tiempo comience en el escalón y resta `w.Data(1)` para expresar la velocidad como incremento respecto del valor inicial.

Para una respuesta ideal de primer orden, al transcurrir una constante de tiempo se alcanza $1-e^{-1}\simeq0{,}6321$ del cambio final. Con un incremento de 290 rpm, el cruce está cerca de 183 rpm por encima de la velocidad inicial. `dn(end)` aproxima el incremento final con la última muestra. `find` localiza el primer cruce.

| Salida | Inercia | Incremento final | `t63` simulado |
|---|---|---:|---:|
| `escalon(1)` | $22J_2$ | 289,72 rpm | 674,0 ms |
| `escalon(2)` | $J_2$ | 289,77 rpm | 604,5 ms |

En los dos ensayos de banco el primer cruce registrado fue a los 600 ms, con muestras cada 24 ms. El caso geométrico queda más cerca. Esto ayuda a entender por qué el informe limita el uso de $22J_2$ al estudio de las rampas. Además, el volumen de agua es distinto. El tiempo de primer cruce es una medida directa y puede diferir de una constante de tiempo estimada con un ajuste que incluye retardo.

## D. Exportación al informe

### 18. Llevar las curvas a una misma grilla de tiempo

[Líneas 111–118](desenganche_rampas.m#L111-L118)

```matlab
if nargin > 0
    % Las figuras usan una muestra cada 10 ms. Los eventos se evalúan cada 0.5 ms.
    t_s = (0:0.01:6)';
    delta = nan(numel(t_s),3);
    for j = 1:3
        delta(:,j) = interp1(res(1,j).t,res(1,j).delta,t_s);
    end
    rapida = res(1,3);
```

`nargin` cuenta los argumentos de entrada. Si llamaste a la función sin ruta, se omite toda la exportación. Si pasaste una ruta, `t_s` contiene 601 instantes desde 0 hasta 6 s, separados 10 ms. `nan` reserva una columna por rampa y `interp1` interpola linealmente cada serie sobre esos instantes.

La fila 1 de `res` corresponde a $22J_2$. La serie de 1200 rpm/s termina a los 3 s y la de 800 rpm/s a los 3,75 s. Fuera de esos intervalos quedan valores `NaN` porque no se extrapola. Acá `NaN` significa que la traza terminó, mientras que en `s.vuelta` indica que no se detectó una vuelta perdida.

### 19. Seleccionar las velocidades y los escalones para las figuras

[Líneas 119–122](desenganche_rampas.m#L119-L122)

```matlab
    rotor = interp1(rapida.t,rapida.n1,t_s);
    barra = interp1(rapida.t,rapida.n2,t_s);
    dn22 = interp1(escalon(1).t,escalon(1).dn,t_s);
    dn1 = interp1(escalon(2).t,escalon(2).dn,t_s);
```

`rapida` es `res(1,3)`. Sólo se exportan las velocidades del rotor y de la cápsula para esa corrida. Las dos últimas columnas contienen incrementos de velocidad de las pruebas de escalón. Comparten la columna de tiempo, pero cada ensayo tiene su propio origen.

| Columnas de [`rampas.dat`](../tf_control_y_sistemas/informe/datos/rampas.dat) | Contenido | Origen de `t_s` |
|---|---|---|
| `d400`, `d800`, `d1200` | Desfase en grados con $22J_2$ | Inicio de la rampa |
| `rotor1200`, `barra1200` | Velocidades en rpm con $22J_2$ | Inicio de la rampa |
| `dn22`, `dn1` | Incrementos de velocidad del rotor en rpm | Salto de duty |

### 20. Escribir la tabla y cerrar la función

[Líneas 123–127](desenganche_rampas.m#L123-L127)

```matlab
    datos = array2table(round([t_s delta rotor barra dn22 dn1],3),...
        'VariableNames',{'t_s','d400','d800','d1200','rotor1200','barra1200','dn22','dn1'});
    writetable(datos,archivo,'Delimiter',' ','FileType','text')
end
end
```

`array2table` asigna nombres a las ocho columnas, incluida `t_s`. Los datos exportados se redondean a tres decimales y `writetable` los separa con espacios. El primer `end` cierra la exportación condicional. El último termina la función y deja que `onCleanup` cierre el modelo sin guardar el diagrama modificado.

**Si cambiás los ensayos**, revisá también la exportación. Los nombres de las columnas presuponen exactamente las rampas `[400 800 1200]` y el orden `[22 1]`. La expresión `%d` de la ganancia está pensada para factores enteros. Escribir sobre `rampas.dat` reemplaza los datos de las figuras. Los números de la tabla y del texto del informe se actualizaron por separado.

## E. Comprobar los resultados en MATLAB

### Ver la rampa rápida sin ejecutar las ocho simulaciones

Este ejemplo sólo lee la tabla ya incluida en el proyecto. Desde `simulacion_agitador`, ejecutá lo siguiente.

```matlab
T = readtable('../tf_control_y_sistemas/informe/datos/rampas.dat', ...
    'FileType','text','Delimiter',' ');
figure
tiledlayout(2,1)
nexttile
plot(T.t_s, T.rotor1200, T.t_s, T.barra1200, '--', 'LineWidth',1.4)
xlim([0 3])
ylabel('Velocidad [rpm]')
legend('Rotor','Barra','Location','best')
grid on
nexttile
plot(T.t_s, [T.d400 T.d800 T.d1200], 'LineWidth',1.4)
ylim([0 180])
yline(90,':','Par máximo')
xlabel('Tiempo desde el comienzo de la rampa [s]')
ylabel('Desfase [grados]')
legend('400 rpm/s','800 rpm/s','1200 rpm/s','Location','northeast')
grid on
```

La curva rápida sale del eje inferior porque el ángulo sigue creciendo por encima de 180°. Ese límite sólo afecta al dibujo. La tabla de 10 ms no permite recuperar el instante exacto de 1,6835 s.

### Comprobar la vuelta perdida con la resolución original

Después de ejecutar `[res, escalon] = desenganche_rampas();`, podés comprobar la clasificación y los tiempos desde la ventana de comandos.

```matlab
tiempos = reshape([res.vuelta],size(res))
assert(isequal(isfinite(tiempos),logical([0 0 1; 0 0 0])))
s = res(1,3);
t90 = s.t(find(s.delta >= 90,1))
tVuelta = s.t(find(abs(s.delta-s.delta(1)) >= 360,1))
assert(t90 < tVuelta && tVuelta == s.vuelta)
t63_ms = 1000*[escalon.t63]
```

Con los parámetros del informe, sólo la fila 1, columna 3 tiene un tiempo finito. La primera comprobación expresa el resultado esperado de esos seis casos. Si cambiás la inercia o las rampas, la clasificación puede cambiar y esa comprobación dejará de ser aplicable.
