function resumen = Estadisticas_RRT(nEjecuciones)
% ESTADISTICAS_RRT Campana reproducible del RRT del proyecto (solo MATLAB).
%   Estadisticas_RRT()     ejecuta 100 rutas de ida y 100 de regreso.
%   Estadisticas_RRT(N)    ejecuta N de cada sentido.
%
%   Usa exactamente RRT_Simple.m, el mapa entorno_realtime.mat y los
%   parametros de Configuracion.m (incluida la prueba de 140 mm). Solo
%   cambia la semilla base: 1, 2, ..., N. No abre conexion con el robot.
%   La semilla efectiva es semilla_base + id del mapa + fase, igual que en
%   RRT_Simple.m; con semilla_base = 19 se repite la configuracion usada en
%   las pruebas fisicas.
%
%   Resultados en la carpeta resultados_estadisticas/:
%     resultados_individuales.csv / .mat  (una fila por ejecucion)
%     resumen.csv                         (media, desviacion, mediana, min, max)
%     fig_*.png                           (histogramas y comparacion)

if nargin < 1, nEjecuciones = 100; end
carpeta = fileparts(mfilename('fullpath'));
addpath(carpeta, '-begin');
salida = fullfile(carpeta, 'resultados_estadisticas');
if ~exist(salida, 'dir'), mkdir(salida); end

% Mismos parametros que Comunicacion('planificar'), sin conexion.
p = Comunicacion('parametros');
e = RRT_Reactivo('cargar', fullfile(carpeta, 'entorno_realtime.mat'), p);
fprintf('Mapa: inicio [%g %g %g] mm, meta [%g %g %g] mm, id %g.\n', ...
    e.inicio, e.meta, e.id);

% Calentamiento: la primera llamada incluye la compilacion JIT de MATLAB.
% No se guarda en los resultados.
evalc('RRT_Simple(e, e.inicio, e.meta, 1, 0, false);');

semillas = (1:nEjecuciones).';
sentidos = {'ida', 'regreso'};
filas = cell(2 * nEjecuciones, 1);
k = 0;
for f = 1:2
    if f == 1, a = e.inicio; b = e.meta; else, a = e.meta; b = e.inicio; end
    for s = semillas.'
        e.planificador.configuracion.semilla = s;
        r = struct('sentido', sentidos{f}, 'fase', f, 'semilla_base', s, ...
            'semilla_efectiva', s + double(e.id) + f, 'exito', false, ...
            'iteraciones', NaN, 'nodos', NaN, 'puntos', NaN, ...
            'longitud_mm', NaN, 'tiempo_ms', NaN, 'mensaje', "");
        try
            % evalc oculta la linea que imprime RRT_Simple en cada corrida.
            [~, ruta, det] = evalc('RRT_Simple(e, a, b, f, 0, false)');
            r.exito = true;
            r.iteraciones = det.iteraciones;
            r.nodos = det.nodos;
            r.puntos = size(ruta, 1) - 1;
            r.longitud_mm = sum(vecnorm(diff(ruta), 2, 2));
            r.tiempo_ms = 1000 * det.segundos;
        catch err
            r.mensaje = string(err.message);
        end
        k = k + 1; filas{k} = r;
    end
end
T = struct2table([filas{:}].');
T.sentido = categorical(T.sentido);

% Resumen por sentido (solo ejecuciones exitosas para las metricas).
variables = {'iteraciones', 'nodos', 'puntos', 'longitud_mm', 'tiempo_ms'};
R = table();
for f = 1:2
    sub = T(T.fase == f, :);
    ok = sub(sub.exito, :);
    for v = variables
        x = ok.(v{1});
        fila = table(string(sentidos{f}), string(v{1}), height(sub), ...
            100 * mean(sub.exito), mean(x), std(x), median(x), min(x), max(x), ...
            'VariableNames', {'sentido', 'variable', 'n', 'exito_pct', ...
            'media', 'desviacion', 'mediana', 'minimo', 'maximo'});
        R = [R; fila]; %#ok<AGROW>
    end
end

recta_mm = norm(e.meta - e.inicio);
info = struct('fecha', datestr(now, 'yyyy-mm-dd HH:MM'), ...
    'version_matlab', version, 'n_por_sentido', nEjecuciones, ...
    'semillas_base', semillas, 'distancia_recta_mm', recta_mm, ...
    'configuracion', e.planificador.configuracion, ...
    'inicio_mm', e.inicio, 'meta_mm', e.meta);
writetable(T, fullfile(salida, 'resultados_individuales.csv'));
writetable(R, fullfile(salida, 'resumen.csv'));
save(fullfile(salida, 'resultados_individuales.mat'), 'T', 'R', 'info');

% Comprobacion con la prueba fisica (semilla base 19).
for f = 1:2
    q = T(T.fase == f & T.semilla_base == 19, :);
    if ~isempty(q) && q.exito
        fprintf('Semilla 19, %s: %d iteraciones, %d nodos, %d puntos.\n', ...
            sentidos{f}, q.iteraciones, q.nodos, q.puntos);
    end
end
fprintf('MATLAB %s | distancia recta inicio-meta: %.1f mm\n', version, recta_mm);
disp(R);

% Figuras.
titulos = {'Iteraciones', 'Longitud del camino (mm)', 'Tiempo de planificación (ms)', 'Puntos enviados'};
campos = {'iteraciones', 'longitud_mm', 'tiempo_ms', 'puntos'};
for i = 1:numel(campos)
    fig = figure('Color', 'w', 'Position', [100 100 900 360]);
    for f = 1:2
        subplot(1, 2, f);
        x = T.(campos{i})(T.fase == f & T.exito);
        histogram(x, 15, 'FaceColor', [0.12 0.31 0.47]);
        hold on; xline(median(x), 'r-', 'LineWidth', 1.5);
        title(sprintf('%s (%s, n = %d)', titulos{i}, sentidos{f}, numel(x)));
        xlabel(titulos{i}); ylabel('Ejecuciones'); grid on;
        legend({'frecuencia', 'mediana'}, 'Location', 'best');
    end
    guardarFigura(fig, fullfile(salida, ['fig_' campos{i} '.png']));
end

fig = figure('Color', 'w', 'Position', [100 100 600 450]);
hold on; grid on;
col = [0.12 0.31 0.47; 0.75 0.44 0.14];
for f = 1:2
    m = T.fase == f & T.exito;
    scatter(T.iteraciones(m), T.longitud_mm(m), 25, col(f, :), 'filled');
end
yline(recta_mm, 'k--', 'recta (atraviesa el obstáculo)');
xlabel('Iteraciones'); ylabel('Longitud del camino (mm)');
legend({'ida', 'regreso'}, 'Location', 'best');
title(sprintf('RRT simple: %d semillas por sentido', nEjecuciones));
guardarFigura(fig, fullfile(salida, 'fig_iteraciones_vs_longitud.png'));

resumen = R;
fprintf('Resultados guardados en %s\n', salida);
end

function guardarFigura(fig, archivo)
if exist('exportgraphics', 'file')
    exportgraphics(fig, archivo, 'Resolution', 200);
else
    saveas(fig, archivo);
end
end
