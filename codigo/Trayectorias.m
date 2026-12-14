%% Final Automación Industrial 22.90 - Parte 2: trayectorias sin choques
% Simulación, no usa el robot. Reposo, esquivar un obstáculo, plan de pick
% and place de una escena de ejemplo, trayectoria en el tiempo y prueba con
% muchas escenas al azar y con otros objetos.

clear; clc; close all;
cd(fileparts(mfilename('fullpath')));
fp = funcionesPropias();
cfg = fp.config_tarea();
carpeta_fig = fullfile(pwd, 'figuras');
if ~isfolder(carpeta_fig), mkdir(carpeta_fig); end

%% 1) Pose de reposo
[ok, holg] = fp.chequear_colision(cfg, cfg.q_reposo);
T = fp.fk_e6(cfg.robot, cfg.q_reposo);
fprintf('Reposo: joint = {%s}\n', strjoin(compose('%g', cfg.q_reposo), ','));
fprintf('  punta en (%.0f, %.0f, %.0f) mm, libre de choques: %d (holgura %.0f mm)\n\n', T(1:3, 4), ok, holg);

%% 2) De un punto a otro esquivando un obstáculo
torre = [300 0 0 50 50 150 0];
ini = [300 -120 40]; fin = [300 120 40];
q_ini = fp.ik_e6(cfg.robot, ini, 0, cfg.q_reposo);
q_ini = q_ini(1, :);
mov = fp.planificar_movimiento(cfg, q_ini, fin, 0, torre);
tr_mov = fp.trayectoria(cfg, mov);
h_mov = fp.verificar_trayectoria(cfg, mov, tr_mov);
fprintf('Recta articular directa libre: %d\n', mov.directo_libre);
for k = 1:numel(mov.tramos), fprintf('  %s  %s\n', mov.tramos(k).tipo, mov.tramos(k).texto); end
fprintf('  duración %.2f s, holgura mínima %.1f mm\n\n', tr_mov.t(end), min(h_mov));

q_fin = mov.tramos(end).q1;
Pd = zeros(60, 3); hd = zeros(60, 1);
for i = 1:60
    qi = q_ini + (i - 1) / 59 * (q_fin - q_ini);
    Ti = fp.fk_e6(cfg.robot, qi); Pd(i, :) = Ti(1:3, 4)';
    [~, hd(i)] = fp.chequear_colision(cfg, qi, torre);
end
fig = figure('Color', 'w', 'Position', [50 50 1300 480]);
subplot(1, 2, 1);
e6 = fp.crear_e6(cfg.robot);
e6.plot(deg2rad(q_ini), 'workspace', [-100 500 -250 250 0 400], 'notiles', 'noname', 'nowrist', ...
    'noshadow', 'jointdiam', 0.4, 'jointlen', 0.5, 'linkcolor', [0.35 0.45 0.75], 'view', [-60 22]);
hold on
fp.dibujar_caja(torre, [0.6 0.6 0.6]);
plot3(Pd(:, 1), Pd(:, 2), Pd(:, 3), '--', 'Color', [0.85 0.2 0.2], 'LineWidth', 1.5);
plot3(tr_mov.p(:, 1), tr_mov.p(:, 2), tr_mov.p(:, 3), '-', 'Color', [0.1 0.55 0.25], 'LineWidth', 2);
title('Punta: recta articular (rojo) y camino elegido (verde)', 'FontWeight', 'normal');
subplot(1, 2, 2);
plot(linspace(0, 1, 60), hd, '--', 'Color', [0.85 0.2 0.2], 'LineWidth', 1.5); hold on
plot(tr_mov.t / tr_mov.t(end), h_mov, '-', 'Color', [0.1 0.55 0.25], 'LineWidth', 2);
yline(0, 'k');
xlabel('avance del movimiento'); ylabel('holgura [mm]'); grid on
legend('recta articular', 'camino elegido', 'Location', 'best');
title('Distancia libre al obstáculo más cercano (con 10 mm de margen)', 'FontWeight', 'normal');
print(fig, fullfile(carpeta_fig, 'esquivar_obstaculo.png'), '-dpng', '-r150');

%% 3) Plan de pick and place para una escena de ejemplo
B = fp.bloques_al_azar(cfg, 3, 4);
plan = fp.planificar_pick_place(cfg, B);
med = plan.medidas;
fprintf('Bloques [x y yaw]:\n'); disp(round(B, 1));
fprintf('Pila en (%.0f, %.0f), orden %s\n', plan.pila(1:2), mat2str(plan.orden));
fprintf('%3s %-4s %-36s %s\n', '#', 'tipo', 'tramo', 'objetivo articular [grados]');
for k = 1:numel(plan.tramos)
    tk = plan.tramos(k);
    fprintf('%3d %-4s %-36s %s\n', k, tk.tipo, tk.texto, sprintf('%7.1f', tk.q1));
end

%% 4) Trayectoria en el tiempo y límites
tr = fp.trayectoria(cfg, plan);
[holgura, motivo] = fp.verificar_trayectoria(cfg, plan, tr);
fprintf('\nDuración total: %.1f s (%d muestras cada %.0f ms)\n', tr.t(end), numel(tr.t), 1000 * cfg.dt);
fprintf('Velocidad articular máxima: %.1f grados/s (límite %d)\n', max(abs(tr.qd), [], 'all'), cfg.vel_articular_max);
fprintf('Holgura mínima en toda la trayectoria: %.1f mm (%s)\n', min(holgura), motivo);
fprintf('Ángulo usado respecto del rango seguro: %s %%\n', ...
    mat2str(round(100 * max(abs(tr.q)) ./ cfg.rango_seguro)));

fig = figure('Color', 'w', 'Position', [50 50 1300 820]);
col = lines(6);
subplot(3, 1, 1);
for j = 1:6, plot(tr.t, tr.q(:, j), 'Color', col(j, :), 'LineWidth', 1.2); hold on; end
ylabel('\theta [grados]'); grid on
legend(compose('\\theta_%d', 1:6), 'Orientation', 'horizontal', 'Location', 'northoutside');
fp.sombrear_ventosa(tr);
subplot(3, 1, 2);
for j = 1:6, plot(tr.t, tr.qd(:, j), 'Color', col(j, :), 'LineWidth', 1.2); hold on; end
yline(cfg.vel_articular_max, 'k--'); yline(-cfg.vel_articular_max, 'k--');
ylabel('velocidad [grados/s]'); grid on
fp.sombrear_ventosa(tr);
subplot(3, 1, 3);
plot(tr.t, holgura, 'Color', [0.1 0.45 0.7], 'LineWidth', 1.2); hold on
yline(0, 'r');
ylabel('holgura [mm]'); xlabel('t [s]'); grid on
fp.sombrear_ventosa(tr);
print(fig, fullfile(carpeta_fig, 'trayectoria_articular.png'), '-dpng', '-r150');

fig = figure('Color', 'w', 'Position', [50 50 1300 520]);
subplot(1, 2, 1);
plot3(tr.p(:, 1), tr.p(:, 2), tr.p(:, 3), 'Color', [0.9 0.4 0.1], 'LineWidth', 1.3); hold on
for b = 1:size(B, 1)
    fp.dibujar_caja([B(b, 1:2) 0 med(b, :) B(b, 3)], [0.85 0.3 0.25]);
    text(B(b, 1), B(b, 2), 40, sprintf(' %d', b), 'FontWeight', 'bold');
end
fp.dibujar_caja([plan.pila(1:2) 0 max(med(:, 1:2), [], 1) sum(med(:, 3)) plan.pila(3)], [0.3 0.5 0.85], 0.25);
axis equal; grid on; view(-35, 25);
xlabel('x_0 [mm]'); ylabel('y_0 [mm]'); zlabel('z_0 [mm]');
title('Recorrido de la punta (la pila final en azul)', 'FontWeight', 'normal');
subplot(1, 2, 2);
W = cfg.mesa.tam(1); H = cfg.mesa.tam(2);
e = fp.mesa_a_robot(cfg, [0 0; W 0; W H; 0 H; 0 0]);
plot(e(:, 1), e(:, 2), 'Color', [0.2 0.5 0.2], 'LineWidth', 1.5); hold on
plot(tr.p(:, 1), tr.p(:, 2), 'Color', [0.9 0.4 0.1]);
plot(B(:, 1), B(:, 2), 's', 'MarkerSize', 12, 'MarkerFaceColor', [0.85 0.3 0.25], 'MarkerEdgeColor', 'k');
plot(plan.pila(1), plan.pila(2), 's', 'MarkerSize', 14, 'MarkerFaceColor', [0.3 0.5 0.85], 'MarkerEdgeColor', 'k');
plot(0, 0, 'k+', 'MarkerSize', 12);
axis equal; grid on
xlabel('x_0 [mm]'); ylabel('y_0 [mm]');
title('En planta: mesa de corte, bloques y pila', 'FontWeight', 'normal');
print(fig, fullfile(carpeta_fig, 'recorrido_punta.png'), '-dpng', '-r150');

%% 5) Prueba de robustez: muchas escenas al azar
n_esc = 100;
res = zeros(n_esc, 3);
for s = 1:n_esc
    Bs = fp.bloques_al_azar(cfg, 3, 1000 + s);
    try
        ps = fp.planificar_pick_place(cfg, Bs);
        ts = fp.trayectoria(cfg, ps);
        res(s, :) = [1, min(fp.verificar_trayectoria(cfg, ps, ts)), ts.t(end)];
    catch err
        res(s, :) = [0, NaN, NaN];
        fprintf('escena %d: %s\n', s, err.message);
    end
end
okp = res(:, 1) == 1;
fprintf('\nEscenas planificadas: %d de %d\n', sum(okp), n_esc);
fprintf('Sin ningún choque en toda la trayectoria: %d de %d\n', sum(res(okp, 2) >= 0), sum(okp));
fprintf('Holgura mínima: %.1f mm, duración media %.1f s (entre %.1f y %.1f)\n\n', ...
    min(res(okp, 2)), mean(res(okp, 3)), min(res(okp, 3)), max(res(okp, 3)));

%% 5b) Otros objetos
casos = {
    'cubos de 25 (los de config_tarea)', struct('nombre', {'cubo'}, 'largo', {25}, 'ancho', {25}, 'alto', {25}), []
    'cubos de 15',                       struct('nombre', {'cubito'}, 'largo', {15}, 'ancho', {15}, 'alto', {15}), []
    'cubos de 40',                       struct('nombre', {'cubo'}, 'largo', {40}, 'ancho', {40}, 'alto', {40}), []
    'cajitas de 60 x 40 x 20',           struct('nombre', {'cajita'}, 'largo', {60}, 'ancho', {40}, 'alto', {20}), []
    'latas de 50 de diámetro y 60 de alto', struct('nombre', {'lata'}, 'largo', {50}, 'ancho', {50}, 'alto', {60}), []
    'una caja de 60 x 40 x 30 y dos tapas de 40 x 40 x 15', ...
        struct('nombre', {'caja', 'tapa'}, 'largo', {60, 40}, 'ancho', {40, 40}, 'alto', {30, 15}), [1 2 2]
};
fprintf('%-55s %10s %10s\n', 'Objetos', 'sin choque', 'holgura');
for c = 1:size(casos, 1)
    cfg_c = fp.con_tipos(cfg, casos{c, 2});
    ok = 0; hmin = inf; fallas = {};
    for s = 1:30
        Bs = fp.bloques_al_azar(cfg_c, 3, 5000 + s, casos{c, 3});
        try
            ps = fp.planificar_pick_place(cfg_c, Bs);
            ts = fp.trayectoria(cfg_c, ps);
            h = min(fp.verificar_trayectoria(cfg_c, ps, ts));
            if h >= 0, ok = ok + 1; hmin = min(hmin, h); end
        catch err
            fallas{end+1} = err.message; %#ok<SAGROW>
        end
    end
    fprintf('%-55s %7d/30 %8.1f mm\n', casos{c, 1}, ok, hmin);
    u = unique(fallas);
    for i = 1:numel(u), fprintf('    %s\n', u{i}); end
end

%% 6) Exportar el plan de ejemplo para el robot
fp.exportar_plan(cfg, plan, tr, fullfile(cfg.dir_corridas, 'plan_ejemplo.json'), B);
fprintf('Plan guardado en corridas/plan_ejemplo.json\n');
