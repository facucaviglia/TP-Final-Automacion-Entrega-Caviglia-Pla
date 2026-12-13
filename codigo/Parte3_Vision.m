%% Final Automación Industrial 22.90 - Parte 3: visión
% Simulación, no usa el robot ni la cámara. Fotos sintéticas de la mesa:
% cada etapa de la detección, prueba con muchas fotos, ubicación de la mesa
% respecto del robot y de la foto al plan.

clear; clc; close all;
cd(fileparts(mfilename('fullpath')));
fp = funcionesPropias();
cfg = fp.config_tarea();
carpeta_fig = fullfile(pwd, 'figuras');
if ~isfolder(carpeta_fig), mkdir(carpeta_fig); end
[cam, H_nom] = fp.camara_nominal(cfg);

%% 1) Una escena y cada etapa de la detección
B = fp.bloques_al_azar(cfg, 3, 5);
B_M = [fp.robot_a_mesa(cfg, B(:, 1:2)), B(:, 3) - cfg.mesa.giro, B(:, 4)];
[im, gt] = fp.generar_escena(cfg, B_M, 5);
[Bd, info] = fp.detectar_bloques(cfg, im, H_nom);
fprintf('Cámara corrida (%.0f, %.0f, %.0f) mm y girada (%.1f, %.1f, %.1f) grados\n', gt.mov);
fprintf('Error de las marcas después de la homografía: %.1e mm\n', max(info.err_marcas));
fprintf('%-8s %22s %22s %10s\n', 'Bloque', 'real [u v yaw]', 'medido [u v yaw]', 'error [mm]');
for k = 1:size(Bd, 1)
    [e, j] = min(vecnorm(B_M(:, 1:2) - Bd(k, 1:2), 2, 2));
    fprintf('%-8d %7.1f %7.1f %6.1f %7.1f %7.1f %6.1f %10.2f\n', j, B_M(j, 1:3), Bd(k, 1:3), e);
end

fig = figure('Color', 'w', 'Position', [40 60 1500 460]);
subplot(1, 4, 1);
image(im); axis image off; hold on
plot(info.marcas_pred(1, :), info.marcas_pred(2, :), 'co', 'MarkerSize', 14, 'LineWidth', 1.2);
plot(info.marcas_px(1, :), info.marcas_px(2, :), 'r+', 'MarkerSize', 10, 'LineWidth', 1.5);
title('Foto: marcas previstas (o) y halladas (+)', 'FontWeight', 'normal');
subplot(1, 4, 2);
image(info.us, info.vs, info.rect); axis image; set(gca, 'YDir', 'normal');
xlabel('x_M [mm]'); ylabel('y_M [mm]');
title('Vista desde arriba (homografía)', 'FontWeight', 'normal');
subplot(1, 4, 3);
imagesc(info.us, info.vs, info.mascara); axis image; set(gca, 'YDir', 'normal'); colormap(gca, gray);
xlabel('x_M [mm]');
title(sprintf('Distancia al color de la mesa > %.2f', info.umbral), 'FontWeight', 'normal');
subplot(1, 4, 4);
image(info.us, info.vs, info.rect); axis image; set(gca, 'YDir', 'normal'); hold on
med = fp.medidas_bloques(cfg, Bd);
for k = 1:size(info.cajas, 1)
    fp.dibujar_cuadrado(info.cajas(k, 1:2), info.cajas(k, 4:5), info.cajas(k, 3), 'w', '-');
    fp.dibujar_cuadrado(Bd(k, 1:2), med(k, 1:2), Bd(k, 3), 'k', '--');
    plot(Bd(k, 1), Bd(k, 2), 'k+', 'MarkerSize', 10, 'LineWidth', 1.5);
end
plot(info.nadir(1), info.nadir(2), 'mx', 'MarkerSize', 12, 'LineWidth', 2);
xlabel('x_M [mm]');
title('Blob (blanco), bloque corregido (negro), nadir (x)', 'FontWeight', 'normal');
print(fig, fullfile(carpeta_fig, 'etapas_vision.png'), '-dpng', '-r150');

%% 2) Prueba de robustez con muchas fotos
n_fotos = 200;
[e_pos, e_yaw, e_sin, fallas, mal_tipo] = fp.banco(cfg, H_nom, n_fotos, 2000);
fprintf('\nFotos con los 3 bloques encontrados: %d de %d\n', n_fotos - fallas, n_fotos);
fprintf('Error de posición: medio %.2f mm, 95%% %.2f mm, máximo %.2f mm\n', mean(e_pos), fp.prctile_(e_pos, 95), max(e_pos));
fprintf('Sin corregir la altura: medio %.2f mm, máximo %.2f mm\n', mean(e_sin), max(e_sin));
fprintf('Error de giro del prisma (las tapas son redondas): medio %.2f grados, máximo %.2f grados\n', mean(e_yaw), max(e_yaw));
fprintf('Objetos con el tipo equivocado: %d\n', mal_tipo);

fig = figure('Color', 'w', 'Position', [40 60 1100 400]);
subplot(1, 2, 1);
histogram(e_sin, 0:0.25:8, 'FaceColor', [0.85 0.4 0.3]); hold on
histogram(e_pos, 0:0.25:8, 'FaceColor', [0.2 0.5 0.8]);
xlabel('error de posición [mm]'); ylabel('bloques'); grid on
legend('sin corregir la altura', 'con la corrección', 'Location', 'northeast');
title(sprintf('%d fotos con la cámara corrida al azar', n_fotos), 'FontWeight', 'normal');
subplot(1, 2, 2);
histogram(e_yaw, 0:0.1:3, 'FaceColor', [0.2 0.5 0.8]);
xlabel('error de giro [grados]'); ylabel('bloques'); grid on
title('Giro del bloque', 'FontWeight', 'normal');
print(fig, fullfile(carpeta_fig, 'robustez_vision.png'), '-dpng', '-r150');

%% 2b) Otros objetos
cfg2 = cfg;
cfg2.tipos = struct('nombre', {'caja', 'tapa'}, 'largo', {60, 40}, 'ancho', {40, 40}, 'alto', {30, 15}, ...
    'claro', {false, true});
cfg2.alto_max = 30;
cfg2.diag_max = hypot(60, 40);
cfg2.dist_esquina = max(30, ceil(cfg2.diag_max / 2) + 3);
cfg2.dist_min_bloques = max(45, ceil(cfg2.diag_max) + 9);
cfg2.h_transito = cfg2.n_bloques * cfg2.alto_max + 70;
[e2, y2, ~, f2, t2] = fp.banco(cfg2, H_nom, 100, 3000);
fprintf('\nCajas y tapas: %d de 100 fotos bien, error medio %.2f mm (máximo %.2f), giro máximo %.2f grados, tipo equivocado %d\n', ...
    100 - f2, mean(e2), max(e2), max(y2), t2);
n_ok = 0;
for s = 1:30
    Bs = fp.bloques_al_azar(cfg2, 3, 4000 + s, [1 2 2]);
    try
        ps = fp.planificar_pick_place(cfg2, Bs);
        trs = fp.trayectoria(cfg2, ps);
        if min(fp.verificar_trayectoria(cfg2, ps, trs)) >= 0 && ps.orden(1) == 1, n_ok = n_ok + 1; end
    catch err
        fprintf('  escena %d: %s\n', s, err.message);
    end
end
fprintf('Planes con la caja abajo y sin choques: %d de 30\n', n_ok);

%% 3) Ubicar la mesa respecto del robot
P_M = cfg.vision.marcas_M;
rng(3);
P_0 = fp.mesa_a_robot(cfg, P_M) + 0.5 * randn(size(P_M));
[origen, giro, res] = fp.calibrar_mesa(P_M, P_0);
fprintf('\nMesa: origen (%.2f, %.2f) mm (real %g, %g), giro %.3f grados (real %g)\n', ...
    origen, cfg.mesa.origen, giro, cfg.mesa.giro);
fprintf('Residuo de los toques: %s mm\n', mat2str(round(res', 2)));

%% 4) De la foto al robot
B0 = [fp.mesa_a_robot(cfg, Bd(:, 1:2)), Bd(:, 3) + cfg.mesa.giro, Bd(:, 4)];
plan = fp.planificar_pick_place(cfg, B0);
fprintf('\nBloques en {0} [x y yaw tipo]:\n'); disp(round(B0, 1));
fprintf('Plan: %d tramos, pila en (%.0f, %.0f)\n', numel(plan.tramos), plan.pila(1:2));

%% 5) Ningún archivo usa el Image Processing Toolbox
camino = path;
warning('off', 'MATLAB:rmpath:DirNotFound');
rmpath(genpath(fullfile(matlabroot, 'toolbox', 'images')));
rmpath(genpath(fullfile(matlabroot, 'toolbox', 'stats')));
sin_ipt = exist('imdilate', 'file') == 0 && exist('bwlabel', 'file') == 0 && exist('chi2inv', 'file') == 0;
try
    Bd2 = fp.detectar_bloques(cfg, im, H_nom);
    igual = isequal(size(Bd2), size(Bd)) && max(abs(Bd2(:) - Bd(:))) < 1e-9;
catch err
    igual = false;
    fprintf('Falla sin los toolboxes: %s\n', err.message);
end
path(camino);
fprintf('\nSin el IPT ni el Statistics en el path (%d): misma detección %d\n', sin_ipt, igual);
