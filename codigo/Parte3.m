%% Final Automación Industrial 22.90 - Parte 3: pick and place
% El programa principal. Saca la foto, encuentra los objetos, arma el plan
% sin choques y Python lo ejecuta en el robot. Se corre entero (F5).
% Antes tiene que estar hecha la calibración (Calibracion.m).

clear; clc; close all;
cd(fileparts(mfilename('fullpath')));
fp = funcionesPropias();
cfg = fp.config_tarea();

%% Opciones
origen_foto = 'camara';    % 'camara', 'archivo' o 'sintetica' (escena simulada)
archivo_foto = '';         % solo con origen_foto = 'archivo'
usar_robot = true;         % false: Python solo muestra los comandos
velocidad = 20;            % en % de la velocidad máxima del robot
con_obstaculo = false;     %#ok<*UNRCH> true: dos objetos y un termo claro en la alfombra
semilla = 7;               % solo con origen_foto = 'sintetica'

%% Obstáculo (solo con con_obstaculo = true)
alto_obstaculo = 90;
margen = 25;
solo_termo = true;         % se queda solo con manchas claras y de poco color
max_saturacion = 0.30;     % el termo verde agua casi gris tiene poca saturación
min_brillo = 0.55;         % y es claro
if con_obstaculo
    cfg.vision.toda_alfombra = true;
    cfg.pila_cruzar = true;
    cfg.n_bloques = 2;
    cfg.h_transito = cfg.n_bloques * cfg.alto_max + 70;
end

corrida = fullfile(cfg.dir_corridas, datestr(now, 'yyyy-mm-dd_HH-MM-SS'));
if con_obstaculo, corrida = [corrida '_pp_obstaculo']; end
mkdir(corrida);

%% 1) Foto
switch origen_foto
    case 'camara'
        foto = fullfile(corrida, 'foto.png');
        [st, salida] = system(sprintf('"%s" "%s" foto "%s" --indice %d --ancho %d --alto %d', cfg.python, ...
            cfg.robot_py, foto, cfg.camara.indice, cfg.camara.resolucion));
        if st ~= 0, error('No se pudo sacar la foto: %s', salida); end
        im = double(imread(foto)) / 255;
    case 'archivo'
        im = double(imread(archivo_foto)) / 255;
    case 'sintetica'
        Breal = fp.bloques_al_azar(cfg, cfg.n_bloques, semilla);
        Breal_M = [fp.robot_a_mesa(cfg, Breal(:, 1:2)), Breal(:, 3) - cfg.mesa.giro, Breal(:, 4)];
        im = fp.generar_escena(cfg, Breal_M, semilla);
        imwrite(im, fullfile(corrida, 'foto.png'));
end

%% 2) Visión: objetos (y obstáculo)
if isfile(cfg.archivo_camara) && ~strcmp(origen_foto, 'sintetica')
    c = load(cfg.archivo_camara); H_nom = c.H_nom;
else
    [~, H_nom] = fp.camara_nominal(cfg);
end
[B_M, info] = fp.detectar_bloques(cfg, im, H_nom);
fprintf('Objetos encontrados: %d\n', size(B_M, 1));
if isempty(B_M), error('No se encontró ningún objeto en la alfombra.'); end
if con_obstaculo && size(B_M, 1) > cfg.n_bloques
    warning('Hay %d objetos: se apilan los primeros %d.', size(B_M, 1), cfg.n_bloques);
    B_M = B_M(1:cfg.n_bloques, :);
elseif size(B_M, 1) ~= cfg.n_bloques
    warning('Se esperaban %d objetos.', cfg.n_bloques);
end
B0 = [fp.mesa_a_robot(cfg, B_M(:, 1:2)) + cfg.vision.corr_robot, B_M(:, 3) + cfg.mesa.giro, B_M(:, 4)];
fprintf('%-7s %18s %24s   %s\n', 'Objeto', 'en la mesa [mm]', 'en el robot [mm, grados]', 'tipo');
for k = 1:size(B0, 1)
    fprintf('%-7d %8.1f %8.1f %9.1f %8.1f %6.1f   %s\n', k, B_M(k, 1:2), B0(k, 1:3), cfg.tipos(B0(k, 4)).nombre);
end

obst = zeros(0, 7);
if con_obstaculo
    if solo_termo && ~isempty(info.obst)
        hsv = rgb2hsv(info.obst_color);
        es_termo = hsv(:, 2) < max_saturacion & hsv(:, 3) > min_brillo;
        for k = 1:size(hsv, 1)
            if es_termo(k), que = 'termo'; else, que = 'se ignora'; end
            fprintf('Mancha %d: tono %.0f, saturación %.2f, brillo %.2f -> %s\n', k, hsv(k, 1) * 360, ...
                hsv(k, 2), hsv(k, 3), que);
        end
        info.obst = info.obst(es_termo, :);
        info.obst_color = info.obst_color(es_termo, :);
    end
    for k = 1:size(info.obst, 1)
        o = info.obst(k, :);
        obst(k, :) = [fp.mesa_a_robot(cfg, o(1:2)) + cfg.vision.corr_robot, cfg.z_mesa, ...
            o(4) + 2 * margen, o(5) + 2 * margen, alto_obstaculo, o(3) + cfg.mesa.giro];
        fprintf('Obstáculo %d: centro (%.0f, %.0f) en el robot, %.0f x %.0f mm en la foto, %.0f de alto\n', ...
            k, obst(k, 1:2), o(4:5), alto_obstaculo);
    end
    if isempty(obst), warning('La cámara no ve ningún obstáculo.'); end
end

fig = figure('Color', 'w', 'Position', [60 60 1100 450]);
subplot(1, 2, 1); image(im); axis image off; hold on
plot(info.marcas_px(1, :), info.marcas_px(2, :), 'r+', 'MarkerSize', 12, 'LineWidth', 1.5);
title('Foto y marcas', 'FontWeight', 'normal');
subplot(1, 2, 2); image(info.us, info.vs, info.rect); axis image; set(gca, 'YDir', 'normal'); hold on
for k = 1:size(B_M, 1)
    plot(B_M(k, 1), B_M(k, 2), 'k+', 'MarkerSize', 12, 'LineWidth', 1.5);
    text(B_M(k, 1) + 8, B_M(k, 2), sprintf('%d %s', k, cfg.tipos(B_M(k, 4)).nombre), 'FontWeight', 'bold');
end
if con_obstaculo
    for k = 1:size(info.obst, 1)
        o = info.obst(k, :);
        Rm = [cosd(o(3)) -sind(o(3)); sind(o(3)) cosd(o(3))];
        e = Rm * ([-1 1 1 -1 -1; -1 -1 1 1 -1] .* o(4:5)' / 2) + o(1:2)';
        plot(e(1, :), e(2, :), 'r-', 'LineWidth', 2);
        e = Rm * ([-1 1 1 -1 -1; -1 -1 1 1 -1] .* (o(4:5)' / 2 + margen)) + o(1:2)';
        plot(e(1, :), e(2, :), 'r--', 'LineWidth', 1);
        text(o(1) + 8, o(2), 'obstáculo', 'Color', 'r', 'FontWeight', 'bold');
    end
end
xlabel('x_M [mm]'); ylabel('y_M [mm]');
title('Objetos en la terna de la mesa', 'FontWeight', 'normal');
print(fig, fullfile(corrida, 'vision.png'), '-dpng', '-r120');

%% 3) Plan, trayectoria y verificación de choques
plan = fp.planificar_pick_place(cfg, B0, obst);
tr = fp.trayectoria(cfg, plan);
holgura = fp.verificar_trayectoria(cfg, plan, tr);
fprintf('Pila en (%.0f, %.0f), orden %s, %d tramos, %.1f s, tránsito a %.0f mm sobre la alfombra\n', ...
    plan.pila(1:2), mat2str(plan.orden), numel(plan.tramos), tr.t(end), plan.h_transito);
if plan.pila_cruza > 0
    fprintf('La pila va del otro lado del obstáculo: %d de %d objetos lo cruzan por arriba.\n', ...
        plan.pila_cruza, size(B0, 1));
end
for k = 1:numel(plan.tramos)
    if contains(plan.tramos(k).texto, 'por '), fprintf('  esquiva: %s\n', plan.tramos(k).texto); end
end
fprintf('Holgura mínima %.1f mm, velocidad articular máxima %.1f grados/s\n', ...
    min(holgura), max(abs(tr.qd), [], 'all'));
if min(holgura) < 0
    error('La trayectoria choca. No se manda al robot.');
end

%% 4) Exportar y ejecutar con Python
archivo_plan = fullfile(corrida, 'plan.json');
fp.exportar_plan(cfg, plan, tr, archivo_plan, B0);
comando = sprintf('"%s" "%s" ejecutar "%s" --velocidad %d', cfg.python, cfg.robot_py, archivo_plan, velocidad);
if usar_robot
    r = input(sprintf('¿Mandar el plan al robot a %d %% de velocidad? (s/n) ', velocidad), 's');
    if ~strcmpi(r, 's'), disp('Cancelado.'); return; end
    comando = [comando ' --real'];
end
st = system(comando, '-echo');
if st ~= 0, error('Python terminó con error.'); end
fprintf('Corrida guardada en %s\n', corrida);
