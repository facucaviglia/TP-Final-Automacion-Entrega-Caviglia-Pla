%% Final Automación Industrial 22.90 - Laboratorio 1: calibración
% Se hace una vez por turno de laboratorio, antes del pick and place, y se
% corre por secciones (Run Section). 1) foto y clic en las cuatro marcas de
% la mesa, 2) tocar las marcas con la ventosa, 3) guardar dónde está la mesa.
% Lo que guarda (carpeta calibracion) lo usan después Lab2 y Lab3.

clear; clc; close all;
cd(fileparts(mfilename('fullpath')));
fp = funcionesPropias();
cfg = fp.config_tarea();

%% 1) Cámara: foto y homografía nominal marcando las referencias a mano
foto = fullfile(cfg.dir_calibracion, 'foto_calibracion.png');
[st, salida] = system(sprintf('"%s" "%s" foto "%s" --indice %d --ancho %d --alto %d', cfg.python, ...
    cfg.robot_py, foto, cfg.camara.indice, cfg.camara.resolucion));
disp(salida);
if st ~= 0, error('No se pudo sacar la foto (revisar cfg.camara.indice en config_tarea).'); end
im = double(imread(foto)) / 255;
H_nom = fp.calibrar_camara(cfg, im, cfg.archivo_camara);
[B_M, info] = fp.detectar_bloques(cfg, im, H_nom);
fprintf('Prueba: %d bloques, error de las marcas %.2f mm\n', size(B_M, 1), max(info.err_marcas));

%% 2) Mesa: tocar las marcas con la ventosa y ubicar la mesa en {0}
referencias = fullfile(cfg.dir_calibracion, 'referencias.json');
fprintf('En una terminal:\n  "%s" "%s" marcas "%s" --real --Lv %g --ip %s\n', cfg.python, ...
    cfg.robot_py, referencias, cfg.robot.Lv, cfg.ip);

%% 3) Calcular y guardar la ubicación de la mesa
referencias = fullfile(cfg.dir_calibracion, 'referencias.json');
ref = jsondecode(fileread(referencias));
medidas = all(isfinite(ref.P_0), 2);
if nnz(medidas) < 2, error('Hacen falta al menos dos marcas medidas.'); end
[origen, giro, res] = fp.calibrar_mesa(cfg.vision.marcas_M(medidas, :), ref.P_0(medidas, :));
fprintf('Marcas usadas: %s\n', mat2str(find(medidas)'));
fprintf('Mesa: origen (%.1f, %.1f) mm, giro %.2f grados, residuos %s mm\n', origen, giro, mat2str(round(res', 1)));
if max(res) > 3
    warning('Residuo grande: revisar el orden de las marcas o volver a tocarlas.');
end
save(cfg.archivo_mesa, 'origen', 'giro');
disp('Guardado. Lab2 y Lab3 lo usan desde ahora.');
