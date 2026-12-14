%% Final Automación Industrial 22.90 - Laboratorio 3: esquivar un obstáculo
% Lleva la ventosa de un lado al otro de un obstáculo (el termo) sin tocarlo
% y vuelve al reposo. El obstáculo se carga a mano abajo, en la terna del
% robot. Se corre entero (F5).

clear; clc; close all;
cd(fileparts(mfilename('fullpath')));
fp = funcionesPropias();
cfg = fp.config_tarea();

%% Obstáculo (terna del robot, mm)
centro = [298.4 134.2];
largo = 85;
ancho = 85;
alto = 274;
redondo = true;            % termo: el giro sale solo de dónde está
giro = 0;                  %#ok<NASGU> solo se usa si no es redondo
margen = 25;

usar_robot = true;
velocidad = 20;

%% Puntos inicial y final
r = hypot(centro(1), centro(2));
fi = atan2d(centro(2), centro(1));
if redondo, giro = fi; end
obst = [centro, cfg.z_mesa, largo + 2 * margen, ancho + 2 * margen, alto, giro];
dfi = rad2deg((hypot(largo, ancho) / 2 + margen + 90) / r);
ini = [r * cosd(fi - dfi), r * sind(fi - dfi), cfg.z_mesa + 40];
fin = [r * cosd(fi + dfi), r * sind(fi + dfi), cfg.z_mesa + 40];
if r < cfg.anillo(1) || r > cfg.anillo(2)
    error('El obstáculo está a %.0f mm del eje de J1: ponerlo entre %d y %d.', r, cfg.anillo);
end
fprintf('Obstáculo en (%.0f, %.0f), %.0f x %.0f x %.0f mm\n', centro, largo, ancho, alto);
fprintf('Punto inicial (%.0f, %.0f, %.0f), final (%.0f, %.0f, %.0f)\n', ini, fin);

%% Plan de ida y vuelta esquivando el obstáculo
q_ini = [];
for y = 0:90:270
    sol = fp.ik_e6(cfg.robot, ini, y, [fi - 90, 40, 100, -50, -90, 0]);
    for s = 1:size(sol, 1)
        if sol(s, 5) < 0 && sol(s, 2) > 0 && sol(s, 3) > 0 && fp.chequear_colision(cfg, sol(s, :), obst)
            q_ini = sol(s, :); yaw_ini = y; break
        end
    end
    if ~isempty(q_ini), break; end
end
if isempty(q_ini), error('No encuentro una pose libre en el punto inicial.'); end
q_j1 = cfg.q_reposo; q_j1(1) = q_ini(1);
caminos = {{q_ini}, {q_j1, q_ini}};
q_arriba = fp.ik_e6(cfg.robot, [ini(1:2), ini(3) + 120], yaw_ini, q_ini);
if ~isempty(q_arriba)
    caminos{end+1} = {q_arriba(1, :), q_ini};
    caminos{end+1} = {q_j1, q_arriba(1, :), q_ini};
end
m1 = [];
for c = 1:numel(caminos)
    qs = [{cfg.q_reposo}, caminos{c}];
    libre = true;
    for k = 1:numel(qs) - 1
        for s = linspace(0, 1, 100)
            if ~fp.chequear_colision(cfg, qs{k} + s * (qs{k+1} - qs{k}), obst), libre = false; break; end
        end
        if ~libre, break; end
    end
    if ~libre, continue; end
    m1.tramos = struct('tipo', {}, 'q0', {}, 'q1', {}, 'p0', {}, 'p1', {}, 'ventosa', {}, ...
        'cajas', {}, 'carga', {}, 'giro', {}, 'ignorar', {}, 'texto', {});
    for k = 1:numel(qs) - 1
        T0 = fp.fk_e6(cfg.robot, qs{k}); T1 = fp.fk_e6(cfg.robot, qs{k+1});
        m1.tramos(end+1) = struct('tipo', 'J', 'q0', qs{k}, 'q1', qs{k+1}, 'p0', T0(1:3, 4)', ...
            'p1', T1(1:3, 4)', 'ventosa', 0, 'cajas', obst, 'carga', 0, 'giro', 0, ...
            'ignorar', [], 'texto', sprintf('recta articular %d', k));
    end
    break
end
if isempty(m1), error('Del reposo al punto inicial siempre choca: mover el obstáculo.'); end
q = q_ini;
try
    m2 = fp.planificar_movimiento(cfg, q, fin, yaw_ini, obst);
catch e
    fprintf('Por arriba no se puede (%s). Pruebo por adentro.\n', e.message);
    m2 = fp.por_adentro(cfg, q_ini, ini, fin, yaw_ini, obst, r - largo / 2 - margen);
end
q = m2.tramos(end).q1;
m3 = m2;
m3.tramos = fliplr(m2.tramos);
for t = 1:numel(m3.tramos)
    a = m3.tramos(t);
    m3.tramos(t).q0 = a.q1; m3.tramos(t).q1 = a.q0;
    m3.tramos(t).p0 = a.p1; m3.tramos(t).p1 = a.p0;
end
m3.tramos(1).texto = 'subir'; m3.tramos(end).texto = 'bajar';
for t = 1:numel(m1.tramos), m1.tramos(t).texto = ['ir al punto inicial: ' m1.tramos(t).texto]; end
for t = 1:numel(m2.tramos), m2.tramos(t).texto = ['ida: ' m2.tramos(t).texto]; end
for t = 1:numel(m3.tramos), m3.tramos(t).texto = ['vuelta: ' m3.tramos(t).texto]; end
m4 = m1;
m4.tramos = fliplr(m1.tramos);
for t = 1:numel(m4.tramos)
    a = m4.tramos(t);
    m4.tramos(t).q0 = a.q1; m4.tramos(t).q1 = a.q0;
    m4.tramos(t).p0 = a.p1; m4.tramos(t).p1 = a.p0;
    m4.tramos(t).texto = 'volver al reposo';
end
plan.tramos = [m1.tramos, m2.tramos, m3.tramos, m4.tramos];
plan.medidas = zeros(0, 3);
if m2.directo_libre
    warning(['La recta directa no choca: el obstáculo no molesta. Hacerlo más alto ' ...
        '(cargar el alto real) o ponerlo más cerca de la línea entre los puntos.']);
end

tr = fp.trayectoria(cfg, plan);
holgura = fp.verificar_trayectoria(cfg, plan, tr);
fprintf('Recta articular directa libre: %d\n', m2.directo_libre);
for t = 1:numel(plan.tramos), fprintf('  %s  %s\n', plan.tramos(t).tipo, plan.tramos(t).texto); end
fprintf('Duración %.1f s, holgura mínima %.1f mm\n', tr.t(end), min(holgura));
if min(holgura) < 0
    error('La trayectoria choca. No se manda al robot.');
end

%% Figura: recta directa (choca) y camino elegido
corrida = fullfile(cfg.dir_corridas, [datestr(now, 'yyyy-mm-dd_HH-MM-SS') '_obstaculo']);
mkdir(corrida);
q_a = m2.tramos(1).q0; q_b = m2.tramos(end).q1;
Pd = zeros(60, 3); hd = zeros(60, 1);
for i = 1:60
    qi = q_a + (i - 1) / 59 * (q_b - q_a);
    Ti = fp.fk_e6(cfg.robot, qi); Pd(i, :) = Ti(1:3, 4)';
    [~, hd(i)] = fp.chequear_colision(cfg, qi, obst);
end
tr2 = fp.trayectoria(cfg, m2);
fig = figure('Color', 'w', 'Position', [60 60 1100 450]);
subplot(1, 2, 1); hold on; grid on; axis equal; view(-60, 22);
V = fp.vertices_caja(obst);
patch('Vertices', V, 'Faces', [1 2 3 4; 5 6 7 8; 1 2 6 5; 2 3 7 6; 3 4 8 7; 4 1 5 8], ...
    'FaceColor', [0.6 0.6 0.6], 'FaceAlpha', 0.6);
plot3(Pd(:, 1), Pd(:, 2), Pd(:, 3), '--', 'Color', [0.85 0.2 0.2], 'LineWidth', 1.5);
plot3(tr2.p(:, 1), tr2.p(:, 2), tr2.p(:, 3), '-', 'Color', [0.1 0.55 0.25], 'LineWidth', 2);
xlabel('x [mm]'); ylabel('y [mm]'); zlabel('z [mm]');
title('Punta: recta articular (rojo) y camino elegido (verde)', 'FontWeight', 'normal');
subplot(1, 2, 2);
h2 = fp.verificar_trayectoria(cfg, m2, tr2);
plot(linspace(0, 1, 60), hd, '--', 'Color', [0.85 0.2 0.2], 'LineWidth', 1.5); hold on
plot(tr2.t / tr2.t(end), h2, '-', 'Color', [0.1 0.55 0.25], 'LineWidth', 2);
yline(0, 'k'); grid on
xlabel('avance del movimiento'); ylabel('holgura [mm]');
legend('recta articular', 'camino elegido', 'Location', 'best');
title('Distancia libre al obstáculo', 'FontWeight', 'normal');
print(fig, fullfile(corrida, 'obstaculo.png'), '-dpng', '-r120');

%% Exportar y ejecutar con Python
archivo_plan = fullfile(corrida, 'plan.json');
fp.exportar_plan(cfg, plan, tr, archivo_plan);
comando = sprintf('"%s" "%s" ejecutar "%s" --velocidad %d', cfg.python, cfg.robot_py, archivo_plan, velocidad);
if usar_robot
    r = input(sprintf('¿Mandar el plan al robot a %d %% de velocidad? (s/n) ', velocidad), 's');
    if ~strcmpi(r, 's'), disp('Cancelado.'); return; end
    comando = [comando ' --real'];
end
st = system(comando, '-echo');
if st ~= 0, error('Python terminó con error.'); end
fprintf('Corrida guardada en %s\n', corrida);
