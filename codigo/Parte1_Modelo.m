%% Final Automación Industrial 22.90 - Parte 1: modelo del DOBOT Magician E6
% Simulación, no usa el robot. Tabla DH con el toolbox de Corke, verificación
% con poses conocidas, modelo simbólico, efecto de los errores de medida y
% espacio de trabajo. Las figuras quedan en la carpeta figuras.

clear; clc; close all;
cd(fileparts(mfilename('fullpath')));
fp = funcionesPropias();
carpeta_fig = fullfile(pwd, 'figuras');
if ~isfolder(carpeta_fig), mkdir(carpeta_fig); end

%% 1) Modelo nominal
[e6, p] = fp.crear_e6();
e6.display()
fprintf('Herramienta: brida a %.0f mm del eje de J5 + ventosa de %.0f mm\n\n', p.dB, p.Lv);

%% 2) Verificación con poses conocidas
casos = {
    'Pose cero (vertical)',        [0 0 0 0 0 0],   [-150.8   0   615.2]
    'joint = {0,0,90,0,90,0}',     [0 0 90 0 90 0], [ -81.3 261   423.7]
};
fprintf('%-26s %28s %28s %8s\n', 'Pose', 'Modelo [mm]', 'Esperado [mm]', 'Error');
for k = 1:size(casos, 1)
    T = e6.fkine(deg2rad(casos{k, 2}));
    esperado = casos{k, 3} + [-p.Lv 0 0] * (k == 1);
    fprintf('%-26s %9.2f %8.2f %9.2f %9.2f %8.2f %9.2f %8.3f\n', casos{k, 1}, ...
        T.t, esperado, norm(T.t' - esperado));
end

%% 3) El robot en tres poses
poses = {
    'Pose cero',                        [0 0 0 0 0 0]
    'Pick: (250, 0, 150) hacia abajo',  [110.12 -14.21 -132.71 56.92 90 0]
    'joint = \{0,0,90,0,90,0\}',        [0 0 90 0 90 0]
};
zona = [-450 450 -450 450 0 750];
fig = figure('Color', 'w', 'Position', [50 50 1500 520]);
for k = 1:size(poses, 1)
    subplot(1, 3, k);
    q = deg2rad(poses{k, 2});
    rk = SerialLink(e6, 'name', sprintf('E6 %d', k));
    rk.plot(q, 'workspace', zona, 'noname', 'notiles', 'jointdiam', 0.6, ...
        'linkcolor', [0.35 0.45 0.75], 'nowrist', 'view', [-40 20]);
    hold on
    T = rk.fkine(q);
    trplot(T, 'length', 90, 'color', [0.85 0.2 0.2], 'frame', 'EE', 'thick', 1.5, 'text_opts', {'FontSize', 9});
    title(sprintf('%s\nEE en (%.0f, %.0f, %.0f) mm', poses{k, 1}, T.t), 'FontWeight', 'normal');
    xlabel('x_0 [mm]'); ylabel('y_0 [mm]'); zlabel('z_0 [mm]');
end
print(fig, fullfile(carpeta_fig, 'modelo_tres_poses.png'), '-dpng', '-r150');

%% 4) Modelo simbólico
S = fp.fk_simbolica_e6();
disp('Posición de la punta en {0} (th = ángulos articulares, dT = brida + ventosa):')
for k = 1:3
    fprintf('  %s = %s\n\n', char('x' + k - 1), char(S.p(k)));
end
L0 = [p.d1 p.a2 p.a3 p.d4 p.d5 p.dB + p.Lv];
p_num = double(subs(S.p, [S.th S.L], [deg2rad([0 0 90 0 90 0]) L0]));
fprintf('Simbólico en joint = {0,0,90,0,90,0}: (%.2f, %.2f, %.2f) mm\n\n', p_num);

%% 5) Cuánto se corre la punta por errores de medida y de ángulo
cfg = fp.config_tarea();
pr = cfg.robot;
fJL = matlabFunction(S.JL, 'Vars', {S.th, S.L});
fJt = matlabFunction(S.Jth, 'Vars', {S.th, S.L});
Lr = [pr.d1 pr.a2 pr.a3 pr.d4 pr.d5 pr.dB + pr.Lv];
z_pick = cfg.tipos(1).alto - cfg.compresion;
q_pick = [110 -14 -133 57 90 0];
Rmesa = [cosd(cfg.mesa.giro) -sind(cfg.mesa.giro); sind(cfg.mesa.giro) cosd(cfg.mesa.giro)];
[u, v] = meshgrid(linspace(0, cfg.mesa.tam(1), 15), linspace(0, cfg.mesa.tam(2), 21));
XY = cfg.mesa.origen + [u(:) v(:)] * Rmesa';
nP = size(XY, 1);
eL = nan(nP, 6, 2);
eT = nan(nP, 6, 2);
eTot = nan(nP, 1);
for k = 1:nP
    sol = fp.ik_e6(pr, [XY(k, :) z_pick], 0, q_pick);
    if isempty(sol), continue; end
    th = deg2rad(sol(1, :));
    JL = fJL(th, Lr);
    Jt = fJt(th, Lr) * deg2rad(0.1);
    eL(k, :, 1) = vecnorm(JL(1:2, :)); eL(k, :, 2) = abs(JL(3, :));
    eT(k, :, 1) = vecnorm(Jt(1:2, :)); eT(k, :, 2) = abs(Jt(3, :));
    eTot(k) = norm(sum(abs(Jt), 2));
end
nom_L = {'d1', 'a2', 'a3', 'd4', 'd5', 'dB+Lv'};
fprintf('Corrimiento máximo de la punta sobre la mesa [mm]\n');
fprintf('%-8s %12s %12s     %-4s %12s %12s\n', 'Medida', 'lateral', 'vertical', 'Art.', 'lateral', 'vertical');
for j = 1:6
    fprintf('%-8s %12.2f %12.2f     J%-3d %12.2f %12.2f\n', nom_L{j}, ...
        max(eL(:, j, 1)), max(eL(:, j, 2)), j, max(eT(:, j, 1)), max(eT(:, j, 2)));
end
fprintf('(medidas: por 1 mm de error, articulaciones: por 0.1 grado)\n');
fprintf('Peor caso con 0.1 grado en las seis a la vez: %.2f mm\n\n', max(eTot));

fig = figure('Color', 'w', 'Position', [50 50 1500 450]);
subplot(1, 3, 1);
bar(categorical(nom_L, nom_L), squeeze(max(eL, [], 1)));
ylabel('mm por mm de error'); legend('lateral', 'vertical', 'Location', 'north');
title('Error de 1 mm en cada medida', 'FontWeight', 'normal'); grid on
subplot(1, 3, 2);
bar(categorical({'J1', 'J2', 'J3', 'J4', 'J5', 'J6'}), squeeze(max(eT, [], 1)));
ylabel('mm'); legend('lateral', 'vertical', 'Location', 'north');
title('Error de 0.1 grado en cada articulación', 'FontWeight', 'normal'); grid on
subplot(1, 3, 3);
contourf(reshape(XY(:, 1), size(u)), reshape(XY(:, 2), size(u)), reshape(eTot, size(u)), 12, 'LineColor', 'none');
axis equal tight; cb = colorbar; cb.Label.String = 'mm';
xlabel('x_0 [mm]'); ylabel('y_0 [mm]');
title('Peor caso con 0.1 grado en todas', 'FontWeight', 'normal');
print(fig, fullfile(carpeta_fig, 'errores_medidas.png'), '-dpng', '-r150');

%% 6) Límites seguros que usamos
fab = [360 135 154 160 173 360];
motivo = {
    'una sola vuelta: no enrolla la manguera y la IK elige una rama'
    '15 grados antes del tope, el brazo no se acuesta sobre la mesa'
    '9 grados antes del tope: con 140 queda un anillo sin alcance a 235 mm'
    '5 grados antes del tope, misma razón que J3'
    '13 grados antes del tope (ventosa hacia abajo pide 90)'
    'cualquier giro del bloque entra con margen'};
fprintf('%-5s %12s %10s   %s\n', 'Art.', 'Fabricante', 'Seguro', 'Por qué');
for j = 1:6
    fprintf('J%-4d %9s%3d %7s%3d   %s\n', j, char(177), fab(j), char(177), cfg.rango_seguro(j), motivo{j});
end
fprintf(['\nVelocidad articular: %d grados/s (máximo del robot 120)\n' ...
    'Velocidad en las bajadas y subidas rectas: %d mm/s\n' ...
    'Distancia mínima a mesa, base y bloques: %d mm\n' ...
    'Altura de tránsito de la punta: %d mm (pila completa + 45 mm)\n\n'], ...
    cfg.vel_articular_max, cfg.vel_lineal_max, cfg.margen, cfg.h_transito);

%% 7) Espacio de trabajo
rng(7);
N = 15000;
Q = (2 * rand(N, 6) - 1) .* cfg.rango_seguro;
Q(:, 6) = 0;
Pt = zeros(N, 3); libre = false(N, 1);
for k = 1:N
    T = fp.fk_e6(pr, Q(k, :));
    Pt(k, :) = T(1:3, 4)';
    libre(k) = fp.chequear_colision(cfg, Q(k, :));
end
g = -460:10:460;
[X, Y] = meshgrid(g, g);
llega = false(size(X));
for k = 1:numel(X)
    if hypot(X(k), Y(k)) > 470, continue; end
    sol = fp.ik_e6(pr, [X(k) Y(k) z_pick], 0, q_pick);
    for s = 1:size(sol, 1)
        if fp.chequear_colision(cfg, sol(s, :)), llega(k) = true; break; end
    end
end
esq = cfg.mesa.origen + [0 0; cfg.mesa.tam(1) 0; cfg.mesa.tam; 0 cfg.mesa.tam(2); 0 0] * Rmesa';
en_mesa = inpolygon(X, Y, esq(:, 1), esq(:, 2));
fprintf('Poses al azar libres de choque: %.0f %%\n', 100 * mean(libre));
fprintf('Radio alcanzable hacia abajo a z = %d mm: %.0f a %.0f mm\n', z_pick, ...
    min(hypot(X(llega), Y(llega))), max(hypot(X(llega), Y(llega))));
fprintf('Mesa de corte alcanzable: %.1f %% de los puntos\n\n', 100 * sum(llega & en_mesa, 'all') / sum(en_mesa, 'all'));

fig = figure('Color', 'w', 'Position', [50 50 1500 480]);
subplot(1, 3, 1);
idx = find(libre, 4000);
scatter3(Pt(idx, 1), Pt(idx, 2), Pt(idx, 3), 3, Pt(idx, 3), 'filled');
axis equal; grid on; view(-40, 20); colormap(gca, parula);
xlabel('x_0 [mm]'); ylabel('y_0 [mm]'); zlabel('z_0 [mm]');
title('Punta de la ventosa, poses libres', 'FontWeight', 'normal');
subplot(1, 3, 2);
r = hypot(Pt(:, 1), Pt(:, 2));
plot(r(~libre), Pt(~libre, 3), '.', 'Color', [0.85 0.55 0.55], 'MarkerSize', 3); hold on
plot(r(libre), Pt(libre, 3), '.', 'Color', [0.25 0.45 0.75], 'MarkerSize', 3);
yline(0, 'k'); axis equal; grid on
xlabel('distancia al eje de J1 [mm]'); ylabel('z_0 [mm]');
legend('chocan', 'libres', 'Location', 'southwest');
title('Corte r-z', 'FontWeight', 'normal');
subplot(1, 3, 3);
imagesc(g, g, llega); set(gca, 'YDir', 'normal'); colormap(gca, [1 1 1; 0.75 0.87 0.75]); hold on
plot(esq(:, 1), esq(:, 2), 'Color', [0.8 0.3 0.1], 'LineWidth', 2);
plot(0, 0, 'k+', 'MarkerSize', 10);
axis equal tight; grid on
xlabel('x_0 [mm]'); ylabel('y_0 [mm]');
title(sprintf('Ventosa hacia abajo a z = %d mm (verde) y mesa de corte', z_pick), 'FontWeight', 'normal');
print(fig, fullfile(carpeta_fig, 'espacio_trabajo.png'), '-dpng', '-r150');
