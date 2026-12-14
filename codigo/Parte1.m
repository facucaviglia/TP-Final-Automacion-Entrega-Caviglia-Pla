%% Final Automación Industrial 22.90 - Parte 1
% Figura 1: modelo DH en pose cero (crear_e6, fk_e6)
% Figura 2: corrimiento de la punta por errores de medida (fk_simbolica_e6)
% Figura 3: espacio de trabajo con la ventosa hacia abajo y la mesa de corte (ik_e6, chequear_colision)

clear; clc; close all;
cd(fileparts(mfilename('fullpath')));
fp = funcionesPropias();
cfg = fp.config_tarea();
pr = cfg.robot;

%% 1) Modelo del brazo con el Robotics Toolbox: pose cero
e6 = fp.crear_e6(pr);                             % tabla DH modificada + ventosa como herramienta
q0 = [0 0 0 0 0 0];
T0 = fp.fk_e6(pr, q0);                            % cinemática directa: punta de la ventosa

figure('Color', 'w', 'Position', [50 50 600 560]);
e6.plot(deg2rad(q0), 'workspace', [-450 450 -450 450 0 750], 'noname', 'notiles', ...
    'jointdiam', 0.6, 'linkcolor', [0.35 0.45 0.75], 'nowrist', 'view', [-40 20]);
hold on
trplot(T0, 'length', 90, 'color', [0.85 0.2 0.2], 'frame', 'EE', 'thick', 1.5);
title(sprintf('Pose cero\nVentosa en (%.0f, %.0f, %.0f) mm', T0(1:3, 4)), 'FontWeight', 'normal');
xlabel('x_0 [mm]'); ylabel('y_0 [mm]'); zlabel('z_0 [mm]');

%% 2) Modelo simbólico: corrimiento de la punta por 1 mm de error en cada medida
S = fp.fk_simbolica_e6();
q_pick = [110 -14 -133 57 90 0];
Lr = [pr.d1 pr.a2 pr.a3 pr.d4 pr.d5 pr.dB + pr.Lv];
Jn = double(subs(S.JL, [S.th S.L], [deg2rad(q_pick) Lr]));
lateral  = vecnorm(Jn(1:2, :));
vertical = abs(Jn(3, :));
nombres = {'d1', 'a2', 'a3', 'd4', 'd5', 'dB+Lv'};

figure('Color', 'w', 'Position', [50 50 650 420]);
bar(categorical(nombres, nombres), [lateral; vertical]');
legend('lateral', 'vertical', 'Location', 'north', 'Orientation', 'horizontal');
ylabel('mm por cada mm de error'); ylim([0 1.25]); grid on
title('Corrimiento de la punta por 1 mm de error en cada medida', 'FontWeight', 'normal');

%% 3) Espacio de trabajo: ventosa hacia abajo a la altura de agarre y mesa de corte
z_pick = cfg.tipos(1).alto - cfg.compresion;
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
Rm = [cosd(cfg.mesa.giro) -sind(cfg.mesa.giro); sind(cfg.mesa.giro) cosd(cfg.mesa.giro)];
mesa = cfg.mesa.origen + [0 0; cfg.mesa.tam(1) 0; cfg.mesa.tam; 0 cfg.mesa.tam(2); 0 0] * Rm';

figure('Color', 'w', 'Position', [50 50 650 600]);
imagesc(g, g, llega); set(gca, 'YDir', 'normal'); colormap(gca, [1 1 1; 0.75 0.87 0.75]); hold on
plot(mesa(:, 1), mesa(:, 2), 'Color', [0.8 0.3 0.1], 'LineWidth', 2);
plot(0, 0, 'k+', 'MarkerSize', 10);
axis equal tight; grid on
xlabel('x_0 [mm]'); ylabel('y_0 [mm]');
title(sprintf('Ventosa hacia abajo a z = %d mm (verde) y mesa de corte', z_pick), 'FontWeight', 'normal');
