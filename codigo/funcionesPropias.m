function fp = funcionesPropias()
% Funciones propias del trabajo. Cada programa las carga con fp = funcionesPropias();
% y las usa como fp.nombre(...). Las que no están en esta lista son auxiliares internas.

if exist('SerialLink', 'class') ~= 8 && exist('SerialLink', 'file') ~= 2
    error('No encuentro el Robotics Toolbox de Corke. Revisar startup.m.');
end

% Configuración de la tarea
fp.config_tarea          = @config_tarea;

% Modelo del robot
fp.crear_e6              = @crear_e6;
fp.fk_e6                 = @fk_e6;
fp.fk_simbolica_e6       = @fk_simbolica_e6;

% Cinemática inversa
fp.ik_e6                 = @ik_e6;

% Choques
fp.chequear_colision     = @chequear_colision;
fp.vertices_caja         = @vertices_caja;

% Planificación
fp.planificar_pick_place = @planificar_pick_place;
fp.planificar_movimiento = @planificar_movimiento;

% Trayectoria
fp.trayectoria           = @trayectoria;
fp.verificar_trayectoria = @verificar_trayectoria;

% Mesa y objetos
fp.mesa_a_robot          = @mesa_a_robot;
fp.robot_a_mesa          = @robot_a_mesa;
fp.medidas_bloques       = @medidas_bloques;
fp.bloques_al_azar       = @bloques_al_azar;

% Visión
fp.camara_nominal        = @camara_nominal;
fp.detectar_bloques      = @detectar_bloques;
fp.generar_escena        = @generar_escena;

% Calibración
fp.calibrar_camara       = @calibrar_camara;
fp.calibrar_mesa         = @calibrar_mesa;

% Exportar el plan para Python
fp.exportar_plan         = @exportar_plan;

% Auxiliares de las pruebas y los dibujos
fp.por_adentro           = @por_adentro;
fp.con_tipos             = @con_tipos;
fp.dibujar_caja          = @dibujar_caja;
fp.sombrear_ventosa      = @sombrear_ventosa;
fp.banco                 = @banco;
fp.dibujar_cuadrado      = @dibujar_cuadrado;
fp.prctile_              = @prctile_;
end

%% Configuración de la tarea
function cfg = config_tarea()
% Todos los parámetros de la tarea en un solo lugar

% Robot
[~, cfg.robot] = crear_e6();
cfg.robot.Lv = 72;
cfg.robot.diam_ventosa = 35;
cfg.ip = '192.168.200.1';
cfg.salida_ventosa = struct('tipo', 'ToolDO', 'indice', 1);
cfg.espera_ventosa = 0.6;

cfg.rango_seguro = [170 120 145 155 160 300];
cfg.robot.rango = cfg.rango_seguro;
cfg.vel_articular_max = 40;
cfg.vel_lineal_max = 60;
cfg.dt = 0.03;

% Mesa y área de trabajo (mesa de corte)
cfg.z_mesa = 3;
cfg.margen = 10;
cfg.margen_objetivo = 3;
cfg.margen_carga = 3;
cfg.mesa.origen = [291.2 -68.4];
cfg.mesa.giro = 25;
cfg.mesa.tam = [150 370];
cfg.alfombra = [85 535 -110 490];
cfg.anillo = [240 425];

% Objetos a apilar
cfg.tipos = struct('nombre', {'tapa 55', 'prisma 65x45', 'tapa 70'}, ...
                   'largo',  {55, 65, 70}, ...
                   'ancho',  {55, 45, 70}, ...
                   'alto',   {20, 18, 25}, ...
                   'claro',  {true, false, false}, ...
                   'redondo', {true, false, true});
cfg.n_bloques = 3;
cfg.compresion = 2;
cfg.holgura_apilado = 1;
cfg.dist_esquina = 30;
cfg.dist_min_bloques = 45;

cfg.alto_max = max([cfg.tipos.alto]);
cfg.diag_max = max(hypot([cfg.tipos.largo], [cfg.tipos.ancho]));
cfg.dist_esquina = max(cfg.dist_esquina, ceil(cfg.diag_max / 2) + 3);
cfg.dist_min_bloques = max(cfg.dist_min_bloques, ceil(cfg.diag_max) + 9);

% Alturas de la secuencia
cfg.h_aproximacion = 45;
cfg.h_transito = cfg.n_bloques * cfg.alto_max + 70;
cfg.h_transito_max = 230;

% Pose de reposo
cfg.q_reposo = [-65 20 -80 -30 90 0];

% Cámara y visión
cfg.camara.indice = 1;
cfg.camara.altura = 630;
cfg.camara.resolucion = [640 480];
cfg.vision.marcas_M = [-15.6 -12.7; 167 -19.6; 161 386.5; -12.4 385.8];   % medidas en la mesa
cfg.vision.corr_robot = [5.6 -9.5];
cfg.vision.claro = 0.6;
cfg.vision.umbral_tapa = 0.94;
cfg.vision.oscuro = 0.35;
cfg.vision.sat_sombra = 0.10;
cfg.vision.radio_marca = 10;
cfg.vision.mm_por_pixel = 1;
cfg.vision.borde = 50;

% Python y carpetas
raiz = fileparts(mfilename('fullpath'));
cfg.python = 'python';
for entorno = {fullfile(raiz, '.venv'), fullfile(fileparts(raiz), '.venv')}
    if isfile(fullfile(entorno{1}, 'Scripts', 'python.exe'))
        cfg.python = fullfile(entorno{1}, 'Scripts', 'python.exe');
        break
    end
end
cfg.robot_py = fullfile(raiz, 'robot_e6.py');
cfg.dir_corridas = fullfile(raiz, 'corridas');

% Calibraciones del laboratorio (las guarda Lab1_Calibracion.m)
cfg.dir_calibracion = fullfile(raiz, 'calibracion');
cfg.archivo_camara = fullfile(cfg.dir_calibracion, 'calibracion_camara.mat');
cfg.archivo_mesa = fullfile(cfg.dir_calibracion, 'calibracion_mesa.mat');
if isfile(cfg.archivo_mesa)
    c = load(cfg.archivo_mesa);
    cfg.mesa.origen = c.origen;
    cfg.mesa.giro = c.giro;
end
end

%% Modelo del robot
function [e6, p] = crear_e6(p)
% Modelo del DOBOT Magician E6 con el Robotics Toolbox de Corke

if nargin < 1 || isempty(p)
    p = medidas_e6();
end

L(1) = RevoluteMDH('alpha', 0,     'a', 0,    'd', p.d1, 'offset', -pi/2);
L(2) = RevoluteMDH('alpha', pi/2,  'a', 0,    'd', 0,    'offset',  pi/2);
L(3) = RevoluteMDH('alpha', 0,     'a', p.a2, 'd', 0,    'offset',  0);
L(4) = RevoluteMDH('alpha', 0,     'a', p.a3, 'd', p.d4, 'offset',  pi/2);
L(5) = RevoluteMDH('alpha', pi/2,  'a', 0,    'd', p.d5, 'offset',  0);
L(6) = RevoluteMDH('alpha', -pi/2, 'a', 0,    'd', 0,    'offset',  0);

for i = 1:6
    L(i).qlim = deg2rad([-1 1] * p.rango(i));
end

e6 = SerialLink(L, 'name', 'Magician E6', 'tool', SE3(0, 0, p.dB + p.Lv));
end

function p = medidas_e6()
% Medidas [mm] del modelo ajustadas al robot
p.d1 = 165.2;
p.a2 = 189.0;
p.a3 = 160;
p.d4 = 81.3;
p.d5 = 101;
p.dB = 69.5;
p.Lv = 0;
p.rango = [360 135 154 160 173 360];
end

function [T, M] = fk_e6(p, q)
% Cinemática directa del E6 con la tabla DH (sin el toolbox, rápida)

q = deg2rad(q(:)');
th = [q(1) - pi/2, q(2) + pi/2, q(3), q(4) + pi/2, q(5), q(6), 0];
al = [0, pi/2, 0, 0, pi/2, -pi/2, 0];
a  = [0, 0, p.a2, p.a3, 0, 0, 0];
d  = [p.d1, 0, 0, p.d4, p.d5, 0, p.dB + p.Lv];

M = zeros(4, 4, 8);
M(:, :, 1) = eye(4);
for i = 1:7
    ca = cos(al(i)); sa = sin(al(i)); ct = cos(th(i)); st = sin(th(i));
    A = [ct,      -st,      0,    a(i);
         st*ca,   ct*ca,   -sa,  -sa*d(i);
         st*sa,   ct*sa,    ca,   ca*d(i);
         0,       0,        0,    1];
    M(:, :, i+1) = M(:, :, i) * A;
end
T = M(:, :, 8);
end

function S = fk_simbolica_e6()
% Modelo simbólico del E6 con medidas genéricas

th = sym('th', [1 6], 'real');
syms d1 a2 a3 d4 d5 dT real
L = [d1 a2 a3 d4 d5 dT];

fil = {0,        0,   th(1) - pi/2,   d1
       pi/2,     0,   th(2) + pi/2,   0
       0,        a2,  th(3),          0
       0,        a3,  th(4) + pi/2,   d4
       pi/2,     0,   th(5),          d5
       -pi/2,    0,   th(6),          0
       0,        0,   0,              dT};

A = cell(1, 7);
T = sym(eye(4));
for i = 1:7
    A{i} = mdh(fil{i, :});
    T = T * A{i};
end
T = simplify(T);

S.th = th;
S.L = L;
S.A = A;
S.T = T;
S.p = T(1:3, 4);
S.JL = jacobian(S.p, L);
S.Jth = jacobian(S.p, th);
end

function A = mdh(alfa, a, theta, d)
% Matriz de una fila de la tabla (Craig): Rx(alfa) Dx(a) Rz(theta) Dz(d)
alfa = sym(alfa);
ca = cos(alfa); sa = sin(alfa); ct = cos(theta); st = sin(theta);
A = [ct,      -st,      0,    a;
     st*ca,   ct*ca,   -sa,  -sa*d;
     st*sa,   ct*sa,    ca,   ca*d;
     0,       0,        0,    1];
A = simplify(A);
end

%% Cinemática inversa
function [sol, info] = ik_e6(p, pos, yaw, q_ref)
% Cinemática inversa analítica del E6 con la ventosa apuntando hacia abajo

if nargin < 4 || isempty(q_ref)
    q_ref = zeros(1, 6);
end
D = p.dB + p.Lv;
x = pos(1); y = pos(2); z = pos(3);
R = hypot(x, y);
alfa = atan2(y, x);
sol = zeros(0, 6);
if R <= p.d4
    info.n_total = 0; info.motivo = 'punto dentro del cilindro de radio d4';
    return
end

for s1 = [1 -1]
    th1 = alfa + s1 * acos(-p.d4 / R);
    h  = [-cos(th1); -sin(th1)];
    rr = [-sin(th1);  cos(th1)];
    cu = rr' * [x; y];
    for s5 = [1 -1]
        th5 = s5 * pi/2;
        th234 = -s5 * pi/2;
        u4 = cu + s5 * p.d5;
        w4 = z + D;
        du = u4; dw = w4 - p.d1;
        c3 = (du^2 + dw^2 - p.a2^2 - p.a3^2) / (2 * p.a2 * p.a3);
        if abs(c3) > 1
            continue
        end
        for s3 = [1 -1]
            th3 = s3 * acos(c3);
            th2 = atan2(du, dw) - atan2(p.a3 * sin(th3), p.a2 + p.a3 * cos(th3));
            th4 = th234 - th2 - th3;
            yaw0 = atan2(s5 * h(2), s5 * h(1));
            th6 = yaw0 - deg2rad(yaw);
            q = [th1 th2 th3 th4 th5 th6];
            q = atan2(sin(q), cos(q));
            sol(end+1, :) = rad2deg(q); %#ok<AGROW>
        end
    end
end
info.n_total = size(sol, 1);
info.motivo = '';

extra = zeros(0, 6);
for k = 1:size(sol, 1)
    for j = [1 6]
        for d = [-360 360]
            qk = sol(k, :); qk(j) = qk(j) + d;
            extra(end+1, :) = qk; %#ok<AGROW>
        end
    end
end
sol = [sol; extra];

ok = all(abs(sol) <= p.rango + 1e-9, 2);
sol = sol(ok, :);
[~, orden] = sort(sum((sol - q_ref).^2, 2));
sol = sol(orden, :);
if isempty(sol) && isempty(info.motivo)
    info.motivo = 'fuera de alcance o de los rangos articulares';
end
end

%% Choques
function [P, r, grupo, T] = puntos_robot(p, q, paso)
% Puntos y radios que envuelven al brazo para chequear choques

if nargin < 3, paso = 12; end
[T, M] = fk_e6(p, q);
o = @(k) M(1:3, 4, k+1);
z = @(k) M(1:3, 3, k+1);

J2c = o(2) + 46 * z(2);
J3c = o(3) + 49 * z(3);
J4c = o(4) - 32 * z(4);
J5c = o(5) - 34 * z(5);
brida = o(6) + p.dB * z(6);
punta = o(6) + (p.dB + p.Lv) * z(6);
if isfield(p, 'diam_ventosa'), rv = p.diam_ventosa / 2 + 1; else, rv = 12; end
fin6 = brida - 34 * z(6);

tramos = { o(2),   J2c,      45,    1
           J2c,    J3c,      42,    1
           J3c,    J4c,      38,    2
           J4c,    o(4),     36,    3
           o(4),   J5c,      36,    3
           J5c,    o(5),     36,    3
           o(5),   fin6,     34,    3
           brida,  punta,    rv,    5 };

P = zeros(0, 3); r = zeros(0, 1); grupo = zeros(0, 1);
for i = 1:size(tramos, 1)
    A = tramos{i, 1}; B = tramos{i, 2};
    n = max(2, ceil(norm(B - A) / paso) + 1);
    s = linspace(0, 1, n)';
    P = [P; A' + s .* (B - A)']; %#ok<AGROW>
    r = [r; repmat(tramos{i, 3}, n, 1)]; %#ok<AGROW>
    grupo = [grupo; repmat(tramos{i, 4}, n, 1)]; %#ok<AGROW>
end
x6 = M(1:3, 1, 7); y6 = M(1:3, 2, 7);
a = (0:7)' * pi / 4;
anillo = (brida - 10 * z(6))' + 23 * (cos(a) * x6' + sin(a) * y6');
P = [P; anillo]; r = [r; 10 * ones(8, 1)]; grupo = [grupo; 4 * ones(8, 1)];
end

function [ok, holgura, motivo] = chequear_colision(cfg, q, obst, carga, ignorar)
% Revisa si la pose q [grados] choca con algo

if nargin < 3, obst = zeros(0, 7); end
if nargin < 4, carga = []; end
if nargin < 5, ignorar = []; end
if islogical(carga)
    if carga, carga = 0; else, carga = []; end
end
if isscalar(carga)
    t = cfg.tipos(1);
    carga = [carga t.largo t.ancho t.alto];
end
p = cfg.robot;
m = cfg.margen;
motivo = '';
holgura = inf;

% 1) rangos articulares
exceso = abs(q) - p.rango;
if any(exceso > 1e-6)
    [~, j] = max(exceso);
    ok = false; holgura = -max(exceso); motivo = sprintf('J%d fuera de rango', j);
    return
end

[P, r, g, T] = puntos_robot(p, q);

% 2) contra la mesa
dz = P(:, 3) - r - cfg.z_mesa;
dz(g == 5) = P(g == 5, 3) - cfg.z_mesa;
[h, i] = min(dz - m);
if h < holgura, holgura = h; motivo = sprintf('mesa (tramo %d)', g(i)); end

% 3) muñeca y ventosa contra la base y el hombro
mu = find(g >= 3);
rxy = hypot(P(mu, 1), P(mu, 2));
d_pie = max(rxy - 118, P(mu, 3) - 62);
d_col = max(rxy - 63, P(mu, 3) - 210);
dc = min(d_pie, d_col) - r(mu);
br = find(g == 1);
dd = sqrt((P(mu, 1) - P(br, 1)').^2 + (P(mu, 2) - P(br, 2)').^2 + (P(mu, 3) - P(br, 3)').^2) ...
    - r(mu) - r(br)';
[h, i] = min([dc; min(dd, [], 2)] - m);
if h < holgura
    holgura = h;
    if i <= numel(mu), motivo = 'base del robot'; else, motivo = 'muñeca contra el brazo'; end
end

% 4) brazo contra los bloques
for k = 1:size(obst, 1)
    if isnan(obst(k, 1)), continue; end
    usar = true(size(P, 1), 1);
    mk = m;
    if ismember(k, ignorar)
        usar = g < 5; mk = cfg.margen_objetivo;
    end
    d = dist_caja(P(usar, :), obst(k, :)) - r(usar);
    [h, ~] = min(d - mk);
    if ~isempty(h) && h < holgura, holgura = h; motivo = sprintf('bloque %d', k); end
end

% 5) la carga contra la mesa y contra los otros bloques
if ~isempty(carga)
    punta = T(1:3, 4)';
    yaw = atan2d(T(2, 1), T(1, 1)) + carga(1);
    caja = [punta(1:2), punta(3) + cfg.compresion - carga(4), carga(2:4), yaw];
    if isempty(ignorar)
        h = caja(3) - cfg.z_mesa - m;
        if h < holgura, holgura = h; motivo = 'carga contra la mesa'; end
    end
    Vc = vertices_caja(caja);
    for k = setdiff(1:size(obst, 1), ignorar)
        if isnan(obst(k, 1)), continue; end
        o = obst(k, :);
        if abs(caja(4) - caja(5)) < 1 && abs(o(4) - o(5)) < 1
            dxy = hypot(caja(1) - o(1), caja(2) - o(2)) - (caja(4) + o(4)) / 2;
            dz = max(caja(3) - (o(3) + o(6)), o(3) - (caja(3) + caja(6)));
            if dxy > 0 && dz > 0, d = hypot(dxy, dz); else, d = max(dxy, dz); end
        else
            d = min([dist_caja(Vc, o); dist_caja(vertices_caja(o), caja)]);
        end
        h = d - cfg.margen_carga;
        if h < holgura, holgura = h; motivo = sprintf('carga contra bloque %d', k); end
    end
end

ok = holgura >= 0;
if ok, motivo = ''; end
end

function d = dist_caja(P, b)
% Distancia de cada punto a una caja [x y z_abajo largo ancho alto yaw] girada en z
c = cosd(b(7)); s = sind(b(7));
v = P - [b(1) b(2) b(3) + b(6)/2];
loc = [c*v(:, 1) + s*v(:, 2), -s*v(:, 1) + c*v(:, 2), v(:, 3)];
e = max(abs(loc) - b(4:6) / 2, 0);
d = sqrt(sum(e.^2, 2));
end

function V = vertices_caja(b)
% Las 8 esquinas de una caja [x y z_abajo largo ancho alto yaw]
c = cosd(b(7)); s = sind(b(7)); l = b(4) / 2; a = b(5) / 2;
xy = [-l -a; l -a; l a; -l a] * [c s; -s c] + b(1:2);
V = [xy, repmat(b(3), 4, 1); xy, repmat(b(3) + b(6), 4, 1)];
end

%% Planificación
function plan = planificar_pick_place(cfg, B, obst)
% Secuencia completa para apilar los objetos sin chocar

if nargin < 3, obst = zeros(0, 7); end
med = medidas_bloques(cfg, B);
n = size(B, 1);
z0 = cfg.z_mesa;
cajas = [B(:, 1:2), z0 * ones(n, 1), med, B(:, 3); obst];
if ~isempty(obst)
    h_sobre = max(obst(:, 3) + obst(:, 6)) - z0 + cfg.alto_max + 40;
    if h_sobre <= cfg.h_transito_max
        cfg.h_transito = max(cfg.h_transito, h_sobre);
    end
end
plan.obst = obst;
plan.h_transito = cfg.h_transito;
[pila, plan.pila_cruza] = elegir_pila(cfg, B, med, obst);
q = cfg.q_reposo;
plan.pila = pila;
plan.medidas = med;
plan.tramos = struct('tipo', {}, 'q0', {}, 'q1', {}, 'p0', {}, 'p1', {}, 'ventosa', {}, ...
    'cajas', {}, 'carga', {}, 'giro', {}, 'ignorar', {}, 'texto', {});
ventosa = 0;

T = fk_e6(cfg.robot, q);
desde = T(1:2, 4)';
quedan = 1:n;
orden = zeros(1, n);
area = med(:, 1) .* med(:, 2);
for k = 1:n
    grandes = quedan(area(quedan) >= 0.95 * max(area(quedan)));
    [~, i] = min(hypot(B(grandes, 1) - desde(1), B(grandes, 2) - desde(2)));
    i = find(quedan == grandes(i));
    orden(k) = quedan(i);
    quedan(i) = [];
    desde = pila(1:2);
end
plan.orden = orden;

z_pila = z0;
for k = 1:n
    b = orden(k);
    xy = B(b, 1:2);
    h = med(b, 3);
    cuadrado = abs(med(b, 1) - med(b, 2)) < 1;
    p_sobre = [xy, z0 + h + cfg.h_aproximacion];
    p_pick = [xy, z0 + h - cfg.compresion];
    p_alto = [xy, z0 + cfg.h_transito];

    % 1) arriba del objeto, con la ventosa girada como el objeto
    yaws = B(b, 3) + 90 * (-3:3);
    [q1, yaw_pick] = ik_vertical(cfg, p_pick, p_alto, p_sobre, yaws, q, cajas, [], b);
    agregar_J(q1, cajas, 0, 0, [], sprintf('ir arriba del bloque %d', b));

    % 2) bajar, prender la ventosa y subir con el bloque
    agregar_L(p_pick, yaw_pick, cajas, 0, 0, b, sprintf('bajar al bloque %d', b));
    ventosa = 1;
    agregar_E(cajas, b, sprintf('agarrar el bloque %d', b));
    cajas(b, :) = NaN;
    giro = B(b, 3) - yaw_pick;
    agregar_L(p_alto, yaw_pick, cajas, b, giro, 0, sprintf('subir con el bloque %d', b));

    % 3) arriba de la pila y bajar a apoyar
    p_pila_alto = [pila(1:2), z0 + cfg.h_transito];
    p_apoyo = [pila(1:2), z_pila + cfg.holgura_apilado + h - cfg.compresion];
    if cuadrado, paso_giro = 90; else, paso_giro = 180; end
    yaws = pila(3) - giro + paso_giro * (-3:3);
    abajo = 0;
    if k > 1, abajo = orden(1:k-1); end
    [q1, yaw_place] = ik_vertical(cfg, p_apoyo, p_pila_alto, p_pila_alto, yaws, q, cajas, [giro med(b, :)], abajo);
    agregar_J(q1, cajas, b, giro, [], sprintf('llevar el bloque %d a la pila', b));
    agregar_L(p_apoyo, yaw_place, cajas, b, giro, abajo, sprintf('apoyar el bloque %d', b));

    % 4) soltar y subir
    cajas(b, :) = [pila(1:2), z_pila, med(b, :), pila(3)];
    z_pila = z_pila + h;
    ventosa = 0;
    agregar_E(cajas, orden(1:k), sprintf('soltar el bloque %d', b));
    agregar_L(p_pila_alto, yaw_place, cajas, 0, 0, orden(1:k), 'subir de la pila');
end
agregar_J(cfg.q_reposo, cajas, 0, 0, [], 'volver al reposo');

    function agregar_J(q1, cajas, carga, giro, ignorar, texto)
        ok = revisar_J(cfg, q, q1, cajas, carga_o_vacio(carga, giro, med), ignorar);
        if ok
            nuevo('J', q, q1, cajas, carga, giro, ignorar, texto);
            return
        end
        c = carga_o_vacio(carga, giro, med);
        T0 = fk_e6(cfg.robot, q); T1 = fk_e6(cfg.robot, q1);
        y0 = atan2d(T0(2, 1), T0(1, 1)); y1 = atan2d(T1(2, 1), T1(1, 1));
        p0 = T0(1:3, 4)'; p1 = T1(1:3, 4)';
        z_alto = cfg.z_mesa + cfg.h_transito + 100;
        vias = {};
        for z_v = unique([z_alto, cfg.z_mesa + cfg.h_transito], 'stable')
            vias{end+1} = {[p0(1:2), max(z_v, p0(3))], [p1(1:2), max(z_v, p1(3))], 'por arriba'}; %#ok<AGROW>
        end
        n_arriba = numel(vias);
        z_med = max(p0(3), p1(3));
        for r_in = [240 215 190 170]
            vias{end+1} = {[p0(1:2) / norm(p0(1:2)) * r_in, z_med], ...
                [p1(1:2) / norm(p1(1:2)) * r_in, z_med], 'por adentro'}; %#ok<AGROW>
        end
        for v = 1:numel(vias)
            pa = vias{v}{1}; pb = vias{v}{2};
            if hypot(p0(1), p0(2)) < hypot(pa(1), pa(2)) + 5 && v > n_arriba, continue; end
            [Qa, oka] = recta_L(cfg, q, pa, y0, cajas, c, ignorar);
            if ~oka, continue; end
            qa = Qa(end, :);
            okc = false;
            for qb = ik_e6(cfg.robot, pb, y1, qa)'
                qb = qb'; %#ok<FXSET>
                if ~chequear_colision(cfg, qb, cajas, c, []), continue; end
                if ~revisar_J(cfg, qa, qb, cajas, c, []), continue; end
                [Qc, okc] = recta_L(cfg, qb, p1, y1, cajas, c, ignorar);
                if okc, break; end
            end
            if ~okc, continue; end
            if max(abs(qa - q)) > 1e-3
                nuevo('L', q, qa, cajas, carga, giro, ignorar, [texto ' (' vias{v}{3} ': ir)']);
            end
            nuevo('J', qa, qb, cajas, carga, giro, [], [texto ' (' vias{v}{3} ')']);
            nuevo('L', qb, Qc(end, :), cajas, carga, giro, ignorar, [texto ' (' vias{v}{3} ': llegar)']);
            return
        end
        motivo = '';
        for s = linspace(0, 1, 60)
            [okc, ~, motivo] = chequear_colision(cfg, q + s * (q1 - q), cajas, c, ignorar);
            if ~okc, break; end
        end
        error('No encuentro un camino libre para: %s (de %s a %s, choca: %s)', texto, ...
            mat2str(round(q)), mat2str(round(q1)), motivo);
    end

    function agregar_L(p1, yaw, cajas, carga, giro, ignorar, texto)
        [Q, ok, motivo] = recta_L(cfg, q, p1, yaw, cajas, carga_o_vacio(carga, giro, med), ignorar);
        if ~ok
            error('El tramo recto "%s" no se puede hacer: %s', texto, motivo);
        end
        nuevo('L', q, Q(end, :), cajas, carga, giro, ignorar, texto);
    end

    function agregar_E(cajas, ignorar, texto)
        nuevo('E', q, q, cajas, 0, 0, ignorar, texto);
    end

    function nuevo(tipo, q0, q1, cajas, carga, giro, ignorar, texto)
        T0 = fk_e6(cfg.robot, q0); T1 = fk_e6(cfg.robot, q1);
        t = struct('tipo', tipo, 'q0', q0, 'q1', q1, 'p0', T0(1:3, 4)', 'p1', T1(1:3, 4)', ...
            'ventosa', ventosa, 'cajas', cajas, 'carga', carga, 'giro', giro, ...
            'ignorar', ignorar, 'texto', texto);
        plan.tramos(end+1) = t;
        q = q1;
    end
end

function c = carga_o_vacio(carga, giro, med)
% Lo que lleva la ventosa para chequear_colision: [giro largo ancho alto]
if carga > 0, c = [giro med(carga, :)]; else, c = []; end
end

function [q, yaw] = ik_vertical(cfg, p_bajo, p_alto, p_dar, yaws, q_prev, cajas, carga, ignorar)
% Pose arriba de un punto de agarre o de apoyo
peso = [1.5 1 1 1 1 0.5];
cand = zeros(0, 7);
for y = yaws
    sol = ik_e6(cfg.robot, p_bajo, y, q_prev);
    cand = [cand; sol, repmat(y, size(sol, 1), 1)]; %#ok<AGROW>
end
[~, ord] = sort(sum(peso .* abs(cand(:, 1:6) - q_prev), 2));
for i = ord'
    qb = cand(i, 1:6); y = cand(i, 7);
    if ~chequear_colision(cfg, qb, cajas, carga, ignorar), continue; end
    [Q, ok, ~, P] = recta_L(cfg, qb, p_alto, y, cajas, carga, ignorar, 4);
    if ~ok, continue; end
    [~, j] = min(vecnorm(P - p_dar, 2, 2));
    [Q2, ok2] = recta_L(cfg, Q(j, :), p_dar, y, cajas, carga, ignorar);
    if ok2 && chequear_colision(cfg, Q2(end, :), cajas, carga, [])
        q = Q2(end, :); yaw = y;
        return
    end
end
error(['No hay forma de bajar en vertical a (%.0f, %.0f, %.0f) sin chocar. Está a %.0f mm ' ...
    'del eje de J1 y con la ventosa vertical solo se llega entre unos 230 y 440 mm ' ...
    '(270 y 450 si la ventosa mide menos de 20 mm). Acercar o alejar el objeto.'], ...
    p_bajo(1), p_bajo(2), p_bajo(3), hypot(p_bajo(1), p_bajo(2)));
end

function ok = revisar_J(cfg, q0, q1, cajas, c, ignorar)
% Revisa la recta articular cada 2 grados como mucho (c: lo que lleva la ventosa)
n = max(2, ceil(max(abs(q1 - q0)) / 2) + 1);
ok = true;
for s = linspace(0, 1, n)
    if ~chequear_colision(cfg, q0 + s * (q1 - q0), cajas, c, ignorar)
        ok = false; return
    end
end
end

function [pila, cruza] = elegir_pila(cfg, B, med, obst)
% Esquina libre de la mesa donde entra la pila entera sin chocar
n = size(B, 1);
d = cfg.dist_esquina;
W = cfg.mesa.tam(1); H = cfg.mesa.tam(2);
cand = [d d; W-d d; W-d H-d; d H-d];
[u, v] = meshgrid(d:10:W-d, d:10:H-d);
resto = [u(:) v(:)];
dist_esq = min(hypot(resto(:, 1) - cand(:, 1)', resto(:, 2) - cand(:, 2)'), [], 2);
[~, ord] = sort(dist_esq);
cand = [cand; resto(ord, :)];
xy = mesa_a_robot(cfg, cand);
if isfield(cfg, 'alfombra')
    a = cfg.alfombra; m = d;
    [x, y] = meshgrid(a(1)+m:10:a(2)-m, a(3)+m:10:a(4)-m);
    extra = [x(:) y(:)];
    r = hypot(extra(:, 1), extra(:, 2));
    extra = extra(r >= cfg.anillo(1) & r <= cfg.anillo(2), :);
    uv = robot_a_mesa(cfg, extra);
    fuera = uv(:, 1) < 0 | uv(:, 1) > W | uv(:, 2) < 0 | uv(:, 2) > H;
    extra = extra(fuera, :);
    centro = mesa_a_robot(cfg, [W H] / 2);
    [~, o2] = sort(hypot(extra(:, 1) - centro(1), extra(:, 2) - centro(2)));
    xy = [xy; extra(o2, :)];
end
cajas = [B(:, 1:2), cfg.z_mesa * ones(n, 1), med, B(:, 3); obst];
lejos_obst = cfg.diag_max / 2 + 15;
[~, o] = sort(med(:, 1) .* med(:, 2), 'descend');
h = med(o, 3)';
z_niveles = cfg.z_mesa + [0 cumsum(h(1:end-1))] + cfg.holgura_apilado + h - cfg.compresion;
mejor = inf; pila = [];
cruza = 0;
if isfield(cfg, 'pila_cruzar') && cfg.pila_cruzar && ~isempty(obst)
    n_cruza = zeros(size(xy, 1), 1);
    for i = 1:size(xy, 1)
        for b = 1:n
            n_cruza(i) = n_cruza(i) + cruza_obstaculo(B(b, 1:2), xy(i, :), obst);
        end
    end
    costos = sum(hypot(B(:, 1)' - xy(:, 1), B(:, 2)' - xy(:, 2)), 2);
    [~, ord] = sortrows([-n_cruza costos]);
    for i = ord(n_cruza(ord) > 0)'
        if sirve(xy(i, :))
            pila = [xy(i, :), cfg.mesa.giro]; cruza = n_cruza(i);
            return
        end
    end
    fprintf('No se puede armar la pila del otro lado del obstáculo: va donde siempre.\n');
end
for i = 1:size(xy, 1)
    if i > 4 && ~isempty(pila), break; end
    if min(hypot(B(:, 1) - xy(i, 1), B(:, 2) - xy(i, 2))) < cfg.dist_min_bloques, continue; end
    if dist_planta(xy(i, :), obst) < lejos_obst, continue; end
    alcanza = true;
    for z = [z_niveles, cfg.z_mesa + cfg.h_transito]
        sol = ik_e6(cfg.robot, [xy(i, :) z], cfg.mesa.giro, []);
        libre = false;
        for s = 1:size(sol, 1)
            if chequear_colision(cfg, sol(s, :), cajas, [], 0), libre = true; break; end
        end
        if ~libre, alcanza = false; break; end
    end
    if ~alcanza, continue; end
    costo = sum(hypot(B(:, 1) - xy(i, 1), B(:, 2) - xy(i, 2)));
    if costo >= mejor, continue; end
    if ~bajada_vertical(cfg, [xy(i, :) z_niveles(1)], cajas), continue; end
    mejor = costo; pila = [xy(i, :), cfg.mesa.giro];
end
if isempty(pila)
    error(['No encuentro dónde armar la pila: correr los objetos para dejar libre ' ...
        'una esquina de la alfombra, la más cercana al robot.']);
end

    function ok = sirve(p)
        % Mismo chequeo que el lazo de abajo para un lugar p
        ok = false;
        if min(hypot(B(:, 1) - p(1), B(:, 2) - p(2))) < cfg.dist_min_bloques, return; end
        if dist_planta(p, obst) < lejos_obst, return; end
        for zz = [z_niveles, cfg.z_mesa + cfg.h_transito]
            sol2 = ik_e6(cfg.robot, [p zz], cfg.mesa.giro, []);
            libre2 = false;
            for s2 = 1:size(sol2, 1)
                if chequear_colision(cfg, sol2(s2, :), cajas, [], 0), libre2 = true; break; end
            end
            if ~libre2, return; end
        end
        ok = bajada_vertical(cfg, [p z_niveles(1)], cajas);
    end
end

function c = cruza_obstaculo(a, b, obst)
% Si el segmento de a a b pasa por arriba de algún obstáculo (en planta)
c = false;
t = linspace(0, 1, 60)';
P = a + t .* (b - a);
for k = 1:size(obst, 1)
    o = obst(k, :);
    R = [cosd(o(7)) -sind(o(7)); sind(o(7)) cosd(o(7))];
    L = (P - o(1:2)) * R;
    if any(abs(L(:, 1)) < o(4) / 2 & abs(L(:, 2)) < o(5) / 2), c = true; return; end
end
end

function d = dist_planta(p, obst)
% Distancia en planta del punto p al borde de la caja más cercana (0 adentro)
d = inf;
for k = 1:size(obst, 1)
    o = obst(k, :);
    R = [cosd(o(7)) -sind(o(7)); sind(o(7)) cosd(o(7))];
    L = abs((p - o(1:2)) * R) - o(4:5) / 2;
    d = min(d, norm(max(L, 0)));
end
end

function plan = planificar_movimiento(cfg, q0, p1, yaw, obst)
% Lleva la punta de la pose q0 al punto p1 sin chocar
if nargin < 5, obst = zeros(0, 7); end
plan.tramos = struct('tipo', {}, 'q0', {}, 'q1', {}, 'p0', {}, 'p1', {}, 'ventosa', {}, ...
    'cajas', {}, 'carga', {}, 'giro', {}, 'ignorar', {}, 'texto', {});
plan.directo_libre = true;
plan.medidas = zeros(0, 3);

q1 = ik_libre(cfg, p1, yaw, q0, obst);
if libre_J(cfg, q0, q1, obst)
    agregar('J', q0, q1, 'recta articular directa');
    return
end
plan.directo_libre = false;
T0 = fk_e6(cfg.robot, q0);
p0 = T0(1:3, 4)';
y0 = atan2d(T0(2, 1), T0(1, 1));
z_alto = max([obst(:, 3) + obst(:, 6); p0(3); p1(3)]) + cfg.margen + 30;
for intento = 1:3
    [Qa, oka] = recta_L(cfg, q0, [p0(1:2) z_alto], y0, obst, [], []);
    qa = Qa(end, :);
    qb = ik_libre(cfg, [p1(1:2) z_alto], yaw, qa, obst);
    [Qc, okc] = recta_L(cfg, qb, p1, yaw, obst, [], []);
    if oka && okc && libre_J(cfg, qa, qb, obst)
        agregar('L', q0, qa, 'subir');
        agregar('J', qa, qb, 'cruzar por arriba');
        agregar('L', qb, Qc(end, :), 'bajar');
        return
    end
    z_alto = z_alto + 40;
end
error('No encuentro un camino libre.');

    function agregar(tipo, qi, qf, texto)
        Ti = fk_e6(cfg.robot, qi); Tf = fk_e6(cfg.robot, qf);
        plan.tramos(end+1) = struct('tipo', tipo, 'q0', qi, 'q1', qf, 'p0', Ti(1:3, 4)', ...
            'p1', Tf(1:3, 4)', 'ventosa', 0, 'cajas', obst, 'carga', 0, 'giro', 0, ...
            'ignorar', [], 'texto', texto);
    end
end

function q = ik_libre(cfg, p, yaw, q_ref, obst)
sol = ik_e6(cfg.robot, p, yaw, q_ref);
for s = 1:size(sol, 1)
    if chequear_colision(cfg, sol(s, :), obst), q = sol(s, :); return; end
end
error('El punto (%.0f, %.0f, %.0f) no se alcanza sin chocar.', p(1), p(2), p(3));
end

function ok = libre_J(cfg, q0, q1, obst)
n = max(2, ceil(max(abs(q1 - q0)) / 2) + 1);
ok = true;
for s = linspace(0, 1, n)
    if ~chequear_colision(cfg, q0 + s * (q1 - q0), obst), ok = false; return; end
end
end

function [ok, q, yaw] = bajada_vertical(cfg, p_bajo, cajas, yaws)
% Se puede bajar y subir en recta por el punto p_bajo
if nargin < 3, cajas = zeros(0, 7); end
if nargin < 4 || isempty(yaws), yaws = cfg.mesa.giro + 90 * (-2:2); end
ok = false; q = []; yaw = NaN;
p_alto = [p_bajo(1:2), cfg.z_mesa + cfg.h_transito];
for y = yaws
    sol = ik_e6(cfg.robot, p_bajo, y, []);
    for s = 1:size(sol, 1)
        if ~chequear_colision(cfg, sol(s, :), cajas, [], 0), continue; end
        [Q, ok] = recta_L(cfg, sol(s, :), p_alto, y, cajas, [], 0, 4);
        if ok, q = Q(1, :); yaw = y; return; end
    end
end
end

function [Q, ok, motivo, P] = recta_L(cfg, q0, p1, yaw, cajas, carga, ignorar, paso)
% Recta de la punta desde la pose q0 hasta p1 con la ventosa hacia abajo
if nargin < 8, paso = 2; end
T0 = fk_e6(cfg.robot, q0);
p0 = T0(1:3, 4)';
n = max(2, ceil(norm(p1 - p0) / paso) + 1);
s = linspace(0, 1, n)';
P = p0 + s .* (p1 - p0);
Q = zeros(n, 6);
Q(1, :) = q0;
ok = true; motivo = '';
for k = 2:n
    sol = ik_e6(cfg.robot, P(k, :), yaw, Q(k-1, :));
    if isempty(sol)
        ok = false; motivo = 'fuera de alcance'; Q = Q(1:k-1, :); return
    end
    Q(k, :) = sol(1, :);
    if max(abs(Q(k, :) - Q(k-1, :))) > 5
        ok = false; motivo = 'la IK cambia de rama'; return
    end
    [libre, ~, m] = chequear_colision(cfg, Q(k, :), cajas, carga, ignorar);
    if ~libre
        ok = false; motivo = m; return
    end
end
end

%% Trayectoria
function tr = trayectoria(cfg, plan)
% Pasa el plan a una trayectoria muestreada cada cfg.dt segundos

dt = cfg.dt;
t = 0; q = plan.tramos(1).q0; idx = 1; ven = 0;
for k = 1:numel(plan.tramos)
    tk = plan.tramos(k);
    switch tk.tipo
        case 'J'
            T = max(1.875 * max(abs(tk.q1 - tk.q0)) / cfg.vel_articular_max, 0.5);
            [s, n] = ley(T, dt);
            Q = tk.q0 + s .* (tk.q1 - tk.q0);
        case 'L'
            T = max(1.875 * norm(tk.p1 - tk.p0) / cfg.vel_lineal_max, 0.5);
            Tq = fk_e6(cfg.robot, tk.q1);
            yaw = atan2d(Tq(2, 1), Tq(1, 1));
            for intento = 1:5
                [s, n] = ley(T, dt);
                Q = zeros(n, 6); Q(1, :) = tk.q0;
                for i = 2:n
                    sol = ik_e6(cfg.robot, tk.p0 + s(i) * (tk.p1 - tk.p0), yaw, Q(i-1, :));
                    Q(i, :) = sol(1, :);
                end
                vmax = max(abs(diff(Q)) / dt, [], 'all');
                if vmax <= cfg.vel_articular_max, break; end
                T = T * vmax / cfg.vel_articular_max * 1.05;
            end
        case 'E'
            n = round(cfg.espera_ventosa / dt) + 1;
            Q = repmat(tk.q0, n, 1);
    end
    t = [t; t(end) + (1:n-1)' * dt]; %#ok<AGROW>
    q = [q; Q(2:end, :)]; %#ok<AGROW>
    idx = [idx; repmat(k, n - 1, 1)]; %#ok<AGROW>
    ven = [ven; repmat(tk.ventosa, n - 1, 1)]; %#ok<AGROW>
end
tr.t = t;
tr.q = q;
tr.qd = [zeros(1, 6); diff(q) / dt];
tr.tramo = idx;
tr.ventosa = ven;
tr.p = zeros(numel(t), 3);
for i = 1:numel(t)
    Ti = fk_e6(cfg.robot, q(i, :));
    tr.p(i, :) = Ti(1:3, 4)';
end
end

function [s, n] = ley(T, dt)
% Ley horaria de quinto grado con velocidad y aceleración nulas en los extremos
n = ceil(T / dt) + 1;
tau = linspace(0, 1, n)';
s = 10 * tau.^3 - 15 * tau.^4 + 6 * tau.^5;
end

function [holgura, motivo] = verificar_trayectoria(cfg, plan, tr)
% Chequea choques en cada muestra de la trayectoria
N = numel(tr.t);
holgura = zeros(N, 1);
motivos = cell(N, 1);
for i = 1:N
    tk = plan.tramos(tr.tramo(i));
    carga = [];
    if tk.carga > 0, carga = [tk.giro plan.medidas(tk.carga, :)]; end
    [~, holgura(i), motivos{i}] = chequear_colision(cfg, tr.q(i, :), tk.cajas, carga, tk.ignorar);
end
[~, j] = min(holgura);
motivo = motivos{j};
end

%% Mesa y objetos
function xy = mesa_a_robot(cfg, uv)
% Pasa puntos de la terna de la mesa {M} a la terna {0} del robot
c = cosd(cfg.mesa.giro); s = sind(cfg.mesa.giro);
xy = cfg.mesa.origen + uv * [c s; -s c];
end

function uv = robot_a_mesa(cfg, xy)
% Inversa de mesa_a_robot: de {0} a la terna de la mesa {M}
c = cosd(cfg.mesa.giro); s = sind(cfg.mesa.giro);
uv = (xy - cfg.mesa.origen) * [c -s; s c];
end

function M = medidas_bloques(cfg, B)
% Largo, ancho y alto [mm] de cada objeto según su tipo
n = size(B, 1);
if size(B, 2) >= 4, tipo = B(:, 4); else, tipo = ones(n, 1); end
t = cfg.tipos;
M = [[t(tipo).largo]', [t(tipo).ancho]', [t(tipo).alto]'];
M = reshape(M, n, 3);
end

function B = bloques_al_azar(cfg, n, semilla, tipos)
% Escena de prueba: n objetos en lugares y giros al azar
if nargin < 2 || isempty(n), n = cfg.n_bloques; end
if nargin >= 3 && ~isempty(semilla), rng(semilla); end
if nargin < 4 || isempty(tipos), tipos = mod(0:n-1, numel(cfg.tipos)) + 1; end
B = zeros(0, 4);
intentos = 0;
while size(B, 1) < n
    intentos = intentos + 1;
    if intentos > 10000, error('No entran %d objetos en la mesa.', n); end
    if mod(intentos, 2000) == 0, B = zeros(0, 4); end
    t = cfg.tipos(tipos(size(B, 1) + 1));
    borde = hypot(t.largo, t.ancho) / 2 + 3;
    uv = borde + rand(1, 2) .* (cfg.mesa.tam - 2 * borde);
    xy = mesa_a_robot(cfg, uv);
    if ~isempty(B)
        dB = hypot([cfg.tipos(B(:, 4)).largo], [cfg.tipos(B(:, 4)).ancho])';
        sep = max(45, ceil((dB + hypot(t.largo, t.ancho)) / 2) + 9);
        if any(hypot(B(:, 1) - xy(1), B(:, 2) - xy(2)) < sep), continue; end
    end
    if t.largo == t.ancho
        yaw = cfg.mesa.giro + 90 * rand - 45;
    else
        yaw = cfg.mesa.giro + 180 * rand - 90;
    end
    B(end+1, :) = [xy, yaw, tipos(size(B, 1) + 1)]; %#ok<AGROW>
end
end

%% Visión
function [cam, H_nom] = camara_nominal(cfg)
% Modelo pinhole de la cámara cenital en su posición nominal
ancho = cfg.camara.resolucion(1); alto = cfg.camara.resolucion(2);
f = 600;
cam.K = [f 0 ancho/2 + 0.5; 0 f alto/2 + 0.5; 0 0 1];
cam.R = [0 1 0; 1 0 0; 0 0 -1];
cam.C = [cfg.mesa.tam(1) / 2; cfg.mesa.tam(2) / 2; cfg.camara.altura];
Rt = cam.R';
H_nom = cam.K * [Rt(:, 1), Rt(:, 2), -Rt * cam.C];
end

function [B_M, info] = detectar_bloques(cfg, im, H_nom)
% Encuentra los objetos en la foto cenital (sin el IPT)

if isinteger(im), im = double(im) / 255; end
tipos = cfg.tipos;
plantas = [tipos.largo] .* [tipos.ancho];
W = cfg.mesa.tam(1); H = cfg.mesa.tam(2);
M = cfg.vision.marcas_M';
[alto, ancho, ~] = size(im);

% 1) marcas
g = imono(im);
if size(im, 3) == 3
    vmax = max(im, [], 3); sat = vmax - min(im, [], 3);
    bw = iclose(ismooth(vmax, 1) < 0.52 & sat < 0.10, kcircle(2)) > 0.5;
else
    bw = g < 0.45 * median(g(:));
end
pred = homtrans(H_nom, M);
esc = vecnorm(homtrans(H_nom, M + [1; 0]) - pred);
a_marca = pi * (cfg.vision.radio_marca * esc).^2;
f = iblobs(bw, 'class', 1, 'area', [0.25 * min(a_marca), 3 * max(a_marca)], 'boundary');
if isempty(f), error('No encuentro ninguna marca.'); end
cand = [[f.uc]; [f.vc]];
circ = [f.circularity];
marcas_px = zeros(2, size(M, 2));
for k = 1:size(M, 2)
    d = vecnorm(cand - pred(:, k));
    d(circ < 0.45 | [f.area] < 0.3 * a_marca(k) | [f.area] > 2.5 * a_marca(k)) = inf;
    [dm, i] = min(d);
    if isempty(dm) || dm > 60
        error('No encuentro la marca %d (debería estar cerca de (%.0f, %.0f) px).', k, pred(1, k), pred(2, k));
    end
    marcas_px(:, k) = cand(:, i);
end

% 2) homografía de la imagen a la mesa
Hm = homografia_dlt(marcas_px, M);
err_marcas = vecnorm(homtrans(Hm, marcas_px) - M);

% 3) vista desde arriba
paso = cfg.vision.mm_por_pixel; borde = cfg.vision.borde;
toda = isfield(cfg.vision, 'toda_alfombra') && cfg.vision.toda_alfombra && isfield(cfg, 'alfombra');
if toda
    a = cfg.alfombra;
    esq = robot_a_mesa(cfg, [a(1) a(3); a(2) a(3); a(2) a(4); a(1) a(4)]);
    us = floor(min(esq(:, 1))):paso:ceil(max(esq(:, 1)));
    vs = floor(min(esq(:, 2))):paso:ceil(max(esq(:, 2)));
else
    us = -borde:paso:W + borde; vs = -borde:paso:H + borde;
end
[U, V] = meshgrid(us, vs);
P = homtrans(inv(Hm), [U(:)'; V(:)']);
rect = zeros(numel(vs), numel(us), 3);
for c = 1:3
    rect(:, :, c) = reshape(interp2(im(:, :, c), P(1, :), P(2, :), 'linear', 0), size(U));
end

% 4) píxeles que no son mesa de corte
dentro = toda | (U > -borde + 3 & U < W + borde - 3 & V > -borde + 3 & V < H + borde - 3);
for k = 1:size(M, 2)
    dentro = dentro & hypot(U - M(1, k), V - M(2, k)) > 2.7 * cfg.vision.radio_marca;
end
if isfield(cfg, 'alfombra')
    P0 = mesa_a_robot(cfg, [U(:) V(:)]);
    a = cfg.alfombra;
    sobre = P0(:, 1) > a(1) + 5 & P0(:, 1) < a(2) - 5 & P0(:, 2) > a(3) + 5 & P0(:, 2) < a(4) - 5;
    dentro = dentro & reshape(sobre, size(U));
end
fondo = zeros(1, 1, 3);
for c = 1:3
    canal = rect(:, :, c);
    fondo(c) = median(canal(dentro));
end
D = sqrt(sum((rect - fondo).^2, 3));
D(~dentro) = 0;
umbral = min(max(otsu(D), 0.12), 0.2);
mascara = iopen(D > umbral, kcircle(2)) > 0.5;

% 5) giro, centro y tipo de cada objeto
vr = max(rect, [], 3); sr = vr - min(rect, [], 3);
hsv_r = rgb2hsv(min(max(rect, 0), 1)); tono_r = hsv_r(:, :, 1) * 360;
hsv_f = rgb2hsv(reshape(fondo, 1, 1, 3)); tono_fondo = hsv_f(1) * 360;
kx = ksobel();
a_min = 0.5 * min(plantas) / paso^2; a_max = 8 * max(plantas) / paso^2;
[etiq, ~] = ilabel(mascara);
a_obst = 150000 / paso^2;
fb = iblobs(mascara, 'class', 1, 'area', [a_min a_obst]);
nadir = homtrans(Hm, [(ancho + 1) / 2; (alto + 1) / 2]);
Hc = cfg.camara.altura;
B_M = zeros(0, 4);
cajas = zeros(0, 6);
obst = zeros(0, 5);
obst_color = zeros(0, 3);
for k = 1:numel(fb)
    sel = etiq == fb(k).label;
    sel0 = sel;
    brillo = median(vr(sel));
    solo_arriba = false;
    if brillo > cfg.vision.claro
        arriba = sel & vr > cfg.vision.umbral_tapa;
        arriba = iopen(iclose(arriba, kcircle(4)) > 0.5, kcircle(4)) > 0.5;
        arriba = mayor_componente(arriba);
        if nnz(arriba) > 0.3 * nnz(sel), sel = arriba; solo_arriba = true; end
    elseif brillo < cfg.vision.oscuro
        negro = sel & sr < cfg.vision.sat_sombra & vr < 0.45;
        negro = mayor_componente(iclose(iopen(negro, kcircle(1)) > 0.5, kcircle(2)) > 0.5);
        if nnz(negro) > 0.5 * nnz(sel), sel = negro; end
    end
    Ms = ismooth(double(sel), 1);
    gx = conv2(Ms, kx, 'same'); gy = conv2(Ms, kx', 'same');
    g2 = gx.^2 + gy.^2;
    giro = rad2deg(angle(sum(g2(:) .* exp(4i * atan2(gy(:), gx(:)))))) / 4;
    giro = mod(giro + 45, 90) - 45;
    [cx, cy, lados] = rectangulo_con_giro(U(sel), V(sel), giro);
    R = [cosd(giro) -sind(giro); sind(giro) cosd(giro)];
    mejor = inf;
    if brillo > cfg.vision.claro, color = 1; elseif brillo < cfg.vision.oscuro, color = 0; else, color = -1; end
    for t = 1:numel(tipos)
        if isfield(tipos, 'claro') && color >= 0 && tipos(t).claro ~= color, continue; end
        h = tipos(t).alto;
        kt = Hc / (Hc - h);
        if solo_arriba
            c = nadir + ([cx; cy] - nadir) / kt;
        else
            c = nadir + ([cx; cy] - nadir) * 2 * (Hc - h) / (2 * Hc - h);
        end
        for vuelta = [0 90]
            d = [tipos(t).largo tipos(t).ancho];
            if vuelta, d = fliplr(d); end
            if solo_arriba
                esperado = kt * d;
            else
                esperado = lados_vistos(R' * c, R' * nadir, d, kt);
            end
            costo = norm((lados - esperado) ./ esperado);
            if costo < mejor
                mejor = costo; tipo = t; centro = c; yaw = giro + vuelta;
            end
        end
    end
    if mejor > 0.35 || fb(k).area > a_max
        verde = abs(mod(tono_r - tono_fondo + 180, 360) - 180) < 35 & sr > 0.06;
        s1 = mayor_componente(iopen(sel0 & ~verde, kcircle(3)) > 0.5);
        if nnz(s1) > 0.3 * nnz(sel0), sel0 = s1; end
        du = U(sel0) - mean(U(sel0)); dv = V(sel0) - mean(V(sel0));
        g0 = 0.5 * atan2d(2 * mean(du .* dv), mean(du.^2) - mean(dv.^2));
        [ox, oy, ol] = rectangulo_con_giro(U(sel0), V(sel0), g0);
        if min(ol) >= 25
            obst(end+1, :) = [ox oy g0 ol]; %#ok<AGROW>
            rgb = reshape(rect, [], 3);
            obst_color(end+1, :) = median(rgb(sel0(:), :), 1); %#ok<AGROW>
        end
        continue
    end
    if tipos(tipo).largo == tipos(tipo).ancho
        yaw = mod(yaw + 45, 90) - 45;
    else
        yaw = mod(yaw + 90, 180) - 90;
    end
    B_M(end+1, :) = [centro', yaw, tipo]; %#ok<AGROW>
    cajas(end+1, :) = [cx cy giro lados solo_arriba]; %#ok<AGROW>
end

info.marcas_px = marcas_px;
info.marcas_pred = pred;
info.err_marcas = err_marcas;
info.H = Hm;
info.rect = rect;
info.us = us; info.vs = vs;
info.D = D; info.umbral = umbral;
info.mascara = mascara;
info.nadir = nadir;
info.cajas = cajas;
info.obst = obst;
info.obst_color = obst_color;
end

function b = mayor_componente(b)
% Se queda con la mancha más grande de la máscara
if ~any(b(:)), return; end
L = ilabel(b);
n = accumarray(L(b), 1);
[~, i] = max(n);
b = L == i;
end

function l = lados_vistos(c, n, d, k)
% Lados del rectángulo que ve la cámara para una caja de base d
arriba = n + k * (c - n);
lo = min(c' - d / 2, arriba' - k * d / 2);
hi = max(c' + d / 2, arriba' + k * d / 2);
l = hi - lo;
end

function [cx, cy, lados] = rectangulo_con_giro(x, y, giro)
% Rectángulo girado 'giro' grados que encierra los puntos
R = [cosd(giro) -sind(giro); sind(giro) cosd(giro)];
Q = [x(:) y(:)] * R;
lo = min(Q); hi = max(Q);
lados = hi - lo + 1;
centro = R * ((lo + hi)' / 2);
cx = centro(1); cy = centro(2);
end

function H = homografia_dlt(p1, p2)
% Homografía que lleva los puntos p1 a p2 (2 x N, N >= 4)
[T1, q1] = normalizar(p1);
[T2, q2] = normalizar(p2);
n = size(p1, 2);
A = zeros(2 * n, 9);
for i = 1:n
    x = [q1(:, i); 1]';
    u = q2(1, i); v = q2(2, i);
    A(2*i - 1, :) = [x, zeros(1, 3), -u * x];
    A(2*i, :) = [zeros(1, 3), x, -v * x];
end
[~, ~, Vs] = svd(A);
Hn = reshape(Vs(:, end), 3, 3)';
H = T2 \ Hn * T1;
H = H / H(3, 3);
end

function [T, q] = normalizar(p)
% Centro en el origen y distancia media sqrt(2)
c = mean(p, 2);
s = sqrt(2) / mean(vecnorm(p - c));
T = [s 0 -s * c(1); 0 s -s * c(2); 0 0 1];
q = s * (p - c);
end

function [im, gt] = generar_escena(cfg, B_M, semilla, mov)
% Foto cenital sintética de la mesa con los bloques
if nargin >= 3 && ~isempty(semilla), rng(semilla); end
if nargin < 4 || isempty(mov)
    mov = [15 * (2 * rand(1, 3) - 1), 2 * (2 * rand(1, 2) - 1), 5 * (2 * rand - 1)];
end
cam = camara_nominal(cfg);
Rm = giro_x(mov(4)) * giro_y(mov(5)) * giro_z(mov(6));
cam.R = cam.R * Rm;
cam.C = cam.C + mov(1:3)';
ancho = cfg.camara.resolucion(1); alto = cfg.camara.resolucion(2);
med = medidas_bloques(cfg, B_M);

[uu, vv] = meshgrid(1:ancho, 1:alto);
d = cam.R * (cam.K \ [uu(:)'; vv(:)'; ones(1, numel(uu))]);
C = cam.C;
t_mesa = -C(3) ./ d(3, :);
X = C(1) + t_mesa .* d(1, :);
Y = C(2) + t_mesa .* d(2, :);

W = cfg.mesa.tam(1); H = cfg.mesa.tam(2);
col = repmat([0.86; 0.85; 0.82], 1, numel(X));
en_mesa = X > -30 & X < W + 30 & Y > -30 & Y < H + 30;
col(:, en_mesa) = repmat([0.42; 0.62; 0.48], 1, nnz(en_mesa));
linea = en_mesa & (abs(mod(X + 5, 10) - 5) < 0.4 | abs(mod(Y + 5, 10) - 5) < 0.4);
col(:, linea) = repmat([0.33; 0.5; 0.38], 1, nnz(linea));
for k = 1:size(cfg.vision.marcas_M, 1)
    m = hypot(X - cfg.vision.marcas_M(k, 1), Y - cfg.vision.marcas_M(k, 2)) < cfg.vision.radio_marca;
    col(:, m) = repmat([0.05; 0.05; 0.06], 1, nnz(m));
end

% objetos claros casi blancos, los demás casi negros (sin 'claro': colores)
paleta = [0.85 0.15 0.12; 0.15 0.3 0.8; 0.95 0.8 0.1; 0.9 0.45 0.1; 0.55 0.2 0.65];
t_min = inf(1, numel(X));
for b = 1:size(B_M, 1)
    tb = cfg.tipos(B_M(b, 4));
    if isfield(tb, 'claro') && tb.claro
        color = [0.97 0.97 0.96];
    elseif isfield(tb, 'claro')
        color = [0.13 0.13 0.14];
    else
        color = paleta(mod(b - 1, 5) + 1, :);
    end
    c = cosd(B_M(b, 3)); s = sind(B_M(b, 3));
    Rb = [c -s 0; s c 0; 0 0 1];
    o = Rb' * (C - [B_M(b, 1:2)'; 0]);
    dl = Rb' * d;
    if isfield(tb, 'redondo') && tb.redondo
        r = med(b, 1) / 2; h = med(b, 3);
        t_tapa = (h - o(3)) ./ dl(3, :);
        en_tapa = (o(1) + t_tapa .* dl(1, :)).^2 + (o(2) + t_tapa .* dl(2, :)).^2 <= r^2 & t_tapa > 0;
        a = dl(1, :).^2 + dl(2, :).^2;
        bb = 2 * (o(1) * dl(1, :) + o(2) * dl(2, :));
        disc = bb.^2 - 4 * a * (o(1)^2 + o(2)^2 - r^2);
        t_lado = (-bb - sqrt(max(disc, 0))) ./ (2 * a);
        z_lado = o(3) + t_lado .* dl(3, :);
        en_lado = disc >= 0 & z_lado >= 0 & z_lado <= h & t_lado > 0;
        tin = inf(1, numel(X));
        tin(en_lado) = t_lado(en_lado);
        tin(en_tapa) = min(tin(en_tapa), t_tapa(en_tapa));
        pega = isfinite(tin) & tin < t_min;
        nx = (o(1) + tin .* dl(1, :)) / r;
        luz = 0.62 + 0.13 * abs(nx);
        luz(en_tapa & tin == t_tapa) = 1;
    else
        lo = [-med(b, 1:2)' / 2; 0]; hi = [med(b, 1:2)' / 2; med(b, 3)];
        t1 = (lo - o) ./ dl; t2 = (hi - o) ./ dl;
        tin = max(min(t1, t2), [], 1);
        tout = min(max(t1, t2), [], 1);
        [~, cara] = max(min(t1, t2), [], 1);
        pega = tin <= tout & tout > 0 & tin < t_min;
        luz = 0.62 + 0.13 * (cara == 1) + 0.38 * (cara == 3);
    end
    t_min(pega) = tin(pega);
    col(:, pega) = color' .* luz(pega);
end

r2 = ((uu(:)' - ancho/2).^2 + (vv(:)' - alto/2).^2) / (ancho/2)^2;
col = col .* (1 - 0.12 * r2) + 0.015 * randn(size(col));
im = reshape(col', alto, ancho, 3);
im = round(255 * min(max(im, 0), 1)) / 255;

gt.cam = cam;
gt.mov = mov;
gt.B_M = B_M;
P = cam.K * cam.R' * ([cfg.vision.marcas_M, zeros(size(cfg.vision.marcas_M, 1), 1)]' - C);
gt.marcas_px = P(1:2, :) ./ P(3, :);
end

function R = giro_x(a), R = [1 0 0; 0 cosd(a) -sind(a); 0 sind(a) cosd(a)]; end
function R = giro_y(a), R = [cosd(a) 0 sind(a); 0 1 0; -sind(a) 0 cosd(a)]; end
function R = giro_z(a), R = [cosd(a) -sind(a) 0; sind(a) cosd(a) 0; 0 0 1]; end

%% Calibración
function H_nom = calibrar_camara(cfg, im, archivo)
% Homografía nominal a partir de una foto: se marcan a mano las referencias
if isinteger(im), im = double(im) / 255; end
M = cfg.vision.marcas_M';
fig = figure('Color', 'w');
image(im); axis image; hold on
for k = 1:size(M, 2)
    title(sprintf('Clic en la marca %d de %d, que en la mesa está en (%g, %g) mm', ...
        k, size(M, 2), M(1, k), M(2, k)), 'FontWeight', 'normal');
    [u, v] = ginput(1);
    px(:, k) = [u; v]; %#ok<AGROW>
    plot(u, v, 'r+', 'MarkerSize', 14, 'LineWidth', 2);
    text(u + 8, v, sprintf('%d', k), 'Color', 'r', 'FontWeight', 'bold');
end
H_nom = homografia_dlt(M, px);
if nargin >= 3 && ~isempty(archivo)
    save(archivo, 'H_nom');
end
pause(0.5); close(fig);
end

function [origen, giro, residuo] = calibrar_mesa(P_M, P_0)
% Ubica la terna de la mesa {M} respecto de la del robot {0}
cM = mean(P_M, 1); c0 = mean(P_0, 1);
S = (P_M - cM)' * (P_0 - c0);
[Us, ~, Vs] = svd(S);
R = Vs * diag([1 det(Vs * Us')]) * Us';
giro = atan2d(R(2, 1), R(1, 1));
origen = c0 - cM * R';
residuo = vecnorm(P_M * R' + origen - P_0, 2, 2);
end

%% Exportar el plan para Python
function exportar_plan(cfg, plan, tr, archivo, bloques)
% Guarda el plan en JSON para que lo ejecute Python (robot_e6.py ejecutar)
if nargin < 5, bloques = []; end
c = {};
for k = 1:numel(plan.tramos)
    tk = plan.tramos(k);
    switch tk.tipo
        case 'J', c{end+1} = struct('tipo', 'MovJ', 'q', round(tk.q1, 3), 'texto', tk.texto); %#ok<AGROW>
        case 'L', c{end+1} = struct('tipo', 'MovL', 'q', round(tk.q1, 3), 'texto', tk.texto); %#ok<AGROW>
        case 'E', c{end+1} = struct('tipo', 'ventosa', 'valor', tk.ventosa, 'texto', tk.texto); %#ok<AGROW>
    end
end
J.creado = datestr(now, 'yyyy-mm-dd HH:MM:SS');
J.robot = struct('ip', cfg.ip, 'salida_ventosa', cfg.salida_ventosa, ...
    'espera_ventosa', cfg.espera_ventosa, 'vel_articular_max', cfg.vel_articular_max, ...
    'vel_lineal_max', cfg.vel_lineal_max, 'q_reposo', cfg.q_reposo, 'rango_seguro', cfg.rango_seguro);
J.q_inicial = plan.tramos(1).q0;
J.comandos = c;
J.trayectoria = struct('dt', cfg.dt, 'q', round(tr.q, 3), 'ventosa', tr.ventosa');
J.bloques = bloques;
if isfield(plan, 'pila'), J.pila = plan.pila; end
if ~isfolder(fileparts(archivo)), mkdir(fileparts(archivo)); end
fid = fopen(archivo, 'w', 'n', 'UTF-8');
fwrite(fid, jsonencode(J), 'char');
fclose(fid);
end

%% Auxiliares de las pruebas y los dibujos
function m = por_adentro(cfg, q0, ini, fin, yaw, obst, r_borde)
% Acerca la punta a la base en recta, gira con J1 por adentro del obstáculo
m.directo_libre = false;
m.medidas = zeros(0, 3);
for r_in = r_borde - (20:10:80)
    for dz = [40 100 160]
        a = ini(1:2) / norm(ini(1:2)) * r_in; b = fin(1:2) / norm(fin(1:2)) * r_in;
        pa = [a, ini(3) + dz]; pb = [b, fin(3) + dz];
        [Qa, oka] = recta_L(cfg, q0, pa, yaw, obst, [], []);
        if ~oka, continue; end
        qa = Qa(end, :);
        sol = ik_e6(cfg.robot, pb, yaw, qa);
        if isempty(sol), continue; end
        qb = sol(1, :);
        libre = true;
        for s = linspace(0, 1, 100)
            if ~chequear_colision(cfg, qa + s * (qb - qa), obst), libre = false; break; end
        end
        if ~libre, continue; end
        [Qc, okc] = recta_L(cfg, qb, fin, yaw, obst, [], []);
        if ~okc, continue; end
        qs = {q0, qa, qb, Qc(end, :)};
        tipos = 'LJL';
        textos = {'acercarse a la base', 'girar por adentro', 'salir'};
        m.tramos = struct('tipo', {}, 'q0', {}, 'q1', {}, 'p0', {}, 'p1', {}, 'ventosa', {}, ...
            'cajas', {}, 'carga', {}, 'giro', {}, 'ignorar', {}, 'texto', {});
        for k = 1:3
            T0 = fk_e6(cfg.robot, qs{k}); T1 = fk_e6(cfg.robot, qs{k+1});
            m.tramos(end+1) = struct('tipo', tipos(k), 'q0', qs{k}, 'q1', qs{k+1}, 'p0', T0(1:3, 4)', ...
                'p1', T1(1:3, 4)', 'ventosa', 0, 'cajas', obst, 'carga', 0, 'giro', 0, ...
                'ignorar', [], 'texto', textos{k});
        end
        fprintf('Por adentro a %.0f mm del eje de J1 y %.0f mm de altura.\n', r_in, ini(3) + dz);
        return
    end
end
error('Tampoco encuentro camino por adentro: alejar el obstáculo de la base.');
end

function c = con_tipos(c, tipos)
% Config_tarea con otros objetos (recalcula lo que depende de las medidas)
c.tipos = tipos;
c.alto_max = max([tipos.alto]);
c.diag_max = max(hypot([tipos.largo], [tipos.ancho]));
c.dist_esquina = max(30, ceil(c.diag_max / 2) + 3);
c.dist_min_bloques = max(45, ceil(c.diag_max) + 9);
c.h_transito = c.n_bloques * c.alto_max + 70;
end

function dibujar_caja(b, color, alfa)
if nargin < 3, alfa = 1; end
c = cosd(b(7)); s = sind(b(7)); l = b(4) / 2; a = b(5) / 2;
xy = [-l -a; l -a; l a; -l a] * [c s; -s c] + b(1:2);
V = [xy, repmat(b(3), 4, 1); xy, repmat(b(3) + b(6), 4, 1)];
F = [1 2 3 4; 5 6 7 8; 1 2 6 5; 2 3 7 6; 3 4 8 7; 4 1 5 8];
patch('Faces', F, 'Vertices', V, 'FaceColor', color, 'FaceAlpha', alfa, 'EdgeColor', 'k');
end

function sombrear_ventosa(tr)
% Franjas grises donde la ventosa está prendida
yl = ylim;
d = diff([0; tr.ventosa; 0]);
ini = find(d == 1); fin = find(d == -1) - 1;
for k = 1:numel(ini)
    patch(tr.t([ini(k) fin(k) fin(k) ini(k)]), yl([1 1 2 2]), [0.5 0.5 0.5], ...
        'FaceAlpha', 0.12, 'EdgeColor', 'none', 'HandleVisibility', 'off');
end
ylim(yl);
end

function [e_pos, e_yaw, e_sin, fallas, mal_tipo] = banco(cfg, H_nom, n_fotos, semilla0)
% Cada foto con objetos nuevos y la cámara corrida al azar
e_pos = []; e_yaw = []; e_sin = []; fallas = 0; mal_tipo = 0;
n = cfg.n_bloques;
for s = 1:n_fotos
    Bs = bloques_al_azar(cfg, n, semilla0 + s);
    Bs_M = [robot_a_mesa(cfg, Bs(:, 1:2)), Bs(:, 3) - cfg.mesa.giro, Bs(:, 4)];
    ims = generar_escena(cfg, Bs_M, semilla0 + s);
    try
        [Bds, infs] = detectar_bloques(cfg, ims, H_nom);
    catch
        fallas = fallas + 1; continue
    end
    if size(Bds, 1) ~= n, fallas = fallas + 1; continue; end
    for k = 1:n
        [e, j] = min(vecnorm(Bs_M(:, 1:2) - Bds(k, 1:2), 2, 2));
        t = cfg.tipos(Bs_M(j, 4));
        if t.largo == t.ancho, per = 90; else, per = 180; end
        e_pos(end+1) = e; %#ok<AGROW>
        if ~isfield(t, 'redondo') || ~t.redondo
            e_yaw(end+1) = abs(mod(Bds(k, 3) - Bs_M(j, 3) + per / 2, per) - per / 2); %#ok<AGROW>
        end
        e_sin(end+1) = min(vecnorm(Bs_M(:, 1:2) - infs.cajas(k, 1:2), 2, 2)); %#ok<AGROW>
        mal_tipo = mal_tipo + (Bds(k, 4) ~= Bs_M(j, 4));
    end
end
end

function dibujar_cuadrado(c, lados, giro, color, estilo)
R = [cosd(giro) -sind(giro); sind(giro) cosd(giro)];
e = [-1 -1; 1 -1; 1 1; -1 1; -1 -1] .* lados / 2 * R' + c;
plot(e(:, 1), e(:, 2), estilo, 'Color', color, 'LineWidth', 1.5);
end

function p = prctile_(x, q)
% Percentil sin el Statistics Toolbox
x = sort(x(:));
p = x(max(1, ceil(q / 100 * numel(x))));
end
