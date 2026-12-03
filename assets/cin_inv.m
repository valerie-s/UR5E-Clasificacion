%% Proyecto de Robótica: Cinemática Inversa Geométrica 
% con Matrices Reales y Targets Calibrados de RoboDK (2 Estantes)
clear; clc; close all;

% Parámetros DH del UR5e + gripper [m]
d1 = 0.1625; a2 = -0.425; a3 = -0.3922;
d4 = 0.1333; d5 = 0.0997; d6 = 0.0996; d_tool = 0.117401;
q_home   = deg2rad([0, -90, -90, 0, 90, 0]);
q_seguro = deg2rad([0, -90, -35, -55, 90, 0]); % Brazo recogido en alto sobre el pedestal

%% 1. Conexión a RoboDK y lectura de matriz de Banda (Orientación 1)
RDK = Robolink;
robot = RDK.Item('UR5e');
base_ur5e = RDK.Item('UR5e Base');
T_base = base_ur5e.PoseAbs();

% Buscar un libro activo en la banda; si no hay ninguno visible, usar Put Conveyor
items = RDK.ItemList();
libro_obj = [];
for k = 1:length(items)
    if startsWith(char(items{k}.Name()), 'Lib_Gen_') && items{k}.Visible() == 1
        libro_obj = items{k};
        break;
    end
end

if ~isempty(libro_obj)
    T_lib_rel = T_base \ libro_obj.PoseAbs();
    p1 = T_lib_rel(1:3, 4)/1000 + [0; 0; 0.0175];      % Cara superior del libro
    R1 = T_lib_rel(1:3, 1:3) * diag([1, -1, -1]);      % Ventosa hacia -Z siguiendo el libro
else
    T_put_rel = T_base \ RDK.Item('Put Conveyor').PoseAbs();
    p1 = T_put_rel(1:3, 4)/1000 + [0; 0; 0.035];
    R1 = [1, 0, 0; 0, -1, 0; 0, 0, -1];
end

% Resolver CI Geométrica para Orientación 1 (Banda)
sol_1 = ik_geometrica_UR5e(p1, R1, d1, a2, a3, d4, d5, d6, d_tool);
q1 = seleccionar_mejor_ik(sol_1, q_home, d1, a2);
T1_verif = fk_UR5e(q1, d1, a2, a3, d4, d5, d6, d_tool);

fprintf('ORIENTACIÓN 1 (Matriz real de Banda)\n');
fprintf('p1 = [%.3f, %.3f, %.3f] m\n', p1);
fprintf('q1 (deg) = [%.2f, %.2f, %.2f, %.2f, %.2f, %.2f]\n', rad2deg(q1));
fprintf('Error pos: %.2e m | Error rot: %.2e\n\n', ...
    norm(T1_verif(1:3,4) - p1), norm(T1_verif(1:3,1:3) - R1, 'fro'));

%% 2. Resolución de CI Geométrica desde tus Targets Calibrados (Estantes 1 y 3)
targets_aprox   = {'Aprox_Estante1',   'Aprox_Estante3'};
targets_entrega = {'Entrega_Estante1', 'Entrega_Estante3'};
nombres_est     = {'Estante 1 (lado -Y)', 'Estante 3 (lado +Y)'};

q_aprox = zeros(2, 6);
q_ent   = zeros(2, 6);

for e = 1:2
    item_aprox = RDK.Item(targets_aprox{e});
    item_ent   = RDK.Item(targets_entrega{e});

    % Leer pose cartesiana exacta respecto a UR5e Base
    T_aprox_rel = T_base \ item_aprox.PoseAbs();
    T_ent_rel   = T_base \ item_ent.PoseAbs();

    p_aprox = T_aprox_rel(1:3, 4) / 1000;
    R_aprox = T_aprox_rel(1:3, 1:3);

    p_ent   = T_ent_rel(1:3, 4) / 1000;
    R_ent   = T_ent_rel(1:3, 1:3);

    % Semilla articular de tu target para conservar la rama libre de colisión
    q_ref_aprox = reshape(norm_ang(deg2rad(item_aprox.Joints())), 1, 6);
    q_ref_ent   = reshape(norm_ang(deg2rad(item_ent.Joints())),   1, 6);

    sol_aprox    = ik_geometrica_UR5e(p_aprox, R_aprox, d1, a2, a3, d4, d5, d6, d_tool);
    q_aprox(e,:) = seleccionar_mejor_ik(sol_aprox, q_ref_aprox, d1, a2);

    sol_ent      = ik_geometrica_UR5e(p_ent, R_ent, d1, a2, a3, d4, d5, d6, d_tool);
    q_ent(e,:)   = seleccionar_mejor_ik(sol_ent, q_ref_ent, d1, a2);

    % Verificación matemática contra Cinemática Directa
    T_verif = fk_UR5e(q_ent(e,:), d1, a2, a3, d4, d5, d6, d_tool);

    fprintf('ORIENTACIÓN 2.%d (%s - %s)\n', e, nombres_est{e}, targets_entrega{e});
    fprintf('p_ent = [%.3f, %.3f, %.3f] m\n', p_ent);
    fprintf('q_ent (deg) = [%.2f, %.2f, %.2f, %.2f, %.2f, %.2f]\n', rad2deg(q_ent(e,:)));
    fprintf('Error pos: %.2e m | Error rot: %.2e\n\n', ...
        norm(T_verif(1:3,4) - p_ent), norm(T_verif(1:3,1:3) - R_ent, 'fro'));
end

%% 3. Validar poses estáticas calculadas por CI Geométrica en RoboDK
robot.setJoints(rad2deg(q1));           % Pose 1: Banda
pause(1.5);

robot.setJoints(rad2deg(q_aprox(1,:))); % Pose 2.1a: Aproximación Estante 1
pause(1.5);
robot.setJoints(rad2deg(q_ent(1,:)));   % Pose 2.1b: Entrega Estante 1
pause(1.5);

robot.setJoints(rad2deg(q_aprox(2,:))); % Pose 2.2a: Aproximación Estante 3
pause(1.5);
robot.setJoints(rad2deg(q_ent(2,:)));   % Pose 2.2b: Entrega Estante 3
pause(1.5);

robot.setJoints(rad2deg(q_home));

%% FUNCIONES AUXILIARES (CI, Selector y CD)
function q_best = seleccionar_mejor_ik(Q_sol, q_ref, d1, a2)
    mejor_costo = inf;
    q_best = Q_sol(1, :);
    for i = 1:size(Q_sol, 1)
        q = Q_sol(i, :);
        z_codo = d1 + a2 * sin(q(2));
        penalizacion = 0;
        if z_codo < 0.25
            penalizacion = 100 * (0.25 - z_codo);
        end
        costo = norm(norm_ang(q - q_ref)) + penalizacion;
        if costo < mejor_costo
            mejor_costo = costo;
            q_best = q;
        end
    end
end

function Q_sol = ik_geometrica_UR5e(pd, Rd, d1, a2, a3, d4, d5, d6, d_tool)
    Q_sol = zeros(8, 6);
    idx = 1;
    p05 = pd - (d6 + d_tool) * Rd(:, 3);
    px = p05(1); py = p05(2);
    R_xy = hypot(px, py);
    phi1 = atan2(py, px);
    raiz_t1 = sqrt(max(0, R_xy^2 - d4^2));
    th1_opts = [phi1 + atan2(d4, -raiz_t1), phi1 + atan2(d4, raiz_t1)];

    for s1 = 1:2
        th1 = th1_opts(s1);
        c1 = cos(th1); s1_v = sin(th1);
        arg_t5 = max(-1, min(1, s1_v*Rd(1,3) - c1*Rd(2,3)));
        th5_opts = [acos(arg_t5), -acos(arg_t5)];
        for s5 = 1:2
            th5 = th5_opts(s5);
            s5_v = sin(th5);
            r16_31 = s1_v*Rd(1,1) - c1*Rd(2,1);
            r16_32 = s1_v*Rd(1,2) - c1*Rd(2,2);
            r16_13 = c1*Rd(1,3)   + s1_v*Rd(2,3);
            r16_23 = Rd(3,3);
            if abs(s5_v) > 1e-6
                th6   = atan2(-r16_32 / s5_v, r16_31 / s5_v);
                th234 = atan2(-r16_23 / s5_v, -r16_13 / s5_v);
            else
                th6 = 0; th234 = 0;
            end
            p15_x = c1*p05(1) + s1_v*p05(2);
            p15_y = p05(3) - d1;
            p14_x = p15_x - d5 * sin(th234);
            p14_y = p15_y + d5 * cos(th234);
            r2 = p14_x^2 + p14_y^2;
            c3 = max(-1, min(1, (r2 - a2^2 - a3^2) / (2 * a2 * a3)));
            th3_opts = [acos(c3), -acos(c3)];
            for s3 = 1:2
                th3 = th3_opts(s3);
                th2 = atan2(p14_y, p14_x) - atan2(a3*sin(th3), a2 + a3*cos(th3));
                th4 = norm_ang(th234 - th2 - th3);
                Q_sol(idx, :) = norm_ang([th1, th2, th3, th4, th5, th6]);
                idx = idx + 1;
            end
        end
    end
end

function T = fk_UR5e(q, d1, a2, a3, d4, d5, d6, d_tool)
    dh = @(th, d, a, al) [
        cos(th), -sin(th)*cos(al),  sin(th)*sin(al), a*cos(th);
        sin(th),  cos(th)*cos(al), -cos(th)*sin(al), a*sin(th);
        0,        sin(al),          cos(al),         d;
        0,        0,                0,               1];
    T = dh(q(1), d1, 0, pi/2) * dh(q(2), 0, a2, 0) * dh(q(3), 0, a3, 0) * ...
        dh(q(4), d4, 0, pi/2) * dh(q(5), d5, 0, -pi/2) * dh(q(6), d6, 0, 0) * ...
        [eye(3), [0;0;d_tool]; 0 0 0 1];
end

function ang = norm_ang(ang)
    ang = atan2(sin(ang), cos(ang));
end