%% Proyecto de Robótica: Cinemática Inversa Geométrica 
% con Matrices de RoboDK
clear; clc; close all;

% Parámetros DH del UR5e + gripper [m]
d1 = 0.1625; a2 = -0.425; a3 = -0.3922;
d4 = 0.1333; d5 = 0.0997; d6 = 0.0996; d_tool = 0.117401;
q_home = deg2rad([0, -90, -90, 0, 90, 0]);

%% Conexión a RoboDK y lectura de matrices homogéneas reales
RDK = Robolink;
robot = RDK.Item('UR5e');
base_ur5e = RDK.Item('UR5e Base');
T_base = base_ur5e.PoseAbs();

% Buscar un libro activo en la banda
% si no hay ninguno visible, usar Put Conveyor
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

% Leer matriz real del Estante 1 ('Frame_Estante', 'Frame_Estante2' o 'Frame_Estante3')
T_est_rel = T_base \ RDK.Item('Frame_Estante').PoseAbs();
p_est = T_est_rel(1:3, 4)/1000;

% Pose 2: Entrega en centro de repisa (sin tocar los bordes del estante)
dir_in = [p_est(1); p_est(2); 0];
z_tool = dir_in / norm(dir_in);
y_tool = [0; 0; -1];
x_tool = cross(y_tool, z_tool);
R2 = [x_tool, y_tool, z_tool];

p2 = p_est + 0.08 * x_tool + [0; 0; 0.26]; % Centro libre de la repisa
p2_aprox = p2 - 0.14 * z_tool;                   % Punto seguro 14 cm afuera

%% Resolución de Cinemática Inversa Geométrica para ambas matrices
sol_1 = ik_geometrica_UR5e(p1, R1, d1, a2, a3, d4, d5, d6, d_tool);
q1 = seleccionar_mejor_ik(sol_1, q_home, d1, a2);

sol_2_aprox = ik_geometrica_UR5e(p2_aprox, R2, d1, a2, a3, d4, d5, d6, d_tool);
q2_aprox    = seleccionar_mejor_ik(sol_2_aprox, q1, d1, a2);

sol_2 = ik_geometrica_UR5e(p2, R2, d1, a2, a3, d4, d5, d6, d_tool);
q2    = seleccionar_mejor_ik(sol_2, q2_aprox, d1, a2);

% Verificación matemática contra Cinemática Directa
T1_verif = fk_UR5e(q1, d1, a2, a3, d4, d5, d6, d_tool);
T2_verif = fk_UR5e(q2, d1, a2, a3, d4, d5, d6, d_tool);

fprintf('ORIENTACIÓN 1 (Matriz real de Banda) \n');
fprintf('p1 = [%.3f, %.3f, %.3f] m\n', p1);
fprintf('q1 (deg) = [%.2f, %.2f, %.2f, %.2f, %.2f, %.2f]\n', rad2deg(q1));
fprintf('Error pos: %.2e m | Error rot: %.2e\n\n', ...
    norm(T1_verif(1:3,4) - p1), norm(T1_verif(1:3,1:3) - R1, 'fro'));

fprintf('ORIENTACIÓN 2 (Matriz real de Estante) \n');
fprintf('p2 = [%.3f, %.3f, %.3f] m\n', p2);
fprintf('q2 (deg) = [%.2f, %.2f, %.2f, %.2f, %.2f, %.2f]\n', rad2deg(q2));
fprintf('Error pos: %.2e m | Error rot: %.2e\n\n', ...
    norm(T2_verif(1:3,4) - p2), norm(T2_verif(1:3,1:3) - R2, 'fro'));

%% 3. Ejecutar movimiento en RoboDK
robot.MoveJ(rad2deg(q1));
pause(1.0);
robot.MoveJ(rad2deg(q2_aprox)); % Se alinea frente a la repisa
robot.MoveL(rad2deg(q2));       % Entra recto al centro de la repisa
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