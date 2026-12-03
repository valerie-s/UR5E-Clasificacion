---
title: Código Fuente
layout: default
nav_order: 5
---

# Código Fuente en MATLAB
{: .no_toc }

A continuación se presentan los **4 módulos completos en MATLAB** desarrollados para el proyecto. Cada bloque cuenta con resaltado de sintaxis y botón nativo de copiado rápido, además de enlaces directos para descargar los archivos `.m` individuales.

## Contenido
{: .no_toc .text-delta }

1. TOC
{:toc}

---

## 1. Cinemática Directa y Jacobiano Geométrico

**Archivo:** `assets/proyecto_CD.m` — [Descargar archivo .m](assets/proyecto_CD.m){: .btn .btn-outline .btn-sm }

Calcula de forma simbólica las matrices de transformación homogénea $T_0^1 \dots T_6^E$ a partir de los parámetros Denavit-Hartenberg calibrados del **UR5e + OnRobot VGC10** (`EF = 0.117401 m`) y construye el Jacobiano Geométrico completo $J = [J_l; J_\omega] \in \mathbb{R}^{6\times 6}$.

```matlab
%% Proyecto de Robótica: Cinemática Directa
% Programa que calcula las ecuaciones de cinemática directa de un robot UR5e
% más el efector final (Vacuum Gripper) obteniendo los Jacobianos a partir 
% de Denavit-Hartenberg (DH)

clear; clc; close all

%% Constantes del robot (a, d, alpha en metros y radianes)
pi = sym(pi);
a1 = 0;         d1 = 0.1625;         alpha1 = pi/2;  % Eslabón 1
a2 = -0.425;    d2 = 0;              alpha2 = 0;     % Eslabón 2
a3 = -0.3922;   d3 = 0;              alpha3 = 0;     % Eslabón 3
a4 = 0;         d4 = 0.1333;         alpha4 = pi/2;  % Eslabón 4
a5 = 0;         d5 = 0.0997;         alpha5 = -pi/2; % Eslabón 5
a6 = 0;         d6 = 0.0996;         alpha6 = 0;     % Eslabón 6

% Longitud del gripper desde la brida hasta la punta de la ventosa 
EF = 0.117401; 

%% Comienzo CD usando método DH
% Matrices de transformación homogénea por eslabón
syms theta1 theta2 theta3 theta4 theta5 theta6 real

T01 = [cos(theta1),  -sin(theta1)*cos(alpha1),  sin(theta1)*sin(alpha1),  a1*cos(theta1);
       sin(theta1),   cos(theta1)*cos(alpha1), -cos(theta1)*sin(alpha1),  a1*sin(theta1);
       0,             sin(alpha1),              cos(alpha1),              d1;
       0,             0,                        0,                        1];

T12 = [cos(theta2),  -sin(theta2)*cos(alpha2),  sin(theta2)*sin(alpha2),  a2*cos(theta2);
       sin(theta2),   cos(theta2)*cos(alpha2), -cos(theta2)*sin(alpha2),  a2*sin(theta2);
       0,             sin(alpha2),              cos(alpha2),              d2;
       0,             0,                        0,                        1];

T23 = [cos(theta3),  -sin(theta3)*cos(alpha3),  sin(theta3)*sin(alpha3),  a3*cos(theta3);
       sin(theta3),   cos(theta3)*cos(alpha3), -cos(theta3)*sin(alpha3),  a3*sin(theta3);
       0,             sin(alpha3),              cos(alpha3),              d3;
       0,             0,                        0,                        1];

T34 = [cos(theta4),  -sin(theta4)*cos(alpha4),  sin(theta4)*sin(alpha4),  a4*cos(theta4);
       sin(theta4),   cos(theta4)*cos(alpha4), -cos(theta4)*sin(alpha4),  a4*sin(theta4);
       0,             sin(alpha4),              cos(alpha4),              d4;
       0,             0,                        0,                        1];

T45 = [cos(theta5),  -sin(theta5)*cos(alpha5),  sin(theta5)*sin(alpha5),  a5*cos(theta5);
       sin(theta5),   cos(theta5)*cos(alpha5), -cos(theta5)*sin(alpha5),  a5*sin(theta5);
       0,             sin(alpha5),              cos(alpha5),              d5;
       0,             0,                        0,                        1];

T56 = [cos(theta6),  -sin(theta6)*cos(alpha6),  sin(theta6)*sin(alpha6),  a6*cos(theta6);
       sin(theta6),   cos(theta6)*cos(alpha6), -cos(theta6)*sin(alpha6),  a6*sin(theta6);
       0,             sin(alpha6),              cos(alpha6),              d6;
       0,             0,                        0,                        1];

% Matriz del efector final
T6E = [1, 0, 0, 0;
       0, 1, 0, 0;
       0, 0, 1, EF;
       0, 0, 0, 1];

% Transformaciones acumuladas desde la base hasta el efector final
T02 = T01 * T12;
T03 = T02 * T23;
T04 = T03 * T34;
T05 = T04 * T45;
T06 = T05 * T56;
CD_UR5e = simplify(T06 * T6E);

% Matriz de rotación (orientación) y vector de posición cartesiana del TCP
R_tcp = CD_UR5e(1:3, 1:3);
x = CD_UR5e(1,4);
y = CD_UR5e(2,4);
z = CD_UR5e(3,4);

%% 5. Construcción del Jacobiano Geométrico (6x6)
% Parte lineal (Jl)
j11 = diff(x,theta1); j12 = diff(x,theta2); j13 = diff(x,theta3); j14 = diff(x,theta4); j15 = diff(x,theta5); j16 = diff(x,theta6);
j21 = diff(y,theta1); j22 = diff(y,theta2); j23 = diff(y,theta3); j24 = diff(y,theta4); j25 = diff(y,theta5); j26 = diff(y,theta6);
j31 = diff(z,theta1); j32 = diff(z,theta2); j33 = diff(z,theta3); j34 = diff(z,theta4); j35 = diff(z,theta5); j36 = diff(z,theta6);

Jl = [j11, j12, j13, j14, j15, j16;
      j21, j22, j23, j24, j25, j26;
      j31, j32, j33, j34, j35, j36];

% Parte angular (Jw)
z0 = [0; 0; 1];
z1 = T01(1:3, 3);
z2 = T02(1:3, 3);
z3 = T03(1:3, 3);
z4 = T04(1:3, 3);
z5 = T05(1:3, 3);

Jw = [z0, z1, z2, z3, z4, z5];

% Jacobiano completo
J = [Jl; Jw];
```

---

## 2. Control Cinemático en Lazo Cerrado (`ode45`)

**Archivo:** `assets/CCin.m` — [Descargar archivo .m](assets/CCin.m){: .btn .btn-outline .btn-sm }

Implementa la ley de control diferencial $\dot{q} = J^\dagger (\dot{X}_d - K(X - X_d))$ integrada con Runge-Kutta de orden 4–5 (`ode45`) y conectada en tiempo real con **RoboDK**.

```matlab
%% Proyecto de Robótica: Control Cinemático
clear; clc; close all;

% Condiciones iniciales del robot [rad]
q1i = deg2rad(0);   q2i = deg2rad(-90); q3i = deg2rad(-90);
q4i = deg2rad(0);   q5i = deg2rad(90);  q6i = deg2rad(0);
qi = [q1i, q2i, q3i, q4i, q5i, q6i];

% Vector de tiempo de simulación [s]
ti = 0; h = 0.1; tf = 10;
ts = ti:h:tf;

% Solución utilizando Runge-Kutta 4-5 orden
[t, q] = ode45(@cc_UR5e, ts, qi);

%% Conexión a RoboDK
RDK = Robolink; %Hacemos la conexión Matlab-RoboDK
path = RDK.getParam('PATH_LIBRARY'); %Configuración de librería
RDK.ItemList(); %Para visualizar todos los elementos disponibles en RoboDK
robot = RDK.Item('UR5e');
fprintf('Robot configurado:\t %s\n', robot.Name());

for i = 1:length(t)
    robot.setJoints(rad2deg(q(i,:)));
    pause(h);
end

%% Función del Control Cinemático
function dq = cc_UR5e(t, q)

theta1 = q(1); theta2 = q(2); theta3 = q(3); theta4 = q(4); theta5 = q(5); theta6 = q(6);

% Cinemática Directa
x = (1333*sin(theta1))/10000 - (17*cos(theta1)*cos(theta2))/40 + (4886428113695125133*cos(theta5)*sin(theta1))/22517998136852480000 + (1961*cos(theta1)*sin(theta2)*sin(theta3))/5000 - (4886428113695125133*cos(theta2 + theta3 + theta4)*cos(theta1)*sin(theta5))/22517998136852480000 + (997*cos(theta2 + theta3)*cos(theta1)*sin(theta4))/10000 + (997*sin(theta2 + theta3)*cos(theta1)*cos(theta4))/10000 - (1961*cos(theta1)*cos(theta2)*cos(theta3))/5000;
y = (1961*sin(theta1)*sin(theta2)*sin(theta3))/5000 - (4886428113695125133*cos(theta1)*cos(theta5))/22517998136852480000 - (17*cos(theta2)*sin(theta1))/40 - (1333*cos(theta1))/10000 - (4886428113695125133*cos(theta2 + theta3 + theta4)*sin(theta1)*sin(theta5))/22517998136852480000 + (997*cos(theta2 + theta3)*sin(theta1)*sin(theta4))/10000 + (997*sin(theta2 + theta3)*cos(theta4)*sin(theta1))/10000 - (1961*cos(theta2)*cos(theta3)*sin(theta1))/5000;
z = (997*sin(theta2 + theta3)*sin(theta4))/10000 - (17*sin(theta2))/40 - (1961*sin(theta2 + theta3))/5000 - sin(theta5)*((4886428113695125133*cos(theta2 + theta3)*sin(theta4))/22517998136852480000 + (4886428113695125133*sin(theta2 + theta3)*cos(theta4))/22517998136852480000) - (997*cos(theta2 + theta3)*cos(theta4))/10000 + 13/80;
X = [x; 
     y; 
     z];

% Jacobiano y su pseudo inversa
j11 = (1333*cos(theta1))/10000 + (4886428113695125133*cos(theta1)*cos(theta5))/22517998136852480000 + (17*cos(theta2)*sin(theta1))/40 - (1961*sin(theta1)*sin(theta2)*sin(theta3))/5000 + (4886428113695125133*cos(theta2 + theta3 + theta4)*sin(theta1)*sin(theta5))/22517998136852480000 - (997*cos(theta2 + theta3)*sin(theta1)*sin(theta4))/10000 - (997*sin(theta2 + theta3)*cos(theta4)*sin(theta1))/10000 + (1961*cos(theta2)*cos(theta3)*sin(theta1))/5000;
j12 = (17*cos(theta1)*sin(theta2))/40 + (4886428113695125133*sin(theta2 + theta3 + theta4)*cos(theta1)*sin(theta5))/22517998136852480000 + (997*cos(theta2 + theta3)*cos(theta1)*cos(theta4))/10000 - (997*sin(theta2 + theta3)*cos(theta1)*sin(theta4))/10000 + (1961*cos(theta1)*cos(theta2)*sin(theta3))/5000 + (1961*cos(theta1)*cos(theta3)*sin(theta2))/5000;
j13 = (4886428113695125133*sin(theta2 + theta3 + theta4)*cos(theta1)*sin(theta5))/22517998136852480000 + (997*cos(theta2 + theta3)*cos(theta1)*cos(theta4))/10000 - (997*sin(theta2 + theta3)*cos(theta1)*sin(theta4))/10000 + (1961*cos(theta1)*cos(theta2)*sin(theta3))/5000 + (1961*cos(theta1)*cos(theta3)*sin(theta2))/5000;
j14 = (4886428113695125133*sin(theta2 + theta3 + theta4)*cos(theta1)*sin(theta5))/22517998136852480000 + (997*cos(theta2 + theta3)*cos(theta1)*cos(theta4))/10000 - (997*sin(theta2 + theta3)*cos(theta1)*sin(theta4))/10000;
j15 = - (4886428113695125133*sin(theta1)*sin(theta5))/22517998136852480000 - (4886428113695125133*cos(theta2 + theta3 + theta4)*cos(theta1)*cos(theta5))/22517998136852480000;
j16 = 0;

j21 = (1333*sin(theta1))/10000 - (17*cos(theta1)*cos(theta2))/40 + (4886428113695125133*cos(theta5)*sin(theta1))/22517998136852480000 + (1961*cos(theta1)*sin(theta2)*sin(theta3))/5000 - (4886428113695125133*cos(theta2 + theta3 + theta4)*cos(theta1)*sin(theta5))/22517998136852480000 + (997*cos(theta2 + theta3)*cos(theta1)*sin(theta4))/10000 + (997*sin(theta2 + theta3)*cos(theta1)*cos(theta4))/10000 - (1961*cos(theta1)*cos(theta2)*cos(theta3))/5000;
j22 = (17*sin(theta1)*sin(theta2))/40 + (1961*cos(theta2)*sin(theta1)*sin(theta3))/5000 + (1961*cos(theta3)*sin(theta1)*sin(theta2))/5000 + (4886428113695125133*sin(theta2 + theta3 + theta4)*sin(theta1)*sin(theta5))/22517998136852480000 + (997*cos(theta2 + theta3)*cos(theta4)*sin(theta1))/10000 - (997*sin(theta2 + theta3)*sin(theta1)*sin(theta4))/10000;
j23 = (1961*cos(theta2)*sin(theta1)*sin(theta3))/5000 + (1961*cos(theta3)*sin(theta1)*sin(theta2))/5000 + (4886428113695125133*sin(theta2 + theta3 + theta4)*sin(theta1)*sin(theta5))/22517998136852480000 + (997*cos(theta2 + theta3)*cos(theta4)*sin(theta1))/10000 - (997*sin(theta2 + theta3)*sin(theta1)*sin(theta4))/10000;
j24 = (4886428113695125133*sin(theta2 + theta3 + theta4)*sin(theta1)*sin(theta5))/22517998136852480000 + (997*cos(theta2 + theta3)*cos(theta4)*sin(theta1))/10000 - (997*sin(theta2 + theta3)*sin(theta1)*sin(theta4))/10000;
j25 = (4886428113695125133*cos(theta1)*sin(theta5))/22517998136852480000 - (4886428113695125133*cos(theta2 + theta3 + theta4)*cos(theta5)*sin(theta1))/22517998136852480000;
j26 = 0;

j31 = 0;
j32 = sin(theta5)*((4886428113695125133*sin(theta2 + theta3)*sin(theta4))/22517998136852480000 - (4886428113695125133*cos(theta2 + theta3)*cos(theta4))/22517998136852480000) - (17*cos(theta2))/40 - (1961*cos(theta2 + theta3))/5000 + (997*cos(theta2 + theta3)*sin(theta4))/10000 + (997*sin(theta2 + theta3)*cos(theta4))/10000;
j33 = sin(theta5)*((4886428113695125133*sin(theta2 + theta3)*sin(theta4))/22517998136852480000 - (4886428113695125133*cos(theta2 + theta3)*cos(theta4))/22517998136852480000) - (1961*cos(theta2 + theta3))/5000 + (997*cos(theta2 + theta3)*sin(theta4))/10000 + (997*sin(theta2 + theta3)*cos(theta4))/10000;
j34 = sin(theta5)*((4886428113695125133*sin(theta2 + theta3)*sin(theta4))/22517998136852480000 - (4886428113695125133*cos(theta2 + theta3)*cos(theta4))/22517998136852480000) + (997*cos(theta2 + theta3)*sin(theta4))/10000 + (997*sin(theta2 + theta3)*cos(theta4))/10000;
j35 = -cos(theta5)*((4886428113695125133*cos(theta2 + theta3)*sin(theta4))/22517998136852480000 + (4886428113695125133*sin(theta2 + theta3)*cos(theta4))/22517998136852480000);
j36 = 0;

J = [j11, j12, j13, j14, j15, j16;
     j21, j22, j23, j24, j25, j26;
     j31, j32, j33, j34, j35, j36];

Ji = pinv(J);

% Punto deseado [m] 
xd = 0.45;
yd = -0.25;
zd =  0.35;
Xd = [xd; 
      yd; 
      zd];

% Velocidad deseada 
dXd = [0; 
       0; 
       0];

% Matriz de ganancias
kx = 1; ky = 1; kz = 1;
K = [kx, 0,  0;
     0,  ky, 0;
     0,  0,  kz];

% Ecuación de control cinemático
dq = Ji * (dXd - K * (X - Xd));
end
```

---

## 3. Cinemática Inversa Geométrica con Matrices de RoboDK

**Archivo:** `assets/cin_inv.m` — [Descargar archivo .m](assets/cin_inv.m){: .btn .btn-outline .btn-sm }

Resuelve analíticamente las 8 ramas de Cinemática Inversa (`ik_geometrica_UR5e`) leyendo las matrices homogéneas reales (`PoseAbs()`) de la banda transportadora y del estante en RoboDK, validando el error de posición y rotación frente a la Cinemática Directa (`fk_UR5e`).

```matlab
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
```

---

## 4. Programa Principal: Estación de Clasificación

**Archivo:** `assets/finalrob.m` — [Descargar archivo .m](assets/finalrob.m){: .btn .btn-outline .btn-sm }

Script integral de la celda industrial: generación aleatoria de lotes de libros en banda, agarre horizontal calibrado por el costado del lomo ($200 \times 35\text{ mm}$), selección de rama IK anti-colisión (`seleccionar_mejor_ik`), planificación suave con **Polinomio Quíntico** articular y cartesiano, planificador con verificación de colisiones en RoboDK (`planificar_rosa`) y graficación de $q(t)$ y $\dot{q}}(t)$.

```matlab
%% Proyecto de Robótica: Clasificación de Libros
% Robot UR5e + OnRobot VGC10 Vacuum Gripper

clear; clc; close all;

%% 1. Conexión a RoboDK y configuración de elementos de la celda
RDK = Robolink;
robot     = RDK.Item('UR5e');
hijos_ur  = robot.Childs();
gripper   = hijos_ur{1}; % OnRobot VGC10 Vacuum Gripper
conv_ref  = RDK.Item('ConveyorReference');
book_base = RDK.Item('Libro_base');
base_ur5e = RDK.Item('UR5e Base');
T_base    = base_ur5e.PoseAbs();

% Parámetros DH del UR5e + OnRobot VGC10 [m]
d1 = 0.1625; a2 = -0.425; a3 = -0.3922;
d4 = 0.1333; d5 = 0.0997; d6 = 0.0996; d_tool = 0.117401;

q_home = deg2rad([0, -90, -90, 0, 90, 0]);

% Referencias articulares guardadas en la estacion actualizada.
qa_guardada = deg2rad(reshape(RDK.Item('Aprox_Estante1').Joints(),1,[]));
qe_guardada = deg2rad(reshape(RDK.Item('Entrega_Estante1').Joints(),1,[]));
assert(numel(qa_guardada)==6 && numel(qe_guardada)==6 && ...
    all(isfinite([qa_guardada qe_guardada])), 'Targets del estante 1 sin seis articulaciones guardadas.');
corredor_previo = [];

% Limpiar objetos de simulaciones previas
gripper.DetachAll();
items = RDK.ItemList();
for k = 1:length(items)
    if startsWith(char(items{k}.Name()), 'Lib_Gen_')
        items{k}.Delete();
    end
end

%% 2. Clasificación por género
catalogo = {[0.92, 0.20, 0.55, 1], 'Romance', 'Frame_Estante',  1;
            [0.15, 0.45, 0.90, 1], 'Terror',  'Frame_Estante3', 3};

conteo_estante = [0, 0];

% Parámetros de acomodo vertical dentro de cada repisa [m]
offset_inicio_ancho = [0.030, 0.085];
paso_entre_libros   = 0.052;
ajuste_z_estante    = [0.000, 0.000];
ajuste_profundidad  = [0.090, 0.055];
dist_aprox_estante  = [0.22, 0.22];

% Calibración del gripper respecto al lomo del libro [m]
ajuste_contacto = 0.060; 
ajuste_altura   = 0.012;  


%% 3. Generación de libros aleatorios en la banda transportadora
num_libros      = 6;
separacion      = 260;
y_zona_trabajo  = 250;
desfase_inicial = 250;

cola_libros  = cell(1, num_libros);
poses_libros = cell(1, num_libros);
info_libros  = zeros(num_libros, 1);
angulos_z    = zeros(1, num_libros);

for i = 1:num_libros
    idx_gen   = randi([1, 2]);
    color_rgb = catalogo{idx_gen, 1};
    genero    = catalogo{idx_gen, 2};

    book_base.Copy();
    lib = RDK.Paste(conv_ref);
    lib.setName(sprintf('Lib_Gen_%d_%s', i, genero));
    lib.Recolor(color_rgb);
    lib.setVisible(1);

    x_pos = 200 + (rand() - 0.5) * 20;
    y_pos = y_zona_trabajo + (i - 1) * separacion + desfase_inicial;
    z_pos = 37.5;
    yaw   = deg2rad(randi([-6, 6]));

    Rz = [cos(yaw), -sin(yaw), 0;
          sin(yaw),  cos(yaw), 0;
          0,         0,        1];
    T_loc = [Rz, [x_pos; y_pos; z_pos]; 0 0 0 1];
    lib.setPose(T_loc);

    cola_libros{i}  = lib;
    poses_libros{i} = T_loc;
    info_libros(i)  = idx_gen;
    angulos_z(i)    = yaw;
end

robot.MoveJ(rad2deg(q_home));
pasos_banda = 20;
for s = 1:pasos_banda
    dy = desfase_inicial / pasos_banda;
    for j = 1:num_libros
        poses_libros{j}(2, 4) = poses_libros{j}(2, 4) - dy;
        cola_libros{j}.setPose(poses_libros{j});
    end
    pause(0.025);
end

%% Ciclo: Toma un libro por el lomo en la Banda y lo entrega vertical en un estante
q_actual = q_home;
log_q_primer_libro = [];
log_t_primer_libro = [];

for i = 1:num_libros
    lib_actual = cola_libros{i};
    idx_gen    = info_libros(i);
    genero     = catalogo{idx_gen, 2};
    nom_est    = catalogo{idx_gen, 3};
    id_estante = catalogo{idx_gen, 4};
    est_item   = RDK.Item(nom_est);

    conteo_estante(idx_gen) = conteo_estante(idx_gen) + 1;
    slot = conteo_estante(idx_gen);

    fprintf('[Ciclo %d/%d] Clasificando %-15s -> %s (Lugar #%d)\n', ...
        i, num_libros, genero, nom_est, slot);

    % 1. Pose de recogida por el costado del lomo
    T_lib_base   = T_base \ lib_actual.PoseAbs();
    p_centro_lib = T_lib_base(1:3, 4) / 1000;
    R_lib        = T_lib_base(1:3, 1:3);

    eje_largo_lib = R_lib(:, 1);
    eje_ancho_lib = R_lib(:, 2);
    if eje_ancho_lib(1) < 0
        eje_ancho_lib = -eje_ancho_lib;
    end

    % Conservar el punto alto para no alterar el traslado
    p_agarre_f20 = p_centro_lib - 0.070 * eje_ancho_lib;
    p_aprox_f20  = p_agarre_f20 - 0.120 * eje_ancho_lib;
    p_subida     = p_aprox_f20 + [0; 0; 0.24];

    % Eleva el corredor lateral y acercar exclusivamente el punto final.
    p_aprox_lat = p_aprox_f20 + [0; 0; ajuste_altura];
    p_agarre    = p_agarre_f20 + ajuste_contacto * eje_ancho_lib ...
                               + [0; 0; ajuste_altura];

    z_banda = eje_ancho_lib;
    y_banda = [0; 0; -1];
    x_banda = cross(y_banda, z_banda);
    if dot(x_banda, eje_largo_lib) < 0
        x_banda = -x_banda;
    end
    R_banda = [x_banda, y_banda, z_banda];

    % 2. Pose de entrega vertical en el estante
    target_entrega = RDK.Item(sprintf('Entrega_Estante%d', id_estante));
    T_entrega_rel  = T_base \ target_entrega.PoseAbs();
    p_entr_0       = T_entrega_rel(1:3, 4) / 1000;

    switch id_estante
        case 1
            % Estante 1 (Romance / Rosa, lado -Y)
            dir_fondo       = [0; -1; 0];
            q_centro_seguro = deg2rad([-25, -80, -95, -95, 90, 0]);
            q_seed_est      = deg2rad([-45, -75, -95, -100, 90, 0]);
        case 3
            % Estante 3 (Terror / Azul, lado +Y)
            dir_fondo       = [0;  1; 0];
            q_centro_seguro = deg2rad([35, -80, -95, -95, 90, 0]);
            q_seed_est      = deg2rad([55, -75, -95, -100, 90, 0]);
    end

    z_tool = dir_fondo;
    x_tool = [0; 0; -1];
    y_tool = cross(z_tool, x_tool);
    R_est  = [x_tool, y_tool, z_tool];

    dir_interior_ancho = [1; 0; 0];
    offset_ancho       = offset_inicio_ancho(idx_gen) + (slot - 1) * paso_entre_libros;
    offset_prof        = ajuste_profundidad(idx_gen);
    dz                 = ajuste_z_estante(idx_gen);

    p_entrega = p_entr_0 + offset_ancho * dir_interior_ancho + offset_prof * z_tool + [0; 0; dz];
    p_aprox_e = p_entrega - dist_aprox_estante(idx_gen) * z_tool;

    % 3. Calcular configuraciones articulares mediante CI Geométrica
    q_seed_banda  = deg2rad([10, -75, -95, -100, 90, 0]);
    q_sobre_banda = seleccionar_mejor_ik(ik_geometrica_UR5e(p_subida,    R_banda, d1, a2, a3, d4, d5, d6, d_tool), q_seed_banda,  1, d1, a2, a3, d4, d5, d6, d_tool);
    q_frente_lib  = seleccionar_mejor_ik(ik_geometrica_UR5e(p_aprox_lat, R_banda, d1, a2, a3, d4, d5, d6, d_tool), q_sobre_banda, 1, d1, a2, a3, d4, d5, d6, d_tool);
    q_frente_est  = seleccionar_mejor_ik(ik_geometrica_UR5e(p_aprox_e,   R_est,   d1, a2, a3, d4, d5, d6, d_tool), q_seed_est,    0, d1, a2, a3, d4, d5, d6, d_tool);

    % 4. Ejecución suave y continua con Polinomio Quíntico 
    % Tramo 1: Ir elevado sobre la banda y bajar al corredor lateral libre
    [q_actual, q_tr1a, t_tr1a] = ejecutar_quintico_articular(robot, q_actual, q_sobre_banda, 1.1, 25);
    [q_actual, q_tr1b, t_tr1b] = ejecutar_quintico_cartesiano(robot, p_subida, R_banda, p_aprox_lat, R_banda, ...
        q_actual, 1, 0.75, 18, 0.0, d1, a2, a3, d4, d5, d6, d_tool);
    q_tr1 = [q_tr1a; q_tr1b];
    t_tr1 = [t_tr1a; t_tr1a(end) + t_tr1b];

    % Tramo 2: Acercamiento horizontal recto al lomo del libro
    [q_actual, q_tr2, t_tr2] = ejecutar_quintico_cartesiano(robot, p_aprox_lat, R_banda, p_agarre, R_banda, ...
        q_actual, 1, 0.75, 18, 0.0, d1, a2, a3, d4, d5, d6, d_tool);

    gripper.AttachClosest();
    pause(0.15);

    % Tramo 3: Retiro lateral y elevación alta libre de la banda
    [q_actual, q_tr3a, t_tr3a] = ejecutar_quintico_cartesiano(robot, p_agarre, R_banda, p_aprox_lat, R_banda, ...
        q_actual, 1, 0.75, 18, 0.0, d1, a2, a3, d4, d5, d6, d_tool);
    [q_actual, q_tr3b, t_tr3b] = ejecutar_quintico_cartesiano(robot, p_aprox_lat, R_banda, p_subida, R_banda, ...
        q_actual, 1, 0.80, 20, 0.0, d1, a2, a3, d4, d5, d6, d_tool);
    q_tr3 = [q_tr3a; q_tr3b];
    t_tr3 = [t_tr3a; t_tr3a(end) + t_tr3b];

    if id_estante == 1
        % Solo Romance -- planificar el traslado Y la insercion antes de mover
        [ruta, insercion, corredor_previo] = planificar_rosa(RDK, robot, q_actual, ...
            p_aprox_e, p_entrega, R_est, q_centro_seguro, q_home, ...
            qa_guardada, qe_guardada, corredor_previo, d1, a2, a3, d4, d5, d6, d_tool);
        [q_actual, q_tr4, t_tr4] = reproducir_rosa(robot, ruta, 2.3);
        [q_actual, q_tr5, t_tr5] = reproducir_rosa(robot, insercion, 1.3);
        gripper.DetachAll(est_item);
        pause(0.15);
        % Retroceder por las mismas configuraciones, ahora sin el libro
        retiro = flipud(insercion);
        regreso = flipud(ruta);
        % El regreso articular recorre las mismas rectas que el traslado
        if isempty(corredor_previo)
            puntos_regreso = regreso([1 end],:);
        else
            puntos_regreso = regreso([1 41 end],:);
        end
        comprobar_retiro_rosa(RDK, robot, q_actual, [retiro; puntos_regreso(2:end,:)]);
        [q_actual, q_tr6a, t_tr6a] = reproducir_rosa(robot, retiro, 1.1);
        [q_actual, q_tr6b, t_tr6b] = reproducir_rosa(robot, regreso, 2.3);
        q_tr6 = [q_tr6a; q_tr6b];
        t_tr6 = [t_tr6a; t_tr6a(end)+t_tr6b];
    else
        % Tramo 4: Transición segura sin autocolisión hacia el estante destino
        [q_actual, q_tr4a, t_tr4a] = ejecutar_quintico_articular(robot, q_actual, q_centro_seguro, 1.0, 25);
        [q_actual, q_tr4b, t_tr4b] = ejecutar_quintico_articular(robot, q_actual, q_frente_est,    1.3, 30);
        q_tr4 = [q_tr4a; q_tr4b];
        t_tr4 = [t_tr4a; t_tr4a(end) + t_tr4b];

        % Tramo 5: Inserción rectilínea horizontal dejando el libro vertical dentro de la repisa
        [q_actual, q_tr5, t_tr5] = ejecutar_quintico_cartesiano(robot, p_aprox_e, R_est, p_entrega, R_est, ...
            q_actual, 0, 1.3, 30, 0.0, d1, a2, a3, d4, d5, d6, d_tool);

        gripper.DetachAll(est_item);
        pause(0.15);

        % Tramo 6: Retiro rectilíneo hacia el pasillo y regreso seguro
        [q_actual, q_tr6a, t_tr6a] = ejecutar_quintico_cartesiano(robot, p_entrega, R_est, p_aprox_e, R_est, ...
            q_actual, 0, 1.1, 25, 0.0, d1, a2, a3, d4, d5, d6, d_tool);
        [q_actual, q_tr6b, t_tr6b] = ejecutar_quintico_articular(robot, q_actual, q_centro_seguro, 1.1, 25);
        q_tr6 = [q_tr6a; q_tr6b];
        t_tr6 = [t_tr6a; t_tr6a(end) + t_tr6b];
    end

    if i == 1
        log_q_primer_libro = [q_tr1; q_tr2; q_tr3; q_tr4; q_tr5; q_tr6];
        t1 = t_tr1;
        t2 = t1(end) + t_tr2;
        t3 = t2(end) + t_tr3;
        t4 = t3(end) + t_tr4;
        t5 = t4(end) + t_tr5;
        t6 = t5(end) + t_tr6;
        log_t_primer_libro = [t1; t2; t3; t4; t5; t6];
    end

    if i < num_libros
        for s = 1:pasos_banda
            dy = separacion / pasos_banda;
            for j = (i + 1):num_libros
                poses_libros{j}(2, 4) = poses_libros{j}(2, 4) - dy;
                cola_libros{j}.setPose(poses_libros{j});
            end
            pause(0.02);
        end
    end
end

[q_actual, ~, ~] = ejecutar_quintico_articular(robot, q_actual, q_home, 1.3, 30);
fprintf('\nClasificación industrial completada con éxito.\n');

%% 5. Gráficas de trayectoria articular y velocidades (Polinomio Quíntico)
q_continuo = unwrap(log_q_primer_libro);
figure('Name', 'Planificación con Polinomio Quíntico - Ciclo Completo', 'Color', 'w');
subplot(2,1,1);
plot(log_t_primer_libro, rad2deg(q_continuo), 'LineWidth', 1.5);
grid on; title('Posición Articular q(t) con Polinomio Quíntico (Ciclo Libro #1)');
xlabel('Tiempo (s)'); ylabel('Ángulo (°)');
legend('\theta_1', '\theta_2', '\theta_3', '\theta_4', '\theta_5', '\theta_6');

subplot(2,1,2);
dq_num = diff(rad2deg(q_continuo)) ./ diff(log_t_primer_libro);
plot(log_t_primer_libro(1:end-1), dq_num, 'LineWidth', 1.5);
grid on; title('Velocidad Articular dq/dt (Arranque y Frenado Suave en Cero)');
xlabel('Tiempo (s)'); ylabel('Velocidad (°/s)');

%%  FUNCIONES DE PLANIFICACIÓN DE TRAYECTORIAS Y CINEMÁTICA INVERSA
function [q_fin, q_traj, t_vec] = ejecutar_quintico_articular(robot, q_ini, q_fin, T, N)
    t_vec  = linspace(0, T, N)';
    q_traj = zeros(N, 6);
    dq_tot = norm_ang(q_fin - q_ini);

    for k = 1:N
        tau = t_vec(k) / T;
        s = 10*tau^3 - 15*tau^4 + 6*tau^5;
        q_k = norm_ang(q_ini + s * dq_tot);
        q_traj(k, :) = q_k;
        robot.setJoints(rad2deg(q_k));
        pause(T / N);
    end
end

function [q_fin, q_traj, t_vec] = ejecutar_quintico_cartesiano(robot, p_ini, R_ini, p_fin, R_fin, ...
        q_ref, en_banda, T, N, h_arco, d1, a2, a3, d4, d5, d6, d_tool)
    t_vec  = linspace(0, T, N)';
    q_traj = zeros(N, 6);
    q_prev = q_ref;

    for k = 1:N
        tau = t_vec(k) / T;
        s = 10*tau^3 - 15*tau^4 + 6*tau^5;

        p_k = p_ini + s * (p_fin - p_ini) + [0; 0; 4*h_arco*s*(1 - s)];
        R_k = R_fin;

        sols = ik_geometrica_UR5e(p_k, R_k, d1, a2, a3, d4, d5, d6, d_tool);
        q_k  = seleccionar_mejor_ik(sols, q_prev, en_banda, d1, a2, a3, d4, d5, d6, d_tool);
        q_traj(k, :) = q_k;
        q_prev = q_k;

        robot.setJoints(rad2deg(q_k));
        pause(T / N);
    end
    q_fin = q_prev;
end

function q_best = seleccionar_mejor_ik(Q_sol, q_ref, en_banda, d1, a2, a3, d4, d5, d6, d_tool)
    mejor_costo = inf;
    q_best = Q_sol(1, :);
    pesos = [2.2, 1.5, 1.5, 1.0, 1.2, 0.25];

    for i = 1:size(Q_sol, 1)
        q = Q_sol(i, :);
        [p_hombro, p_codo, p_muneca, p_tcp] = puntos_brazo_UR5e(q, d1, a2, a3, d4, d5, d6, d_tool);
        penalizacion = 0;

        % 1. Mantener el codo elevado y evitar pliegues extremos
        if p_codo(3) < 0.40
            penalizacion = penalizacion + 500 * (0.40 - p_codo(3));
        end
        if p_muneca(3) < 0.09
            penalizacion = penalizacion + 800 * (0.09 - p_muneca(3));
        end
        if abs(q(3)) > deg2rad(140)
            penalizacion = penalizacion + 350 * (abs(q(3)) - deg2rad(140));
        end
        if q_ref(3) < 0 && q(3) > 0
            penalizacion = penalizacion + 400;
        end

        % 2. Evitar singularidad de muñeca
        if abs(sin(q(5))) < 0.25
            penalizacion = penalizacion + 900 * (0.25 - abs(sin(q(5))));
        end

        % 3. Evitar autocolisión contra eslabones y columna del UR5e
        d_tcp_brazo = dist_punto_segmento(p_tcp,    p_hombro, p_codo);
        d_mun_brazo = dist_punto_segmento(p_muneca, p_hombro, p_codo);
        d_tcp_col   = dist_punto_segmento(p_tcp,    [0;0;0],  p_hombro);
        d_mun_col   = dist_punto_segmento(p_muneca, [0;0;0],  p_hombro);
        if d_tcp_brazo < 0.20
            penalizacion = penalizacion + 700 * (0.20 - d_tcp_brazo);
        end
        if d_mun_brazo < 0.19
            penalizacion = penalizacion + 700 * (0.19 - d_mun_brazo);
        end
        if d_tcp_col < 0.21
            penalizacion = penalizacion + 700 * (0.21 - d_tcp_col);
        end
        if d_mun_col < 0.19
            penalizacion = penalizacion + 700 * (0.19 - d_mun_col);
        end

        % 4. Evitar chocar con la banda transportadora fuera del acercamiento final
        if ~en_banda && p_codo(1) > 0.30 && p_codo(3) < 0.48
            penalizacion = penalizacion + 900;
        end
        if ~en_banda && p_tcp(1) > 0.25 && p_tcp(3) < 0.12
            penalizacion = penalizacion + 900;
        end

        dq = norm_ang(q - q_ref);
        costo = norm(dq .* pesos) + penalizacion;
        if costo < mejor_costo
            mejor_costo = costo;
            q_best = q;
        end
    end
end

function [p_hombro, p_codo, p_muneca, p_tcp] = puntos_brazo_UR5e(q, d1, a2, a3, d4, d5, d6, d_tool)
    dh = @(th, d, a, al) [
        cos(th), -sin(th)*cos(al),  sin(th)*sin(al), a*cos(th);
        sin(th),  cos(th)*cos(al), -cos(th)*sin(al), a*sin(th);
        0,        sin(al),          cos(al),         d;
        0,        0,                0,               1
    ];
    T1 = dh(q(1), d1, 0, pi/2);
    T2 = T1 * dh(q(2), 0, a2, 0);
    T3 = T2 * dh(q(3), 0, a3, 0);
    T4 = T3 * dh(q(4), d4, 0, pi/2);
    T5 = T4 * dh(q(5), d5, 0, -pi/2);
    TE = T5 * dh(q(6), d6 + d_tool, 0, 0);

    p_hombro = T1(1:3, 4);
    p_codo   = T2(1:3, 4);
    p_muneca = T5(1:3, 4);
    p_tcp    = TE(1:3, 4);
end

function d = dist_punto_segmento(p, a, b)
    ab = b - a;
    t = max(0, min(1, dot(p - a, ab) / dot(ab, ab)));
    proy = a + t * ab;
    d = norm(p - proy);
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

function ang = norm_ang(ang)
    ang = atan2(sin(ang), cos(ang));
end

%% Planificador exclusivo para Estante 1
function [ruta, insercion, corredor] = planificar_rosa(RDK, robot, inicio, pa, pb, R, centro, home, qa, qe, previo, d1,a2,a3,d4,d5,d6,dt)
    RDK.setCollisionActive(1);
    RDK.Render(false);
    guard = onCleanup(@() restaurar_rosa19(RDK,robot,inicio));
    % Probar todas las ramas de CI, no solo la seleccionada por la semilla
    Q = ik_geometrica_UR5e(pa,R,d1,a2,a3,d4,d5,d6,dt);
    Q = inicio + norm_ang(Q-inicio);
    % Priorizar la rama guardada sin imponer el mismo TCP a todos los slots
    E = ik_geometrica_UR5e(pb,R,d1,a2,a3,d4,d5,d6,dt);
    % La correspondencia de ramas se conserva en el orden de la CI geometrica
    costo = vecnorm(norm_ang(Q-qa),2,2) + vecnorm(norm_ang(E-qe),2,2);
    [~,orden] = sort(costo);
    % Corredores con codo extendido; se prueban, no se ejecutan a ciegas
    C = [centro; home];
    for base = [-90 -60 -30 0 30 60 90]
        for hombro = [-70 -90 -110]
            for codo = [-70 -100]
                C(end+1,:) = deg2rad([base hombro codo -90-hombro-codo 90 0]); %#ok<AGROW>
            end
        end
    end
    C = inicio + norm_ang(C-inicio);
    for j = orden(:)'
        frente = Q(j,:);
        % Mantener una rama continua durante toda la insercion.
        ins = zeros(41,6); ins(1,:) = frente;
        valido = true;
        for k=2:41
            u=(k-1)/40; h=10*u^3-15*u^4+6*u^5;
            P = pa+h*(pb-pa);
            A = ik_geometrica_UR5e(P,R,d1,a2,a3,d4,d5,d6,dt);
            prev=ins(k-1,:); A=prev+norm_ang(A-prev);
            [~,idx]=min(vecnorm(A-prev,2,2));
            ins(k,:)=A(idx,:);
            if max(abs(ins(k,:)-prev))>deg2rad(8)
                valido=false; break;
            end
        end
        if ~valido || ~libre_rosa19(RDK,robot,ins), continue; end
        % Primero intentar el traslado directo, luego un corredor intermedio.
        directo=quintico_rosa19(inicio,frente,61);
        if libre_rosa19(RDK,robot,directo([1 end],:))
            ruta=directo; insercion=ins; corredor=[];
            fprintf('Estante 1: rama %d, traslado directo e insercion comprobados.\n',j);
            return;
        end
        [~,ic]=sort(vecnorm(C-inicio,2,2)+vecnorm(C-frente,2,2));
        if ~isempty(previo)
            C(end+1,:) = inicio + norm_ang(previo-inicio);
            ic = [size(C,1); ic(:)];
        end
        for c=ic(:)' 
            mitad=C(c,:);
            a=quintico_rosa19(inicio,mitad,41);
            b=quintico_rosa19(mitad,frente,41);
            if libre_rosa19(RDK,robot,a([1 end],:)) && libre_rosa19(RDK,robot,b([1 end],:))
                ruta=[a;b(2:end,:)]; insercion=ins; corredor=mitad;
                fprintf('Estante 1: rama %d, corredor %d e insercion comprobados.\n',j,c);
                return;
            end
        end
    end
    error('no se encontro traslado e insercion rosa sin colisiones detectadas. No se ejecuta la entrega.');
end

function Q = quintico_rosa19(a,b,N)
    u=linspace(0,1,N)'; h=10*u.^3-15*u.^4+6*u.^5;
    Q=a+h*(b-a);
end

function ok = libre_rosa19(RDK,robot,Q)
    % Comprobar posiciones y segmentos de la misma trayectoria a reproducir
    % El mapa de colisiones debe incluir los eslabones y los obstaculos
    robot.setJoints(rad2deg(Q(1,:)));
    ok=RDK.Collisions()==0;
    if ~ok, return; end
    for k=2:size(Q,1)
        if max(abs(Q(k,:)-Q(k-1,:))) < 1e-10, continue; end
        if robot.MoveJ_Test(rad2deg(Q(k-1,:)),rad2deg(Q(k,:)),1)~=0
            ok=false; return;
        end
        robot.setJoints(rad2deg(Q(k,:)));
        if RDK.Collisions()~=0, ok=false; return; end
    end
end

function comprobar_retiro_rosa(RDK,robot,inicio,Q)
    RDK.Render(false);
    guard=onCleanup(@() restaurar_rosa19(RDK,robot,inicio));
    if ~libre_rosa19(RDK,robot,Q)
        error('retiro rosa bloqueado tras soltar el libro. Revisar contacto con repisa/libro.');
    end
end

function restaurar_rosa19(RDK,robot,q)
    robot.setJoints(rad2deg(q));
    RDK.Render(true);
end

function [q_fin,Q,t] = reproducir_rosa(robot,Q,T)
    t=linspace(0,T,size(Q,1))';
    for k=1:size(Q,1)
        robot.setJoints(rad2deg(Q(k,:)));
        if k<size(Q,1), pause(T/(size(Q,1)-1)); end
    end
    q_fin=Q(end,:);
end
```
