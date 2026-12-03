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