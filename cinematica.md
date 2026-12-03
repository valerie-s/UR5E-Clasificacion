---
title: Modelado Cinemático
layout: default
nav_order: 3
---

# Modelado Cinemático del UR5e + OnRobot VGC10
{: .no_toc }

En esta sección se detalla el modelado matemático completo del manipulador **UR5e** acoplado al efector final de vacío **OnRobot VGC10**, abarcando la parametrización Denavit-Hartenberg (DH), la obtención simbólica de las ecuaciones de posición y del Jacobiano mediante el script **`ecuacionesCD.m`**, su validación frente a RoboDK y la resolución analítica de las 8 ramas de Cinemática Inversa Geométrica.

## Contenido
{: .no_toc .text-delta }

1. TOC
{:toc}

---

## Parámetros Denavit-Hartenberg (DH) Calibrados

Para que el modelo matemático en MATLAB coincida con la simulación física en RoboDK, se empleó la convención estándar de **Denavit-Hartenberg** considerando los 6 grados de libertad rotacionales del UR5e más una transformación axial fija ($T\_6^E$) que desplaza el origen desde la brida de la muñeca hasta la punta de la ventosa (TCP).

El desplazamiento axial del efector final medido directamente en RoboDK es `EF = 0.117401 m`, por lo que la distancia total desde el eje de la muñeca 2 hasta el punto de contacto de la ventosa es:

$$d_6 + \text{EF} = 0.0996 + 0.117401 = 0.217001\text{ m}$$

| Eslabón $i$ | $\theta_i$ [rad] | $d_i$ [m] | $a_i$ [m] | $\alpha_i$ [rad] | Articulación / Elemento |
| :---: | :---: | :---: | :---: | :---: | :--- |
| **1** | $\theta\_1$ | `0.1625` | `0` | $\pi / 2$ | Base $\rightarrow$ Hombro |
| **2** | $\theta\_2$ | `0` | `-0.425` | `0` | Hombro $\rightarrow$ Codo (brazo superior) |
| **3** | $\theta\_3$ | `0` | `-0.3922` | `0` | Codo $\rightarrow$ Muñeca 1 (antebrazo) |
| **4** | $\theta\_4$ | `0.1333` | `0` | $\pi / 2$ | Muñeca 1 |
| **5** | $\theta\_5$ | `0.0997` | `0` | $-\pi / 2$ | Muñeca 2 |
| **6** | $\theta\_6$ | `0.0996` | `0` | `0` | Muñeca 3 (brida de herramienta) |
| **TCP ($E$)** | `0` | `0.117401` | `0` | `0` | Punta de ventosa OnRobot VGC10 |

La configuración inicial de reposo (`q_home`) utilizada como referencia en toda la celda industrial es:

$$q_{\text{home}} = \begin{bmatrix} 0^\circ & -90^\circ & -90^\circ & 0^\circ & 90^\circ & 0^\circ \end{bmatrix}$$

---

## Cinemática Directa Simbólica (`proyectoCD.m`)

Para no derivar manualmente expresiones trigonométricas extensas ni cometer errores algebraicos, se desarrolló un programa simbólico dedicado llamado **`proyectoCD.m`** utilizando el *Symbolic Math Toolbox* de MATLAB (`syms theta1 theta2 theta3 theta4 theta5 theta6 real`).

[Descargar ecuacionesCD.m (.m)](src/proyectoCD.m){: .btn .btn-primary }

### 1. Construcción de Matrices Homogéneas Encadenadas

Cada eslabón $i$ se representa mediante su matriz de transformación homogénea estándar $T\_{i-1}^i \in SE(3)$:

$$T_{i-1}^i = \begin{bmatrix} \cos\theta_i & -\sin\theta_i\cos\alpha_i & \sin\theta_i\sin\alpha_i & a_i\cos\theta_i \\ \sin\theta_i & \cos\theta_i\cos\alpha_i & -\cos\theta_i\sin\alpha_i & a_i\sin\theta_i \\ 0 & \sin\alpha_i & \cos\alpha_i & d_i \\ 0 & 0 & 0 & 1 \end{bmatrix}$$

Al incorporar la matriz de traslación pura del *vacuum gripper* sobre el eje $Z\_6$:

$$T_6^E = \begin{bmatrix} 1 & 0 & 0 & 0 \\ 0 & 1 & 0 & 0 \\ 0 & 0 & 1 & 0.117401 \\ 0 & 0 & 0 & 1 \end{bmatrix}$$

el script multiplica secuencialmente toda la cadena cinemática ($T\_0^2 = T\_0^1 T\_1^2, \dots, T\_0^6 = T\_0^5 T\_5^6$) y simplifica algebraicamente el producto final:

$$T_0^E(\theta_1, \dots, \theta_6) = \operatorname{simplify}\!\left(T_0^1 \, T_1^2 \, T_2^3 \, T_3^4 \, T_4^5 \, T_5^6 \, T_6^E\right) = \begin{bmatrix} R_{\text{tcp}}(q) & p_{\text{tcp}}(q) \\ \mathbf{0}^T & 1 \end{bmatrix}$$

De la cuarta columna de $T\_0^E$ se extraen las tres ecuaciones analíticas de posición cartesiana del TCP respecto a `UR5e Base`:

$$x = T_0^E(1,4), \qquad y = T_0^E(2,4), \qquad z = T_0^E(3,4)$$

### 2. Validación Numérica contra RoboDK

Al evaluar $T\_0^E(q)$ en la configuración cero $q = [0, 0, 0, 0, 0, 0]\text{ rad}$, los resultados simbólicos de MATLAB coinciden exactamente con la lectura cartesiana del TCP en RoboDK:

| Variable del TCP | Resultado en MATLAB (`proyectoCD.m`) | Lectura en RoboDK (`UR5e Base`) | Diferencia |
| :--- | :---: | :---: | :---: |
| **Posición $X$** | `-0.8172 m` | `-817.250 mm` | `0.00 mm` |
| **Posición $Y$** | `-0.3503 m` | `-350.301 mm` | `0.00 mm` |
| **Posición $Z$** | `0.0628 m` | `62.800 mm` | `0.00 mm` |
| **Orientación** | $R\_x(+90^\circ)$ | `Rot[90.000°, 0.000°, 0.000°]` | `0.00°` |

---

## Obtención del Jacobiano Geométrico ($6 \times 6$)

El Jacobiano Geométrico $J(q) \in \mathbb{R}^{6 \times 6}$ relaciona las velocidades articulares $\dot{q} = [\dot{\theta}\_1, \dots, \dot{\theta}\_6]^T$ con la velocidad lineal $v = [\dot{x}, \dot{y}, \dot{z}]^T$ y angular $\omega = [\omega\_x, \omega\_y, \omega\_z]^T$ del efector final:

$$\begin{bmatrix} v \\ \omega \end{bmatrix} = J(q)\,\dot{q} = \begin{bmatrix} J_l(q) \\ J_\omega(q) \end{bmatrix} \dot{q}$$

Dentro de **`proyectoCD.m`**, sus dos bloques se calculan simbólicamente de la siguiente manera:

1. **Jacobiano Lineal o Traslacional ($J\_l \in \mathbb{R}^{3 \times 6}$):**  
   Se obtiene aplicando diferenciación parcial simbólica (`diff`) de cada coordenada cartesiana $(x, y, z)$ del TCP respecto a cada una de las seis variables articulares $\theta\_1 \dots \theta\_6$:

   $$J_l(q) = \begin{bmatrix} \frac{\partial x}{\partial \theta_1} & \frac{\partial x}{\partial \theta_2} & \frac{\partial x}{\partial \theta_3} & \frac{\partial x}{\partial \theta_4} & \frac{\partial x}{\partial \theta_5} & \frac{\partial x}{\partial \theta_6} \\ \frac{\partial y}{\partial \theta_1} & \frac{\partial y}{\partial \theta_2} & \frac{\partial y}{\partial \theta_3} & \frac{\partial y}{\partial \theta_4} & \frac{\partial y}{\partial \theta_5} & \frac{\partial y}{\partial \theta_6} \\ \frac{\partial z}{\partial \theta_1} & \frac{\partial z}{\partial \theta_2} & \frac{\partial z}{\partial \theta_3} & \frac{\partial z}{\partial \theta_4} & \frac{\partial z}{\partial \theta_5} & \frac{\partial z}{\partial \theta_6} \end{bmatrix}$$

   > **Nota física sobre la sexta columna:** Como la ventosa OnRobot VGC10 es axialmente simétrica respecto al eje $Z\_6$ ($a\_6 = 0$, traslación pura en $Z\_6$), girar $\theta\_6$ modifica la orientación del libro pero no desplaza la posición $(x, y, z)$ del TCP; por ello, las derivadas parciales $\frac{\partial x}{\partial \theta\_6} = \frac{\partial y}{\partial \theta\_6} = \frac{\partial z}{\partial \theta\_6} = 0$ (`j16 = j26 = j36 = 0`).

2. **Jacobiano Angular ($J\_\omega \in \mathbb{R}^{3 \times 6}$):**  
   Dado que las 6 articulaciones del UR5e son de revolución, cada columna $i$ corresponde al vector unitario $z\_{i-1}$ del eje de giro de esa articulación expresado respecto a la base, el cual se extrae directamente de la tercera columna (`1:3, 3`) de las matrices acumuladas $T\_0^1 \dots T\_0^5$:

   $$J_\omega(q) = \begin{bmatrix} z_0 & z_1 & z_2 & z_3 & z_4 & z_5 \end{bmatrix}, \qquad z_0 = \begin{bmatrix} 0 \\ 0 \\ 1 \end{bmatrix}, \quad z_i = T_0^i(1:3, 3)$$

{: .note }
> **Conexión directa con el Control Cinemático:** Las expresiones simbólicas explícitas de `x, y, z` y de los 18 elementos `j11 ... j36` generadas en la ventana de comandos por **`proyectoCD.m`** fueron transferidas directamente al script de control cinemático (`cc_UR5e`), evitando recalcular derivadas simbólicas dentro del integrador numérico `ode45`.

---

## Cinemática Inversa Geométrica (8 Soluciones Analíticas)

Mientras que la cinemática directa calcula la pose del TCP a partir de los ángulos articulares, la **Cinemática Inversa (CI)** resuelve el problema opuesto: dada una matriz homogénea deseada $T\_d = \begin{bmatrix} R\_d & p\_d \\ \mathbf{0}^T & 1 \end{bmatrix}$ leída en tiempo real desde RoboDK (`PoseAbs()`), encontrar los ángulos $q = [\theta\_1, \dots, \theta\_6]$ que colocan la ventosa exactamente en esa posición y orientación.

[Descargar Cinemática Inversa Geométrica (.m)](src/03_cinematica_inversa_geometrica.m){: .btn .btn-primary }

La función `ik_geometrica_UR5e` resuelve de forma cerrada las **8 configuraciones articulares posibles** ($2 \times 2 \times 2$) mediante desacoplamiento geométrico en 4 etapas:

1. **Desacople del centro de la muñeca ($p\_{05}$):**  
   Retrocede desde el TCP deseado $p\_d$ a lo largo del eje de aproximación de la ventosa ($z\_d = R\_d(:,3)$) la longitud combinada de la brida y el gripper:

   $$p_{05} = p_d - (d_6 + \text{EF})\,z_d$$

2. **Articulación de la base ($\theta\_1$ — 2 ramas: hombro izquierdo / derecho):**  
   Proyecta $p\_{05}$ sobre el plano horizontal $XY$ y descuenta el desplazamiento lateral del hombro ($d\_4 = 0.1333\text{ m}$):

   $$\theta_1 = \operatorname{atan2}(p_{05,y},\, p_{05,x}) + \operatorname{atan2}\!\left(d_4,\; \pm\sqrt{p_{05,x}^2 + p_{05,y}^2 - d_4^2}\right)$$

3. **Articulaciones de muñeca ($\theta\_5$, $\theta\_6$ y suma $\theta\_{234}$ — 2 ramas: muñeca arriba / abajo):**  
   Proyecta la orientación deseada $R\_d$ sobre la trama 1 mediante $R\_1^6 = (R\_0^1)^T R\_d$ para despejar analíticamente:

   $$\theta_5 = \pm\arccos\!\left(\sin(\theta_1)R_{d,13} - \cos(\theta_1)R_{d,23}\right)$$

   Cuando $|\sin\theta\_5| > 10^{-6}$ (fuera de singularidad de muñeca), se obtienen $\theta\_6$ y la orientación acumulada del brazo $\theta\_{234} = \theta\_2 + \theta\_3 + \theta\_4$:

   $$\theta_6 = \operatorname{atan2}\!\left(\frac{-r_{16,32}}{\sin\theta_5},\; \frac{r_{16,31}}{\sin\theta_5}\right), \qquad \theta_{234} = \operatorname{atan2}\!\left(\frac{-r_{16,23}}{\sin\theta_5},\; \frac{-r_{16,13}}{\sin\theta_5}\right)$$

4. **Mecanismo planar de 2 eslabones ($\theta\_3, \theta\_2, \theta\_4$ — 2 ramas: codo arriba / abajo):**  
   Con las longitudes del brazo superior ($a\_2 = -0.425\text{ m}$) y del antebrazo ($a\_3 = -0.3922\text{ m}$), aplica la ley de cosenos sobre el plano vertical del brazo:

   $$\cos\theta_3 = \frac{p_{14,x}^2 + p_{14,y}^2 - a_2^2 - a_3^2}{2 a_2 a_3}, \qquad \theta_3 = \pm\arccos(\cos\theta_3)$$

   $$\theta_2 = \operatorname{atan2}(p_{14,y},\, p_{14,x}) - \operatorname{atan2}\!\left(a_3\sin\theta_3,\; a_2 + a_3\cos\theta_3\right), \qquad \theta_4 = \theta_{234} - \theta_2 - \theta_3$$

### Variación de la Matriz de Rotación $R\_d$ en la Tarea Industrial (2 Orientaciones)

Para cumplir con las exigencias de manipulación de libros de $200 \times 140 \times 35\text{ mm}$, el algoritmo varía analíticamente la matriz $R\_d$ en dos orientaciones ortogonales distintas:

- **Orientación 1 — Sujeción horizontal por el lomo (`R_banda`):**  
  El eje $Z$ de la ventosa apunta horizontalmente hacia el costado del libro en la banda (`eje_ancho_lib`), mientras el eje $X$ se alinea verticalmente hacia arriba (`[0; 0; 1]`), permitiendo adherirse a la cara lateral de $200 \times 35\text{ mm}$ sin colisionar con la banda transportadora.
- **Orientación 2 — Inserción vertical en repisa (`R_est`):**  
  El eje $Z$ de la ventosa apunta horizontalmente hacia el fondo del estante correspondiente (`Frame_Estante` en $-Y$ o `Frame_Estante3` en $+Y$) con el eje $X$ vertical, rotando el ejemplar $90^\circ$ en el espacio para depositarlo de pie con el lomo hacia el pasillo.

---

## Selector Multi-Criterio Anti-Colisión (`seleccionar_mejor_ik`)

De las 8 soluciones devueltas por `ik_geometrica_UR5e`, varias pueden provocar inversiones bruscas de codo, atravesar la banda transportadora o golpear la columna del propio robot. La función `seleccionar_mejor_ik` evalúa cada rama $q\_i$ mediante una función de costo ponderada:

$$C(q) = \left\| W \odot \operatorname{norm\_ang}(q - q_{\text{ref}}) \right\|_2 + P_{\text{codo}} + P_{\text{sing}} + P_{\text{autocol}} + P_{\text{banda}}$$

- **Continuidad articular ponderada ($W$):** Prioriza transiciones suaves en la base, hombro y codo ($W = [2.2, 1.5, 1.5, 1.0, 1.2, 0.25]$) respecto a la configuración anterior $q\_{\text{ref}}$.
- **Altura segura de codo y muñeca ($P\_{\text{codo}}$):** Penaliza ramas donde la altura del codo cae por debajo de $0.40\text{ m}$, la muñeca baja de $0.09\text{ m}$ o se invierte el signo de $\theta\_3$ respecto al estado previo.
- **Evasión de singularidades ($P\_{\text{sing}}$):** Penaliza configuraciones donde $|\sin\theta\_5| < 0.25$ para evitar velocidades infinitas en la muñeca.
- **Prevención de autocolisión ($P\_{\text{autocol}}$):** Calcula las posiciones 3D de hombro, codo, muñeca y TCP (`puntos_brazo_UR5e`) y verifica la distancia mínima punto-segmento (`dist_punto_segmento`) para impedir que la herramienta se acerque a menos de $0.18\text{ m}$ del brazo superior o de la columna base.
- **Protección de la banda ($P\_{\text{banda}}$):** Durante los traslados elevados (`~en_banda`), penaliza cualquier rama cuyo codo o efector invada el volumen ocupado por la banda transportadora.
