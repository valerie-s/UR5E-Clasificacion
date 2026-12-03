---
layout: default
title: Modelado Cinemático
nav_order: 3
---

# Modelado Cinemático del UR5e + OnRobot VGC10

El desarrollo cinemático de la celda se divide en dos etapas conectadas directamente: primero se construye el modelo simbólico de **Cinemática Directa y Jacobiano** ([`assets/proyecto_CD.m`](assets/proyecto_CD.m)), cuyas ecuaciones analíticas alimentan al controlador diferencial; posteriormente, se resuelve la **Cinemática Inversa Geométrica** ([`assets/cin_inv.m`](assets/cin_inv.m)) para despejar las 8 configuraciones articulares posibles del manipulador.

---

## 1. Cinemática Directa y Obtención Simbólica del Jacobiano

> **Código fuente asociado:** [Descargar `proyecto_CD.m`](assets/proyecto_CD.m){: .btn }

### Parámetros Denavit-Hartenberg (DH) Calibrados

Para que las coordenadas cartesianas calculadas en MATLAB coincidan al milímetro con el entorno 3D de RoboDK, se incorporó la transformación fija $T\_{6E}$ correspondiente a la extensión axial del efector final OnRobot VGC10 ($d\_{\text{tool}} = 117.401\text{ mm} = 0.117401\text{ m}$):

| Eslabón ($i$) | $\theta\_i$ [rad] | $d\_i$ [m] | $a\_i$ [m] | $\alpha\_i$ [rad] | Descripción |
| :---: | :---: | :---: | :---: | :---: | :--- |
| **1** | $\theta\_1$ | `0.1625` | `0` | $+\pi/2$ | Base / Cintura |
| **2** | $\theta\_2$ | `0` | `-0.4250` | `0` | Hombro |
| **3** | $\theta\_3$ | `0` | `-0.3922` | `0` | Codo |
| **4** | $\theta\_4$ | `0.1333` | `0` | $+\pi/2$ | Muñeca 1 |
| **5** | $\theta\_5$ | `0.0997` | `0` | $-\pi/2$ | Muñeca 2 |
| **6** | $\theta\_6$ | `0.0996` | `0` | `0` | Muñeca 3 (Brida) |
| **Tool ($E$)** | `0` | `0.117401` | `0` | `0` | TCP OnRobot VGC10 |

### Cadena Cinemática Homogénea

A partir de la matriz estándar de transformación homogénea $A\_i(\theta\_i, d\_i, a\_i, \alpha\_i)$, se obtiene la pose total desde la base del UR5e hasta la punta de las ventosas ($T\_0^E$):

$$T_0^E(\mathbf{q}) = T_0^1(\theta_1)\,T_1^2(\theta_2)\,T_2^3(\theta_3)\,T_3^4(\theta_4)\,T_4^5(\theta_5)\,T_5^6(\theta_6)\,T_{6E} = \begin{bmatrix} R_{\text{tcp}}(\mathbf{q}) & \mathbf{p}_{\text{tcp}}(\mathbf{q}) \\ \mathbf{0}^T & 1 \end{bmatrix}$$

Donde el desplazamiento del efector final está dado por:

$$T_{6E} = \begin{bmatrix} 1 & 0 & 0 & 0 \\ 0 & 1 & 0 & 0 \\ 0 & 0 & 1 & 0.117401 \\ 0 & 0 & 0 & 1 \end{bmatrix}$$

### Extracción Analítica del Jacobiano Lineal ($J\_v$)

En el script [`proyecto_CD.m`](assets/proyecto_CD.m) se declaran las articulaciones como variables simbólicas reales (`syms theta1 ... theta6 real`), se simplifica algebraicamente el vector de posición del TCP $\mathbf{p}\_{\text{tcp}} = [x(\mathbf{q}), y(\mathbf{q}), z(\mathbf{q})]^T$ y se calculan sus derivadas parciales mediante `diff(...)` para construir el Jacobiano lineal $J\_v(\mathbf{q}) \in \mathbb{R}^{3 \times 6}$:

$$J_v(\mathbf{q}) = \begin{bmatrix} \frac{\partial x}{\partial \theta_1} & \frac{\partial x}{\partial \theta_2} & \cdots & \frac{\partial x}{\partial \theta_6} \\ \frac{\partial y}{\partial \theta_1} & \frac{\partial y}{\partial \theta_2} & \cdots & \frac{\partial y}{\partial \theta_6} \\ \frac{\partial z}{\partial \theta_1} & \frac{\partial z}{\partial \theta_2} & \cdots & \frac{\partial z}{\partial \theta_6} \end{bmatrix}$$

> **Conexión con el Control Cinemático:** Las expresiones simbólicas exactas de $x, y, z$ y de las 18 componentes $j\_{11} \dots j\_{36}$ generadas en este módulo se exportan directamente al controlador diferencial [`CCin.m`](assets/CCin.m).

### Validación Cruzada MATLAB vs. RoboDK

Al evaluar la configuración de referencia $\mathbf{q} = [0, 0, 0, 0, 0, 0]^T\text{ rad}$, el modelo simbólico coincide con la lectura directa del simulador RoboDK:

| Métrica del TCP | Resultado MATLAB (`CD_UR5e`) | Lectura RoboDK (`UR5e Base`) | Diferencia |
| :--- | :---: | :---: | :---: |
| **Posición $X$** | `-0.8172 m` | `-817.250 mm` | `< 0.05 mm` |
| **Posición $Y$** | `-0.3503 m` | `-350.301 mm` | `0.00 mm` |
| **Posición $Z$** | `0.0628 m` | `62.800 mm` | `0.00 mm` |
| **Orientación ($R\_{\text{tcp}}$)** | Rotación $+90^\circ$ en $X$ | `Rot[90.000, 0.000, 0.000]` | Exacta |

---

## 2. Cinemática Inversa Geométrica (8 Soluciones Analíticas)

> **Código fuente asociado:** [Descargar `cin_inv.m`](assets/cin_inv.m){: .btn }

Para operar en tiempo real dentro de la celda industrial sin depender de métodos iterativos lentos, se programó la función analítica `ik_geometrica_UR5e`, que desacopla la posición y orientación de la muñeca esférica del UR5e.

### Desacoplamiento Geométrico Paso a Paso

Dada una pose cartesiana deseada $(\mathbf{p}\_d, R\_d)$:

1. **Retroceso al centro de la muñeca ($\mathbf{p}\_{05}$):**  
   Se resta la longitud total desde la articulación 5 hasta la punta de la ventosa ($d\_6 + d\_{\text{tool}} = 0.217001\text{ m}$) a lo largo del eje de aproximación $\hat{\mathbf{z}}\_d = R\_d(:,3)$:

   $$\mathbf{p}_{05} = \mathbf{p}_d - (d_6 + d_{\text{tool}})\,\hat{\mathbf{z}}_d$$

2. **Ángulo de cintura ($\theta\_1$ — 2 soluciones):**  
   Proyectando $\mathbf{p}\_{05}$ en el plano horizontal $XY$ y compensando el desplazamiento lateral del hombro $d\_4$:

   $$\theta_1 = \operatorname{atan2}(p_{05,y},\, p_{05,x}) + \operatorname{atan2}\!\left(d_4,\, \pm\sqrt{p_{05,x}^2 + p_{05,y}^2 - d_4^2}\right)$$

3. **Ángulos de muñeca ($\theta\_5, \theta\_6$ y suma $\theta\_{234}$ — 2 soluciones):**  
   Proyectando la rotación deseada en la trama 1 ($R\_1^6 = (R\_0^1)^T R\_d$):

   $$\theta_5 = \pm\arccos\!\left(\sin\theta_1 R_{d,13} - \cos\theta_1 R_{d,23}\right)$$

   $$\theta_6 = \operatorname{atan2}\!\left(\frac{-r_{32}}{\sin\theta_5},\, \frac{r_{31}}{\sin\theta_5}\right), \qquad \theta_{234} = \operatorname{atan2}\!\left(\frac{-r_{23}}{\sin\theta_5},\, \frac{-r_{13}}{\sin\theta_5}\right)$$

4. **Mecanismo planar de 2 eslabones ($\theta\_3, \theta\_2, \theta\_4$ — 2 soluciones):**  
   Trasladando $\mathbf{p}\_{05}$ al centro de la articulación 4 ($\mathbf{p}\_{14}$) en el plano del brazo, se aplica la ley de cosenos para codo arriba / codo abajo:

   $$\cos\theta_3 = \frac{p_{14,x}^2 + p_{14,y}^2 - a_2^2 - a_3^2}{2 a_2 a_3}, \qquad \theta_3 = \pm\arccos(\cos\theta_3)$$

   $$\theta_2 = \operatorname{atan2}(p_{14,y},\, p_{14,x}) - \operatorname{atan2}(a_3\sin\theta_3,\, a_2 + a_3\cos\theta_3), \qquad \theta_4 = \theta_{234} - \theta_2 - \theta_3$$

La combinación de las ramas $(\pm\theta\_1) \times (\pm\theta\_5) \times (\pm\theta\_3)$ genera las **$2 \times 2 \times 2 = 8$ soluciones analíticas exactas**.

### Integración con Matrices de RoboDK y las 2 Orientaciones ($R\_1$ y $R\_2$)

En el módulo [`assets/cin_inv.m`](assets/cin_inv.m), el algoritmo se conecta a la estación abierta en RoboDK (`RDK = Robolink`) y lee en tiempo real las matrices homogéneas absolutas (`PoseAbs()`) de la base del robot (`UR5e Base`), de un libro activo en la banda (`Lib_Gen_*` o `Put Conveyor`) y del estante destino (`Frame_Estante`), expresándolas respecto al robot en metros mediante $T\_{\text{rel}} = T\_{\text{base}}^{-1} \cdot T\_{\text{obj}}$:

- **Orientación 1 — Recogida sobre banda ($R\_1$):**  
  Toma la posición de la cara superior del ejemplar ($p\_1 = p\_{\text{lib}} + [0, 0, 0.0175]^T\text{ m}$) y rota la matriz del libro $180^\circ$ alrededor de su eje $X$ para que el eje $Z$ de la ventosa apunte verticalmente hacia abajo ($-Z$) siguiendo la orientación del libro en la banda:

  $$R_1 = R_{\text{libro}} \begin{bmatrix} 1 & 0 & 0 \\ 0 & -1 & 0 \\ 0 & 0 & -1 \end{bmatrix}$$

- **Orientación 2 — Inserción horizontal en estante ($R\_2$):**  
  A partir de la posición de `Frame_Estante` ($p\_{\text{est}}$), construye una base ortonormal donde el eje $Z$ de la ventosa apunta horizontalmente hacia el interior de la repisa ($\hat{z}\_{\text{tool}}$), el eje $Y$ se alinea verticalmente con la gravedad ($\hat{y}\_{\text{tool}} = [0, 0, -1]^T$) y $\hat{x}\_{\text{tool}} = \hat{y}\_{\text{tool}} \times \hat{z}\_{\text{tool}}$, generando tanto un punto de alineación previa ($p\_{2,\text{aprox}}$ a $14\text{ cm}$ afuera) como el punto final en el centro libre de la repisa ($p\_2$):

  $$R_2 = \begin{bmatrix} \hat{x}_{\text{tool}} & \hat{y}_{\text{tool}} & \hat{z}_{\text{tool}} \end{bmatrix}$$

> **Evolución en la celda completa (`F21`):** En el programa maestro [`assets/finalrob.m`](assets/finalrob.m), esta misma función `ik_geometrica_UR5e` se reutiliza orientando $R\_{\text{banda}}$ horizontalmente hacia el lomo lateral del libro ($200 \times 35\text{ mm}$) para evitar colisionar con la repisa superior al insertarlo de pie.

### Validación Matemática contra Cinemática Directa (`fk_UR5e`)

Antes de enviar los movimientos a RoboDK (`MoveJ` hacia $q\_1$ y $q\_{2,\text{aprox}}$, seguido de inserción lineal `MoveL` hacia $q\_2$), el script reconstruye la matriz homogénea $T\_{\text{verif}} = \text{fk\_UR5e}(q)$ y mide el error euclidiano de posición y la norma de Frobenius de rotación, confirmando precisión de máquina:

| Pose Evaluada | Error de Posición $\lVert p\_{\text{verif}} - p\_d \rVert\_2$ | Error de Rotación $\lVert R\_{\text{verif}} - R\_d \rVert\_F$ |
| :--- | :---: | :---: |
| **Orientación 1 (Banda)** | `1.89e-16 m` | `4.26e-16` |
| **Orientación 2 (Estante)** | `1.24e-16 m` | `3.90e-16` |


### Simulación en RoboDK: Ejecución de las Orientaciones ($R\_1$ y $R\_2$)

En el siguiente video se comprueba el movimiento del UR5e + OnRobot VGC10 ejecutando las configuraciones calculadas por `ik_geometrica_UR5e`: aproximación vertical ($-Z$) sobre la banda transportadora para recogida y giro horizontal de $90^\circ$ para inserción limpia en las repisas:

<video controls width="100%" preload="metadata">
  <source src="assets/videos/CININVERSA.mp4" type="video/mp4">
</video>

---

## 3. Selector Multi-Criterio Anti-Colisión (`seleccionar_mejor_ik`)

De las 8 soluciones devueltas por `ik_geometrica_UR5e`, el selector filtra la configuración óptima evaluando una función de costo respecto a la postura previa $q\_{\text{ref}}$:

- **En la validación base (`cin_inv.m`):** Minimiza la distancia angular normalizada $\lVert\operatorname{norm\_ang}(q - q\_{\text{ref}})\rVert\_2$ y penaliza configuraciones donde la altura del codo $z\_{\text{codo}} = d\_1 + a\_2\sin(\theta\_2)$ cae por debajo de $0.25\text{ m}$.
- **En la celda industrial (`finalrob.m`):** Amplía el costo con pesos articulares $W = [2.2, 1.5, 1.5, 1.0, 1.2, 0.25]$, evasión de singularidad de muñeca ($\lvert\sin\theta\_5\rvert < 0.25$), bloqueo de inversión de codo ($\theta\_3$) y verificación geométrica punto-segmento (`dist_punto_segmento`) para evitar autocolisiones o invasiones sobre la banda transportadora.

---

[← Volver al Inicio](index.md) · [Siguiente: Control y Trayectorias →](control-trayectorias.md)
