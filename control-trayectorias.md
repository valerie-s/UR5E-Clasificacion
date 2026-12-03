---
title: Control y Trayectorias
layout: default
nav_order: 4
---

# Control Cinemático y Planificación de Trayectorias
{: .no_toc }

Este apartado explica cómo se integraron las ecuaciones simbólicas obtenidas en **`proyecto_CD.m`** dentro del controlador cinemático en lazo cerrado (`ode45`) para validar el comportamiento diferencial del UR5e, y cómo se diseñó la planificación suave de trayectorias combinando Polinomio Quíntico, ecuaciones paramétricas, waypoints heurísticos y verificación activa de colisiones para la celda industrial de clasificación.

## Contenido
{: .no_toc .text-delta }

1. TOC
{:toc}

---

## Flujo de Obtención: De `proyecto_CD.m` al Controlador `cc_UR5e`

Para implementar el control cinemático en MATLAB sin penalizar el tiempo de cómputo durante la integración numérica, el desarrollo se dividió en dos etapas conectadas:

1. **Generación simbólica en `proyecto_CD.m`:**  
   A partir de las matrices Denavit-Hartenberg del UR5e y la matriz fija del gripper $T\_6^E$ (`EF = 0.117401 m`), MATLAB calcula simbólicamente el vector de posición cartesiana $X = [x, y, z]^T$ y las 18 derivadas parciales del Jacobiano lineal $J\_l(q) = \frac{\partial X}{\partial q} \in \mathbb{R}^{3 \times 6}$. En estas expresiones simbólicas, la longitud acumulada de la muñeca más la ventosa ($d\_6 + \text{EF} = 0.217001\text{ m}$) aparece representada en forma racional exacta como `4886428113695125133 / 22517998136852480000`.
2. **Evaluación numérica rápida en `cc_UR5e`:**  
   Las expresiones analíticas de `x, y, z` y de cada componente `j11 ... j36` obtenidas en `proyecto_CD.m` se incrustan directamente dentro de la función diferencial `dq = cc_UR5e(t, q)`. De este modo, en cada instante de tiempo $t$, el controlador evalúa funciones trigonométricas puras en microsegundos en lugar de operar con variables simbólicas.

---

## Control Cinemático en Lazo Cerrado (`ode45`)

El control cinemático regula la posición cartesiana del TCP $X(q) = [x, y, z]^T$ hacia un punto objetivo $X\_d = [x\_d, y\_d, z\_d]^T$ retroalimentando el error de posición en tiempo real:

$$e(t) = X(q(t)) - X_d$$

[Descargar Control Cinemático (.m)](assets/CCin.m){: .btn .btn-primary }

### Ley de Control Diferencial y Pseudoinversa

A partir de la relación cinemática diferencial $\dot{X} = J\_l(q)\,\dot{q}$, se define la ley de control por velocidad resuelta:

$$\dot{q}(t) = J_l^{\dagger}(q) \left( \dot{X}_d - K \left( X(q) - X_d \right) \right)$$

donde:
- **$J\_l^{\dagger}(q) = \operatorname{pinv}(J\_l) \in \mathbb{R}^{6 \times 3}$:** Pseudoinversa de Moore-Penrose del Jacobiano traslacional, necesaria porque el robot posee 6 grados de libertad para controlar 3 coordenadas cartesianas de posición (sistema redundante en orientación) y porque garantiza estabilidad numérica cerca de configuraciones singulares.
- **$X\_d = [0.45, -0.25, 0.35]^T\text{ m}$ y $\dot{X\_d} = [0, 0, 0]^T\text{ m/s}$:** Punto objetivo dentro del espacio de trabajo y velocidad deseada nula al alcanzar la meta (regulación punto a punto).
- **$K = \operatorname{diag}(1, 1, 1)\text{ s}^{-1}$:** Matriz diagonal de ganancias proporcionales que asegura que el error decaiga exponencialmente ($\dot{e} + K e = 0 \implies e(t) = e(0)e^{-Kt}$).

### Integración Numérica y Validación en RoboDK

La ecuación diferencial no lineal $\dot{q} = f(t, q)$ se integra en MATLAB mediante **Runge-Kutta de orden 4–5** (`[t, q] = ode45(@cc_UR5e, ts, qi)`) sobre el horizonte $t \in [0, 10]\text{ s}$ con paso $h = 0.1\text{ s}$, partiendo de la condición inicial $q\_i = [0^\circ, -90^\circ, -90^\circ, 0^\circ, 90^\circ, 0^\circ]$. Al transmitir la trayectoria a RoboDK (`robot.setJoints(rad2deg(q(i,:)))`), el TCP converge asintóticamente desde `[-133.30, -491.70, 487.50] mm` hasta `[449.97, -250.01, 350.01] mm` respecto a `UR5e Base` (error estacionario $< 0.03\text{ mm}$):

![Ejecución del Control Cinemático en MATLAB y RoboDK](assets/images/controlcin.jpg)

<video width="100%" controls muted playsinline poster="assets/images/controlcin.png">
  <source src="assets/videos/cc.mp4" type="video/mp4">
  Tu navegador no soporta la reproducción de video HTML5.
</video>

{: .important }
> **Relación con las 2 orientaciones del proyecto:**  
> El controlador cinemático en lazo cerrado (`ode45`) valida la convergencia diferencial de posición ($3 \times 6$), mientras que el requisito de satisfacer **al menos 2 orientaciones** ($R\_{\text{banda}}$ horizontal en banda y $R\_{\text{est}}$ vertical en estante) se resuelve analíticamente mediante **Cinemática Inversa Geométrica** en el ciclo de clasificación de 6 libros.

---

## Planificación de Trayectorias: Polinomio Quíntico + Ec. Paramétrica / Heurística

Para evitar cambios bruscos de velocidad o sacudidas mecánicas (*jerk* infinito) que puedan desprender el libro de la ventosa de vacío, el programa principal integra Polinomio Quíntico con ecuaciones paramétricas y waypoints heurísticos:

[Descargar Programa principal (.m)](assets/finalrob.m){: .btn .btn-primary }

### 1. Escalamiento Temporal con Polinomio Quíntico (5.º Orden)

Todo desplazamiento de duración $T$ se parametriza mediante una variable normalizada $\tau = \frac{t}{T} \in [0, 1]$ gobernada por un polinomio de quinto grado:

$$s(\tau) = a_0 + a_1\tau + a_2\tau^2 + a_3\tau^3 + a_4\tau^4 + a_5\tau^5$$

Al imponer las **6 condiciones de frontera de reposo absoluto** al inicio ($\tau = 0$) y al final ($\tau = 1$) de cada tramo:

$$s(0) = 0, \quad \dot{s}(0) = 0, \quad \ddot{s}(0) = 0, \qquad s(1) = 1, \quad \dot{s}(1) = 0, \quad \ddot{s}(1) = 0$$

se obtienen analíticamente los coeficientes $a\_0 = a\_1 = a\_2 = 0$, $a\_3 = 10$, $a\_4 = -15$ y $a\_5 = 6$, dando lugar al perfil suave:

$$s(\tau) = 10\tau^3 - 15\tau^4 + 6\tau^5$$

$$\dot{s}(\tau) = \frac{30\tau^2 - 60\tau^3 + 30\tau^4}{T}, \qquad \ddot{s}(\tau) = \frac{60\tau - 180\tau^2 + 120\tau^3}{T^2}$$

Este perfil se aplica en dos modalidades dentro del código maestro:
- **Interpolación en Espacio Articular (`ejecutar_quintico_articular`):**  
  Calcula trayectorias de traslado libre entre configuraciones seguras normalizando la diferencia angular más corta:

  $$q(\tau) = q_{\text{ini}} + s(\tau) \cdot \operatorname{norm\_ang}(q_{\text{fin}} - q_{\text{ini}})$$

- **Interpolación en Espacio Cartesiano (`ejecutar_quintico_cartesiano`):**  
  Mueve el TCP en línea recta manteniendo constante la orientación $R\_{\text{fin}}$ y resolviendo en cada muestra $k$ la cinemática inversa (`ik_geometrica_UR5e` + `seleccionar_mejor_ik`), indispensable durante el acercamiento al lomo del libro y la inserción horizontal dentro de la repisa.

### 2. Ecuaciones Paramétricas y Waypoints Heurísticos

El polinomio quíntico se combina con parametrización geométrica y puntos de paso heurísticos para librar todos los obstáculos de la estación:

- **Trayectoria cartesiana paramétrica con arco de despeje:**  
  En `ejecutar_quintico_cartesiano`, la posición intermedia $p(\tau)$ incorpora un término parabólico vertical controlado por el parámetro $h\_{\text{arco}}$:

  $$p(\tau) = p_{\text{ini}} + s(\tau)\,(p_{\text{fin}} - p_{\text{ini}}) + \begin{bmatrix} 0 \\ 0 \\ 4\,h_{\text{arco}}\,s(\tau)\big(1 - s(\tau)\big) \end{bmatrix}$$

  Cuando $h\_{\text{arco}} = 0$, la trayectoria es estrictamente rectilínea (inserción y retiro); cuando $h\_{\text{arco}} > 0$, describe un arco suave sobre el plano horizontal para librar bordes.
- **Parametrización progresiva de lugares en repisa:**  
  La posición de entrega de cada libro dentro de su estante se calcula paramétricamente en función del contador acumulado del género (`idx_slot = conteo_estante(idx_gen) - 1`):

  $$\begin{aligned}
  p_{\text{entrega}} &= p_{\text{ref}} + \big(\text{offset\_inicio\_ancho} + \text{idx\_slot} \cdot \text{paso\_entre\_libros}\big)\,\hat{u}_x \\
  &\quad + \text{ajuste\_profundidad}\,\hat{u}_{\text{prof}} + \Delta z\,\hat{k}
  \end{aligned}$$
  
- **Waypoints heurísticos de corredor central (`q_centro_seguro`):**  
  Antes de cruzar de la banda transportadora hacia cualquiera de los dos estantes, el manipulador transita por el nodo intermedio elevado `q_centro_seguro = deg2rad([0, -85, -130, -55, 90, 0])`, evitando barridos amplios sobre la mesa de trabajo.

---

## Máquina de Estados de 6 Tramos por Libro

Cada ejemplar clasificado ejecuta una secuencia determinista de 6 etapas suavizadas con polinomio quíntico:

| Tramo | Tipo de Movimiento | Trayectoria | Función Operativa |
| :---: | :--- | :--- | :--- |
| **1** | Articular $\rightarrow$ Cartesiano | `q_actual` $\rightarrow$ `p_subida` $\rightarrow$ `p_aprox_lat` | Posicionamiento elevado sobre la banda y descenso al corredor lateral libre |
| **2** | Cartesiano rectilíneo | `p_aprox_lat` $\rightarrow$ `p_agarre` | Acercamiento horizontal calibrado al lomo ($200 \times 35\text{ mm}$) y activación de vacío (`AttachClosest()`) |
| **3** | Cartesiano rectilíneo | `p_agarre` $\rightarrow$ `p_aprox_lat` $\rightarrow$ `p_subida` | Retiro lateral sin arrastrar el libro y elevación a altura segura |
| **4** | Articular / Planificador | `p_subida` $\rightarrow$ `p_aprox_e` | Traslado libre de colisiones hacia la boca frontal del estante destino (`Romance` o `Terror`) |
| **5** | Cartesiano rectilíneo | `p_aprox_e` $\rightarrow$ `p_entrega` | Inserción horizontal recta dejando el libro **vertical** y liberación (`DetachAll(est_item)`) |
| **6** | Cartesiano $\rightarrow$ Articular | `p_entrega` $\rightarrow$ `p_aprox_e` $\rightarrow$ corredor | Retiro rectilíneo fuera de la repisa y retorno al corredor central para el siguiente libro |

### Simulación en RoboDK: Ejecución de Trayectorias con Polinomio Quíntico

En el siguiente video se observa la estación industrial operando de forma continua: el UR5e + OnRobot VGC10 ejecuta los 6 tramos suavizados con el perfil quíntico $s(\tau) = 10\tau^3 - 15\tau^4 + 6\tau^5$, librando los bordes de la banda mediante arcos parabólicos y clasificando cada ejemplar en su estante correspondiente sin colisiones:

<video controls width="100%" preload="metadata">
  <source src="assets/videos/fin4.mp4" type="video/mp4">
  Tu navegador no soporta la reproducción de video HTML5.
</video>

<video controls width="100%" preload="metadata">
  <source src="assets/videos/fin3.mp4" type="video/mp4">
  Tu navegador no soporta la reproducción de video HTML5.
</video>

---

## Planificador Preventivo con Detección de Colisiones (`planificar_rosa`)

Dado que el **Estante 1 (`Romance`)** se ubica en el semiespacio $-Y$ con menor margen libre frente al pedestal y la banda, el programa maestro incorpora la función **`planificar_rosa`**, que simula y verifica toda la maniobra en segundo plano antes de mover físicamente el robot:

1. **Simulación oculta con colisiones activas:** Activa `RDK.setCollisionActive(1)` con `RDK.Render(false)` y protege el estado inicial del robot mediante `onCleanup`.
2. **Búsqueda sobre las 8 ramas de CI:** Evalúa todas las soluciones de `ik_geometrica_UR5e` en el punto frontal `p_aprox_e` (`pa`) y el punto interior `p_entrega` (`pb`), ordenándolas por cercanía a los *Targets* calibrados (`Aprox_Estante1` y `Entrega_Estante1`).
3. **Verificación de continuidad e inserción sin choque:** Interpola 41 pasos quínticos entre `pa` y `pb`, comprobando que ningún salto articular supere $8^\circ$ entre muestras consecutivas y que `RDK.Collisions() == 0` en toda la inserción.
4. **Traslado directo o corredor candidato:** Prueba primero un traslado quíntico directo desde la banda hasta `pa`; si detecta colisión intermedia, evalúa automáticamente una malla de nodos corredor candidatos (variando base, hombro y codo) hasta encontrar una ruta 100 % libre de colisiones tanto para la entrada como para el retiro posterior (`comprobar_retiro_rosa`).
