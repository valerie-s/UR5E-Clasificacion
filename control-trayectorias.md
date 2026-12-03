---
title: Control y Trayectorias
layout: default
nav_order: 4
---

# Control Cinemático y Planificación de Trayectorias
{: .no_toc }

## Contenido
{: .no_toc .text-delta }

1. TOC
{:toc}

---

## Control Cinemático en Lazo Cerrado (`ode45`)

Para validar el modelo diferencial del manipulador antes de ejecutar ciclos completos de *Pick & Place*, se implementó un controlador cinemático por velocidad en el espacio cartesiano (`cc_UR5e`):

$$\dot{q}(t) = J^{\dagger}(q) \left( \dot{X}_d - K \left( X(q) - X_d \right) \right)$$

donde:
* $X(q) = [x, y, z]^T$ es la posición cartesiana obtenida por cinemática directa.
* $X_d = [0.45, -0.25, 0.35]^T\text{ m}$ es el punto objetivo y $\dot{X}_d = [0, 0, 0]^T$ la velocidad deseada de llegada.
* $J^{\dagger}(q) = \operatorname{pinv}(J)$ es la pseudoinversa de Moore-Penrose del Jacobiano traslacional $3 \times 6$.
* $K = \operatorname{diag}(1, 1, 1)$ es la matriz de ganancias proporcionales.
* La integración numérica se realiza con el solver Runge-Kutta de orden 4–5 (`ode45`) en el intervalo $t \in [0, 10]\text{ s}$ con paso $h = 0.1\text{ s}$.

---

## Planificación Suave con Polinomio Quíntico

Todos los desplazamientos de la celda industrial se parametrizan mediante un **polinomio quíntico** normalizado $s(\tau)$ con $\tau = t / T \in [0, 1]$:

$$s(\tau) = 10\tau^3 - 15\tau^4 + 6\tau^5$$

Sus derivadas primera y segunda satisfacen las condiciones de frontera de reposo absoluto al inicio y al final de cada tramo:

$$s(0) = 0, \quad s(1) = 1, \quad \dot{s}(0) = \dot{s}(1) = 0, \quad \ddot{s}(0) = \ddot{s}(1) = 0$$

Esto garantiza perfiles continuos de posición $q(t)$, velocidad $\dot{q}(t)$ y aceleración $\ddot{q}(t)$ sin sacudidas mecánicas (*jerk* acotado):

1. **Espacio Articular (`ejecutar_quintico_articular`):**
   $$q(\tau) = q_{\text{ini}} + s(\tau) \cdot \operatorname{norm\_ang}(q_{\text{fin}} - q_{\text{ini}})$$
2. **Espacio Cartesiano (`ejecutar_quintico_cartesiano`):**
   $$p(\tau) = p_{\text{ini}} + s(\tau)\,(p_{\text{fin}} - p_{\text{ini}}) + \begin{bmatrix} 0 \\ 0 \\ 4 h_{\text{arco}} s(\tau)(1 - s(\tau)) \end{bmatrix}$$
   resolviendo `ik_geometrica_UR5e` y `seleccionar_mejor_ik` en cada instante discreto para asegurar inserciones y retiros estrictamente rectilíneos.

---

## Secuencia de 6 Tramos por Ciclo de Clasificación

Cada libro clasificado ejecuta una máquina de estados de 6 tramos suaves:

| Tramo | Espacio | Movimiento | Propósito Operativo |
| :---: | :--- | :--- | :--- |
| **1** | Articular $\to$ Cartesiano | `q_actual` $\to$ `p_subida` $\to$ `p_aprox_lat` | Posicionamiento elevado y descenso al corredor lateral libre |
| **2** | Cartesiano lineal | `p_aprox_lat` $\to$ `p_agarre` | Acercamiento horizontal recto al lomo ($200 \times 35\text{ mm}$) + `AttachClosest()` |
| **3** | Cartesiano lineal | `p_agarre` $\to$ `p_aprox_lat` $\to$ `p_subida` | Retiro lateral y elevación de seguridad sobre la banda |
| **4** | Articular / Planificador | `p_subida` $\to$ `p_aprox_e` | Traslado seguro hacia la boca del estante destino sin autocolisión |
| **5** | Cartesiano lineal | `p_aprox_e` $\to$ `p_entrega` | Inserción horizontal recta dejando el libro **vertical** + `DetachAll(est_item)` |
| **6** | Cartesiano $\to$ Articular | `p_entrega` $\to$ `p_aprox_e` $\to$ corredor | Retiro rectilíneo del estante y retorno al corredor central |

---

## Planificador con Detección Activa de Colisiones (`planificar_rosa`)

Para el **Estante 1 (`Romance`)**, ubicado en el cuadrante $-Y$ con menor holgura geométrica frente al pedestal y la banda, el script incorpora un planificador preventivo (`planificar_rosa`) que valida la trayectoria **antes de ejecutar cualquier movimiento físico**:

1. Activa el motor de colisiones de RoboDK (`RDK.setCollisionActive(1)`) en modo oculto (`RDK.Render(false)`).
2. Evalúa las 8 ramas de CI ordenadas por cercanía a los *Targets* calibrados (`Aprox_Estante1` y `Entrega_Estante1`).
3. Verifica continuidad articular ($\max |\Delta q_k| \le 8^\circ$) y ausencia de colisiones punto a punto (`RDK.Collisions() == 0` y `robot.MoveJ_Test(...) == 0`) tanto en la inserción (`ins`) como en el traslado directo o mediante un nodo corredor intermedio (`corredor`).
4. Comprueba previamente el retiro tras soltar el libro (`comprobar_retiro_rosa`) invirtiendo la secuencia (`flipud`).
