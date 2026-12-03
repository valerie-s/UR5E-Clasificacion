---
title: Modelado Cinemático
layout: default
nav_order: 3
---

# Modelado Cinemático del UR5e + OnRobot VGC10
{: .no_toc }

## Contenido
{: .no_toc .text-delta }

1. TOC
{:toc}

---

## Parámetros Denavit-Hartenberg (DH) Calibrados

El modelo cinemático del manipulador **UR5e** incorpora la longitud axial calibrada del gripper de vacío **OnRobot VGC10** ($d_{\text{tool}} = 0.117401\text{ m}$) directamente sobre el desplazamiento del sexto eslabón ($d_6 + d_{\text{tool}}$):

| Eslabón $i$ | $\theta_i$ [rad] | $d_i$ [m] | $a_i$ [m] | $\alpha_i$ [rad] | Descripción |
| :---: | :---: | :---: | :---: | :---: | :--- |
| **1** | $\theta_1$ | `0.1625` | `0` | $\pi / 2$ | Base $\rightarrow$ Hombro |
| **2** | $\theta_2$ | `0` | `-0.425` | `0` | Brazo superior |
| **3** | $\theta_3$ | `0` | `-0.3922` | `0` | Antebrazo |
| **4** | $\theta_4$ | `0.1333` | `0` | $\pi / 2$ | Muñeca 1 |
| **5** | $\theta_5$ | `0.0997` | `0` | $-\pi / 2$ | Muñeca 2 |
| **6** | $\theta_6$ | `0.0996` | `0` | `0` | Brida de herramienta |
| **TCP** | `0` | `0.117401` | `0` | `0` | Punta de ventosa OnRobot VGC10 |

La configuración inicial de reposo (`q_home`) empleada en toda la celda es:

$$q_{\text{home}} = \begin{bmatrix} 0^\circ & -90^\circ & -90^\circ & 0^\circ & 90^\circ & 0^\circ \end{bmatrix}$$

---

## Cinemática Directa y Jacobiano Geométrico

Cada transformación homogénea individual $T_{i-1}^i$ se construye mediante la convención estándar de Denavit-Hartenberg:

$$T_{i-1}^i = \begin{bmatrix} \cos\theta_i & -\sin\theta_i\cos\alpha_i & \sin\theta_i\sin\alpha_i & a_i\cos\theta_i \\ \sin\theta_i & \cos\theta_i\cos\alpha_i & -\cos\theta_i\sin\alpha_i & a_i\sin\theta_i \\ 0 & \sin\alpha_i & \cos\alpha_i & d_i \\ 0 & 0 & 0 & 1 \end{bmatrix}$$

La pose completa del TCP respecto a `UR5e Base` se obtiene como $T_0^E = T_0^1 T_1^2 T_2^3 T_3^4 T_4^5 T_5^6 T_6^E$. A partir de ella se deriva el **Jacobiano Geométrico** $J(q) \in \mathbb{R}^{6 \times 6}$:

$$J(q) = \begin{bmatrix} J_l(q) \\ J_\omega(q) \end{bmatrix} = \begin{bmatrix} \frac{\partial p}{\partial \theta_1} & \frac{\partial p}{\partial \theta_2} & \cdots & \frac{\partial p}{\partial \theta_6} \\ z_0 & z_1 & \cdots & z_5 \end{bmatrix}$$

---

## Cinemática Inversa Geométrica (8 Soluciones Analíticas)

Dado un vector de posición deseada $p_d \in \mathbb{R}^3$ y una matriz de orientación $R_d = [x_d, y_d, z_d] \in SO(3)$, la función `ik_geometrica_UR5e` calcula de forma cerrada las **8 configuraciones articulares posibles** ($2 \times 2 \times 2$) mediante desacoplamiento cinemático:

1. **Centro de la muñeca esférica ($p_{05}$):**
   $$p_{05} = p_d - (d_6 + d_{\text{tool}}) \, z_d$$
2. **Articulación de base ($\theta_1$, 2 ramas: hombro izquierdo / derecho):**
   $$\theta_1 = \operatorname{atan2}(p_{05,y}, p_{05,x}) + \operatorname{atan2}\left(d_4, \pm\sqrt{p_{05,x}^2 + p_{05,y}^2 - d_4^2}\right)$$
3. **Articulación de muñeca ($\theta_5$, 2 ramas: muñeca arriba / abajo):**
   $$\theta_5 = \pm \arccos\left(\sin(\theta_1) R_{d,13} - \cos(\theta_1) R_{d,23}\right)$$
4. **Orientación final ($\theta_6$ y $\theta_{234} = \theta_2 + \theta_3 + \theta_4$):** Se extraen analíticamente de la matriz de rotación relativa $R_1^6$ cuando $|\sin(\theta_5)| > 10^{-6}$.
5. **Mecanismo planar de 2 eslabones ($\theta_3, \theta_2, \theta_4$, 2 ramas: codo arriba / abajo):** Se resuelve mediante ley de cosenos sobre el triángulo formado por $a_2 = -0.425\text{ m}$ y $a_3 = -0.3922\text{ m}$.

---

## Selector Multi-Criterio Anti-Colisión (`seleccionar_mejor_ik`)

Para elegir la rama óptima entre las 8 soluciones de `ik_geometrica_UR5e`, el algoritmo evalúa una función de costo ponderada $C(q)$ con penalizaciones geométricas explícitas:

$$C(q) = \left\| W \odot \operatorname{norm\_ang}(q - q_{\text{ref}}) \right\|_2 + P_{\text{codo}} + P_{\text{sing}} + P_{\text{autocol}} + P_{\text{banda}}$$

* **Codo elevado y continuidad:** Penaliza configuraciones donde $z_{\text{codo}} < 0.40\text{ m}$, $z_{\text{muñeca}} < 0.09\text{ m}$, $|\theta_3| > 140^\circ$ o cambios bruscos de signo en $\theta_3$.
* **Evasión de singularidad de muñeca:** Penaliza fuertemente cualquier rama con $|\sin(\theta_5)| < 0.25$.
* **Prevención de autocolisión:** Calcula la distancia mínima punto-segmento (`dist_punto_segmento`) desde el TCP y la muñeca hacia el brazo superior ($p_{\text{hombro}} \to p_{\text{codo}}$) y la columna base ($[0,0,0]^T \to p_{\text{hombro}}$).
* **Protección de banda transportadora:** Fuera del tramo final de agarre (`~en_banda`), penaliza invasiones del codo o del TCP sobre el volumen de la banda.
