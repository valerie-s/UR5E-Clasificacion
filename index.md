---
title: Inicio
layout: default
nav_order: 1
---

# Celda Industrial de Clasificación de Libros con UR5e
{: .fs-8 }

Documentación técnica, modelado cinemático, control y código fuente en MATLAB para la automatización de una estación de clasificación de libros mediante un manipulador **Universal Robots UR5e** equipado con un gripper de vacío **OnRobot VGC10** en **RoboDK**.
{: .fs-5 .fw-300 }

`UR5e`{: .label .label-blue }
`OnRobot VGC10`{: .label .label-purple }
`MATLAB`{: .label .label-green }
`RoboDK API`{: .label .label-yellow }

[Ver Código Fuente](codigo-fuente.html){: .btn .btn-primary .fs-5 .mb-4 .mb-md-0 .mr-2 }
[Explorar Estación RoboDK](estacion-robodk.html){: .btn .fs-5 .mb-4 .mb-md-0 }

---

## Descripción General del Proyecto

El sistema resuelve un ciclo industrial completo de **alimentación aleatoria, sujeción lateral por el lomo y almacenamiento vertical ordenado** en estanterías diferenciadas por género literario:

1. **Alimentación Estocástica en Banda (`ConveyorReference`):** Generación automática de lotes de 6 libros ($200 \times 140 \times 35\text{ mm}$) con variaciones aleatorias de posición lateral ($X = 200 \pm 10\text{ mm}$), ángulo de guiñada ($\text{yaw} \in [-6^\circ, 6^\circ]$) y género asignado.
2. **Toma Lateral por el Lomo:** Aproximación horizontal calibrada (`ajuste_contacto = 0.060 m`, `ajuste_altura = 0.012 m`) para adherir la ventosa directamente sobre la cara lateral del lomo ($200 \times 35\text{ mm}$) sin colisionar con la banda transportadora.
3. **Clasificación y Colocación Vertical:** Traslado libre de singularidades y colisiones hacia el estante correspondiente (**Romance** en `Frame_Estante` o **Terror** en `Frame_Estante3`), insertando cada ejemplar en posición vertical con el lomo orientado hacia el pasillo frontal.

{: .note }
> Todos los algoritmos de **Cinemática Directa**, **Jacobiano Geométrico**, **Cinemática Inversa Analítica (8 ramas)**, **Control Cinemático (`ode45`)** y **Planificación con Polinomio Quíntico** fueron programados íntegramente en **MATLAB** comunicándose en tiempo real con **RoboDK** mediante `Robolink`.

---

## Arquitectura del Sistema

| Componente | Especificación / Identificador en RoboDK | Función en la Celda |
| :--- | :--- | :--- |
| **Manipulador** | `UR5e` (alcance máximo $850\text{ mm}$, base en $Z = 750\text{ mm}$) | Ejecución de trayectorias articulares y cartesianas de 6 GDL |
| **Efector Final** | `OnRobot VGC10 Vacuum Gripper` ($d_{\text{tool}} = 0.117401\text{ m}$) | Sujeción por vacío sobre el lomo de $200 \times 35\text{ mm}$ |
| **Banda Transportadora** | `ConveyorReference` + plantilla `Libro_base` | Transporte y avance indexado de lotes aleatorios de libros |
| **Estante 1 (Género 1)** | `Frame_Estante` (lado $-Y$, color rosa `[0.92, 0.20, 0.55]`) | Almacenamiento vertical de libros de **Romance** |
| **Estante 3 (Género 2)** | `Frame_Estante3` (lado $+Y$, color azul `[0.15, 0.45, 0.90]`) | Almacenamiento vertical de libros de **Terror** |
| **Targets Calibrados** | `Aprox_Estante1`, `Entrega_Estante1`, `Entrega_Estante3` | Referencias espaciales y articulares de inserción en repisa |

---

## Contenido de la Documentación

* **[Estación en RoboDK](estacion-robodk.html):** Jerarquía de sistemas de referencia, dimensiones de piezas, estrategia de agarre por el lomo y calibración de *Targets*.
* **[Modelado Cinemático](cinematica.html):** Parámetros Denavit-Hartenberg calibrados, Cinemática Directa, Jacobiano Geométrico $6\times 6$ y Cinemática Inversa Geométrica.
* **[Control y Trayectorias](control-trayectorias.html):** Control cinemático en lazo cerrado con pseudoinversa del Jacobiano, polinomios quínticos y detección activa de colisiones.
* **[Código Fuente](codigo-fuente.html):** Scripts completos en MATLAB listos para copiar o descargar.
