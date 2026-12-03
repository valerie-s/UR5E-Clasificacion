---
title: Estación en RoboDK
layout: default
nav_order: 2
---

# Diseño y Calibración de la Celda en RoboDK
{: .no_toc }

## Contenido
{: .no_toc .text-delta }

1. TOC
{:toc}

---

## Jerarquía de Sistemas de Referencia

Para garantizar que todas las posiciones de agarre y entrega permanezcan dentro de la envolvente de trabajo efectiva del **UR5e** ($R_{\text{máx}} = 850\text{ mm}$) sin singularidades de hombro ni colisiones con el mobiliario, la estación se estructuró en torno a la base del manipulador elevada sobre un pedestal a $Z = 750\text{ mm}$:

* **`UR5e Base`:** Origen del sistema de coordenadas de cálculo en MATLAB (`T_base = base_ur5e.PoseAbs()`). Todas las matrices homogéneas de los libros y estantes se transforman respecto a este marco mediante $T_{\text{rel}} = T_{\text{base}}^{-1} \cdot T_{\text{abs}}$.
* **`ConveyorReference`:** Marco de referencia de la banda transportadora donde se instancian dinámicamente los ejemplares (`Lib_Gen_i_Genero`) a partir de la plantilla oculta `Libro_base`.
* **`Frame_Estante` (Estante 1 — Romance):** Ubicado en el semiespacio $-Y$, orientado con apertura frontal hacia el robot para recibir los libros rosas.
* **`Frame_Estante3` (Estante 3 — Terror):** Ubicado en el semiespacio $+Y$, orientado simétricamente para recibir los libros azules.

---

## Geometría del Libro y Estrategia de Agarre por el Lomo

Cada libro modelado en RoboDK (`Libro_base`) tiene dimensiones físicas de **$200 \times 140 \times 35\text{ mm}$**:
* **Largo (portada):** $200\text{ mm}$
* **Ancho (profundidad):** $140\text{ mm}$
* **Grosor (lomo):** $35\text{ mm}$

{: .important }
> **¿Por qué tomar el libro por el costado del lomo?**  
> Si la ventosa sujetara el libro por la portada superior ($200 \times 140\text{ mm}$), al girarlo para colocarlo verticalmente en la repisa la herramienta chocaría contra la repisa superior o lateral del estante. Al sujetarlo horizontalmente por el **costado del lomo ($200 \times 35\text{ mm}$)**, el robot realiza una inserción rectilínea horizontal limpia y deja el libro apoyado verticalmente sobre su base de $140 \times 35\text{ mm}$ con el lomo mirando hacia afuera.

### Calibración Local del Contacto en Banda (Versión F21)

En la etapa de recogida (`Sección 4.A` del script maestro), la pose del libro en la banda se descompone en sus ejes principales (`eje_largo_lib` y `eje_ancho_lib`) y se aplican dos parámetros de calibración local:

```matlab
% Calibración local del contacto con el lomo [m]
ajuste_contacto = 0.060; % Acercamiento horizontal hacia la cara del lomo
ajuste_altura   = 0.012; % Elevación de seguridad (12 mm) sobre la superficie de la banda

p_agarre_f20 = p_centro_lib - 0.070 * eje_ancho_lib;
p_aprox_f20  = p_agarre_f20 - 0.120 * eje_ancho_lib;
p_subida     = p_aprox_f20 + [0; 0; 0.24];

p_aprox_lat = p_aprox_f20 + [0; 0; ajuste_altura];
p_agarre    = p_agarre_f20 + ajuste_contacto * eje_ancho_lib + [0; 0; ajuste_altura];
```

---

## Acomodo Vertical Progresivo en Repisas

Dentro de cada estante, los libros se colocan uno junto al otro desplazándose a lo largo del eje $+X$ (`dir_interior_ancho = [1; 0; 0]`) con un paso fijo mayor al grosor del libro ($35\text{ mm}$) para evitar empalmes:

| Parámetro | Estante 1 (`Romance`) | Estante 3 (`Terror`) | Descripción |
| :--- | :---: | :---: | :--- |
| **`offset_inicio_ancho`** | `0.030 m` | `0.085 m` | Margen inicial desde el borde de referencia |
| **`paso_entre_libros`** | `0.052 m` | `0.052 m` | Separación lateral entre ejemplares ($52\text{ mm}$) |
| **`ajuste_profundidad`** | `0.090 m` | `0.055 m` | Profundidad de inserción hacia el fondo del mueble |
| **`dist_aprox_estante`** | `0.220 m` | `0.220 m` | Distancia de seguridad frontal previa a la inserción lineal |
