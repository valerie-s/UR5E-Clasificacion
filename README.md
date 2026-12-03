# Celda Industrial de Clasificación de Libros con UR5e (Just the Docs)

Documentación técnica del Proyecto Final de Robótica publicada con **Jekyll** y el tema **[Just the Docs](https://just-the-docs.github.io/just-the-docs/)**.

## Estructura del Repositorio

```text
├── _config.yml                              # Configuración del tema Just the Docs
├── _includes/
│   └── head_custom.html                     # Soporte MathJax 3 para ecuaciones LaTeX
├── Gemfile                                  # Dependencias de GitHub Pages / Jekyll
├── index.md                                 # Página principal del proyecto
├── estacion-robodk.md                       # Diseño de la celda y calibración en RoboDK
├── cinematica.md                            # Parámetros DH, CD, Jacobiano y CI Geométrica
├── control-trayectorias.md                  # Control cinemático ode45 y Polinomio Quíntico
├── codigo-fuente.md                         # Documentación y código fuente completo en MATLAB
└── src/
    ├── 01_cinematica_directa_dh.m
    ├── 02_control_cinematico_ur5e.m
    ├── 03_cinematica_inversa_geometrica.m
    └── 04_celda_clasificacion_libros_F21.m
```

## Publicación en GitHub Pages

1. Sube todos los archivos de esta carpeta a la raíz de tu repositorio en GitHub.
2. Ve a **Settings → Pages**.
3. En **Build and deployment**, selecciona **Source: Deploy from a branch**, rama **`main`** y carpeta **`/ (root)`**.
4. Guarda los cambios; GitHub Actions compilará automáticamente el sitio con el tema **Just the Docs**.
