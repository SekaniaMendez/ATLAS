# CAD de superficies observadas

```sh
./createCAD.sh output/fusion/SESION/lidar/mediciones.ply output/cad-mi-recorrido
```

El destino debe ser nuevo. Se conserva el PLY y los datos crudos. El entorno
de `scripts/setupGeometry.sh` incluye `ezdxf`; no se necesitan sensores ni una
red neuronal. La exportación predeterminada usa **ASCII DXF R12 básico** con
entidades `LINE` y `3DFACE`, sin `POLYLINE`, XDATA, diccionarios, proxies,
objetos extendidos ni referencias a fuentes.

Se generan cinco DXF y un modelo binario compacto:

- `planta_proyeccion_R12.dxf`: proyección XY de la estructura **vertical** en
  **todas las alturas**, separado por capas. Es la vista de planta principal.
- `proyeccion_otras_superficies_R12.dxf`: suelo, techo y otros planos proyectados,
  separados para que sus contornos no oculten la planta estructural.
- `contornos_3d_R12.dxf`: líneas 3D de los bordes medidos; versión ligera.
- `modelo_3d_superficies_R12.dxf`: caras 3D de planos **y detalles no planos**.
  Es más completo y más grande. Para ver las caras, usar vista isométrica y
  estilo sombreado; el modo alámbrico muestra las aristas de los triángulos.
- `planta_corte_R12.dxf`: corte opcional a una altura concreta. No representa
  toda la planta y no debe confundirse con la proyección anterior.
- `modelo_superficies.glb`: las mismas caras observadas en formato binario
  compacto para visores 3D/Blender. Su transformación raíz convierte Z arriba
  de ATLAS a Y arriba de glTF; no cambia la escala métrica.

En CAD, usar **Zoom Extensión**. La escala es **1 unidad = 1 metro**: seleccionar
METROS al importar. R12 básico no utiliza metadatos modernos de unidades.
Se conserva el marco local original del SLAM, Z arriba; no se convierten las
coordenadas a RTK ni se garantiza exactitud topográfica.

La exportación ya no descarta los detalles que no forman planos grandes.
La conversión offline busca hasta 128 hipótesis y conserva hasta 320 parches,
para no agotar el presupuesto con los planos más grandes antes de recuperar
paredes transversales. No modifica los límites del visor en vivo ni los umbrales
de ajuste geométrico; la configuración efectiva queda en el informe.
Reconstruye superficies locales sobre mediciones mediante conexiones
acotadas, manteniendo zonas no observadas e indicadores de cobertura.
`cad_report_R12.json` cuantifica qué fracción de la nube está a menos de 4 cm
del modelo, mediciones que carecen de superficie, límites de soporte, tipos
de entidades y resultados de relectura/auditoría DXF. Esa tolerancia es de
aproximación respecto de la nube, **no la precisión del SLAM**.

No se extienden paredes hasta esquinas supuestas ni se usan envolventes para
cerrar habitaciones. Las etiquetas de muro/suelo/techo son sugerencias
geométricas revisables. La capa `DETALLE_MEDIDO` incluye superficies sin
reconocimiento semántico. Los contornos pueden simplificarse hasta 3 cm, con
verificación frente a su borde original; las caras mantienen el soporte medido.
Los contornos LINE omiten huecos menores de 0,01 m² para reducir ruido visual;
las caras 3D conservan los huecos medidos, incluidos los pequeños.

La proyección de todas las alturas puede incluir dinteles o material encima
de puertas: no confirma huecos ni delimita automáticamente una habitación.
El corte independiente conserva los huecos medidos a su altura. Si el suelo
está respaldado por gravedad y contexto vertical, ese corte queda 1,20 m por
encima. Para elegir una Z local absoluta:

```sh
build/structure-venv/bin/python tools/structure/export_cad_compatible.py \
  --input output/fusion/SESION/lidar/mediciones.ply --output output/cad-otro-corte \
  --section-z 0.25
```

Si un mapa perdió seguimiento, la conversión no recupera por sí misma las
zonas no mapeadas. Incluso reprocesando todo el archivo, la cobertura se refiere
a las **mediciones disponibles**, no a un edificio completo ni a superficies
detrás de obstáculos. Las fuentes se conservan para revisión.

La auditoría del intercambio DXF no garantiza estabilidad de una instalación
de CAD. En esta Mac, AutoCAD 2027 se cerró también al abrir un archivo mínimo
de tres entidades y desde Inicio sin dibujos. El fallo de esa aplicación es
independiente de la completitud del modelo y permanece pendiente de resolver.
La guía del fabricante está en
[AutoCAD para Mac se cierra al iniciar](https://www.autodesk.com/support/technical/article/caas/sfdcarticles/sfdcarticles/AutoCAD-AutoCAD-LT-for-Mac-crashes-or-freezes-at-startup.html).

## Planos independientes por nivel

Para separar plantas se deben indicar alturas de suelo estimadas a partir de
superficies horizontales y del recorrido. La altura del sensor no es la altura
del suelo. Una proyección de todas las alturas mezcla las plantas aunque el
modelo 3D conserve correctamente sus coordenadas Z.

```sh
build/structure-venv/bin/python tools/structure/export_floor_plans.py \
  --input output/diagnostics/20261101-gate-recovery/candidate-v4/map.ply \
  --levels output/diagnostics/20261101-floor-plans/levels.json \
  --output output/cad/planos-por-nivel
```

El JSON contiene `levels`, con `id`, `name`, `z_min_m`, `z_max_m` y
`section_z_m` para cada nivel; `floor_z_m` documenta su suelo estimado.
Las bandas de contexto deben ser independientes y el corte debe estar dentro
de su banda. Los límites están en Z local absoluta, en metros.

Cada DXF incluye un corte exacto de las paredes medidas y, en otra capa, una
proyección de su soporte vertical **recortado primero a la banda Z del nivel**.
Un fragmento que cruza dos niveles puede aportar geometría distinta a cada
plano; no se proyecta completo en ambos. Se conservan los huecos observados y
la separación entre componentes. El informe conserva las cotas y la
procedencia de las líneas; en los DXF las líneas quedan en Z=0 y mantienen el
mismo origen y escala XY, para poder superponer los planos.

En la captura de dos plantas, el suelo bajo se estima cerca de Z=-0,80 m y el
alto alrededor de Z=2,10–2,19 m. Los cortes usados son Z=0,40 m y Z=3,30 m.
Las bandas de paredes excluyen las cotas de suelo y techo para reducir su
interferencia; no son una delimitación completa del volumen de cada planta.
Las referencias exteriores que coincidan en altura pueden permanecer: la
selección por Z no certifica que una pared pertenezca a la casa. Tampoco se
rellenan habitaciones, puertas o escaleras sin suficiente soporte medido.

### Conexión de escalera en ambas plantas

Una escalera atraviesa las bandas de los dos pisos. Después de revisar el
soporte local de sus huellas, se puede añadir su proyección completa como
conexión entre niveles, manteniendo intactos los cortes de paredes:

```sh
build/structure-venv/bin/python tools/structure/add_stair_plans.py \
  --base output/cad/20261101-212056-plantas-separadas \
  --stairs output/diagnostics/20261101-stairs/stair_features.json \
  --output output/cad/20261101-212056-plantas-con-escalera
```

El archivo de evidencia contiene `source_sha256` y `features`, cada una con
`id`, `kind` (`tread` o `landing`), `outline_xyz_m` y `holes_xyz_m` opcionales.
Los anillos deben estar cerrados y describir soporte medido en las mismas
coordenadas que la nube. Esta herramienta comprueba la correspondencia de
fuente y los DXF previos; no realiza reconocimiento semántico ni convierte
una trayectoria inclinada en peldaños.

Las capas `ESCALERA_MEDIDA` y `DESCANSO_MEDIDO` muestran en ambos planos el
mismo soporte entre plantas. Se conservan huecos y componentes separados,
sin extender las huellas hasta un ancho supuesto. Son proyecciones en Z=0;
las alturas originales quedan en `escalera_medida.json` y en la procedencia
de cada línea. Estas capas se pueden ocultar independientemente de los muros.
No deben interpretarse como cotas de fabricación ni como prueba de que todos
los peldaños quedaron capturados.
