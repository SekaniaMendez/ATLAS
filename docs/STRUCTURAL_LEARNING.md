# Propuestas estructurales con una red local pequeña

ATLAS incluye un prototipo de red para proponer **otro, pared o suelo** sobre
parches geométricos medidos. Usa coordenadas del LiDAR y contexto espacial;
no procesa fotografías, no descarga pesos y no llama a servicios externos.

La red es un MLP de **12 entradas → 16 unidades tanh → 3 salidas softmax**,
con 259 parámetros. El entrenamiento usa NumPy en la CPU de la Mac. La
inferencia C++ está generada en un encabezado sin dependencias de aprendizaje
automático; no necesita CUDA, PyTorch ni una GPU para este tamaño de modelo.

**Es un arranque provisional con supervisión geométrica débil.** Las tres
carpetas de anotaciones encontradas para estas fuentes estaban en revisión 0,
sin grupos confirmados por una persona. Las reglas geométricas proporcionan
pseudoetiquetas declaradas. Aprender a reproducirlas no demuestra reconocimiento
semántico ni precisión en lugares nuevos.

## Qué puede decidir

El orden de clases del modelo es `other=0`, `wall=1`, `floor=2`. Estos IDs son
internos del clasificador de estructura y **no son los IDs del catálogo de
etiquetado**: allí suelo, pared y otras categorías conservan sus propios IDs.
`other` incluye techo, mobiliario, regiones pequeñas y observaciones que no
satisfacen las reglas de pared/suelo.

La salida propone una categoría. No crea un anclaje, no corrige una trayectoria
ni confirma una referencia por sí sola. La integración debe exigir por separado
soporte medido suficiente, gravedad válida, estabilidad en varios fotogramas y
observabilidad de los grados de libertad necesarios. Una pared aislada no fija
todo el movimiento, y un suelo aislado no determina yaw ni posición sobre él.
Los valores softmax son puntuaciones del prototipo, no probabilidades de acierto
calibradas.

Sin gravedad documentada se rechaza la propuesta. Una normal horizontal no
distingue suelo de techo: se incorpora posición vertical relativa y cuánto
soporte de pared se observa por encima y por debajo del parche. El signo de la
normal no se usa para inferir suelo.

## Datos y separación de capturas

El modelo versionado está en `config/models/structural_patch_v1/`:

- `structural_patch_mlp.json`: pesos, normalización, orden de clases y entradas.
- `structural_patch_mlp.hpp`: inferencia C++17 generada con los mismos valores.
- `training_samples.json`: características de cada parche, clase de referencia,
  captura y procedencia de la etiqueta.
- `training_report.json`: métricas, SHA-256 de entradas/modelo/código y separación
  entre entrenamiento y captura reservada.

Las fuentes son cuatro PLY originales: las capturas `20261028-172542`,
`20261028-172733`, `lidar-gnss-zTNBQj` y
`20261101-212056-3351twxh`. No se mezclan versiones de recuperación ni copias de
diagnósticos. Se retienen puntos reales con una reducción espacial determinista
para limitar el coste de extraer planos; no se inventan puntos ni ejemplos
geométricos aumentados.

La captura completa `lidar-gnss-zTNBQj` queda fuera del entrenamiento del modelo
entregado. Contiene ejemplos de las tres clases propuestas, incluido suelo. Las
otras tres capturas, incluida la más reciente, entrenan el modelo. Una primera
prueba exploratoria reservó `20261028-172733`, pero esa captura no aportó ningún
suelo según las reglas y no servía para comprobar esa clase. Los hiperparámetros
se mantienen fijos; el informe adicional deja fuera cada captura por turnos.

La media y escala se calculan sólo con las observaciones de entrenamiento de
cada división. Se rechazan capturas, hashes de fuente y nubes canónicas repetidas
entre divisiones. Los parches de una captura nunca se reparten al azar entre
entrenamiento y prueba. Aun así, distintas capturas pueden recorrer el mismo
lugar: no existe todavía una separación verificada por identidad del lugar.

Las métricas actuales miden **acuerdo con reglas geométricas** en capturas
reservadas, no exactitud frente a verdad humana. El número de parches es pequeño;
en especial hay pocos suelos de entrenamiento. El informe conserva las matrices
de confusión y las cantidades por clase para que una clase ausente no parezca
validada. No debe usarse este resultado para afirmar robustez general ni para
aceptar anclajes sin controles geométricos y temporales.

## Contrato de características

Todas las distancias se expresan en metros, en el mapa original con Z alineado
con gravedad. Las características son invariantes ante una traslación común o
rotación común alrededor de Z; no se normaliza el lugar cambiando sus medidas.

| Índice | Entrada del modelo | Definición |
| ---: | --- | --- |
| 0 | `abs_nz` | Valor absoluto de Z de la normal unitaria. |
| 1 | `log1p_area_m2` | `log(1 + área)` del parche. |
| 2 | `log1p_support_count` | `log(1 + puntos de soporte)`. |
| 3 | `rmse_m` | Residuo RMS del plano medido. |
| 4 | `log1p_extent_major_m` | `log(1 + sqrt(12 λmax))`. |
| 5 | `log1p_extent_minor_m` | `log(1 + sqrt(12 λmid))`. |
| 6 | `vertical_extent_m` | Máximo Z menos mínimo Z de los vértices. |
| 7 | `relative_height` | `(origin.z − scene_z05) / max(scene_z95 − scene_z05, 0.5)`. |
| 8 | `scene_vertical_span_m` | `max(0, scene_z95 − scene_z05)`. |
| 9 | `wall_above_m` | Mayor extensión de pared cercana por encima del origen. |
| 10 | `wall_below_m` | Mayor extensión de pared cercana por debajo del origen. |
| 11 | `gravity_aligned` | 1 cuando la referencia de gravedad es válida; 0 en otro caso. |

Los autovalores se obtienen de la covarianza **de los vértices del parche**,
centrada en su media y dividida por la cantidad de vértices. Las extensiones así
definidas no dependen de un rectángulo alineado con los ejes globales XY. `z05` y
`z95` son percentiles 5 y 95 de los puntos medidos del mapa usado como contexto.

Una pared de contexto tiene `abs(n.z) ≤ 0.25`, área de al menos 0.15 m² y al menos
80 puntos de soporte. Se considera cercana cuando la distancia XY entre los
orígenes no supera la suma de sus radios XY más 0.5 m; cada radio es la máxima
distancia XY de sus vértices al origen. Se toma la mayor extensión positiva hacia
arriba y abajo. Este contexto es aproximado y no identifica por sí solo plantas
separadas, techos complejos o espacios adyacentes.

`make_structural_features` aplica `log1p` y los límites declarados en JSON/header.
`predict_structural_patch` aplica la media/escala entrenada, limita las entradas
normalizadas a ±6 y evalúa el MLP. No se deben normalizar dos veces sus entradas.
Entradas no finitas o gravedad ausente devuelven `valid=false` en C++.

```cpp
#include "config/models/structural_patch_v1/structural_patch_mlp.hpp"

atlas::learning::StructuralPatchInputs inputs{/* valores crudos en el orden documentado */};
auto features = atlas::learning::make_structural_features(inputs);
auto proposal = atlas::learning::predict_structural_patch(features);
// proposal.valid, proposal.label y proposal.probabilities[other, wall, floor]
// La aceptación geométrica/temporal del anclaje se comprueba por separado.
```

## Repetir o continuar el entrenamiento

Desde el repositorio, con el entorno de geometría ya instalado:

```sh
build/structure-venv/bin/python tools/learning/train_structural.py \
  --input output/20261028-172542/mapa.ply \
  --input output/20261028-172733/mapa.ply \
  --input output/lidar-gnss-zTNBQj/mediciones.ply \
  --input output/fusion/20261101-212056-3351twxh/lidar/mediciones.ply \
  --holdout-capture lidar-gnss-zTNBQj \
  --output build/structural-learning-new-run \
  --allow-pseudo-labels --leave-one-capture-out
```

El destino debe estar vacío para no sustituir un modelo existente. Omitir
`--allow-pseudo-labels` limita el entrenamiento a etiquetas humanas suficientes;
si faltan muestras o clases, se detiene en lugar de inventarlas.

El lector de anotaciones verifica hashes y orden de puntos sin abrir el almacén
para escritura. Las etiquetas humanas tienen prioridad cuando cubren al menos
el 80% del parche con una categoría consistente en al menos el 90% de lo revisado.
Si hay revisión parcial o contradictoria, el parche se excluye en vez de
sustituirla por una regla. Los parches que contienen puntos ignorados también se
excluyen. Las categorías humanas distintas de suelo/pared se agrupan como otro
para este clasificador específico.

Para avanzar hacia un modelo evaluable hace falta confirmar paredes, suelos,
techos y contraejemplos de mobiliario en varias capturas y **varios lugares**.
Entonces se debe reservar un lugar completo y medir errores frente a anotación
humana antes de ampliar su influencia en el SLAM.

Las pruebas en `tests/learning/` comprueban invariancia de características,
contexto de suelo/techo, separación por captura, lectura sin modificar etiquetas,
reproducibilidad e igualdad numérica de Python y el encabezado C++ generado.
