# Compensación de movimiento dentro del barrido

ATLAS mantiene el deskew rotacional por giroscopio y añade una corrección de
traslación acotada usando posiciones SLAM aceptadas. No es un estimador LIO
completo: el acelerómetro sigue usándose para inicializar gravedad y comprobar
quietud, sin doble integración ni desplazamiento inercial acumulado.

`MotionTrajectory` ajusta una trayectoria cuadrática a las últimas 5–7 poses
fiables, anclada en la posición aceptada más reciente. Usa intervalos reales,
incluso si no son uniformes, y resta timestamps enteros antes de convertirlos a
segundos. Predice únicamente el movimiento relativo dentro del siguiente
barrido. La predicción global de pose, sus puertas de aceptación y los límites
del registro punto-plano permanecen independientes de esa aceleración.

El modelo necesita al menos 250 ms de historial sin pérdida, 30–150 ms entre
poses y un barrido/horizonte de hasta 150 ms. Exige residuo máximo de ajuste de
6 mm, coherencia con las dos velocidades más recientes, aceleración entre
0,15 y 2,5 m/s², y velocidad dentro del límite configurado del SLAM. La diferencia
respecto a la compensación anterior de velocidad constante debe estar acotada
por 35 mm para **todos** los instantes del barrido. Son límites de aceptación
del modelo de movimiento, no declaraciones de exactitud del mapa.

Ante una condición incumplida se usa la velocidad constante anterior para todo
el barrido. No se recorta una aceleración excesiva para hacerla pasar. Un cambio
de segmento/reloj, pérdida de seguimiento, pose no fiable o salto temporal
reinicia la ventana. Después de una recuperación vuelve a reunir observaciones.
La trayectoria es causal: una frenada o aceleración nueva no puede inferirse
antes de aparecer en posiciones aceptadas; los giros o movimientos bruscos no
quedan resueltos universalmente por este modelo.

Los puntos y los orígenes de rayos para el filtro temporal usan exactamente el
mismo modelo. Así no se borra una superficie con un origen de rayo calculado
según otra trayectoria. La máscara del operador se aplica en las coordenadas
nativas del sensor antes del deskew y de transformar puntos al mapa.

La configuración está en `VoxelSlamConfig::motion_compensation`. Puede
desactivarse con `enabled=false` para comparar reproducciones con la traslación
original. Los archivos crudos no cambian.

`slam_session.txt` registra modelos intentados y sus motivos de abstención,
barridos aceptados con el modelo cuadrático, reinicios de historial, máximos
observados de aceleración/corrección y sesgo de giroscopio. No debe interpretarse
un contador de intentos como número de barridos incorporados al mapa.

Los timestamps vienen del paquete del sensor más el offset de cada punto.
El adaptador Livox reparte esos offsets según el intervalo declarado por el
paquete; el motor comprueba monotonía, límites del paquete, reloj común y
cobertura de IMU sin huecos excesivos. Esto no mide un desfase físico residual.
La rotación IMU→LiDAR es una configuración validada como cuaternión unitario;
su valor se exporta, pero este cambio **no calibra ni verifica físicamente** esa
extrínseca. La sincronización de cámara es un sistema separado.

`ImuTracker::stationary_now(end)` exige 500 ms cubiertos, suficientes muestras,
giro corregido por sesgo y aceleración estable. No altera muestras ni reinicia
la calibración. Se abstiene ante vibración excesiva y huecos. Un IMU no distingue
reposo de movimiento a velocidad constante: la creación de referencias también
debe verificar estabilidad de las poses y soporte geométrico independiente.

Las pruebas sintéticas comparan una pared inmóvil observada mientras el sensor
acelera o frena y gira, con tiempos de poses no uniformes. También cubren
velocidad constante, reloj/segmento distinto, extrapolación excesiva, poses
ruidosas, límites de corrección, sesgo de IMU y huecos temporales. La prueba
geométrica debe complementarse con reproducción de capturas reales; no se
promete precisión centimétrica sin contraste externo.

## Comprobación registrada

La reproducción íntegra de `20261101-212056-3351twxh` se comparó con el mismo
ejecutable, cambiando sólo la activación de esta compensación. Ambas variantes
leyeron/despacharon los 1.221.933 eventos, aceptaron 5.294 poses con timestamps
idénticos y terminaron sin huecos de seguimiento ni errores fatales. Se mantuvo
la vista de 360° histórica para aislar el cambio de movimiento.

El modelo cuadrático se utilizó en 1.520 barridos; los otros 3.774 mantuvieron
la velocidad constante. La mayor cota de corrección aplicada fue 32,33 mm,
inferior al límite configurado de 35 mm. La diferencia entre trayectorias tuvo
mediana 7,76 mm y percentil95 de 15,04 mm: estas cifras comparan algoritmos,
**no miden error respecto al lugar real**. El informe está en
`output/diagnostics/20261101-motion-compensation/comparison.json`.
