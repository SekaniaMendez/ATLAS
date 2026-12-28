# Guía de referencias locales en iPhone y iPad

En **Mapa** la tarjeta indica el número de la referencia en captura. El aro magenta
lleva la misma etiqueta, por ejemplo **Ref. 4**, sobre su origen en el mapa. La
etiqueta sigue ese punto al girar o acercar la vista y se oculta al salir del encuadre.
Sostén el equipo frente a una esquina con el suelo
visible. La barra muestra los segundos de estabilidad confirmados por la Mac en
ventanas independientes de aproximadamente dos segundos.

Durante una toma en el iPhone, una franja muestra el número de referencia, los
segundos validados y la indicación de movimiento. Toca la franja o el mapa para
ver los controles y el detalle. Otro toque en el mapa o la flecha hacia arriba
vuelve a ocultarlos. Puedes seguir girando y acercando la nube con los gestos habituales.

Si queda pendiente una cara, la tarjeta indica cuántas veces se ha medido la
segunda pared. Por ejemplo, **2/3 vistas** significa que falta una observación
independiente y compatible. Con un parche localizado, la guía indica el lado
respecto al frente del sensor y la altura a la que debes apuntar. Sigue
indicaciones como **Gira lentamente a la derecha** o **Mantén el sensor estable
en esta dirección**. En el montaje `cable-front`, el frente es el lado del cable. En el mapa, la
diana **turquesa** con la etiqueta **Apunta aquí** señala el parche medido.
Si todavía falta localizar la cara, busca la esquina o el lateral de un pilar.
Si falta piso, incluye la unión entre el piso y la pared.

Si el movimiento de la mano supera la tolerancia, la tarjeta muestra el motivo y
conserva el progreso. Al volver al mismo sector dentro de 15 segundos, la Mac compara
su geometría antes de reanudar. Si corresponde a otro lugar, comienza una nueva toma.
El estado **guardada** confirma que la referencia se añadió al recorrido.

La Mac identifica caras verticales a partir de la superficie medida, su extensión,
el número de retornos y el error del ajuste al plano. La cara puede pertenecer
a una pared o a un pilar. La referencia se guarda cuando su geometría se mantiene
estable en varias observaciones. **Observabilidad 1/3 o 2/3** indica cuántas
direcciones quedan medidas por los planos de la referencia. Al volver a un piso y una pared reconocibles, el ajuste 2/3
corrige la altura y la distancia a la pared. El desplazamiento a lo largo de
la pared conserva el valor del seguimiento. El visor indica el rango y el ID de
la última corrección aplicada. Una referencia 3/3 sigue siendo local al mapa SLAM.

El marcador muestra el origen virtual de la referencia actual. Durante su creación,
los ejes discontinuos y un doble aro **magenta** la distinguen de los demás ejes;
la tarjeta y la barra usan el mismo color. Al guardarse, el origen pasa a **verde**
con observabilidad 3/3 o **ámbar** si es parcial. Al reobservarla conserva ese color.
Los ejes continuos corresponden a una referencia guardada con observabilidad 3/3;
las parciales conservan ejes discontinuos. El marcador no altera puntos, medidas ni coordenadas y permanece visible con
el techo oculto. Los puntos de control GNSS siguen siendo una capa independiente.

Toca el botón de información de la tarjeta para recordar la guía de recorrido:
una referencia por cuarto, al cambiar de piso o cada 8–10 m. Son pautas de uso,
no un detector automático de cuartos. Para convertir un origen virtual en control
topográfico debes identificar un punto físico medible y relacionarlo con una
medición de control. Un origen dibujado no equivale a un punto GNSS.

En **Capas del mapa → Guía de referencias** puedes ocultar tarjeta y marcador.
**Ejes de cada superficie** controla por separado los ejes de los planos visibles.

## ATLAS Watch

ATLAS Watch acompaña a ATLAS Viewer en el iPhone enlazado y requiere watchOS 10
o posterior. Para probarlo desde Xcode, ejecuta `ATLASViewer` en el iPhone y
`ATLASWatch` en su reloj. Conecta el visor a la Mac como en un recorrido habitual
y abre ATLAS Watch. La pantalla muestra la instrucción de la Mac y, durante una
toma, el progreso de estabilidad.

Con la app del reloj activa, el patrón de éxito indica que la Mac acaba de guardar
la referencia. El patrón de fallo indica que el seguimiento pasó de activo a
perdido. Una reobservación o la reapertura de la app se muestran en silencio.
Si el iPhone deja de estar al alcance, el reloj muestra el aviso de conexión.
Las indicaciones caducan a los cuatro segundos de su última actualización.

## Estado y compatibilidad

La guía usa `SensorStatus` subtipo 6, versión 1: prefijo de 128 bytes, un elemento,
y mensaje UTF-8 de hasta 512 bytes. Origen y tres columnas de ejes son Float64,
en metros y coordenadas del mapa SLAM, con base ortonormal derecha. Se validan
longitudes, etapa, rango de observabilidad, valores finitos y texto antes de usar
los datos. La app conserva la precisión Float64 del protocolo y comprueba que la
conversión a Float32 sea finita antes de entregar posiciones al renderizador.

El texto de orientación llega en el subtipo 6. Cuando hay una instrucción,
el servidor puede enviar a continuación el subtipo 8 con el tipo de superficie,
el número de vistas y, cuando se conoce, el centro medido en coordenadas del mapa.
La app vincula ese paquete al ID, la secuencia y la marca temporal del estado
de referencia. La diana caduca junto con la indicación y se oculta durante
una pausa de la toma. Los visores que entienden el subtipo 6 siguen mostrando
las instrucciones de orientación por escrito.

Si se pierde el seguimiento mientras hay una toma en curso, la tarjeta puede
mostrar **Ref. 4 en pausa** con los segundos ya validados. El aro vuelve cuando
hay una pose fiable. El visor borra el estado al desconectar, recibir una nube
en coordenadas del sensor o recibir un estado de referencia inválido. Un
estado sin actualizar durante cuatro segundos deja de mostrarse como actual.
Los paquetes antiguos o duplicados no pueden restaurar esa indicación; una nueva
conexión inicia su propio ordenamiento. El backend puede ocultar la función con
etapa `Suspended` y timestamp cero.

## Verificación

`bash tests/ios/run_structural_reference_tests.sh` comprueba el contrato binario,
UTF-8, ejes, mensajes truncados, valores inválidos, referencia parcial, ordenamiento
y reinicio. Puede recibir una ruta a un paquete ATLS completo generado por C++
para comprobar compatibilidad entre implementaciones.

`bash tests/ios/run_connection_tests.sh` comprueba también el ciclo de vida por TCP
real en un puerto efímero de `127.0.0.1`, sin usar el LiDAR ni modificar las
preferencias normales de la app.
