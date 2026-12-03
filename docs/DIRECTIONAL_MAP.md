# Seguimiento y cobertura direccional del mapa

`VoxelSlamConfig.output_view_mask` limita el mapa entregado al visor y a los
archivos, sin quitar observaciones al seguimiento. `view_mask` sigue siendo el
recorte estricto de entrada; activarlo sí reduce el soporte de registro.
Ambos están desactivados por defecto en la biblioteca. El programa de captura
selecciona la política de uso.

La orientación se evalúa en las coordenadas nativas de cada retorno, antes de
compensar el movimiento. En el MID-360, el conector apunta a −X. La máscara de
salida conserva un indicador paralelo a los puntos reducidos del barrido y lo
remapea mediante los índices del filtro de cambios geométricos. Nunca se
deduce el frente a partir de X/Y del mapa mundial.

Una celda estable observada desde el sector elegido queda incluida en la
cobertura de salida. Sólo se añade con una pose fiable; los candidatos todavía
no confirmados no aparecen. Las observaciones previas a la confirmación no se
guardan como permisos pendientes. Después de incluirse, la celda mantiene su
representante medido actual, aunque otras vistas contribuyan a su fusión. Es un
recorte de **cobertura**, no una garantía de que cada muestra retenida o cada
color proceda del frente. Al borrarse la celda pierde esa cobertura; una visita
posterior por detrás no la recupera por sí sola.

El conjunto auxiliar tiene como máximo una entrada por celda ocupada y se poda
con los bloques cambiados de `MapChanges`. No recorre todo el mapa para podar
cada barrido. Con el recorte desactivado no se crean indicadores por retorno ni
entradas de cobertura.

`map_points`, `preview_map_points`, el archivo de mapa y las tres variantes de
PLY usan la misma cobertura. Los archivos filtrados contienen un representante
real por celda, conservando XYZ, reflectividad y RGB; no son centros de vóxel.
Las exportaciones RGB consultan el archivo de colores contra esa copia sin
eliminar los colores internos ajenos al sector. El borrado normal del archivo
RGB siempre se contrasta con el mapa interno completo.

`stats.map_voxels` y `map_blocks` describen el mapa interno de seguimiento.
`slam_session.txt` distingue `internal_map_voxels` y `output_map_voxels`, y guarda
ambas configuraciones de máscara. Las referencias estructurales reciben los
puntos del frente cuando esta política está activa. Si no hay suficiente suelo,
pared u observabilidad en ese sector, el servicio debe abstenerse de confirmar
una referencia aunque el seguimiento con 360° siga funcionando.

En el RAW del recorrido `20261101-212056-3351twxh`, el recorte estricto frontal
falló antes de consolidar el mapa: redujo los retornos iniciales válidos al 7,4%,
produjo pocos emparejamientos y geometría débil, y una corrección posterior fue
rechazada por superar 3 m/s. Desactivar la compensación de aceleración reprodujo
el mismo fallo. No se relajaron las condiciones de aceptación para ocultarlo.
Los detalles están en `output/diagnostics/20261101-motion-compensation/`.
