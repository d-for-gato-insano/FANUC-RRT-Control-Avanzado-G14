# Revisión estática de la entrega

Fuente: PROYECTO FINAL.zip, recibido el 11/12/2026. No se ejecutó MATLAB, ROBOGUIDE ni el robot.

## Archivos excluidos

- Limpiar.m: contenido binario de 95 bytes, no es fuente MATLAB legible; no se encontró referencia en los demás módulos.
- Cinco mapas alternativos: su uso en la prueba final no quedó documentado; se conserva el activo y la dependencia escenario_actual (2).mat.
- Respaldos automáticos y archivos temporales de ROBOGUIDE, imágenes de firmware (fromimg.bin, cmosimg.bin), registros y CAD de terceros.
- Variante temporal de OMPLCONT.LS: difiere del archivo raíz; se eligió el original de la raíz, más reciente según fechas del ZIP.
- No se adjuntaron CONTOPT físico, CLOSEGRIPER, OPENGRIPER ni el código Python de la estadística.

## Integridad de los archivos seleccionados

| Archivo | SHA-256 |
|---|---|
| `matlab_bajo/Comunicacion.m` | `1e6303e26fae100e05507143aa2c8d3e8da50f1bfa36aeb75e5f4dba0be48223` |
| `matlab_bajo/Configuracion.m` | `543508b729c364ee0b616e03df440da04ec04ec6482fbd2fb4212db900dea3b2` |
| `matlab_bajo/GenerarEscenario.m` | `804121bdd407638c9727c71e7f10629612f838fcbdc45107f48fa147942a6c63` |
| `matlab_bajo/PublicarEscenario.m` | `659d0b37eed277612ae44e39a63e4fb07f95d630ba6262db798def51b518e14d` |
| `matlab_bajo/RRT_Reactivo.m` | `bdc3ed744d6cc1436ce36ca582ce432b4df403fde59974ae04ed074393222bf2` |
| `matlab_bajo/RRT_Simple.m` | `5815b8f29026d203ddc9e0366be53e3ee850494d20cf9104c3db607b9febd5cb` |
| `matlab_bajo/RoboGuide.m` | `a9741191ad6199a7c2aba91c47fdc083800127e0780f8d973edbde883af98014` |
| `matlab_bajo/RoboGuide_Continuo.m` | `bab9605682469487b952f6d790e1f3c49dd33553b107d5008f2301db39262dc6` |
| `matlab_bajo/entorno_realtime.mat` | `3620a8d67460842e31038f025d63ba2d1cd0c5b25e94f3d6dccb0ac16296ab24` |
| `matlab_bajo/mapas_variantes/escenario_actual (2).mat` | `50c5f890ab8a663fce8deb10f800aacac10d5a63ce4a5394b531ddf3b7edcc68` |
| `FANUC/OMPLCONT.ls` | `6a9a9f1a753190b5eefa98b52f274637379a7b6c65410e512149ff8d459e43f0` |
| `FANUC/OMPLCONT_virtual.TP` | `d5c9b46dd981d4319f9f84ee805f8cded3832d959e43a70990fb06607c0f2db7` |

- `entorno_realtime.mat`: MAT legible, matriz binaria (100, 80, 40), 9750 vóxeles ocupados.

- `escenario_actual (2).mat`: MAT legible, matriz binaria (100, 80, 40), 9750 vóxeles ocupados.

El descriptor G14.rgw es XML legible, con rutas locales CAD reemplazadas por rutas relativas; no se ha abierto en ROBOGUIDE. El TP virtual coincide con las dos copias del respaldo. La correspondencia LS/TP no fue comprobada.

Advertencia: Configuracion.m y RoboGuide.m mantienen el comportamiento histórico y la incoherencia del filtro de IP de la prueba de 140 mm; no ejecutar sobre un robot físico sin revisión.
