# FANUC RRT | Control Avanzado – Grupo 14

Universidad Nacional de San Agustín de Arequipa · Ingeniería Electrónica · Sistemas de Control Avanzado · Diciembre de 2026.

## Proyecto

Planificación cartesiana del TCP del FANUC CRX-5iA con un algoritmo RRT propio del proyecto, implementado en MATLAB. Se comprueban segmentos contra un mapa de obstáculos y se transmiten las consignas mediante SNPX a un programa TP. La ejecución se ensayó en ROBOGUIDE y en el robot físico. El controlador interno FANUC realiza el servocontrol; no se implementó un lazo externo de torque.

```mermaid
flowchart TD
    A[MATLAB: mapa e inicio/meta] --> B[RRT: ruta XYZ y comprobación geométrica]
    B --> C[SNPX: registros y confirmaciones]
    C --> D[OMPLCONT / CONTOPT: receptor TP]
    D --> E[ROBOGUIDE: controlador virtual]
    D --> F[FANUC CRX-5iA: controlador físico]
    E -. estados .-> C
    F -. estados .-> C
```

## Estructura

| Carpeta | Contenido |
|---|---|
| `matlab_bajo/` | Ocho módulos MATLAB, mapa activo y mapa base requerido por el generador. |
| `FANUC/` | Fuente OMPLCONT y binario del respaldo virtual (no es CONTOPT físico). |
| `RoboGuide/` | Descriptor de la celda, no autónomo; ver dependencias. |
| `Anexos/` | Figuras experimentales y enlace a los videos en Google Drive; material teórico identificado. |
| `Documentacion/` | Informe final y trazabilidad de los archivos. |

## Módulos MATLAB

| Archivo | Función |
|---|---|
| `Comunicacion.m` | Entrada principal; planificación, diagnóstico y modos de ejecución. |
| `Configuracion.m` | Parámetros RRT y configuración de red histórica. |
| `RRT_Simple.m` | Muestreo, extensión del árbol, búsqueda de ruta. |
| `RRT_Reactivo.m` | Carga del mapa, validación geométrica, dibujo y funciones auxiliares. |
| `RoboGuide.m` | Cliente TCP/SNPX, lectura de pose y registros; modo legado incluido en el archivo original. |
| `RoboGuide_Continuo.m` | Protocolo 21, supervisión del ciclo, actualización y cancelación. |
| `GenerarEscenario.m` | Generación de escenarios de cajas. |
| `PublicarEscenario.m` | Actualización del mapa activo. |

## Reproducción sin movimiento

MATLAB R2026a fue la versión documentada. Abrir `matlab_bajo` como carpeta actual y usar exclusivamente la planificación desconectada para revisar el algoritmo:

```matlab
Comunicacion('planificar')
```

El modo de planificación retorna antes de abrir la conexión TCP. El mapa activo es de 500 × 400 × 200 mm, resolución de 5 mm, con coordenadas relativas a UFRAME 3. El RRT tiene paso nominal de 30 mm, 12000 iteraciones máximas, sesgo a meta 0.15 y semilla base 19. Los archivos históricos se conservaron tal como fueron entregados; la ejecución en MATLAB no fue repetida en esta revisión.

> **Advertencia: no ejecutar esta copia directamente en el robot físico.** La configuración original mantiene activa la prueba de bajar la ruta 140 mm y la IP física. El filtro de IP de RoboGuide.m contradice su comentario de uso exclusivo en simulación. Requiere revisión y validación local por personal autorizado antes de cualquier movimiento. La cancelación SNPX no es una parada de emergencia.

## Configuraciones documentadas

| Parámetro | Virtual histórico | Físico documentado |
|---|---|---|
| IP | 127.0.0.1 | 192.168.1.100 |
| Puerto TCP | 18245 | 18245 |
| Base SNPX | 1 | 200 |
| Protocolo propio | 21 | 21 |
| Marcos | UF3 / UT1 | UF3 / UT1 |

Son datos de los ensayos, no instrucciones de puesta en marcha universal. La fuente TP llama a rutinas de garra ausentes y necesita PR[1] y las asignaciones correctas. Consultar `FANUC/LEEME.md` y `RoboGuide/LEEME.md`.

## Resultados y límites

Los videos y capturas documentan el recorrido alrededor de un bloque conocido y el recorrido cuando se retiró el bloque sin cambiar el mapa virtual. Se observaron rutas de 14 puntos y las cifras de iteraciones descritas en el informe. El análisis de Lyapunov se refiere a un modelo nominal. No se comprobó el error de seguimiento, la ausencia de colisiones de todos los eslabones ni la detección por cámara. La visión y los obstáculos móviles son extensiones investigadas, no resultados experimentales. La estadística Python del informe no puede reproducirse con los archivos entregados.

## Evidencias audiovisuales

[Ver los dos videos de las pruebas físicas en Google Drive](https://drive.google.com/drive/folders/12sIDPvWOJ4Pvc_ImKVRyN_a57jrM0mCm?usp=sharing). Los archivos de video se alojan externamente; las capturas seleccionadas están en `Anexos/figuras/`. El informe contiene el enlace y un código QR en el Anexo B.

## Autoría y publicación

Trabajo académico del Grupo 14. Antes de publicar, los integrantes deben comprobar los derechos de uso y divulgación de los programas, los recursos y los videos, así como declarar la asistencia de IA conforme a las reglas del curso. No se incluyen firmware FANUC, instaladores, respaldos automáticos, archivos de sistema ni código añadido para aparentar funcionalidades.
