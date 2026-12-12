# FANUC RRT | Control Avanzado – Grupo 14

Universidad Nacional de San Agustín de Arequipa · Ingeniería Electrónica · Sistemas de Control Avanzado · Diciembre de 2026.

Integrantes: Colque Lopez Erik Axel, Davalos Mori Daniela Alejandra, Quispe Hancco Gonzalo Alberto.
Docente: Juan Carlos Cutipa Luque.

## Proyecto

Planificación de trayectorias con RRT para el FANUC CRX-5iA. MATLAB calcula una ruta cartesiana del TCP que no intersecta las cajas del mapa de vóxeles expandidas según el modelo lateral de la herramienta y la envía por SNPX al receptor TP (programa `CONTOPT` observado en el laboratorio), que la ejecuta con movimientos lineales `FINE`. Se probó en el robot físico con un bloque real y con el bloque retirado (el robot siguió evitando el obstáculo del mapa). El reconocimiento de obstáculos por cámara no se implementó.

```mermaid
flowchart LR
    M[Mapa .mat] --> S[MATLAB: RRT + supervisor]
    S -- SNPX: R1..150 y registros de control --> T[TP CONTOPT]
    T -- PR k, L FINE --> F[Servo FANUC]
    F --> R[CRX-5iA + garra]
    T -.->|R165, R167, R181| S
    R -.->|POS 3| S
```

## Estructura

| Carpeta | Contenido |
|---|---|
| `matlab_bajo/` | Ocho módulos MATLAB, el mapa de las pruebas y el mapa base del generador. |
| `FANUC/` | `OMPLCONT.ls`, fuente disponible del receptor de protocolo 21. No se verificó identidad con el `CONTOPT` físico. |
| `RoboGuide/` | `G14.rgw`, descriptor de la celda (requiere ROBOGUIDE licenciado y los modelos de la celda original). |
| `Anexos/` | Fotografías de las pruebas y capturas de ROBOGUIDE. |
| `Documentacion/` | Informe final en PDF. |

## Módulos MATLAB

| Archivo | Función |
|---|---|
| `Comunicacion.m` | Punto de entrada: modos `planificar`, `diagnostico`, `probar` y continuo. |
| `Configuracion.m` | Parámetros del RRT, red y prueba de descenso de 140 mm. |
| `RRT_Simple.m` | Algoritmo RRT (paso 30 mm, sesgo 0.15, semilla 19 + id + fase, 12 000 iteraciones). |
| `RRT_Reactivo.m` | Carga del mapa, detección de colisiones segmento–caja, modelo de la garra y gráficas. |
| `RoboGuide.m` | Cliente SNPX: tramas, lectura/escritura de registros y lectura de `POS[3]`. |
| `RoboGuide_Continuo.m` | Ciclo de ida y vuelta con el protocolo 21, garra y cancelación. |
| `GenerarEscenario.m` | Crea mapas con cajas en una cuadrícula 3×3. |
| `PublicarEscenario.m` | Reemplaza el mapa activo de forma atómica. |

## Uso

Sin robot (solo calcula y dibuja la ruta):

```matlab
cd matlab_bajo
Comunicacion('planificar')
```

Las pruebas físicas se documentaron con `UFRAME 3`, `UTOOL 1`, SNPX (R553), puerto 18245, base de mapeo 200 y override del 20 %. El modo `diagnostico` comprueba la conexión y los registros; el protocolo de aplicación utiliza `R[165] = 21`.

**Configuración histórica: no ejecutar directamente en el robot físico.** `Configuracion.m` conserva la IP física y el descenso de 140 mm, aunque sus comentarios originales reservan esa prueba a simulación. Antes de cualquier nueva prueba, el personal autorizado debe validar el mapa, la calibración, los límites, la zona de trabajo, el TP y los mecanismos de seguridad. El override reducido no sustituye una validación de seguridad. El archivo `OMPLCONT.ls` depende de `PR[1]`, las asignaciones de registros y las rutinas `OPENGRIPER` y `CLOSEGRIPER`, no incluidas en esta entrega. No se dispone de una exportación del `CONTOPT` físico para comprobar su equivalencia exacta.

## Resultados

| Ruta | Iteraciones | Nodos | Puntos |
|---|---|---|---|
| Ida | 54 | 40 | 14 |
| Regreso | 120 | 93 | 14 |

Tiempo de planificación mostrado: 1 a 31.5 ms.

Videos de las pruebas: [Google Drive](https://drive.google.com/drive/folders/12sIDPvWOJ4Pvc_ImKVRyN_a57jrM0mCm?usp=sharing).

Requisitos: MATLAB (R2026a reportada durante el desarrollo; versión exacta del equipo de ensayo no registrada), sin toolboxes adicionales para la planificación; `tcpclient` para la conexión.

## Alcance y reproducibilidad

Los valores de la tabla proceden de las capturas y registros de las pruebas documentadas; no son resultados estadísticos de una campaña de ensayos. No se midieron errores de seguimiento ni tiempos de ciclo sincronizados. El mapa representa un obstáculo de 130 × 75 × 125 mm; no son dimensiones físicas verificadas. La actualización del mapa y la cancelación están previstas en el código, pero no se validaron ante obstáculos móviles. El descriptor G14 requiere los recursos originales de la celda y no es una simulación autónoma. El análisis de Lyapunov del informe es nominal. No se implementó percepción por cámara.

- [Informe final](Documentacion/Informe_Final.pdf)
- [Evidencias fotográficas](Anexos/figuras/)
- [Videos experimentales](https://drive.google.com/drive/folders/12sIDPvWOJ4Pvc_ImKVRyN_a57jrM0mCm?usp=sharing)

Se utilizó asistencia de IA para la documentación y su revisión. Los integrantes deben revisar el material publicado y declarar la asistencia según las reglas del curso.
