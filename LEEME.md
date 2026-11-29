# AeroTray - CAD v2 (2026-11-28)

Exportado desde Fusion 360 (proyecto DSM, `DSM_Ensamble_Completo` v8 con `M1_Ensamble_TETRIX` v29).

## Contenido
| Carpeta | Archivo | Qué es |
|---|---|---|
| `step_completo/` | `AeroTray_ensamble_completo_STEP.zip` | STEP del robot completo (~1500 piezas: base TETRIX M1, slider/rótula M2, octocóptero M3, ball and plate M4 y toda la electrónica con sus cases). Descomprimido pesa 317 MB; se subió en ZIP porque GitHub no acepta archivos de más de 100 MB. |
| `vistas_explosionadas/` | `Explosionada_M1a.png` … `M4.png` | Vistas explosionadas por módulo con globos numerados y tabla de componentes (las mismas del paper, Figs. de Build instructions). |
| `videos/` | `Video_Explosion_*.mp4` | Animaciones de explosión 1080p: robot completo, M1, M2, M3, M4 y `Video_Explosion_TODO.mp4` con todo seguido. |

## Módulos
- **M1** Base móvil TETRIX + electrónica (myRIO, puente H, relés, Raspberry Pi 3B+, hub USB, power bank, cases AirTray en PLA).
- **M2** Slider vertical con rodamientos LMK16UU y rótula QZSD-02.
- **M3** Octocóptero F450 x2 (8 motores DJI 2212 920KV, 8 ESC 30 A, ESP32).
- **M4** Ball and plate (2 servos S3003, cámara PS3 Eye, aro LED).

## Cómo abrir
Descomprime el ZIP y abre el `.step` en Fusion 360, SolidWorks, FreeCAD u Onshape (tarda por el tamaño).
