# Arquitectura del Sistema AntDroid (ROS 2 Jazzy)

Esta documentación describe la arquitectura modernizada del hexápodo **AntDroid**, pasando de ROS 1 Indigo / Raspberry Pi B a **ROS 2 Jazzy / Raspberry Pi 4** con simulador 3D en navegador y firmware seguro en **Arduino Mega 2560 + `antdroid-board`**.

## Vista general

```text
+-----------------------------------------------------------------------+
|  Navegador Web (PC / Tablet / Móvil)                                  |
|  - Simulador 3D Three.js (STLs binarios reales de AntDroid)           |
|  - Panel de control, teleoperación, marcha, pose e IK en tiempo real  |
|  - Monitor de batería, estado de servos y E-STOP                      |
+-----------------------------^-----------------------------------------+
                              | WebSocket (rosbridge_server :9090)
                              | HTTP MJPEG (web_video_server :8080)
+-----------------------------v-----------------------------------------+
|  Raspberry Pi 4 (Ubuntu 24.04 LTS 64-bit + ROS 2 Jazzy)               |
|  - antdroid_description : URDF/Xacro + mallas binarias STL            |
|  - antdroid_kinematics  : IK/FK analítica + generadores de marcha     |
|  - antdroid_hardware_bridge : Driver serial ASCII+CRC-8 hacia Mega     |
|  - antdroid_teleop      : Teleoperación gamepad / teclado / web       |
|  - antdroid_bringup     : Launch files (sim, robot, web)              |
|  - v4l2_camera + web_video_server (opcional en modo robot)            |
+-----------------------------^-----------------------------------------+
                              | USB Serial 115200 bps (/dev/antdroid_mega)
                              | Protocolo ASCII + CRC-8 (<PAYLOAD>*<HH>\n)
+-----------------------------v-----------------------------------------+
|  Arduino Mega 2560 R3 + shield antdroid-board                         |
|  - Control determinista de 18 servos MG996R (interpolación suave)     |
|  - Limitación angular segura [10°, 170°] y calibración en EEPROM      |
|  - Control de potencia de servos en D13 (SERVO_ON)                    |
|  - Watchdog de comunicación (1500 ms) y parada de emergencia (E-STOP) |
|  - Lectura de voltaje de batería LiPo en A0 (divisor 33kΩ / 10kΩ)     |
+-----------------------------------------------------------------------+
```

## Separación de responsabilidades

1. **Capa de planificación y cinemática (ROS 2 Jazzy en RPi 4 o simulador Three.js):**
   - La cinemática inversa (IK), las trayectorias de paso (tripod, ripple, wave), la estabilización de pose (roll/pitch/yaw/altura) y la teleoperación viven en Python/TypeScript.
   - Publica estados articulares estándar (`sensor_msgs/JointState`) a 20–50 Hz tanto para el simulador 3D como para `robot_state_publisher` y el puente serial.
   - Incluye la corrección geométrica verificada en las mallas STL: el desplazamiento lateral de las patas centrales es **`MiddleCoxaOffsetY = 78.0 mm`** (y no `55 mm` como figuraba por error en `hexapod.cpp` de ROS 1).

2. **Capa de tiempo real y seguridad (Arduino Mega 2560):**
   - Elimina la dependencia obsoleta de `rosserial` y descarga la IK trigonométrica fuera del microcontrolador de 8 bits.
   - Recibe únicamente ángulos objetivo en décimas de grado relativos al neutro junto con la duración del movimiento (`T,<dur_ms>,<a0>,...,<a17>`).
   - Aplica calibración guardada en EEPROM, recorte seguro `[10, 170]°`, interpolación temporal, watchdog de 1500 ms y corte físico de alimentación en `D13`.

3. **Capa de visualización e interacción (Three.js):**
   - Funciona de forma autónoma (modo local con IK en TypeScript) o conectada a ROS 2 Jazzy mediante `rosbridge_server`.
   - Carga los mismos 10 STLs binarios compactos (`3.77 MB` en total frente a `20.26 MB` ASCII originales) extraídos directamente de `antdroid-hardware-master/stl/`.

## Geometría verificada en mallas STL

Los valores fueron medidos directamente desde los archivos CAD exportados (`hardware/meshes/mesh_manifest.json`):

| Parámetro | Valor CAD verificado | `Configuration.h` (ROS 1) | Nota |
|---|---:|---:|---|
| Posición coxa LF / RF / LR / RR | `(±77.82, ±54.49)` mm | `(±78, ±55)` mm | Coincide dentro de 0.5 mm |
| Posición coxa LM / RM | `(0.0, ±78.0)` mm | `MiddleCoxaOffsetY = 78` mm | `hexapod.cpp` usaba `55` por error |
| Longitud de Coxa | `54.0` mm (altura `54.5` mm) | `54` mm | Eje fémur en `x = -43.74` mm |
| Longitud de Fémur | `70.00` mm exactos | `70` mm | Agujeros en `(+35, 0)` y `(-35, 0)` |
| Longitud de Tibia | `156.06` mm (punta) / `151.47` (centro) | `155` mm | Origen de servo centrado en `(0, 0)` |
| Patrón montaje RPi en placa superior | `58.0 × 49.0` mm | RPi 2 | Compatible con RPi 2, 3 y **RPi 4** |

## Flujo de datos y tópicos principales

- `/cmd_vel` (`geometry_msgs/Twist`): velocidad lineal y angular de marcha.
- `/antdroid/gait` (`antdroid_msgs/Gait`): selección de marcha, secuencia y parámetros de paso.
- `/antdroid/balance` (`antdroid_msgs/Balance`): orientación (`pitch`, `roll`, `yaw`) y traslación del cuerpo.
- `/antdroid/pose_cmd` (`antdroid_msgs/PoseCommand`): posturas predefinidas (`STAND`, `LOW`, `MID`, `HIGH`, `ATTACK`, `SAY_HELLO`, `CALIBRATION_ZERO`).
- `/antdroid/servo_targets` (`antdroid_msgs/ServoTargets`): 18 ángulos en décimas de grado enviados al puente serie.
- `/joint_states` (`sensor_msgs/JointState`): los 18 ángulos articulares (50 Hz).
- `/antdroid/battery` (`sensor_msgs/BatteryState`): telemetría de batería publicada a 2 Hz desde el Mega.
- `/antdroid/status` (`antdroid_msgs/HexapodStatus`): estado de potencia, calibración y watchdog.
- `/antdroid/set_servo_power` (`antdroid_msgs/srv/SetServoPower`): habilitación/corte de energía de servos (`D13`).
- `/antdroid/calibration_control` (`antdroid_msgs/srv/CalibrationControl`): consulta, ajuste y validación de calibración EEPROM.

## Estructura del repositorio

```text
antdroid/
├── hardware/
│   ├── meshes/          # 10 STLs binarios compactos + mesh_manifest.json
│   └── scripts/         # convert_stl.py (conversión y análisis geométrico)
├── firmware/            # Firmware Arduino Mega 2560 (PlatformIO / arduino-cli)
├── ros2_ws/src/         # Paquetes ROS 2 Jazzy (description, kinematics, bridge, teleop, bringup, msgs)
├── simulator/           # Simulador 3D Three.js + Vite + TypeScript
├── docker/              # Dockerfile multi-arch y docker-compose.yml (sim, robot, dev)
└── docs/                # Documentación técnica en español
```
