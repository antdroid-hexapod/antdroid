# AntDroid Hexapod — Modernized Edition (ROS 2 Jazzy + Three.js + Mega 2560)

Modernización del robot hexápodo impreso en 3D **AntDroid**, migrado desde el stack heredado ROS 1 Indigo / Raspberry Pi B a:

- **Simulador 3D en navegador** (`simulator/`): Three.js + Vite + TypeScript con las 10 mallas binarias STL reales, cinemática inversa (IK) interactiva, marchas (tripod/ripple/wave), control de pose y conexión opcional a ROS 2 vía `rosbridge_server`.
- **ROS 2 Jazzy** (`ros2_ws/`): pensado para **Raspberry Pi 4** con Ubuntu 24.04 LTS 64-bit (`antdroid_msgs`, `antdroid_description`, `antdroid_kinematics`, `antdroid_hardware_bridge`, `antdroid_teleop`, `antdroid_sensors`, `antdroid_bringup`).
- **Firmware seguro para Arduino Mega 2560** (`firmware/`): protocolo serial ASCII + CRC-8 (`115200 bps`), watchdog de `1500 ms`, E-STOP, control `SERVO_ON` (`D13`), lectura de batería (`A0`) y soporte tanto para `antdroid-board` como para `BOARD_PROTO_SHIELD`.
- **Mallas y análisis geométrico** (`hardware/`): 10 STLs convertidos de ASCII a binario compacto (`20.26 MB` → `3.77 MB`, `5.38×` más ligeros) y manifiesto con medidas CAD verificadas.
- **Docker multi-arch** (`docker/`): perfiles `sim`, `robot` y `dev` para `amd64` y `arm64`.

## Ramas del repositorio

- **`jazzy-devel` (rama activa):** arquitectura modernizada con ROS 2 Jazzy, Three.js y firmware CRC-8.
- **`indigo-devel` (preservada intacta):** código original de ROS 1 Indigo para referencia histórica.

Remoto `upstream`: `https://github.com/antdroid-hexapod/antdroid.git`.

## Inicio rápido

### 1. Simulador 3D (sin hardware ni ROS)

```bash
cd simulator
npm install
npm run dev
```

Abre `http://localhost:5173` en tu navegador.

### 2. Docker (simulación ROS 2 Jazzy + simulador Three.js)

```bash
docker compose -f docker/docker-compose.yml --profile sim up --build
```

Otros perfiles disponibles:

- **Robot físico (RPi 4):** `docker compose -f docker/docker-compose.yml --profile robot up --build`
- **Desarrollo interactivo:** `docker compose -f docker/docker-compose.yml --profile dev up -d`

### 3. ROS 2 Jazzy nativo

```bash
cd ros2_ws
colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
ros2 launch antdroid_bringup sim_ros2.launch.py
```

### 4. Firmware Arduino Mega 2560

Consulta las instrucciones completas de compilación y flasheo con `arduino-cli` o PlatformIO en [`docs/rpi4_setup.md`](docs/rpi4_setup.md) y la especificación del enlace en [`docs/protocol_serial.md`](docs/protocol_serial.md).

## Regenerar mallas STL y manifiesto geométrico

El script `hardware/scripts/convert_stl.py` (Python 3 puro, sin dependencias externas) lee los STLs originales de `../antdroid-hardware-master/stl/`, los convierte a binario y actualiza las tres carpetas de destino y `hardware/meshes/mesh_manifest.json`:

```bash
python3 hardware/scripts/convert_stl.py
```

## Documentación técnica (ES)

- [`docs/architecture.md`](docs/architecture.md) — Arquitectura general y geometría STL verificada.
- [`docs/hardware_antdroid_board.md`](docs/hardware_antdroid_board.md) — Pinout verificado de `antdroid-board`, `BOARD_PROTO_SHIELD` y advertencia crítica sobre `JP19`.
- [`docs/protocol_serial.md`](docs/protocol_serial.md) — Protocolo serial ASCII + CRC-8, watchdog y comandos.
- [`docs/rpi4_setup.md`](docs/rpi4_setup.md) — Instalación de Ubuntu 24.04 + ROS 2 Jazzy, udev, systemd y `arduino-cli`.
- [Wiki del proyecto (GitHub)](https://github.com/miguelangelcasanova/antdroid/wiki) — Guías paso a paso de montaje, calibración, simulador 3D y checklist final.

## Licencia

Distribuido bajo la misma licencia que el proyecto original. Consulta [`LICENSE.md`](LICENSE.md).
