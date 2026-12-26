# Guía de Configuración: Raspberry Pi 4 + Ubuntu 24.04 + ROS 2 Jazzy

Esta guía cubre la puesta en marcha de **AntDroid** en una **Raspberry Pi 4 (4 GB / 8 GB recomendada)** con **Ubuntu Server 24.04 LTS (64-bit)** y **ROS 2 Jazzy Jalisco**.

## 1. Sistema operativo y paquetes base

Instala **Ubuntu Server 24.04 LTS (64-bit)** con Raspberry Pi Imager (configurando usuario, SSH y Wi-Fi), arranca la RPi 4 y actualiza el sistema:

```bash
sudo apt update && sudo apt upgrade -y
sudo apt install -y curl gnupg lsb-release git python3-pip python3-serial udev usbutils
```

Permite el acceso al puerto serie, cámara y gamepad para tu usuario:

```bash
sudo usermod -aG dialout,video,input $USER
```

*(Cierra sesión y vuelve a entrar para aplicar los grupos.)*

## 2. Instalación de ROS 2 Jazzy

```bash
sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
  -o /usr/share/keyrings/ros-archive-keyring.gpg

echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] \
  http://packages.ros.org/ros2/ubuntu $(. /etc/os-release && echo $UBUNTU_CODENAME) main" \
  | sudo tee /etc/apt/sources.list.d/ros2.list > /dev/null

sudo apt update
sudo apt install -y \
  ros-jazzy-ros-base \
  ros-jazzy-rosbridge-server \
  ros-jazzy-robot-state-publisher \
  ros-jazzy-joint-state-publisher \
  ros-jazzy-xacro \
  ros-jazzy-joy \
  ros-jazzy-v4l2-camera \
  ros-jazzy-web-video-server \
  python3-colcon-common-extensions \
  python3-rosdep

echo "source /opt/ros/jazzy/setup.bash" >> ~/.bashrc
source ~/.bashrc
```

## 3. Regla udev para `/dev/antdroid_mega`

Conecta el Arduino Mega 2560 por USB y verifica su `idVendor` y `idProduct`:

```bash
lsusb | grep -i -E "arduino|2341|1a86|ch340"
```

Crea `/etc/udev/rules.d/99-antdroid-mega.rules`:

```udev
# Arduino Mega 2560 R3 original (VID:2341 PID:0042 o 0010)
SUBSYSTEM=="tty", ATTRS{idVendor}=="2341", ATTRS{idProduct}=="0042", MODE="0660", GROUP="dialout", SYMLINK+="antdroid_mega"
SUBSYSTEM=="tty", ATTRS{idVendor}=="2341", ATTRS{idProduct}=="0010", MODE="0660", GROUP="dialout", SYMLINK+="antdroid_mega"
# Clones CH340 (VID:1a86 PID:7523)
SUBSYSTEM=="tty", ATTRS{idVendor}=="1a86", ATTRS{idProduct}=="7523", MODE="0660", GROUP="dialout", SYMLINK+="antdroid_mega"
```

Recarga las reglas y comprueba el enlace simbólico:

```bash
sudo udevadm control --reload-rules
sudo udevadm trigger
ls -l /dev/antdroid_mega
```

## 4. Compilar el workspace ROS 2

```bash
git clone -b jazzy-devel https://github.com/miguelangelcasanova/antdroid.git ~/antdroid
cd ~/antdroid/ros2_ws
colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release
echo "source ~/antdroid/ros2_ws/install/setup.bash" >> ~/.bashrc
source ~/.bashrc
```

## 5. Flashear el Arduino Mega 2560 desde la RPi 4 con `arduino-cli`

Instala `arduino-cli` y el core `arduino:avr`:

```bash
curl -fsSL https://raw.githubusercontent.com/arduino/arduino-cli/master/install.sh | sh
sudo mv bin/arduino-cli /usr/local/bin/
arduino-cli core update-index
arduino-cli core install arduino:avr
```

Detén el servicio del robot antes de flashear (si está activo), compila y sube el firmware:

```bash
sudo systemctl stop antdroid.service 2>/dev/null || true

cd ~/antdroid/firmware/antdroid_mega_driver
arduino-cli compile --fqbn arduino:avr:mega --libraries lib .
arduino-cli upload -p /dev/antdroid_mega --fqbn arduino:avr:mega .
```

*(Si compilas para el shield artesanal heredado, añade `--build-property build.extra_flags=-DBOARD_PROTO_SHIELD`.)*

## 6. Servicio `systemd` para arranque automático

Crea `/etc/systemd/system/antdroid.service` (sustituye `ubuntu` por tu usuario si es distinto):

```ini
[Unit]
Description=AntDroid Hexapod ROS 2 Jazzy Robot Bringup
After=network-online.target dev-antdroid_mega.device
Wants=network-online.target

[Service]
Type=simple
User=ubuntu
Group=dialout
Environment="ROS_DOMAIN_ID=0"
Environment="RMW_IMPLEMENTATION=rmw_fastrtps_cpp"
ExecStart=/bin/bash -lc 'source /opt/ros/jazzy/setup.bash && source /home/ubuntu/antdroid/ros2_ws/install/setup.bash && exec ros2 launch antdroid_bringup robot.launch.py'
Restart=on-failure
RestartSec=3
KillSignal=SIGINT
TimeoutStopSec=10

[Install]
WantedBy=multi-user.target
```

Habilita e inicia el servicio:

```bash
sudo systemctl daemon-reload
sudo systemctl enable antdroid.service
sudo systemctl start antdroid.service
sudo journalctl -u antdroid.service -f
```

## 7. Recordatorio de alimentación

> [!WARNING]
> Alimenta la Raspberry Pi 4 con un **convertidor DC-DC dedicado de 5 V / 3 A** (no desde `JP19` de `antdroid-board`). Verifica que **no** aparezcan avisos de *undervoltage*:
>
> ```bash
> vcgencmd get_throttled
> ```
>
> El resultado esperado es `throttled=0x0`.
