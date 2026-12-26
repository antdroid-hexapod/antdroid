# Hardware: `antdroid-board` y Legacy Proto Shield

Esta guía documenta el pinout exacto verificado del escudo **`antdroid-board`** para Arduino Mega 2560 R3, así como la asignación heredada **`BOARD_PROTO_SHIELD`** del firmware original de ROS 1 (`Configuration.h`).

> [!CAUTION]
> **ADVERTENCIA CRÍTICA DE ALIMENTACIÓN (Raspberry Pi 4)**
>
> **NO alimentes la Raspberry Pi 4 desde el conector `JP19` de `antdroid-board`.**
> El regulador integrado **`U3` (LM2675M-5)** solo suministra **1–2 A** continuos, lo cual es insuficiente para una Raspberry Pi 4 (especialmente con cámara USB, Wi-Fi y picos de CPU), provocando caídas de tensión (*undervoltage*), corrupción de tarjeta SD o reinicios inesperados.
>
> **Solución recomendada:**
> 1. Alimenta la Raspberry Pi 4 mediante un **convertidor DC-DC step-down dedicado de 5 V / 3 A (o superior)** conectado a la batería LiPo.
> 2. **Comparte GND** entre la salida del convertidor de la RPi 4, `antdroid-board` y el Arduino Mega 2560.
> 3. Conecta la Raspberry Pi 4 al Arduino Mega 2560 por **USB (`/dev/ttyACM0` / `/dev/antdroid_mega`)**.

## Pinout verificado de `antdroid-board` (por defecto)

### Servos MG996R (18 canales)

| Pata | Índice | Coxa (pin) | Fémur (pin) | Tibia (pin) |
|---|---:|---:|---:|---:|
| Left Front (`LF`) | 0 | **D22** | **D23** | **D24** |
| Left Middle (`LM`) | 2 | **D25** | **D26** | **D27** |
| Left Rear (`LR`) | 4 | **D28** | **D29** | **D30** |
| Right Front (`RF`) | 1 | **D53** | **D52** | **D51** |
| Right Middle (`RM`) | 3 | **D50** | **D49** | **D48** |
| Right Rear (`RR`) | 5 | **D47** | **D46** | **D45** |

*Canal auxiliar:* **`AUX` = D34** (disponible para servo de cámara, pinza u accesorio).

### Control, sensores, conectores e indicadores

| Señal / Conector | Pin Arduino Mega | Detalles técnicos |
|---|---|---|
| `SERVO_ON` | **D13** | Activa/corta el rail de alimentación de potencia de los 18 servos (MOSFET / relé de placa). |
| Sensor de batería | **A0** | Divisor resistivo **`R1 = 33 kΩ` / `R2 = 10 kΩ`** (relación `Vbat / Vadc = (33 + 10) / 10 = 4.30`). Rango seguro típico hasta ~21.5 V (5S); para LiPo 2S (8.4 V) → `Vadc ≈ 1.95 V`, 3S (12.6 V) → `Vadc ≈ 2.93 V`. |
| `JP19` | Salida 5 V (LM2675M-5) | Regulador `U3` de solo **1–2 A**. **NO usar para alimentar RPi 4.** Solo apto para lógica ligera / Arduino. |
| `JP20` (I2C) | **D20 (SDA) / D21 (SCL)** | Bus I2C para IMU opcional (MPU6050/BNO055) o sensores externos. |
| LEDs de estado | **D4 / D5** | Indicadores visuales de estado/batería/heartbeat gestionados por el firmware. |

### Fórmula de cálculo de batería en firmware

Con referencia ADC de `5000 mV` y resolución de 10 bits (`0..1023`):

```text
V_bat_mV = raw_adc * 5000 * (33 + 10) / (10 * 1023)
         = raw_adc * 215000 / 10230
         ≈ raw_adc * 21.0166 mV
```

*(Ajustar `VREF_MV` tras medir el rail real de 5 V de tu Arduino Mega con multímetro para mayor precisión.)*

## Pinout heredado: `BOARD_PROTO_SHIELD` (pines 35–53)

Para quienes todavía utilizan el shield prototipo artesanal original definido en `antdroid-indigo-devel/antdroid_antfirm/firmware/Configuration.h`, el firmware mantiene compatibilidad mediante la bandera de compilación `BOARD_PROTO_SHIELD`:

| Pata | Índice | Coxa (pin) | Fémur (pin) | Tibia (pin) |
|---|---:|---:|---:|---:|
| Left Front (`LF`) | 0 | **D52** | **D53** | **D51** |
| Right Front (`RF`) | 1 | **D49** | **D48** | **D47** |
| Left Middle (`LM`) | 2 | **D46** | **D45** | **D44** |
| Right Middle (`RM`) | 3 | **D43** | **D42** | **D41** |
| Left Rear (`LR`) | 4 | **D40** | **D39** | **D38** |
| Right Rear (`RR`) | 5 | **D37** | **D36** | **D35** |

## Notas de montaje mecánico (RPi 4)

- La placa superior `base_superior_rpi2.stl` dispone de 4 perforaciones a **`58.0 × 49.0 mm`**, idénticas al estándar de **Raspberry Pi 2, 3 y 4**, por lo que la **RPi 4 se atornilla directamente** sin necesidad de adaptadores mecánicos.
- Para evitar interferencias con conectores y disipadores, se recomienda usar separadores M2.5 de latón o nailon.
- Utilizar siempre una fuente SBEC de alta corriente (p. ej. 20 A @ 5–6 V) dedicada exclusivamente a los 18 servos MG996R, y un convertidor DC-DC independiente (5 V / 3 A) para la Raspberry Pi 4.
