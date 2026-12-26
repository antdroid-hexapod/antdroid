# Protocolo Serial ASCII + CRC-8 (RPi 4 ↔ Arduino Mega 2560)

La comunicación entre la Raspberry Pi 4 (`antdroid_hardware_bridge`) y el Arduino Mega 2560 utiliza tramas de texto ASCII delimitadas por salto de línea y protegidas con **CRC-8**.

## Parámetros de enlace

| Parámetro | Valor |
|---|---|
| Velocidad (baud rate) | **115200 bps** |
| Formato de trama | `8N1`, sin control de flujo |
| Dispositivo recomendado | `/dev/antdroid_mega` (symlink udev hacia `/dev/ttyACM*`) |
| Watchdog en Mega | **1500 ms** sin trama válida ni heartbeat (`H`) |
| Recorte seguro de servos | **`[10, 170]` grados** absolutos por servo |
| Frecuencia de telemetría | **2 Hz** (`B,...`) |

## Formato de trama y CRC-8

```text
<PAYLOAD>*<HH>\n
```

- `<PAYLOAD>`: cadena ASCII separada por comas (sin caracteres `*`, `\r` ni `\n`).
- `*`: separador obligatorio entre payload y checksum.
- `<HH>`: exactamente 2 dígitos hexadecimales en mayúsculas con el valor CRC-8 calculado sobre los bytes de `<PAYLOAD>`.
- `\n`: terminador de trama (`0x0A`). Se acepta e ignora `\r` opcional antes de `\n`.

### Algoritmo CRC-8

- **Polinomio:** `0x07` (`x^8 + x^2 + x + 1`)
- **Valor inicial:** `0x00`
- **Reflexión entrada/salida:** no
- **XOR final:** `0x00`

```python
def crc8(data: bytes) -> int:
    crc = 0x00
    for byte in data:
        crc ^= byte
        for _ in range(8):
            if crc & 0x80:
                crc = ((crc << 1) ^ 0x07) & 0xFF
            else:
                crc = (crc << 1) & 0xFF
    return crc
```

Ejemplos verificados:

- `H` → CRC-8 = `0xFF` → `H*FF\n`
- `S` → CRC-8 = `0xBE` → `S*BE\n`
- `P,1` → CRC-8 = `0xE1` → `P,1*E1\n`
- `P,0` → CRC-8 = `0xE6` → `P,0*E6\n`

## Comandos: Raspberry Pi 4 → Arduino Mega 2560

| Comando | Formato de `<PAYLOAD>` | Descripción |
|---|---|---|
| **Trajectory** (`T`) | `T,<dur_ms>,<a0>,<a1>,...,<a17>` | Mueve los 18 servos de forma interpolada durante `<dur_ms>` ms. Los ángulos `<a0>.. <a17>` están en **décimas de grado relativas al neutro** (ejemplo: `450` = `+45.0°`, `-125` = `-12.5°`). Tras aplicar el offset de calibración de EEPROM, cada servo se recorta a `[10, 170]°`. |
| **Power** (`P`) | `P,<0\|1>` | Controla el pin **`D13` (`SERVO_ON`)**: `1` activa potencia de servos, `0` la corta. |
| **Calibrate** (`C`) | `C,<leg>,<joint>,<angle_deg>,<move_flag>` | Ajusta la calibración EEPROM del servo indicado (`leg` ∈ `[0..5]`, `joint` ∈ `[0..2]` = Coxa/Fémur/Tibia, `angle_deg` ∈ `[10..170]`, `move_flag` `1` = mover al ángulo en vivo, `0` = solo guardar). |
| **Read Calibration** (`Q`) | `Q` | Solicita al Mega la tabla completa de calibración guardada en EEPROM (responde con `D,...`). |
| **Validate Calib.** (`V`) | `V` | Escribe el byte mágico de validación en EEPROM (dirección `25 = 192`) marcando la calibración como completada. |
| **E-STOP** (`S`) | `S` | Parada de emergencia inmediata: detiene las rampas de movimiento y corta la potencia de servos (`D13 = LOW`). |
| **Heartbeat** (`H`) | `H` | Mantiene vivo el watchdog de 1500 ms cuando no se envían comandos `T`. |

### Orden de canales `<a0>.. <a17>`

| Índice | Pata | Canal Coxa | Canal Fémur | Canal Tibia |
|---:|---|---:|---:|---:|
| 0 | `LF` (Left Front) | `a0` | `a1` | `a2` |
| 1 | `RF` (Right Front) | `a3` | `a4` | `a5` |
| 2 | `LM` (Left Middle) | `a6` | `a7` | `a8` |
| 3 | `RM` (Right Middle) | `a9` | `a10` | `a11` |
| 4 | `LR` (Left Rear) | `a12` | `a13` | `a14` |
| 5 | `RR` (Right Rear) | `a15` | `a16` | `a17` |

## Respuestas y telemetría: Arduino Mega 2560 → Raspberry Pi 4

| Mensaje | Formato de `<PAYLOAD>` | Frecuencia / Descripción |
|---|---|---|
| **Battery / Status** (`B`) | `B,<millivolts>,<servo_power_on>,<calibrated>,<watchdog_tripped>` | Enviado periódicamente a **2 Hz**. `millivolts`: tensión de batería medida en `A0`; flags `0`/`1` para alimentación de servos (`D13`), calibración válida en EEPROM y estado del watchdog. |
| **ACK** (`K`) | `K,<cmd_char>` | Confirmación de ejecución de una trama válida (p. ej. `K,T`, `K,P`, `K,S`, `K,H`). |
| **Error** (`E`) | `E,<code>,<msg>` | Notificación de error (p. ej. CRC inválido, longitud incorrecta, argumento fuera de rango, watchdog disparado). |
| **Calibration Dump** (`D`) | `D,<c0>,<c1>,...,<c17>` | Respuesta al comando `Q` con los 18 ángulos neutros de calibración (grados enteros). |

## Comportamiento del watchdog y seguridad

1. Al arrancar el Mega, `D13` (`SERVO_ON`) permanece en **LOW** (servos desenergizados) hasta recibir explícitamente `P,1`.
2. Si transcurren **> 1500 ms** sin recibir ninguna trama con CRC-8 válido (comando `T`, `H`, etc.), el watchdog se dispara:
   - Detiene el movimiento en curso.
   - Corta `D13` (`SERVO_ON = LOW`).
   - Marca `watchdog_tripped = 1` en las tramas `B,...` y emite una trama `E,...`.
3. Para recuperarse tras un `watchdog_tripped` o `E-STOP` (`S`), el nodo ROS 2 debe reanudar heartbeats válidos y re-habilitar explícitamente la potencia con `P,1`.
4. Todo ángulo final enviado a los servos se limita estrictamente a **`[10, 170]` grados** para evitar daños mecánicos por tope de servo.
