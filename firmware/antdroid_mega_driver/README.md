# AntDroid Mega 2560 Driver Firmware

Firmware modular compatible con **Arduino IDE** y **PlatformIO** (`megaatmega2560`) que implementa el protocolo serial ASCII + CRC-8 definido en [`docs/protocol_serial.md`](../../docs/protocol_serial.md).

## Placas soportadas

- **`BOARD_ANTDROID_SHIELD`** (por defecto): pinout verificado del shield `antdroid-board` (`LF=22/23/24`, `LM=25/26/27`, `LR=28/29/30`, `RF=53/52/51`, `RM=50/49/48`, `RR=47/46/45`, `AUX=34`, `SERVO_ON=D13`, batería `A0` con `R1=33kΩ / R2=10kΩ`, LEDs `D4/D5`).
- **`BOARD_PROTO_SHIELD`** (legado): pinout original `35..53` de `antdroid-indigo-devel`.

## Arranque seguro

1. `D13` (`SERVO_ON`) arranca inmediatamente en **LOW** (raíles `+5VA`/`+5VD` de los LM2678T-5.0 apagados).
2. Se cargan los offsets de calibración EEPROM (direcciones `0..17`, bandera mágica en `25`). Si la EEPROM no está calibrada, se usan los valores neutros seguros por defecto: **Coxa 90°**, **Fémur 130° (izquierda) / 50° (derecha)**, **Tibia 90°**.
3. Los 18 servos `ServoEx` se adjuntan pre-posicionados en su ángulo neutro mientras `D13` permanece **LOW**.
4. Solo al recibir una trama válida **`P,1*E1\n`** se energizan los servos (`D13 = HIGH`).
5. Si pasan **> 1500 ms** sin tramas válidas (`T`, `H`, `P`, etc.), el watchdog detiene el movimiento, apaga `D13`, activa `watchdog_tripped = 1` y emite `E,10,watchdog_timeout`.
6. Una trama válida `T`, `H` o `P` limpia `watchdog_tripped`; se requiere `P,1` explícito para volver a energizar los servos.

## Compilar y cargar

### PlatformIO

```bash
pio run -e antdroid_shield -t upload
# o para proto shield legado:
pio run -e proto_shield -t upload
```

### Arduino IDE

1. Abrir `antdroid_mega_driver.ino`.
2. Verificar que la librería `lib/ServoEx` esté accesible (o copiarla a `Arduino/libraries/ServoEx`).
3. Seleccionar placa **Arduino Mega or Mega 2560** (`ATmega2560`).
4. Subir a `115200` baud.
