# SALUS-UART-ESP32-RPI-V2

Documento canónico del protocolo UART entre ESP32 y Raspberry Pi para control y telemetría.

## Estado de versión

- Protocolo: `SALUS-UART-ESP32-RPI-V2`
- Fecha de actualización: `2026-06-30`
- Fuente de verdad: `/home/leo/codigo/aeye-ros-workspace/src/sensores/ESP32_UART_PROTOCOL.md`
- Espejos obligatorios:
  - `/home/leo/codigo/ESP32_SALUS/ESP32_UART_PROTOCOL.md`
  - `/home/salus/codigo/RASPY_SALUS/ESP32_UART_PROTOCOL.md`

## 1. Transporte físico

- Enlace: UART0 ESP32 <-> UART Raspberry Pi
- Pines ESP32: `TX=GPIO1`, `RX=GPIO3`
- Velocidad: `115200`
- Formato: `8N1`
- Paridad: `none`
- Flow control: `none`

## 2. Tramas

### 2.1 Pi -> ESP32 (7 bytes)

Estructura:

1. `0xAA`
2. `ver_flags`
3. `steer_i8`
4. `speed_cmd_lsb`
5. `speed_cmd_msb`
6. `brake_u8`
7. `crc8`

`ver_flags`:

- nibble alto: versión (esperada `2`)
- nibble bajo:
  - bit0: `ESTOP`
  - bit1: `DRIVE_EN`
  - bit2: `REV_REQ` (solicita reversa para comando de velocidad)
  - bit3: `HAZARD` (solicita luz naranja de emergencia; actualmente se decodifica sin efecto físico porque la baliza está deshabilitada)

Codificación de `speed_cmd_u16`:

- little-endian
- unidades: `m/s x100`
- ejemplo: `2.50 m/s` -> `250` -> `0x00FA` -> bytes `FA 00`

Semántica de velocidad firmada:

- `signed_speed_cmd = (REV_REQ ? -1 : +1) * speed_cmd_u16`
- El PID de velocidad en ESP32 usa magnitud (`abs`) y el sentido lo resuelve el relé de reversa.
- Si `DRIVE_EN=0`, frame stale o `target=0`, la dirección efectiva vuelve a `FWD`.

Rangos esperados:

- `steer_i8`: `-100..100`
- `brake_u8`: `0..100`

### 2.2 ESP32 -> Pi (8 bytes)

Estructura:

1. `0x55`
2. `status_flags`
3. `speed_meas_lsb`
4. `speed_meas_msb`
5. `steer_meas_lsb`
6. `steer_meas_msb`
7. `brake_applied_u8`
8. `crc8`

Codificación de campos:

- `speed_meas_u16` (LE): velocidad Hall en `m/s x100` (magnitud absoluta)
  - `0xFFFF`: N/A (Hall no válido)
- `steer_meas_i16` (LE): ángulo de dirección centrado en `deg x100`
  - relativo a `adjustedCenterDeg`
  - `-32768`: N/A (sensor/runtime no válido)
- `brake_applied_u8`: freno aplicado real (`0..100`)

`status_flags`:

- bit0: `READY`
- bit1: `ESTOP_ACTIVE`
- bit2: `FAILSAFE_ACTIVE`
- bit3: `PI_FRESH`
- bit4-5: `CONTROL_SOURCE`
  - `00`: NONE
  - `01`: PI
  - `10`: RC
  - `11`: TEL
- bit6: `OVERSPEED_ACTIVE`
- bit7: reservado

## 3. CRC

- Tipo: CRC-8 Dallas/Maxim
- Polinomio: `0x31`
- Init: `0x00`
- Procesamiento: MSB-first
- Cobertura:
  - Pi->ESP32: bytes `0..5`
  - ESP32->Pi: bytes `0..6`

## 4. Cadencias y frescura

- TX ESP32 (`0x55`): `100 Hz` (cada `10 ms`)
- Freshness de control Pi en firmware: `<=120 ms`

## 5. Semántica de control en firmware

- Pi fresca + `DRIVE_EN=1` -> control de velocidad por PID Hall con target firmado derivado de `speed_cmd_u16 + REV_REQ`.
- `REV_REQ=1` con magnitud >0 solicita `REV`; sin solicitud efectiva (`target=0`, `DRIVE_EN=0`, stale) vuelve a `FWD`.
- `ESTOP=1` -> throttle inhibido y freno 100%.
- Dirección desde Pi usa `steer_i8` cuando frame Pi está fresco.
- `HAZARD=1` -> se decodifica, pero no actúa sobre GPIO: baliza deshabilitada (`HAZARD_ENABLED=false`). El formato, CRC y versión UART no cambian.
- Salida de sentido en `GPIO32`: `LOW=REV`, `HIGH=FWD`. GPIO4 queda sin uso por transistor reportado defectuoso; no se reasigna a baliza.
- Sin frame fresco, el firmware vuelve a ruta RC/local.

## 6. Ejemplos

### 6.1 Pi->ESP32 (v2) ejemplo válido

- `ver_flags=0x22` (`ver=2`, `DRIVE_EN=1`)
- `steer=0`
- `speed_cmd=2.50 m/s` (`0x00FA`)
- `brake=0`

Payload sin CRC:

- `AA 22 00 FA 00 00`

Ejemplo en reversa:

- `ver_flags=0x26` (`ver=2`, `DRIVE_EN=1`, `REV_REQ=1`)
- `speed_cmd=1.20 m/s` (`0x0078`) -> comando efectivo `-1.20 m/s`

### 6.2 ESP32->Pi ejemplo conceptual

Payload sin CRC:

- `55 status speedL speedH steerL steerH brake`

Ejemplo:

- `status=0x19` (`READY`, `PI_FRESH`, `src=PI`)
- `speed=1.75 m/s` (`0x00AF`)
- `steer=-3.20 deg` (`-320` -> `0xFEC0`)
- `brake=12`

## 7. Reglas de sincronización documental

1. Toda modificación inicia en este archivo canónico.
2. Copia textual exacta a los espejos.
3. Actualizar fecha en cada cambio.
4. Validar `diff` entre canónico y espejos antes de commit.

## Retiro de la medición de batería (2026-10-01)

El firmware ya no muestrea GPIO34 ni emite la antigua trama de batería `0x56`.
El UART mantiene exclusivamente los contratos de comando `0xAA` y telemetría de
control `0x55`, sin cambio de versión, tamaños, CRC ni unidades. La Jetson mide
la batería con su backend BMS RS485/USB. Los consumidores ADC antiguos quedan
sin mediciones; deben usar la nueva fuente externa.

## Diagnóstico de dirección v1

Las tramas de control y telemetría conservan el formato y la cadencia. Cada
solicitud AA F1 ocupa 26 bytes y cada respuesta F2 ocupa 25. Tras el marcador, cada byte del
cuerpo se codifica como dos nibbles 0x60..0x6F, alto primero. El cuerpo consta
de operación 0x10 | opcode, ticket uint16 little-endian, ocho bytes de carga
y CRC-8 con el algoritmo anterior. La respuesta se encola después de la
telemetría de control, como máximo una vez cada 250 ms con el TX libre.

| Opcode | Operación |
|---|---|
| 0 | Estado. Resultado, estado de captura, cantidad, índice de disparo, ciclo LE16, resultado de perfil y ensayo activo. |
| 1, 2, 4 | Armar con máscara (bit 0 neutro, bit 1 inversión), disparar o desarmar. |
| 3 | Leer índice de muestra. Ciclo LE16, objetivo y medición en centésimas de grado AS5600, PWM firmado y flags. FFFF indica medición inválida. Bit 7 indica índice inválido. |
| 5, 10 | Leer ganancias activas o ganancias al disparo. Resultado, Kp/Ki/Kd LE16 en centésimas y flag de ensayo en lectura activa. |
| 6, 7, 9 | Ensayar (0 Kp, 1 Ki; delta firmado en %, duración en segundos), revertir o renovar latido. |
| 8 | Guardar el último perfil ensayado y ya revertido, con tracción inhibida y velocidad cero. |
| 11 | Revisión de imagen, ocho caracteres hexadecimales. |
| 12 | Medir ejecución del PID. Carga 0 inicia y 1 termina. Devuelve resultado, ciclos, vencimientos, máximo en µs y cubeta p99 de 100 µs. La cubeta 63 es abierta. |

Resultados 0 aceptado, 1 inválido, 2 ocupado, 3 no disponible. Confirmar cambios
encolados con estado. El ensayo se revierte al perder elegibilidad, superar
dos segundos sin latido o vencer su plazo. El guardado usa un registro NVS
separado y deja intacta la calibración física. Sin perfil guardado rigen las
ganancias de arranque habituales.
