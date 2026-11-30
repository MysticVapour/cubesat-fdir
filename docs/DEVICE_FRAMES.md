# Device frame ICD (simulator ⇄ flight software)

An ICD (interface control document) pins down exactly which bytes cross an interface. These are the *only* inputs flight software (FSW) receives. Each is a raw frame, as a device would put it on its bus. It is produced in `src/fdirsim/devices/models.py` (or `comms/`) and decoded inside the FSW components. Wire transport details are in `src/fdirsim/bridge/protocol.py`.

All multi-byte fields are little-endian (device bus order). F Prime's own packets (telemetry, events, commands) are big-endian; that is a separate layer. `seq` is a per-device 8-bit rolling counter.

| Dev | Name | Rate | Layout | Units / notes |
|---|---|---|---|---|
| 1 | GYRO | 10 Hz | `u8 seq, u8 status, i32 wx, i32 wy, i32 wz` | 0.005 °/s per count; status bit0 = valid |
| 2 | STAR_TRACKER | 5 Hz | `u8 seq, u8 status, i32 qx, qy, qz, qw, u32 t_ms` | q_SN (sensor←inertial), scalar last, ×(2³¹−1). Status: 0 none, 1 valid, 2 acquiring, 3 Sun-blinded, 4 Earth, 5 Moon, 6 rate too high |
| 3 | CSS | 10 Hz | `u8 seq, u16 c[6]` | 12-bit counts, heads +x −x +y −y +z −z |
| 4 | MAG | 10 Hz | `u8 seq, i32 bx, by, bz` | 13 nT per count. FSW uses only the sample at the end of the MTQ-off window |
| 5 | RW_TACH | 10 Hz | `u8 seq, i32 rpm[4], u8 fail_mask` | 1 rpm per count; bit k = wheel k reports failure |
| 6 | EPS | 1 Hz | `u8 seq, u16 v, u16 i, u16 ipanel[3], u16 switches` | 12-bit ADC; V full scale 10 V; I ±8 A bipolar (2048 = 0); panels 0–8 A |
| 7 | THERMAL | 1 Hz | `u8 seq, i16 T[6]` | 0.1 °C per count: battery, OBC, wheels, structure, wing1, wing2 |
| 8 | RADIO_RX | per tick | raw uplink bytes (whole TC frames) | from the receiver |
| 9 | RADIO_STATUS | per tick | `u16 free_slots, u8 tx_on, u8 carrier_lock, u32 rate_bps` | no seq byte; free_slots = modem TX FIFO space (back-pressure) |
| 10 | PAYLOAD | 1 Hz | `u8 seq, u8 imaging, u32 bytes` | science bytes generated since the last frame |
| 11 | SEU | event | `u16 region, u32 byte, u8 bit` | radiation upset applied to a registered FSW memory region |
| 12 | GPS | 1 Hz | `u8 seq, u8 fix, i32 rP[3], i32 vP[3]` | Earth-fixed position in m, velocity in mm/s |

FSW → simulator:

| Dev | Name | Layout | Units |
|---|---|---|---|
| 32 | RW_CMD | `i32 torque[4]` | 1×10⁻⁷ N·m per count; clipped to ±4 mN·m by the wheel |
| 33 | MTQ_CMD | `i16 m[3]` | ±32767 = ±0.2 A·m²; quantised to 0.0016 A·m² (8-bit PWM) |
| 34 | SWITCHES | `u16 bits` | bit0 payload, bit1 transmitter, bit2 battery heater, bit3 star tracker |
| 35 | RADIO_TX | one CCSDS TM frame (1024 B) | to the modem FIFO |
| 36 | WDOG | `u32 strokes` | hardware watchdog bites if this stops increasing for 5 s |
| 0xF0 | SCHED | scheduler rounds and per-task CPU ns | host log only |
| 0xF1 | EGSE | copy of each telemetry/event packet | analysis log only; the ground model never sees it |
