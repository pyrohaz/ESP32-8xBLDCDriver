# ESP32 8-axis RS485 motor controller

Configure the Wi-Fi network in ESP-IDF menuconfig under
**Motor controller webserver**. Enter the SSID and password, or leave the
password empty for an open network. Password-protected networks must support
WPA2 or WPA3. The SSID must be at most 32 bytes and the password at most 64
bytes.

Build and flash the firmware, then check the serial monitor for a message such
as `Open http://192.168.1.100/`. Open that address from a device on the same
network. The page displays devices 1 through 8 and provides controls for
their eight writable registers. Web control is selected by default. Switching
between web and program control writes zero to both motor enable registers before
the new mode takes ownership. Web control pauses the program callback and
continuously writes the two web position setpoints at 20 Hz. Failed reads leave
the last valid displayed value unchanged. Program control continuously captures
256 command, motor 7, and motor 8 position samples and displays them on a fixed
0-to-255 graph axis. A rising edge on `dir` resets the capture index to zero.
The signed `dir` value can be changed from the page to adjust the program step
speed and direction. Motor read failures appear as gaps in the graph.

The **ZERO AT HARD STOPS** action temporarily owns the bus and moves every
responding motor by increasing-count setpoints for odd device addresses and
decreasing-count setpoints for even addresses. The STM32 current limiter is
set to 400 mA while a wrap-aware setpoint advances with a bounded 32-count
lead. The zeroing-only PID gains are 1200/0/0 and the normal gains are restored
afterward. Zeroing succeeds
only after a motor has moved at least 24 counts, or reached 100 mA, and then
remained within 20 counts of the same position for the selected stable
interval. The minimum raw count is retained for odd motors, while the maximum
raw count is retained for even motors. Motors are
disabled on success, timeout, or failure. Disconnected motors are probed only
periodically and are excluded from zeroing. **STOP ZEROING** immediately
requests a safe cancellation; participating motors are disabled, their prior
current limits are restored, and no zero is stored. The stored nominal-zero
count is 151.8 degrees away from the detected stop, or 1727 encoder counts:
added for odd devices and subtracted for even devices, with modulo-4096 wrap.
Each raw zero count is persisted in ESP32 NVS and displayed by the web
interface.

Each device also provides a zero-relative position control. For odd devices,
positive relative counts rotate toward decreasing raw encoder values:
`raw = (stored_zero - relative) mod 4096`. For even devices positive relative
counts use `raw = (stored_zero + relative) mod 4096`. Relative values are
continuous from -2368 through +1727, with the hard stop at +1727, so the
encoder wrap is not exposed as a `-2048/2047` telemetry jump. The existing
writable raw-position register remains available separately.

The **Single-leg gait** tab runs one five-bar leg with motor 7 on the left and
motor 8 on the right. It uses 60 mm proximal links, 175 mm distal links, and a
138 mm actuator-pivot separation. The default profile has a 15 mm lift, 30 mm
swing, 65% stance fraction, 0.8 Hz cycle frequency, and 180 mm stance reach.
The ESP32 calculates inverse kinematics and writes zero-relative setpoints at
20 Hz. Gait start requires web control, stored nominal zeros, and both motors
to be responding. While the gait owns devices 7 and 8, their manual controls
and hard-stop zeroing are disabled. Stop, mode changes, motor loss, or an
invalid linkage target safely disable both gait motors.

## Flashing over USB OTG without a BOOT button

The firmware uses ESP-IDF's ROM-backed USB OTG CDC console. The ESP-IDF
extension remains on `UART` flash transport, but the selected port is the native
USB CDC port rather than an external USB-to-UART adapter. The running firmware
recognizes esptool's CDC control-line reset sequence and automatically restarts
into download mode.

Connect USB through the board's native USB D+/D- pins (GPIO20/GPIO19 on the
ESP32-S3), then use **ESP-IDF: Build your Project** followed by **ESP-IDF: Flash
your Project**. No BOOT-button press is required for subsequent uploads.

The first upload requires a firmware image with the USB CDC console. If the
currently running firmware is Arduino in **USB-OTG (CDC)** mode, this first
upload can use the same existing native USB connection without a manual reset.
If the board has never run a USB-OTG application, one initial upload through
UART, JTAG, or manual download mode is still necessary.

This uses the built-in USB CDC/DFU software in the ESP32-S3 ROM, rather than
`TinyUSB`. The ESP32-S3's internal USB PHY must therefore be routed to USB OTG,
as it already is when Arduino's USB-OTG upload works.

`program_control_step()` in `main/main.c` runs every 25 ms while program control
is selected. Its `program_write()` and `program_read()` helpers access the
RS485 bus and are limited to devices 7 and 8.

Wi-Fi credentials are stored in the local `sdkconfig` and compiled into the
firmware image. Keep both private. The ESP32 attempts to reconnect if Wi-Fi
disconnects.

## Motor register map

All motor registers are 16-bit values. Because the underlying wire protocol is
byte-addressed, register starts are two addresses apart:

| Start | Access | Value |
|---|---|---|
| `0x01` | Write | Bit 0: enable, bit 1: invert motor direction |
| `0x03` | Write | Position setpoint |
| `0x05` | Write | PID P gain, signed Q8 |
| `0x07` | Write | PID I gain, signed Q8 |
| `0x09` | Write | PID D gain, signed Q8 |
| `0x0B` | Read | Current position |
| `0x0D` | Read | MCU temperature in hundredths of a degree C, signed |
| `0x0F` | Read | Thermistor ADC count |
| `0x11` | Read | Motor current in mA, signed |
| `0x13` | Read/write | Motor current limit in mA |
| `0x15` | Read/write | Current-limit P gain, Q8 |
| `0x17` | Read/write | Current-limit I gain, Q8 |

The position PID initial values are 600, 20, and 200 in Q8 units. The
current-limit PI defaults to 1024 and 16 in Q8 units. Motor enable and position
setpoint initialize to zero. The motor current limit initializes to 2000 mA on
both the STM32 and the ESP32 initial UI state. Values above
the controller's position range wrap to the nearest 0..4095 encoder position.

## RS485 protocol

The ESP32 and STM32 firmware use an ASCII-hex 8N1 protocol at 500 kbaud. The
transfer type determines both width and direction:

| Type | Operation |
|---|---|
| `r` / `R` | 8-bit read / write |
| `s` / `S` | 16-bit read / write |
| `t` / `T` | 32-bit read / write |
| `u` / `U` | 64-bit read / write |

Requests contain the type, one hex digit of device address, and two hex digits
of the starting register. A write then carries two hex digits per data byte,
followed by two hex CRC digits. A read request has no CRC; the reply contains
the requested data bytes and two CRC digits. Multi-byte values occupy
consecutive registers in big-endian order.

CRC-8 uses polynomial `0x07` and covers the ASCII transfer-type character,
binary address, binary starting register, and data bytes in wire order.
Addresses 1-8 select individual slaves; address 0 broadcasts writes only.
