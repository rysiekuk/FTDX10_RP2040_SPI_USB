# FTDX10 SPI to USB CDC bridge

RP2040 firmware that captures the FTDX10 SPI data stream and sends valid
4096-byte frames to a computer over USB CDC.

## Connections

The firmware uses these RP2040-Zero GPIOs:

| Signal | RP2040-Zero |
| --- | --- |
| MOSI / DATA | GPIO0 |
| CLK | GPIO1 |
| CS (active low) | GPIO2 |
| Ground reference | GND |

The receiver samples MOSI on the falling edge of CLK. The source comments
specify 3.3 V logic and an approximately 2 MHz SPI clock.

The radio-side assignments below are transcribed from the supplied 13-pin DIN
wiring reference; firmware source confirms only the RP2040 GPIO assignments.

| 13-pin DIN (FTDX10 ACC) | Signal | RP2040-Zero |
| --- | --- | --- |
| Pin 4 | DATA2 / MOSI | GPIO0 |
| Pin 5 | CLOCK | GPIO1 |
| Pin 6 | CS | GPIO2 |
| Pin 2 | GND | GND |
| Pins 11 and 12 | Short together | Not connected to GPIO |

**Electrical warning:** the supplied connector reference identifies Pin 8 as
13.8 V. Keep it insulated and do not connect it to the RP2040. The firmware
does not use Pin 8 or the other unlisted connector pins. Connect the grounds
and signals only; do not use the radio connector as a power source for the
RP2040.

## Build the UF2 (Windows PowerShell)

Requirements:

- Raspberry Pi Pico SDK
- CMake, Ninja, and the Arm GNU Embedded Toolchain

Set the SDK path if it is not already set, configure, and build. The SDK's
picotool-based UF2 step is disabled here; the included Python helper packages
the generated RP2040 flash binary as UF2.

```powershell
$env:PICO_SDK_PATH = "$env:USERPROFILE\pico-sdk"
$buildDir = Join-Path $env:TEMP "ftdx10-spi-bridge-build"
cmake -S . -B $buildDir -G Ninja "-DPICO_SDK_PATH=$env:PICO_SDK_PATH" -DPICO_BOARD=waveshare_rp2040_zero -DPICO_NO_PICOTOOL=1
cmake --build $buildDir --target ftdx10_spi_bridge
python tools\bin_to_uf2.py (Join-Path $buildDir "ftdx10_spi_bridge.bin") .\ftdx10_spi_bridge.uf2
```

The final command writes `ftdx10_spi_bridge.uf2` to the repository root.

To flash it, hold **BOOTSEL** while connecting the RP2040-Zero over USB. When
the `RPI-RP2` drive appears, copy `ftdx10_spi_bridge.uf2` to that drive.

The normal firmware build sends each valid frame as 4096 raw bytes over USB
CDC. It inserts the configured 16-byte end marker only when the final 16 bytes
of a frame are all zero.
