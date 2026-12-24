# etree-esp32s3

[![Download](https://img.shields.io/badge/Download-etree--esp32s3%20Latest-brightgreen?logo=github&logoColor=brightgreen)](https://github.com/electronicstree/etree-esp32s3/releases/latest)
[![Proteus Model](https://img.shields.io/badge/Proteus%20Model-ESP32--S3--DevKitC--1-orange?logo=espressif&logoColor=orange)](https://www.electronicstree.com)
[![License](https://img.shields.io/badge/License-GPL--2.0--or--later-blue?logo=gnu&logoColor=blue)](LICENSE)
[![QEMU](https://img.shields.io/badge/QEMU-9.2.2-red?logo=qemu&logoColor=red)](https://github.com/electronicstree/qemu/tree/75bd5828e58ad4925451bf1fd28b0ff79269b927)
[![Platform](https://img.shields.io/badge/Platform-Windows%2064--bit-lightgrey)](#requirements)

**etree-esp32s3** runs real ESP32-S3 (dual-core Xtensa LX7) firmware, for example an Arduino sketch exported as a
`.merged.bin` file, in the QEMU emulator. It keeps the emulated chip in exact time step (lockstep) with a
circuit simulator.

The engine is the open-source half of the ESP32-S3 model for **Proteus 8** by
[electronicstree.com](https://www.electronicstree.com). The other half, the Proteus model
`ESP32S3DevKitC1.DLL`, is free to use but closed source. The two halves talk only through a small
MIT-licensed shared-memory link (`esp32link.h`).

> You do **not** need to build this to use the ESP32-S3 Proteus model. The library download on
> electronicstree.com holds the part, but **not** the engine: get the ready-to-run engine from the
> [latest release](https://github.com/electronicstree/etree-esp32s3/releases/latest) (see [Download](#download)).
> The source code here is for people who want to read, change or rebuild it.

---

## What it does

```
        ┌───────────────────────────┐            ┌───────────────────────────┐
        │  ESP32S3DevKitC1.DLL      │            │ etree-esp32s3.exe (64-bit)│
        │  model inside Proteus     │            │  QEMU + your firmware     │
        └─────────────┬─────────────┘            └─────────────┬─────────────┘
                      │                                        │
        ┌─────────────┴────────────────────────────────────────┴─────────────┐
        │  Shared memory link (esp32link.h)                                  │
        │  • 2 event rings: pin changes, UART bytes, bus steps ...           │
        │  • event "grant"   model -> engine: run the firmware until time T  │
        │  • event "reached" engine -> model: time T reached, events ready   │
        └────────────────────────────────────────────────────────────────────┘
```

- **Exact time.** QEMU runs with `-icount` (a fixed number of nanoseconds per instruction), so the
  firmware's clock depends only on the code, not on the PC's speed. A QEMU timer stops the guest at the
  end of every time slice; the simulator then grants the next slice. Every event carries its exact virtual time.
- **It knows only the chip.** The engine works with GPIO numbers. The board's pins come from the pin map the
  simulator gives, so one engine can serve every ESP32-S3 board.
- **Buses are clocked by the circuit.** For I2C and SPI the simulator clocks the real bits on its wires, and the
  answer (ACK, data) comes back. The bus time is added to the firmware's clock.
- **Clear errors.** A firmware file for another chip, or a file without the bootloader, is refused with a
  message that says what is wrong.
- **Safety.** If the simulator closes or crashes, the engine notices and exits.

### Peripherals

| Group | What works | Not simulated |
|---|---|---|
| Basic | GPIO, interrupts, pulls, pad hold, ADC1 + ADC2 (one-shot and continuous), touch, temperature sensor, EN reset | touch denoise and proximity |
| Timing / PWM | LEDC PWM with hardware fades, MCPWM, PCNT, hardware timers, RMT TX + RX with DMA (WS2812) | RMT loop mode with DMA |
| Buses | UART 0 / 1 / 2, I2C master + slave, SPI2 / SPI3 master + slave (with DMA), CAN (TWAI), I2S master send + receive, SD host (1 / 4 bit) | I2S slave, PDM; 8-bit and DDR SD cards, SDIO |
| Displays | LCD_CAM: i80 and RGB output, camera input | RGB <-> YUV converter |
| USB | USB Serial/JTAG (serial half); USB OTG as device (serial port, keyboard, mouse, gamepad, drive, MIDI, sound card, vendor) with a virtual PC, and as host with virtual devices | JTAG, D+ / D- signals, audio class 2, video, network, DFU, low speed |
| Memory | PSRAM: 2 / 4 MB QSPI, 8 / 16 MB octal | the slower speed of PSRAM |
| Power | light sleep, deep sleep, RTC memory, wake stubs; wake-up by timer, pins, touch, UART, ULP, Wi-Fi, Bluetooth; ULP coprocessor (FSM and RISC-V) | RTC I2C slave |
| Wireless | Wi-Fi station + soft-AP, open or WPA2 (QEMU's slirp: DHCP, DNS, internet, port forward), ESP-NOW between engines, Bluetooth LE with Bluetooth 5 advertising | WPA3, WPA2 Enterprise, BLE periodic advertising and coded PHY |

### USB

The engine never uses the real USB ports of your PC. When the firmware is a USB device, a virtual PC inside the engine
finds it, loads a small driver for each interface and shows what it receives as text (`usbotg.inc`, `usbpc.inc`).
With `--usb-real` the keys, media keys and relative mouse movements also go to the simulator as events
(`E32_EV_USB_HID` in `esp32link.h`). The Proteus model can give them to Windows, so the simulated board controls
the real PC as a real board does. The engine itself never types.
When the firmware is a USB host, virtual devices are plugged in (`usbhost.inc`).

### Bluetooth LE

QEMU has no Bluetooth, and the ESP32-S3 controller is a closed library. The engine replaces the **controller**:
before the firmware boots, the controller API functions in the app image (found with the `.elf` file next to the
`.merged.bin`) are overwritten with small Xtensa stubs (`bt_stubs.S`) that pass every HCI packet to a virtual
controller in the engine (`bt.cpp`). The firmware's host stack (NimBLE in the Arduino core) runs unchanged.
Engines of one design find each other over UDP multicast on 127.0.0.1 (`btlink.h`). The format is the same as in
[etree-esp32](https://github.com/electronicstree/etree-esp32) and
[etree-esp32c3](https://github.com/electronicstree/etree-esp32c3), so all three chips can talk to each other.

### Things QEMU does not have, built by the engine

The engine uses Espressif's plain QEMU machine `esp32s3`, which has the two CPU cores, memory, timers, flash and
crypto, but few of the pin peripherals. The engine adds its own memory-mapped register blocks (QEMU memory regions
with a higher priority) for: GPIO matrix, IO MUX, LEDC, ADC, touch, I2C, SPI2 / SPI3, RMT, I2S, PCNT, MCPWM, LCD_CAM,
SD host, USB, RTC_CNTL (sleep), the ULP and the Wi-Fi MAC, and it connects the TWAI (CAN) controller to a bus.
WPA2 (`wpa.cpp`) and ESP-NOW (`nowlink.cpp`) sit between the chip's Wi-Fi MAC and QEMU's network. Some functions of
this exact QEMU build are changed in memory while it runs.

---

## Requirements

- Windows 10 / 11, **64-bit**.
- The run-time files (QEMU DLL, ROM file, 8 DLLs): take them from the release zip (see Download). If you build
  your own exe, put it into that folder in place of the one from the zip. The DLLs are the same as in
  **PICSimLab** 0.9.3 (`picsimlab_win64`, by Luis Claudio Gamboa Lopes,
  [github.com/lcgamboa/picsimlab](https://github.com/lcgamboa/picsimlab)). The ROM file is from
  [github.com/espressif/qemu](https://github.com/espressif/qemu/tree/esp-develop/pc-bios).

The engine reads struct offsets and patches bytes that belong to **this exact build** of
`libqemu-xtensa.dll` (PICSimLab 0.9.3, 260920, win64). Another build may not work.

## Build

Visual Studio 2022 or newer with the "Desktop development with C++" workload (CMake included).
The engine source is in the `etree-esp32s3` folder of this repository (with its `CMakeLists.txt`).

1. **File -> Open -> Folder...** and pick the `etree-esp32s3` folder (VS reads `CMakeLists.txt`).
2. Choose the **x64-Release** configuration.
3. **Build -> Build All**.

Or from an "x64 Native Tools" command prompt, in the repository folder:

```
cmake -S etree-esp32s3 -B build -G Ninja -DCMAKE_BUILD_TYPE=Release
cmake --build build
```

It must be **64-bit** (`libqemu-xtensa.dll` is 64-bit). The C runtime is linked statically, so users do not
need the VC++ redistributable.

## Command line

The simulator model starts the engine; you normally never start it by hand.

```
etree-esp32s3 --link <tag> --parent <pid> --flash <file.merged.bin> [options]
```

| Option | Meaning |
|---|---|
| `--link <tag>` | Name of the shared-memory link. Needed. |
| `--parent <pid>` | Process id of the simulator; the engine exits when it is gone. Needed. |
| `--flash <file>` | Firmware image (`.merged.bin`, Flash Mode DIO or QIO). Needed. The engine works on a copy in `%TEMP%`; your file is never changed. For Bluetooth, the `.elf` of the same build must be next to it. |
| `--slice-us <n>` | Lockstep slice in µs (default 20). |
| `--shift <n>` | 2^n ns per instruction (default 2 = 4 ns; the Proteus model uses 3 = 8 ns). |
| `--psram <n>` | PSRAM in MB: 0, 2, 4 (QSPI), 8, 16 (octal). |
| `--wifi` | Wi-Fi with QEMU's access points and NAT to the PC's network. |
| `--wifi-ssid <name>` | Name of the first access point. |
| `--wifi-pass <text>` | WPA2 password of the first access point (default: open network). |
| `--ap-pass <text>` | Password that the virtual station uses to join the firmware's soft-AP (default: same as `--wifi-pass`). |
| `--wifi-port <n>` | Forward `127.0.0.1:<n>` on the PC to port 80 of the ESP32-S3. |
| `--espnow <port>` | ESP-NOW between engines over UDP multicast on 127.0.0.1 (no access points). |
| `--mac <mac>` | Base MAC address (written to a temporary eFuse file). |
| `--bt-mac <mac>` | Bluetooth MAC address. |
| `--bt-port <port>` | Bluetooth link port; engines with the same port see each other. |
| `--usb-host` | A virtual PC is connected to the chip's own USB port. |
| `--usb-baud <n>` | With `--usb-host`: text is taken at the speed of a terminal with n baud (default: USB speed). |
| `--usb-real` | With `--usb-host`: keyboard, mouse and media key input is also sent to the simulator (`E32_EV_USB_HID`). |
| `--usb-dev <list>` | The firmware is a USB host: `keyboard`, `mouse`, `gamepad`, `serial`, `disk` (list with commas) or `hub`. |
| `--usb-disk <file>` | Image file of the virtual USB stick (default: a new one in memory). |
| `--usb-copy <file>` | The firmware is a USB drive: the virtual PC copies this file onto it once. |
| `--sdcard <file>` | For tests: a card image on QEMU's own SD host, nothing on the pins. |
| `--qemu <arg>` | Adds one QEMU argument (for debugging). |

The engine writes its log to standard output / error. The Proteus model sends it to
`%TEMP%\etree-esp32s3_<part id>.log`.

## Licence

- **etree-esp32s3** (all files except the two headers below): **GPL-2.0-or-later**, see `LICENSE`.
- `esp32link.h` and `btlink.h`: **MIT** (see the SPDX line at the top of each file).
- Not in this repository, but needed at run time:
  - `libqemu-xtensa.dll`: QEMU, GPL-2.0, by the QEMU project, Espressif and Luis Claudio Gamboa Lopes.
    Source: [github.com/lcgamboa/qemu](https://github.com/lcgamboa/qemu), branch `picsimlab-esp32`.
  - `esp32s3_rev0_rom.bin`: the ESP32-S3 mask ROM by Espressif Systems, as published in its QEMU repository.
  - The 8 runtime DLLs: GLib, libgcrypt, libgpg-error, libintl, libiconv, PCRE2 (LGPL / BSD) and
    winpthreads, zlib (MIT / zlib licence). Their licence texts are in `licenses\` of the release.

ESP32-S3, ESP-IDF and the Arduino ESP32 core are by Espressif Systems. Proteus is a product of Labcenter
Electronics. This project is not connected with either company.

## Download

Ready-to-run engine (no build, no other downloads needed):
**[Latest release](https://github.com/electronicstree/etree-esp32s3/releases/latest)** -> `etree-esp32s3-<version>-win64.zip`

The zip holds one folder, `etree-esp32s3`, with everything the engine needs to run:

```
etree-esp32s3\
  etree-esp32s3.exe
  libglib-2.0-0.dll   libgcrypt-20.dll   libgpg-error-0.dll   libintl-8.dll
  libiconv-2.dll      libpcre2-8-0.dll   libwinpthread-1.dll  zlib1.dll
  qemu\libqemu-xtensa.dll
  qemu\fw\esp32s3_rev0_rom.bin
  licenses\           (licence texts)
  SOURCE.txt          (where the source code of every file is)
  README.txt
```

Proteus users: copy the whole `etree-esp32s3` folder into `...\Proteus 8 Professional\DATA\MODELS\`.
The Proteus model itself (`ESP32S3DevKitC1.DLL` and the part library) is available at
[electronicstree.com](https://www.electronicstree.com).

## Credits

- Luis Claudio Gamboa Lopes for PICSimLab and its QEMU ESP32 build.
- Espressif Systems for the QEMU ESP32-S3 work and ESP-IDF.
- The QEMU project.
