# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Project Overview

FaderBuddy is a bidirectional motor fader control system with integrated capacitive touch sensing and I2C communication. The hardware consists of a PCB that mounts directly onto Soundwell motorized faders: the 60mm board is `electronics/fader_buddy_main`, and `electronics/fader_buddy_100mm` is the same circuit adapted for a Soundwell 100mm fader. An ATtiny1616 microcontroller manages motor control, touch detection, and I2C communication. Multiple faders can be chained together and controlled by an ESP32 host (designed for ESPHome/Home Assistant integration).

## Project Structure

- **electronics/** - KiCad PCB design files (schematic and board layout)
- **firmware/** - ATtiny1616 firmware (PlatformIO project, Arduino framework)
  - `src/main.cpp` - Mode state machine, control law, haptics, touch, I2C peripheral
  - `src/motor_control.h` - Motor drive primitives and the MOVE_* tuning constants,
    shared between the control law and the characterisation. main.cpp owns every
    definition declared here
  - `src/motor_cal.{h,cpp}` - Self-calibration: the endpoint sweep and the per-unit
    motor characterisation, plus the derivation of the live gains from it. Driven a
    tick at a time by `motorcal_tick()`; the caller owns the mode and the EEPROM
  - `src/shared/i2c_data.h` - I2C protocol v5 definitions (shared across all components)
  - `src/bootloader/bootloader.c` + `src/shared/bootloader_protocol.h` - The I2C
    bootloader in the ATtiny1616 boot section, and the wire protocol it shares with
    every host. Not field-updatable - see `ABOUT_I2C_BOOTLOADER.md`
  - `tools/fb_image/` - Shared Python helpers for packaging an application image:
    flash geometry and FW_VERSION parsed out of the C headers, hex extraction,
    CRC16. Every image-related tool imports these rather than repeating the literals
  - `ABOUT_MOTOR_CONTROL.md` - **Read before touching the movement code.** Measured plant
    model, why the control law is shaped as it is, and how the gains are centred for
    hardware variance rather than tuned against one fader
- **hostLib/** - FaderBuddyHost, the host-side C++ library every ESP32 host is built
  on (PlatformIO library, framework-agnostic). `FaderBuddy` mirrors the ESPHome
  component's public interface; `FirmwareUpdater` is the one copy of the I2C
  bootloader install sequence; `FaderBuddyDevice` is raw register access. Native unit
  tests run against a simulated fader (`test/fake_fader.h`)
- **esphome/** - ESPHome custom component for Home Assistant integration
  - `components/fader_buddy/` - Core component for interfacing with FaderBuddy boards.
    A thin wrapper over hostLib: `fader_buddy.{h,cpp}` hold only the ESPHome parts
    (lifecycle, triggers, entities, status text, one-update-at-a-time across faders).
    The `fader_buddy_{platform,protocol,device,updater,host}.*` files are **copies** of
    `hostLib/src/` - never edit them here
  - `examples/multi-fader-display.yaml` - ESP32-S3 example with LVGL display
- **software/** - Software tools and demos
  - `mcp2221-webhid/` - WebHID-based browser demo tool for I2C control via MCP2221 USB-to-I2C bridge
- **production_tools/programAndTest/** - ESP32-based production test fixture
  - ESP32 PlatformIO project with display and current monitoring. Talks to the DUT
    through hostLib (`lib_deps = symlink://../../hostLib`)
  - Python test scripts for automated hardware validation
  - `factory_test_images/` - The fixed old application the jig installs over
    I2C (onto a bootloader-only board) before exercising an I2C update.
    Applications only - the bootloader is built from source at every
    `test_host.py` start so production never ships a stale one
  - `tools/label_printer.py` - Minimal TSPL-over-USB driver for the ORGSTA T001
    thermal label printer, and `tools/dut_label.py` - the per-DUT label layout.
    Reimplements only what the vendor's Chrome extension does: bulk-write a TSPL
    job to the printer-class interface. Also usable standalone as CLIs
- **ci/** - Python scripts for electronics export (JLCPCB files, PDFs, renders)
  - Automated workflow for PCB fabrication files, S3 upload

## Build Commands

### Firmware (ATtiny1616)

**IMPORTANT**: All PlatformIO commands require activating the pipenv environment first:
```bash
source ~/.platformio/penv/bin/activate
```

Then you can use PlatformIO commands - make sure to cd to the repo root before running these (there are multiple platformio setups within the repo).
```bash
# Build firmware (default_envs: the bootloader and the offset application)
pio run

# Upload firmware via UPDI (port: upload_port in platformio.ini). Uploads the
# bootloader then the application, in that order - see "Firmware (I2C
# bootloader)" below for uploading either one alone.
pio run --target upload

# Monitor serial output (default port: /dev/ttyUSB1)
pio run --target monitor

# Clean build
pio run --target clean

# System-identification build, adding the debug registers used to measure the
# motor. Not for production - it lets a host drive the H-bridge directly.
# Linked at 0x0000: uploading erases the bootloader and clears its fuses.
pio run -e fader_buddy_lab --target upload
```

For measuring control-loop behaviour on the test jig, `production_tools/programAndTest`
has an `env:lab` firmware providing a serial-driven measurement harness (step-response
capture and runtime gain tuning). See `firmware/ABOUT_MOTOR_CONTROL.md`.

The firmware uses UPDI programming via a USB-to-serial adapter. Upload port and monitor port can be configured in `platformio.ini`.

Generally we don't have the serial RX/TX lines hooked up, so prefer to debug firmware on the ATtiny1616 through other means than serial when possible.


### Firmware (I2C bootloader)

See `ABOUT_I2C_BOOTLOADER.md` for how the bootloader works and what is still
missing from it. The flash geometry (boot/app split, footer address) lives in
`bootloader_protocol.h`; the few places that must repeat it by hand are listed
under "Hardcoded copies of the flash geometry" in that doc - keep that list
current, with a pointer comment beside each copy. All of these run from the repo root with the PlatformIO env
activated.

```bash
# Install the bootloader alone (chip-erase + BOOTEND/APPEND fuses)
pio run -e fb_bootloader_only -t upload

# (Re)flash just the offset application over UPDI, on top of an existing
# bootloader. This is the day-to-day iteration path.
pio run -e fb_app_only -t upload

# Blank-chip / recovery flash: the two commands above, bootloader FIRST (its
# upload chip-erases, so running it second would wipe the app). A bare
# `pio run -t upload` does the same, via default_envs in platformio.ini.

# Read flash back over UPDI as ground truth (offset is a flash byte address;
# 0x600 = BL_APP_START). Prefer this over the bootloader's own mapped-flash
# reads, which can return stale page-buffer bytes right after a write.
# (0x600 is a hardcoded copy of the flash geometry - see "Hardcoded copies of
# the flash geometry" in ABOUT_I2C_BOOTLOADER.md.)
pymcuprog read -d attiny1616 -t uart -u /dev/ttyUSB2 -m flash -o 0x600 -b 64

# Read the fuse row (byte 7 = APPEND, byte 8 = BOOTEND)
pymcuprog read -d attiny1616 -t uart -u /dev/ttyUSB2 -m fuses

# Read SRAM over UPDI (offset is from RAMSTART 0x3800; 0x700 -> 0x3F00, the
# bootloader entry token). Validate RAM reads with a sentinel - unlike flash,
# RAM reflects boot state if the tool resets the part.
pymcuprog read -d attiny1616 -t uart -u /dev/ttyUSB2 -m internal_sram -o 0x700 -b 8
```

Ports on the bench: UPDI adapter `/dev/ttyUSB2` (`usb-1a86_USB_Serial`), ESP32
jig `/dev/ttyUSB0` (CP2104).

Packaging an application image for a host to install over I2C:

```bash
# Raw .bin for the ESPHome component's firmware_image:
python3 firmware/tools/export_app_image.py --output fader_app.bin

# Named, hashed release asset (prints the KNOWN_FIRMWARE line to paste)
python3 ci/firmware/package_release.py
```

Both build `env:fb_app_only` first unless given `--no-build`. The shared build
and extraction logic - flash geometry parsed from `bootloader_protocol.h`, hex
extraction, CRC16 - lives in `firmware/tools/fb_image/`; import it from there
rather than re-deriving constants. The jig's embedded image header is generated
by the same module (`production_tools/programAndTest/tools/generate_app_image.py`,
run automatically by a pre-build hook).

The bootloader itself is **not** field-updatable, so the only way onto a board is
UPDI. Production boards get theirs from the jig, which builds
`env:fb_bootloader_only` from source each time `test_host.py` starts (restart it
after changing the bootloader) - never check a bootloader
image into `production_tools/programAndTest/factory_test_images/`, or boards will
ship with a stale bootloader.


### Host library (hostLib)

```bash
# Native unit tests (simulated fader app + bootloader)
pio test -d hostLib -e native

# Compile the Arduino example as a consumer would
pio ci hostLib/examples/basic --lib hostLib --board esp32dev

# After editing hostLib/src/ or firmware/src/shared/: refresh every copy (the ESPHome
# component's, and hostLib's protocol headers). CI runs this without --fix.
python3 ci/util/sync_shared_files.py --fix
```

Versioned on its own in `hostLib/library.json` (see CHANGELOG.md). Published to the
PlatformIO registry by hand with `pio pkg publish hostLib` - never from CI or an agent.

### Firmware (production programAndTest ESP32 jig)

**IMPORTANT**: All PlatformIO commands require activating the pipenv environment first:
```bash
source ~/.platformio/penv/bin/activate
```

You can use PlatformIO commands to build, upload, and view the serial monitor; just cd into the production_tools/programAndTest directory before running these commands.

e.g. `source ~/.platformio/penv/bin/activate && cd production_tools/programAndTest && pio run --target upload`

### Test host and DUT labels

`test_host.py` needs its own venv (PlatformIO's is separate), because label
printing pulls in pyusb, Pillow and qrcode:

```bash
cd production_tools/programAndTest
python3 -m venv .venv && .venv/bin/pip install -r tools/requirements.txt
.venv/bin/python test_host.py --port /dev/ttyUSB0      # --no-labels to skip printing
```

Every passing board gets a 2x1 inch label printed automatically. Each serial
also gets a random **report salt**, generated once and reused on a re-test by
looking it up in `logs/results.csv`, so the QR's report URL can't be walked from
a sequential serial alone. A missing or jammed printer logs an error and never
fails a test.

Iterate on the label design without wasting stock - `--preview` renders a PNG
instead of printing:

```bash
.venv/bin/python tools/dut_label.py AABBCCDDEEFF00112233 --firmware "FW 1.4" \
  --tested-at "2026-09-16 22:47" --duration "42.1 s" --result PASS \
  --preview /tmp/label.png

.venv/bin/python tools/label_printer.py info        # confirm the printer is found
.venv/bin/python tools/label_printer.py raw --text 'SIZE 50.8 mm,25.4 mm
GAP 2 mm,0 mm
CLS
BOX 8,8,397,194,2
PRINT 1,1'
```

The printer's origin sits a little inside the physical label: a box inset 8 dots
(1mm) prints fully on all four edges, one at 0 loses its right and bottom lines,
so the layout keeps a 16-dot safe margin. The first label after power-on is
often mis-registered vertically.


### Electronics Export

Electronics artifacts (JLCPCB files, schematics, PDFs, 3D renders, STEP model) are generated via Python scripts in `ci/electronics/`:

```bash
# Install dependencies (KiCad, KiBot, etc) -- only to be used within CI by github runners!
./ci/electronics/dependencies.sh

# Generate JLCPCB fabrication files (gerbers, BOM, CPL)
./ci/electronics/export_jlcpcb.py --release-prefix releases/electronics/ \
  --assembly-schematic electronics/fader_buddy_main.kicad_sch \
  electronics/fader_buddy_main.kicad_pcb

# Generate PCB overview PDF
./ci/electronics/generate_pdf.py --release-prefix releases/electronics/ \
  electronics/fader_buddy_main.kicad_pcb

# Generate a panelized board (2x5 grid with breakaway rails and mousebites)
kikit panelize -p electronics/fader_buddy_main-kikit_panelize.json \
  electronics/fader_buddy_main.kicad_pcb \
  electronics/build/panelized_fader_buddy_main.kicad_pcb

# Required: the panel's project sits in electronics/build, so ${KIPRJMOD} resolves
# there - this makes project-relative 3D models (electronics/lib) load
ln -sfn ../lib electronics/build/lib

# Generate JLCPCB fabrication files for the panel
./ci/electronics/export_jlcpcb.py --release-prefix releases/electronics/ \
  --assembly-schematic electronics/fader_buddy_main.kicad_sch --no-drc \
  electronics/build/panelized_fader_buddy_main.kicad_pcb
```

Panelization settings (grid size, tab width, mousebite drill/spacing, rail width)
live in `electronics/fader_buddy_main-kikit_panelize.json`. Tab *positions* come from
`electronics/kikit_faderbuddy_tabs.py`, a small KiKit tabs plugin - the board outline
only has a few windows where a mousebite cut doesn't collide with a via, tooling hole,
LED or test pad, so KiKit's built-in evenly-spaced tabs can't be used.
The panel is a generated artifact - never commit `electronics/build/`, and never
hand-edit the source `.kicad_pcb` to add panelization.

CI automatically exports all electronics artifacts on push (see `.github/workflows/electronics.yml`).

### ESPHome Component

The ESPHome component provides Home Assistant integration with full layer and haptic support:

```bash
# Deploy to ESP32 device
cd esphome
esphome run examples/multi-fader-display.yaml
```

**Key Features:**
- Self-creating entities - the hub declares them itself, so no platform blocks are
  needed: diagnostic text sensors (serial number, and a general-purpose status
  line), a self-calibration config button, and a Home Assistant firmware
  `update` entity (version reporting, install, progress). The newest known fader
  firmware is packaged by default; `firmware: "1.3"` pins one and
  `firmware: none` opts out. The old `text_sensor: platform: fader_buddy` form
  was removed in 0.5.0
- Layer-aware automation triggers: `manual_move`, `touch_change`, `double_tap`
- Per-layer haptic configuration (detent count, strength, mode)
- Per-layer position restore on layer changes
- Rate limiting per sensor (value_change_min_interval)
- Protocol v5 compatible with layer-addressed registers

**Example Configuration:**
See `esphome/examples/multi-fader-display.yaml` for ESP32-S3 with LVGL display integration.

**Important:** Copy `esphome/examples/secrets.yaml.example` to `secrets.yaml` and fill in your WiFi credentials.

### WebHID Demo Tool

Browser-based control interface for testing and diagnostics:

```bash
cd software/mcp2221-webhid
npm install
npm run build
# Open index.html in Chrome/Edge browser
```

**Requirements:**
- Chromium-based browser (Chrome 89+, Edge 89+) with WebHID support
- MCP2221 USB-to-I2C bridge device
- Linux: Install udev rules (`99-mcp2221.rules`) for non-root access

**Features:**
- Real-time position monitoring (10Hz polling)
- Touch sensor diagnostics (raw/delta/reference values)
- Self-calibration trigger
- Layer switching and per-layer position control
- Direct I2C register read/write

## Versioning

Hardware, fader firmware, and the ESPHome component version independently; `CHANGELOG.md`
at the repo root holds the compatibility matrix and per-release notes. Update it when
changing observable behaviour of any of the three, and bump `FW_VERSION_MINOR`
(`firmware/src/shared/i2c_data.h`) or `FADER_BUDDY_COMPONENT_VERSION`
(`esphome/components/fader_buddy/fader_buddy.h`) alongside.

## Architecture

### I2C Protocol

The FaderBuddy acts as an I2C peripheral with a configurable address (base 0x20 + 3-bit hardware address from jumpers). The protocol is defined in `firmware/src/shared/i2c_data.h`.

**Current Protocol Version:** v5

**Key Concepts:**
- **Layer-addressed registers** (0x0E, 0x0F): Require layer index (0-7) in the access sequence
- **8 layers per fader**: Each with independent target position and haptic configuration
- **State register** (0x01): 32-bit packed register containing mode, layer, nonces, and touch state
- **Position/haptic nonces**: Used to detect user input vs. remote command echo
- **Optional move speed**: `LAYER_TARGET` (0x0E) accepts an optional 4th byte capping move
  speed, as a unitless 0-255 value spanning the validated speed range (255 = full speed).
  Three-byte writes behave exactly as before, so this is backwards compatible and did not
  bump the protocol version. A host that uses the byte should send it on every move,
  255 included - a 3-byte write leaves the layer's *stored* speed in place rather than
  moving at full speed. Send 3 bytes only to firmware predating the byte, which ignores
  a 4-byte write entirely
- **Haptic range and snap**: a layer's haptic config is the 16-bit word plus its range
  start, range end (0-255 positions) and detent snap point (1/256ths of a gap, 128 =
  nearest detent), held together per layer (`LayerHaptic` in the firmware). On the wire
  the last three are trailing bytes of `LAYER_HAPTIC_CONFIG` (0x0F), only so that older
  firmware and hosts keep working: firmware 1.6+ (`FW_VERSION_HAPTIC_RANGE`); older
  firmware ignores a 7-byte write. Unlike the speed byte, a 4-byte write resets them to
  their defaults. See `HAPTIC_RANGE_*` in `i2c_data.h`
- **Firmware version** (0x11): `REG_FW_VERSION`, a packed `(major << 8) | minor` u16, distinct
  from the protocol version at 0x00. Hosts feature-detect on this; firmware predating it reads
  back as 0xFFFF. The protocol version is only bumped when an existing register's wire format
  changes, never for additive features. 0x10 is reserved for the I2C bootloader work
- **Motor characterisation** (0x12): `REG_MOTOR_CAL`, 12 read-only bytes reporting what
  self-calibration measured about this unit's motor (per-direction breakaway duty, speed/duty
  slope, Stribeck jump) plus the derived velocity floor and deadband the control law is
  actually running. Present in production builds, so a unit can be diagnosed with nothing but
  an I2C host attached
- **Debug registers** (0xF0-0xF2): open-loop drive, control-loop internals, and runtime gain
  overrides. Compiled out unless `DEBUG_DRIVE` is defined, so they are absent from
  production builds. They sit at the top of the address space deliberately, so new
  production registers can keep growing from 0x10 without a hole

Refer to `i2c_data.h` for complete register map and bit field definitions.

When adding to the protocol, prefer optional trailing bytes over new register semantics -
that keeps older controllers working and avoids a version bump.

### State Machine

The firmware implements a state machine to arbitrate between remote control and local user input:

1. **MODE_REMOTE_MOVEMENT_IN_PROGRESS** (0)
   - Motor actively moving to commanded target position
   - Haptics disabled; PD control plus a friction feedforward, with a stall-escape
     ramp and a backlash take-up ceiling (see `firmware/ABOUT_MOTOR_CONTROL.md`)
   - Transitions to INPUT_ACTIVE if touch detected for >50ms
   - Transitions to INPUT_IDLE when target reached and stable for >300ms
   - Transitions to ERROR if movement timeout (8 seconds) AND the remaining error is
     large; a small error at timeout means the fader arrived but kept dithering, so
     it goes quietly idle instead of latching an error the host must clear

2. **MODE_INPUT_ACTIVE** (1)
   - User is touching/moving the fader
   - Haptic engine active (future: detents, magnetic endpoints)
   - Remote position commands ignored (local input has priority)
   - Transitions to INPUT_IDLE after 1 second of no touch/movement

3. **MODE_INPUT_IDLE** (2)
   - Fader at rest, motor off
   - Waiting for either remote commands or user input
   - Transitions to REMOTE_MOVEMENT on new target position
   - Transitions to INPUT_ACTIVE on touch or movement

4. **MODE_ERROR** (3)
   - Motor failed to reach target within timeout
   - All control disabled until error cleared (REG_CLEAR_ERROR) or haptic settings change

5. **MODE_SELF_CALIBRATION** (4)
   - Automatic calibration of potentiometer range
   - Motor drives to both endpoints to measure ADC values

### Layer Architecture

The firmware implements firmware-managed layers (0-7), allowing each fader to maintain independent configurations and positions across multiple contexts:

- **Per-layer state**: Each layer has its own target position and haptic configuration
- **Position restoration**: When switching layers, the fader automatically moves to the stored position for that layer
- **Deferred layer changes**: Layer switches are deferred during INPUT_ACTIVE mode to prevent interrupting user input
- **Active layer tracking**: Current layer exposed in STATE register bits 4-6

This enables use cases like multiple mixing scenes, parameter pages, or control contexts on a single physical fader.

### Position Nonces

To handle bidirectional control with latency, the protocol uses "nonces" (2-bit counters):
- **Position nonce**: Incremented by the fader when user changes position (differentiates new local input from remote echo)
- **Double tap nonce**: Incremented when double-tap gesture is detected

This allows the host controller to distinguish between position updates caused by local user input vs. remote commands it sent earlier.

### Shared Code

The file `firmware/src/shared/i2c_data.h` contains the I2C protocol definitions and is shared between:
- The ATtiny1616 firmware (I2C peripheral implementation)
- The host library (`hostLib/src/i2c_data.h`, a copy), and through it the ESPHome
  component (another copy) and the production jig
- The WebHID demo tool (JavaScript implementation)

When modifying the I2C protocol, ensure changes are compatible across all consumers,
then run `python3 ci/util/sync_shared_files.py --fix` to refresh the copies (CI fails
on drift). Host-side protocol logic - feature gates on the firmware version, the
speed-byte rule, the update sequence - belongs in hostLib, not in an individual host.

## Hardware Details

- **MCU**: ATtiny1616 @ 20MHz
- **Programming**: UPDI interface (uses pymcuprog via `firmware/tools/flash_with_fuses.py`, auto-installed via PlatformIO extra_scripts)
- **Motor Driver**: H-bridge with PWM control, configurable frequency via TCA0 timer
- **Position Feedback**: Potentiometer (ADC input with EWMA filtering)
- **Touch Sensing**: Capacitive touch via ptc_touch library
- **I2C Address**: Base 0x20, configurable via 3 address pins (A0-A2)

## PCB Fabrication

The PCB is designed for JLCPCB assembly with 1.6mm thickness and HASL lead-free finish. All fabrication files (gerbers, BOM, CPL) are auto-generated by CI and available as artifacts (see README for links).