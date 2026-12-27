# FaderBuddy Host Library (FaderBuddyHost)

This guide shows you how to use the FaderBuddy from your own C++ code, for projects that don't use ESPHome: a standalone Arduino or PlatformIO sketch, a custom controller, or a port to another framework.

If you're using Home Assistant, [ESPHome](ABOUT_ESPHOME_INTEGRATION.md) is the easier route. The ESPHome component is built on this library, so the two behave the same way: layers, moves with an optional speed, haptics, touch/move/double-tap events, self-calibration, and firmware updates over I2C.

## Hardware Setup

### Wiring

Connect your FaderBuddy board(s) to your microcontroller via I2C:

- **SDA** → MCU SDA pin
- **SCL** → MCU SCL pin
- **GND** → MCU GND
- **Vio** → 3.3V power supply (or 5V for a 5V MCU)
- **Vmot** → 5V power supply

See [Wiring Overview](README.md#wiring-overview) for the full wiring options, including STEMMA QT.

**I2C Addressing**: Each FaderBuddy has a configurable I2C address (default 0x20, configurable via hardware jumpers to 0x20-0x27). When using multiple faders on the same I2C bus, ensure each has a unique address.

### I2C Bus Configuration

On Arduino, start the bus before the fader:

```cpp
Wire.begin();             // default pins
// Wire.begin(8, 9);      // ESP32: choose SDA and SCL pins
```

## Adding the Library

The library is published to the PlatformIO registry as [`scottbez1/FaderBuddyHost`](https://registry.platformio.org/libraries/scottbez1/FaderBuddyHost). Add it to your `platformio.ini`:

```ini
lib_deps = scottbez1/FaderBuddyHost
```

The source lives in [hostLib/](hostLib/). Include `<FaderBuddyHost.h>` for everything. The library's classes and functions are in the `faderbuddy` namespace, and the protocol constants from `i2c_data.h` (such as `HAPTIC_DETENTS` and `MODE_ERROR`) are global.

## Basic Configuration

### Single Fader Setup

Here's a minimal sketch for one FaderBuddy:

```cpp
#include <Arduino.h>
#include <Wire.h>
#include <FaderBuddyHost.h>

faderbuddy::WireTransport transport(Wire, 0x20);  // I2C address (default 0x20)
faderbuddy::ArduinoPlatform platform(&Serial);    // where to log; nullptr for no logs
faderbuddy::FaderBuddy fader(transport, platform);

void setup() {
  Serial.begin(115200);
  Wire.begin();
  fader.set_poll_interval(10);  // How often to poll the fader, in ms
  fader.begin();
}

void loop() { fader.loop(); }
```

The library has three lifecycle methods:

- **begin()**: Call once. Probes the fader and initializes it. A fader that doesn't answer yet is re-probed automatically in the background.
- **loop()**: Call as often as possible. Runs firmware updates a slice at a time, and calls `poll()` at the interval given to `set_poll_interval()`.
- **poll()**: Reads position and touch state and fires events. Only call it yourself if you leave the poll interval at 0.

None of them block for long, so the rest of your main loop keeps running.

### Multiple Faders

To use multiple faders, create a transport and a `FaderBuddy` for each address:

```cpp
faderbuddy::WireTransport transport_1(Wire, 0x20);
faderbuddy::WireTransport transport_2(Wire, 0x21);
faderbuddy::FaderBuddy fader_1(transport_1, platform);
faderbuddy::FaderBuddy fader_2(transport_2, platform);

void setup() {
  Wire.begin();
  fader_1.set_poll_interval(10);
  fader_2.set_poll_interval(10);
  fader_1.begin();
  fader_2.begin();
}

void loop() {
  fader_1.loop();
  fader_2.loop();
}
```

## Complete Example: Double-tap to Jump

This example logs touches and moves, and sends the fader to the far end of its travel whenever it's double-tapped:

```cpp
#include <Arduino.h>
#include <Wire.h>
#include <FaderBuddyHost.h>

faderbuddy::WireTransport transport(Wire, 0x20);
faderbuddy::ArduinoPlatform platform(&Serial, faderbuddy::LogLevel::INFO);
faderbuddy::FaderBuddy fader(transport, platform);

class Events : public faderbuddy::FaderBuddyListener {
  void on_manual_move(uint8_t position, uint8_t layer) override {
    Serial.printf("moved to %u (layer %u)\n", position, layer);
  }
  void on_touch_change(bool touched, uint8_t layer) override {
    Serial.printf("%s (layer %u)\n", touched ? "touched" : "released", layer);
  }
  void on_double_tap(uint8_t layer) override {
    uint8_t target = fader.get_last_state().position < 128 ? 255 : 0;
    fader.remote_move_to(target, layer, 128);  // half speed
  }
};
Events events;

void setup() {
  Serial.begin(115200);
  Wire.begin();

  fader.set_listener(&events);
  fader.set_layer_value_change_min_interval(0, 50);  // at most 20 moves/s
  fader.set_poll_interval(10);
  fader.begin();
}

void loop() { fader.loop(); }
```

The same example is in [hostLib/examples/basic](hostLib/examples/basic/main.cpp).

## Configuration Options

Set these before calling `begin()`:

- **set_listener(listener)**: Where events are delivered. See [Events](#events).
- **set_poll_interval(ms)** (default: `0`): How often `loop()` polls the fader. `0` means you call `poll()` yourself.
- **set_invert(bool)** (default: `false`): Reverse the fader direction (position 0 becomes 255, and vice versa). Applies to positions, events and haptic ranges alike.
- **set_layer_value_change_min_interval(layer, ms)** (default: `0`): Rate limiting for `on_manual_move` on this layer. Useful to reduce traffic when controlling networked devices. Set to `0` for no rate limiting. Keep as low as possible.
- **set_layer_default_speed(layer, speed)** (default: `255`, requires fader firmware 1.1+): Move speed for this layer, 0-255, used by `remote_move_to()` calls that don't pass a speed of their own. Tracked in the library and sent with each move, so changing it costs no extra I2C traffic.
- **store_initial_layer_haptic_config(layer, mode, detent_count, detent_strength, ...)**: Haptic settings to send as soon as the fader answers. Takes the same arguments as [set_layer_haptic_config](#set_layer_haptic_config).

## Events

Subclass `FaderBuddyListener`, override the events you care about, and register it with `set_listener()`. Every event is optional.

### on_manual_move

```cpp
void on_manual_move(uint8_t position, uint8_t layer) override;
```

Fires when the user moves the fader, not during remote motor movements. Respects `set_layer_value_change_min_interval()` rate limiting, and the final position always arrives. Provides the current position (0-255) and active layer index.

### on_touch_change

```cpp
void on_touch_change(bool touched, uint8_t layer) override;
```

Fires when the knob is touched or released.

### on_double_tap

```cpp
void on_double_tap(uint8_t layer) override;
```

Fires when the knob is double-tapped.

### on_raw_position_update

```cpp
void on_raw_position_update(uint8_t position, uint8_t layer) override;
```

Fires on every position change, local or remote, with no rate limiting.

### on_serial_number / on_status_changed

```cpp
void on_serial_number(const char *serial) override;
void on_status_changed() override;
```

`on_serial_number` fires once the board's unique serial number (uppercase hex) is read. `on_status_changed` fires when anything a status display would show changes: reachability, firmware version, calibration status, or update availability.

## Methods

### remote_move_to

Command the fader to move to a specific position.

```cpp
fader.remote_move_to(128);          // layer 0, layer's default speed
fader.remote_move_to(128, 1);       // layer 1
fader.remote_move_to(200, 0, 80);   // move gently rather than at full speed
```

**Position:** 0-255 (0 = bottom, 255 = top, unless inverted)

**Layer:** Optional layer index (0-7). If the specified layer is not currently active, the position is stored and will be restored when that layer becomes active.

**Speed:** Optional, 0-255. `255` is full speed and `0` is the slowest the fader moves smoothly. It caps speed rather than fixing how long the move takes, so a shorter move takes proportionally less time. Firmware older than 1.1 ignores it and moves at full speed.

If the user is touching the fader, the move is ignored, because local input always wins.

### set_active_layer

Switch to a different layer (0-7). The fader moves to that layer's stored position and applies its haptic settings. If the user is touching the fader, the switch waits until they let go.

```cpp
fader.set_active_layer(1);
```

See [ABOUT_LAYERS.md](ABOUT_LAYERS.md) for more on layers.

### set_layer_haptic_config

```cpp
fader.set_layer_haptic_config(layer, mode, detent_count, detent_strength,
                              range_start, range_end, snap_point);
```

- **mode**: Haptic mode - one of:
  - `HAPTIC_NO_HAPTICS`: No haptic feedback, completely smooth movement
  - `HAPTIC_SMOOTH_WITH_MAGNET_ENDS`: Smooth with magnetic endpoints that pull the fader to min/max
  - `HAPTIC_DETENTS`: Creates distinct "notches" along the fader's travel (requires `detent_count`)
- **detent_count** (default: `0`): Number of detents (1-15, for detents mode only)
- **detent_strength** (default: `0`): Detent force feedback strength (0-7, for detents mode only)
- **range_start** / **range_end** (default: `0` / `255`, requires fader firmware 1.6+): The span the haptics work over, in 0-255 positions; `range_start` must be below `range_end`.
- **snap_point** (default: `0.5`, requires fader firmware 1.6+): Where between two adjacent detents the pull flips toward the higher one, as a fraction of the gap. `0.5` pulls to the nearest detent.

See the [ESPHome configuration options](ABOUT_ESPHOME_INTEGRATION.md#component-configuration) for more on how range and snap point behave.

```cpp
// Layer 2: 10 detents, strength 4
fader.set_layer_haptic_config(2, HAPTIC_DETENTS, 10, 4);
```

### run_self_calibration

Requests an end-to-end sweep and motor measurement. Watch `on_status_changed`
and read `get_calibration_status()` for progress and results. A rejected or
duplicate request is reported by `get_calibration_request_note()` without
replacing the current or last run's result. Pass `true` for `bus_busy` if your
integration has reserved the bus for another fader's firmware update.
See [Calibrating Your Fader](README.md#calibrating-your-fader).

```cpp
fader.run_self_calibration();
```

### clear_error

Sends a clear command to a fader last seen in a latched error. A `true` return
only means the command was sent; keep polling and use `is_error_locked()` to
check whether the fader has left the error mode. The command does not retry a
move or reset settings.

### Status

- **get_position(layer)**: The layer's current position.
- **get_active_layer()**: The active layer index.
- **get_last_state()**: The last state read from the fader, decoded (mode, touch, position, active layer).
- **get_serial_number()**: Uppercase hex, `""` until read.
- **get_firmware_version()**: Packed as `(major << 8) | minor`.
- **get_calibration_status()**: Whether the fader needs, is running, or has finished self-calibration.
- **get_calibration_request_note()**: Reason the latest request was not sent, or `nullptr`.
- **is_error_locked()**: Whether the last observed app mode was a latched error.
- **is_awaiting_device()**: True while the fader hasn't answered its probe.

## Firmware updates

The library can update a fader's firmware over I2C, as the ESPHome component does. Give it the application image, then start the update:

```cpp
fader.set_firmware_image(image, length, image_crc16, fw_version);
fader.update_firmware();  // returns at once; the update runs from loop()
```

The update waits for the user to let go of the fader. If the fader already runs that version, it does nothing unless you pass `update_firmware(true)` (for example, to downgrade). Progress arrives at `on_firmware_update_stage()` and `on_firmware_update_progress()`, and `on_firmware_update_result()` fires exactly once when it finishes.

### Getting a firmware image

Released firmware images are published on the [GitHub releases page](https://github.com/scottbez1/FaderBuddy/releases), under releases named **Firmware vX.Y** (tagged `releases/firmware/vX.Y`). Each release has one asset, `fader_buddy_app_vX.Y.bin`. Download it directly with:

```
https://github.com/scottbez1/FaderBuddy/releases/download/releases/firmware/v1.6/fader_buddy_app_v1.6.bin
```

The `.bin` is the complete application image, ready to install as-is. Turn it into a C array to compile into your project:

```bash
xxd -i -n fader_app fader_buddy_app_v1.6.bin | sed 's/^unsigned/const unsigned/' > fader_app.h
```

This gives you `fader_app` (the bytes) and `fader_app_len`. The `sed` makes them `const`, which keeps the image in flash: without it, the 14 KB image is copied into RAM. You don't need to work out the CRC or version yourself: the library computes the CRC with `image_crc16()`, and the version is stored in the image's last two bytes (major, then minor):

```cpp
#include "fader_app.h"

void setup() {
  // ...
  uint16_t version = (fader_app[fader_app_len - 2] << 8) | fader_app[fader_app_len - 1];
  fader.set_firmware_image(fader_app, fader_app_len, faderbuddy::image_crc16(fader_app, fader_app_len), version);
  fader.begin();
}
```

Check `firmware_update_status()` to see whether the fader needs the update before calling `update_firmware()`. The image is about 14 KB of the host's flash.

To install unreleased firmware, build the image yourself with [`firmware/tools/export_app_image.py`](firmware/tools/export_app_image.py) (with the PlatformIO environment activated) and use it the same way. See [ABOUT_I2C_BOOTLOADER.md](ABOUT_I2C_BOOTLOADER.md) for how updates work.

## Other Frameworks

Only `fader_buddy_arduino.h` includes a framework header, so the library also builds under ESP-IDF and natively. For another framework, implement two small interfaces from `fader_buddy_platform.h` in place of `WireTransport` and `ArduinoPlatform`:

- **Transport**: An I2C write, an I2C read, and a register read (write, repeated START, read) for one address.
- **Platform**: A millisecond clock, a short delay, and optionally logging.

## Troubleshooting

**Fader not detected:**
- Check I2C wiring (SDA, SCL, GND, Vio, Vmot)
- Verify the address passed to `WireTransport` matches your hardware configuration
- Pass `&Serial` to `ArduinoPlatform` and read the log: the library reports when the fader doesn't answer, and keeps re-probing in the background
- `is_incompatible()` returns true for firmware with a protocol older than v5. That firmware needs a one-time UPDI reflash (see [ABOUT_UPDATING_FIRMWARE.md](ABOUT_UPDATING_FIRMWARE.md))
- `is_bootloader_resident()` returns true for a fader sitting in its bootloader with no application. A firmware update recovers it

**Fader moves in wrong direction:**
- Call `set_invert(true)`

**on_manual_move fires too frequently:**
- Use `set_layer_value_change_min_interval()` to rate limit
- Example: `100` limits to 10 events per second

**Fader doesn't move to commanded position:**
- Run self-calibration: `run_self_calibration()`
- Check that the user isn't touching the fader, which ignores remote moves
- Check that the fader isn't in an error state (`get_last_state().mode == MODE_ERROR`; power cycle if needed)

## Additional Resources

- **Library internals:** See [hostLib/README.md](hostLib/README.md) for the library's layers (`FaderBuddyDevice` for raw register access, `FirmwareUpdater` for the bootloader install sequence), development, and testing
- **Layer Architecture:** See [ABOUT_LAYERS.md](ABOUT_LAYERS.md) for detailed information about the layer system
- **I2C Protocol:** See [`firmware/src/shared/i2c_data.h`](firmware/src/shared/i2c_data.h) for low-level protocol details
- **Example:** See [hostLib/examples/basic](hostLib/examples/basic/main.cpp)
