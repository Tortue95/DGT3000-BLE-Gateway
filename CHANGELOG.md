# Changelog

All notable changes to this project will be documented in this file.

## [0.7beta] - 2026-12-14

### Fixed: connecting to the clock through the jack
- **Clock never detected after a failed first attempt**: each retry rebuilt the I2C drivers but kept the cached listen address, so the new I2C slave was never started and the clock's wake-up reply, time and button messages were lost. The drivers are now set up once, and the cached address is reset whenever the slave is recreated.
- **Plugging into a clock that is already on**: such a clock often ignores the wake-up, accepts central control anyway, and ends up half connected (arrows icon but no PC icon, display commands ignored). The gateway now always starts with the wake-up handshake; if it gets control without the clock's reply, it switches the clock off and wakes it again, which always connects cleanly.
- **Configuration ignored the clock's answer**: the ACK status byte is now checked, and the handshake follows the DGTPi driver: wake-up → mode 25 → (negative ACK) Set Central Control → retry.
- **Collisions with the clock's own traffic**: the gateway waits for both lines to be idle before sending, like the DGTPi driver, and retries a send the clock briefly NACKs.
- **Bus stuck when the jack is inserted**: inserting the jack briefly shorts the lines. The gateway now clocks the bus free, resets the ESP32's I2C peripherals (a plain driver restart does not clear their state), and waits for the contacts to settle before talking to the clock again.
- **Failed I2C restarts left the gateway stuck**: if the I2C listener or master fails to (re)start, the driver marks itself uninitialized and the next retry rebuilds both peripherals.
- **Lost ACKs**: the reply flags were cleared after sending, so a fast ACK could be thrown away. The receive callback now publishes the ACK command and status together in one atomic value.
- **Unplug not detected**: if the clock is silent for 3 s, the gateway probes it with a command that must be acknowledged. After 2 failed probes it reconnects, keeping the clock's times.
- **Driver log messages never appeared**: the DGT3000 driver now logs through the same logger as the rest of the firmware. Step-by-step connection traces are logged at debug level.

### Added
- **Jammed clock warning**: a hot plug-in can occasionally jam the clock so that it accepts data but never answers, and nothing sent over I2C clears it. The status LED now blinks red very fast in that state: switch the clock off with the jack still in and wait 5 seconds; the gateway switches the clock back on and reconnects on its own.

### Changed
- **A Bluetooth disconnect no longer ends the game**: the clock is no longer powered off and the gateway no longer reboots. The clock stays under central control with its times, and the client can reconnect. Commands queued by the old client are dropped, and stale events and responses are flushed when a new client connects.
- **Only the I2C task talks to the clock**: BLE connect/disconnect callbacks used to write to the clock and tear down its I2C drivers while the I2C task could be using them. They now only flag the change.
- `platformio.ini`: platform pinned to `espressif32@6.12.0` (Arduino core 2.0.17) and NimBLE to 1.4.x. With unpinned versions the project no longer compiles (Arduino 3.x removed `ledcSetup`).

## [0.6beta] - 2026-04-20

### ⚠️ Protocol Update
- **BLE Protocol Version 1.1**: Major update to the communication protocol required to fix an issue with clock initialization. Clients must be updated to support this version.

### Fixed
- **Clock Mode 0 Resets**: Fixed a critical bug where the clock times were reset to zero when starting (`run`) if the modes were set to 0. This was caused by the gateway overwriting clock values before synchronization was complete. The fix ensures internal states are updated immediately upon `set_time` or `set_and_run`.

### Changed
- **LED Visual Feedback**: The DGT3000 connection status LED now uses **fast blinking orange** (instead of blue) to clearly indicate the gateway is waiting for a clock connection.
- **Test Client**: Updated `dgt3000_ble_client.py` to support and enforce protocol version `1.1`.
- **Version Bumps**: Gateway app version moved to `0.6beta` and DGT3000 library to `1.0.1`.

### Added
- Created this `CHANGELOG.md` to track project evolution.
