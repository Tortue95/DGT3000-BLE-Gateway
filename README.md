# DGT3000 BLE Gateway

**More informations and tutorial here:  [https://dgt3000-gw.tednet.fr/](https://dgt3000-gw.tednet.fr/)**

If you are unable to build the gateway yourself, I occasionally offer functional units on eBay.  
You can check availability on my profile: https://www.ebay.fr/usr/tortue95

## Presentation

This project implements a Bluetooth Low Energy (BLE) gateway for the DGT3000 chess clock, built for the ESP32 platform. It acts as a bridge, allowing a BLE client (such as a mobile/pc application) to communicate with and control a DGT3000 clock using a simple, JSON-based protocol.

This gateway handles the complex dual-I2C communication required by the clock and exposes a clean, modern BLE interface.

## Features

-   **BLE Service**: Exposes a standard GATT service for controlling the clock.
-   **JSON-Based Protocol**: Simple and extensible command/response protocol.
-   **Asynchronous Event Notifications**: Receive real-time updates for button presses, lever moves, and time changes.
-   **Dual-Core Architecture**: Utilizes FreeRTOS tasks to separate BLE communication (Core 1) from the time-sensitive I2C communication (Core 0) for robust performance.
-   **Status and Diagnostics**: Provides a status characteristic to monitor the gateway's health, including connection states, memory usage, and more.
-   **Auto-Recovery**: Includes logic to automatically attempt reconnection with the DGT clock if the connection is lost.
-   **Status LED**: Provides visual feedback on the operational state using the built-in NeoPixel on the ESP32-S3-Zero. It also supports an optional external LED on GPIO 11 (by default) for more flexible integration.

## Hardware Requirements

-   **ESP32-S3-Zero** (or a compatible ESP32 board).
-   **DGT3000 Chess Clock**.
-   Wiring to connect the ESP32 to the DGT3000's I2C port (jack).


## Firmware Upload

To upload the firmware to your ESP32-S3-Zero, please use the following web flasher tool:

[https://dgt3000-gw.tednet.fr/flasher/](https://dgt3000-gw.tednet.fr/flasher/)

Follow the on-screen instructions on the website to flash the firmware onto your device.

### Building and Flashing from Source

To install the firmware from this repository instead (for example to try a version that is not on the web flasher yet), build and upload it with [PlatformIO](https://platformio.org/).

1.  **Install the tools**: install [Python 3](https://www.python.org/downloads/) and [Git](https://git-scm.com/downloads), then install PlatformIO Core:
    ```
    python -m pip install -U platformio
    ```
    You can also use the PlatformIO extension for Visual Studio Code instead of the command line.
2.  **Get the code**:
    ```
    git clone https://github.com/Tortue95/DGT3000-BLE-Gateway.git
    cd DGT3000-BLE-Gateway
    ```
3.  **Connect the ESP32-S3** to your computer with a USB cable that carries data (not a charge-only cable). It is safest to unplug the gateway from the clock while flashing.
4.  **Build and upload**:
    ```
    python -m platformio run -t upload
    ```
    The first build downloads the ESP32 toolchain and libraries, so it takes a few minutes. PlatformIO finds the board's serial port on its own; if you have several devices connected, add `--upload-port COM5` (Windows) or `--upload-port /dev/ttyACM0` (Linux/macOS) with your board's port.
5.  **Check that it runs** (optional): open the serial monitor to see the gateway's log, and press `Ctrl+C` to leave it:
    ```
    python -m platformio device monitor -b 115200
    ```

If the upload cannot connect to the board, put it in download mode: hold the **BOOT** button, press and release **RESET** (or plug in the USB cable while holding BOOT), release BOOT, and run the upload again. Press RESET once the upload is done to start the new firmware.

To update later, run `git pull` in the project folder and repeat step 4.

## Wiring Instructions

To connect your ESP32-S3-Zero to the DGT3000's jack, follow the wiring diagram below:

<img src="doc/Wire_Schemas.png" width="40%">

*   **ESP32 Pin 5 and 6 (SCL)** connects to the **SCL** line of the 3.5mm jack.
*   **ESP32 Pin 7 and 8 (SDA)** connects to the **SDA** line of the 3.5mm jack.
*   **ESP32 GND** connects to the **GND** of the 3.5mm jack.

Please ensure all connections are secure before powering on the devices.

## Connecting to the Clock

### Recommended: start with the clock off

1.  Make sure the DGT3000 is **switched off**.
2.  Power the gateway (USB). Its LED blinks orange while it looks for the clock.
3.  Plug the jack into the clock, leaving the clock off.
4.  The gateway switches the clock on and puts it in central control mode (mode 25) by itself. The LED turns blue, and green once your app connects over Bluetooth.

This way connects every time.

### If the clock is already on

You can also plug the jack into a clock that is switched on. The gateway briefly switches the clock off and on to take control cleanly, so **the clock's times are reset**.

Plugging into a running clock can occasionally jam it. The gateway detects this and the LED **blinks red very fast**. To fix it, switch the clock off with the jack still in and wait 5 seconds: the gateway switches the clock back on and connects normally.

### Status LED

| LED | Meaning |
|---|---|
| Fast blinking orange | Looking for the clock (jack unplugged or clock not answering yet) |
| Very fast blinking red | The clock is jammed after a hot plug-in: switch the clock off with the jack still in and wait 5 seconds; the gateway switches it back on and reconnects |
| Slow blinking blue | Clock connected, waiting for a Bluetooth client |
| Solid green | Clock and Bluetooth client connected |

## Testing the Gateway

This project includes a Python-based command-line client for testing and interaction, located in the `/test_client` directory.

## Displaying Firmware Version

To check the currently installed firmware and protocol version directly on the DGT3000 clock, follow these steps:

1.  Power on the gateway and ensure it is connected to the DGT3000 clock.
2.  Wait for the clock to display the `BT   WAIT` message, which indicates it is waiting for a Bluetooth client.
3.  Press the `+` (plus) button on the DGT3000 clock.
4.  The clock screen will briefly display the version information (e.g., `1.0-0.5beta`).

## Project Structure

-   `src/`: Contains the main implementation files for the different managers and the main application logic.
-   `include/`: Header files defining the classes, data structures, and constants.
-   `lib/`: Contains libraries, including the core `DGT3000` driver.
-   `doc/`: Project documentation, including the BLE protocol definition.
-   `test_client/`: A Python-based CLI for testing the gateway.
-   `platformio.ini`: The main configuration file for PlatformIO.

## Communication Protocol

All communication between a BLE client and this gateway is handled via a JSON-based protocol over BLE. For detailed information on the service UUIDs, characteristics, command formats, and event structures, please refer to the official protocol documentation:

**[Protocol Documentation](./doc/PROTOCOL.md)**

This document is the single source of truth for developing a client application to interact with this gateway.

## License

This project is licensed under the GNU General Public License v3.0. See the [LICENSE](https://www.gnu.org/licenses/gpl-3.0.html) file for details.

---

*This project was developed by Tortue, 2025.*

[![Buy Me A Coffee](https://media.giphy.com/media/GNBCVMv6XobnMUMYJG/giphy.gif)](https://buymeacoffee.com/tortue)
