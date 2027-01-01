# Studio 360° Modular Turntable — ESP32 Firmware (v3.2)

Open-source ESP32 firmware and 1-click browser installer for the **Studio 360° Modular Turntable** by **Matteol79**.

## 1-Click Browser Install (No Arduino IDE needed)

Open the GitHub Pages installer in **Google Chrome**, **Microsoft Edge**, or **Opera**:
> https://matteol79.github.io/studio360-turntable/

Connect your **ESP32 30-pin (ESP32 Dev Module)** via USB-C and click **Install Firmware v3.2**.

---

## Hardware & Wiring (6 Dupont F-F Wires, 0 Soldering)

| Signal | ESP32 30-pin | ULN2003 |
|---|---|---|
| Motor 1 | `D14` | `IN1` |
| Motor 2 | `D27` | `IN2` |
| Motor 3 | `D26` | `IN3` |
| Motor 4 | `D25` | `IN4` |
| Power +5V | `VIN` | `+` |
| Ground | `GND` | `-` |

- **Motor**: `28BYJ-48` 5V + `ULN2003` driver
- **Power**: standard `5V 1A/2A` USB-C phone charger or power bank
- **Default gear ratio**: `3:1` herringbone (`54T / 18T`), `12287` steps/rev (adjustable in Web App → Setup)

---

## First Connection

1. Power on the ESP32 via USB-C.
2. Connect your phone to Wi-Fi **`Piattaforma360`** (password: `12345678`).
3. Open `http://192.168.4.1`.
4. *(Optional)* In **Setup → Home Wi-Fi (2.4 GHz)**, connect it to your home router to access it at `http://piattaforma360.local` (or its local IP). Away from home it automatically reopens the `Piattaforma360` hotspot.
5. *(Optional)* Pair Bluetooth **`Piattaforma360 Cam`** on iPhone or Android for automatic 360° photos and Video/Pendulum REC start/stop.

---

## Manual Compilation (Arduino IDE)

Source file: [`firmware/piattaforma_360.ino`](firmware/piattaforma_360.ino)

- **Board**: `ESP32 Dev Module`
- **Partition Scheme**: `Huge APP (3MB No OTA/1MB SPIFFS)`
- **Library (1 only)**: `NimBLE-Arduino` by *h2zero* (`v2.x`)

---

## License

Open-source firmware by **Matteol79**. Free to use, share, and modify for your builds.
