# Quick start: meters in Home Assistant in 15 minutes

[Wersja polska](QUICKSTART_PL.md)

Who this is for: you run Home Assistant OS (or Supervised), have a few meters at home and one radio
board. You do not need to know driver names or field names, or write YAML from scratch.

```text
meter -> ESP board (receives) -> MQTT -> HA add-on (decodes) -> Home Assistant entities
```

The board only receives. Drivers, AES keys and entities live in the add-on — adding a meter or
changing a key is a click, with no firmware reflash.

## What you need

- Home Assistant OS with the **ESPHome** add-on,
- one of the boards below,
- your meter numbers, or at least their readings from the display,
- AES keys from your utility, if your meters encrypt.

| Board | Chip | Example YAML (paste the `*_clean.yaml` file) |
|---|---|---|
| **XIAO ESP32-S3 + Wio-SX1262** (recommended to start) | SX1262 | [`examples/SX1262/XIAO ESP32 S3/xiao_esp32_s3_clean.yaml`](../examples/SX1262/XIAO%20ESP32%20S3/xiao_esp32_s3_clean.yaml) |
| Heltec WiFi LoRa 32 V4 | SX1262 | [`examples/SX1262/Heltec V4/SX1262_Heltec_V4_clean.yaml`](../examples/SX1262/Heltec%20V4/SX1262_Heltec_V4_clean.yaml) |
| Heltec WiFi LoRa 32 V4-R8 | SX1262 | [`examples/SX1262/Heltec V4-R8/SX1262_Heltec_V4R8_clean.yaml`](../examples/SX1262/Heltec%20V4-R8/SX1262_Heltec_V4R8_clean.yaml) |
| Heltec WiFi LoRa 32 V3 | SX1262 | [`examples/SX1262/Heltec V3/SX1262_Heltec_V3_clean.yaml`](../examples/SX1262/Heltec%20V3/SX1262_Heltec_V3_clean.yaml) |
| Heltec V2 / LilyGO T3 | SX1276 | [`examples/SX1276/`](../examples/SX1276/) (board folder → `*_clean.yaml`) |
| ESP32 + CC1101 module (experimental, see below) | CC1101 | [`examples/CC1101/CC1101_clean.yaml`](../examples/CC1101/CC1101_clean.yaml) |

Pins, RF switches and module power are already set in the examples. Do not copy them from another
board — a Heltec V4 is not a V3.

### CC1101: cheap, works, experimental

No CC1101? Skip this section and go to [step 1](#1-mqtt-broker).

A CC1101 module on any ESP32 works with this project, and the rest of this guide is the same for it.
Know three things before you buy or wire one:

1. **Buy the 868 MHz version.** Many cheap CC1101 modules are built for 433 MHz - the chip tunes to
   868 MHz, but their antenna and matching parts do not, and the board ends up nearly deaf. Look
   for "868 MHz" on the module itself, not only in the listing title.
2. **Wire both GDO0 and GDO2**, plus SPI and CS, at 3.3 V. The example uses an ESP32-C3:

   | CC1101 | ESP32-C3 (example) |
   |---|---|
   | SCK | GPIO5 |
   | MOSI (SI) | GPIO6 |
   | MISO (SO) | GPIO7 |
   | CSN | GPIO4 |
   | GDO0 | GPIO3 |
   | GDO2 | GPIO2 |
   | VCC / GND | 3.3 V / GND |

   Other ESP32 variants should work with the pins changed in the YAML, but only the ESP32-C3 build
   is checked in CI. Give the module a solid 3.3 V: a module running at 2.93 V lost most of its
   register writes until the driver learned to retry them.
3. **The driver has to be enabled explicitly** with `cc1101_allow_experimental: true` (already in
   the example). It is experimental because it has not been measured on this project's bench: the
   hardware evidence so far comes from users' logs. A register-write problem found that way has
   been fixed.

What to expect: users run it on **T1**, but there is no benchmark of the CC1101 against the other
radios here, so there are no numbers to promise. It is the slowest of the four radios at reading
frames (1800 µs FIFO deadline against 1000 µs on the SX1276), which matters most with many fast
meters, and S1 on CC1101 is experimental and not measured yet. A report with your results
in Discussions helps more than anything else. If you are buying new
hardware anyway, see [`CHIP_SELECTION.md`](CHIP_SELECTION.md) first; if you already have a CC1101,
use it.

## 1. MQTT broker

Skip this if Home Assistant already has MQTT. To check: **Settings → Devices & services** lists an **MQTT** integration.

1. **Settings → Add-ons → Add-on store → Mosquitto broker** → Install → Start.
2. **Settings → Devices & services** → the **MQTT** integration is discovered → Configure.
3. Create a regular HA user (e.g. `mqtt`) — the board logs in with it.

## 2. wMBus MQTT Bridge add-on

[![Add repository to my Home Assistant](https://my.home-assistant.io/badges/supervisor_add_addon_repository.svg)](https://my.home-assistant.io/redirect/supervisor_add_addon_repository/?repository_url=https%3A%2F%2Fgithub.com%2FKustonium%2Fhomeassistant-wmbus-mqtt-bridge)

1. Click the button above (or add `https://github.com/Kustonium/homeassistant-wmbus-mqtt-bridge` manually).
2. Install **wMBus MQTT Bridge** → Start. Leave the meter list empty.

The add-on finds the Mosquitto broker by itself.

## 3. The board

1. In ESPHome: **+ New device** → paste the `*_clean.yaml` example for your board.
2. In **Secrets** (top right in ESPHome) add these lines; keep any that are already there:

   ```yaml
   wifi_ssid: "your_network"
   wifi_password: "wifi_password"
   mqtt_broker: "192.168.1.10"   # Home Assistant IP address
   mqtt_user: "mqtt"             # the user from step 1
   mqtt_password: "mqtt_password"
   ```

3. **Install** — over USB the first time: plug the board into the computer where Home Assistant is
   open in Chrome or Edge. Wirelessly afterwards.
4. Open the board log with the **LOGS** button next to the board in ESPHome. It should show
   `Have data ... id:XXXXXXXX` lines. Those are received meters: yours, and your neighbours' if
   their meters are in range. How long to wait depends on where you live. In a block of flats they
   usually appear within a minute, because many meters are in range. In a detached house your own
   meter may be the only one in range, and some meters send rarely or go quiet at night, so the
   first line can take tens of minutes or even a few hours.

## 4. Add your meters

1. In the add-on: **OPEN WEB UI** → **Received / Search** view.
2. You will see the meters in range with a suggested driver and — for unencrypted ones — the
   current value.
3. In a block of flats you will hear dozens of other meters. Type your meter's display reading into
   **Filter by value**, for example `123.45` — the reading, not the meter number. Only matching ones stay.
4. **Add meter** → confirm the driver → enter the AES key if the meter encrypts. A meter encrypts if
   it shows up in the list without a value. The key comes from whoever installed or bills the meter:
   the housing cooperative, the building manager, the water or heat utility.
5. Repeat for each meter.

Entities appear in Home Assistant by themselves (MQTT Discovery), with every field the driver
provides.

## Not working?

| Symptom | Check |
|---|---|
| No `Have data` in the board log | the right example for your board, antenna attached, board not next to the router |
| Board receives, add-on sees nothing | MQTT details in Secrets, broker running, board connected to MQTT |
| A C1 meter (e.g. some Techem) never shows up | in the board YAML change `listen_mode: t1` to `listen_mode: both` and **Install** again |
| Meter visible but no value | the meter encrypts — you need the AES key from your utility |
| A long telegram (three-phase electricity meter) never decodes | `long_gfsk_packets: true` on SX1262 — only then, it costs sensitivity |

More: [`START_HERE.md`](START_HERE.md) (full path and RF diagnostics),
[`TROUBLESHOOTING.md`](TROUBLESHOOTING.md), the
[add-on documentation](https://github.com/Kustonium/homeassistant-wmbus-mqtt-bridge).

Home Assistant in Docker (no add-ons): the board works the same, but you run `wmbusmeters`
yourself — see the add-on README, Docker section.
