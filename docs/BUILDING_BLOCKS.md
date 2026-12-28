# Building blocks: use only the part you need

[Polska wersja](BUILDING_BLOCKS_PL.md)

You do not have to take the whole project. If you are building something of your own, such as a
display, a logger or a repeater, you can take only the receiver and get ready, checked frames from it.
This page shows where to connect and which files belong together.

Just want your meters in Home Assistant? You do not need this page, the [quick start](QUICKSTART.md)
is enough.

## Which way to choose

| You want | Take | What you maintain |
|---|---|---|
| your own code for every frame, in YAML | `repeater: true` + `on_frame` | your lambda |
| your own ESPHome component | `wmbus_radio` + `add_frame_handler()` | your component |
| one piece of code in another project | the files listed [below](#3-take-single-files) | your copy, including later fixes |

Take the first way that is enough. In the first two, `wmbus_radio` stays untouched, so you get fixes to
the radio code by changing the version number. With copied files you have to move every fix yourself.

## 1. Receiver only, in YAML

`repeater: true` switches MQTT off, and the YAML then needs no `mqtt:`, `wifi:` or `api:`. Every correct
frame goes to `on_frame`:

```yaml
wmbus_radio:
  # ... radio_type and pins of your board ...
  listen_mode: t1
  repeater: true
  on_frame:
    - then:
        - lambda: |-
            ESP_LOGI("receiver", "rssi:%d dBm hex:%s", (int) frame->rssi(), frame->as_hex().c_str());
```

Complete file for the XIAO ESP32-S3 + Wio-SX1262:
[`receiver_only_xiao_s3.yaml`](../examples/receiver-only/receiver_only_xiao_s3.yaml). It prints every
frame in the USB log. For another board, copy `spi:` and the radio options from
[its example](../examples/README.md); the rest stays the same.

Want both MQTT and your own code? Leave out `repeater: true` and keep `mqtt:`. `on_frame` works then too.

A larger project built this way is the [ESP-NOW repeater](../examples/repeater-espnow/README.md): it takes
frames from `on_frame` and sends them to a second board.

## 2. Your own ESPHome component

`on_frame` uses a public method that your component can call too:

```cpp
#include "esphome/components/wmbus_radio/component.h"

void MyComponent::setup() {
  this->radio_->add_frame_handler([this](wmbus_radio::Frame *frame) {
    this->handle(frame->data(), frame->rssi());
  });
}
```

`radio_` is a pointer to `wmbus_radio::Radio`. In your component's Python file, get it with
`cv.use_id(wmbus_radio.RadioComponent)`. Without MQTT, set `repeater: true` in the YAML here as well.

## What you get in a frame

- Only frames with a correct checksum (CRC). Damaged ones do not reach you.
- The checksums and the radio coding are **already removed**. The data starts with the length byte
  (L-field). To send the frame by radio again, you have to add both back.
- The data is not decrypted, and the meter reading is not decoded. That is the job of, for example,
  `wmbusmeters`.
- The same frame can come twice, for example when a repeater nearby sends it again. The component does
  not remove such copies.
- The `frame` pointer is valid only until your code returns. Need the data later? Copy it.
- Your code runs in the main ESPHome loop. Do not wait in it for long: put the data in a queue and send
  it later.

All methods of `frame`: [`on_frame` automation](ON_FRAME.md#frame-object-methods).

## 3. Take single files

All files are in [`components/wmbus_radio/`](../components/wmbus_radio/).

| Block | Files | Also needs |
|---|---|---|
| checksums | `dll_crc.h` | nothing, plain C++ |
| T1 decoding (3-of-6) | `decode3of6.cpp`, `decode3of6.h` | small ESPHome helpers |
| raw bytes from the radio → checked frame | `packet.cpp`, `packet.h`, `link_mode.h` + the two blocks above | small ESPHome helpers |
| one radio chip | `transceiver_<chip>.cpp`, `transceiver_<chip>.h` + the shared files below | ESPHome (SPI, pins) and FreeRTOS |

Files shared by all the radio chips: `transceiver.cpp`, `transceiver.h`, `runtime_settings.cpp`,
`runtime_settings.h`, `log_lang.h`, `spectrum.h`, `frame_length.h`, `decode3of6.cpp`, `decode3of6.h`.
CC1101 also needs `cc1101_rx_control.h`. LR1121 is compiled only with the flag `USE_WMBUS_RADIO_LR1121`.

Good to know:

- **Take the `.cpp` and the `.h` of a chip from the same version.** They change together.
- **A radio driver does not receive by itself.** The reading of frames, in a separate task, is in
  `component.cpp`. That file also holds diagnostics and statistics, so it is the hardest one to separate.
  If you need reception, way 1 or 2 is less work.
- There is no transmitting in this component. It is a receiver on purpose.
- The first three blocks also compile on a computer, without a board. The ready commands are in the
  [CI file](../.github/workflows/ci.yml), and the replacements for the ESPHome helpers in
  [`tests/host`](../tests/host/).

## Use a fixed version

`@main` changes with every release. In your own project, give a version number and raise it when you have
read the [release notes](RELEASE_NOTES.md):

```yaml
external_components:
  - source: github://Kustonium/esphome-wmbus-bridge-rawonly@1.46
    components: [wmbus_radio]
```

`on_frame`, `repeater: true` and `add_frame_handler()` are the places meant for your code. Other classes
and files may change between versions.

## License

The code is under GPL-3.0-or-later. If you publish a project with it, in source or as ready firmware, it has
to be available under the GPL too, with its source code and the copyright notices kept. Details:
[attribution and license](ATTRIBUTION.md).
