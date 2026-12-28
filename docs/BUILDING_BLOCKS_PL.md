# Klocki: weź tylko tę część, której potrzebujesz

[English version](BUILDING_BLOCKS.md)

Nie musisz brać całego projektu. Jeśli budujesz coś swojego, na przykład wyświetlacz, rejestrator albo
przekaźnik, możesz wziąć sam odbiornik i dostawać z niego gotowe, sprawdzone ramki. Ta strona pokazuje,
gdzie się podłączyć i które pliki należą do siebie.

Chcesz po prostu mieć liczniki w Home Assistant? Ta strona nie jest Ci potrzebna, wystarczy
[szybki start](QUICKSTART_PL.md).

## Którą drogę wybrać

| Chcesz | Weź | Co utrzymujesz sam |
|---|---|---|
| własny kod dla każdej ramki, w YAML | `repeater: true` + `on_frame` | swoją lambdę |
| własny komponent ESPHome | `wmbus_radio` + `add_frame_handler()` | swój komponent |
| jeden kawałek kodu w innym projekcie | pliki wypisane [niżej](#3-pojedyncze-pliki) | swoją kopię, razem z późniejszymi poprawkami |

Wybierz pierwszą drogę, która wystarcza. W dwóch pierwszych `wmbus_radio` zostaje nietknięty, więc poprawki
kodu radia dostajesz, zmieniając numer wersji. Przy skopiowanych plikach każdą poprawkę przenosisz sam.

## 1. Sam odbiornik, w YAML

`repeater: true` wyłącza MQTT, a YAML nie potrzebuje wtedy `mqtt:`, `wifi:` ani `api:`. Każda poprawna
ramka trafia do `on_frame`:

```yaml
wmbus_radio:
  # ... radio_type i piny Twojej płytki ...
  listen_mode: t1
  repeater: true
  on_frame:
    - then:
        - lambda: |-
            ESP_LOGI("receiver", "rssi:%d dBm hex:%s", (int) frame->rssi(), frame->as_hex().c_str());
```

Cały plik dla XIAO ESP32-S3 + Wio-SX1262:
[`receiver_only_xiao_s3.yaml`](../examples/receiver-only/receiver_only_xiao_s3.yaml). Wypisuje każdą ramkę
w logu USB. Dla innej płytki skopiuj `spi:` i opcje radia z [jej przykładu](../examples/README_PL.md);
reszta zostaje bez zmian.

Chcesz i MQTT, i własny kod? Pomiń `repeater: true` i zostaw `mqtt:`. `on_frame` wtedy też działa.

Większy projekt zbudowany w ten sposób to [przedłużacz ESP-NOW](../examples/repeater-espnow/README_PL.md):
bierze ramki z `on_frame` i wysyła je do drugiej płytki.

## 2. Własny komponent ESPHome

`on_frame` korzysta z publicznej metody, którą może wywołać także Twój komponent:

```cpp
#include "esphome/components/wmbus_radio/component.h"

void MyComponent::setup() {
  this->radio_->add_frame_handler([this](wmbus_radio::Frame *frame) {
    this->handle(frame->data(), frame->rssi());
  });
}
```

`radio_` to wskaźnik na `wmbus_radio::Radio`. W pliku Pythona swojego komponentu pobierzesz go przez
`cv.use_id(wmbus_radio.RadioComponent)`. Bez MQTT tu też ustaw w YAML `repeater: true`.

## Co dostajesz w ramce

- Tylko ramki z poprawną sumą kontrolną (CRC). Uszkodzone do Ciebie nie docierają.
- Sumy kontrolne i kodowanie radiowe są **już usunięte**. Dane zaczynają się od bajtu długości (pole L).
  Żeby wysłać ramkę ponownie przez radio, trzeba dodać jedno i drugie.
- Dane nie są odszyfrowane, a wskazanie licznika nie jest odczytane. To robi na przykład `wmbusmeters`.
- Ta sama ramka może przyjść dwa razy, na przykład gdy powtórzy ją pobliski przekaźnik. Komponent nie
  usuwa takich kopii.
- Wskaźnik `frame` jest ważny tylko do końca Twojego kodu. Potrzebujesz danych później? Skopiuj je.
- Twój kod działa w głównej pętli ESPHome. Nie czekaj w nim długo: odłóż dane do kolejki i wyślij je
  później.

Wszystkie metody `frame`: [automatyzacja `on_frame`](ON_FRAME_PL.md#metody-obiektu-frame).

## 3. Pojedyncze pliki

Wszystkie pliki są w [`components/wmbus_radio/`](../components/wmbus_radio/).

| Klocek | Pliki | Czego jeszcze potrzebuje |
|---|---|---|
| sumy kontrolne | `dll_crc.h` | niczego, czysty C++ |
| dekodowanie T1 (3-of-6) | `decode3of6.cpp`, `decode3of6.h` | drobnych funkcji ESPHome |
| surowe bajty z radia → sprawdzona ramka | `packet.cpp`, `packet.h`, `link_mode.h` + dwa klocki powyżej | drobnych funkcji ESPHome |
| jeden układ radiowy | `transceiver_<układ>.cpp`, `transceiver_<układ>.h` + pliki wspólne poniżej | ESPHome (SPI, piny) i FreeRTOS |

Pliki wspólne dla wszystkich układów radiowych: `transceiver.cpp`, `transceiver.h`, `runtime_settings.cpp`,
`runtime_settings.h`, `log_lang.h`, `spectrum.h`, `frame_length.h`, `decode3of6.cpp`, `decode3of6.h`.
CC1101 potrzebuje też `cc1101_rx_control.h`. LR1121 kompiluje się tylko z flagą `USE_WMBUS_RADIO_LR1121`.

Warto wiedzieć:

- **Pliki `.cpp` i `.h` danego układu bierz z tej samej wersji.** Zmieniają się razem.
- **Sam sterownik radia jeszcze niczego nie odbiera.** Czytanie ramek, w osobnym zadaniu, jest
  w `component.cpp`. W tym pliku są też diagnostyka i statystyki, więc najtrudniej go wydzielić.
  Jeśli potrzebujesz odbioru, droga 1 albo 2 to mniej pracy.
- Ten komponent nie nadaje. Celowo jest tylko odbiornikiem.
- Trzy pierwsze klocki kompilują się też na komputerze, bez płytki. Gotowe polecenia są
  w [pliku CI](../.github/workflows/ci.yml), a zamienniki funkcji ESPHome w [`tests/host`](../tests/host/).

## Używaj konkretnej wersji

`@main` zmienia się z każdym wydaniem. We własnym projekcie podaj numer wersji i podnoś go po przeczytaniu
[historii zmian](RELEASE_NOTES_PL.md):

```yaml
external_components:
  - source: github://Kustonium/esphome-wmbus-bridge-rawonly@1.46
    components: [wmbus_radio]
```

`on_frame`, `repeater: true` i `add_frame_handler()` to miejsca przeznaczone na Twój kod. Inne klasy i pliki
mogą się zmieniać między wersjami.

## Licencja

Kod jest na licencji GPL-3.0-or-later. Jeśli publikujesz projekt z tym kodem, jako źródła albo gotowy
firmware, musi on też być dostępny na GPL, razem z kodem źródłowym i zachowanymi informacjami o prawach
autorskich. Szczegóły: [atrybucja i licencja](ATTRIBUTION_PL.md).
