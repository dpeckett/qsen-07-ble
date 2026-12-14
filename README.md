# Qsen-07 Wi-Fi

Wi-Fi firmware for the [Qsen-07](https://aliexpress.com/item/1005007922381128.html)
environmental sensor module. It joins your Wi-Fi network and serves the latest
readings as JSON over a small REST API.

| Sensor | Measures              |
|--------|-----------------------|
| AHT20  | temperature, humidity |
| BMP280 | air pressure          |
| SCD40  | CO₂                   |
| AGS10  | TVOC                  |
| BH1750 | illuminance           |

Built on [esp-hal](https://github.com/esp-rs/esp-hal) with esp-radio and
esp-rtos, [embassy-net](https://github.com/embassy-rs/embassy) and
[picoserve](https://github.com/sammhicks/picoserve). All sensor I/O is async on
a shared I²C bus.

## Build and flash

You need stable Rust 1.100 or later, the RISC-V target and
[espflash](https://github.com/esp-rs/espflash):

```shell
rustup target add riscv32imac-unknown-none-elf
cargo install espflash --locked
```

Connect the board with a USB-C cable, then build and flash with your network's
credentials:

```shell
WIFI_SSID="my-network" WIFI_PASSWORD="my-passphrase" cargo esp32c6
```

Leave `WIFI_PASSWORD` unset for an open network. The credentials are compiled
into the firmware, so rebuild to change them.

The serial monitor shows the address once DHCP completes:

```
INFO - Serving on http://192.168.1.23:80/ (hostname qsen-07-a1b2c3)
```

The device registers the hostname `qsen-07-xxxxxx` (the last six hex digits
of its MAC) with DHCP, so many routers also resolve it by name.

## REST API

All responses are JSON. Values are `null` when a sensor did not answer in the
last cycle. Sensors are sampled every 10 seconds.

| Method | Path                              | Returns                                   |
|--------|-----------------------------------|-------------------------------------------|
| GET    | `/`                               | Device name and list of endpoints         |
| GET    | `/api/v1/measurements`            | Latest reading of every sensor            |
| GET    | `/api/v1/measurements/{quantity}` | One quantity, with its unit               |
| GET    | `/api/v1/device`                  | Name, firmware, uptime and Wi-Fi status   |

`{quantity}` is one of `temperature`, `humidity`, `co2`, `tvoc`, `pressure` or
`illuminance`.

```shell
$ curl http://qsen-07-a1b2c3/api/v1/measurements
{"sampled_at_ms":120000,"age_ms":2345,"temperature_c":22.13,"relative_humidity_pct":41.23,"co2_ppm":612,"tvoc_ppb":35,"pressure_pa":100523.4,"illuminance_lux":812.46}

$ curl http://qsen-07-a1b2c3/api/v1/measurements/co2
{"quantity":"co2","value":612,"unit":"ppm","sampled_at_ms":120000,"age_ms":2345}

$ curl http://qsen-07-a1b2c3/api/v1/device
{"name":"Qsen-07-A1B2C3","hostname":"qsen-07-a1b2c3","firmware_version":"0.2.0","uptime_ms":3600123,"sample_interval_ms":10000,"calibration":{"temperature_offset_c":-3.7,"humidity_offset_pct":-7.3},"network":{"ssid":"my-network","mac":"58:e6:c5:a1:b2:c3","connected":true,"channel":6,"rssi_dbm":-54,"ipv4":"192.168.1.23","prefix_length":24,"gateway":"192.168.1.1"}}
```

`sampled_at_ms` and `uptime_ms` count from boot; `age_ms` is how old the
reading is. The measurement endpoints answer `503 Service Unavailable` until
the first sample is taken, and `/api/v1/measurements/{quantity}` also does so
while that quantity's sensor is not responding. Unknown paths give `404`, other
methods `405`.

### Home Assistant

```yaml
rest:
  - resource: http://qsen-07-a1b2c3/api/v1/measurements
    scan_interval: 30
    sensor:
      - name: Qsen-07 temperature
        value_template: "{{ value_json.temperature_c }}"
        device_class: temperature
        unit_of_measurement: "°C"
      - name: Qsen-07 CO2
        value_template: "{{ value_json.co2_ppm }}"
        device_class: carbon_dioxide
        unit_of_measurement: ppm
```

## Behaviour

* **Startup.** The AGS10 needs about two minutes to pre-heat; `tvoc_ppb` stays
  `null` until it reports valid data.
* **Faults.** A sensor that fails to start or stops answering is reported as
  `null` and re-initialised on the next cycle; the other sensors keep working.
* **CO₂ compensation.** The BMP280's pressure is passed to the SCD40, which
  uses it to correct its CO₂ reading.
* **Wi-Fi.** The device reconnects automatically after the access point drops
  out. Modem power saving is on, which can add up to one beacon interval
  (typically 100–300 ms) to response times.
* **Watchdog.** The chip resets if the sampler stops completing cycles for
  for about a minute and a half.

## Configuration

Build-time settings (port, sample interval, light correction and so on) live
in [`src/config.rs`](src/config.rs).

Other chips: `cargo esp32c3` and `cargo esp32c2` build for those chips with the
sensors on GPIO6 (SDA) and GPIO7 (SCL). The ESP32-C2 logs on UART0 instead of
USB.

## Project layout

* `src/` – the firmware: Wi-Fi (`net.rs`), sensor sampling (`sensors.rs`) and
  the REST API (`api.rs`).
* `drivers/` – async drivers for the AGS10, AHT20, BH1750 and BMP280 (the
  SCD40 uses the `scd4x` crate). Run their unit tests on your computer with
  `cargo test-drivers`.

## Issues

* The AHT20 reads high: about +3.7 °C and +7 %RH on the reference unit with
  Wi-Fi running (+3 °C under BLE). The temperature error is self-heating inside
  the enclosure; the humidity error is not explained by heat alone, since a
  warmer sensor would read *lower* humidity. Both are corrected with fixed
  offsets (`TEMPERATURE_OFFSET_C` and `HUMIDITY_OFFSET_PCT` in
  [`src/config.rs`](src/config.rs)), which are only exact near the conditions
  they were measured at. Calibrate your own unit against a reference after
  30+ minutes of running: the `[raw]` log line shows the uncorrected AHT20
  values alongside the BMP280's and SCD40's own temperature and humidity.
  `/api/v1/device` reports the offsets in use.
* Light sensor readings have to compensate for the enclosure's transparent cover
  (blocks 80% of incoming light).
