//! Build-time configuration.

use embassy_time::Duration;

/// Name of the Wi-Fi network to join, taken from `WIFI_SSID` at build time.
pub const WIFI_SSID: &str = env!(
    "WIFI_SSID",
    "set WIFI_SSID (and WIFI_PASSWORD) when building, e.g. `WIFI_SSID=home WIFI_PASSWORD=secret cargo esp32c6`"
);

/// Wi-Fi passphrase, taken from `WIFI_PASSWORD` at build time. Leave it unset
/// or empty for an open network.
pub const WIFI_PASSWORD: &str = match option_env!("WIFI_PASSWORD") {
    Some(password) => password,
    None => "",
};

/// TCP port the REST API listens on.
pub const HTTP_PORT: u16 = 80;

/// Number of HTTP connections served concurrently.
pub const HTTP_CONNECTIONS: usize = 4;

/// How often all sensors are sampled. The SCD40 produces a new CO₂ value
/// every 5 s and the AGS10 must not be read more than once every 1.5 s.
pub const SAMPLE_INTERVAL: Duration = Duration::from_secs(10);

/// How often the Wi-Fi signal strength is refreshed while connected.
pub const RSSI_INTERVAL: Duration = Duration::from_secs(30);

/// Delay between reconnection attempts after losing the access point.
pub const RECONNECT_DELAY: Duration = Duration::from_secs(5);

/// Prefix of the device name; the last three bytes of the MAC are appended.
pub const DEVICE_NAME_PREFIX: &str = "Qsen-07";

/// Added to the AHT20's temperature reading. The sensor shares the
/// enclosure with the ESP32-C6 and its Wi-Fi radio, which warm it. Set by
/// comparing with a reference thermometer after the board has run for at
/// least 30 minutes; the `[raw]` log line shows the uncorrected value.
pub const TEMPERATURE_OFFSET_C: f32 = -3.7;

/// Added to the AHT20's relative humidity reading, set the same way against
/// a reference hygrometer. The result is clamped to 0–100 %.
pub const HUMIDITY_OFFSET_PCT: f32 = -7.3;

/// Fraction of ambient light that reaches the BH1750 through the enclosure's
/// cover (~20 %).
pub const LIGHT_TRANSMISSION_FACTOR: f32 = 0.2;
