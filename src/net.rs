//! Wi-Fi station management and device identity.

use core::cell::Cell;
use core::fmt::Write as _;

use embassy_futures::select::{Either, select};
use embassy_net::Runner;
use embassy_sync::blocking_mutex::{Mutex, raw::CriticalSectionRawMutex};
use embassy_time::Timer;
use esp_hal::peripherals::WIFI;
use esp_radio::wifi::{
    AuthenticationMethodConfig, Config, ControllerConfig, Interface, PowerSaveMode, WifiController,
    sta::StationConfig,
};
use heapless::String;
use log::{info, warn};

use crate::config;

/// Modem power save mode. `Minimum` keeps the radio off between DTIM beacons,
/// which roughly halves the radio's average current and so its self-heating
/// of the temperature sensor, at the cost of up to one DTIM period (typically
/// 100–300 ms) of extra request latency.
const POWER_SAVE: PowerSaveMode = PowerSaveMode::Minimum;

/// Name and network identity of this device, derived from the station MAC.
pub struct Identity {
    /// Human-readable name, e.g. `Qsen-07-A1B2C3`.
    pub name: String<32>,
    /// DHCP hostname, e.g. `qsen-07-a1b2c3`.
    pub hostname: String<32>,
    /// Wi-Fi station MAC address.
    pub mac: [u8; 6],
}

impl Identity {
    pub fn from_mac(mac: [u8; 6]) -> Self {
        let mut name = String::new();
        // Cannot fail: the prefix plus seven characters fits in 32 bytes.
        let _ = write!(
            name,
            "{}-{:02X}{:02X}{:02X}",
            config::DEVICE_NAME_PREFIX,
            mac[3],
            mac[4],
            mac[5]
        );

        let mut hostname = String::new();
        for c in name.chars() {
            let _ = hostname.push(c.to_ascii_lowercase());
        }

        Self {
            name,
            hostname,
            mac,
        }
    }
}

/// State of the Wi-Fi link, as reported by the API.
#[derive(Clone, Copy, Debug)]
pub struct LinkInfo {
    pub connected: bool,
    pub channel: Option<u8>,
    pub rssi_dbm: Option<i32>,
}

impl LinkInfo {
    const DISCONNECTED: Self = Self {
        connected: false,
        channel: None,
        rssi_dbm: None,
    };
}

/// Latest Wi-Fi link state, written by [`connection_task`].
pub struct Link(Mutex<CriticalSectionRawMutex, Cell<LinkInfo>>);

impl Link {
    const fn new() -> Self {
        Self(Mutex::new(Cell::new(LinkInfo::DISCONNECTED)))
    }

    pub fn get(&self) -> LinkInfo {
        self.0.lock(Cell::get)
    }

    fn set(&self, info: LinkInfo) {
        self.0.lock(|cell| cell.set(info));
    }
}

pub static LINK: Link = Link::new();

/// Configures the radio as a station for the network given at build time.
pub fn start_wifi(wifi: WIFI<'static>) -> (WifiController<'static>, Interface) {
    let authentication = if config::WIFI_PASSWORD.is_empty() {
        AuthenticationMethodConfig::Open
    } else {
        // In ESP-IDF this is the weakest mode accepted, so WPA2/WPA3
        // transition networks connect too.
        AuthenticationMethodConfig::Wpa2Personal(
            config::WIFI_PASSWORD
                .try_into()
                .expect("WIFI_PASSWORD is too long"),
        )
    };
    let station = StationConfig::default()
        .with_ssid(config::WIFI_SSID.try_into().expect("WIFI_SSID is too long"))
        .with_authentication(authentication);

    let mut controller = WifiController::new(
        wifi,
        ControllerConfig::default().with_initial_config(Config::Station(station)),
    )
    .expect("failed to start the Wi-Fi controller");
    if let Err(e) = controller.set_power_saving(POWER_SAVE) {
        warn!("[wifi] could not enable power saving: {e:?}");
    }

    (controller, Interface::station())
}

/// Keeps the station connected, reconnecting after drops, and tracks the
/// signal strength.
#[embassy_executor::task]
pub async fn connection_task(mut controller: WifiController<'static>) -> ! {
    loop {
        info!("[wifi] connecting to \"{}\"", config::WIFI_SSID);
        match controller.connect_async().await {
            Ok(connected) => {
                info!(
                    "[wifi] connected: channel {}, BSSID {:02x?}",
                    connected.channel, connected.bssid
                );
                LINK.set(LinkInfo {
                    connected: true,
                    channel: Some(connected.channel),
                    rssi_dbm: controller.rssi().ok(),
                });

                loop {
                    match select(
                        controller.wait_for_disconnect_async(),
                        Timer::after(config::RSSI_INTERVAL),
                    )
                    .await
                    {
                        Either::First(disconnected) => {
                            warn!("[wifi] disconnected: {disconnected:?}");
                            break;
                        }
                        Either::Second(()) => {
                            if !controller.is_connected() {
                                warn!("[wifi] link lost");
                                break;
                            }
                            let mut info = LINK.get();
                            info.rssi_dbm = controller.rssi().ok();
                            LINK.set(info);
                        }
                    }
                }
                LINK.set(LinkInfo::DISCONNECTED);
            }
            Err(e) => warn!("[wifi] connection failed: {e:?}"),
        }

        Timer::after(config::RECONNECT_DELAY).await;
    }
}

/// Drives the embassy-net stack.
#[embassy_executor::task]
pub async fn net_task(mut runner: Runner<'static, Interface>) -> ! {
    runner.run().await
}
