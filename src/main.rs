//! Wi-Fi firmware for the Qsen-07 environmental sensor.
//!
//! Joins the Wi-Fi network given at build time, obtains an address over DHCP
//! and serves the latest readings of the on-board sensors as JSON over HTTP.
//! See [`api`] for the endpoints.

#![no_std]
#![no_main]

mod api;
mod config;
mod net;
mod sensors;

use embassy_executor::Spawner;
use embassy_net::{DhcpConfig, StackResources};
use embassy_sync::mutex::Mutex;
use embassy_time::{Duration as EmbassyDuration, Timer};
use esp_hal::{
    clock::CpuClock,
    i2c::master::{Config as I2cConfig, I2c},
    peripherals::TIMG0,
    rng::Rng,
    time::{Duration, Rate},
    timer::timg::{MwdtStage, TimerGroup, Wdt},
};
use log::{error, info};
use {esp_alloc as _, esp_backtrace as _};

use crate::api::AppState;
use crate::net::Identity;
use crate::sensors::I2cBus;

esp_bootloader_esp_idf::esp_app_desc!();

/// Reset the chip if the watchdog is not fed for this long.
const WATCHDOG_TIMEOUT: Duration = Duration::from_secs(30);
/// Consider the sampler stalled if it has not finished a cycle for this long.
const SAMPLER_STALL_TIMEOUT: EmbassyDuration = EmbassyDuration::from_secs(60);

/// Sockets: one per HTTP connection plus one for DHCP.
const SOCKETS: usize = config::HTTP_CONNECTIONS + 1;

macro_rules! mk_static {
    ($t:ty, $val:expr) => {{
        static STATIC_CELL: static_cell::StaticCell<$t> = static_cell::StaticCell::new();
        STATIC_CELL.uninit().write($val)
    }};
}

#[esp_hal::main]
async fn main(spawner: Spawner) -> ! {
    // 80 MHz is plenty and keeps the chip, which sits next to the
    // temperature sensor, cooler.
    let peripherals = esp_hal::init(esp_hal::Config::default().with_cpu_clock(CpuClock::_80MHz));

    // The ESP32-C2 has no USB-Serial-JTAG; log on UART0 there.
    #[cfg(feature = "esp32c2")]
    esp_log::init_uart!(peripherals);
    #[cfg(not(feature = "esp32c2"))]
    esp_log::init_usb!(peripherals);

    esp_alloc::heap_allocator!(#[esp_hal::ram(reclaimed)] size: esp_bootloader_esp_idf::RECLAIMED_MEMORY_SIZE);
    esp_alloc::heap_allocator!(size: 48 * 1024);

    let timg0 = TimerGroup::new(peripherals.TIMG0);
    esp_rtos::start(timg0.timer0);

    let mut wdt = timg0.wdt;
    wdt.set_timeout(MwdtStage::Stage0, WATCHDOG_TIMEOUT);
    wdt.enable();
    spawner.spawn(watchdog_task(wdt).unwrap());

    // --- Wi-Fi and network stack ---
    let (controller, interface) = net::start_wifi(peripherals.WIFI);
    let identity = mk_static!(Identity, Identity::from_mac(interface.mac_address()));
    info!(
        "{} (firmware {}) starting",
        identity.name,
        env!("CARGO_PKG_VERSION")
    );

    let mut dhcp = DhcpConfig::default();
    dhcp.hostname = Some(identity.hostname.clone());

    let rng = Rng::new();
    let seed = (u64::from(rng.random()) << 32) | u64::from(rng.random());
    let (stack, runner) = embassy_net::new(
        interface,
        embassy_net::Config::dhcpv4(dhcp),
        mk_static!(StackResources<SOCKETS>, StackResources::new()),
        seed,
    );

    spawner.spawn(net::connection_task(controller).unwrap());
    spawner.spawn(net::net_task(runner).unwrap());

    // --- Sensors on I²C (SDA = IO6, SCL = IO7) ---
    let i2c = I2c::new(
        peripherals.I2C0,
        // The AGS10 supports at most 15 kHz.
        I2cConfig::default().with_frequency(Rate::from_khz(10)),
    )
    .expect("invalid I2C configuration")
    .with_sda(peripherals.GPIO6)
    .with_scl(peripherals.GPIO7)
    .into_async();
    let bus = mk_static!(I2cBus, Mutex::new(i2c));
    spawner.spawn(sensors::sampler_task(bus).unwrap());

    // --- REST API ---
    let state = AppState { stack, identity };
    for id in 0..config::HTTP_CONNECTIONS {
        spawner.spawn(api::web_task(id, state).unwrap());
    }

    // Report the address whenever DHCP (re)configures the interface.
    loop {
        stack.wait_config_up().await;
        if let Some(ip) = stack.config_v4() {
            info!(
                "Serving on http://{}:{}/ (hostname {})",
                ip.address.address(),
                config::HTTP_PORT,
                identity.hostname
            );
        }
        stack.wait_config_down().await;
        info!("Network down");
    }
}

/// Feeds the watchdog while the sampler keeps completing cycles, so a hung
/// sensor bus or a stalled executor resets the chip.
#[embassy_executor::task]
async fn watchdog_task(mut wdt: Wdt<TIMG0<'static>>) -> ! {
    loop {
        Timer::after_secs(5).await;
        if sensors::time_since_heartbeat() < SAMPLER_STALL_TIMEOUT {
            wdt.feed();
        } else {
            error!("Sampler stalled; waiting for the watchdog to reset the chip");
        }
    }
}
