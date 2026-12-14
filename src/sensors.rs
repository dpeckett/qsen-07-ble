//! Periodic sampling of all on-board sensors over a shared async I²C bus.
//!
//! | Sensor | Quantity                     | Address |
//! |--------|------------------------------|---------|
//! | AHT20  | temperature, humidity        | 0x38    |
//! | BMP280 | pressure                     | 0x77    |
//! | SCD40  | CO₂                          | 0x62    |
//! | AGS10  | TVOC                         | 0x1A    |
//! | BH1750 | illuminance                  | 0x23    |
//!
//! A sensor that fails to initialise or to respond is reported as missing
//! (`null` in the API) and retried on the next cycle, so one bad sensor never
//! takes the others down.

use core::cell::Cell;
use core::fmt;

use embassy_embedded_hal::shared_bus::asynch::i2c::I2cDevice;
use embassy_sync::blocking_mutex::{self, raw::CriticalSectionRawMutex};
use embassy_sync::mutex::Mutex;
use embassy_time::{Delay, Duration, Instant, Ticker, Timer};
use esp_hal::{Async, i2c::master::I2c};
use libm::roundf;
use log::{info, warn};
use qsen_drivers::{
    ags10::{self, Ags10},
    aht20::Aht20,
    bh1750::{Bh1750, Resolution},
    bmp280::{self, Bmp280},
};
use scd4x::Scd4xAsync;

use crate::config;

/// The I²C bus shared by all sensors.
pub type I2cBus = Mutex<CriticalSectionRawMutex, I2c<'static, Async>>;
type BusDevice = I2cDevice<'static, CriticalSectionRawMutex, I2c<'static, Async>>;

/// One reading of every sensor. `None` means the sensor did not deliver a
/// valid value in that cycle.
#[derive(Clone, Copy, Debug)]
pub struct Measurements {
    pub sampled_at: Instant,
    pub temperature_c: Option<f32>,
    pub relative_humidity_pct: Option<f32>,
    pub co2_ppm: Option<u16>,
    pub tvoc_ppb: Option<u32>,
    pub pressure_pa: Option<f32>,
    pub illuminance_lux: Option<f32>,
}

impl Measurements {
    fn empty(sampled_at: Instant) -> Self {
        Self {
            sampled_at,
            temperature_c: None,
            relative_humidity_pct: None,
            co2_ppm: None,
            tvoc_ppb: None,
            pressure_pa: None,
            illuminance_lux: None,
        }
    }
}

/// The most recent [`Measurements`], shared between the sampler and the API.
pub struct Latest(blocking_mutex::Mutex<CriticalSectionRawMutex, Cell<Option<Measurements>>>);

impl Latest {
    const fn new() -> Self {
        Self(blocking_mutex::Mutex::new(Cell::new(None)))
    }

    pub fn get(&self) -> Option<Measurements> {
        self.0.lock(Cell::get)
    }

    fn set(&self, measurements: Measurements) {
        self.0.lock(|cell| cell.set(Some(measurements)));
    }
}

pub static LATEST: Latest = Latest::new();

/// The time of the sampler's last completed cycle, for the watchdog.
static HEARTBEAT: blocking_mutex::Mutex<CriticalSectionRawMutex, Cell<Instant>> =
    blocking_mutex::Mutex::new(Cell::new(Instant::from_ticks(0)));

/// How long ago the sampler last completed a cycle.
pub fn time_since_heartbeat() -> Duration {
    Instant::now().saturating_duration_since(HEARTBEAT.lock(Cell::get))
}

#[embassy_executor::task]
pub async fn sampler_task(bus: &'static I2cBus) -> ! {
    // The SCD40 needs up to 1 s after power-up before it accepts commands;
    // the other sensors are ready well before that.
    Timer::after_secs(1).await;

    let mut aht20 = Aht20::new(I2cDevice::new(bus), Delay);
    let mut aht20_ready = false;
    let mut bmp280 = Bmp280::new(I2cDevice::new(bus), Delay, bmp280::ADDRESS_SECONDARY);
    let mut bmp280_ready = false;
    let mut scd40 = Scd4xAsync::new(I2cDevice::new(bus), Delay);
    let mut scd40_running = false;
    let mut scd40_pressure_hpa: Option<u16> = None;
    let mut ags10 = Ags10::new(I2cDevice::new(bus), Delay);
    let mut bh1750 = Bh1750::new(I2cDevice::new(bus), Delay);

    let mut ticker = Ticker::every(config::SAMPLE_INTERVAL);
    loop {
        // (Re-)initialise anything that is not running yet.
        if !aht20_ready {
            match aht20.init().await {
                Ok(()) => aht20_ready = true,
                Err(e) => warn!("[aht20] init failed: {e:?}"),
            }
        }
        if !bmp280_ready {
            match bmp280.init().await {
                Ok(()) => bmp280_ready = true,
                Err(e) => warn!("[bmp280] init failed: {e:?}"),
            }
        }
        if !scd40_running {
            scd40_running = start_scd40(&mut scd40).await;
            scd40_pressure_hpa = None;
        }

        let mut m = Measurements::empty(Instant::now());
        // Uncorrected temperature and humidity from every sensor that measures
        // them, logged to help calibrate.
        let mut raw = RawClimate::default();

        // Temperature and humidity.
        if aht20_ready {
            match aht20.measure().await {
                Ok(reading) => {
                    raw.aht20 = Some((reading.temperature_c, reading.relative_humidity_pct));
                    m.temperature_c = Some(reading.temperature_c + config::TEMPERATURE_OFFSET_C);
                    m.relative_humidity_pct = Some(
                        (reading.relative_humidity_pct + config::HUMIDITY_OFFSET_PCT)
                            .clamp(0.0, 100.0),
                    );
                }
                Err(e) => {
                    warn!("[aht20] measurement failed: {e:?}");
                    aht20_ready = false;
                }
            }
        }

        // Pressure.
        if bmp280_ready {
            match bmp280.measure().await {
                Ok(reading) => {
                    m.pressure_pa = Some(reading.pressure_pa);
                    raw.bmp280_temperature_c = Some(reading.temperature_c);
                }
                Err(e) => {
                    warn!("[bmp280] measurement failed: {e:?}");
                    bmp280_ready = false;
                }
            }
        }

        // CO₂. The SCD40 uses ambient pressure to compensate its reading, so
        // pass on the BMP280's value whenever it changes by at least 1 hPa.
        if scd40_running {
            if let Some(pa) = m.pressure_pa {
                let hpa = roundf(pa / 100.0) as u16;
                if (700..=1200).contains(&hpa) && scd40_pressure_hpa != Some(hpa) {
                    match scd40.set_ambient_pressure(hpa).await {
                        Ok(()) => scd40_pressure_hpa = Some(hpa),
                        Err(e) => warn!("[scd40] setting ambient pressure failed: {e:?}"),
                    }
                }
            }
            match scd40.data_ready_status().await {
                Ok(true) => match scd40.measurement().await {
                    Ok(reading) => {
                        m.co2_ppm = Some(reading.co2);
                        raw.scd40 = Some((reading.temperature, reading.humidity));
                    }
                    Err(e) => warn!("[scd40] reading measurement failed: {e:?}"),
                },
                Ok(false) => info!("[scd40] no new measurement yet"),
                Err(e) => {
                    warn!("[scd40] data ready check failed: {e:?}");
                    scd40_running = false;
                }
            }
        }

        // TVOC. Values are only valid once the sensor has pre-heated.
        match ags10.read_tvoc().await {
            Ok(reading) if reading.status.is_ready() => m.tvoc_ppb = Some(reading.tvoc_ppb),
            Ok(_) => info!(
                "[ags10] pre-heating (takes about {} s after power-up)",
                ags10::PREHEAT_SECS
            ),
            Err(e) => warn!("[ags10] reading TVOC failed: {e:?}"),
        }

        // Illuminance, corrected for the light the enclosure blocks.
        match bh1750.one_time_measurement(Resolution::High).await {
            Ok(lux) => m.illuminance_lux = Some(lux / config::LIGHT_TRANSMISSION_FACTOR),
            Err(e) => warn!("[bh1750] measurement failed: {e:?}"),
        }

        info!(
            "[sampler] {} °C, {} %RH, {} ppm CO2, {} ppb TVOC, {} Pa, {} lx",
            Fixed(m.temperature_c, 2),
            Fixed(m.relative_humidity_pct, 1),
            Fixed(m.co2_ppm.map(f32::from), 0),
            Fixed(m.tvoc_ppb.map(|v| v as f32), 0),
            Fixed(m.pressure_pa, 1),
            Fixed(m.illuminance_lux, 1),
        );
        info!(
            "[raw] AHT20 {} °C {} %RH | BMP280 {} °C | SCD40 {} °C {} %RH",
            Fixed(raw.aht20.map(|r| r.0), 2),
            Fixed(raw.aht20.map(|r| r.1), 1),
            Fixed(raw.bmp280_temperature_c, 2),
            Fixed(raw.scd40.map(|r| r.0), 2),
            Fixed(raw.scd40.map(|r| r.1), 1),
        );
        LATEST.set(m);
        HEARTBEAT.lock(|cell| cell.set(Instant::now()));

        ticker.next().await;
    }
}

/// Uncorrected temperature (°C) and humidity (%RH) readings.
#[derive(Default)]
struct RawClimate {
    aht20: Option<(f32, f32)>,
    bmp280_temperature_c: Option<f32>,
    scd40: Option<(f32, f32)>,
}

/// Formats an optional value with a fixed number of decimals, or `-`.
struct Fixed(Option<f32>, usize);

impl fmt::Display for Fixed {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self.0 {
            Some(v) => write!(f, "{:.*}", self.1, v),
            None => f.write_str("-"),
        }
    }
}

async fn start_scd40(scd40: &mut Scd4xAsync<BusDevice, Delay>) -> bool {
    // Stop any measurement left running from before a reset; the sensor
    // ignores other commands while measuring.
    if let Err(e) = scd40.stop_periodic_measurement().await {
        warn!("[scd40] stop failed: {e:?}");
    }
    match scd40.start_periodic_measurement().await {
        Ok(()) => true,
        Err(e) => {
            warn!("[scd40] start failed: {e:?}");
            false
        }
    }
}
