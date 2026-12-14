//! REST API served with picoserve.
//!
//! | Method | Path                               | Response                          |
//! |--------|------------------------------------|-----------------------------------|
//! | GET    | `/`                                | Device name and list of endpoints |
//! | GET    | `/api/v1/measurements`             | Latest reading of every sensor    |
//! | GET    | `/api/v1/measurements/{quantity}`  | Latest reading of one quantity    |
//! | GET    | `/api/v1/device`                   | Identity, uptime, Wi-Fi status    |
//!
//! All responses are JSON. Missing sensor values are `null`. Until the first
//! sample is taken, and for a quantity whose sensor did not respond, the
//! measurement endpoints answer `503 Service Unavailable`.

use core::fmt::{self, Write as _};
use core::str::FromStr;

use embassy_net::Stack;
use embassy_time::Instant;
use libm::round;
use picoserve::{
    Router,
    extract::State,
    response::{IntoResponse, Json, StatusCode},
    routing::{PathRouter, get, parse_path_segment},
};
use serde::{Serialize, Serializer};

use crate::config;
use crate::net::{Identity, LINK};
use crate::sensors::{LATEST, Measurements};

const FIRMWARE_VERSION: &str = env!("CARGO_PKG_VERSION");

static SERVER_CONFIG: picoserve::Config =
    picoserve::Config::const_default().keep_connection_alive();

/// Shared, read-only state for request handlers.
#[derive(Clone, Copy)]
pub struct AppState {
    pub stack: Stack<'static>,
    pub identity: &'static Identity,
}

fn router() -> Router<impl PathRouter<AppState>, AppState> {
    Router::new()
        .route("/", get(index))
        .route("/api/v1/measurements", get(all_measurements))
        .route(
            ("/api/v1/measurements", parse_path_segment::<Quantity>()),
            get(one_measurement),
        )
        .route("/api/v1/device", get(device))
}

/// Accepts and serves HTTP connections. One instance runs per concurrent
/// connection.
#[embassy_executor::task(pool_size = config::HTTP_CONNECTIONS)]
pub async fn web_task(id: usize, state: AppState) -> ! {
    let app = router().with_state(state);

    let mut tcp_rx_buffer = [0; 1024];
    let mut tcp_tx_buffer = [0; 1024];
    let mut http_buffer = [0; 2048];

    picoserve::Server::new(&app, &SERVER_CONFIG, &mut http_buffer)
        .listen_and_serve(
            id,
            state.stack,
            config::HTTP_PORT,
            &mut tcp_rx_buffer,
            &mut tcp_tx_buffer,
        )
        .await
        .into_never()
}

// ----------------------------- HANDLERS -----------------------------

#[derive(Serialize)]
struct IndexBody {
    name: &'static str,
    firmware_version: &'static str,
    endpoints: [&'static str; 3],
    quantities: [&'static str; Quantity::ALL.len()],
}

async fn index(State(state): State<AppState>) -> impl IntoResponse {
    Json(IndexBody {
        name: state.identity.name.as_str(),
        firmware_version: FIRMWARE_VERSION,
        endpoints: [
            "/api/v1/measurements",
            "/api/v1/measurements/{quantity}",
            "/api/v1/device",
        ],
        quantities: Quantity::ALL.map(Quantity::name),
    })
}

#[derive(Serialize)]
struct MeasurementsBody {
    sampled_at_ms: u64,
    age_ms: u64,
    temperature_c: Option<Number>,
    relative_humidity_pct: Option<Number>,
    co2_ppm: Option<Number>,
    tvoc_ppb: Option<Number>,
    pressure_pa: Option<Number>,
    illuminance_lux: Option<Number>,
}

async fn all_measurements() -> impl IntoResponse {
    let Some(m) = LATEST.get() else {
        return Err(error(StatusCode::SERVICE_UNAVAILABLE, NO_MEASUREMENT_YET));
    };
    Ok(Json(MeasurementsBody {
        sampled_at_ms: m.sampled_at.as_millis(),
        age_ms: m.sampled_at.elapsed().as_millis(),
        temperature_c: Quantity::Temperature.value(&m),
        relative_humidity_pct: Quantity::Humidity.value(&m),
        co2_ppm: Quantity::Co2.value(&m),
        tvoc_ppb: Quantity::Tvoc.value(&m),
        pressure_pa: Quantity::Pressure.value(&m),
        illuminance_lux: Quantity::Illuminance.value(&m),
    }))
}

#[derive(Serialize)]
struct QuantityBody {
    quantity: &'static str,
    value: Number,
    unit: &'static str,
    sampled_at_ms: u64,
    age_ms: u64,
}

async fn one_measurement(quantity: Quantity) -> impl IntoResponse {
    let Some(m) = LATEST.get() else {
        return Err(error(StatusCode::SERVICE_UNAVAILABLE, NO_MEASUREMENT_YET));
    };
    let Some(value) = quantity.value(&m) else {
        return Err(error(
            StatusCode::SERVICE_UNAVAILABLE,
            "sensor did not respond in the last cycle",
        ));
    };
    Ok(Json(QuantityBody {
        quantity: quantity.name(),
        value,
        unit: quantity.unit(),
        sampled_at_ms: m.sampled_at.as_millis(),
        age_ms: m.sampled_at.elapsed().as_millis(),
    }))
}

#[derive(Serialize)]
struct DeviceBody {
    name: &'static str,
    hostname: &'static str,
    firmware_version: &'static str,
    uptime_ms: u64,
    sample_interval_ms: u64,
    calibration: CalibrationBody,
    network: NetworkBody,
}

/// Offsets added to the AHT20's raw readings.
#[derive(Serialize)]
struct CalibrationBody {
    temperature_offset_c: Number,
    humidity_offset_pct: Number,
}

#[derive(Serialize)]
struct NetworkBody {
    ssid: &'static str,
    mac: Text<17>,
    connected: bool,
    channel: Option<u8>,
    rssi_dbm: Option<i32>,
    ipv4: Option<Text<15>>,
    prefix_length: Option<u8>,
    gateway: Option<Text<15>>,
}

async fn device(State(state): State<AppState>) -> impl IntoResponse {
    let link = LINK.get();
    let ip = state.stack.config_v4();
    let mac = state.identity.mac;

    Json(DeviceBody {
        name: state.identity.name.as_str(),
        hostname: state.identity.hostname.as_str(),
        firmware_version: FIRMWARE_VERSION,
        uptime_ms: Instant::now().as_millis(),
        sample_interval_ms: config::SAMPLE_INTERVAL.as_millis(),
        calibration: CalibrationBody {
            temperature_offset_c: Number::rounded(config::TEMPERATURE_OFFSET_C, 100.0),
            humidity_offset_pct: Number::rounded(config::HUMIDITY_OFFSET_PCT, 100.0),
        },
        network: NetworkBody {
            ssid: config::WIFI_SSID,
            mac: Text::format(format_args!(
                "{:02x}:{:02x}:{:02x}:{:02x}:{:02x}:{:02x}",
                mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]
            )),
            connected: link.connected,
            channel: link.channel,
            rssi_dbm: link.rssi_dbm,
            ipv4: ip
                .as_ref()
                .map(|ip| Text::format(format_args!("{}", ip.address.address()))),
            prefix_length: ip.as_ref().map(|ip| ip.address.prefix_len()),
            gateway: ip
                .and_then(|ip| ip.gateway)
                .map(|gateway| Text::format(format_args!("{gateway}"))),
        },
    })
}

#[derive(Serialize)]
struct ErrorBody {
    error: &'static str,
}

fn error(status: StatusCode, message: &'static str) -> impl IntoResponse {
    Json(ErrorBody { error: message })
        .into_response()
        .with_status_code(status)
}

const NO_MEASUREMENT_YET: &str = "no measurement taken yet";

// ----------------------------- QUANTITIES -----------------------------

/// A measured quantity, addressable as `/api/v1/measurements/{name}`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Quantity {
    Temperature,
    Humidity,
    Co2,
    Tvoc,
    Pressure,
    Illuminance,
}

impl Quantity {
    const ALL: [Self; 6] = [
        Self::Temperature,
        Self::Humidity,
        Self::Co2,
        Self::Tvoc,
        Self::Pressure,
        Self::Illuminance,
    ];

    const fn name(self) -> &'static str {
        match self {
            Self::Temperature => "temperature",
            Self::Humidity => "humidity",
            Self::Co2 => "co2",
            Self::Tvoc => "tvoc",
            Self::Pressure => "pressure",
            Self::Illuminance => "illuminance",
        }
    }

    const fn unit(self) -> &'static str {
        match self {
            Self::Temperature => "°C",
            Self::Humidity => "%",
            Self::Co2 => "ppm",
            Self::Tvoc => "ppb",
            Self::Pressure => "Pa",
            Self::Illuminance => "lx",
        }
    }

    /// The value from `m`, rounded to the sensor's meaningful resolution.
    fn value(self, m: &Measurements) -> Option<Number> {
        match self {
            Self::Temperature => m.temperature_c.map(|v| Number::rounded(v, 100.0)),
            Self::Humidity => m.relative_humidity_pct.map(|v| Number::rounded(v, 100.0)),
            Self::Co2 => m.co2_ppm.map(|v| Number::Integer(v.into())),
            Self::Tvoc => m.tvoc_ppb.map(Number::Integer),
            Self::Pressure => m.pressure_pa.map(|v| Number::rounded(v, 10.0)),
            Self::Illuminance => m.illuminance_lux.map(|v| Number::rounded(v, 100.0)),
        }
    }
}

impl FromStr for Quantity {
    type Err = ();

    fn from_str(s: &str) -> Result<Self, Self::Err> {
        Self::ALL
            .into_iter()
            .find(|quantity| quantity.name() == s)
            .ok_or(())
    }
}

/// A measured value as it appears in JSON: counts as integers, everything
/// else as decimals.
#[derive(Clone, Copy, Debug, PartialEq)]
enum Number {
    Integer(u32),
    Decimal(f64),
}

impl Number {
    /// Rounds `value` to `1 / scale`, e.g. `scale = 100.0` keeps two decimals.
    /// Rounding happens in `f64` so the result prints as written: the nearest
    /// `f32` to 22.13 would serialize as 22.1299991607666.
    fn rounded(value: f32, scale: f64) -> Self {
        Self::Decimal(round(f64::from(value) * scale) / scale)
    }
}

impl Serialize for Number {
    fn serialize<S: Serializer>(&self, serializer: S) -> Result<S::Ok, S::Error> {
        match *self {
            Self::Integer(v) => serializer.serialize_u32(v),
            Self::Decimal(v) => serializer.serialize_f64(v),
        }
    }
}

// ----------------------------- HELPERS -----------------------------

/// A short string formatted on the stack and serialized as a JSON string.
struct Text<const N: usize>(heapless::String<N>);

impl<const N: usize> Text<N> {
    fn format(args: fmt::Arguments<'_>) -> Self {
        let mut s = heapless::String::new();
        // Truncation is impossible for the fixed-width values formatted here.
        let _ = s.write_fmt(args);
        Self(s)
    }
}

impl<const N: usize> Serialize for Text<N> {
    fn serialize<S: Serializer>(&self, serializer: S) -> Result<S::Ok, S::Error> {
        serializer.serialize_str(&self.0)
    }
}
