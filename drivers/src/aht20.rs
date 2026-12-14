//! Async driver for the Aosong AHT20 temperature and humidity sensor.
//!
//! The status byte is read with a plain one-byte read rather than the
//! optional `0x71` "get status" command: some AHT20 parts return a corrupted
//! measurement frame (failing its CRC) when that command precedes the read.
//!
//! # Example
//!
//! ```no_run
//! # async fn demo<I: embedded_hal_async::i2c::I2c, D: embedded_hal_async::delay::DelayNs>(i2c: I, delay: D)
//! # -> Result<(), qsen_drivers::aht20::Error<I::Error>> {
//! use qsen_drivers::aht20::Aht20;
//!
//! let mut aht20 = Aht20::new(i2c, delay);
//! aht20.init().await?;
//! let reading = aht20.measure().await?;
//! // reading.temperature_c, reading.relative_humidity_pct
//! # Ok(()) }
//! ```

use embedded_hal_async::{delay::DelayNs, i2c::I2c};

use crate::crc8;

/// Fixed 7-bit I²C address.
pub const ADDRESS: u8 = 0x38;

const CMD_INITIALIZE: [u8; 3] = [0xBE, 0x08, 0x00];
const CMD_TRIGGER: [u8; 3] = [0xAC, 0x33, 0x00];
const CMD_SOFT_RESET: u8 = 0xBA;

const STATUS_BUSY: u8 = 0x80;
const STATUS_CALIBRATED: u8 = 0x08;

/// Time from power-up until the sensor accepts commands.
const POWER_UP_MS: u32 = 40;
/// Typical conversion time from the datasheet.
const CONVERSION_MS: u32 = 80;
/// Poll interval and count while waiting for a conversion beyond
/// [`CONVERSION_MS`].
const POLL_MS: u32 = 5;
const POLL_ATTEMPTS: u32 = 20;
/// Measurements attempted before a CRC failure is reported.
const MEASURE_ATTEMPTS: u32 = 3;
/// Initialisation commands sent before giving up on calibration.
const INIT_ATTEMPTS: u32 = 5;

/// Driver error.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Error<E> {
    /// The underlying I²C transaction failed.
    I2c(E),
    /// Every attempt returned a frame whose CRC did not match. Holds the last
    /// raw frame: status, five data bytes, CRC.
    Crc {
        /// The raw 7-byte frame.
        frame: [u8; 7],
    },
    /// The sensor did not report itself calibrated after initialisation.
    NotCalibrated,
    /// The sensor stayed busy after a measurement was triggered.
    Timeout,
}

/// A temperature and humidity reading.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Measurement {
    /// Temperature in degrees Celsius.
    pub temperature_c: f32,
    /// Relative humidity in percent.
    pub relative_humidity_pct: f32,
}

impl Measurement {
    fn from_frame(f: &[u8; 7]) -> Self {
        let humidity = (u32::from(f[1]) << 12) | (u32::from(f[2]) << 4) | (u32::from(f[3]) >> 4);
        let temperature = (u32::from(f[3] & 0x0F) << 16) | (u32::from(f[4]) << 8) | u32::from(f[5]);
        const FULL_SCALE: f32 = (1u32 << 20) as f32;
        Self {
            relative_humidity_pct: humidity as f32 / FULL_SCALE * 100.0,
            temperature_c: temperature as f32 / FULL_SCALE * 200.0 - 50.0,
        }
    }
}

enum Attempt<E> {
    Done(Measurement),
    BadCrc([u8; 7]),
    Failed(Error<E>),
}

/// AHT20 driver.
pub struct Aht20<I2C, D> {
    i2c: I2C,
    delay: D,
}

impl<I2C: I2c, D: DelayNs> Aht20<I2C, D> {
    /// Creates a driver. Call [`Self::init`] before measuring.
    pub fn new(i2c: I2C, delay: D) -> Self {
        Self { i2c, delay }
    }

    /// Releases the bus and delay provider.
    pub fn release(self) -> (I2C, D) {
        (self.i2c, self.delay)
    }

    /// Waits out the power-up time and makes sure the sensor has loaded its
    /// calibration, sending the initialisation command if needed.
    pub async fn init(&mut self) -> Result<(), Error<I2C::Error>> {
        self.delay.delay_ms(POWER_UP_MS).await;
        for _ in 0..INIT_ATTEMPTS {
            if self.read_status().await? & STATUS_CALIBRATED != 0 {
                return Ok(());
            }
            self.write(&CMD_INITIALIZE).await?;
            self.delay.delay_ms(10).await;
        }
        Err(Error::NotCalibrated)
    }

    /// Resets the sensor without cycling its power. Call [`Self::init`]
    /// afterwards.
    pub async fn soft_reset(&mut self) -> Result<(), Error<I2C::Error>> {
        self.write(&[CMD_SOFT_RESET]).await?;
        self.delay.delay_ms(20).await;
        Ok(())
    }

    /// Triggers a measurement and returns the result, retrying up to three
    /// times if the frame fails its CRC check. Takes at least 80 ms.
    pub async fn measure(&mut self) -> Result<Measurement, Error<I2C::Error>> {
        let mut frame = [0u8; 7];
        for _ in 0..MEASURE_ATTEMPTS {
            match self.measure_once().await {
                Attempt::Done(measurement) => return Ok(measurement),
                Attempt::BadCrc(bad) => frame = bad,
                Attempt::Failed(e) => return Err(e),
            }
        }
        Err(Error::Crc { frame })
    }

    async fn measure_once(&mut self) -> Attempt<I2C::Error> {
        if let Err(e) = self.write(&CMD_TRIGGER).await {
            return Attempt::Failed(e);
        }
        self.delay.delay_ms(CONVERSION_MS).await;

        let mut ready = false;
        for _ in 0..POLL_ATTEMPTS {
            match self.read_status().await {
                Ok(status) if status & STATUS_BUSY == 0 => {
                    ready = true;
                    break;
                }
                Ok(_) => self.delay.delay_ms(POLL_MS).await,
                Err(e) => return Attempt::Failed(e),
            }
        }
        if !ready {
            return Attempt::Failed(Error::Timeout);
        }

        let mut frame = [0u8; 7];
        if let Err(e) = self.i2c.read(ADDRESS, &mut frame).await {
            return Attempt::Failed(Error::I2c(e));
        }
        // A busy flag in the CRC-protected frame means the ready status we
        // polled was noise; treat it like a bad frame and try again.
        if crc8(&frame[..6]) != frame[6] || frame[0] & STATUS_BUSY != 0 {
            return Attempt::BadCrc(frame);
        }
        Attempt::Done(Measurement::from_frame(&frame))
    }

    async fn read_status(&mut self) -> Result<u8, Error<I2C::Error>> {
        let mut status = [0u8];
        self.i2c
            .read(ADDRESS, &mut status)
            .await
            .map_err(Error::I2c)?;
        Ok(status[0])
    }

    async fn write(&mut self, bytes: &[u8]) -> Result<(), Error<I2C::Error>> {
        self.i2c.write(ADDRESS, bytes).await.map_err(Error::I2c)
    }
}

#[cfg(test)]
mod tests {
    use embassy_futures::block_on;
    use embedded_hal_mock::eh1::delay::NoopDelay;
    use embedded_hal_mock::eh1::i2c::{Mock, Transaction};

    use super::*;

    /// 50 %RH and 25 °C: humidity raw 0x80000, temperature raw 0x60000.
    fn good_frame() -> Vec<u8> {
        let mut f = vec![0x1C, 0x80, 0x00, 0x06, 0x00, 0x00];
        f.push(crc8(&f));
        f
    }

    fn trigger_and_ready() -> [Transaction; 2] {
        [
            Transaction::write(ADDRESS, CMD_TRIGGER.to_vec()),
            Transaction::read(ADDRESS, vec![0x1C]),
        ]
    }

    #[test]
    fn init_skips_initialisation_when_calibrated() {
        let mut i2c = Mock::new(&[Transaction::read(ADDRESS, vec![0x18])]);
        let mut aht20 = Aht20::new(i2c.clone(), NoopDelay);

        block_on(aht20.init()).unwrap();
        i2c.done();
    }

    #[test]
    fn init_sends_initialisation_until_calibrated() {
        let mut i2c = Mock::new(&[
            Transaction::read(ADDRESS, vec![0x10]),
            Transaction::write(ADDRESS, CMD_INITIALIZE.to_vec()),
            Transaction::read(ADDRESS, vec![0x18]),
        ]);
        let mut aht20 = Aht20::new(i2c.clone(), NoopDelay);

        block_on(aht20.init()).unwrap();
        i2c.done();
    }

    #[test]
    fn init_gives_up_when_never_calibrated() {
        let mut expectations = Vec::new();
        for _ in 0..INIT_ATTEMPTS {
            expectations.push(Transaction::read(ADDRESS, vec![0x10]));
            expectations.push(Transaction::write(ADDRESS, CMD_INITIALIZE.to_vec()));
        }
        let mut i2c = Mock::new(&expectations);
        let mut aht20 = Aht20::new(i2c.clone(), NoopDelay);

        assert_eq!(block_on(aht20.init()), Err(Error::NotCalibrated));
        i2c.done();
    }

    #[test]
    fn measures_without_status_command() {
        let mut expectations = vec![Transaction::write(ADDRESS, CMD_TRIGGER.to_vec())];
        // Busy once, then ready, then the frame. Status reads are plain reads.
        expectations.push(Transaction::read(ADDRESS, vec![0x9C]));
        expectations.push(Transaction::read(ADDRESS, vec![0x1C]));
        expectations.push(Transaction::read(ADDRESS, good_frame()));
        let mut i2c = Mock::new(&expectations);
        let mut aht20 = Aht20::new(i2c.clone(), NoopDelay);

        let m = block_on(aht20.measure()).unwrap();
        assert!((m.relative_humidity_pct - 50.0).abs() < 1e-4, "{m:?}");
        assert!((m.temperature_c - 25.0).abs() < 1e-4, "{m:?}");
        i2c.done();
    }

    #[test]
    fn retries_after_bad_crc() {
        let mut bad = good_frame();
        bad[6] ^= 0xFF;
        let mut expectations = Vec::new();
        expectations.extend(trigger_and_ready());
        expectations.push(Transaction::read(ADDRESS, bad));
        expectations.extend(trigger_and_ready());
        expectations.push(Transaction::read(ADDRESS, good_frame()));
        let mut i2c = Mock::new(&expectations);
        let mut aht20 = Aht20::new(i2c.clone(), NoopDelay);

        assert!(block_on(aht20.measure()).is_ok());
        i2c.done();
    }

    #[test]
    fn reports_frame_after_repeated_bad_crc() {
        let mut bad = good_frame();
        bad[6] ^= 0xFF;
        let mut expectations = Vec::new();
        for _ in 0..MEASURE_ATTEMPTS {
            expectations.extend(trigger_and_ready());
            expectations.push(Transaction::read(ADDRESS, bad.clone()));
        }
        let mut i2c = Mock::new(&expectations);
        let mut aht20 = Aht20::new(i2c.clone(), NoopDelay);

        let frame: [u8; 7] = bad.try_into().unwrap();
        assert_eq!(block_on(aht20.measure()), Err(Error::Crc { frame }));
        i2c.done();
    }

    #[test]
    fn times_out_when_always_busy() {
        let mut expectations = vec![Transaction::write(ADDRESS, CMD_TRIGGER.to_vec())];
        for _ in 0..POLL_ATTEMPTS {
            expectations.push(Transaction::read(ADDRESS, vec![0x9C]));
        }
        let mut i2c = Mock::new(&expectations);
        let mut aht20 = Aht20::new(i2c.clone(), NoopDelay);

        assert_eq!(block_on(aht20.measure()), Err(Error::Timeout));
        i2c.done();
    }
}
