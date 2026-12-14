//! Async driver for the Bosch BMP280 pressure and temperature sensor.
//!
//! Uses forced mode: each [`Bmp280::measure`] call triggers one conversion,
//! waits for it and returns the compensated result, so the sensor sleeps
//! between readings. Compensation follows the 64-bit integer formulas in the
//! datasheet (section 3.11.3 / 8.2).
//!
//! The pressure and temperature part of a BME280 is register-compatible, so
//! the driver accepts that chip too (humidity is not read).
//!
//! # Example
//!
//! ```no_run
//! # async fn demo<I: embedded_hal_async::i2c::I2c, D: embedded_hal_async::delay::DelayNs>(i2c: I, delay: D)
//! # -> Result<(), qsen_drivers::bmp280::Error<I::Error>> {
//! use qsen_drivers::bmp280::{Bmp280, ADDRESS_SECONDARY};
//!
//! let mut bmp280 = Bmp280::new(i2c, delay, ADDRESS_SECONDARY);
//! bmp280.init().await?;
//! let reading = bmp280.measure().await?;
//! // reading.pressure_pa, reading.temperature_c
//! # Ok(()) }
//! ```

use embedded_hal_async::{delay::DelayNs, i2c::I2c};

/// Address when SDO is tied to ground.
pub const ADDRESS_PRIMARY: u8 = 0x76;
/// Address when SDO is tied to VDDIO.
pub const ADDRESS_SECONDARY: u8 = 0x77;

/// Chip ID of the BMP280 (mass production parts).
pub const CHIP_ID_BMP280: u8 = 0x58;
/// Chip ID of the BME280.
pub const CHIP_ID_BME280: u8 = 0x60;

const REG_CALIBRATION: u8 = 0x88;
const REG_CHIP_ID: u8 = 0xD0;
const REG_RESET: u8 = 0xE0;
const REG_STATUS: u8 = 0xF3;
const REG_CTRL_MEAS: u8 = 0xF4;
const REG_CONFIG: u8 = 0xF5;
const REG_DATA: u8 = 0xF7;

const RESET_COMMAND: u8 = 0xB6;
const STATUS_MEASURING: u8 = 0x08;
const STATUS_IM_UPDATE: u8 = 0x01;
const MODE_FORCED: u8 = 0b01;

/// Driver error.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Error<E> {
    /// The underlying I²C transaction failed.
    I2c(E),
    /// The chip ID is neither a BMP280 nor a BME280.
    UnsupportedChip(u8),
    /// [`Bmp280::measure`] was called before a successful [`Bmp280::init`].
    NotInitialized,
    /// The sensor did not finish a conversion or start-up in time.
    Timeout,
    /// Both temperature and pressure measurement are configured as skipped.
    NothingToMeasure,
}

/// Oversampling setting. More samples lower the noise at the cost of
/// conversion time and current.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Oversampling {
    /// Measurement skipped.
    Skip = 0,
    /// One sample.
    X1 = 1,
    /// Two samples.
    X2 = 2,
    /// Four samples.
    X4 = 3,
    /// Eight samples.
    X8 = 4,
    /// Sixteen samples.
    X16 = 5,
}

impl Oversampling {
    fn samples(self) -> u32 {
        match self {
            Oversampling::Skip => 0,
            other => 1 << (other as u32 - 1),
        }
    }
}

/// IIR filter coefficient, which smooths short disturbances such as a door
/// slamming. Only useful when sampling frequently.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Filter {
    /// Filter off.
    Off = 0,
    /// Coefficient 2.
    X2 = 1,
    /// Coefficient 4.
    X4 = 2,
    /// Coefficient 8.
    X8 = 3,
    /// Coefficient 16.
    X16 = 4,
}

/// Measurement settings.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Config {
    /// Temperature oversampling. Temperature is needed to compensate
    /// pressure, so skipping it makes pressure readings invalid.
    pub temperature: Oversampling,
    /// Pressure oversampling.
    pub pressure: Oversampling,
    /// IIR filter.
    pub filter: Filter,
}

impl Default for Config {
    /// "Standard resolution" from the datasheet: 0.18 Pa RMS noise, about
    /// 13 ms per measurement.
    fn default() -> Self {
        Self {
            temperature: Oversampling::X1,
            pressure: Oversampling::X4,
            filter: Filter::Off,
        }
    }
}

impl Config {
    /// Worst-case conversion time in microseconds (datasheet section 9.1).
    fn max_measurement_time_us(&self) -> u32 {
        let t = self.temperature.samples();
        let p = self.pressure.samples();
        let pressure_us = if p == 0 { 0 } else { 2_300 * p + 575 };
        1_250 + 2_300 * t + pressure_us
    }
}

/// A compensated reading.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Measurement {
    /// Temperature in degrees Celsius.
    pub temperature_c: f32,
    /// Pressure in pascals.
    pub pressure_pa: f32,
}

/// Factory calibration coefficients.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct Calibration {
    t1: u16,
    t2: i16,
    t3: i16,
    p1: u16,
    p2: i16,
    p3: i16,
    p4: i16,
    p5: i16,
    p6: i16,
    p7: i16,
    p8: i16,
    p9: i16,
}

impl Calibration {
    fn parse(b: &[u8; 24]) -> Self {
        let u = |i: usize| u16::from_le_bytes([b[i], b[i + 1]]);
        let s = |i: usize| i16::from_le_bytes([b[i], b[i + 1]]);
        Self {
            t1: u(0),
            t2: s(2),
            t3: s(4),
            p1: u(6),
            p2: s(8),
            p3: s(10),
            p4: s(12),
            p5: s(14),
            p6: s(16),
            p7: s(18),
            p8: s(20),
            p9: s(22),
        }
    }

    /// Returns `(t_fine, temperature in 0.01 °C)`.
    fn compensate_temperature(&self, adc_t: i32) -> (i32, i32) {
        let t1 = i32::from(self.t1);
        let var1 = (((adc_t >> 3) - (t1 << 1)) * i32::from(self.t2)) >> 11;
        let var2 = (((((adc_t >> 4) - t1) * ((adc_t >> 4) - t1)) >> 12) * i32::from(self.t3)) >> 14;
        let t_fine = var1 + var2;
        (t_fine, (t_fine * 5 + 128) >> 8)
    }

    /// Returns pressure in Pa as unsigned Q24.8, or `None` if the
    /// calibration would divide by zero.
    fn compensate_pressure(&self, adc_p: i32, t_fine: i32) -> Option<u32> {
        let mut var1 = i64::from(t_fine) - 128_000;
        let mut var2 = var1 * var1 * i64::from(self.p6);
        var2 += (var1 * i64::from(self.p5)) << 17;
        var2 += i64::from(self.p4) << 35;
        var1 = ((var1 * var1 * i64::from(self.p3)) >> 8) + ((var1 * i64::from(self.p2)) << 12);
        var1 = (((1i64 << 47) + var1) * i64::from(self.p1)) >> 33;
        if var1 == 0 {
            return None;
        }
        let mut p = 1_048_576 - i64::from(adc_p);
        p = (((p << 31) - var2) * 3125) / var1;
        var1 = (i64::from(self.p9) * (p >> 13) * (p >> 13)) >> 25;
        var2 = (i64::from(self.p8) * p) >> 19;
        p = ((p + var1 + var2) >> 8) + (i64::from(self.p7) << 4);
        Some(p as u32)
    }
}

/// BMP280 driver.
pub struct Bmp280<I2C, D> {
    i2c: I2C,
    delay: D,
    address: u8,
    config: Config,
    calibration: Option<Calibration>,
}

impl<I2C: I2c, D: DelayNs> Bmp280<I2C, D> {
    /// Creates a driver with the default [`Config`]. Call [`Self::init`]
    /// before measuring.
    pub fn new(i2c: I2C, delay: D, address: u8) -> Self {
        Self::with_config(i2c, delay, address, Config::default())
    }

    /// Creates a driver with custom measurement settings.
    pub fn with_config(i2c: I2C, delay: D, address: u8, config: Config) -> Self {
        Self {
            i2c,
            delay,
            address,
            config,
            calibration: None,
        }
    }

    /// Releases the bus and delay provider.
    pub fn release(self) -> (I2C, D) {
        (self.i2c, self.delay)
    }

    /// Checks the chip ID, resets the sensor, loads its calibration and
    /// applies the configuration. Safe to call again to recover the sensor.
    pub async fn init(&mut self) -> Result<(), Error<I2C::Error>> {
        self.calibration = None;

        let chip_id = self.read_u8(REG_CHIP_ID).await?;
        if chip_id != CHIP_ID_BMP280 && chip_id != CHIP_ID_BME280 {
            return Err(Error::UnsupportedChip(chip_id));
        }

        self.write(REG_RESET, RESET_COMMAND).await?;
        // Start-up takes 2 ms; then wait for the NVM copy to finish.
        self.delay.delay_ms(2).await;
        let mut ready = false;
        for _ in 0..10 {
            if self.read_u8(REG_STATUS).await? & STATUS_IM_UPDATE == 0 {
                ready = true;
                break;
            }
            self.delay.delay_ms(1).await;
        }
        if !ready {
            return Err(Error::Timeout);
        }

        let mut raw = [0u8; 24];
        self.i2c
            .write_read(self.address, &[REG_CALIBRATION], &mut raw)
            .await
            .map_err(Error::I2c)?;

        // Writes to `config` are ignored outside sleep mode, which the chip
        // is in after reset.
        self.write(REG_CONFIG, (self.config.filter as u8) << 2)
            .await?;
        self.calibration = Some(Calibration::parse(&raw));
        Ok(())
    }

    /// Takes one forced-mode measurement.
    pub async fn measure(&mut self) -> Result<Measurement, Error<I2C::Error>> {
        let calibration = self.calibration.ok_or(Error::NotInitialized)?;
        if self.config.temperature == Oversampling::Skip {
            return Err(Error::NothingToMeasure);
        }

        let ctrl_meas = ((self.config.temperature as u8) << 5)
            | ((self.config.pressure as u8) << 2)
            | MODE_FORCED;
        self.write(REG_CTRL_MEAS, ctrl_meas).await?;

        self.delay
            .delay_us(self.config.max_measurement_time_us())
            .await;
        let mut done = false;
        for _ in 0..10 {
            if self.read_u8(REG_STATUS).await? & STATUS_MEASURING == 0 {
                done = true;
                break;
            }
            self.delay.delay_ms(1).await;
        }
        if !done {
            return Err(Error::Timeout);
        }

        let mut d = [0u8; 6];
        self.i2c
            .write_read(self.address, &[REG_DATA], &mut d)
            .await
            .map_err(Error::I2c)?;
        let adc_p = (i32::from(d[0]) << 12) | (i32::from(d[1]) << 4) | (i32::from(d[2]) >> 4);
        let adc_t = (i32::from(d[3]) << 12) | (i32::from(d[4]) << 4) | (i32::from(d[5]) >> 4);

        let (t_fine, centi_celsius) = calibration.compensate_temperature(adc_t);
        let pressure_pa = if self.config.pressure == Oversampling::Skip {
            f32::NAN
        } else {
            calibration
                .compensate_pressure(adc_p, t_fine)
                .map_or(f32::NAN, |q24_8| q24_8 as f32 / 256.0)
        };

        Ok(Measurement {
            temperature_c: centi_celsius as f32 / 100.0,
            pressure_pa,
        })
    }

    async fn read_u8(&mut self, register: u8) -> Result<u8, Error<I2C::Error>> {
        let mut buf = [0u8];
        self.i2c
            .write_read(self.address, &[register], &mut buf)
            .await
            .map_err(Error::I2c)?;
        Ok(buf[0])
    }

    async fn write(&mut self, register: u8, value: u8) -> Result<(), Error<I2C::Error>> {
        self.i2c
            .write(self.address, &[register, value])
            .await
            .map_err(Error::I2c)
    }
}

#[cfg(test)]
mod tests {
    use embassy_futures::block_on;
    use embedded_hal_mock::eh1::delay::NoopDelay;
    use embedded_hal_mock::eh1::i2c::{Mock, Transaction};

    use super::*;

    /// Calibration and readings from the worked example in the datasheet
    /// (section 3.12).
    const DATASHEET_CALIBRATION: Calibration = Calibration {
        t1: 27504,
        t2: 26435,
        t3: -1000,
        p1: 36477,
        p2: -10685,
        p3: 3024,
        p4: 2855,
        p5: 140,
        p6: -7,
        p7: 15500,
        p8: -14600,
        p9: 6000,
    };
    const ADC_T: i32 = 519_888;
    const ADC_P: i32 = 415_148;

    fn calibration_bytes(c: &Calibration) -> Vec<u8> {
        let mut v = Vec::new();
        v.extend(c.t1.to_le_bytes());
        for x in [c.t2, c.t3] {
            v.extend(x.to_le_bytes());
        }
        v.extend(c.p1.to_le_bytes());
        for x in [c.p2, c.p3, c.p4, c.p5, c.p6, c.p7, c.p8, c.p9] {
            v.extend(x.to_le_bytes());
        }
        v
    }

    fn adc_bytes(adc_p: i32, adc_t: i32) -> Vec<u8> {
        let b = |v: i32| [(v >> 12) as u8, (v >> 4) as u8, ((v & 0xF) << 4) as u8];
        let mut out = b(adc_p).to_vec();
        out.extend(b(adc_t));
        out
    }

    #[test]
    fn compensation_matches_datasheet_example() {
        let (t_fine, centi) = DATASHEET_CALIBRATION.compensate_temperature(ADC_T);
        assert_eq!(centi, 2508);
        // The 64-bit integer formula yields 25767233 / 256 = 100653.254 Pa;
        // the datasheet's floating-point formula gives 100653.27 Pa.
        assert_eq!(
            DATASHEET_CALIBRATION.compensate_pressure(ADC_P, t_fine),
            Some(25_767_233)
        );
    }

    #[test]
    fn calibration_round_trips_through_registers() {
        let bytes: [u8; 24] = calibration_bytes(&DATASHEET_CALIBRATION)
            .try_into()
            .unwrap();
        assert_eq!(Calibration::parse(&bytes), DATASHEET_CALIBRATION);
    }

    #[test]
    fn init_and_measure() {
        let addr = ADDRESS_SECONDARY;
        let mut i2c = Mock::new(&[
            Transaction::write_read(addr, vec![REG_CHIP_ID], vec![CHIP_ID_BMP280]),
            Transaction::write(addr, vec![REG_RESET, RESET_COMMAND]),
            Transaction::write_read(addr, vec![REG_STATUS], vec![STATUS_IM_UPDATE]),
            Transaction::write_read(addr, vec![REG_STATUS], vec![0x00]),
            Transaction::write_read(
                addr,
                vec![REG_CALIBRATION],
                calibration_bytes(&DATASHEET_CALIBRATION),
            ),
            Transaction::write(addr, vec![REG_CONFIG, 0x00]),
            // osrs_t = x1 (001), osrs_p = x4 (011), forced (01)
            Transaction::write(
                addr,
                vec![REG_CTRL_MEAS, (0b001 << 5) | (0b011 << 2) | 0b01],
            ),
            Transaction::write_read(addr, vec![REG_STATUS], vec![STATUS_MEASURING]),
            Transaction::write_read(addr, vec![REG_STATUS], vec![0x00]),
            Transaction::write_read(addr, vec![REG_DATA], adc_bytes(ADC_P, ADC_T)),
        ]);
        let mut bmp280 = Bmp280::new(i2c.clone(), NoopDelay, addr);

        block_on(bmp280.init()).unwrap();
        let m = block_on(bmp280.measure()).unwrap();
        assert!((m.temperature_c - 25.08).abs() < 0.001, "{m:?}");
        assert!((m.pressure_pa - 100_653.25).abs() < 0.01, "{m:?}");
        i2c.done();
    }

    #[test]
    fn rejects_unknown_chip_and_uninitialised_use() {
        let mut i2c = Mock::new(&[Transaction::write_read(
            ADDRESS_PRIMARY,
            vec![REG_CHIP_ID],
            vec![0x55],
        )]);
        let mut bmp280 = Bmp280::new(i2c.clone(), NoopDelay, ADDRESS_PRIMARY);

        assert_eq!(block_on(bmp280.init()), Err(Error::UnsupportedChip(0x55)));
        assert_eq!(block_on(bmp280.measure()), Err(Error::NotInitialized));
        i2c.done();
    }

    #[test]
    fn measurement_time_matches_datasheet() {
        // Datasheet table 13: standard resolution (t x1, p x4) is 13.3 ms max.
        assert_eq!(Config::default().max_measurement_time_us(), 13_325);
        let ultra = Config {
            temperature: Oversampling::X2,
            pressure: Oversampling::X16,
            filter: Filter::Off,
        };
        // Ultra high resolution: 43.2 ms max.
        assert_eq!(ultra.max_measurement_time_us(), 43_225);
    }
}
