//! Async driver for the ROHM BH1750FVI ambient light sensor.
//!
//! Supports one-time and continuous measurements in all three resolution
//! modes, and changing the measurement time register (MTreg) to trade range
//! for sensitivity, e.g. to compensate for a tinted window.
//!
//! # Example
//!
//! ```no_run
//! # async fn demo<I: embedded_hal_async::i2c::I2c, D: embedded_hal_async::delay::DelayNs>(i2c: I, delay: D)
//! # -> Result<(), qsen_drivers::bh1750::Error<I::Error>> {
//! use qsen_drivers::bh1750::{Bh1750, Resolution};
//!
//! let mut bh1750 = Bh1750::new(i2c, delay);
//! let lux = bh1750.one_time_measurement(Resolution::High).await?;
//! # Ok(()) }
//! ```

use embedded_hal_async::{delay::DelayNs, i2c::I2c};

/// Address when the ADDR pin is low (the common default).
pub const ADDRESS_LOW: u8 = 0x23;
/// Address when the ADDR pin is high.
pub const ADDRESS_HIGH: u8 = 0x5C;

/// Default measurement time register value.
pub const DEFAULT_MTREG: u8 = 69;
/// Smallest allowed measurement time register value.
pub const MIN_MTREG: u8 = 31;
/// Largest allowed measurement time register value.
pub const MAX_MTREG: u8 = 254;

const POWER_DOWN: u8 = 0x00;
const POWER_ON: u8 = 0x01;
const RESET: u8 = 0x07;
const MTREG_HIGH: u8 = 0x40;
const MTREG_LOW: u8 = 0x60;

/// Driver error.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Error<E> {
    /// The underlying I²C transaction failed.
    I2c(E),
    /// The measurement time register value is outside
    /// [`MIN_MTREG`]..=[`MAX_MTREG`].
    InvalidMeasurementTime,
}

/// Measurement resolution.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Resolution {
    /// 1 lx resolution (at default MTreg), 180 ms max.
    High,
    /// 0.5 lx resolution (at default MTreg), 180 ms max.
    High2,
    /// 4 lx resolution (at default MTreg), 24 ms max.
    Low,
}

impl Resolution {
    const fn one_time_instruction(self) -> u8 {
        match self {
            Resolution::High => 0x20,
            Resolution::High2 => 0x21,
            Resolution::Low => 0x23,
        }
    }

    const fn continuous_instruction(self) -> u8 {
        match self {
            Resolution::High => 0x10,
            Resolution::High2 => 0x11,
            Resolution::Low => 0x13,
        }
    }

    /// Maximum conversion time at the default MTreg, from the datasheet.
    const fn max_time_ms(self) -> u32 {
        match self {
            Resolution::High | Resolution::High2 => 180,
            Resolution::Low => 24,
        }
    }
}

/// BH1750 driver.
pub struct Bh1750<I2C, D> {
    i2c: I2C,
    delay: D,
    address: u8,
    mtreg: u8,
}

impl<I2C: I2c, D: DelayNs> Bh1750<I2C, D> {
    /// Creates a driver for a sensor at [`ADDRESS_LOW`].
    pub fn new(i2c: I2C, delay: D) -> Self {
        Self::with_address(i2c, delay, ADDRESS_LOW)
    }

    /// Creates a driver for a sensor at a custom 7-bit address.
    pub fn with_address(i2c: I2C, delay: D, address: u8) -> Self {
        Self {
            i2c,
            delay,
            address,
            mtreg: DEFAULT_MTREG,
        }
    }

    /// Releases the bus and delay provider.
    pub fn release(self) -> (I2C, D) {
        (self.i2c, self.delay)
    }

    /// Powers the sensor on and waits for a measurement command.
    pub async fn power_on(&mut self) -> Result<(), Error<I2C::Error>> {
        self.command(POWER_ON).await
    }

    /// Powers the sensor down.
    pub async fn power_down(&mut self) -> Result<(), Error<I2C::Error>> {
        self.command(POWER_DOWN).await
    }

    /// Clears the data register. Only valid while powered on.
    pub async fn reset(&mut self) -> Result<(), Error<I2C::Error>> {
        self.command(RESET).await
    }

    /// The current measurement time register value.
    pub fn measurement_time(&self) -> u8 {
        self.mtreg
    }

    /// Sets the measurement time register. Larger values increase sensitivity
    /// (and conversion time) proportionally; [`DEFAULT_MTREG`] is 69.
    pub async fn set_measurement_time(&mut self, mtreg: u8) -> Result<(), Error<I2C::Error>> {
        if !(MIN_MTREG..=MAX_MTREG).contains(&mtreg) {
            return Err(Error::InvalidMeasurementTime);
        }
        self.command(MTREG_HIGH | (mtreg >> 5)).await?;
        self.command(MTREG_LOW | (mtreg & 0x1F)).await?;
        self.mtreg = mtreg;
        Ok(())
    }

    /// Worst-case conversion time for `resolution` at the current MTreg.
    pub fn measurement_time_ms(&self, resolution: Resolution) -> u32 {
        (resolution.max_time_ms() * u32::from(self.mtreg)).div_ceil(u32::from(DEFAULT_MTREG))
    }

    /// Takes a single measurement and returns illuminance in lux. The sensor
    /// powers down automatically afterwards.
    pub async fn one_time_measurement(
        &mut self,
        resolution: Resolution,
    ) -> Result<f32, Error<I2C::Error>> {
        self.command(resolution.one_time_instruction()).await?;
        self.delay
            .delay_ms(self.measurement_time_ms(resolution))
            .await;
        self.read_lux(resolution).await
    }

    /// Starts continuous measurements. Read them with [`Self::read_lux`] no
    /// more often than [`Self::measurement_time_ms`].
    pub async fn start_continuous(
        &mut self,
        resolution: Resolution,
    ) -> Result<(), Error<I2C::Error>> {
        self.command(resolution.continuous_instruction()).await
    }

    /// Reads the latest result and converts it to lux. `resolution` must match
    /// the mode the measurement was started in.
    pub async fn read_lux(&mut self, resolution: Resolution) -> Result<f32, Error<I2C::Error>> {
        let mut buf = [0u8; 2];
        self.i2c
            .read(self.address, &mut buf)
            .await
            .map_err(Error::I2c)?;
        Ok(self.raw_to_lux(u16::from_be_bytes(buf), resolution))
    }

    fn raw_to_lux(&self, raw: u16, resolution: Resolution) -> f32 {
        // Datasheet: lux = count / 1.2 at MTreg 69, scaled by 69 / MTreg, and
        // halved in H-resolution mode 2.
        let mut lux = f32::from(raw) / 1.2 * f32::from(DEFAULT_MTREG) / f32::from(self.mtreg);
        if resolution == Resolution::High2 {
            lux /= 2.0;
        }
        lux
    }

    async fn command(&mut self, instruction: u8) -> Result<(), Error<I2C::Error>> {
        self.i2c
            .write(self.address, &[instruction])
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

    #[test]
    fn one_time_high_resolution() {
        let mut i2c = Mock::new(&[
            Transaction::write(ADDRESS_LOW, vec![0x20]),
            Transaction::read(ADDRESS_LOW, vec![0x01, 0x2C]),
        ]);
        let mut bh1750 = Bh1750::new(i2c.clone(), NoopDelay);

        let lux = block_on(bh1750.one_time_measurement(Resolution::High)).unwrap();
        assert!((lux - 250.0).abs() < 0.01, "{lux}");
        i2c.done();
    }

    #[test]
    fn one_time_high_resolution_2_halves_value() {
        let mut i2c = Mock::new(&[
            Transaction::write(ADDRESS_HIGH, vec![0x21]),
            Transaction::read(ADDRESS_HIGH, vec![0x01, 0x2C]),
        ]);
        let mut bh1750 = Bh1750::with_address(i2c.clone(), NoopDelay, ADDRESS_HIGH);

        let lux = block_on(bh1750.one_time_measurement(Resolution::High2)).unwrap();
        assert!((lux - 125.0).abs() < 0.01, "{lux}");
        i2c.done();
    }

    #[test]
    fn measurement_time_register_scales_result_and_wait() {
        let mut i2c = Mock::new(&[
            Transaction::write(ADDRESS_LOW, vec![0x40 | (138 >> 5)]),
            Transaction::write(ADDRESS_LOW, vec![0x60 | (138 & 0x1F)]),
            Transaction::write(ADDRESS_LOW, vec![0x23]),
            Transaction::read(ADDRESS_LOW, vec![0x01, 0x2C]),
        ]);
        let mut bh1750 = Bh1750::new(i2c.clone(), NoopDelay);

        block_on(bh1750.set_measurement_time(138)).unwrap();
        assert_eq!(bh1750.measurement_time_ms(Resolution::High), 360);
        assert_eq!(bh1750.measurement_time_ms(Resolution::Low), 48);
        let lux = block_on(bh1750.one_time_measurement(Resolution::Low)).unwrap();
        assert!((lux - 125.0).abs() < 0.01, "{lux}");
        i2c.done();
    }

    #[test]
    fn rejects_out_of_range_measurement_time() {
        let mut i2c = Mock::new(&[]);
        let mut bh1750 = Bh1750::new(i2c.clone(), NoopDelay);

        assert_eq!(
            block_on(bh1750.set_measurement_time(30)),
            Err(Error::InvalidMeasurementTime)
        );
        assert_eq!(
            block_on(bh1750.set_measurement_time(255)),
            Err(Error::InvalidMeasurementTime)
        );
        i2c.done();
    }

    #[test]
    fn power_commands() {
        let mut i2c = Mock::new(&[
            Transaction::write(ADDRESS_LOW, vec![0x01]),
            Transaction::write(ADDRESS_LOW, vec![0x07]),
            Transaction::write(ADDRESS_LOW, vec![0x10]),
            Transaction::read(ADDRESS_LOW, vec![0x00, 0x0C]),
            Transaction::write(ADDRESS_LOW, vec![0x00]),
        ]);
        let mut bh1750 = Bh1750::new(i2c.clone(), NoopDelay);

        block_on(bh1750.power_on()).unwrap();
        block_on(bh1750.reset()).unwrap();
        block_on(bh1750.start_continuous(Resolution::High)).unwrap();
        let lux = block_on(bh1750.read_lux(Resolution::High)).unwrap();
        assert!((lux - 10.0).abs() < 0.01, "{lux}");
        block_on(bh1750.power_down()).unwrap();
        i2c.done();
    }
}
