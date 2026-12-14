//! Async driver for the Aosong AGS10 MEMS TVOC sensor.
//!
//! Implements the I²C protocol from the datasheet: TVOC acquisition, sensor
//! resistance, firmware version, the three zero-point calibration modes and
//! changing the (persistent) slave address.
//!
//! # Timing
//!
//! * The bus must run at **15 kHz or less**.
//! * The sensor needs **30 ms** between commands. The driver enforces this by
//!   waiting [`COMMAND_INTERVAL_MS`] after every transaction (asynchronously,
//!   so the bus and executor stay free for other work).
//! * TVOC must not be read more often than once every
//!   [`MIN_READ_INTERVAL_MS`]. That is left to the application.
//! * After power-up the sensor pre-heats for roughly [`PREHEAT_SECS`]. During
//!   that time [`Status::is_ready`] returns `false` and the TVOC value is not
//!   meaningful.
//!
//! # Example
//!
//! ```no_run
//! # async fn demo<I: embedded_hal_async::i2c::I2c, D: embedded_hal_async::delay::DelayNs>(i2c: I, delay: D)
//! # -> Result<(), qsen_drivers::ags10::Error<I::Error>> {
//! use qsen_drivers::ags10::Ags10;
//!
//! let mut ags10 = Ags10::new(i2c, delay);
//! let reading = ags10.read_tvoc().await?;
//! if reading.status.is_ready() {
//!     // reading.tvoc_ppb is valid
//! }
//! # Ok(()) }
//! ```

use embedded_hal_async::{delay::DelayNs, i2c::I2c};

use crate::crc8;

/// Default 7-bit I²C address.
pub const DEFAULT_ADDRESS: u8 = 0x1A;
/// Minimum gap between two commands, in milliseconds.
pub const COMMAND_INTERVAL_MS: u32 = 30;
/// Minimum gap between two TVOC acquisitions, in milliseconds.
pub const MIN_READ_INTERVAL_MS: u32 = 1_500;
/// Typical pre-heat time after power-up, in seconds.
pub const PREHEAT_SECS: u32 = 120;

const REG_TVOC: u8 = 0x00;
const REG_CALIBRATION: u8 = 0x01;
const REG_VERSION: u8 = 0x11;
const REG_RESISTANCE: u8 = 0x20;
const REG_ADDRESS: u8 = 0x21;

/// Driver error.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Error<E> {
    /// The underlying I²C transaction failed.
    I2c(E),
    /// The response failed its CRC-8 check.
    Crc,
    /// The address passed to [`Ags10::set_address`] is not a valid 7-bit
    /// address.
    InvalidAddress,
}

/// Status byte returned with each TVOC reading.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Status(pub u8);

impl Status {
    /// `true` when the reading is valid. The RDY bit (bit 0) is set while the
    /// sensor is pre-heating or has no data yet.
    pub fn is_ready(self) -> bool {
        self.0 & 0x01 == 0
    }

    /// Unit code from bits 1..=3. `0` means ppb, the only unit the AGS10
    /// currently reports.
    pub fn unit(self) -> u8 {
        (self.0 >> 1) & 0x07
    }
}

/// A TVOC reading.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Reading {
    /// Total volatile organic compounds, in parts per billion.
    pub tvoc_ppb: u32,
    /// Status reported alongside the value.
    pub status: Status,
}

/// AGS10 driver.
pub struct Ags10<I2C, D> {
    i2c: I2C,
    delay: D,
    address: u8,
}

impl<I2C: I2c, D: DelayNs> Ags10<I2C, D> {
    /// Creates a driver for a sensor at [`DEFAULT_ADDRESS`].
    pub fn new(i2c: I2C, delay: D) -> Self {
        Self::with_address(i2c, delay, DEFAULT_ADDRESS)
    }

    /// Creates a driver for a sensor at a custom 7-bit address.
    pub fn with_address(i2c: I2C, delay: D, address: u8) -> Self {
        Self {
            i2c,
            delay,
            address,
        }
    }

    /// The 7-bit address this driver talks to.
    pub fn address(&self) -> u8 {
        self.address
    }

    /// Releases the bus and delay provider.
    pub fn release(self) -> (I2C, D) {
        (self.i2c, self.delay)
    }

    /// Reads the TVOC concentration and status byte.
    pub async fn read_tvoc(&mut self) -> Result<Reading, Error<I2C::Error>> {
        let buf = self.read_register(REG_TVOC).await?;
        Ok(Reading {
            status: Status(buf[0]),
            tvoc_ppb: u32::from_be_bytes([0, buf[1], buf[2], buf[3]]),
        })
    }

    /// Reads the sensing element's resistance, in units of 0.1 kΩ.
    pub async fn read_resistance(&mut self) -> Result<u32, Error<I2C::Error>> {
        let buf = self.read_register(REG_RESISTANCE).await?;
        Ok(u32::from_be_bytes([buf[0], buf[1], buf[2], buf[3]]))
    }

    /// Reads the firmware version.
    pub async fn read_version(&mut self) -> Result<u8, Error<I2C::Error>> {
        let buf = self.read_register(REG_VERSION).await?;
        Ok(buf[3])
    }

    /// Resets the zero point to the factory value.
    pub async fn calibrate_factory(&mut self) -> Result<(), Error<I2C::Error>> {
        self.write_register(REG_CALIBRATION, [0x00, 0x0C, 0xFF, 0xFF])
            .await
    }

    /// Sets the zero point to the currently measured resistance. Only do
    /// this in clean air.
    pub async fn calibrate_current_resistance(&mut self) -> Result<(), Error<I2C::Error>> {
        self.write_register(REG_CALIBRATION, [0x00, 0x0C, 0x00, 0x00])
            .await
    }

    /// Sets the zero point to a given resistance, in units of 0.1 kΩ.
    pub async fn calibrate_with_resistance(
        &mut self,
        resistance: u16,
    ) -> Result<(), Error<I2C::Error>> {
        let [hi, lo] = resistance.to_be_bytes();
        self.write_register(REG_CALIBRATION, [0x00, 0x0C, hi, lo])
            .await
    }

    /// Permanently changes the sensor's 7-bit I²C address. The change takes
    /// effect immediately, survives power cycles, and the driver switches to
    /// the new address.
    pub async fn set_address(&mut self, new_address: u8) -> Result<(), Error<I2C::Error>> {
        if new_address > 0x7F {
            return Err(Error::InvalidAddress);
        }
        let inverted = !new_address;
        self.write_register(REG_ADDRESS, [new_address, inverted, new_address, inverted])
            .await?;
        self.address = new_address;
        Ok(())
    }

    async fn read_register(&mut self, register: u8) -> Result<[u8; 5], Error<I2C::Error>> {
        let mut buf = [0u8; 5];
        let result = self
            .i2c
            .write_read(self.address, &[register], &mut buf)
            .await;
        self.delay.delay_ms(COMMAND_INTERVAL_MS).await;
        result.map_err(Error::I2c)?;

        if crc8(&buf[..4]) != buf[4] {
            return Err(Error::Crc);
        }
        Ok(buf)
    }

    async fn write_register(
        &mut self,
        register: u8,
        payload: [u8; 4],
    ) -> Result<(), Error<I2C::Error>> {
        let mut frame = [0u8; 6];
        frame[0] = register;
        frame[1..5].copy_from_slice(&payload);
        frame[5] = crc8(&payload);

        let result = self.i2c.write(self.address, &frame).await;
        self.delay.delay_ms(COMMAND_INTERVAL_MS).await;
        result.map_err(Error::I2c)
    }
}

#[cfg(test)]
mod tests {
    use embassy_futures::block_on;
    use embedded_hal_mock::eh1::delay::NoopDelay;
    use embedded_hal_mock::eh1::i2c::{Mock, Transaction};

    use super::*;

    fn with_crc(data: [u8; 4]) -> [u8; 5] {
        [data[0], data[1], data[2], data[3], crc8(&data)]
    }

    #[test]
    fn reads_tvoc() {
        let response = with_crc([0x00, 0x00, 0x01, 0x2C]);
        let mut i2c = Mock::new(&[Transaction::write_read(
            DEFAULT_ADDRESS,
            vec![REG_TVOC],
            response.to_vec(),
        )]);
        let mut ags10 = Ags10::new(i2c.clone(), NoopDelay);

        let reading = block_on(ags10.read_tvoc()).unwrap();
        assert_eq!(reading.tvoc_ppb, 300);
        assert!(reading.status.is_ready());
        assert_eq!(reading.status.unit(), 0);
        i2c.done();
    }

    #[test]
    fn reports_preheat() {
        let response = with_crc([0x01, 0x00, 0x00, 0x00]);
        let mut i2c = Mock::new(&[Transaction::write_read(
            DEFAULT_ADDRESS,
            vec![REG_TVOC],
            response.to_vec(),
        )]);
        let mut ags10 = Ags10::new(i2c.clone(), NoopDelay);

        let reading = block_on(ags10.read_tvoc()).unwrap();
        assert!(!reading.status.is_ready());
        i2c.done();
    }

    #[test]
    fn rejects_bad_crc() {
        let mut response = with_crc([0x00, 0x00, 0x01, 0x2C]);
        response[4] ^= 0xFF;
        let mut i2c = Mock::new(&[Transaction::write_read(
            DEFAULT_ADDRESS,
            vec![REG_TVOC],
            response.to_vec(),
        )]);
        let mut ags10 = Ags10::new(i2c.clone(), NoopDelay);

        assert_eq!(block_on(ags10.read_tvoc()), Err(Error::Crc));
        i2c.done();
    }

    #[test]
    fn reads_resistance_and_version() {
        let mut i2c = Mock::new(&[
            Transaction::write_read(
                DEFAULT_ADDRESS,
                vec![REG_RESISTANCE],
                with_crc([0x00, 0x00, 0x1C, 0xBC]).to_vec(),
            ),
            Transaction::write_read(
                DEFAULT_ADDRESS,
                vec![REG_VERSION],
                with_crc([0x00, 0x00, 0x00, 0x0B]).to_vec(),
            ),
        ]);
        let mut ags10 = Ags10::new(i2c.clone(), NoopDelay);

        assert_eq!(block_on(ags10.read_resistance()).unwrap(), 0x1CBC);
        assert_eq!(block_on(ags10.read_version()).unwrap(), 0x0B);
        i2c.done();
    }

    #[test]
    fn writes_calibration_frames() {
        let payload = [0x00, 0x0C, 0x1C, 0xBC];
        let mut i2c = Mock::new(&[Transaction::write(
            DEFAULT_ADDRESS,
            vec![REG_CALIBRATION, 0x00, 0x0C, 0x1C, 0xBC, crc8(&payload)],
        )]);
        let mut ags10 = Ags10::new(i2c.clone(), NoopDelay);

        block_on(ags10.calibrate_with_resistance(0x1CBC)).unwrap();
        i2c.done();
    }

    #[test]
    fn changes_address() {
        let payload = [0x2A, 0xD5, 0x2A, 0xD5];
        let mut i2c = Mock::new(&[
            Transaction::write(
                DEFAULT_ADDRESS,
                vec![REG_ADDRESS, 0x2A, 0xD5, 0x2A, 0xD5, crc8(&payload)],
            ),
            Transaction::write_read(0x2A, vec![REG_VERSION], with_crc([0, 0, 0, 1]).to_vec()),
        ]);
        let mut ags10 = Ags10::new(i2c.clone(), NoopDelay);

        block_on(ags10.set_address(0x2A)).unwrap();
        assert_eq!(ags10.address(), 0x2A);
        block_on(ags10.read_version()).unwrap();
        assert_eq!(
            block_on(ags10.set_address(0x80)),
            Err(Error::InvalidAddress)
        );
        i2c.done();
    }
}
