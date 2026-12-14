//! Async, `no_std` drivers for sensors on the Qsen-07 board.
//!
//! * [`aht20`]: Aosong AHT20 temperature and humidity sensor.
//! * [`ags10`]: Aosong AGS10 MEMS TVOC sensor.
//! * [`bh1750`]: ROHM BH1750FVI ambient light sensor.
//! * [`bmp280`]: Bosch BMP280 pressure and temperature sensor.
//!
//! Both drivers are generic over [`embedded_hal_async::i2c::I2c`] and
//! [`embedded_hal_async::delay::DelayNs`], so they work with any async HAL and
//! with shared-bus wrappers such as `embassy_embedded_hal::shared_bus`.

#![cfg_attr(not(test), no_std)]
#![deny(missing_docs)]

pub mod ags10;
pub mod aht20;
pub mod bh1750;
pub mod bmp280;

/// CRC-8 used by Aosong sensors: polynomial 0x31, initial value 0xFF, no
/// reflection, no final XOR.
pub(crate) fn crc8(data: &[u8]) -> u8 {
    let mut crc = 0xFFu8;
    for &byte in data {
        crc ^= byte;
        for _ in 0..8 {
            crc = if crc & 0x80 != 0 {
                (crc << 1) ^ 0x31
            } else {
                crc << 1
            };
        }
    }
    crc
}

#[cfg(test)]
mod tests {
    #[test]
    fn crc8_matches_datasheet_example() {
        // The Sensirion/Aosong CRC-8 check value for 0xBEEF is 0x92.
        assert_eq!(super::crc8(&[0xBE, 0xEF]), 0x92);
    }
}
