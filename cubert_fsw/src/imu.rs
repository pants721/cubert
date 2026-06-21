use embedded_hal::i2c::I2c;

use crate::ImuData;

const ADDR: u8 = 0x28;
const OPR_MODE: u8 = 0x3D;
const EUL_START: u8 = 0x1A;

pub fn set_config_mode<I: I2c>(i2c: &mut I) -> Result<(), I::Error> {
    i2c.write(ADDR, &[OPR_MODE, 0x00])
}

pub fn set_ndof_mode<I: I2c>(i2c: &mut I) -> Result<(), I::Error> {
    i2c.write(ADDR, &[OPR_MODE, 0x0C])
}

pub fn read_euler<I: I2c>(i2c: &mut I) -> Option<ImuData> {
    let mut buf = [0u8; 6];
    i2c.write_read(ADDR, &[EUL_START], &mut buf).ok()?;

    let roll = i16::from_le_bytes([buf[2], buf[3]]) as f32 / 16.0;
    let pitch = i16::from_le_bytes([buf[4], buf[5]]) as f32 / 16.0;
    let yaw = i16::from_le_bytes([buf[0], buf[1]]) as f32 / 16.0;

    Some(ImuData {
        roll,
        pitch,
        yaw,
    })
}
