use embedded_hal::{
    digital::{InputPin, OutputPin},
    i2c::I2c,
};
use rtic_monotonics::rtic_time::embedded_hal_async::delay::DelayNs;

use crate::vec::{Vec3, Vec4};

const ADDR: u8 = 0x28;

const REG_OPR_MODE: u8 = 0x3D;
const REG_SYS_TRIGGER: u8 = 0x3F;
const REG_SENSOR_START: u8 = 0x08;
const REG_HK_START: u8 = 0x34;

const MODE_CONFIG: u8 = 0x00;
const MODE_NDOF: u8 = 0x0C;
const MODE_AMG: u8 = 0x07;

const RST_SYS: u8 = 0x20;

const T_CONFIG_MS: u32 = 10;
const T_OPMODE_MS: u32 = 25;
const T_RESET_MS: u32 = 700; // BNO055 needs ~650ms after RST_SYS before I2C is ready

// At 48 MHz, 240 cycles ≈ 5 µs — half-period for 100 kHz I2C
const BUS_RECOVERY_HALF_PERIOD_CYCLES: u32 = 240;

const ACCEL_OFFSET: usize = 0;
const MAG_OFFSET: usize = 6;
const GYRO_OFFSET: usize = 12;
const QUAT_OFFSET: usize = 24;

#[derive(Debug, defmt::Format)]
pub enum Error<E> {
    I2c(E),
    BadChipId(u8),
}

impl<E> From<E> for Error<E> {
    fn from(e: E) -> Self {
        Error::I2c(e)
    }
}

/// Parses a buffer into a Vec3 in xyz order
#[inline]
fn parse_vec3(buf: &[u8]) -> Vec3<i16> {
    Vec3::new(
        i16::from_le_bytes([buf[0], buf[1]]),
        i16::from_le_bytes([buf[2], buf[3]]),
        i16::from_le_bytes([buf[4], buf[5]]),
    )
}

/// Parses a buffer into a Vec4 in wxyz order
#[inline]
fn parse_vec4(buf: &[u8]) -> Vec4<i16> {
    Vec4::new(
        i16::from_le_bytes([buf[0], buf[1]]),
        i16::from_le_bytes([buf[2], buf[3]]),
        i16::from_le_bytes([buf[4], buf[5]]),
        i16::from_le_bytes([buf[6], buf[7]]),
    )
}

#[derive(Debug, Default, defmt::Format)]
pub struct ImuSensorData {
    pub accel: Vec3<i16>,
    pub mag: Vec3<i16>,
    pub gyro: Vec3<i16>,
    pub attitude_quat: Vec4<i16>,
}

impl ImuSensorData {
    const DATA_LEN: usize = 32;
}

#[derive(Debug, Default, defmt::Format)]
pub struct ImuHKData {
    pub temp: i8,
    pub calib_stat: u8,
    pub st_result: u8,
    pub int_sta: u8,
    pub sys_clk_status: u8,
    pub sys_status: u8,
    pub sys_err: u8,
}

impl ImuHKData {
    const DATA_LEN: usize = 7;
}

#[derive(Debug, Default, defmt::Format)]
pub struct ImuData {
    pub sensor_data: ImuSensorData,
    pub hk_data: ImuHKData,
}

/// Clocks out any stuck I2C transaction on the bus.
/// Call this with the SCL/SDA pins as open-drain GPIO BEFORE handing them
/// to the I2C peripheral. If SDA is held low by a sensor frozen mid-byte,
/// this pulses SCL up to 9 times to finish the byte, then issues a STOP.
pub fn recover_bus<SCL, SDA>(scl: &mut SCL, sda: &mut SDA)
where
    SCL: OutputPin,
    SDA: OutputPin + InputPin,
{
    let delay = || cortex_m::asm::delay(BUS_RECOVERY_HALF_PERIOD_CYCLES);

    let _ = scl.set_high();
    let _ = sda.set_high();
    delay();

    for _ in 0..9 {
        let _ = scl.set_low();
        delay();
        let _ = scl.set_high();
        delay();
        if sda.is_high().unwrap_or(false) {
            break;
        }
    }

    // STOP condition: SDA low → high while SCL high
    let _ = sda.set_low();
    delay();
    let _ = scl.set_high();
    delay();
    let _ = sda.set_high();
    delay();
}

async fn write_mode<I: I2c, D: DelayNs>(
    i2c: &mut I,
    delay: &mut D,
    mode: u8,
) -> Result<(), I::Error> {
    i2c.write(ADDR, &[REG_OPR_MODE, MODE_CONFIG])?;
    delay.delay_ms(T_CONFIG_MS).await;

    if mode != MODE_CONFIG {
        i2c.write(ADDR, &[REG_OPR_MODE, mode])?;
        delay.delay_ms(T_OPMODE_MS).await;
    }
    Ok(())
}

pub async fn set_config_mode<I: I2c, D: DelayNs>(
    i2c: &mut I,
    delay: &mut D,
) -> Result<(), I::Error> {
    write_mode(i2c, delay, MODE_CONFIG).await
}

pub async fn set_ndof_mode<I: I2c, D: DelayNs>(i2c: &mut I, delay: &mut D) -> Result<(), I::Error> {
    write_mode(i2c, delay, MODE_NDOF).await
}

pub async fn set_amg_mode<I: I2c, D: DelayNs>(i2c: &mut I, delay: &mut D) -> Result<(), I::Error> {
    write_mode(i2c, delay, MODE_AMG).await
}

pub async fn init<I: I2c, D: DelayNs>(i2c: &mut I, delay: &mut D) -> Result<(), Error<I::Error>> {
    // Switch to config mode first so RST_SYS is accepted
    set_config_mode(i2c, delay).await?;
    i2c.write(ADDR, &[REG_SYS_TRIGGER, RST_SYS])?;
    delay.delay_ms(T_RESET_MS).await;
    set_config_mode(i2c, delay).await?;
    set_ndof_mode(i2c, delay).await?;
    Ok(())
}

pub async fn read_sensor_data<I: I2c>(i2c: &mut I) -> Result<ImuData, I::Error> {
    let mut sensor_buf = [0u8; ImuSensorData::DATA_LEN];
    i2c.write_read(ADDR, &[REG_SENSOR_START], &mut sensor_buf)?;

    let sensor_data = ImuSensorData {
        accel: parse_vec3(&sensor_buf[ACCEL_OFFSET..ACCEL_OFFSET + 6]),
        mag: parse_vec3(&sensor_buf[MAG_OFFSET..MAG_OFFSET + 6]),
        gyro: parse_vec3(&sensor_buf[GYRO_OFFSET..GYRO_OFFSET + 6]),
        attitude_quat: parse_vec4(&sensor_buf[QUAT_OFFSET..QUAT_OFFSET + 8]),
    };

    let mut hk_buf = [0u8; ImuHKData::DATA_LEN];
    i2c.write_read(ADDR, &[REG_HK_START], &mut hk_buf)?;

    let hk_data = ImuHKData {
        temp: hk_buf[0] as i8,
        calib_stat: hk_buf[1],
        st_result: hk_buf[2],
        int_sta: hk_buf[3],
        sys_clk_status: hk_buf[4],
        sys_status: hk_buf[5],
        sys_err: hk_buf[6],
    };

    Ok(ImuData {
        sensor_data,
        hk_data,
    })
}
