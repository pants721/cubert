use postcard::experimental::max_size::MaxSize;
use serde::{Deserialize, Serialize};

use crate::{
    commands::CmdStatus,
    state::State,
    vec::{Vec3, Vec4},
};

#[derive(Serialize, Deserialize, Debug, PartialEq, MaxSize)]
pub struct TelemetryPacket {
    pub seq_num: u32,
    pub timestamp_us: u64,

    pub state: State,
    pub fault_flags: u32,

    // Sensor data
    pub accel: Vec3<i16>,
    pub mag: Vec3<i16>,
    pub gyro: Vec3<i16>,
    pub attitude_quat: Vec4<i16>,
    pub temp_c: f32,

    pub last_cmd_status: CmdStatus,
}
