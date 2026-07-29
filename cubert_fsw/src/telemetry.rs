use postcard::experimental::max_size::MaxSize;
use serde::{Deserialize, Serialize};

use crate::state::State;

#[derive(Serialize, Deserialize, Debug, PartialEq, MaxSize)]
pub struct TelemetryPacket {
    pub seq_num: u32,

    pub state: State,
    pub fault_flags: u32,

    // Sensor data
    pub accel: [i16; 3],
    pub mag: [i16; 3],
    pub gyro: [i16; 3],
    pub temp_c: f32,
}
