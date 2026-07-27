use postcard::experimental::max_size::MaxSize;
use serde::{Deserialize, Serialize};

#[derive(Serialize, Deserialize, Debug, PartialEq, MaxSize)]
pub struct TelemetryPacket {
    pub accel: [i16; 3],
    pub mag: [i16; 3],
    pub gyro: [i16; 3],
    pub temp_c: f32,
}
