#[derive(Debug, Default, defmt::Format)]
pub struct ImuData {
    pub roll: f32,
    pub pitch: f32,
    pub yaw: f32,
}

#[derive(Debug, Default, defmt::Format)]
pub struct SensorData {
    pub temp_c: f32,
    pub imu_data: ImuData,
}
