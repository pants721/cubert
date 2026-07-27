use crate::imu::ImuData;

#[derive(Debug, Default, defmt::Format)]
pub struct SensorData {
    pub temp_c: f32,
    pub imu_data: ImuData,
}
