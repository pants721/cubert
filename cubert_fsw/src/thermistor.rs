use micromath::F32Ext;

pub const OVERHEAT_THRESHOLD_C: f32 = 40.0;
pub const UNDERTEMP_THRESHOLD_C: f32 = -20.0;

const KELVIN_OFFSET: f32 = 273.15;
const REF_TEMP_K: f32 = 25.0 + KELVIN_OFFSET;
const REF_RESISTANCE: f32 = 10_000.0;
const BETA: f32 = 3725.0;

pub fn resistance_to_temp_c(resistance: f32) -> f32 {
    let inv_t = (1.0 / REF_TEMP_K) + (resistance / REF_RESISTANCE).ln() / BETA;

    1.0 / inv_t - KELVIN_OFFSET
}

pub fn resistance_to_temp_f(resistance: f32) -> f32 {
    resistance_to_temp_c(resistance) * 9.0 / 5.0 + 32.0
}
