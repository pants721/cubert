#![no_main]
#![no_std]

use core::sync::atomic::{AtomicUsize, Ordering};
use defmt_brtt as _; // global logger

use panic_probe as _;

use stm32f4xx_hal as _;

// same panicking *behavior* as `panic-probe` but doesn't print a panic message
// this prevents the panic message being printed *twice* when `defmt::panic` is invoked
#[defmt::panic_handler]
fn panic() -> ! {
    cortex_m::asm::udf()
}

static COUNT: AtomicUsize = AtomicUsize::new(0);
defmt::timestamp!("{=usize}", {
    // NOTE(no-CAS) `timestamps` runs with interrupts disabled
    let n = COUNT.load(Ordering::Relaxed);
    COUNT.store(n + 1, Ordering::Relaxed);
    n
});

/// Terminates the application and makes `probe-rs` exit with exit-code = 0
pub fn exit() -> ! {
    loop {
        cortex_m::asm::bkpt();
    }
}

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

pub mod thermistor {
    use micromath::F32Ext;

    const KELVIN_OFFSET_C: f32 = 273.15;
    const REF_TEMP: f32 = 25.0 + KELVIN_OFFSET_C;
    const REF_RESISTANCE: u32 = 10_000;
    const BETA_FACTOR: u32 = 3725;


    // Computed using thermistor beta equation:
    // https://en.wikipedia.org/wiki/Thermistor#B_or_%CE%B2_parameter_equation
    pub fn resistance_to_temp_c(resistance: f32) -> f32 {
        let inv_t: f32 = (1.0 / REF_TEMP) + 
            ((1.0 / BETA_FACTOR as f32) * (resistance / REF_RESISTANCE as f32).ln());

        let temp_k: f32 = 1.0 / inv_t;

        temp_k - KELVIN_OFFSET_C
    }

    pub fn resistance_to_temp_f(resistance: f32) -> f32 {
        let temp_c: f32 = resistance_to_temp_c(resistance);
        celsius_to_fahrenheit(temp_c)
    }

    fn celsius_to_fahrenheit(temp_c: f32) -> f32 {
        (temp_c * 9.0 / 5.0) + 32.0
    }

    fn fahrenheit_to_celsius(temp_f: f32) -> f32 {
        (temp_f - 32.0) * 5.0 / 9.0
    }
}
