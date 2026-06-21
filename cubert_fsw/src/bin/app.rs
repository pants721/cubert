#![no_main]
#![no_std]
#![feature(type_alias_impl_trait)]

use cubert as _;

#[rtic::app(
    device = stm32f4xx_hal::pac,
    peripherals = true,
    dispatchers = [USART1],
)]
mod app {
    use cubert::{SensorData, faults};
    use rtic_monotonics::stm32::prelude::*;
    use stm32f4xx_hal::{
        adc::{Adc, config::{AdcConfig, SampleTime}},
        gpio::{Analog, Edge, Input, Output, PA1, PA5, PC13, PushPull},
        i2c::I2c,
        pac::{ADC1, I2C1},
        prelude::*,
        rcc::Config,
    };

    stm32_tim2_monotonic!(Mono, 1_000_000);

    #[shared]
    struct Shared {
        led: PA5<Output<PushPull>>,
        sensor_data: SensorData,
    }

    #[local]
    struct Local {
        syscfg: stm32f4xx_hal::syscfg::SysCfg,
        button: PC13<Input>,
        i2c1: I2c<I2C1>,
        adc: Adc<ADC1>,
        thermistor_pin: PA1<Analog>,
    }

    #[init]
    fn init(cx: init::Context) -> (Shared, Local) {
        defmt::info!("init");

        let dp = cx.device;
        let mut rcc = dp.RCC.freeze(Config::hsi().sysclk(48.MHz()));

        Mono::start(48_000_000);

        let gpioa = dp.GPIOA.split(&mut rcc);
        let gpiob = dp.GPIOB.split(&mut rcc);
        let gpioc = dp.GPIOC.split(&mut rcc);

        let mut led = gpioa.pa5.into_push_pull_output();
        led.set_low();

        let mut button = gpioc.pc13.into_pull_up_input();
        let mut syscfg = dp.SYSCFG.constrain(&mut rcc);
        let mut exti = dp.EXTI;
        button.make_interrupt_source(&mut syscfg);
        button.enable_interrupt(&mut exti);
        button.trigger_on_edge(&mut exti, Edge::Falling);

        let adc = Adc::new(dp.ADC1, true, AdcConfig::default(), &mut rcc);
        let thermistor_pin = gpioa.pa1.into_analog();

        let scl = gpiob.pb8.into_alternate::<4>().set_open_drain();
        let sda = gpiob.pb9.into_alternate::<4>().set_open_drain();
        let i2c1 = I2c::new(dp.I2C1, (scl, sda), 100.kHz(), &mut rcc);

        read_imu::spawn().ok();
        read_thermistor::spawn().ok();
        log_sensor_data::spawn().ok();
        update_status_led::spawn().ok();

        faults::set(faults::FaultFlags::OVERCURRENT);

        (
            Shared { led, sensor_data: SensorData::default() },
            Local { syscfg, button, i2c1, adc, thermistor_pin },
        )
    }

    #[idle]
    fn idle(_: idle::Context) -> ! {
        defmt::info!("idle");
        loop {
            continue;
        }
    }

    #[task(priority = 1, local = [i2c1], shared = [sensor_data])]
    async fn read_imu(mut cx: read_imu::Context) {
        cubert::imu::set_config_mode(cx.local.i2c1).ok();
        Mono::delay(25u64.millis()).await;
        cubert::imu::set_ndof_mode(cx.local.i2c1).ok();
        Mono::delay(700u64.millis()).await;

        loop {
            if let Some(imu_data) = cubert::imu::read_euler(cx.local.i2c1) {
                cx.shared.sensor_data.lock(|d| {
                    d.imu_data.yaw = imu_data.yaw;
                    d.imu_data.roll = imu_data.roll;
                    d.imu_data.pitch = imu_data.pitch;
                });
            }

            Mono::delay(10u64.millis()).await;
        }
    }

    #[task(priority = 1, local = [adc, thermistor_pin], shared = [sensor_data])]
    async fn read_thermistor(mut cx: read_thermistor::Context) {
        const R_PULLUP: f32 = 10_000.0;
        const VCC_MV: f32 = 3300.0;

        loop {
            let raw = cx.local.adc.convert(cx.local.thermistor_pin, SampleTime::Cycles_480);
            let mv = cx.local.adc.sample_to_millivolts(raw) as f32;

            let r_ntc = R_PULLUP * mv / (VCC_MV - mv);
            let temp_c = cubert::thermistor::resistance_to_temp_c(r_ntc);

            cx.shared.sensor_data.lock(|d| {
                d.temp_c = temp_c;
            });

            Mono::delay(500u64.millis()).await;
        }
    }

    #[task(priority = 1, shared = [sensor_data])]
    async fn log_sensor_data(mut cx: log_sensor_data::Context) {
        loop {
            cx.shared.sensor_data.lock(|d| {
                defmt::info!("{}", d);
            });

            Mono::delay(100u64.millis()).await;
        }
    }

    #[task(priority = 1, shared = [led])]
    async fn update_status_led(mut cx: update_status_led::Context) {
        loop {
            if faults::any() {
                // toggle LED
                cx.shared.led.lock(|l| l.toggle());
            } else {
                cx.shared.led.lock(|l| l.set_high());
            }

            Mono::delay(500u64.millis()).await;
        }
    }
}
