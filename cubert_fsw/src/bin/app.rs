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
    use cubert::SensorData;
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

        // setup up built in LED
        let mut led = gpioa.pa5.into_push_pull_output();
        led.set_low();

        // Set up button
        let mut button = gpioc.pc13.into_pull_up_input();
        let mut syscfg = dp.SYSCFG.constrain(&mut rcc);
        let mut exti = dp.EXTI;
        button.make_interrupt_source(&mut syscfg);
        button.enable_interrupt(&mut exti);
        button.trigger_on_edge(&mut exti, Edge::Falling);

        // set up adc
        let thermistor_pin = gpioa.pa1.into_analog();
        let adc = Adc::new(dp.ADC1, true, AdcConfig::default(), &mut rcc);

        // set up i2c
        let scl = gpiob.pb8.into_alternate::<4>().set_open_drain();
        let sda = gpiob.pb9.into_alternate::<4>().set_open_drain();
        let i2c1 = I2c::new(dp.I2C1, (scl, sda), 100.kHz(), &mut rcc);

        task1::spawn().ok();
        read_imu::spawn().ok();
        read_thermistor::spawn().ok();

        log_sensor_data::spawn().ok();

        (
            Shared { 
                led,
                sensor_data: SensorData::default(),
            },
            Local { 
                syscfg, 
                button, 
                i2c1, 
                adc, 
                thermistor_pin 
            },
        )
    }

    #[idle]
    fn idle(_: idle::Context) -> ! {
        defmt::info!("idle");
        loop {
            continue;
        }
    }

    #[task(priority = 1)]
    async fn task1(_cx: task1::Context) {
        defmt::info!("Hello from task1!");
    }

    /// Reads BNO055 Euler angles at 100 Hz via I2C1 (PB8=SCL, PB9=SDA, addr=0x28).
    #[task(priority = 1, local = [i2c1], shared = [sensor_data])]
    async fn read_imu(mut cx: read_imu::Context) {
        const ADDR: u8 = 0x28;
        const OPR_MODE: u8 = 0x3D;
        const EUL_START: u8 = 0x1A;

        // Switch to CONFIG mode then NDOF fusion mode
        cx.local.i2c1.write(ADDR, &[OPR_MODE, 0x00]).ok();
        Mono::delay(25u64.millis()).await;
        cx.local.i2c1.write(ADDR, &[OPR_MODE, 0x0C]).ok();
        Mono::delay(700u64.millis()).await;

        loop {
            let mut buf = [0u8; 6];
            if cx.local.i2c1.write_read(ADDR, &[EUL_START], &mut buf).is_ok() {
                let roll  = i16::from_le_bytes([buf[2], buf[3]]) as f32 / 16.0;
                let pitch = i16::from_le_bytes([buf[4], buf[5]]) as f32 / 16.0;
                let yaw   = i16::from_le_bytes([buf[0], buf[1]]) as f32 / 16.0;

                // update sensor data buffer
                cx.shared.sensor_data.lock(|d| {
                    d.imu_data.roll = roll;
                    d.imu_data.pitch = pitch;
                    d.imu_data.yaw = yaw;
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

            // update sensor data buffer
            cx.shared.sensor_data.lock(|d| {
                d.temp_c = temp_c;
            });

            Mono::delay(500u64.millis()).await;
        }
    }

    #[task(binds = EXTI15_10, priority = 2, shared = [led], local = [button])]
    fn on_btn_press(mut cx: on_btn_press::Context) {
        defmt::info!("Button pressed!");
        cx.local.button.clear_interrupt_pending_bit();
        cx.shared.led.lock(|led_pin| led_pin.toggle());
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
}
