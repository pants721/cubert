#![no_main]
#![no_std]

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
        pac::{ADC1, I2C1, USART2},
        prelude::*,
        rcc::Config, serial,
    };

    stm32_tim2_monotonic!(Mono, 1_000_000);

    const IMU_POLL_MS: u64 = 10;
    const THERMISTOR_POLL_MS: u64 = 500;
    const SENSOR_LOG_MS: u64 = 100;
    const TELEMETRY_TX_MS: u64 = 100;
    const STATUS_LED_MS: u64 = 500;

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
        tx: serial::Tx<USART2>,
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

        let tx_pin = gpioa.pa2.into_alternate::<7>();
        let tx = serial::Serial::tx(dp.USART2, tx_pin, 115200.bps(), &mut rcc).unwrap();

        read_imu::spawn().ok();
        read_thermistor::spawn().ok();
        log_sensor_data::spawn().ok();
        update_status_led::spawn().ok();
        transmit_telemetry::spawn().ok();

        faults::set(faults::FaultFlags::OVERCURRENT);

        (
            Shared { led, sensor_data: SensorData::default() },
            Local { syscfg, button, i2c1, adc, thermistor_pin, tx },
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
        match cubert::imu::init(&mut cx.local.i2c1, &mut Mono).await {
            Ok(_) => defmt::info!("IMU init ok"),
            Err(_) => defmt::error!("IMU init failed"),
        }

        loop {
            if let Ok(data) = cubert::imu::read_sensor_data(&mut cx.local.i2c1).await {
                cx.shared.sensor_data.lock(|d| {
                    d.imu_data = data;
                });
            }

            Mono::delay(IMU_POLL_MS.millis()).await;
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

            Mono::delay(THERMISTOR_POLL_MS.millis()).await;
        }
    }

    #[task(priority = 1, shared = [sensor_data])]
    async fn log_sensor_data(mut cx: log_sensor_data::Context) {
        loop {
            cx.shared.sensor_data.lock(|d| {
                defmt::info!("{}", d);
            });

            Mono::delay(SENSOR_LOG_MS.millis()).await;
        }
    }

    #[task(priority = 1, local = [tx], shared = [sensor_data])]
    async fn transmit_telemetry(mut cx: transmit_telemetry::Context) {
        use cubert::telemetry::TelemetryPacket;
        use embedded_hal_nb::serial::Write as _;
        use postcard::experimental::max_size::MaxSize;

        loop {
            let packet = cx.shared.sensor_data.lock(|d| TelemetryPacket {
                accel: d.imu_data.sensor_data.accel,
                mag: d.imu_data.sensor_data.mag,
                gyro: d.imu_data.sensor_data.gyro,
                temp_c: d.temp_c,
            });

            let mut buf = [0u8; TelemetryPacket::POSTCARD_MAX_SIZE + 2];
            if let Ok(bytes) = postcard::to_slice_cobs(&packet, &mut buf) {
                for &byte in bytes.iter() {
                    nb::block!(cx.local.tx.write(byte)).ok();
                }
            }

            Mono::delay(TELEMETRY_TX_MS.millis()).await;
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

            Mono::delay(STATUS_LED_MS.millis()).await;
        }
    }
}
