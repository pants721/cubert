#![no_main]
#![no_std]

use cubert_fsw as _;

#[rtic::app(
    device = stm32f4xx_hal::pac,
    peripherals = true,
    dispatchers = [USART1],
)]
mod app {
    use cubert_fsw::{
        commands::{CmdStatus, Command, CommandFrame},
        events::Event,
        faults::{self, FaultFlags},
        imu::{self, ImuData},
        state::State,
        telemetry::TelemetryPacket,
        thermistor,
    };
    use embedded_hal_nb::serial::Write as _;
    use postcard::experimental::max_size::MaxSize;
    use rtic_monotonics::stm32::prelude::*;
    use rtic_sync::{
        channel::{Receiver, Sender},
        make_channel,
    };
    use stm32f4xx_hal::{
        adc::{
            config::{AdcConfig, SampleTime},
            Adc,
        },
        gpio::{Analog, Edge, Input, Output, PushPull, PA1, PA5, PC13},
        i2c::I2c,
        pac::{ADC1, I2C1, USART2},
        prelude::*,
        rcc::Config,
        serial::{self, RxListen},
        watchdog::IndependentWatchdog,
    };
    use strum::AsRefStr;

    stm32_tim2_monotonic!(Mono, 1_000_000);

    const IMU_POLL_MS: u64 = 10;
    const SAFE_IMU_POLL_MS: u64 = 1000;
    const IMU_INIT_RETRY_MS: u64 = 500;
    const THERMISTOR_POLL_MS: u64 = 500;
    const SAFE_THERMISTOR_POLL_MS: u64 = 500;
    const TELEMETRY_TX_MS: u64 = 100;
    const SAFE_TELEMETRY_TX_MS: u64 = 1000;
    const STATUS_LED_MS: u64 = 500;

    const IWDG_TIMEOUT_S: u32 = 5;

    const EVENT_CHANNEL_SIZE: usize = 8;
    const CMD_CHANNEL_SIZE: usize = 8;

    #[shared]
    struct Shared {
        led: PA5<Output<PushPull>>,
        imu_data: ImuData,
        temp_c: f32,
        state: State,
        last_cmd_status: CmdStatus,
    }

    #[local]
    struct Local {
        button: PC13<Input>,
        i2c1: I2c<I2C1>,
        adc: Adc<ADC1>,
        thermistor_pin: PA1<Analog>,
        tx: serial::Tx<USART2>,
        rx: serial::Rx<USART2>,
        therm_sender: Sender<'static, Event, EVENT_CHANNEL_SIZE>,
        imu_sender: Sender<'static, Event, EVENT_CHANNEL_SIZE>,
        cmd_handler_evt_sender: Sender<'static, Event, EVENT_CHANNEL_SIZE>,
        btn_handler_evt_sender: Sender<'static, Event, EVENT_CHANNEL_SIZE>,
        sm_evt_recv: Receiver<'static, Event, EVENT_CHANNEL_SIZE>,
        cmd_sender: Sender<'static, CommandFrame, CMD_CHANNEL_SIZE>,
        cmd_handler_recv: Receiver<'static, CommandFrame, CMD_CHANNEL_SIZE>,
        cmd_buf: [u8; CommandFrame::POSTCARD_MAX_SIZE + 2],
        cmd_buf_len: usize,

        iwdg: IndependentWatchdog,
    }

    #[derive(AsRefStr, Debug)]
    pub enum ResetReason {
        LowPower,
        WindowWatchdog,
        IndependentWatchdog,
        Software,
        PowerOnPowerDown,
        PinReset,
        BrownOut,
        Unknown,
    }

    #[init]
    fn init(cx: init::Context) -> (Shared, Local) {
        defmt::info!("Initializing");

        let dp = cx.device;

        let csr = dp.RCC.csr().read();
        let reason = if csr.lpwrrstf().bit_is_set() {
            ResetReason::LowPower
        } else if csr.wwdgrstf().bit_is_set() {
            ResetReason::WindowWatchdog
        } else if csr.wdgrstf().bit_is_set() {
            ResetReason::IndependentWatchdog
        } else if csr.sftrstf().bit_is_set() {
            ResetReason::Software
        } else if csr.porrstf().bit_is_set() {
            ResetReason::PowerOnPowerDown
        } else if csr.padrstf().bit_is_set() {
            ResetReason::PinReset
        } else if csr.borrstf().bit_is_set() {
            ResetReason::BrownOut
        } else {
            ResetReason::Unknown
        };

        // reset reset flags
        dp.RCC.csr().modify(|_, w| w.rmvf().set_bit());

        defmt::info!("Last reset caused by: {}", reason.as_ref());

        let mut rcc = dp.RCC.freeze(Config::hsi().sysclk(48.MHz()));

        let mut iwdg = IndependentWatchdog::new(dp.IWDG);
        iwdg.start(IWDG_TIMEOUT_S.secs());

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

        let mut scl = gpiob.pb8.into_open_drain_output();
        let mut sda = gpiob.pb9.into_open_drain_output();
        imu::recover_bus(&mut scl, &mut sda);
        let scl = scl.into_alternate::<4>().set_open_drain();
        let sda = sda.into_alternate::<4>().set_open_drain();
        let i2c1 = I2c::new(dp.I2C1, (scl, sda), 100.kHz(), &mut rcc);

        let tx_pin = gpioa.pa2.into_alternate::<7>();
        let rx_pin = gpioa.pa3.into_alternate::<7>();
        let serial =
            serial::Serial::new(dp.USART2, (tx_pin, rx_pin), 115200.bps(), &mut rcc).unwrap(); // XXX: unwrap
        let (tx, mut rx) = serial.split();
        rx.listen();

        let (evt_sender, evt_receiver) = make_channel!(Event, EVENT_CHANNEL_SIZE);
        let (cmd_sender, cmd_receiver) = make_channel!(CommandFrame, CMD_CHANNEL_SIZE);

        update_status_led::spawn().ok();
        read_imu::spawn().ok();
        read_thermistor::spawn().ok();
        transmit_telemetry::spawn().ok();
        run_state_machine::spawn().ok();
        handle_command::spawn().ok();

        (
            Shared {
                led,
                imu_data: ImuData::default(),
                temp_c: 0.0,
                state: State::Boot,
                last_cmd_status: CmdStatus::None,
            },
            Local {
                button,
                i2c1,
                adc,
                thermistor_pin,
                tx,
                rx,
                therm_sender: evt_sender.clone(),
                imu_sender: evt_sender.clone(),
                cmd_handler_evt_sender: evt_sender.clone(),
                btn_handler_evt_sender: evt_sender,
                cmd_sender,
                sm_evt_recv: evt_receiver,
                cmd_handler_recv: cmd_receiver,
                cmd_buf: [0u8; CommandFrame::POSTCARD_MAX_SIZE + 2],
                cmd_buf_len: 0,
                iwdg,
            },
        )
    }

    #[idle(local = [iwdg])]
    fn idle(cx: idle::Context) -> ! {
        loop {
            cx.local.iwdg.feed();
        }
    }

    #[task(priority = 1, local = [i2c1, imu_sender], shared = [state, imu_data])]
    async fn read_imu(mut cx: read_imu::Context) {
        loop {
            match imu::init(&mut cx.local.i2c1, &mut Mono).await {
                Ok(_) => {
                    defmt::info!("IMU init ok");
                    faults::clear(FaultFlags::IMU_INIT_FAIL);
                    cx.local.imu_sender.try_send(Event::ImuReady).ok();
                    break;
                }
                Err(_) => {
                    defmt::warn!("IMU init failed, retrying");
                    faults::set(FaultFlags::IMU_INIT_FAIL);
                    Mono::delay(IMU_INIT_RETRY_MS.millis()).await;
                }
            }
        }

        let mut consecutive_failures: u8 = 0;
        const MAX_IMU_FAILURES: u8 = 5;

        loop {
            match imu::read_sensor_data(&mut cx.local.i2c1).await {
                Ok(data) => {
                    consecutive_failures = 0;

                    if faults::is_set(FaultFlags::IMU_DROPOUT) {
                        defmt::info!("IMU reconnected, reinitializing");
                        cx.shared.imu_data.lock(|d| *d = ImuData::default());
                        match imu::init(&mut cx.local.i2c1, &mut Mono).await {
                            Ok(_) => {
                                if let Ok(fresh) = imu::read_sensor_data(&mut cx.local.i2c1).await {
                                    cx.shared.imu_data.lock(|d| *d = fresh);
                                }
                                faults::clear(FaultFlags::IMU_DROPOUT);
                                cx.local.imu_sender.try_send(Event::FaultCleared).ok();
                            }
                            Err(_) => defmt::warn!("IMU reinit failed"),
                        }
                    } else {
                        cx.shared.imu_data.lock(|d| *d = data);
                    }
                }
                Err(_) => {
                    consecutive_failures = consecutive_failures.saturating_add(1);
                    if consecutive_failures >= MAX_IMU_FAILURES {
                        defmt::warn!(
                            "IMU sensor dropout: {} consecutive failures",
                            consecutive_failures
                        );
                        faults::set(FaultFlags::IMU_DROPOUT);
                        cx.local
                            .imu_sender
                            .try_send(Event::FaultDetected(FaultFlags::IMU_DROPOUT))
                            .ok();
                    }
                }
            }

            let delay_ms = cx.shared.state.lock(|s| match s {
                State::SafeMode => SAFE_IMU_POLL_MS,
                _ => IMU_POLL_MS,
            });
            Mono::delay(delay_ms.millis()).await;
        }
    }

    #[task(priority = 1, local = [adc, thermistor_pin, therm_sender], shared = [temp_c, state])]
    async fn read_thermistor(mut cx: read_thermistor::Context) {
        const R_PULLUP: f32 = 10_000.0;
        const VCC_MV: f32 = 3300.0;
        const SAFE_READINGS_NEEDED: u8 = 5;

        let mut safe_readings: u8 = 0;

        loop {
            let raw = cx
                .local
                .adc
                .convert(cx.local.thermistor_pin, SampleTime::Cycles_480);
            let mv = cx.local.adc.sample_to_millivolts(raw) as f32;

            let r_ntc = R_PULLUP * mv / (VCC_MV - mv);
            let temp_c = thermistor::resistance_to_temp_c(r_ntc);

            if !temp_c.is_finite() {
                defmt::warn!("Thermistor sensor failure: invalid reading");
                faults::set(FaultFlags::THERMISTOR_DROPOUT);
                cx.local
                    .therm_sender
                    .try_send(Event::FaultDetected(FaultFlags::THERMISTOR_DROPOUT))
                    .ok();
            } else {
                cx.shared.temp_c.lock(|t| *t = temp_c);

                if temp_c > thermistor::OVERHEAT_THRESHOLD_C {
                    if !faults::is_set(FaultFlags::OVERHEAT) {
                        defmt::warn!("Overheat detected: {} C", temp_c);
                        faults::set(FaultFlags::OVERHEAT);
                        cx.local
                            .therm_sender
                            .try_send(Event::FaultDetected(FaultFlags::OVERHEAT))
                            .ok();
                    }
                    safe_readings = 0;
                } else if temp_c < thermistor::UNDERTEMP_THRESHOLD_C {
                    if !faults::is_set(FaultFlags::UNDERTEMP) {
                        defmt::warn!("Under-temperature detected: {} C", temp_c);
                        faults::set(FaultFlags::UNDERTEMP);
                        cx.local
                            .therm_sender
                            .try_send(Event::FaultDetected(FaultFlags::UNDERTEMP))
                            .ok();
                    }
                    safe_readings = 0;
                } else if faults::is_any_set(FaultFlags::OVERHEAT | FaultFlags::UNDERTEMP) {
                    safe_readings += 1;
                    if safe_readings >= SAFE_READINGS_NEEDED {
                        faults::clear(FaultFlags::OVERHEAT | FaultFlags::UNDERTEMP);
                        cx.local.therm_sender.try_send(Event::FaultCleared).ok();
                        safe_readings = 0;
                    }
                }
            }

            let delay_ms = cx.shared.state.lock(|s| match s {
                State::SafeMode => SAFE_THERMISTOR_POLL_MS,
                _ => THERMISTOR_POLL_MS,
            });

            Mono::delay(delay_ms.millis()).await;
        }
    }

    #[task(priority = 1, local = [tx], shared = [imu_data, temp_c, state, last_cmd_status])]
    async fn transmit_telemetry(mut cx: transmit_telemetry::Context) {
        let mut seq_num = 0;

        loop {
            let (accel, mag, gyro, attitude_quat) = cx.shared.imu_data.lock(|d| {
                (
                    d.sensor_data.accel,
                    d.sensor_data.mag,
                    d.sensor_data.gyro,
                    d.sensor_data.attitude_quat,
                )
            });
            let temp = cx.shared.temp_c.lock(|t| *t);
            let (state_val, delay_ms) = cx.shared.state.lock(|s| {
                (
                    *s,
                    match s {
                        State::SafeMode => SAFE_TELEMETRY_TX_MS,
                        _ => TELEMETRY_TX_MS,
                    },
                )
            });
            let last_cmd_status = cx.shared.last_cmd_status.lock(|s| *s);
            let packet = TelemetryPacket {
                seq_num,
                timestamp_us: Mono::now().ticks(),
                state: state_val,
                fault_flags: faults::get().bits(),
                last_cmd_status,
                accel,
                mag,
                gyro,
                attitude_quat,
                temp_c: temp,
            };

            let mut buf = [0u8; TelemetryPacket::POSTCARD_MAX_SIZE + 2];
            if let Ok(bytes) = postcard::to_slice_cobs(&packet, &mut buf) {
                for &byte in bytes.iter() {
                    nb::block!(cx.local.tx.write(byte)).ok();
                }
            }

            seq_num += 1;

            Mono::delay(delay_ms.millis()).await;
        }
    }

    #[task(binds = USART2, priority = 2, local = [rx, cmd_sender, cmd_buf, cmd_buf_len], shared = [last_cmd_status])]
    fn on_command_rx(mut cx: on_command_rx::Context) {
        use embedded_hal_nb::serial::Read as _;

        match cx.local.rx.read() {
            Ok(0x00) => {
                let len = *cx.local.cmd_buf_len;
                if len > 0 {
                    match postcard::from_bytes_cobs::<CommandFrame>(&mut cx.local.cmd_buf[..len]) {
                        Ok(frame) => {
                            cx.local.cmd_sender.try_send(frame).ok();
                        }
                        Err(_) => {
                            defmt::warn!("Failed to decode command frame");
                            cx.shared
                                .last_cmd_status
                                .lock(|s| *s = CmdStatus::Rejected(u32::MAX));
                        }
                    }
                    *cx.local.cmd_buf_len = 0;
                }
            }
            Ok(byte) => {
                if *cx.local.cmd_buf_len < cx.local.cmd_buf.len() {
                    let len = *cx.local.cmd_buf_len;
                    cx.local.cmd_buf[len] = byte;
                    *cx.local.cmd_buf_len += 1;
                } else {
                    *cx.local.cmd_buf_len = 0; // overflow, discard frame
                }
            }
            Err(nb::Error::WouldBlock) => {}
            Err(nb::Error::Other(e)) => {
                let kind = match e {
                    serial::Error::Overrun => "overrun",
                    serial::Error::FrameFormat => "frame_format",
                    serial::Error::Parity => "parity",
                    serial::Error::Noise => "noise",
                    _ => "other",
                };
                defmt::warn!("UART RX error while receiving command: {}", kind);
                *cx.local.cmd_buf_len = 0; // framing / uart err, reset
            }
        }
    }

    #[task(priority = 1, local = [cmd_handler_recv, cmd_handler_evt_sender], shared = [state, last_cmd_status])]
    async fn handle_command(mut cx: handle_command::Context) {
        loop {
            if let Ok(frame) = cx.local.cmd_handler_recv.recv().await {
                match frame.cmd {
                    Command::EnterSafeMode => {
                        cx.local
                            .cmd_handler_evt_sender
                            .try_send(Event::SafeModeRequested)
                            .ok();
                    }
                    Command::RecoverSafeMode => {
                        cx.local
                            .cmd_handler_evt_sender
                            .try_send(Event::SafeModeRecoveryRequested)
                            .ok();
                    }
                    Command::ClearFaults(ff_bits) => {
                        faults::clear(FaultFlags::from_bits_truncate(ff_bits));
                        cx.local
                            .cmd_handler_evt_sender
                            .try_send(Event::FaultCleared)
                            .ok();
                    }
                }
                cx.shared
                    .last_cmd_status
                    .lock(|s| *s = CmdStatus::Ok(frame.seq));
            }
        }
    }

    #[task(priority = 1, local = [sm_evt_recv], shared = [state])]
    async fn run_state_machine(mut cx: run_state_machine::Context) {
        loop {
            if let Ok(event) = cx.local.sm_evt_recv.recv().await {
                cx.shared.state.lock(|s| *s = s.transition(event));
            }
        }
    }

    #[task(priority = 1, shared = [led, state])]
    async fn update_status_led(mut cx: update_status_led::Context) {
        loop {
            let state = cx.shared.state.lock(|s| *s);

            cx.shared.led.lock(|l| match state {
                State::Nominal => l.toggle(),
                State::SafeMode => l.set_high(),
                State::Boot => l.set_low(),
            });

            Mono::delay(STATUS_LED_MS.millis()).await;
        }
    }

    #[task(binds = EXTI15_10, shared = [state], local = [btn_handler_evt_sender, button])]
    fn handle_button_press(mut cx: handle_button_press::Context) {
        cx.shared.state.lock(|s| {
            if *s == State::Nominal {
                cx.local
                    .btn_handler_evt_sender
                    .try_send(Event::SafeModeRequested)
                    .ok();
            } else if *s == State::SafeMode {
                cx.local
                    .btn_handler_evt_sender
                    .try_send(Event::SafeModeRecoveryRequested)
                    .ok();
            }
        });

        cx.local.button.clear_interrupt_pending_bit();
    }
}
