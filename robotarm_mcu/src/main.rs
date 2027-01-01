#![no_std]
#![no_main]
#![feature(impl_trait_in_assoc_type)]
#![allow(unused_imports)]
#![allow(unused_variables)]
#![allow(dead_code)]
#![allow(unused_mut)]
#![allow(unexpected_cfgs)]

mod comms;
mod configs;
mod hardware;
mod init;
mod panic;
mod simplefoc;

use defmt::{debug, error, info, trace, warn};
use robotarm_protocol::{SerialLogMessage, SerialPacket};
use static_cell::StaticCell;

use defmt_rtt as _;
// use panic_probe as _;

use embassy_executor::{Spawner, raw};
use embassy_rp::{bind_interrupts, gpio::Output, pwm::SetDutyCycle};
use embassy_time::{Instant, Ticker, Timer};

use crate::configs::*;
use crate::hardware::current_sensor::CurrentSensor;
use crate::hardware::encoder_sensor::EncoderSensor;

// use crate::simplefoc::SimpleFOC;

use ape_table_trig::TrigTableF32;
pub static TRIG_TABLE: ape_table_trig::TrigTableF32 = ape_table_trig::trig_table_gen_f32!(10000);

#[cfg(any(
    all(feature = "picoA", feature = "picoB"),
    all(feature = "picoA", feature = "picoC"),
    all(feature = "picoA", feature = "testing"),
    all(feature = "picoB", feature = "picoC"),
    all(feature = "picoB", feature = "testing"),
    all(feature = "picoC", feature = "testing"),
))]
compile_error!("More than one pico feature enabled.");

#[cfg(feature = "testing")]
pub const MOTOR_ID_A: u8 = 0;
// #[cfg(feature = "testing")]
// pub const MOTOR_ID_B: u8 = 1;

#[cfg(feature = "picoA")]
pub const MOTOR_ID_A: u8 = 0;
#[cfg(feature = "picoA")]
pub const MOTOR_ID_B: u8 = 1;

#[cfg(feature = "picoB")]
pub const MOTOR_ID_A: u8 = 2;
#[cfg(feature = "picoB")]
pub const MOTOR_ID_B: u8 = 3;

#[cfg(feature = "picoC")]
pub const MOTOR_ID_A: u8 = 4;
#[cfg(feature = "picoC")]
pub const MOTOR_ID_B: u8 = 5;

const CONFIG_DATA: &str = include_str!("../configs/motors.ron");

// Program metadata for `picotool info`.
// This isn't needed, but it's recomended to have these minimal entries.
#[unsafe(link_section = ".bi_entries")]
#[used]
pub static PICOTOOL_ENTRIES: [embassy_rp::binary_info::EntryAddr; 4] = [
    embassy_rp::binary_info::rp_program_name!(c"arm"),
    embassy_rp::binary_info::rp_program_description!(c""),
    embassy_rp::binary_info::rp_cargo_version!(),
    embassy_rp::binary_info::rp_program_build_attribute!(),
];

use embassy_rp::peripherals as rpp;

bind_interrupts!(struct Irqs {
    I2C0_IRQ => embassy_rp::i2c::InterruptHandler<rpp::I2C0>;
    I2C1_IRQ => embassy_rp::i2c::InterruptHandler<rpp::I2C1>;
    // I2C1_IRQ => InterruptHandler<embassy_rp::peripherals::I2C1>;
    ADC_IRQ_FIFO => embassy_rp::adc::InterruptHandler;
    // DMA_IRQ_0 => InterruptHandler<embassy_rp::peripherals::DMA_CH0>;
    USBCTRL_IRQ => embassy_rp::usb::InterruptHandler<rpp::USB>;
    DMA_IRQ_0 =>
        embassy_rp::dma::InterruptHandler<rpp::DMA_CH0>,
        embassy_rp::dma::InterruptHandler<rpp::DMA_CH1>,
        embassy_rp::dma::InterruptHandler<rpp::DMA_CH2>,
        embassy_rp::dma::InterruptHandler<rpp::DMA_CH3>,
        embassy_rp::dma::InterruptHandler<rpp::DMA_CH4>;
    // DMA_IRQ_1 => embassy_rp::dma::InterruptHandler<rpp::DMA_CH2>, embassy_rp::dma::InterruptHandler<rpp::DMA_CH3>;
    // DMA_IRQ_0 => embassy_rp::dma::InterruptHandler<rpp::DMA_CH4>;
    // UART0_IRQ => embassy_rp::uart::BufferedInterruptHandler<rpp::UART0>;
    // UART1_IRQ => embassy_rp::uart::BufferedInterruptHandler<rpp::UART1>;
    UART0_IRQ => embassy_rp::uart::InterruptHandler<rpp::UART0>;
    UART1_IRQ => embassy_rp::uart::InterruptHandler<rpp::UART1>;
    PIO0_IRQ_0 => embassy_rp::pio::InterruptHandler<rpp::PIO0>;
    PIO1_IRQ_0 => embassy_rp::pio::InterruptHandler<rpp::PIO1>;
});

// RS485 tests
#[cfg(feature = "nope")]
// #[embassy_executor::main]
async fn main(spawner: Spawner) {
    let p = embassy_rp::init(Default::default());

    static TX_BUF: StaticCell<[u8; 16]> = StaticCell::new();
    let tx_buf = &mut TX_BUF.init([0; 16])[..];
    static RX_BUF: StaticCell<[u8; 16]> = StaticCell::new();
    let rx_buf = &mut RX_BUF.init([0; 16])[..];

    let tx_dma = p.DMA_CH0;
    let rx_dma = p.DMA_CH1;

    let mut config = embassy_rp::uart::Config::default();
    config.baudrate = 115_200;
    // config.baudrate = 9600;

    // let uart =
    //     embassy_rp::uart::Uart::new(p.UART0, p.PIN_16, p.PIN_17, Irqs, tx_dma, rx_dma, config);

    // let uart = embassy_rp::uart::Uart::new_blocking(p.UART0, p.PIN_16, p.PIN_17, config);

    let mut uart = embassy_rp::uart::BufferedUart::new(
        p.UART0, p.PIN_16, p.PIN_17, Irqs, tx_buf, rx_buf, config,
    );

    let mut enable = embassy_rp::gpio::Output::new(p.PIN_18, embassy_rp::gpio::Level::Low);
    // let mut enable = embassy_rp::gpio::Output::new(p.PIN_18, embassy_rp::gpio::Level::High);

    // let mut tx = max485_async::Max485::new(uart, enable, embassy_time::Delay);
    // let mut tx = crate::comms::rs485::Max485::new(uart, enable, embassy_time::Delay);

    let mut tx = crate::comms::max485::Max485::new(uart, enable);

    // use embedded_io_async::Write;

    // tx.flush();

    let mut x = 0;

    // let (mut tx, rx) = uart.split();

    // use embedded_io_async::{Read, Write};

    // let mut buf = [0u8; 16];

    // let data: [u8; 4] = [0xDE, 0xAD, 0xBE, 0xEF];
    let mut data: [u8; 16] = [0; 16];

    // let data = postcard::to_slice_cobs(&[0xDE, 0xAD, 0xBE, 0xEF], &mut data).unwrap();
    // debug!("Encoded message {}: {:?}", data.len(), data);

    loop {
        // debug!("Sending: {}", x);
        // tx.send(&[x]).await.unwrap();

        // let msg = robotarm_protocol::SerialLogMessage::MotorData {
        //     id: x,
        //     timestamp: Instant::now().as_micros(),
        //     position: 0.,
        //     angle: 0.,
        //     velocity: 0.,
        //     target_position: 0.,
        //     target_velocity: 0.,
        //     motor_current: 0.,
        //     motor_voltage: (0., 0.),
        // };

        let msg: [u8; 4] = [x, x + 1, x + 2, x + 3];

        let msg = postcard::to_slice_cobs(&msg, &mut data).unwrap();

        debug!("Sending");
        // tx.send(msg).await.unwrap();
        tx._send(&msg).await.unwrap();

        // let n = tx.receive(&mut buf).await;

        // if n > 0 {
        //     debug!("Received {}: {:?}", n, &buf[..n]);
        // }

        x += 1;
        Timer::after(embassy_time::Duration::from_millis(1000)).await;
    }
}

/// encoder tests
#[cfg(feature = "nope")]
// #[embassy_executor::main]
async fn main(spawner: Spawner) {
    let p = embassy_rp::init(Default::default());

    // #[cfg(feature = "nope")]
    let mut encoder = {
        // #[cfg(feature = "nope")]
        let spi_bus = {
            // let miso = p.PIN_12;
            // let mosi = p.PIN_15;
            // let sck = p.PIN_14;

            let miso = p.PIN_8;
            let mosi = p.PIN_11;
            let sck = p.PIN_10;

            // let spi = embassy_rp::spi::Spi::new(
            //     p.SPI0,
            //     sck,
            //     mosi,
            //     miso,
            //     p.DMA_CH2,
            //     p.DMA_CH3,
            //     Irqs,
            //     embassy_rp::spi::Config::default(),
            // );

            let spi = embassy_rp::spi::Spi::new_blocking(
                p.SPI1,
                sck,
                mosi,
                miso,
                embassy_rp::spi::Config::default(),
            );

            // static SPI_BUS1: StaticCell<hardware::Spi1Bus> = StaticCell::new();
            // let spi_bus = hardware::SPI_BUS1.init(embassy_sync::mutex::Mutex::new(spi));
            let spi_bus = hardware::SPI_BUS1.init(embassy_sync::blocking_mutex::Mutex::new(
                core::cell::RefCell::new(spi),
            ));

            // let spi_bus = embassy_sync::blocking_mutex::Mutex::new(core::cell::RefCell::new(spi));

            spi_bus
        };

        let cs = embassy_rp::gpio::Output::new(p.PIN_9, embassy_rp::gpio::Level::High);

        let spi_cfg = embassy_rp::spi::Config::default();

        let mut spi_dev = embassy_embedded_hal::shared_bus::blocking::spi::SpiDeviceWithConfig::new(
            spi_bus, cs, spi_cfg,
        );

        // crate::hardware::mt_6701_ssi::MT6701::new(spi_dev)
        crate::hardware::mt6816::Mt6816::new(spi_dev)
    };

    let time_limit = 0.2;
    let mut max_time =
        Instant::now() + embassy_time::Duration::from_millis((time_limit * 1000.) as u64);

    let mut x = 0.;
    let mut c = 0;
    let mut t0 = Instant::now();
    let mut n = 0;
    let mut angle_prev = 0;

    // #[cfg(feature = "nope")]
    loop {
        // let Ok(angle) = encoder.read_raw_angle() else {
        //     continue;
        // };
        let ts_us = Instant::now().as_micros();
        if let Err(e) = encoder.update(ts_us) {
            debug!("Failed to update encoder: {}", e);
        } else {
            let angle = encoder.get_angle();
            debug!("angle: {}", angle);
        }

        Timer::after(embassy_time::Duration::from_millis(100)).await;
    }

    // let miso = p.PIN_8;
    // let mosi = p.PIN_11;
    // let sck = p.PIN_10;

    // let mut miso = Output::new(miso, embassy_rp::gpio::Level::Low);
    // let mut mosi = Output::new(mosi, embassy_rp::gpio::Level::Low);
    // let mut sck = Output::new(sck, embassy_rp::gpio::Level::Low);
    // // let mut cs = Output::new(p.PIN_5, embassy_rp::gpio::Level::Low);

    // let mut cs = Output::new(p.PIN_9, embassy_rp::gpio::Level::Low);

    #[cfg(feature = "nope")]
    loop {
        // encoder1.update(Instant::now().as_micros()).await.unwrap();
        // let angle = encoder1.get_angle();
        let angle = encoder.read_raw_angle().await.unwrap();
        // let angle = encoder.read_raw_angle().await.unwrap();

        let t1 = Instant::now();
        // #[cfg(feature = "nope")]
        if t1 > max_time {
            let elapsed = t1 - t0;
            let freq = c as f32 / (elapsed.as_micros() as f32 * 1e-6);
            info!(
                "Elapsed: {} s, Cycles: {}, Freq: {} Hz",
                elapsed.as_millis() as f32 * 1e-3,
                c,
                freq
            );
            t0 = t1;
            c = 0;
            max_time = t1 + embassy_time::Duration::from_millis((time_limit * 1000.) as u64);

            debug!("angle: {}", angle);
        } else {
            c += 1;
        }

        // let angle = encoder.read_raw_angle_debug().await.unwrap();

        // debug!("Angle: {}", angle);

        // Timer::after(embassy_time::Duration::from_millis(100)).await;
    }

    #[cfg(feature = "nope")]
    for _ in 0..10 {
        let update_rate_hz = 1_000_000;
        let mut ticker = Ticker::every(embassy_time::Duration::from_micros(
            1_000_000 / update_rate_hz,
        ));

        let mut c = 0;
        let mut sum = 0u64;

        // i2c read frequency test
        for _ in 0..1_000 {
            // ticker.next().await;

            let t0 = Instant::now();
            // let angle = foc.encoder.read_raw_angle().await.unwrap();
            // let angle = encoder.read_raw_angle().await.unwrap();
            let _ = encoder._update(t0.as_micros()).await;

            let t1 = Instant::now();
            let elapsed = t1 - t0;
            sum += elapsed.as_micros() as u64;

            c += 1;
        }

        let avg = sum as f32 / c as f32;
        info!("Average SSI read time: {} us", avg);
    }
}

/// AS5048A test
#[cfg(feature = "nope")]
// #[embassy_executor::main]
async fn main(spawner: Spawner) {
    let p = embassy_rp::init(Default::default());

    // green    miso    12  yellow
    // white    cs      13  orange
    // blue     clk     14  red
    // yellow   mosi    15  brown

    let miso = p.PIN_12;
    let mosi = p.PIN_15;

    let sck = p.PIN_14;
    let cs = p.PIN_13;

    let cs = embassy_rp::gpio::Output::new(cs, embassy_rp::gpio::Level::High);

    let mut config = embassy_rp::spi::Config::default();
    // config.frequency = 1_000_000;
    // config.frequency = 8_000_000;
    config.frequency = 400_000;
    // config.frequency = 100_000;
    // config.polarity = embassy_rp::spi::Polarity::IdleLow;
    // config.phase = embassy_rp::spi::Phase::CaptureOnSecondTransition;
    // let mut spi = embassy_rp::spi::Spi::new_blocking(p.SPI0, sck, mosi, miso, config);

    config.polarity = embassy_rp::spi::Polarity::IdleLow;
    // config.polarity = embassy_rp::spi::Polarity::IdleHigh;
    config.phase = embassy_rp::spi::Phase::CaptureOnSecondTransition;

    let mut spi =
            // embassy_rp::spi::Spi::new_rxonly(p.SPI1, sck, miso, p.DMA_CH2, p.DMA_CH3, config);
            embassy_rp::spi::Spi::new(p.SPI1, sck, mosi, miso, p.DMA_CH2, p.DMA_CH3, Irqs, config);

    debug!("SPI initialized");

    // let mut spi =
    //     embassy_sync::mutex::Mutex::<embassy_sync::blocking_mutex::raw::NoopRawMutex, _>::new(spi);
    // let mut spi = embassy_embedded_hal::shared_bus::asynch::spi::SpiDevice::new(&spi, cs);
    // // let mut encoder = as5048a_spi::As5048a::new(spi);

    // let mut encoder = crate::hardware::as5048a::As5048a::new(spi);
    let mut encoder = crate::hardware::as5048a::As5048a::new(spi, cs);

    debug!("Waiting");
    Timer::after(embassy_time::Duration::from_millis(1000)).await;
    debug!("Done");

    // if let Err(e) = encoder.clear_error_flag().await {
    //     error!("Failed to clear error flag: {:?}", e);
    // } else {
    //     debug!("Cleared error flag");
    // }

    // match encoder.angle().await {
    //     Ok(angle) => {
    //         debug!("Angle: {}", angle);
    //     }
    //     Err(e) => {
    //         error!("Failed to read angle: {:?}", e);
    //     }
    // }

    // for _ in 0..10 {
    loop {
        // let angle = encoder.read_raw_angle().await.unwrap();

        #[cfg(feature = "nope")]
        match encoder.read_diagnostics_async().await {
            Ok(as5048a_spi::Diagnostics {
                agc,
                compensation_too_high,
                compensation_too_low,
                cordic_overflow,
                offset_compensation_finished,
            }) => {
                debug!(
                    "Diagnostics: agc: {}, compensation_too_high: {}, compensation_too_low: {}, cordic_overflow: {}, offset_comp_finished: {}",
                    agc,
                    compensation_too_high,
                    compensation_too_low,
                    cordic_overflow,
                    offset_compensation_finished
                );
            }
            Err(e) => {
                // error!("Failed to read diagnostics: {:?}", e);
                error!("Failed to read diagnostics");
            }
        }

        #[cfg(feature = "nope")]
        match encoder.diagnostics().await {
            Ok(diag) => {
                // debug!(
                //     "comp_high: {}, comp_low: {}, cordic_overflow: {}, offset_compensation: {}",
                //     diag.comp_high(),
                //     diag.comp_low(),
                //     diag.cordic_overflow(),
                //     diag.offset_comp_finished(),
                // );

                // debug!("agc_value: {}", diag.agc_value());
                // debug!("is_valid: {}", diag.is_valid());
            }
            Err(e) => {
                error!("Failed to read diagnostics: {:?}", e);
            }
        }

        // let _ = encoder.clear_error_flag().await;

        // let angle = encoder.angle().await.unwrap();

        // encoder.send_noop().await.unwrap();

        // 0xF9F3
        // #[cfg(feature = "nope")]
        match encoder.angle().await {
            Ok(angle) => {
                debug!("Angle: {}", angle);
            }
            Err(e) => {
                error!("Failed to read angle: {:?}", e);
            }
        }

        // debug!("Angle: {}", angle);

        Timer::after(embassy_time::Duration::from_millis(5)).await;
        // Timer::after(embassy_time::Duration::from_millis(500)).await;
    }

    //
}

// ADRC test
#[cfg(feature = "nope")]
// #[embassy_executor::main]
async fn main(spawner: Spawner) {
    let p = embassy_rp::init(Default::default());

    use approx::assert_relative_eq;

    use crate::simplefoc::algorithms::adrc::*;

    debug!("Starting tests");

    #[cfg(feature = "nope")]
    {
        {
            fn fal_is_continuous_at_delta() {
                let alpha = 0.5;
                let delta = 0.1;
                let just_above = fal(delta + 1e-4, alpha, delta);
                let just_below = fal(delta - 1e-4, alpha, delta);
                assert_relative_eq!(just_above, just_below, epsilon = 1e-3);
            }

            fn fal_is_odd() {
                let alpha = 0.5;
                let delta = 0.1;
                for &e in &[0.02_f32, 0.2, 1.5] {
                    assert_relative_eq!(
                        fal(-e, alpha, delta),
                        -fal(e, alpha, delta),
                        epsilon = 1e-6
                    );
                }
            }

            fn fal_linear_region_matches_slope() {
                // Inside |e| <= delta, fal(e) = e * delta^(alpha - 1)
                let alpha = 0.5;
                let delta = 0.1;
                let e = 0.05;
                let expected = e * libm::powf(delta, alpha - 1.0);
                assert_relative_eq!(fal(e, alpha, delta), expected, epsilon = 1e-6);
            }

            fal_is_continuous_at_delta();
            fal_is_odd();
            fal_linear_region_matches_slope();
        }
        debug!("fal test passed");

        {
            assert_relative_eq!(fhan(0.0, 0.0, 10.0, 0.01), 0.0, epsilon = 1e-6);

            let r = 5.0;
            for &(x1, x2) in &[(10.0, 0.0), (-10.0, 3.0), (0.5, -20.0), (100.0, 100.0)] {
                let u = fhan(x1, x2, r, 0.01);
                assert!(u.abs() <= r + 1e-3, "u={u} exceeds r={r}");
            }

            // Positive error, zero velocity -> should command negative (decelerating/reversing) control.
            assert!(fhan(5.0, 0.0, 1.0, 0.01) < 0.0);
            // Negative error, zero velocity -> should command positive control.
            assert!(fhan(-5.0, 0.0, 1.0, 0.01) > 0.0);

            // linear_mode_matches_pd
            let nlsef = NonlinearStateErrorFeedback::linear(3.0, 0.5);
            let e1 = 0.4;
            let e2 = -0.2;
            assert_relative_eq!(nlsef.compute(e1, e2), 3.0 * e1 + 0.5 * e2, epsilon = 1e-6);

            // zero_error_gives_zero_output
            let nlsef = NonlinearStateErrorFeedback::new(10.0, 2.0, 0.5, 0.25, 0.01);
            assert_relative_eq!(nlsef.compute(0.0, 0.0), 0.0, epsilon = 1e-6);
        }
        debug!("NLESF test passed");

        {
            fn tracks_a_step_input_without_overshoot_blowup() {
                let mut td = TrackingDifferentiator::new(50.0, 0.01);
                let dt = 0.01;
                let mut last_v1 = 0.0;
                for _ in 0..500 {
                    let (v1, _v2) = td.update(1.0, dt);
                    last_v1 = v1;
                }
                assert!(
                    (last_v1 - 1.0).abs() < 0.01,
                    "did not converge: v1={last_v1}"
                );
            }

            fn derivative_of_ramp_converges_to_its_slope() {
                let mut td = TrackingDifferentiator::new(200.0, 0.005);
                let dt = 0.005;
                let slope = 2.0;
                let mut t = 0.0;
                let mut v2 = 0.0;
                for _ in 0..2000 {
                    t += dt;
                    let (_v1, v2_now) = td.update(slope * t, dt);
                    v2 = v2_now;
                }
                assert!((v2 - slope).abs() < 0.05, "v2={v2}, expected ~{slope}");
            }

            tracks_a_step_input_without_overshoot_blowup();
            derivative_of_ramp_converges_to_its_slope();
        }
        debug!("TD test passed");

        {
            fn leso_estimates_state_and_constant_disturbance() {
                let b0 = 1.0;
                let mut eso = ExtendedStateObserver::<3, 1, 1>::from_bandwidth(30.0, b0);

                let dt = 0.001;
                let u = 0.5;
                let w = 2.0; // true constant disturbance
                let mut x1 = 0.0_f32;
                let mut x2 = 0.0_f32;

                for _ in 0..20_000 {
                    // True plant: x1' = x2, x2' = u + w
                    x1 += dt * x2;
                    x2 += dt * (u + w);
                    eso.update(x1, u, dt);
                }

                assert!((eso.z[0] - x1).abs() < 0.05, "z1={}, x1={}", eso.z[0], x1);
                assert!((eso.z[1] - x2).abs() < 0.2, "z2={}, x2={}", eso.z[1], x2);
                assert!((eso.z[2] - w).abs() < 0.2, "z3={}, w={}", eso.z[2], w);
            }

            leso_estimates_state_and_constant_disturbance();
        }
        debug!("ESO test passed");

        {
            /// Closed-loop simulation: a double integrator plant with an unmodeled
            /// constant disturbance and a gain error in `b0`. ADRC should still
            /// track a step setpoint accurately despite both.
            fn rejects_disturbance_and_tracks_step() {
                let td = TrackingDifferentiator::new(20.0, 0.01);
                let eso = ExtendedStateObserver::from_bandwidth(30.0, 1.0);
                let nlsef = NonlinearStateErrorFeedback::new(25.0, 10.0, 0.5, 0.25, 0.05);
                let mut controller = Adrc::new(td, eso, nlsef, 1.0).with_limits(-50.0, 50.0);

                let dt = 0.001;
                // Plant: x1' = x2, x2' = 0.8*u + w  (b0 mismatch: true gain is 0.8, not 1.0)
                let true_b0 = 0.8;
                let w = 3.0; // constant external disturbance
                let mut x1 = 0.0_f32;
                let mut x2 = 0.0_f32;

                for _ in 0..5000 {
                    let u = controller.update(1.0, x1, dt);
                    x1 += dt * x2;
                    x2 += dt * (true_b0 * u + w);
                }

                assert!(
                    (x1 - 1.0).abs() < 0.02,
                    "steady-state error too large: x1={x1}"
                );
            }

            fn reset_clears_state() {
                let td = TrackingDifferentiator::new(50.0, 0.01);
                let eso = ExtendedStateObserver::from_bandwidth(20.0, 1.0);
                let nlsef = NonlinearStateErrorFeedback::linear(5.0, 1.0);
                let mut controller = Adrc::new(td, eso, nlsef, 1.0);

                for _ in 0..100 {
                    controller.update(1.0, 0.0, 0.01);
                }
                assert_ne!(
                    controller.state_estimate(),
                    nalgebra::SVector::<f32, 3>::zeros()
                );

                controller.reset();
                assert_eq!(
                    controller.state_estimate(),
                    nalgebra::SVector::<f32, 3>::zeros()
                );
                assert_eq!(controller.last_control(), 0.0);
            }
        }
        debug!("ADRC tests passed");
    }

    let mut adrc = motor_adrc::MotorADRC::new(100. * 1e-7, 0.45, 5.8, 0.01);

    adrc.test_adrc();

    debug!("Done");

    //
}

// RS485 test
#[cfg(feature = "nope")]
// #[embassy_executor::main]
async fn main(spawner: Spawner) {
    let p = embassy_rp::init(Default::default());

    // let pin_tx = p.PIN_20; // purple
    // let pin_rx = p.PIN_21; // blue
    // let pin_de = p.PIN_19; // grey

    let pin_tx = p.PIN_28; // purple
    let pin_rx = p.PIN_21; // blue
    let pin_de = p.PIN_22; // grey

    // let mut pin_tx = embassy_rp::gpio::Output::new(pin_tx, embassy_rp::gpio::Level::Low);
    // let mut pin_rx = embassy_rp::gpio::Input::new(pin_rx, embassy_rp::gpio::Pull::None);
    let mut pin_de = embassy_rp::gpio::Output::new(pin_de, embassy_rp::gpio::Level::Low);

    // let mut pin_test = embassy_rp::gpio::Output::new(p.PIN_12, embassy_rp::gpio::Level::Low);

    debug!("Starting RS485 test");

    let mut config = embassy_rp::uart::Config::default();
    // config.baudrate = 9600;
    config.baudrate = 115_200;
    // config.baudrate = 921_600;
    // config.baudrate = 921_600 * 2;

    // static TX_BUF: StaticCell<[u8; 128]> = StaticCell::new();
    // let tx_buf = &mut TX_BUF.init([0; 128])[..];
    static RX_BUF: StaticCell<[u8; 128]> = StaticCell::new();
    let rx_buf = &mut RX_BUF.init([0; 128])[..];

    // let mut uart = embassy_rp::uart::Uart::new_blocking(p.UART1, pin_tx, pin_rx, config);
    // let mut uart =
    //     embassy_rp::uart::BufferedUart::new(p.UART1, pin_tx, pin_rx, Irqs, tx_buf, rx_buf, config);
    // let mut uart = embassy_rp::uart::BufferedUart::new_with_rtscts(p.UART1, pin_tx, pin_rx, rts, cts, irq, tx_buffer, rx_buffer, config)

    let mut uart_tx = embassy_rp::uart::UartTx::new(p.UART0, pin_tx, p.DMA_CH0, Irqs, config);
    // let mut uart_tx = embassy_rp::uart::BufferedUartTx::new(p.UART0, Irqs, pin_tx, tx_buf, config);

    let mut uart_tx = embassy_rp::uart::UartTx::new(p.UART0, pin_tx, p.DMA_CH0, Irqs, config);
    let mut uart_rx = embassy_rp::uart::UartRx::new(p.UART1, pin_rx, Irqs, p.DMA_CH1, config);
    // let mut uart_rx = embassy_rp::uart::BufferedUartRx::new(p.UART1, Irqs, pin_rx, rx_buf, config);

    let mut rs485 = crate::hardware::sp3485::Sp3485::new(uart_rx, uart_tx, pin_de);

    // let embassy_rp::pio::Pio {
    //     mut common,
    //     sm0,
    //     sm1,
    //     ..
    // } = embassy_rp::pio::Pio::new(p.PIO0, Irqs);

    // let tx_program = embassy_rp::pio_programs::uart::PioUartTxProgram::new(&mut common);
    // let mut uart_tx = embassy_rp::pio_programs::uart::PioUartTx::new(
    //     9600,
    //     &mut common,
    //     sm0,
    //     p.PIN_4,
    //     &tx_program,
    // );

    // let rx_program = embassy_rp::pio_programs::uart::PioUartRxProgram::new(&mut common);
    // let mut uart_rx = embassy_rp::pio_programs::uart::PioUartRx::new(
    //     9600,
    //     &mut common,
    //     sm1,
    //     p.PIN_5,
    //     &rx_program,
    // );

    let mut buf = [0u8; 256];
    let mut buf1 = heapless::Vec::<u8, 256>::new();

    let mut accum = postcard::accumulator::CobsAccumulator::<1024>::new();

    use postcard::accumulator::FeedResult;

    use postcard::experimental::max_size::MaxSize;
    let size = robotarm_protocol::SerialCommand::POSTCARD_MAX_SIZE;

    debug!("SerialCommand POSTCARD_MAX_SIZE: {}", size);

    cortex_m::peripheral::SCB::sys_reset();

    #[cfg(feature = "nope")]
    loop {
        let byte = match rs485.receive().await {
            Ok(byte) => byte,
            Err(e) => {
                error!("Failed to receive byte: {:?}", e);
                continue;
            }
        };

        match accum.feed::<heapless::Vec<u8, 64>>(&[byte]) {
            FeedResult::Consumed => {}
            FeedResult::Success { data, remaining } => {
                if remaining.len() > 0 {
                    error!("Remaining unprocessed bytes: {:?}", remaining);
                }

                let crc0 = u32::from_le_bytes(data[data.len() - 4..].try_into().unwrap());
                let data = &data[..data.len() - 4];
                let crc = crc32fast::hash(data);
                if crc != crc0 {
                    error!("CRC mismatch: expected {:08x}, got {:08x}", crc0, crc);
                    error!("TODO: request retransmit");
                    continue;
                }

                let data = match postcard::from_bytes::<robotarm_protocol::SerialCommand>(&data) {
                    Ok(data) => data,
                    Err(e) => {
                        error!("Failed to deserialize incoming data");
                        continue;
                    }
                };

                debug!("Got message: {:?}", data);

                // let mut retries = 0;
                #[cfg(feature = "nope")]
                'sendloop: loop {
                    if !data.is_broadcast() && !data.is_handshake() && data.id() != MOTOR_ID_A {
                        error!(
                            "Received command with invalid id: {}, dropping command",
                            data.id()
                        );
                        break 'sendloop;
                    }

                    match cmd_tx0.try_send(data) {
                        Ok(()) => break 'sendloop,
                        Err(e) => {
                            error!("Failed to send command to main task, retrying...");
                            if retries >= 5 {
                                error!(
                                    "Failed to send command after {} retries, dropping command",
                                    retries
                                );
                                break 'sendloop;
                            } else {
                                retries += 1;
                                embassy_futures::yield_now().await;
                            }
                        }
                    }
                }
            }
            FeedResult::DeserError(e) => {
                error!("Failed to parse incoming byte");
            }
            FeedResult::OverFull(e) => {
                error!("Incoming byte buffer overflowed");
            }
        }
    }

    #[cfg(feature = "nope")]
    loop {
        match rs485.receive(&mut buf).await {
            Ok(bytes) => {
                debug!("Read bytes: {:?}", &bytes);

                buf1.clear();
                buf1.extend_from_slice(&bytes).unwrap();

                let msg: Result<[u8; 3], _> = postcard::from_bytes_cobs(&mut buf1);
                match msg {
                    Ok(msg) => {
                        debug!("Received message: {:?}", msg);
                    }
                    Err(e) => {
                        error!("Failed to parse message");
                    }
                }
            }
            Err(e) => {
                error!("UART read error: {:?}", e);
            }
        }

        //
    }

    // let mut x = 0;
    #[cfg(feature = "nope")]
    loop {
        pin_de.set_high();

        // let msg = [0b1100_1010u8; 16];
        // let mut msg = heapless::Vec::<u8, 64>::from_slice(b"testing").unwrap();
        let msg0 = robotarm_protocol::SerialLogMessage::PingResponse { id: x };
        x += 1;

        let mut buf0 = [0u8; 64];
        let msg = postcard::to_slice(&msg0, &mut buf0).unwrap();
        let mut buf1 = heapless::Vec::<u8, 64>::from_slice(&msg).unwrap();

        let crc = crc32fast::hash(&msg);
        buf1.extend_from_slice(&crc.to_le_bytes()).unwrap();

        let buf = postcard::to_slice_cobs(&buf1, &mut buf0).unwrap();
        debug!("buf len: {}", buf.len());
        // debug!("buf: {:02x?}", buf);
        // debug!("buf: {:?}", buf);

        uart_tx.blocking_write(&buf).unwrap();
        uart_tx.blocking_flush().unwrap();

        // let delay

        // let mut n = 0;
        while uart_tx.busy() {
            Timer::after_micros(1).await;
            // n += 1;
        }

        // Timer::after_micros(11).await;
        pin_de.set_low();

        // debug!("uart busy wait iterations: {}", n);
        Timer::after_millis(1000).await;
    }

    //
}

// RS485 comms test
#[cfg(feature = "nope")]
// #[cortex_m_rt::entry]
fn main() -> ! {
    let p = embassy_rp::init(Default::default());

    debug!("RS485 comms test started");

    let pin_tx = p.PIN_0;
    let pin_rx = p.PIN_5;
    let pin_de = p.PIN_28;

    let mut config = embassy_rp::uart::Config::default();
    // config.baudrate = 9600;
    // config.baudrate = 115_200;
    // config.baudrate = 921_600;
    // config.baudrate = 921_600 * 2;
    config.baudrate = robotarm_protocol::BAUD_RATE as u32;

    let mut pin_de = embassy_rp::gpio::Output::new(pin_de, embassy_rp::gpio::Level::Low);

    let mut uart_tx = embassy_rp::uart::UartTx::new(p.UART0, pin_tx, p.DMA_CH0, Irqs, config);
    let mut uart_rx = embassy_rp::uart::UartRx::new(p.UART1, pin_rx, Irqs, p.DMA_CH1, config);

    let mut rs485 = crate::hardware::sp3485::Sp3485::new(uart_rx, uart_tx, pin_de);

    let cmd_tx = crate::comms::CMD_CHAN0.sender();
    let log_rx = crate::comms::LOG_CHAN.receiver();

    let logger = comms::logger::CommsLogger::new();

    #[cfg(feature = "nope")]
    loop {
        match rs485.receive().await {
            Ok(byte) => {
                debug!("Received byte: {:02x}", byte);
            }
            Err(e) => {
                error!("Failed to receive RS485 byte: {:?}", e);
            }
        }

        // let mut buf = [0u8];
        // match uart_rx.read(&mut buf).await {
        //     Ok(_) => {
        //         debug!("Received byte: {:02x}", buf[0]);
        //     }
        //     Err(e) => {
        //         error!("Failed to read UART byte: {:?}", e);
        //     }
        // }
    }

    // let mut x = 0;
    // loop {
    //     let msg = SerialPacket::LogMessage(SerialLogMessage::PingResponse {
    //         id: robotarm_protocol::MotorId(x),
    //     });
    //     let mut buf = [0u8; 256];
    //     let len = robotarm_protocol::serialize(msg, &mut buf).unwrap();
    //     if let Err(e) = rs485.send(&buf[..len]).await {
    //         error!("Failed to send RS485 byte: {:?}", e);
    //     }
    //     x += 1;
    //     Timer::after_millis(1000).await;
    // }

    // #[cfg(feature = "nope")]
    embassy_rp::multicore::spawn_core1(
        p.CORE1,
        unsafe { &mut *core::ptr::addr_of_mut!(init::CORE1_STACK) },
        move || {
            let executor1 = init::EXECUTOR1.init(embassy_executor::Executor::new());
            executor1.run(|spawner| {
                spawner.spawn(crate::comms::rs485::rs485_test_response_task(logger).unwrap());
            });
        },
    );

    let executor0 = init::EXECUTOR0.init(embassy_executor::Executor::new());
    executor0.run(|spawner| {
        spawner.spawn(
            crate::comms::rs485::rs485_logger_task(
                rs485,
                cmd_tx,
                log_rx,
                robotarm_protocol::MotorId(0),
            )
            .unwrap(),
        );
    });
}

// EEPROM test
#[cfg(feature = "nope")]
// #[embassy_executor::main]
async fn main(spawner: Spawner) {
    let p = embassy_rp::init(Default::default());

    debug!("Starting EEPROM test");

    {
        // add some delay to give an attached debug probe time to parse the
        // defmt RTT header. Reading that header might touch flash memory, which
        // interferes with flash write operations.
        // https://github.com/knurling-rs/defmt/pull/683
        Timer::after_millis(10).await;

        // let uid = embassy_rp::otp::get_chipid();
        // debug!("Chip UID: {:x}", uid);
    }

    #[cfg(feature = "nope")]
    {
        const VERSION: u32 = 1;
        const MAGIC_BYTES: [u8; 4] = [0xd2, 0xc9, 0x99, 0xb3];

        let sda = p.PIN_6;
        let scl = p.PIN_7;
        let mut config = embassy_rp::i2c::Config::default();
        config.frequency = 400_000;
        // config.frequency = 1_000_000;
        // let mut i2c = embassy_rp::i2c::I2c::new_async(p.I2C1, scl, sda, Irqs, config);
        let mut i2c = embassy_rp::i2c::I2c::new_blocking(p.I2C1, scl, sda, config);

        let addr = 0x50;

        let mut eeprom = hardware::m24c64::M24C64::new(i2c, addr);

        // eeprom.blocking_write(0x0, &[1, 2, 3, 4]).unwrap();
        // debug!("Wrote to EEPROM");

        // let mut buf = [0u8; 4];
        // eeprom.blocking_read(0x0, &mut buf).unwrap();

        // debug!("Read from EEPROM: {:?}", buf);
    }

    let embassy_rp::pio::Pio {
        mut common,
        sm0,
        irq0,
        ..
    } = embassy_rp::pio::Pio::new(p.PIO0, Irqs);

    let mut i2c = hardware::pio_i2c::PioI2c::new(
        &mut common,
        sm0,
        irq0,
        p.PIN_20, // SDA
        p.PIN_19, // SCL
        embassy_rp::dma::Channel::new(p.DMA_CH0, Irqs),
        embassy_rp::dma::Channel::new(p.DMA_CH1, Irqs),
        400_000,
    );

    let addr = 0x50;
    let mut eeprom = hardware::m24c64::M24C64::new(i2c, addr);

    // panic!("Test panic");

    // #[cfg(feature = "nope")]
    {
        let mut memory = crate::simplefoc::memory::MemoryController::new(eeprom);

        let motor_id = robotarm_protocol::MotorId(0);

        // #[cfg(feature = "nope")]
        let mut config = robotarm_protocol::saved_config::SavedConfig {
            motor_id,

            motor_direction_cw: None,
            motor_pole_pairs: Some(11),
            motor_phase_resistance: Some(2.8),
            motor_kv: Some(100.),
            motor_zero_electrical_angle: None,
            motor_voltage_limit: 4.0,

            encoder_calibration: None,

            adrc: None,
        };

        memory.save_id(motor_id).unwrap();
        debug!("Saved ID: {:?}", motor_id);

        let id2 = memory.load_id().unwrap();
        debug!("Loaded ID: {:?}", id2);

        memory.save_config(&config).unwrap();
        debug!("Saved config");

        let config2 = memory.load_config().unwrap();
        debug!("Loaded config: {:?}", config2);

        debug!("match: {}", config == config2);
    }

    // let buf0 = [1u8, 2, 3, 4, 5, 6];

    // if let Err(e) = eeprom.blocking_write(0, &buf0) {
    //     debug!("Failed to write to EEPROM: {:?}", e);
    // }

    // Timer::after_millis(100).await;

    // let mut buf1 = [0u8; 6];

    // if let Err(e) = eeprom.blocking_read(0, &mut buf1) {
    //     debug!("Failed to read from EEPROM: {:?}", e);
    // } else {
    //     debug!("Read from EEPROM: {:?}", buf1);
    // }

    //
}

// Panic test
#[cfg(feature = "nope")]
// #[embassy_executor::main]
async fn main(spawner: Spawner) {
    let p = embassy_rp::init(Default::default());

    debug!("Starting Panic test");

    Timer::after_millis(100).await;

    // panic!("test panic");

    // let mut led0 = Output::new(p.PIN_25, embassy_rp::gpio::Level::Low);
    // loop {
    //     led0.set_low();
    //     Timer::after_millis(300).await;
    //     led0.set_high();
    //     Timer::after_millis(300).await;
    // }

    #[cfg(feature = "nope")]
    {
        let mut pwr = Output::new(p.PIN_23, embassy_rp::gpio::Level::High);
        Timer::after_millis(5).await;

        let embassy_rp::pio::Pio {
            mut common, sm0, ..
        } = embassy_rp::pio::Pio::new(p.PIO0, Irqs);

        let program = embassy_rp::pio_programs::ws2812::PioWs2812Program::new(&mut common);
        // let mut rgb_led = embassy_rp::pio_programs::ws2812::PioWs2812::with_color_order(
        //     &mut common,
        //     sm0,
        //     p.DMA_CH0,
        //     crate::Irqs,
        //     p.PIN_22,
        //     &program,
        // );

        let mut rgb_led = embassy_rp::pio_programs::ws2812::PioWs2812::new(
            &mut common,
            sm0,
            p.DMA_CH0,
            crate::Irqs,
            p.PIN_22,
            &program,
        );

        let color = smart_leds::RGB8 { r: 0, g: 0, b: 255 };

        rgb_led.write(&[color]).await;
    }

    // let mut leds =
    //     crate::hardware::rgb_led::StatusLEDs::new(led0, common, sm0, p.DMA_CH0, p.PIN_22);

    // let mut led_pwr = Output::new(p.PIN_23, embassy_rp::gpio::Level::Low);
    // led_pwr.set_high();

    // leds.set_color(smart_leds::RGB8 { r: 0, g: 0, b: 255 })
    //     .await;

    // Timer::after_millis(1000).await;

    #[cfg(feature = "nope")]
    {
        let pin = 22;
        let pin_pwr = 23;
        use embassy_rp::pac;

        let mut led_pwr = Output::new(p.PIN_23, embassy_rp::gpio::Level::High);

        // set pin to SIO
        pac::IO_BANK0.gpio(pin).ctrl().write(|w| {
            w.set_funcsel(pac::io::vals::Gpio0ctrlFuncsel::SIOB_PROC_0 as u8);
        });
        // pac::IO_BANK0.gpio(pin_pwr).ctrl().write(|w| {
        //     w.set_funcsel(pac::io::vals::Gpio0ctrlFuncsel::SIOB_PROC_0 as u8);
        // });

        pac::PADS_BANK0.gpio(pin).modify(|w| {
            w.set_iso(false); // clear pad isolation
            w.set_od(false); // clear output disable
        });
        // pac::PADS_BANK0.gpio(pin_pwr).modify(|w| {
        //     w.set_iso(false); // clear pad isolation
        //     w.set_od(false); // clear output disable
        // });

        assert!(pin < 32);

        let bank = pin / 32;
        let pin_mask = 1u32 << pin;
        let bank_pwr = pin_pwr / 32;
        let pin_mask_pwr = 1u32 << pin_pwr;

        // set pin as output in SIO
        pac::SIO.gpio_oe(bank).value_set().write_value(pin_mask);
        // pac::SIO
        //     .gpio_oe(bank_pwr)
        //     .value_set()
        //     .write_value(pin_mask_pwr);

        let out_set_ptr = pac::SIO.gpio_out(bank).value_set().as_ptr();
        let out_clr_ptr = pac::SIO.gpio_out(bank).value_clr().as_ptr();

        // pac::SIO
        //     .gpio_out(bank_pwr)
        //     .value_set()
        //     .write_value(pin_mask_pwr);

        let freq = match embassy_rp::clocks::clk_sys_freq() {
            0 => 150_000_000,
            f => f,
        };

        // Helper: convert nanoseconds to cortex_m::asm::delay counts (~3 cycles/loop)
        let ns_to_delay = |ns: u64| -> u32 {
            let total_cycles = (ns * freq as u64) / 1_000_000_000;
            // Subtract 1-2 iterations to account for register writes and loop branches
            ((total_cycles / 3).saturating_sub(1)) as u32
        };

        // WS2812 timing targets:
        // '0' bit: High ~320ns (spec: 220-380ns), Low ~800ns (spec: 580-1000ns)
        // '1' bit: High ~800ns (spec: 580-1000ns), Low ~380ns (spec: 220-420ns)
        let t0h = ns_to_delay(320);
        let t0l = ns_to_delay(800);
        let t1h = ns_to_delay(800);
        let t1l = ns_to_delay(380);

        // Reset pulse (> 300 µs = 300,000 ns)
        let reset_delay = ((300_000u64 * freq as u64) / 3_000_000_000) as u32;

        // debug!("t0h: {}", t0h);
        // let t0 = Instant::now();
        // cortex_m::asm::delay(t0h);
        // let t1 = Instant::now();
        // debug!("t1: {}", t1.duration_since(t0).as_nanos());

        unsafe {
            out_clr_ptr.write_volatile(pin_mask);
            cortex_m::asm::delay(reset_delay);

            let grb: u32 = 0x00_30_00;

            // for _ in 0..5 {
            //     out_clr_ptr.write_volatile(pin_mask);
            //     cortex_m::asm::delay(50_000_000);
            //     out_set_ptr.write_volatile(pin_mask);
            //     cortex_m::asm::delay(50_000_000);
            // }

            for i in (0..24).rev() {
                let bit = (grb >> i) & 1 != 0;
                if bit {
                    out_set_ptr.write_volatile(pin_mask);
                    cortex_m::asm::delay(t1h);
                    out_clr_ptr.write_volatile(pin_mask);
                    cortex_m::asm::delay(t1l);
                } else {
                    out_set_ptr.write_volatile(pin_mask);
                    cortex_m::asm::delay(t0h);
                    out_clr_ptr.write_volatile(pin_mask);
                    cortex_m::asm::delay(t0l);
                }
            }

            // Latch pulse (> 300 µs low)
            out_clr_ptr.write_volatile(pin_mask);
            cortex_m::asm::delay(reset_delay);

            //
        }

        //
    }

    Timer::after_millis(500).await;
    // crate::panic::ws2812_panic_red();

    panic!("Test panic");

    //
}

// LED test
#[cfg(feature = "nope")]
// #[embassy_executor::main]
async fn main(spawner: Spawner) {
    let p = embassy_rp::init(Default::default());

    debug!("Starting LED test");

    let embassy_rp::pio::Pio {
        mut common, sm0, ..
    } = embassy_rp::pio::Pio::new(p.PIO0, Irqs);

    let mut data = [smart_leds::RGB8::default(); 1];

    let program = embassy_rp::pio_programs::ws2812::PioWs2812Program::new(&mut common);
    let mut ws2812 = embassy_rp::pio_programs::ws2812::PioWs2812::new(
        &mut common,
        sm0,
        p.DMA_CH0,
        Irqs,
        p.PIN_22,
        &program,
    );

    fn wheel(mut wheel_pos: u8) -> smart_leds::RGB8 {
        wheel_pos = 255 - wheel_pos;
        if wheel_pos < 85 {
            return (255 - wheel_pos * 3, 0, wheel_pos * 3).into();
        }
        if wheel_pos < 170 {
            wheel_pos -= 85;
            return (0, wheel_pos * 3, 255 - wheel_pos * 3).into();
        }
        wheel_pos -= 170;
        (wheel_pos * 3, 255 - wheel_pos * 3, 0).into()
    }

    // let mut led1 = Output::new(p.PIN_25, embassy_rp::gpio::Level::Low);
    // led1.set_high();
    // Timer::after_millis(1000).await;
    // led1.set_low();

    let mut led_pwr = Output::new(p.PIN_23, embassy_rp::gpio::Level::Low);
    led_pwr.set_high();

    let mut ticker = Ticker::every(embassy_time::Duration::from_millis(10));
    loop {
        for j in 0..(256 * 5) {
            // debug!("New Colors:");
            for i in 0..1 {
                data[i] = wheel((((i * 256) as u16 / 1 as u16 + j as u16) & 255) as u8);
                // debug!("R: {} G: {} B: {}", data[i].r, data[i].g, data[i].b);
            }
            ws2812.write(&data).await;

            ticker.next().await;
        }
    }

    //
}

// Current sensor test
#[cfg(feature = "nope")]
// #[embassy_executor::main]
async fn main(spawner: Spawner) {
    let p = embassy_rp::init(Default::default());

    debug!("Starting Current Sensor test");

    let voltage_limit = 2.0;

    // #[cfg(feature = "nope")]
    let mut pwm_driver = {
        let supply_voltage = 12.0;

        let mut c = embassy_rp::pwm::Config::default();
        // let desired_freq_hz = 24_000 * 2;
        // let desired_freq_hz = 24_000 * 2 * 2;
        let desired_freq_hz = 24_000;
        let clock_freq_hz = embassy_rp::clocks::clk_sys_freq();

        let div = 16u8;
        let period = (clock_freq_hz / (desired_freq_hz * div as u32)) as u16 - 1;

        c.top = period;
        c.divider = div.into();
        c.phase_correct = true;

        let pwm0 = embassy_rp::pwm::Pwm::new_output_a(p.PWM_SLICE0, p.PIN_0, c.clone());
        // let pwm1 = embassy_rp::pwm::Pwm::new_output_a(p.PWM_SLICE1, p.PIN_2, c.clone());
        // let pwm2 = embassy_rp::pwm::Pwm::new_output_b(p.PWM_SLICE1, p.PIN_3, c.clone());
        let pwm12 = embassy_rp::pwm::Pwm::new_output_ab(p.PWM_SLICE1, p.PIN_2, p.PIN_3, c.clone());

        let enable_pin = embassy_rp::gpio::Output::new(p.PIN_1, embassy_rp::gpio::Level::Low);
        let driver: simplefoc::pwm_driver::PWMDriver<'static> =
            crate::simplefoc::pwm_driver::PWMDriver::new(
                pwm0,
                // pwm1,
                // pwm2,
                pwm12,
                enable_pin,
                c.clone(),
                voltage_limit,
                supply_voltage,
            );

        driver
    };

    #[cfg(feature = "nope")]
    let mut ina240 = {
        let spi_bus = {
            let miso = p.PIN_4;
            let mosi = p.PIN_7;
            let sck = p.PIN_6;

            let spi = embassy_rp::spi::Spi::new_blocking(
                p.SPI0,
                sck,
                mosi,
                miso,
                embassy_rp::spi::Config::default(),
            );

            // let spi_bus = hardware::SPI_BUS0.init(embassy_sync::mutex::Mutex::new(spi));
            let spi_bus = hardware::SPI_BUS0.init(embassy_sync::blocking_mutex::Mutex::new(
                core::cell::RefCell::new(spi),
            ));
            spi_bus
        };

        let mut cs = embassy_rp::gpio::Output::new(p.PIN_5, embassy_rp::gpio::Level::High);

        let spi_cfg = embassy_rp::spi::Config::default();

        let mut spi_dev = embassy_embedded_hal::shared_bus::blocking::spi::SpiDeviceWithConfig::new(
            spi_bus, cs, spi_cfg,
        );

        let mut ina240 = crate::hardware::ina240::INA240::new(spi_dev);
        ina240
    };

    // let mut pin0 = embassy_rp::gpio::Output::new(p.PIN_1, embassy_rp::gpio::Level::High);
    // let mut pin1 = embassy_rp::gpio::Output::new(p.PIN_16, embassy_rp::gpio::Level::High);

    #[cfg(feature = "nope")]
    {
        pwm_driver.enable();

        let x = 0.5;

        pwm_driver.set_duty_cycles_f32(0., 0., 0.);
        Timer::after_millis(300).await;
        let currents = ina240.get_average_currents();
        debug!("Average currents: {:?}", currents);

        pwm_driver.set_duty_cycles_f32(x, 0., 0.);
        Timer::after_millis(300).await;
        let currents = ina240.get_average_currents();
        debug!("Average currents: {:?}", currents);

        pwm_driver.set_duty_cycles_f32(0., x, 0.);
        Timer::after_millis(300).await;
        let currents = ina240.get_average_currents();
        debug!("Average currents: {:?}", currents);

        pwm_driver.set_duty_cycles_f32(0., 0., x);
        Timer::after_millis(300).await;
        let currents = ina240.get_average_currents();
        debug!("Average currents: {:?}", currents);

        pwm_driver.disable();
    }

    // pwm_driver.enable();
    // pwm_driver.set_duty_cycles_f32(0., 0., 0.);
    // ina240.find_offset();

    // crate::simplefoc::algorithms::current_control::align_current_sensor(
    //     &mut pwm_driver,
    //     &mut ina240,
    //     voltage_limit,
    //     true,
    // )
    // .await;

    // pwm_driver.disable();

    #[cfg(feature = "nope")]
    loop {
        let (current0, current1) = ina240.read_currents();

        debug!("Current0: {}", current0);
        debug!("Current1: {}", current1);

        Timer::after_millis(100).await;
    }

    //
}

// Frequency test
#[cfg(feature = "nope")]
// #[embassy_executor::main]
async fn main(spawner: Spawner) {
    let p = embassy_rp::init(Default::default());

    debug!("Starting Current Sensor test");

    // #[cfg(feature = "nope")]
    let mut pwm = {
        let mut c = embassy_rp::pwm::Config::default();
        // let desired_freq_hz = 24_000 * 2;
        // let desired_freq_hz = 24_000 * 2 * 2;
        let desired_freq_hz = 1_000;
        let clock_freq_hz = embassy_rp::clocks::clk_sys_freq();

        let div = 16u8;
        let period = (clock_freq_hz / (desired_freq_hz * div as u32)) as u16 - 1;

        debug!("system clock frequency: {}", clock_freq_hz);
        debug!("PWM period: {}", period); // 18927

        c.top = period;
        c.divider = div.into();
        c.phase_correct = false;

        // let mut c = embassy_rp::pwm::Config::default();

        let pwm0 = embassy_rp::pwm::Pwm::new_output_b(p.PWM_SLICE4, p.PIN_9, c.clone());
        pwm0
    };

    let max = pwm.max_duty_cycle();
    let _ = pwm.set_duty_cycle(max / 2);
    core::future::pending::<()>().await;

    // let mut pin = Output::new(p.PIN_9, embassy_rp::gpio::Level::Low);

    // let freq = 1_000;
    // let t = 1_000_0000 / freq;
    // loop {
    //     pin.set_high();
    //     embassy_time::block_for(embassy_time::Duration::from_micros(t));
    //     pin.set_low();
    //     embassy_time::block_for(embassy_time::Duration::from_micros(t));
    // }

    //
}

/// MARK: Main
// #[cfg(feature = "nope")]
#[cortex_m_rt::entry]
fn main() -> ! {
    let p = embassy_rp::init(Default::default());

    let voltage_limit = 4.0;

    #[cfg(feature = "nope")]
    let mut memory = {
        let sda = p.PIN_19;
        let scl = p.PIN_20;
        let mut config = embassy_rp::i2c::Config::default();
        config.frequency = 400_000;
        // let mut i2c = embassy_rp::i2c::I2c::new_async(p.I2C1, scl, sda, Irqs, config);
        let mut i2c = embassy_rp::i2c::I2c::new_blocking(p.I2C1, scl, sda, config);

        let addr = 0x50;
        let mut memory = crate::simplefoc::memory::MemoryController::new(
            hardware::m24c64::M24C64::new(i2c, addr),
        );

        memory
    };

    // PIO memory
    let memory = {
        // let sda = p.PIN_26;
        // let scl = p.PIN_27;
        // let mut config = embassy_rp::i2c::Config::default();
        // config.frequency = 400_000;
        // // let mut i2c = embassy_rp::i2c::I2c::new_async(p.I2C1, scl, sda, Irqs, config);
        // let mut i2c = embassy_rp::i2c::I2c::new_blocking(p.I2C1, scl, sda, config);

        let sda = p.PIN_19;
        let scl = p.PIN_20;
        let embassy_rp::pio::Pio {
            mut common,
            sm0,
            irq0,
            ..
        } = embassy_rp::pio::Pio::new(p.PIO1, Irqs);

        let mut i2c = hardware::pio_i2c::PioI2c::new(
            &mut common,
            sm0,
            irq0,
            sda,
            scl,
            embassy_rp::dma::Channel::new(p.DMA_CH2, Irqs),
            embassy_rp::dma::Channel::new(p.DMA_CH3, Irqs),
            400_000,
        );

        let addr = 0x50;
        let mut memory = crate::simplefoc::memory::MemoryController::new(
            hardware::m24c64::M24C64::new(i2c, addr),
        );

        memory
    };

    warn!("Skipping loading from memory");
    // let motor_id = memory
    //     .load_id()
    //     .unwrap_or(robotarm_protocol::MotorId::UNSET);

    let motor_id = robotarm_protocol::MotorId(0);

    // current sensor
    // #[cfg(feature = "nope")]
    let spi_bus0 = {
        let miso = p.PIN_4;
        let mosi = p.PIN_7;
        let sck = p.PIN_6;

        let spi = embassy_rp::spi::Spi::new_blocking(
            p.SPI0,
            sck,
            mosi,
            miso,
            embassy_rp::spi::Config::default(),
        );

        // let spi_bus = hardware::SPI_BUS0.init(embassy_sync::mutex::Mutex::new(spi));
        let spi_bus = hardware::SPI_BUS0.init(embassy_sync::blocking_mutex::Mutex::new(
            core::cell::RefCell::new(spi),
        ));
        spi_bus
    };

    // FOC encoder
    let spi_bus1 = {
        let miso = p.PIN_8;
        let mosi = p.PIN_11;
        let sck = p.PIN_10;

        let spi = embassy_rp::spi::Spi::new_blocking(
            p.SPI1,
            sck,
            mosi,
            miso,
            embassy_rp::spi::Config::default(),
        );

        // let spi_bus = hardware::SPI_BUS0.init(embassy_sync::mutex::Mutex::new(spi));
        let spi_bus = hardware::SPI_BUS1.init(embassy_sync::blocking_mutex::Mutex::new(
            core::cell::RefCell::new(spi),
        ));
        spi_bus
    };

    let output_encoder0 = ();

    let encoder = {
        let cs = embassy_rp::gpio::Output::new(p.PIN_9, embassy_rp::gpio::Level::High);

        let spi_cfg = embassy_rp::spi::Config::default();

        let mut spi_dev = embassy_embedded_hal::shared_bus::blocking::spi::SpiDeviceWithConfig::new(
            spi_bus1, cs, spi_cfg,
        );

        crate::hardware::mt6816::Mt6816::new(spi_dev)
    };

    let pwm_driver = {
        let supply_voltage = 12.0;
        // let voltage_limit = 2.0;

        let mut c = embassy_rp::pwm::Config::default();
        // let desired_freq_hz = 24_000 * 2;
        // let desired_freq_hz = 24_000 * 2 * 2;
        let desired_freq_hz = 24_000;
        let clock_freq_hz = embassy_rp::clocks::clk_sys_freq();

        // let div = 1;
        let div = 16u8;
        let period = (clock_freq_hz / (desired_freq_hz * div as u32)) as u16 - 1;

        c.top = period;
        c.divider = div.into();
        c.phase_correct = true;

        let pwm0 = embassy_rp::pwm::Pwm::new_output_a(p.PWM_SLICE0, p.PIN_0, c.clone());
        // let pwm1 = embassy_rp::pwm::Pwm::new_output_a(p.PWM_SLICE1, p.PIN_2, c.clone());
        // let pwm2 = embassy_rp::pwm::Pwm::new_output_b(p.PWM_SLICE1, p.PIN_3, c.clone());
        let pwm12 = embassy_rp::pwm::Pwm::new_output_ab(p.PWM_SLICE1, p.PIN_2, p.PIN_3, c.clone());

        let enable_pin = embassy_rp::gpio::Output::new(p.PIN_1, embassy_rp::gpio::Level::Low);
        let driver: simplefoc::pwm_driver::PWMDriver<'static> =
            crate::simplefoc::pwm_driver::PWMDriver::new(
                pwm0,
                // pwm1,
                // pwm2,
                pwm12,
                enable_pin,
                c.clone(),
                voltage_limit,
                supply_voltage,
            );

        driver
    };

    // #[cfg(feature = "nope")]
    let current_sensor = {
        let mut cs = embassy_rp::gpio::Output::new(p.PIN_5, embassy_rp::gpio::Level::High);

        let spi_cfg = embassy_rp::spi::Config::default();

        let mut spi_dev = embassy_embedded_hal::shared_bus::blocking::spi::SpiDeviceWithConfig::new(
            spi_bus0, cs, spi_cfg,
        );

        let mut ina240 = crate::hardware::ina240::INA240::new(spi_dev);
        ina240
    };

    #[cfg(feature = "nope")]
    let current_sensor = {
        let miso = p.PIN_4;
        let mosi = p.PIN_7;
        let sck = p.PIN_6;

        let mut cs = embassy_rp::gpio::Output::new(p.PIN_5, embassy_rp::gpio::Level::High);

        let spi = embassy_rp::spi::Spi::new_blocking(
            p.SPI0,
            sck,
            mosi,
            miso,
            embassy_rp::spi::Config::default(),
        );

        let mut ina240 = crate::hardware::ina240::INA240::new(spi, cs);
        ina240
    };

    let comms = comms::logger::CommsLogger::new();

    // let pre_foc = PreFOC::new(encoder, None::<()>, pwm_driver1, usb);

    // test motor
    let motor = simplefoc::bldc::BLDCMotor::new(
        11,        // pole pairs
        Some(2.8), // phase resistance
        // Some(5.6),  // phase resistance
        Some(100.), // motor kv
        // None,
        Some(0.39),
    );

    let status_leds = {
        let mut leds = crate::hardware::rgb_led::StatusLEDs::new(p.PIO0, p.PIN_16);

        leds.disable();

        leds
    };

    let mut foc = crate::simplefoc::foc_types::SimpleFOC::new(
        encoder,
        // None::<()>,
        Some(current_sensor),
        pwm_driver,
        motor,
        comms,
        memory,
        status_leds,
    );

    // test config
    {
        foc.id = motor_id;
        // foc.set_motion_control(robotarm_protocol::MotionControlType::Angle);
        foc.set_motion_control(robotarm_protocol::MotionControlType::Torque);
        // foc.set_torque_control(robotarm_protocol::TorqueControlType::EstimatedCurrent);
        foc.set_torque_control(robotarm_protocol::TorqueControlType::FOCCurrent);
        foc.set_encoder_direction(simplefoc::types::SensorDirection::CCW);
        foc.set_zero_electric_angle(5.056);
        foc.state_observer.set_rotor_inertia(50. * 1e-7);
        foc.state_observer.set_speed_factor(500.);
        foc.state_observer.set_observer_bandwidth(60.);
        foc.state_observer.set_controller_bandwidth(20.);

        let loop_freq = 20_000;
        let bandwidth = 100.0;
        let axis_inductance_q = 0.00046;
        let axis_inductance_d = 0.00032;

        foc.tune_current_pids(loop_freq, bandwidth, axis_inductance_q, axis_inductance_d);
    }

    // second core runs rs485
    // #[cfg(feature = "nope")]
    embassy_rp::multicore::spawn_core1(
        p.CORE1,
        unsafe { &mut *core::ptr::addr_of_mut!(init::CORE1_STACK) },
        move || {
            let executor1 = init::EXECUTOR1.init(embassy_executor::Executor::new());
            executor1.run(|spawner| {
                let rs485 = {
                    let pin_tx = p.PIN_24;
                    let pin_rx = p.PIN_25;
                    let pin_de = p.PIN_23;

                    let mut config = embassy_rp::uart::Config::default();
                    // config.baudrate = 9600;
                    // config.baudrate = 115_200;
                    // config.baudrate = 921_600;
                    // config.baudrate = 921_600 * 2;
                    config.baudrate = robotarm_protocol::BAUD_RATE as u32;

                    let mut pin_de =
                        embassy_rp::gpio::Output::new(pin_de, embassy_rp::gpio::Level::Low);

                    // let mut uart_tx =
                    //     embassy_rp::uart::UartTx::new(p.UART0, pin_tx, p.DMA_CH0, Irqs, config);
                    // let mut uart_rx =
                    //     embassy_rp::uart::UartRx::new(p.UART1, pin_rx, Irqs, p.DMA_CH1, config);

                    let mut uart =
                        embassy_rp::uart::Uart::new_blocking(p.UART1, pin_tx, pin_rx, config);

                    let (uart_tx, uart_rx) = uart.split();

                    let mut rs485 = crate::hardware::sp3485::Sp3485::new(uart_rx, uart_tx, pin_de);

                    rs485
                };

                let cmd_tx = crate::comms::CMD_CHAN0.sender();
                let log_rx = crate::comms::LOG_CHAN.receiver();

                spawner.spawn(
                    crate::comms::rs485::rs485_logger_task(rs485, cmd_tx, log_rx, motor_id)
                        .unwrap(),
                );

                // spawner.spawn(crate::hardware::rgb_led::leds_task(status_leds).unwrap());
            });
        },
    );

    let executor0 = init::EXECUTOR0.init(embassy_executor::Executor::new());
    executor0.run(|spawner| {
        // spawner.spawn(crate::init::core1_task(foc, None, spawner).unwrap());
        spawner.spawn(crate::init::core1_task(foc, spawner).unwrap());
    });
}

/// MARK: Main Prev
#[cfg(feature = "nope")]
// #[cortex_m_rt::entry]
fn main() -> ! {
    let p = embassy_rp::init(Default::default());

    // let config = Config::new(ClockConfig::system_freq(200_000_000).unwrap());
    // let p = embassy_rp::init(config);

    debug!(
        "Clock frequency: {} MHz",
        embassy_rp::clocks::clk_sys_freq() / 1_000_000
    );
    let core_voltage = embassy_rp::clocks::core_voltage().unwrap();
    info!("Core voltage: {}", core_voltage);

    debug!(
        "core voltage: {:?}",
        embassy_rp::clocks::ClockConfig::default().core_voltage
    );

    // let voltage_limit = 2.0;
    let voltage_limit = 3.;
    // let voltage_limit_a = 6.;
    // let voltage_limit_b = 6.;
    // let voltage_limit = 8.;
    // let voltage_limit = 8.;
    // let voltage_limit = 10.;
    // let voltage_limit = 12.;
    // let voltage_limit = 18.;

    let supply_voltage = 12.0;
    // let supply_voltage = 16.0;
    // let supply_voltage = 20.0;

    // #[cfg(feature = "nope")]
    let spi_bus1 = {
        let miso = p.PIN_12;
        let mosi = p.PIN_15;

        let sck = p.PIN_14;
        // let cs = p.PIN_13;

        let spi = embassy_rp::spi::Spi::new(
            p.SPI1,
            sck,
            mosi,
            miso,
            p.DMA_CH2,
            p.DMA_CH3,
            Irqs,
            embassy_rp::spi::Config::default(),
        );

        // static SPI_BUS1: StaticCell<hardware::Spi1Bus> = StaticCell::new();
        let spi_bus = hardware::SPI_BUS1.init(embassy_sync::mutex::Mutex::new(spi));
        spi_bus
    };

    #[cfg(feature = "nope")]
    let spi_bus0 = {
        let miso = p.PIN_20;
        let mosi = p.PIN_19;

        let sck = p.PIN_18;
        // let cs = p.PIN_21;

        let spi = embassy_rp::spi::Spi::new(
            p.SPI0,
            sck,
            mosi,
            miso,
            p.DMA_CH0,
            p.DMA_CH1,
            Irqs,
            embassy_rp::spi::Config::default(),
        );

        // static SPI_BUS0: StaticCell<hardware::Spi0Bus> = StaticCell::new();
        let spi_bus = hardware::SPI_BUS0.init(embassy_sync::mutex::Mutex::new(spi));
        spi_bus
    };

    // #[cfg(feature = "nope")]
    let encoder1 = {
        let cs = embassy_rp::gpio::Output::new(p.PIN_13, embassy_rp::gpio::Level::High);

        let spi_cfg = embassy_rp::spi::Config::default();

        let mut spi_dev = embassy_embedded_hal::shared_bus::asynch::spi::SpiDeviceWithConfig::new(
            spi_bus1, cs, spi_cfg,
        );

        // crate::hardware::mt_6701_ssi::MT6701::new(spi_dev)
        crate::hardware::mt6816::Mt6816::new(spi_dev)
    };

    #[cfg(feature = "nope")]
    let encoder0 = {
        let miso = p.PIN_12;
        // let mosi = p.PIN_15;

        let sck = p.PIN_14;
        let cs = p.PIN_13;

        let mut config = embassy_rp::spi::Config::default();
        config.frequency = 4_000_000;
        config.polarity = embassy_rp::spi::Polarity::IdleHigh;
        config.phase = embassy_rp::spi::Phase::CaptureOnSecondTransition;
        // let mut spi = embassy_rp::spi::Spi::new_blocking(p.SPI0, sck, mosi, miso, config);

        let mut spi =
            embassy_rp::spi::Spi::new_rxonly(p.SPI1, sck, miso, p.DMA_CH2, p.DMA_CH3, Irqs, config);

        // Configure CS
        let mut cs = embassy_rp::gpio::Output::new(cs, embassy_rp::gpio::Level::Low);

        // let mut buf: [u8; 4] = [0; 4];

        let mut encoder: hardware::mt_6701_ssi::MT6701<embassy_rp::spi::Spi<'static, _, _>> =
            crate::hardware::mt_6701_ssi::MT6701::new(spi, cs);

        encoder
    };

    #[cfg(feature = "nope")]
    let encoder1 = {
        let cs = p.PIN_21; // Z, yellow, orange
        let miso = p.PIN_20; // SDA, brown, brown
        let sck = p.PIN_18; // SCL, blue, red

        let mut config = embassy_rp::spi::Config::default();
        config.frequency = 4_000_000;

        config.polarity = embassy_rp::spi::Polarity::IdleHigh;
        config.phase = embassy_rp::spi::Phase::CaptureOnSecondTransition;
        // let mut spi = embassy_rp::spi::Spi::new_blocking(p.SPI0, sck, mosi, miso, config);

        let mut spi =
            embassy_rp::spi::Spi::new_rxonly(p.SPI0, sck, miso, p.DMA_CH0, p.DMA_CH1, Irqs, config);

        // Configure CS
        let mut cs = embassy_rp::gpio::Output::new(cs, embassy_rp::gpio::Level::Low);

        // let mut buf: [u8; 4] = [0; 4];

        let mut encoder = crate::hardware::mt_6701_ssi::MT6701::new(spi, cs);

        // let mut encoder: hardware::mt_6701_ssi::MT6701<embassy_rp::spi::Spi<'static, _, _>> =
        //     crate::hardware::mt_6701_ssi::MT6701::new(spi, cs);

        encoder
    };

    #[cfg(feature = "nope")]
    let output_encoder0 = {
        let sda = p.PIN_16;
        let scl = p.PIN_17;

        let mut i2c_config = embassy_rp::i2c::Config::default();
        i2c_config.frequency = 400_000; // 400 kHz
        // i2c_config.frequency = 1_000_000; // 1 MHz
        let mut i2c = embassy_rp::i2c::I2c::new_async(p.I2C0, scl, sda, Irqs, i2c_config);
        // let mut i2c = embassy_rp::i2c::I2c::new_blocking(p.I2C0, scl, sda, i2c_config);

        let mut encoder = crate::hardware::mt_6701::MT6701::new(i2c);

        encoder
    };

    #[cfg(feature = "nope")]
    let output_encoder0 = ();

    #[cfg(feature = "nope")]
    let current_sensor = {
        let sda = p.PIN_16;
        let scl = p.PIN_17;

        let mut i2c_config = embassy_rp::i2c::Config::default();
        i2c_config.frequency = 1_000_000;

        let mut i2c = embassy_rp::i2c::I2c::new_async(p.I2C0, scl, sda, Irqs, i2c_config);

        let address0 = 0b1000000;
        let address1 = 0b1000001;
        crate::hardware::ina226::INA226::new(i2c, address0, address1)
    };

    #[cfg(feature = "nope")]
    // ACS712
    let current_sensor = {
        use embassy_rp::adc::{Adc, Channel, Config, InterruptHandler};
        use embassy_rp::gpio::Pull;

        let mut adc = Adc::new(p.ADC, Irqs, Config::default());
        let mut dma = embassy_rp::dma::Channel::new(p.DMA_CH4, Irqs);
        // let mut pin0 = Channel::new_pin(p.PIN_26, Pull::Up);
        // let mut pin1 = Channel::new_pin(p.PIN_27, Pull::Up);

        let mut pin0 = Channel::new_pin(p.PIN_26, Pull::None);
        // let mut pin1 = Channel::new_pin(p.PIN_27, Pull::None);

        // testing
        let mut pin1 = Channel::new_pin(p.PIN_28, Pull::None);

        // Peri<'_, impl dma::Channel>
        // adc.read_many(&mut pin, &mut buf, div, dma.reborrow()).await.unwrap();

        let mut sensor = crate::hardware::acs712::ACS712::new(pin0, pin1, adc, dma);

        sensor
    };

    // INA240
    #[cfg(feature = "nope")]
    let current_sensor = {
        use embassy_rp::adc::{Adc, Channel, Config, InterruptHandler};
        use embassy_rp::gpio::Pull;

        // let mut adc = Adc::new(p.ADC, Irqs, Config::default());
        let mut adc = Adc::new_blocking(p.ADC, Config::default());
        let mut dma = embassy_rp::dma::Channel::new(p.DMA_CH4, Irqs);

        let mut pin0 = Channel::new_pin(p.PIN_26, Pull::None);
        let mut pin1 = Channel::new_pin(p.PIN_27, Pull::None);

        let mut sensor = crate::hardware::ina240::INA240::new(pin0, pin1, adc, dma);

        sensor
    };

    // flipped
    let (pwm_driver1, pwm_driver0) = {
        let mut c = embassy_rp::pwm::Config::default();
        // let desired_freq_hz = 24_000 * 1;
        // let desired_freq_hz = 24_000 * 2;
        let desired_freq_hz = 24_000 * 2 * 2;
        let clock_freq_hz = embassy_rp::clocks::clk_sys_freq();

        let div = 1;
        let period = (clock_freq_hz / (desired_freq_hz * div as u32)) as u16 - 1;

        c.top = period;
        c.divider = div.into();
        c.phase_correct = true;

        // c.invert_a = true;
        // c.invert_b = true;

        // debug!("PWM top: {}", c.top);
        // debug!("PWM divider: {}", c.divider);
        // debug!("PWM phase_correct: {}", c.phase_correct);

        let pwm0 = embassy_rp::pwm::Pwm::new_output_a(p.PWM_SLICE1, p.PIN_2, c.clone());
        let pwm12 = embassy_rp::pwm::Pwm::new_output_ab(p.PWM_SLICE2, p.PIN_4, p.PIN_5, c.clone());

        let enable_pin0 = embassy_rp::gpio::Output::new(p.PIN_6, embassy_rp::gpio::Level::Low);
        let driver0: simplefoc::pwm_driver::PWMDriver<'static> =
            crate::simplefoc::pwm_driver::PWMDriver::new(
                pwm0,
                pwm12,
                enable_pin0,
                c.clone(),
                voltage_limit,
                supply_voltage,
            );

        let pwm3 = embassy_rp::pwm::Pwm::new_output_b(p.PWM_SLICE3, p.PIN_7, c.clone());
        let pwm45 = embassy_rp::pwm::Pwm::new_output_ab(p.PWM_SLICE4, p.PIN_8, p.PIN_9, c.clone());

        let enable_pin1 = embassy_rp::gpio::Output::new(p.PIN_10, embassy_rp::gpio::Level::Low);
        let driver1: simplefoc::pwm_driver::PWMDriver<'static> =
            crate::simplefoc::pwm_driver::PWMDriver::new(
                pwm3,
                pwm45,
                enable_pin1,
                c,
                voltage_limit,
                supply_voltage,
            );

        (driver0, driver1)
    };

    #[cfg(feature = "picoA")]
    // let (motor_config0, motor_config1) = (MOTOR_CONFIG_4015, MOTOR_CONFIG_GM5208_24);
    let (motor_config0, motor_config1) = (unimplemented!(), unimplemented!());

    #[cfg(feature = "picoB")]
    let (motor_config0, motor_config1) = (MOTOR_CONFIG_GM4108, MOTOR_CONFIG_GM3506);

    #[cfg(feature = "picoC")]
    let (motor_config0, motor_config1) = (MOTOR_CONFIG_GM3506, MOTOR_CONFIG_GM3506);

    #[cfg(feature = "testing")]
    // let (motor_config0, motor_config1) = (MOTOR_CONFIG_GM4108, MOTOR_CONFIG_GM5208_24);
    // let (motor_config0, motor_config1) = (MOTOR_CONFIG_GM5208_24, MOTOR_CONFIG_GM5208_24);
    // let (motor_config0, motor_config1) = (MOTOR_CONFIG_GL60, MOTOR_CONFIG_GL60);
    // let (motor_config0, motor_config1) = (MOTOR_CONFIG_GL60, MOTOR_CONFIG_GM5208_24);
    let (motor_config0, motor_config1) = (MOTOR_CONFIG_GM3506, MOTOR_CONFIG_GM3506);

    #[cfg(feature = "picoA")]
    // let (output_encoder0, output_encoder1) = (None, Some(output_encoder0));
    let output_encoder1 = Some(output_encoder0);

    let usb = comms::logger::CommsLogger::new();
    // let driver = embassy_rp::usb::Driver::new(p.USB, Irqs);

    #[cfg(feature = "nope")]
    let max485 = {
        static TX_BUF: StaticCell<[u8; 16]> = StaticCell::new();
        let tx_buf = &mut TX_BUF.init([0; 16])[..];
        static RX_BUF: StaticCell<[u8; 16]> = StaticCell::new();
        let rx_buf = &mut RX_BUF.init([0; 16])[..];

        let mut config = embassy_rp::uart::Config::default();
        config.baudrate = 115_200;
        // config.baudrate = 9600;

        let mut uart = embassy_rp::uart::BufferedUart::new(
            p.UART0, p.PIN_16, p.PIN_17, Irqs, tx_buf, rx_buf, config,
        );

        let mut enable = embassy_rp::gpio::Output::new(p.PIN_18, embassy_rp::gpio::Level::Low);

        crate::comms::max485::Max485::new(uart, enable)
    };

    let usb2 = usb.clone();

    let foc1 = crate::simplefoc::foc_types::SimpleFOC::new(
        MOTOR_ID_A,
        encoder1,
        None::<()>,
        // Some(current_sensor),
        // None,
        // Some(crate::simplefoc::current_read_task::CURRENT_CHANNEL.receiver()),
        // Some(crate::simplefoc::current_read_task::ELEC_ANGLE_CHANNEL.sender()),
        pwm_driver1,
        motor_config1,
        usb,
        // None,
    );

    // second core runs USB
    #[cfg(feature = "nope")]
    embassy_rp::multicore::spawn_core1(
        p.CORE1,
        unsafe { &mut *core::ptr::addr_of_mut!(init::CORE1_STACK) },
        move || {
            let executor1 = init::EXECUTOR1.init(embassy_executor::Executor::new());
            executor1.run(|spawner| {
                // crate::comms::usb_raw::usb_init(&spawner, driver);

                #[cfg(feature = "nope")]
                {
                    let spi_bus1 = {
                        let miso = p.PIN_12;
                        let mosi = p.PIN_15;

                        let sck = p.PIN_14;
                        // let cs = p.PIN_13;

                        let spi = embassy_rp::spi::Spi::new(
                            p.SPI1,
                            sck,
                            mosi,
                            miso,
                            p.DMA_CH2,
                            p.DMA_CH3,
                            Irqs,
                            embassy_rp::spi::Config::default(),
                        );

                        static SPI_BUS1: StaticCell<hardware::Spi1Bus> = StaticCell::new();
                        let spi_bus = SPI_BUS1.init(embassy_sync::mutex::Mutex::new(spi));
                        spi_bus
                    };

                    let encoder0 = {
                        let cs =
                            embassy_rp::gpio::Output::new(p.PIN_13, embassy_rp::gpio::Level::High);
                        let spi_cfg = embassy_rp::spi::Config::default();
                        let mut spi_dev =
                            embassy_embedded_hal::shared_bus::asynch::spi::SpiDeviceWithConfig::new(
                                spi_bus1, cs, spi_cfg,
                            );
                        crate::hardware::mt_6701_ssi::MT6701::new(spi_dev)
                    };

                    // #[cfg(feature = "nope")]
                    let foc0 = crate::simplefoc::foc_types::SimpleFOC::new(
                        MOTOR_ID_A,
                        encoder0,
                        None::<()>,
                        // Some(current_sensor),
                        // None,
                        // None,
                        pwm_driver0,
                        motor_config0,
                        usb2,
                        // None,
                    );

                    spawner.spawn(crate::init::core0_task(foc0, None).unwrap());
                    // spawner.spawn(crate::init::test_task(usb2, encoder0).unwrap());
                }

                // spawner.spawn(
                //     crate::simplefoc::current_read_task::core1_task_current_sens(current_sensor)
                //         .unwrap(),
                // );

                //
            });
        },
    );

    let pin_tx = p.PIN_20; // purple
    let pin_rx = p.PIN_21; // blue
    let pin_de = p.PIN_19; // grey
    let uart = p.UART1;

    // second core runs rs485
    // #[cfg(feature = "nope")]
    embassy_rp::multicore::spawn_core1(
        p.CORE1,
        unsafe { &mut *core::ptr::addr_of_mut!(init::CORE1_STACK) },
        move || {
            let executor1 = init::EXECUTOR1.init(embassy_executor::Executor::new());
            executor1.run(|spawner| {
                let mut pin_de =
                    embassy_rp::gpio::Output::new(pin_de, embassy_rp::gpio::Level::Low);
                let mut config = embassy_rp::uart::Config::default();
                // config.baudrate = 9600;
                config.baudrate = 115_200;
                // config.baudrate = 921_600;
                // config.baudrate = 921_600 * 2;
                // let mut uart = embassy_rp::uart::Uart::new_blocking(uart, pin_tx, pin_rx, config);

                let cmd_tx0 = crate::comms::CMD_CHAN0.sender();
                let log_rx = crate::comms::LOG_CHAN.receiver();

                // let rs485 = crate::hardware::sp3485::Sp3485::new(uart, pin_de);

                // spawner
                //     .spawn(crate::comms::rs485::rs485_logger_task(
                //         rs485, cmd_tx0, log_rx, pin_de,
                //     ))
                //     .unwrap();

                // crate::comms::max485::init_rs485_logger(&spawner, max485);
            });
        },
    );

    // second core runs motor
    #[cfg(feature = "nope")]
    embassy_rp::multicore::spawn_core1(
        p.CORE1,
        unsafe { &mut *core::ptr::addr_of_mut!(init::CORE1_STACK) },
        move || {
            let executor1 = init::EXECUTOR1.init(embassy_executor::Executor::new());
            executor1.run(|spawner| {
                spawner.spawn(crate::init::core1_task(foc1)).unwrap();
            });
        },
    );

    let executor0 = init::EXECUTOR0.init(embassy_executor::Executor::new());
    executor0.run(|spawner| {
        // spawner.spawn(crate::init::core0_task0(foc0)).unwrap();
        // spawner.spawn(crate::init::core0_task1(foc1)).unwrap();

        // spawner
        //     // .spawn(crate::init::core0_task0(foc0, output_encoder0))
        //     .spawn(crate::init::core0_task0(foc0, None))
        //     .unwrap();

        // crate::comms::usb::UsbMonitor::init(&spawner, driver);
        // crate::comms::usb_raw::usb_init(&spawner, driver);

        // crate::comms::usb_raw::usb_init(&spawner, driver);

        spawner.spawn(crate::init::core1_task(foc1, None).unwrap());

        #[cfg(feature = "nope")]
        {
            let encoder0 = {
                let cs = embassy_rp::gpio::Output::new(p.PIN_13, embassy_rp::gpio::Level::High);
                let spi_cfg = embassy_rp::spi::Config::default();
                let mut spi_dev =
                    embassy_embedded_hal::shared_bus::asynch::spi::SpiDeviceWithConfig::new(
                        spi_bus1, cs, spi_cfg,
                    );
                crate::hardware::mt_6701_ssi::MT6701::new(spi_dev)
            };

            // #[cfg(feature = "nope")]
            let foc0 = crate::simplefoc::foc_types::SimpleFOC::new(
                MOTOR_ID_A,
                encoder0,
                None::<()>,
                // Some(current_sensor),
                // None,
                // None,
                pwm_driver0,
                motor_config0,
                usb2,
                // None,
            );
            spawner.spawn(crate::init::core0_task(foc0, None).unwrap());
        }

        // crate::comms::usb::UsbMonitor::init(&spawner, driver);
        // crate::comms::usb_raw::usb_init(&spawner, driver);

        // spawner.spawn(crate::init::core0_task1(foc)).unwrap();
    });
}

// #[embassy_executor::task]
#[cfg(feature = "nope")]
async fn test_foc(
    mut foc: crate::simplefoc::foc_types::SimpleFOC<
        'static,
        // hardware::as5600::AS5600<
        //     embassy_rp::i2c::I2c<'static, embassy_rp::peripherals::I2C1, embassy_rp::i2c::Async>,
        // >,
        hardware::mt_6701::MT6701<
            embassy_rp::i2c::I2c<'static, embassy_rp::peripherals::I2C1, embassy_rp::i2c::Async>,
        >,
    >,
) {
    info!("Starting FOC test");
    // let update_rate_hz = 9000;
    let update_rate_hz = 1_000;
    let print_rate_hz = 20;
    let time_limit = 10;

    let mut ticker = Ticker::every(embassy_time::Duration::from_micros(
        1_000_000 / update_rate_hz,
    ));
    let n_max = update_rate_hz / print_rate_hz;
    let max_time = Instant::now() + embassy_time::Duration::from_secs(time_limit);
    let mut n = 0;

    // foc.disable();

    // let angle_target = 1.0;
    // let angle_current = 0.0;

    // let mut pid = crate::simplefoc::pid::PIDController::new(1.0, 0.0, 0.0, 0.0, 12.0);

    // let mut vn = 0;
    // let mut vs = 0.;

    let mut len = 0;
    let mut sum = 0;
    let mut min = u64::MAX;
    let mut max = u64::MIN;

    debug!("starting test loop");
    loop {
        ticker.next().await;
        // foc.debug_update_sensor().await;

        // if v.abs() > 0.01 {
        //     // debug!("Angle: {}", foc.debug_encoder().get_angle());
        //     // debug!("Velocity: {}", v);
        //     debug!("Raw angle: {}", foc.debug_encoder().get_raw_angle());
        // }

        // let angle = foc.encoder.sample_raw().await.unwrap();
        // len += 1;
        // sum += angle as u64;

        // min = min.min(angle as u64);
        // max = max.max(angle as u64);

        let t_us = Instant::now().as_micros();
        foc.encoder.update(t_us).await.unwrap();
        foc.run_commands().await;

        // vn += 1;
        // vs += v;
        if n >= n_max {
            n = 0;

            // let v = foc.get_shaft_velocity();
            // // let v = foc.debug_encoder().get_velocity();

            let position = foc.encoder.get_mechanical_angle();
            let v = foc.encoder.get_velocity();

            debug!(
                "Angle: {}, Velocity: {}",
                // libm::roundf(angle * 1000.) / 1000. * (180. / core::f32::consts::PI),
                position,
                v,
            );

            // foc.send_debug_message(robotarm_protocol::SerialLogMessage::MotorData {
            //     id: 0,
            //     timestamp: t_us,
            //     target: 0.0,
            //     position: foc.encoder.get_angle(),
            //     angle: foc.encoder.get_mechanical_angle(),
            //     velocity: v,
            // })
            // .await;

            // debug!(
            //     "Angle: {}, velocity: {}",
            //     foc.debug_encoder().get_angle(),
            //     // v
            //     0.0,
            // );
            // let v = vs / (vn as f32);
            // vn = 0;
            // vs = 0.;
            // debug!("Velocity: {}", v);
            //
        } else {
            n += 1;
        }

        #[cfg(feature = "nope")]
        if Instant::now() > max_time {
            // let avg = sum as u64 / len as u64;
            // debug!(
            //     "Average raw angle: {}, n: {}, min: {}, max: {}, range: {}",
            //     avg,
            //     len,
            //     min,
            //     max,
            //     max - min
            // );

            info!("Halting FOC test");
            foc.disable();
            break;
        }
    }
}

// #[embassy_executor::task]
#[cfg(feature = "nope")]
async fn loop_foc(
    mut foc: crate::simplefoc::foc_types::SimpleFOC<
        'static,
        // hardware::as5600::AS5600<
        //     embassy_rp::i2c::I2c<'static, embassy_rp::peripherals::I2C1, embassy_rp::i2c::Async>,
        // >,
        hardware::mt_6701::MT6701<
            embassy_rp::i2c::I2c<'static, embassy_rp::peripherals::I2C1, embassy_rp::i2c::Async>,
        >,
    >,
) {
    let update_rate_hz = 20_000;
    // let print_rate_hz = 100;
    // let time_limit = 1.5;
    let time_limit = 2.;

    let mut ticker = Ticker::every(embassy_time::Duration::from_micros(
        1_000_000 / update_rate_hz,
    ));
    // let n_max = update_rate_hz / print_rate_hz;
    let mut max_time =
        Instant::now() + embassy_time::Duration::from_millis((time_limit * 1000.) as u64);

    foc.set_debug_freq(10);

    foc.enable();

    // let tgt = 1.64;
    let mut tgt = 1.0;
    foc.set_target_position(tgt);

    // let tgt = 60.;

    let mut x = 0;
    foc.set_target_velocity(3.14 * 1.);

    // // foc.set_target_torque(0.);
    // foc.set_target_torque(0.05);

    let v = 3.14;

    let mut cmd_buf = heapless::Vec::<_, 4>::new();

    info!("Starting main loop");
    loop {
        ticker.next().await;
        foc.run_commands(&mut cmd_buf).await;
        foc.update_foc().await;

        // #[cfg(feature = "nope")]
        if Instant::now() > max_time {
            match x {
                0 => {
                    // info!("Setting velocity to -1");
                    x = 1;
                    // foc.set_target_position(1.0);
                    foc.set_target_velocity(v * -1.);
                }
                _ => {
                    // info!("Setting velocity to 1");
                    x = 0;
                    // foc.set_target_position(6.);
                    foc.set_target_velocity(v * 1.);
                } // 1 => {
                  //     // info!("Setting velocity to 0");
                  //     x = 2;
                  //     // foc.set_target_position(3.);
                  //     foc.set_target_velocity(3.14 * 0.);
                  // }
            }
            max_time = max_time + embassy_time::Duration::from_millis((time_limit * 1000.) as u64);
        }

        // if Instant::now() > max_time {
        //     tgt += 3.14 / 2.;
        //     foc.set_target_position(tgt);
        //     max_time = max_time + embassy_time::Duration::from_millis((time_limit * 1000.) as u64);
        // }

        // if Instant::now() > max_time {
        //     info!("Halting FOC loop");
        //     foc.disable();
        //     break;
        // }
    }
}
