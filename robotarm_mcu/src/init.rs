use defmt::{debug, error, info, trace, warn};

use embassy_futures::yield_now;
use embassy_time::{Instant, Ticker, Timer};
use robotarm_protocol::{SerialCommand, types::MotionControlType};
use static_cell::StaticCell;

use crate::{
    Irqs, MOTOR_ID_A,
    hardware::{
        current_sensor::CurrentSensor,
        encoder_sensor::EncoderSensor,
        // ina226::INA226,
        // ina240::INA240,
    },
};

pub static mut CORE1_STACK: embassy_rp::multicore::Stack<{ 1024 * 4 }> =
    // pub static mut CORE1_STACK: embassy_rp::multicore::Stack<{ 1024 * 8 }> =
    embassy_rp::multicore::Stack::new();
pub static EXECUTOR0: StaticCell<embassy_executor::Executor> = StaticCell::new();
pub static EXECUTOR1: StaticCell<embassy_executor::Executor> = StaticCell::new();

#[embassy_executor::task]
// #[cfg(feature = "nope")]
pub async fn core1_task(
    mut foc: crate::simplefoc::foc_types::SimpleFOC<
        'static,
        // crate::hardware::mt_6701_ssi::MT6701<
        //     // embassy_rp::spi::Spi<'static, embassy_rp::peripherals::SPI0, embassy_rp::spi::Async>,
        //     embassy_rp::peripherals::SPI0,
        // >,
        crate::hardware::mt6816::Mt6816<
            embassy_rp::peripherals::SPI0,
            // embassy_rp::peripherals::SPI1,
        >,
        // INA226<
        //     embassy_rp::i2c::I2c<'static, embassy_rp::peripherals::I2C0, embassy_rp::i2c::Async>,
        // >,
        // INA240<embassy_rp::peripherals::DMA_CH0>,
        // crate::hardware::ina240::INA240,
        // crate::hardware::acs712::ACS712,
    >,
    // mut output_encoder: Option<
    //     crate::hardware::mt_6701::MT6701<
    //         embassy_rp::i2c::I2c<'static, embassy_rp::peripherals::I2C0, embassy_rp::i2c::Async>,
    //     >,
    // >,
    spawner: embassy_executor::Spawner,
) {
    // // needed on multicore?
    // Timer::after_millis(100).await;

    // let commands_freq = 50;
    // let commands_interval = embassy_time::Duration::from_micros(1_000_000 / commands_freq);
    // let mut commands_next_update = (Instant::now() + commands_interval).as_micros();

    // foc.init_foc().await;

    // let freq = match embassy_rp::clocks::clk_sys_freq() {
    //     //
    //     0 => 150_000_000,
    //     f => f,
    // };
    // // let reset_delay = ((300_000u64 * freq as u64) / 3_000_000_000) as u32;
    // let ns_to_delay = |ns: u64| -> u32 {
    //     let total_cycles = (ns * freq as u64) / 1_000_000_000;
    //     // Subtract 1-2 iterations to account for register writes and loop branches
    //     ((total_cycles / 3).saturating_sub(1)) as u32
    // };
    // let delay = ns_to_delay(1_000_000);
    // cortex_m::asm::delay(delay);

    // let _ = foc.encoder.update(Instant::now().as_micros()).await;
    // Timer::after_millis(1).await;
    // foc.enable();

    // test_init(&mut foc).await;

    // foc_loop(&mut foc, &mut output_encoder).await;
    foc_loop(&mut foc).await;
    // foc_task(&mut foc, &mut output_encoder).await;
    // foc_task(foc).await;

    // spawner.spawn(foc_task(foc, output_encoder).unwrap());
}

#[inline(never)]
#[cold]
async fn test_init(
    foc: &mut crate::simplefoc::foc_types::SimpleFOC<
        'static,
        crate::hardware::mt6816::Mt6816<embassy_rp::peripherals::SPI0>,
    >,
) {
    // foc.init();

    // debug!("Starting Init");

    // let t0 = embassy_rp::clocks::RoscRng::next_u8();
    // if t0 < 127 {
    //     debug!("Running init");
    //     let _ = foc.encoder.update(Instant::now().as_micros()).await;
    //     Timer::after_millis(1).await;
    //     foc.enable();
    // } else {
    //     debug!("Not running init");
    // }

    // debug!("Running init");
    // let _ = foc.encoder.update(Instant::now().as_micros());
    // Timer::after_millis(1).await;
    // foc.enable();

    foc.init_foc().await;

    // foc.disable();

    // debug!("Done init");
    //
}

// #[embassy_executor::task]
// pub async fn foc_task(
//     mut foc: crate::simplefoc::foc_types::SimpleFOC<
//         'static,
//         crate::hardware::mt6816::Mt6816<embassy_rp::peripherals::SPI0>,
//     >,
//     mut output_encoder: Option<
//         crate::hardware::mt_6701::MT6701<
//             embassy_rp::i2c::I2c<'static, embassy_rp::peripherals::I2C0, embassy_rp::i2c::Async>,
//         >,
//     >,
// ) {
//     foc_loop(&mut foc, &mut output_encoder).await;
// }

// #[unsafe(link_section = ".data.foc_loop")]
#[inline(never)]
pub async fn foc_loop<SENSOR: EncoderSensor, CURRENT: CurrentSensor>(
    mut foc: &mut crate::simplefoc::foc_types::SimpleFOC<'static, SENSOR, CURRENT>,
    // mut output_encoder: &mut Option<
    //     crate::hardware::mt_6701::MT6701<
    //         embassy_rp::i2c::I2c<'static, embassy_rp::peripherals::I2C0, embassy_rp::i2c::Async>,
    //     >,
    // >,
) -> ! {
    debug!("Starting FOC task for ID: {}", foc.id);

    let mut t0 = Instant::now();
    let mut n = 0;
    let mut c = 0;

    let time_limit = 1.;
    let mut max_time =
        Instant::now() + embassy_time::Duration::from_millis((time_limit * 1000.) as u64);

    // embassy_rp::pac::XIP_CTRL.ctr_acc().write_value(0);
    // embassy_rp::pac::XIP_CTRL.ctr_hit().write_value(0);

    // foc.disable();
    // foc.set_status(crate::hardware::rgb_led::LEDState::Disabled);

    loop {
        yield_now().await;

        let t_us = Instant::now().as_micros();

        // if t_us >= commands_next_update {
        //     foc.run_commands();
        //     commands_next_update = (Instant::now() + commands_interval).as_micros();
        // }
        // foc.run_commands().await;
        // if crate::comms::CMD_READY.load(core::sync::atomic::Ordering::Relaxed) {
        // }
        foc.run_commands();

        foc.process_async_commands().await;

        foc.loop_foc(t_us).await;
        foc.update_foc(t_us).await;
        foc.debug_loop(t_us).await;

        foc.update_leds().await;

        #[cfg(feature = "nope")]
        if let Some(output_encoder) = &mut output_encoder {
            if t_us >= output_encoder_next_update {
                output_encoder.update(t_us).await.unwrap();
                let output_position = output_encoder.get_mechanical_angle();
                // let output_velocity = output_encoder.get_velocity();

                // debug!(
                //     "Output encoder - Angle: {}, Velocity: {}",
                //     output_position, output_velocity,
                // );

                let output_position = foc.lpf_output.filter_with_timestamp(output_position, t_us);

                let output_position = if foc.output_sensor_direction
                    == crate::simplefoc::types::SensorDirection::CW
                {
                    output_position
                } else if foc.output_sensor_direction
                    == crate::simplefoc::types::SensorDirection::CCW
                {
                    -output_position
                } else {
                    output_position
                } + foc.output_sensor_offset;

                foc.send_debug_message(robotarm_protocol::SerialLogMessage::EncoderData {
                    id: foc.id,
                    timestamp: t_us,
                    position: output_position,
                    velocity: None,
                })
                .await;

                output_encoder_next_update =
                    (Instant::now() + output_encoder_update_interval_us).as_micros();
            }
        }

        let t1 = Instant::now();
        // #[cfg(feature = "nope")]
        if t1 > max_time {
            let elapsed = t1 - t0;
            let freq = c as f32 / (elapsed.as_micros() as f32 * 1e-6);
            info!(
                "ID: {}, Elapsed: {} s, Cycles: {}, Freq: {} Hz",
                foc.id,
                elapsed.as_millis() as f32 * 1e-3,
                c,
                freq
            );

            // let angle = foc.get_mechanical_angle();
            // debug!("angle: {:?}", angle);

            // let acc = embassy_rp::pac::XIP_CTRL.ctr_acc().read();
            // let hit = embassy_rp::pac::XIP_CTRL.ctr_hit().read();
            // let misses = acc.saturating_sub(hit);

            // debug!("XIP_CTRL - Acc: {}, Hit: {}, Misses: {}", acc, hit, misses);

            // embassy_rp::pac::XIP_CTRL.ctr_acc().write_value(0);
            // embassy_rp::pac::XIP_CTRL.ctr_hit().write_value(0);

            t0 = t1;
            c = 0;
            max_time = t1 + embassy_time::Duration::from_millis((time_limit * 2000.) as u64);
        } else {
            c += 1;
        }
    }

    //
}

/// Testing task
// #[embassy_executor::task]
#[cfg(feature = "nope")]
pub async fn foc_test_task<SENSOR: EncoderSensor, CURRENT: CurrentSensor>(
    mut foc: &mut crate::simplefoc::foc_types::SimpleFOC<'static, SENSOR, CURRENT>,
    mut output_encoder: &mut Option<
        crate::hardware::mt_6701::MT6701<
            embassy_rp::i2c::I2c<'static, embassy_rp::peripherals::I2C0, embassy_rp::i2c::Blocking>,
        >,
    >,
) {
    debug!("Starting FOC task for ID: {}", foc.id);

    // needed on multicore?
    Timer::after_millis(100).await;

    // // foc.set_motion_control(MotionControlType::Torque);
    // // foc.set_motion_control(MotionControlType::Velocity);
    // foc.set_motion_control(MotionControlType::Angle);
    // // foc.set_motion_control(MotionControlType::VelocityOpenLoop);

    // foc.set_torque_control(crate::simplefoc::types::TorqueControlType::Voltage);
    // foc.set_torque_control(crate::simplefoc::types::TorqueControlType::EstimatedCurrent);

    // spawner.spawn(test_foc(foc)).unwrap();

    // let update_rate_hz = 20_000;
    // // let update_rate_hz = 1_000;
    // // let time_limit = 2.;
    // let time_limit = 1.;

    // let mut ticker = Ticker::every(embassy_time::Duration::from_micros(
    //     1_000_000 / update_rate_hz,
    // ));
    // let mut max_time =
    //     Instant::now() + embassy_time::Duration::from_millis((time_limit * 1000.) as u64);

    // foc.set_debug_freq(2);
    // foc.set_debug_freq(50);
    // foc.set_debug_freq(100);
    // foc.set_debug_freq(200);
    // foc.set_debug_freq(500);
    // foc.set_debug_freq(0);

    // info!("Starting main loop");

    #[cfg(feature = "nope")]
    loop {
        ticker.next().await;

        let t_us = Instant::now().as_micros();

        foc.encoder.update(t_us).await.unwrap();
        foc.run_commands().await;

        let position = foc.encoder.get_mechanical_angle();
        let v = foc.encoder.get_velocity();

        debug!(
            "Angle: {}, Velocity: {}",
            // libm::roundf(angle * 1000.) / 1000. * (180. / core::f32::consts::PI),
            position,
            v,
        );
    }

    // basic sine wave test
    #[cfg(feature = "nope")]
    {
        let mut t0 = Instant::now();
        let mut c = 0;

        let rate_hz = 5_000;
        let mut ticker = Ticker::every(embassy_time::Duration::from_micros(1_000_000 / rate_hz));

        let mut a = 0.;
        loop {
            ticker.next().await;

            a += 0.01;

            foc._set_phase_pwm(
                libm::sinf(a + 0.5),
                libm::sinf(a + 0.5 + core::f32::consts::PI * 2. / 3.),
                libm::sinf(a + 0.5 + core::f32::consts::PI * 4. / 3.),
            );
        }
    }

    // let mut c = 0;

    // foc.current_sensor_downsample = 10;
    // foc.current_sensor_downsample = 2;

    // foc.angle_sensor_downsample = 1;
    // foc.current_sensor_downsample = 1;

    // foc.set_angle_sensor_sample_rate(Some(20_000));

    // foc.set_zero_electric_angle(1.55);
    // foc.set_zero_electric_angle(1.61);
    // foc.set_zero_electric_angle(0.602);
    // foc.set_zero_electric_angle(1.6636);

    // match foc.id {
    //     // MOTOR_ID_A => foc.set_zero_electric_angle(2.76),
    //     MOTOR_ID_B => foc.set_zero_electric_angle(2.44),
    //     // _ => foc.set_zero_electric_angle(0.0),
    //     _ => {}
    // }

    // foc.output_sensor_offset = match foc.id {
    //     0 => 0.0,
    //     1 => -220.0 * (core::f32::consts::PI / 180.),
    //     _ => 0.0,
    // };

    // let output_encoder_update_rate_hz = 10;
    // let output_encoder_update_interval_us =
    //     embassy_time::Duration::from_micros(1_000_000 / output_encoder_update_rate_hz);
    // let mut output_encoder_next_update =
    //     (Instant::now() + output_encoder_update_interval_us).as_micros();

    // foc.set_alignment_voltage(4.0);

    // foc.calibrate_encoder().await;

    // if foc.id == MOTOR_ID_A {
    //     foc.encoder
    //         .set_calibration_lut(crate::configs::ENCODER_LUT_GL60);
    // } else if foc.id == MOTOR_ID_B {
    //     foc.encoder
    //         .set_calibration_lut(crate::configs::ENCODER_LUT_GM5208_24);
    // }

    // foc.encoder
    //     .set_calibration_lut(crate::configs::ENCODER_LUT_GM3506);

    // // foc.calibrate_encoder().await;
    // foc.encoder.enable_calibration(true);

    // foc.test_calibration().await;

    // info!("Starting init");
    // foc.init();

    // info!("Starting FOC init");
    // foc.init_foc().await;
    // // spawner.spawn(loop_foc(foc)).unwrap();
    // foc.enable();

    // foc.set_velocity_tuner(10.0);

    // foc.optimize_state_observer().await;

    // foc.state_observer.set_torque_constant(0.45);
    // foc.state_observer.set_rotor_inertia(355. * 1e-7);

    // foc.state_observer.set_torque_constant(0.45);
    // foc.state_observer.set_torque_constant(0.);
    // foc.state_observer.set_rotor_inertia(100. * 1e-7);
    // foc.state_observer.set_rotor_inertia(100. * 1e-7);
    // foc.state_observer.set_rotor_inertia(50. * 1e-7);

    #[cfg(feature = "nope")]
    {
        foc.state_observer.set_rotor_inertia(100. * 1e-7);
        foc.state_observer.set_speed_factor(20.);
        foc.state_observer.set_observer_bandwidth(1500.);
        foc.state_observer.set_controller_bandwidth(300.);
    }

    #[cfg(feature = "nope")]
    {
        foc.state_observer.set_rotor_inertia(50. * 1e-7);
        foc.state_observer.set_speed_factor(20.);
        foc.state_observer.set_observer_bandwidth(1000.);
        foc.state_observer.set_controller_bandwidth(200.);
    }

    #[cfg(feature = "nope")]
    {
        // foc.state_observer.set_rotor_inertia(5000. * 1e-7);
        foc.state_observer.set_rotor_inertia(2200. * 1e-7);
        foc.state_observer.set_speed_factor(100.);
        foc.state_observer.set_observer_bandwidth(150.);
        foc.state_observer.set_controller_bandwidth(30.);
    }

    #[cfg(feature = "nope")]
    {
        foc.state_observer.set_rotor_inertia(2200. * 1e-7);
        foc.state_observer.set_speed_factor(25.);
        foc.state_observer.set_observer_bandwidth(100.);
        foc.state_observer.set_controller_bandwidth(30.);
    }

    // debug!("Finding angle limits");
    // foc.find_angle_limits().await;
    // debug!("Done");

    let mut t0 = Instant::now();
    let mut n = 0;

    // let commands_freq = 50;
    let commands_freq = 5_000;
    let commands_interval = embassy_time::Duration::from_micros(1_000_000 / commands_freq);
    let mut commands_next_update = (Instant::now() + commands_interval).as_micros();

    // #[cfg(feature = "nope")]
    loop {
        yield_now().await;

        let t_us = Instant::now().as_micros();

        // let t_us = t_us + 400_000_000;

        if t_us >= commands_next_update {
            foc.run_commands();
            commands_next_update = (Instant::now() + commands_interval).as_micros();
        }
        // foc.run_commands().await;
        // foc.run_commands();

        foc.loop_foc(t_us).await;
        foc.update_foc(t_us).await;
        foc.debug_loop(t_us).await;

        #[cfg(feature = "nope")]
        if let Some(output_encoder) = &mut output_encoder {
            if t_us >= output_encoder_next_update {
                output_encoder.update(t_us).await.unwrap();
                let output_position = output_encoder.get_mechanical_angle();
                // let output_velocity = output_encoder.get_velocity();

                // debug!(
                //     "Output encoder - Angle: {}, Velocity: {}",
                //     output_position, output_velocity,
                // );

                let output_position = foc.lpf_output.filter_with_timestamp(output_position, t_us);

                let output_position = if foc.output_sensor_direction
                    == crate::simplefoc::types::SensorDirection::CW
                {
                    output_position
                } else if foc.output_sensor_direction
                    == crate::simplefoc::types::SensorDirection::CCW
                {
                    -output_position
                } else {
                    output_position
                } + foc.output_sensor_offset;

                foc.send_debug_message(robotarm_protocol::SerialLogMessage::EncoderData {
                    id: foc.id,
                    timestamp: t_us,
                    position: output_position,
                    velocity: None,
                })
                .await;

                output_encoder_next_update =
                    (Instant::now() + output_encoder_update_interval_us).as_micros();
            }
        }

        // let t1 = Instant::now();
        #[cfg(feature = "nope")]
        if t1 > max_time {
            let elapsed = t1 - t0;
            let freq = c as f32 / (elapsed.as_micros() as f32 * 1e-6);
            info!(
                "ID: {}, Elapsed: {} s, Cycles: {}, Freq: {} Hz",
                foc.id,
                elapsed.as_millis() as f32 * 1e-3,
                c,
                freq
            );
            t0 = t1;
            c = 0;
            max_time = t1 + embassy_time::Duration::from_millis((time_limit * 2000.) as u64);
        } else {
            c += 1;
        }
    }

    //
}

// #[embassy_executor::task]
// pub async fn core1_task(driver: embassy_rp::usb::Driver<'static, embassy_rp::peripherals::USB>) {
//     // crate::comms::usb::UsbMonitor::init(&spawner, driver);
// }
