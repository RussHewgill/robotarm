use defmt::{debug, error, info, trace, warn};
use embassy_time::{Duration, Instant, Timer};

use embassy_rp::gpio::Output;
use robotarm_protocol::{
    SerialCommand, SerialLogMessage, TorqueControlType, types::MotionControlType,
};

use crate::{
    hardware::{
        current_sensor::{self, CurrentSensor},
        encoder_sensor::{EncoderSensor, N_LUT_SAMPLES},
        mt_6701::MT6701,
    },
    simplefoc::{
        bldc::BLDCMotor,
        foc_types::{FOCModulation, SimpleFOC},
        lowpass::LowPassFilter,
        pid::PIDController,
        types::{_2PI, NOT_SET, PhaseVoltages, SensorDirection},
    },
};

/// debug
impl<'a, ENCODER: EncoderSensor, CURRENT: CurrentSensor> SimpleFOC<'a, ENCODER, CURRENT> {
    // pub async fn debug_update_sensor(&mut self) {
    //     // if let Err(_e) = self.encoder.update(Instant::now().as_micros()).await {
    //     //     error!("Failed to update encoder");
    //     //     unimplemented!()
    //     // }
    //     let _ = self.encoder.update(Instant::now().as_micros()).await;
    // }

    // pub fn debug_encoder(&mut self) -> &mut MT6701<'a, DMA> {
    //     &mut self.encoder
    // }

    pub fn send_debug_message(&mut self, message: robotarm_protocol::SerialLogMessage) {
        // self.usb_logger.send_log_msg(message);
        // if let Some(logger) = &mut self.usb_logger {
        //     logger.send_log_msg(message);
        // }
        self.logger.send_log_msg(message);
    }
}

/// control, info
impl<'a, ENCODER: EncoderSensor, CURRENT: CurrentSensor> SimpleFOC<'a, ENCODER, CURRENT> {
    pub fn enable(&mut self) {
        self.enabled = true;
        // self.enable_pin.set_high();
        self.pwm_driver.enable();
        // self.pid_velocity.reset();
        // self.pid_angle.reset();
        // self.pid_current_q.reset();
        // self.pid_current_d.reset();
        // self.state_observer.reset();
    }

    pub fn disable(&mut self) {
        self.enabled = false;
        // self.enable_pin.set_low();
        self.set_phase_voltage(0., 0., 0.);
        self.pwm_driver.disable();
    }

    pub fn set_target_torque(&mut self, torque: f32) {
        self.motor.target_current = torque;
        // self.motor.target_current = torque * self.sensor_direction.multiplier();
    }

    pub fn set_target_velocity(&mut self, velocity: f32) {
        self.motor.target_shaft_velocity = velocity;
        // self.motor.target_shaft_velocity = velocity * self.sensor_direction.multiplier();
    }

    pub fn set_target_position(&mut self, position: f32) {
        self.motor.target_shaft_angle = position;
        // self.motor.target_shaft_angle = position * self.sensor_direction.multiplier();
    }

    pub fn set_motion_control(&mut self, control_type: MotionControlType) {
        self.motion_control = control_type;
    }

    pub fn set_torque_control(&mut self, control_type: TorqueControlType) {
        self.torque_controller = control_type;
    }

    pub fn set_encoder_direction(&mut self, direction: SensorDirection) {
        self.sensor_direction = direction;
    }

    pub fn set_acceleration(&self, _acceleration: ()) {
        unimplemented!()
    }

    // pub fn get_position_actual(&self) -> f32 {
    //     self.encoder.get_position() as f32
    // }

    pub fn set_voltage_limit(&mut self, voltage_limit: f32) {
        // self.motor.limit_voltage = voltage_limit;
        warn!("TODO: allow setting voltage");
    }

    pub fn get_position_requested(&self) -> f32 {
        self.motor.target_shaft_angle
    }

    pub fn print_phase_voltages(&self) {
        info!(
            "Phase Voltages: A: {} V, B: {} V, C: {} V",
            self.phase_v.a, self.phase_v.b, self.phase_v.c
        );
    }

    pub fn get_phase_voltages(&self) -> &PhaseVoltages {
        &self.phase_v
    }

    // #[cfg(feature = "nope")]
    // pub fn set_velocity_tuner(&mut self, target: f32) {
    //     self.pid_velocity_tuner = Some(crate::simplefoc::pid_tuning::PidTuner::new(
    //         &self.pid_velocity,
    //         target,
    //     ));
    // }
}

/// internal, init
impl<'a, ENCODER: EncoderSensor, CURRENT: CurrentSensor> SimpleFOC<'a, ENCODER, CURRENT> {
    pub fn init(&mut self) {
        // check driver initialized

        // self.motor_status = FOCStatus::MotorInitializing;

        if self.motor.limit_voltage > self.pwm_driver.voltage_limit {
            error!(
                "Motor voltage limit {} is higher than driver voltage limit {}, constraining to driver limit",
                self.motor.limit_voltage, self.pwm_driver.voltage_limit
            );
            self.motor.limit_voltage = self.pwm_driver.voltage_limit;
        }

        if self.motor.voltage_sensor_align > self.motor.limit_voltage {
            error!(
                "Motor voltage sensor align {} is higher than motor voltage limit {}, constraining to motor limit",
                self.motor.voltage_sensor_align, self.motor.limit_voltage
            );
            self.motor.voltage_sensor_align = self.motor.limit_voltage;
        }

        // // velocity control loop controls current
        // self.pid_velocity.set_limit(self.motor.limit_current);

        // self.pid_angle.limit = self.motor.limit_velocity;

        // self.motor_status = FOCStatus::MotorReady;
    }

    pub async fn init_foc(&mut self) {
        // self.pid_current_q.limit = self.motor.limit_voltage;
        // self.pid_current_d.limit = self.motor.limit_voltage;

        // // needs phase resistance set
        // self.pid_velocity.set_limit(self.motor.limit_current);
        // // self.pid_angle.limit = self.motor.limit_velocity;

        if let Some(current_sensor) = &mut self.current_sensor {
            current_sensor.init().await.unwrap();
        }

        // self.motor_status = FOCStatus::MotorCalibrating;

        // align motor if necessary
        // alignment necessary for encoders!
        // sensor and motor alignment - can be skipped
        // by setting motor.sensor_direction and motor.zero_electric_angle
        self.align_sensor().await;
        // self.motor.shaft_angle

        //
    }

    async fn align_sensor(&mut self) {
        let _ = self.encoder.update(Instant::now().as_micros()).await;
        Timer::after_millis(1).await;
        // let _ = self.encoder.update(Instant::now().as_micros()).await;
        // Timer::after_millis(1).await;
        self.enable();

        // self.motor.voltage_sensor_align = 0.5;
        // self.motor.voltage_sensor_align = 1.0;
        // self.motor.voltage_sensor_align = 2.0;
        // self.motor.voltage_sensor_align = 4.0;
        // self.motor.voltage_sensor_align = 6.0;
        // self.motor.voltage_sensor_align = 8.0;

        // find encoder rotation direction
        if self.sensor_direction == SensorDirection::Unknown {
            let n = 100;

            info!("Sensor direction unknown, starting alignment procedure...");
            // find natural direction
            // move one electrical revolution forward

            info!("Rotating motor forward to find natural direction...");
            for i in 0..n {
                let angle = crate::simplefoc::types::_3PI_2
                    + crate::simplefoc::types::_2PI * (i as f32) / n as f32;
                self.set_phase_voltage(self.motor.voltage_sensor_align, 0., angle);
                let _ = self.encoder.update(Instant::now().as_micros()).await;

                Timer::after_millis(2).await;
            }

            let _ = self.encoder.update(Instant::now().as_micros()).await;
            let mid_angle = self.encoder.get_angle();

            info!(
                "Mid angle: {}, now rotating backwards to find natural direction...",
                mid_angle
            );
            // move one electrical revolution backwards
            for i in (0..n).rev() {
                let angle = crate::simplefoc::types::_3PI_2
                    + crate::simplefoc::types::_2PI * (i as f32) / n as f32;
                self.set_phase_voltage(self.motor.voltage_sensor_align, 0., angle);
                let _ = self.encoder.update(Instant::now().as_micros()).await;

                Timer::after_millis(2).await;
            }

            Timer::after_millis(20).await;

            let _ = self.encoder.update(Instant::now().as_micros()).await;
            let end_angle = self.encoder.get_angle();

            let moved = (mid_angle - end_angle).abs();

            debug!(
                "Sensor alignment: mid_angle: {}, end_angle: {}, moved: {}",
                mid_angle, end_angle, moved
            );

            if (moved.abs() as f32) < (crate::simplefoc::types::_2PI / 101.0) {
                // no movement
                self.disable();
                panic!(
                    "Sensor alignment failed: no movement detected, check motor and encoder wiring"
                );
            } else if mid_angle < end_angle {
                self.sensor_direction = SensorDirection::CW;
                // info!("Sensor direction: Normal");
                info!("Sensor direction: Clockwise");
            } else {
                self.sensor_direction = SensorDirection::CCW;
                // info!("Sensor direction: Reversed");
                info!("Sensor direction: Counter-Clockwise");
            }

            // self.sensor_direction = SensorDirection::Inverted;
            // self.set_phase_voltage(self.motor.voltage_sensor_align, 0., 0.);

            // error!("TODO: implement sensor alignment procedure to determine sensor direction");

            // self.disable();
            // panic!()
            //
        }

        // zero electric angle not known
        // basic simpleFOC aligment
        #[cfg(feature = "nope")]
        if self.zero_electric_angle == NOT_SET {
            // align the electrical phases of the motor and sensor
            // set angle -90(270 = 3PI/2) degrees

            info!("Aligning sensor, rotating motor to known angle...");

            Timer::after_millis(2000).await;

            // not sure why this is needed
            self.set_phase_voltage(self.motor.voltage_sensor_align, 0., 0.);
            // Timer::after_millis(2).await;
            Timer::after_millis(50).await;

            self.set_phase_voltage(
                self.motor.voltage_sensor_align,
                0.,
                crate::simplefoc::types::_3PI_2,
            );

            // info!("Waiting for sensor to align...");

            // Timer::after_millis(700).await;
            Timer::after_millis(1000).await;

            let _ = self.encoder.update(Instant::now().as_micros()).await;

            // info!("Sensor aligned, setting zero electric angle...");

            // get the current zero electric angle
            self.zero_electric_angle = 0.;
            let electrical_angle = self.get_electrical_angle();
            self.zero_electric_angle = electrical_angle;

            info!("Zero electric angle set to {}", self.zero_electric_angle);
            // info!("Shaft angle at alignment position: {}", _shaft_angle);

            Timer::after_millis(20).await;

            // // stop everything
            self.set_phase_voltage(0., 0., 0.);
            Timer::after_millis(200).await;
        }

        // #[cfg(feature = "nope")]
        if self.zero_electric_angle == NOT_SET {
            info!("Aligning sensor, rotating motor to known angle...");

            Timer::after_millis(1000).await;

            // // not sure why this is needed
            // self.set_phase_voltage(self.motor.voltage_sensor_align, 0., 0.);
            // // Timer::after_millis(2).await;
            // Timer::after_millis(50).await;

            // self.set_phase_voltage(
            //     self.motor.voltage_sensor_align,
            //     0.,
            //     crate::simplefoc::types::_3PI_2,
            // );

            let align_angle = 3.0 * core::f32::consts::PI / 2.0; // SimpleFOC's default D-axis alignment angle

            let mut left_angles = heapless::Vec::<f32, 4>::new();
            let mut right_angles = heapless::Vec::<f32, 4>::new();

            let delay = 500;

            for _ in 0..2 {
                // approach from left
                let mut a = align_angle - 1.5;
                while a <= align_angle {
                    self.set_phase_voltage(self.motor.voltage_sensor_align, 0., a);
                    a += 0.01;
                    Timer::after_millis(3).await;
                    let _ = self.encoder.update(Instant::now().as_micros()).await;
                }
                Timer::after_millis(delay).await;
                let _ = self.encoder.update(Instant::now().as_micros()).await;
                // let angle_left = self.encoder.get_mechanical_angle();

                self.zero_electric_angle = 0.;
                // let angle_left = self.get_electrical_angle();
                let angle_left = self.get_encoder_electrical_angle();
                debug!("Angle left: {}", angle_left);
                left_angles.push(angle_left).unwrap();

                // approach from right
                let mut a = align_angle + 1.5;
                while a >= align_angle {
                    self.set_phase_voltage(self.motor.voltage_sensor_align, 0., a);
                    a -= 0.01;
                    Timer::after_millis(3).await;
                    let _ = self.encoder.update(Instant::now().as_micros()).await;
                }
                Timer::after_millis(delay).await;
                let _ = self.encoder.update(Instant::now().as_micros()).await;
                // let angle_right = self.encoder.get_mechanical_angle();

                self.zero_electric_angle = 0.;
                let angle_right = self.get_encoder_electrical_angle();
                debug!("Angle right: {}", angle_right);

                right_angles.push(angle_right).unwrap();
            }

            self.set_phase_voltage(0., 0., 0.);

            let avg_left = left_angles.iter().copied().sum::<f32>() / left_angles.len() as f32;
            let avg_right = right_angles.iter().copied().sum::<f32>() / right_angles.len() as f32;

            debug!("Avg left angle: {}", avg_left);
            debug!("Avg right angle: {}", avg_right);

            let avg_angle = (avg_left + avg_right) / 2.0;
            // let angle =
            //     self.sensor_direction.multiplier() * avg_angle * self.motor.pole_pairs as f32;
            // let angle = angle - align_angle;

            // let angle = Self::normalize_angle(angle);

            self.zero_electric_angle = avg_angle;
            info!("Zero electric angle set to {}", self.zero_electric_angle);
        } else {
            debug!(
                "Zero electric angle already set to {}, skipping alignment",
                self.zero_electric_angle
            );
        }
        // self.disable();
    }

    pub async fn find_angle_limits(&mut self) -> (f32, f32) {
        let commands_freq = 50;
        let commands_interval = embassy_time::Duration::from_micros(1_000_000 / commands_freq);
        let mut commands_next_update = (Instant::now() + commands_interval).as_micros();

        let mut end_cw = 0.0;
        let mut end_ccw = 0.0;

        let mut ccw = false;

        let vel_threshold = 0.05; // rad/s
        let dist_threshold = self.state_observer.get_b0() * 0.5;

        // let vel = 0.5;

        // self.set_motion_control(MotionControlType::Velocity);
        // self.set_target_velocity(vel);

        self.set_motion_control(MotionControlType::Angle);
        let mut target = self.get_mechanical_angle();
        self.set_target_position(target);

        let prev_speed_factor = self.state_observer.get_speed_factor();
        self.state_observer.set_speed_factor(5.0);

        // ADRC only works in angle mode, so increment the target position by a small amount each step to move the motor
        let pos_freq = 10;
        let pos_interval = embassy_time::Duration::from_micros(1_000_000 / pos_freq);
        let mut pos_next_update = (Instant::now() + pos_interval).as_micros();

        let vel = 3.0; // rad/s
        let pos_increment = vel / pos_freq as f32;
        debug!("pos_increment: {}", pos_increment);

        let angle_buffer = 0.0175; // rad, buffer to avoid hitting the endstop too hard, ~1.0 deg

        loop {
            embassy_futures::yield_now().await;

            let t_us = Instant::now().as_micros();

            // let t_us = t_us + 400_000_000;

            if t_us >= commands_next_update {
                self.run_commands();
                commands_next_update = (Instant::now() + commands_interval).as_micros();
            }

            if self.enabled && t_us >= pos_next_update {
                target += pos_increment;
                self.set_target_position(target);
                pos_next_update = (Instant::now() + pos_interval).as_micros();
            }

            self.loop_foc(t_us).await;
            self.update_foc(t_us).await;

            let vel = self.state_observer.get_state_velocity();
            let dist = self.state_observer.get_state_disturbance();

            if vel.abs() < vel_threshold && dist.abs() > dist_threshold {
                if ccw {
                    // break (end_cw, self.get_mechanical_angle());
                    end_ccw = self.get_mechanical_angle();
                    break;
                } else {
                    debug!("Endstop found: {}", self.get_mechanical_angle());
                    end_cw = self.get_mechanical_angle();

                    self.set_target_velocity(-vel);
                    // ccw = true;

                    break;
                }
            }
        }

        self.state_observer.set_speed_factor(prev_speed_factor);

        let end_cw2 = end_cw * (1. + (angle_buffer / _2PI));
        let end_ccw2 = end_ccw * (1. - (angle_buffer / _2PI));

        debug!("Angle limits found:  CW: {}, CCW: {}", end_cw, end_ccw);
        debug!("Angle limits buffer: CW: {}, CCW: {}", end_cw2, end_ccw2);

        (end_cw, end_ccw)
    }

    #[cfg(feature = "nope")]
    pub async fn find_angle_limits(&mut self) -> (f32, f32) {
        // start turning slowly in one direction until the encoder stops moving, then record the angle

        let mut encoder_pos_prev = self.encoder.get_angle();

        self.set_motion_control(MotionControlType::Velocity);

        let vel = 2.0; // rad/s

        let angle_update_rate = 20;
        let angle_update_period = Duration::from_micros(1_000_000 / angle_update_rate);
        let mut angle_next_update = (Instant::now() + angle_update_period).as_micros();

        let max_time_secs = 1;
        let n0 = max_time_secs * angle_update_rate;

        let d_angle_expected = vel / angle_update_rate as f32;

        self.enable();

        for i in 0..2 {
            if i == 0 {
                self.set_target_velocity(-vel);
            } else {
                self.set_target_velocity(vel);
            }

            let mut n = n0;
            loop {
                embassy_futures::yield_now().await;
                // self.run_commands().await;
                self.run_commands();

                let t_us = Instant::now().as_micros();
                self.loop_foc(t_us).await;
                self.update_foc(t_us).await;

                if t_us >= angle_next_update {
                    let encoder_pos = self.encoder.get_angle();

                    let d_angle = (encoder_pos - encoder_pos_prev).abs();

                    debug!("d_angle_expected: {}", d_angle_expected);
                    debug!("d_angle: {}", d_angle);

                    encoder_pos_prev = encoder_pos;

                    n -= 1;
                    angle_next_update = (Instant::now() + angle_update_period).as_micros();
                }

                if n <= 0 {
                    break;
                }
            }
        }

        // unimplemented!()
        (0.0, 0.0)
    }

    async fn align_current_sensor(&mut self) {
        unimplemented!()
    }

    pub fn _set_phase_pwm(&mut self, duty_a: f32, duty_b: f32, duty_c: f32) {
        self.pwm_driver.set_duty_cycles_f32(duty_a, duty_b, duty_c);
    }

    // Method using FOC to set Uq and Ud to the motor at the optimal angle
    // Function implementing Space Vector PWM and Sine PWM algorithms
    //
    // Function using sine approximation
    // regular sin + cos ~300us    (no memory usage)
    // approx  _sin + _cos ~110us  (400Byte ~ 20% of memory)
    pub(super) fn set_phase_voltage(&mut self, uq: f32, ud: f32, angle_el: f32) {
        // debug!(
        //     "Setting phase voltage: Uq: {}, Ud: {}, Electrical angle: {}",
        //     uq, ud, angle_el
        // );

        // Sinusoidal PWM modulation
        // Inverse Park + Clarke transformation

        // let sa = libm::sinf(angle_el);
        // let ca = libm::cosf(angle_el);
        // let (sa, ca) = libm::sincosf(angle_el);

        // let sa = embassy_rp::rom_data::float_funcs::sinf(angle_el);
        // let ca = libm::cosf(angle_el);

        // let table = ape_table_trig::TrigTableF32::new(&crate::TRIG_TABLE);

        let (sa, ca) = crate::TRIG_TABLE.sin_cos(angle_el);

        // use micromath::F32Ext;
        // let (sa, ca) = angle_el.sin_cos();

        // // Inverse park transform
        let u_alpha = ca * ud - sa * uq; // -sin(angle) * Uq;
        let u_beta = sa * ud + ca * uq; //  cos(angle) * Uq;

        // Clarke transform
        self.phase_v.a = u_alpha;
        self.phase_v.b = -0.5 * u_alpha + super::types::_SQRT3_2 * u_beta;
        self.phase_v.c = -0.5 * u_alpha - super::types::_SQRT3_2 * u_beta;

        let mut center = self.pwm_driver.voltage_limit / 2.0;

        // if (foc_modulation == FOCModulationType::SpaceVectorPWM){
        //     // discussed here: https://community.simplefoc.com/t/embedded-world-2023-stm32-cordic-co-processor/3107/165?u=candas1
        //     // a bit more info here: https://microchipdeveloper.com/mct5001:which-zsm-is-best
        //     // Midpoint Clamp
        //     float Umin = min(Ua, min(Ub, Uc));
        //     float Umax = max(Ua, max(Ub, Uc));
        //     center -= (Umax+Umin) / 2;
        // }

        if self.modulation == FOCModulation::SpaceVectorPWM {
            // Space Vector PWM modulation
            let umin = self.phase_v.a.min(self.phase_v.b.min(self.phase_v.c));
            let umax = self.phase_v.a.max(self.phase_v.b.max(self.phase_v.c));
            center = center - (umax + umin) / 2.0;
        }

        let modulation_centered = true; // default
        // let modulation_centered = false;

        if !modulation_centered {
            let umin = self.phase_v.a.min(self.phase_v.b.min(self.phase_v.c));
            self.phase_v.a -= umin;
            self.phase_v.b -= umin;
            self.phase_v.c -= umin;
        } else {
            self.phase_v.a += center;
            self.phase_v.b += center;
            self.phase_v.c += center;
        }

        self.pwm_driver
            .set_duty_cycles_f32(self.phase_v.a, self.phase_v.b, self.phase_v.c);
    }

    pub fn set_zero_angle(&mut self) {
        // self.sensor_offset = self.get_shaft_angle();
    }

    pub fn set_alignment_voltage(&mut self, voltage: f32) {
        self.motor.voltage_sensor_align = voltage;
    }

    // pub fn get_mechanical_angle(&mut self) -> f32 {
    // }
}

/// get position and velocity from encoder
#[cfg(feature = "nope")]
impl<'a, ENCODER: EncoderSensor, CURRENT: CurrentSensor> SimpleFOC<'a, ENCODER, CURRENT> {
    /// shaft velocity in rad/s
    pub(super) fn get_shaft_velocity(&mut self, t_us: u64) -> f32 {
        self.sensor_direction.multiplier()
            * self
                .lpf_velocity
                .filter_with_timestamp(self.encoder.get_velocity(), t_us)
    }

    /// shaft angle in rad
    pub(super) fn get_shaft_angle(&mut self) -> f32 {
        let angle = self.encoder.get_angle();
        let angle =
            // self.sensor_direction.multiplier() * self.lpf_angle.filter(angle) - self.sensor_offset;
            self.sensor_direction.multiplier() * self.lpf_angle.filter(angle);
        angle
    }

    pub(super) fn get_mechanical_angle(&self) -> f32 {
        Self::normalize_angle(
            self.sensor_direction.multiplier() * self.encoder.get_mechanical_angle(),
        )
    }

    pub(super) fn get_electrical_angle(&mut self) -> f32 {
        let shaft_angle = self.encoder.get_mechanical_angle();
        let angle = self.sensor_direction.multiplier() * self.motor.pole_pairs as f32 * shaft_angle
            - self.zero_electric_angle;

        // (Self::normalize_angle(angle), shaft_angle)
        Self::normalize_angle(angle)
    }
}

/// get position and velocity from state observer
#[cfg(feature = "nope")]
impl<'a, ENCODER: EncoderSensor, CURRENT: CurrentSensor> SimpleFOC<'a, ENCODER, CURRENT> {
    /// skip LPF for use with state observer
    // #[cfg(feature = "nope")]
    pub(super) fn get_shaft_velocity(&mut self, t_us: u64) -> f32 {
        // self.sensor_direction.multiplier() * self.encoder.get_velocity()
        // self.sensor_direction.multiplier() * self.state_observer.get_angle_vel().1
        self.state_observer.get_angle_vel().1
    }

    pub(super) fn get_shaft_angle(&mut self) -> f32 {
        // let angle = self.encoder.get_angle();
        let angle = self.state_observer.get_angle_vel().0;
        // let angle =
        //     // self.sensor_direction.multiplier() * self.lpf_angle.filter(angle) - self.sensor_offset;
        //     // self.sensor_direction.multiplier() * self.lpf_angle.filter(angle);
        //     self.lpf_angle.filter(angle);
        angle
    }

    // angle in rad, normalized to [0, 2PI]
    pub(super) fn get_mechanical_angle(&self) -> f32 {
        // self.encoder.get_mechanical_angle()
        // let angle = self.sensor_direction.multiplier() * self.state_observer.get_angle_vel().0;
        let angle = self.state_observer.get_angle_vel().0;
        // - self.sensor_offset;
        Self::normalize_angle(angle)
    }

    pub(super) fn get_electrical_angle(&mut self) -> f32 {
        let shaft_angle = self.get_mechanical_angle();
        // let shaft_angle = self.encoder.get_mechanical_angle();
        // let angle = self.sensor_direction.multiplier() * self.motor.pole_pairs as f32 * shaft_angle
        let angle = self.motor.pole_pairs as f32 * shaft_angle - self.zero_electric_angle;
        let angle = self.sensor_direction.multiplier() * angle;

        // (Self::normalize_angle(angle), shaft_angle)
        Self::normalize_angle(angle)
    }

    fn get_encoder_electrical_angle(&mut self) -> f32 {
        let shaft_angle = self.encoder.get_mechanical_angle();
        let angle = self.sensor_direction.multiplier() * self.motor.pole_pairs as f32 * shaft_angle
            - self.zero_electric_angle;

        Self::normalize_angle(angle)
    }

    pub(super) fn get_state_disturbance(&self) -> f32 {
        self.state_observer.state()[2]
    }
}

/// ADRC
impl<'a, ENCODER: EncoderSensor, CURRENT: CurrentSensor> SimpleFOC<'a, ENCODER, CURRENT> {
    /// skip LPF for use with state observer
    // #[cfg(feature = "nope")]
    pub(super) fn get_shaft_velocity(&self, t_us: u64) -> f32 {
        // self.sensor_direction.multiplier() * self.encoder.get_velocity()
        // self.sensor_direction.multiplier() * self.state_observer.get_angle_vel().1
        // self.state_observer.get_angle_vel().1
        // unimplemented!()
        self.state_observer.get_state_velocity()
        // self.sensor_direction.multiplier() * self.state_observer.get_state_velocity()
    }

    pub(super) fn get_shaft_angle(&self) -> f32 {
        // let angle = self.encoder.get_angle();
        // let angle = self.state_observer.get_angle_vel().0;
        // let angle =
        //     // self.sensor_direction.multiplier() * self.lpf_angle.filter(angle) - self.sensor_offset;
        //     // self.sensor_direction.multiplier() * self.lpf_angle.filter(angle);
        //     self.lpf_angle.filter(angle);
        // angle
        self.state_observer.get_state_angle()
        // self.sensor_direction.multiplier() * self.state_observer.get_state_angle()
    }

    // angle in rad, normalized to [0, 2PI]
    pub(super) fn get_mechanical_angle(&self) -> f32 {
        // self.encoder.get_mechanical_angle()
        // let angle = self.sensor_direction.multiplier() * self.state_observer.get_angle_vel().0;
        // let angle = self.state_observer.get_angle_vel().0;
        // - self.sensor_offset;
        // Self::normalize_angle(angle)
        Self::normalize_angle(self.get_shaft_angle())
    }

    pub(super) fn get_electrical_angle(&self) -> f32 {
        // let shaft_angle = self.get_mechanical_angle();
        // // let shaft_angle = self.encoder.get_mechanical_angle();
        // // let angle = self.sensor_direction.multiplier() * self.motor.pole_pairs as f32 * shaft_angle
        // let angle = self.motor.pole_pairs as f32 * shaft_angle - self.zero_electric_angle;
        // let angle = self.sensor_direction.multiplier() * angle;

        // // (Self::normalize_angle(angle), shaft_angle)
        // Self::normalize_angle(angle)

        let shaft_angle = self.state_observer.get_state_angle();
        let angle = self.motor.pole_pairs as f32 * shaft_angle - self.zero_electric_angle;
        // let angle = self.sensor_direction.multiplier() * angle;
        Self::normalize_angle(angle)
    }

    fn get_encoder_electrical_angle(&self) -> f32 {
        let shaft_angle = self.encoder.get_mechanical_angle();
        let angle = self.sensor_direction.multiplier() * self.motor.pole_pairs as f32 * shaft_angle
            - self.zero_electric_angle;

        Self::normalize_angle(angle)

        // let angle = angle % (2.0 * core::f32::consts::PI);
        // use num_traits::Euclid;
        // let angle = angle.rem_euclid(&_2PI);
        // if angle >= 0.0 {
        //     angle
        // } else {
        //     angle + 2.0 * core::f32::consts::PI
        // }
    }

    pub(super) fn get_state_disturbance_rejection(&self) -> f32 {
        // self.state_observer.state()[2]
        // unimplemented!()
        self.state_observer.get_prev_output()
        // 0.0
    }
}

/// helpers
impl<'a, ENCODER: EncoderSensor, CURRENT: CurrentSensor> SimpleFOC<'a, ENCODER, CURRENT> {
    pub fn estimate_back_emf(&self, shaft_velocity: f32) -> f32 {
        match self.motor.motor_kv {
            Some(kv) => shaft_velocity / (kv * super::types::_SQRT3) / super::types::_RPM_TO_RADS,
            None => 0.0,
        }
    }

    /// normalizing radian angle to [0,2PI]
    pub fn normalize_angle(angle: f32) -> f32 {
        let angle = angle % (2.0 * core::f32::consts::PI);
        if angle >= 0.0 {
            angle
        } else {
            angle + 2.0 * core::f32::consts::PI
        }

        // use num_traits::Euclid;
        // let angle = angle.rem_euclid(&(2.0 * core::f32::consts::PI));
    }

    pub(super) fn angle_openloop(&mut self, target: f32, now_us: u64) -> f32 {
        // debug!(
        //     "Open-loop angle control: target: {}, current: {}",
        //     target, self.openloop_shaft_angle
        // );
        // let now_us = Instant::now().as_micros();

        let t_us = (now_us - self.motor.openloop_ts) as f32 * 1e-6;

        if t_us <= 0.0 || t_us > 0.5 {
            self.motor.openloop_ts = now_us;
            return 0.0;
        }

        // calculate the necessary angle to move from current position towards target angle
        // with maximal velocity (velocity_limit)

        let max_vel = 10.0;

        if (target - self.openloop_shaft_angle).abs() > (max_vel * t_us).abs() {
            self.openloop_shaft_angle +=
                (target - self.openloop_shaft_angle).signum() * (max_vel * t_us).abs();

            // debug!(
            //     "setting phase voltage: {}",
            //     self.openloop_shaft_angle * self.motor.pole_pairs as f32
            // );

            self.set_phase_voltage(
                self.motor.limit_voltage,
                0.,
                self.openloop_shaft_angle * self.motor.pole_pairs as f32,
            );
        } else {
            self.openloop_shaft_angle = target;
            self.set_phase_voltage(
                0.,
                0.,
                self.openloop_shaft_angle * self.motor.pole_pairs as f32,
            );
        }

        self.motor.openloop_ts = now_us;

        if self.torque_controller == TorqueControlType::Voltage {
            self.motor.limit_voltage
        } else {
            self.motor.limit_current
        }
    }

    // #[cfg(feature = "nope")]
    pub(super) fn velocity_openloop(
        &mut self,
        target: f32,
        // shaft_angle: f32,
        voltage_bemf: f32,
        // electrical_angle: f32,
        now_us: u64,
    ) -> f32 {
        // let now_us = Instant::now().as_micros();

        let t_us = (now_us - self.motor.openloop_ts) as f32 * 1e-6;

        if t_us <= 0.0 || t_us > 0.5 {
            self.motor.openloop_ts = now_us;
            return 0.0;
        }

        // // calculate the necessary angle to achieve target velocity
        // shaft_angle = _normalizeAngle(shaft_angle + target_velocity*Ts);
        // // for display purposes
        // shaft_velocity = target_velocity;

        self.openloop_shaft_angle = Self::normalize_angle(
            self.openloop_shaft_angle + self.motor.target_shaft_velocity * t_us,
        );

        let mut uq = self.motor.limit_voltage;
        if let Some(phase_resistance) = self.motor.phase_resistance {
            uq = (self.motor.limit_current * phase_resistance + voltage_bemf.abs())
                .clamp(-self.motor.limit_voltage, self.motor.limit_voltage);

            // // recalculate the current
            self.motor.current.q = (uq - voltage_bemf.abs()) / phase_resistance;
        }

        // set the maximal allowed voltage (voltage_limit) with the necessary angle
        // setPhaseVoltage(Uq,  0, _electricalAngle(shaft_angle, pole_pairs));
        // self.set_phase_voltage(uq, 0., electrical_angle);
        self.set_phase_voltage(
            uq,
            0.,
            self.openloop_shaft_angle * self.motor.pole_pairs as f32,
        );

        self.motor.openloop_ts = now_us;

        uq
    }
}

/// normalizing radian angle to [0,2PI]
pub fn normalize_angle(angle: f32) -> f32 {
    let angle = angle % (2.0 * core::f32::consts::PI);
    if angle >= 0.0 {
        angle
    } else {
        angle + 2.0 * core::f32::consts::PI
    }
}

/// Signed shortest angular delta from `current` to `target`, in radians.
/// Values stay within [-pi, pi], so the controller does not jump across the
/// 2π wrap when the target is near the same physical position from the other side.
pub fn shortest_angular_delta(target: f32, current: f32) -> f32 {
    let diff = target - current;
    let wrapped =
        ((diff + core::f32::consts::PI) % (2.0 * core::f32::consts::PI)) - core::f32::consts::PI;
    if wrapped < -core::f32::consts::PI {
        wrapped + 2.0 * core::f32::consts::PI
    } else {
        wrapped
    }
}
