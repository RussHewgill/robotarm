use defmt::{debug, error, info, trace, warn};

use embassy_time::{Duration, Instant, block_for};
use micromath::F32Ext;

use crate::{
    hardware::{current_sensor::CurrentSensor, encoder_sensor::EncoderSensor},
    simplefoc::{foc_types::SimpleFOC, types::_2PI},
};

impl<'a, ENCODER: EncoderSensor, CURRENT: CurrentSensor> SimpleFOC<'a, ENCODER, CURRENT> {
    pub fn find_phase_resistance_inductance(&mut self) {
        // self.pwm_driver.enable();

        // let correction_factor = 1.0;
        let correction_factor = 1.5; // BLDC

        let voltage = 2.0;

        // Phase resistance
        #[cfg(feature = "nope")]
        let resistance = {
            let _ = self.encoder.update(Instant::now().as_micros());
            let current_electrical_angle = self.get_encoder_electrical_angle();
            debug!("Current electrical angle: {}", current_electrical_angle);

            self.set_phase_voltage(0., 0., current_electrical_angle);
            block_for(Duration::from_millis(500));

            let Some(current_sense) = &mut self.current_sensor else {
                error!("Current sensor is not set");
                return;
            };

            let zero_currents = current_sense.get_average_currents().unwrap();
            // debug!("Zero currents: {:?}", zero_currents);
            let ab_zero_currents = current_sense.get_ab_currents(zero_currents);
            // debug!("AB zero currents: {:?}", ab_zero_currents);
            let dq_zero_currents =
                current_sense.get_dq_currents(ab_zero_currents, current_electrical_angle);
            // debug!("DQ zero currents: {:?}", dq_zero_currents);

            let _ = self.encoder.update(Instant::now().as_micros());
            let current_electrical_angle = self.get_encoder_electrical_angle();
            debug!("Current electrical angle: {}", current_electrical_angle);

            for i in 0..100 {
                self.set_phase_voltage(0., voltage / 100.0 * (i as f32), current_electrical_angle);
                block_for(Duration::from_millis(3));
            }
            block_for(Duration::from_millis(10));

            let Some(current_sense) = &mut self.current_sensor else {
                error!("Current sensor is not set");
                return;
            };

            let r_currents = current_sense.get_average_currents().unwrap();
            // debug!("R currents: {:?}", r_currents);
            let ab_r_currents = current_sense.get_ab_currents(r_currents);
            // debug!("AB R currents: {:?}", ab_r_currents);
            let dq_r_currents =
                current_sense.get_dq_currents(ab_r_currents, current_electrical_angle);
            // debug!("DQ R currents: {:?}", dq_r_currents);

            self.set_phase_voltage(0., 0., current_electrical_angle);

            if (dq_r_currents.d - dq_zero_currents.d).abs() < 0.2 {
                warn!("Measured current change is too small, check phase resistance and voltage");
                debug!(
                    "dq_r_currents.d: {}, dq_zero_currents.d: {}",
                    dq_r_currents.d, dq_zero_currents.d
                );
                return;
            }

            let resistance = voltage / (correction_factor * (dq_r_currents.d - dq_zero_currents.d));
            if resistance <= 0.0 {
                warn!("Calculated resistance is negative, check measurements");
                debug!(
                    "dq_r_currents.d: {}, dq_zero_currents.d: {}",
                    dq_r_currents.d, dq_zero_currents.d
                );
                return;
            }

            debug!("Calculated phase resistance: {}", resistance);
            block_for(Duration::from_millis(100));

            resistance
        };

        // return;

        let resistance = self.motor.phase_resistance.unwrap();

        let mut t0 = 0;
        let mut t1 = 0;
        let mut l_temp = 0.0;
        let mut ld = 0.0;
        let mut lq = 0.0;
        let mut d_electrical_angle = 0.0;

        let mut iterations = 40; // how often the algorithm gets repeated.
        // let mut iterations = 10;
        let mut cycles = 3; // averaged measurements for each iteration
        let mut risetime_us = 200; // initially short for worst case scenario with low inductance
        let mut settle_us = 100000; // initially long for worst case scenario with high inductance

        let _ = self.encoder.update(Instant::now().as_micros());
        let mut current_electrical_angle = self.get_encoder_electrical_angle();

        // Pre-rotate the angle to the q-axis (only useful with sensor, else no harm in doing it)
        current_electrical_angle += 0.5 * crate::simplefoc::types::_PI;
        current_electrical_angle = Self::normalize_angle(current_electrical_angle);

        for axis in 0..2 {
            debug!("Starting inductance measurement for axis: {}", axis);
            for i in 0..iterations {
                debug!("Starting iteration: {}", i);
                // current_electric_angle = i * _2PI / iterations; // <-- Do a sweep of the inductance. Use eg. for graphing
                let mut inductanced = 0.0;

                let mut qcurrent = 0.0;
                let mut dcurrent = 0.0;

                for j in 0..cycles {
                    // debug!("Starting cycle: {}", j);
                    // debug!("current_electrical_angle: {}", current_electrical_angle);
                    let Some(current_sense) = &mut self.current_sensor else {
                        return;
                    };

                    let zero_current_raw = current_sense.get_average_currents().unwrap();
                    let ab_zero_currents = current_sense.get_ab_currents(zero_current_raw);
                    let dq_zero_currents =
                        current_sense.get_dq_currents(ab_zero_currents, current_electrical_angle);

                    self.set_phase_voltage(0., voltage, current_electrical_angle);
                    let t0 = Instant::now().as_micros();
                    block_for(Duration::from_micros(risetime_us));

                    let Some(current_sense) = &mut self.current_sensor else {
                        return;
                    };

                    let l_currents_raw = current_sense.get_phase_currents().unwrap();
                    let t1 = Instant::now().as_micros();
                    self.set_phase_voltage(0., 0., current_electrical_angle);

                    let Some(current_sense) = &mut self.current_sensor else {
                        return;
                    };

                    let ab = current_sense.get_ab_currents(l_currents_raw);
                    let l_currents = current_sense.get_dq_currents(ab, current_electrical_angle);
                    block_for(Duration::from_micros(settle_us));

                    if t0 > t1 {
                        debug!("t0 > t1: t0 = {}, t1 = {}", t0, t1);
                        continue;
                    }

                    let dt = (t1 - t0) as f32 / 1000000.0;
                    if l_currents.d - dq_zero_currents.d <= 0.0
                        || (voltage - resistance * (l_currents.d - dq_zero_currents.d)) <= 0.0
                    {
                        debug!(
                            "Invalid current measurement: l_currents.d = {}, dq_zero_currents.d = {}, voltage = {}, resistance = {}",
                            l_currents.d, dq_zero_currents.d, voltage, resistance
                        );
                        continue;
                    }

                    inductanced += (-(resistance * dt)
                        / ((voltage - resistance * (l_currents.d - dq_zero_currents.d)) / voltage)
                            .ln())
                    .abs()
                        / correction_factor;

                    qcurrent += l_currents.q - dq_zero_currents.q; // average the measured currents
                    dcurrent += l_currents.d - dq_zero_currents.d; // average the measured currents

                    // debug!("l_currents: d = {}, q = {}", l_currents.d, l_currents.q);

                    //
                }

                qcurrent = qcurrent / cycles as f32;
                dcurrent = dcurrent / cycles as f32;

                let delta = qcurrent / (dcurrent.abs() + qcurrent.abs());

                inductanced /= cycles as f32;
                l_temp = if i < 2 {
                    inductanced
                } else {
                    l_temp * 0.6 + inductanced * 0.4
                };

                let timeconstant = (l_temp / resistance).abs(); // Timeconstant of an RL circuit (L/R)
                // SIMPLEFOC_MOTOR_DEBUG("Estimated time constant in us: ", 1000000.0f * timeconstant);

                // Wait as long as possible (due to limited timing accuracy & sample rate), but as short as needed (while the current still changes)
                risetime_us = (risetime_us as f32 * 0.6 + 0.4 * 1000000.0 * 0.6 * timeconstant)
                    .clamp(100.0, 10000.0) as u64;
                settle_us = 10 * risetime_us;

                // debug!("new risetime_us: {}", risetime_us);
                // debug!("new settle_us: {}", settle_us);

                // * How this code works:
                // * If we apply a current spike in the d´-axis, there will be cross coupling to the q´-axis current,
                //      if we didn´t use the actual d-axis (ie. d´ != d).
                // * This has to do with saliency (Ld != Lq).
                // * The amount of cross coupled current is somewhat proportional to the angle error,
                //      which means that if we iteratively change the angle to min/maximise this current,
                //      we get the correct d-axis (and q-axis).

                if axis > 0 {
                    qcurrent *= -1.0;
                }

                // debug!("delta = {}", delta);
                if qcurrent < 0.0 {
                    current_electrical_angle += delta.abs();
                } else {
                    current_electrical_angle -= delta.abs();
                }

                current_electrical_angle = Self::normalize_angle(current_electrical_angle);

                // Average the d-axis angle further for calculating the electrical zero later
                if axis > 0 {
                    d_electrical_angle = if i < 2 {
                        current_electrical_angle
                    } else {
                        d_electrical_angle * 0.9 + current_electrical_angle * 0.1
                    };
                }
            }

            // We know the minimum is 0.5*PI radians away, so less iterations are needed.
            current_electrical_angle += 0.5 * crate::simplefoc::types::_PI;
            current_electrical_angle = Self::normalize_angle(current_electrical_angle);
            iterations /= 2;

            if axis == 0 {
                lq = l_temp;
            } else {
                ld = l_temp;
            }
        }

        // let mechanical_angle = self.get_mechanical_angle();
        // let mechanical

        let Some(current_sense) = &mut self.current_sensor else {
            return;
        };

        // The d_electrical_angle should now be aligned to the d axis or the -d axis.
        // We can therefore calculate two possible electrical zero angles.
        // We then report the one closest to the actual value.
        // This could be useful if the zero search method is not reliable enough (eg. high pole count).

        // let estimated_zero_electric_angle_a = Self::normalize_angle(
        //     (self.sensor_direction.multiplier() * self.motor.pole_pairs as f32) * mechanical_angle
        //         - d_electrical_angle,
        // );
        // let estimated_zero_electric_angle_b = Self::normalize_angle(
        //     (self.sensor_direction.multiplier() * self.motor.pole_pairs as f32) * mechanical_angle
        //         - d_electrical_angle
        //         + crate::simplefoc::types::_PI,
        // );
        // let estimated_zero_electric_angle =
        //     if (estimated_zero_electric_angle_a - self.zero_electric_angle).abs()
        //         < (estimated_zero_electric_angle_b - self.zero_electric_angle).abs()
        //     {
        //         estimated_zero_electric_angle_a
        //     } else {
        //         estimated_zero_electric_angle_b
        //     };

        // debug!("new electrical angle: {}", estimated_zero_electric_angle);
        // debug!("new elec. zero: {}", self.zero_electric_angle);

        //         SIMPLEFOC_MOTOR_DEBUG("Ld [mH]: ", Ld * 1000.0f);
        // SIMPLEFOC_MOTOR_DEBUG("Lq [mH]: ", Lq * 1000.0f);
        // if (Ld > Lq)
        // {
        //   SIMPLEFOC_MOTOR_WARN("Ld>Lq. Likely error.");
        // }
        // if (Ld * 2.0f < Lq)
        // {
        //   SIMPLEFOC_MOTOR_WARN("Lq > 2*Ld. Likely error.");
        // }

        debug!("Ld [mH]: {}", ld * 1000.0);
        debug!("Lq [mH]: {}", lq * 1000.0);

        if ld > lq {
            warn!("Ld > Lq. Likely error.");
        }
        if ld * 2.0 < lq {
            warn!("Lq > 2*Ld. Likely error.");
        }

        debug!("phase res:  {}", resistance);
        debug!("axis Ld:    {}", ld);
        debug!("axis Lq:    {}", lq);
        debug!("phase ind:  {}", (ld + lq) / 2.0);

        self.pwm_driver.disable();

        //
    }

    pub fn tune_current_pids(
        &mut self,
        loop_freq: u32,
        bandwidth: f32,
        axis_inductance_q: f32,
        axis_inductance_d: f32,
    ) {
        assert!(bandwidth > 0.0, "Bandwidth must be positive");

        let loop_time_us = 1e6f32 / loop_freq as f32;
        if bandwidth > 0.5 * (1e6 / loop_time_us) {
            warn!("Bandwidth is too high for the given loop frequency");
            return;
        }

        if self.motor.phase_resistance.is_none() {
            error!("Phase resistance is not set");
            return;
        }
        if self.motor.phase_inductance.is_none() {
            error!("Phase inductance is not set");
            return;
        }

        let Some(phase_res) = self.motor.phase_resistance else {
            error!("Phase resistance is not set");
            return;
        };

        self.pid_current_q
            .set_p(axis_inductance_q * _2PI * bandwidth);
        self.pid_current_q.set_i(phase_res * _2PI * bandwidth);
        self.pid_current_d
            .set_p(axis_inductance_d * _2PI * bandwidth);
        self.pid_current_d.set_i(phase_res * _2PI * bandwidth);

        debug!(
            "current Q PID: P = {}, I = {}",
            self.pid_current_q.get_p(),
            self.pid_current_q.get_i()
        );
        debug!(
            "current D PID: P = {}, I = {}",
            self.pid_current_d.get_p(),
            self.pid_current_d.get_i()
        );

        self.lpf_current_q.tf = 1.0 / (_2PI * bandwidth * 5.0);
        self.lpf_current_d.tf = 1.0 / (_2PI * bandwidth * 5.0);

        debug!(
            "LPF current Q: tf = {}, LPF current D: tf = {}",
            self.lpf_current_q.tf, self.lpf_current_d.tf
        );

        panic!("PIDs not converted to standard pid form");
    }
}
