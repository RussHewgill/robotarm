use defmt::{debug, error, trace, warn};
use robotarm_protocol::{
    ADRCParam, MotorConfigValue, MotorId, SerialCommand, SerialLogMessage,
    saved_config::SavedConfig, types::MotionControlType,
};

use crate::{
    hardware::{current_sensor::CurrentSensor, encoder_sensor::EncoderSensor},
    simplefoc::{
        foc_types::SimpleFOC,
        types::{NOT_SET, SensorDirection},
    },
};

#[cfg(feature = "nope")]
impl<'a, ENCODER: EncoderSensor, CURRENT: CurrentSensor> PreFOC<'a, ENCODER, CURRENT> {
    pub fn run_commands(&mut self) {
        while let Ok(cmd) = self.logger.recv() {
            self.run_command(cmd);
        }
    }

    fn run_command(&mut self, cmd: SerialCommand) {
        if cmd.is_handshake() {
            match cmd {
                SerialCommand::HandshakeRequest {} => {
                    let hardware_id = embassy_rp::otp::get_chipid().unwrap();
                    self.logger
                        .send_log_msg(SerialLogMessage::HandshakeResponse { hardware_id });
                }
                SerialCommand::HandshakeAssignment {
                    hardware_id,
                    new_id,
                } => {
                    let own_hardware_id = embassy_rp::otp::get_chipid().unwrap();
                    if own_hardware_id == hardware_id {
                        self.id = Some(new_id);
                    }
                }
                _ => (),
            }
        }
        if cmd.is_broadcast() {
            // self.run_command_broadcast(cmd);
            // todo
            warn!("TODO: broadcast commands");
        }
        if Some(cmd.id()) != self.id {
            // no ID set yet
            return;
        }
        match cmd {
            SerialCommand::Init { .. } => {
                if self.check_ready() {
                    self.ready = true;
                }
            }
            _ => (),
        }
    }
}

impl<'a, ENCODER: EncoderSensor, CURRENT: CurrentSensor> SimpleFOC<'a, ENCODER, CURRENT> {
    // #[inline(never)]
    #[inline(always)]
    pub fn run_commands(&mut self) {
        // while let Ok(cmd) = self.usb_logger.recv(self.id) {
        //     self.run_command(cmd);
        // }

        while let Ok(cmd) = self.logger.recv() {
            self.run_command(cmd);
        }
        // crate::comms::CMD_READY.store(false, core::sync::atomic::Ordering::Relaxed);
    }

    fn set_config(&mut self, config: robotarm_protocol::MotorConfigValue) {
        match config {
            robotarm_protocol::MotorConfigValue::DirClockwise(cw) => todo!(),
            robotarm_protocol::MotorConfigValue::MotorParams {
                pole_pairs,
                phase_resistance,
                motor_kv,
            } => todo!(),
            robotarm_protocol::MotorConfigValue::ZeroElectricalAngle(angle) => match angle {
                Some(angle) => self.zero_electric_angle = angle,
                None => (),
            },
            // robotarm_protocol::MotorConfigValue::DebugLogging(_) => todo!(),
            robotarm_protocol::MotorConfigValue::VoltageLimit(voltage_limit) => {
                // self.set_voltage_limit(voltage_limit);
                // self.state_observer.set_max_voltage(voltage_limit);
                warn!("TODO: set voltage limit to {}", voltage_limit);
            }
            robotarm_protocol::MotorConfigValue::EncoderCalibrationEnabled(enable) => {
                warn!("TODO: set encoder calibration enabled to {}", enable);
            }
        }
    }

    fn run_command_broadcast(&mut self, cmd: SerialCommand) {
        #[cfg(feature = "nope")]
        match cmd {
            SerialCommand::BroadcastPositions { positions } => {
                for (id, pos) in positions {
                    if self.id == id {
                        match self.motion_control {
                            MotionControlType::Angle => self.set_target_position(pos),
                            _ => {}
                        }
                    }
                }
                //
            }
            _ => {}
        }
    }

    // #[inline(never)]
    // #[inline(always)]
    fn run_command(&mut self, cmd: SerialCommand) {
        if cmd.is_handshake() {
            // handshake should only be run pre-init
            return;
        }

        if cmd.is_broadcast() {
            self.run_command_broadcast(cmd);
            return;
        } else if cmd.motor_id() != self.id {
            // error!(
            //     "Received command for different id: {}, expected id: {}, dropping command",
            //     cmd.motor_id(),
            //     self.id
            // );
            return;
        }

        match cmd {
            SerialCommand::InitMotor { motor_id } => {
                if let Err(e) = self
                    .async_cmd_queue
                    .push_back(SerialCommand::InitMotor { motor_id })
                {
                    warn!("Failed to push InitMotor command to async queue: {:?}", e);
                }
            }
            SerialCommand::ResetADRC { motor_id } => {
                self.state_observer.reset();
            }

            SerialCommand::RequestMotorStatus {
                motor_id,
                msg_id,
                timeout,
            } => {
                let _ = self.debug_queue.push_back(cmd);
            }
            SerialCommand::RequestADRCStatus {
                motor_id,
                msg_id,
                timeout,
            } => {
                let _ = self.debug_queue.push_back(cmd);
            }
            SerialCommand::SetMotorEnabled { motor_id, enabled } => match (self.enabled, enabled) {
                (true, true) => {}
                (true, false) => self.disable(),
                (false, true) => self.enable(),
                (false, false) => {}
            },
            SerialCommand::SetMotorTarget {
                motor_id,
                motion_control,
                target,
            } => {
                // debug!("Setting motor target: {:?}", target);
                if motion_control == self.motion_control {
                    match motion_control {
                        MotionControlType::Angle => self.set_target_position(target),
                        MotionControlType::Velocity => self.set_target_velocity(target),
                        MotionControlType::Torque => self.set_target_torque(target),
                        // _ => debug!("Unhandled motion control type: {:?}", motion_control),
                        _ => {}
                    }
                }
            }
            SerialCommand::SetMotorControlType {
                motor_id,
                control_type,
            } => {
                self.motion_control = control_type;
            }
            SerialCommand::SetMotorConfig { motor_id, config } => {
                self.set_config(config);
            }
            SerialCommand::SetADRCParam {
                motor_id,
                adrc_param,
            } => {
                debug!("Setting ADRC parameter: {:?}", adrc_param);
                match adrc_param {
                    ADRCParam::B0(Some(value)) => self.state_observer.set_b0(value),
                    ADRCParam::SpeedFactor(Some(value)) => {
                        self.state_observer.set_speed_factor(value)
                    }
                    ADRCParam::ObserverBandwidth(Some(value)) => {
                        self.state_observer.set_observer_bandwidth(value)
                    }
                    ADRCParam::ControllerBandwidth(Some(value)) => {
                        self.state_observer.set_controller_bandwidth(value)
                    }
                    _ => {}
                }
            }

            SerialCommand::RequestSettings {
                motor_id,
                msg_id,
                timeout,
            } => {
                // debug!("Requesting motor settings for motor_id: {}", motor_id);
                let (b0, speed_factor, observer_bandwidth, controller_bandwidth, _, _, _) =
                    self.state_observer.get_params();
                let msg = SerialLogMessage::MotorConfig {
                    motor_id: self.id,
                    msg_id,
                    hardware_id: 0,

                    direction_cw: self.sensor_direction == SensorDirection::CW,
                    pole_pairs: self.motor.pole_pairs,
                    phase_resistance: self.motor.phase_resistance,
                    motor_kv: self.motor.motor_kv,

                    zero_electrical_angle: if self.zero_electric_angle == NOT_SET {
                        None
                    } else {
                        Some(self.zero_electric_angle)
                    },

                    voltage_limit: self.pwm_driver.voltage_limit,

                    b0,
                    speed_factor,
                    observer_bandwidth,
                    controller_bandwidth,
                };
                self.logger.send_log_msg(msg);
            }
            _ => {
                debug!("Unhandled command: {:?}", cmd);
            }
        }

        #[cfg(feature = "nope")]
        match cmd {
            SerialCommand::BroadcastPositions { positions } => {
                //
            }
            SerialCommand::HandshakeAssignment { .. } => (),
            SerialCommand::HandshakeRequest { .. } => (),
            SerialCommand::Init { .. } => {
                //
            }
            SerialCommand::PingRequest { id, hardware_id } => {
                // ping request should be handled by comms task
            }
            SerialCommand::SaveConfigToFlash { id } => {
                todo!()
            }
            SerialCommand::SetMotorConfig { id, config } => self.set_config(config),
            SerialCommand::SetEncoderCalibration { id, enable } => {
                // debug!(
                //     "Received SetEncoderCalibration command: id: {}, enable: {}",
                //     id, enable
                // );
                self.encoder.enable_calibration(enable);
            }
            SerialCommand::ZeroPosition { id } => {
                self.encoder.reset_position();
            }
            // SerialCommand::SetLPF {
            //     id,
            //     lpf_vel,
            //     lpf_angle,
            // } => {
            //     if let Some(lpf_vel) = lpf_vel {
            //         self.lpf_velocity.tf = lpf_vel;
            //     }
            //     if let Some(lpf_angle) = lpf_angle {
            //         self.lpf_angle.tf = lpf_angle;
            //     }
            // }
            SerialCommand::SetDebugRate { id, rate_hz } => {
                self.set_debug_freq(rate_hz as u64);
            }
            // SerialCommand::SetVoltageLimit { id, voltage_limit } => {
            //     self.set_voltage_limit(voltage_limit);
            //     self.state_observer.set_max_voltage(voltage_limit);
            // }
            // SerialCommand::SetSensorOffset { id, offset } => {
            //     if id == self.id {
            //         trace!(
            //             "Received SetSensorOffset command: id: {}, current offset: {}, sensor_offset: {}",
            //             id, self.sensor_offset, offset
            //         );
            //         match offset {
            //             Some(offset) => self.sensor_offset = offset,
            //             None => self.sensor_offset = 0.0,
            //         }
            //         // self.sensor_offset = offset;
            //         // self.set_zero_angle();
            //         // let position = self.encoder.get_mechanical_angle();
            //         // self.zero_electric_angle = position;
            //     }
            // }
            // SerialCommand::SetFeedForward { id, ff } => {
            //     self.feed_forward_torque = ff;
            // }
            SerialCommand::RequestSettings { id } => {
                let (b0, speed_factor, observer_bandwidth, controller_bandwidth, _, _, _) =
                    self.state_observer.get_params();
                self.logger.send_log_msg(SerialLogMessage::MotorADRC {
                    id,
                    b0,
                    speed_factor,
                    observer_bandwidth,
                    controller_bandwidth,
                });

                #[cfg(feature = "nope")]
                self.usb_logger.send_log_msg(SerialLogMessage::MotorPID {
                    id: self.id,
                    vel_p: self.pid_velocity.get_p(),
                    vel_i: self.pid_velocity.get_i(),
                    vel_d: self.pid_velocity.get_d(),
                    // vel_ramp: self.pid_velocity.get_ramp(),
                    vel_limit: self.pid_velocity.get_limit(),
                    angle_p: self.pid_angle.get_p(),
                    angle_i: self.pid_angle.get_i(),
                    angle_d: self.pid_angle.get_d(),
                    // angle_ramp: self.pid_angle.get_ramp(),
                    angle_limit: self.pid_angle.get_limit(),
                    lpf_angle: self.lpf_angle.tf,
                    lpf_vel: self.lpf_velocity.tf,

                    vel_feed_forward: self.pid_velocity.get_feed_forward(),
                    vel_i_band: self.pid_velocity.get_i_band(),
                    vel_d_lpf: self.pid_velocity.get_d_lpf(),

                    // pos_feed_forward: f32,
                    pos_i_band: self.pid_angle.get_i_band(),
                    pos_d_lpf: self.pid_angle.get_d_lpf(),
                });
            }
            SerialCommand::RequestDebugData { id } => {
                // if let Some(logger) = &mut self.usb_logger {
                //     logger.send_log_msg(SerialLogMessage::DebugData {
                //         id,
                //         timestamp: embassy_time::Instant::now().as_micros(),
                //         zero_electrical_angle: self.zero_electric_angle,
                //     });
                // }
                self.logger.send_log_msg(SerialLogMessage::DebugData {
                    id,
                    timestamp: embassy_time::Instant::now().as_micros(),
                    zero_electrical_angle: self.zero_electric_angle,
                    encoder_calibration_enabled: self.encoder.get_encoder_calibration_enabled(),
                });
            }
            SerialCommand::SetEnabled { id, enabled } => {
                if enabled {
                    self.enable();
                } else {
                    self.disable();
                }
            }
            SerialCommand::SetMotorTarget { id, target } => {
                match self.motion_control {
                    MotionControlType::Torque => self.set_target_torque(target),
                    MotionControlType::Velocity => self.set_target_velocity(target),
                    MotionControlType::Angle => self.set_target_position(target),
                    MotionControlType::VelocityOpenLoop => self.set_target_velocity(target),
                    MotionControlType::AngleOpenLoop => self.set_target_position(target),
                }
                // self.set_target_position(target);
            }
            SerialCommand::SetMotionControl { id, control_type } => match control_type {
                MotionControlType::Torque => {
                    self.set_motion_control(MotionControlType::Torque);
                    self.state_observer.reset();
                }
                MotionControlType::Angle => {
                    self.set_motion_control(MotionControlType::Angle);
                    self.state_observer.reset();
                }
                MotionControlType::Velocity => {
                    self.set_motion_control(MotionControlType::Velocity);
                    self.state_observer.reset();
                }
                MotionControlType::VelocityOpenLoop => {
                    self.set_motion_control(MotionControlType::VelocityOpenLoop);
                }
                MotionControlType::AngleOpenLoop => {
                    self.set_motion_control(MotionControlType::AngleOpenLoop);
                }
            },
            // SerialCommand::SetModeTorque { id } => {
            //     self.set_motion_control(MotionControlType::Torque);
            //     self.state_observer.reset();
            // }
            // SerialCommand::SetModeAngle { id } => {
            //     self.set_motion_control(MotionControlType::Angle);
            //     self.state_observer.reset();
            // }
            // SerialCommand::SetModeVelocity { id } => {
            //     self.set_motion_control(MotionControlType::Velocity);
            //     self.state_observer.reset();
            // }
            // SerialCommand::SetModeVelocityOpenLoop { id } => {
            //     self.set_motion_control(MotionControlType::VelocityOpenLoop);
            // }
            // SerialCommand::SetModeAngleOpenLoop { id } => {
            //     self.set_motion_control(MotionControlType::AngleOpenLoop);
            // }
            // SerialCommand::SetVelocityPID { id, pid_settings } => {
            //     if let Some(p) = pid_settings.p {
            //         self.pid_velocity.set_p(p);
            //     }
            //     if let Some(i) = pid_settings.i {
            //         self.pid_velocity.set_i(i);
            //     }
            //     if let Some(d) = pid_settings.d {
            //         self.pid_velocity.set_d(d);
            //     }
            //     if let Some(limit) = pid_settings.limit {
            //         self.pid_velocity.set_limit(limit);
            //     }
            //     // if let Some(ramp) = pid_settings.ramp {
            //     //     self.pid_velocity.set_ramp(ramp);
            //     // }
            //     if let Some(i_band) = pid_settings.i_band {
            //         self.pid_velocity.set_i_band(i_band);
            //     }
            //     if let Some(d_lpf) = pid_settings.d_lpf {
            //         self.pid_velocity.set_d_low_pass(d_lpf);
            //     }
            //     if let Some(feed_forward) = pid_settings.feed_forward {
            //         self.pid_velocity.set_feed_forward(feed_forward);
            //     }
            // }
            #[cfg(feature = "nope")]
            SerialCommand::SetAnglePID { id, pid_settings } => {
                if let Some(p) = pid_settings.p {
                    self.pid_angle.set_p(p);
                }
                if let Some(i) = pid_settings.i {
                    self.pid_angle.set_i(i);
                }
                if let Some(d) = pid_settings.d {
                    self.pid_angle.set_d(d);
                }
                if let Some(limit) = pid_settings.limit {
                    self.pid_angle.set_limit(limit);
                }
                // if let Some(ramp) = pid_settings.ramp {
                //     self.pid_angle.set_ramp(ramp);
                // }
            }
            SerialCommand::SetADRCParam { id, adrc_settings } => {
                if let Some(b0) = adrc_settings.b0 {
                    self.state_observer.set_b0(b0);
                }
                if let Some(speed_factor) = adrc_settings.speed_factor {
                    self.state_observer.set_speed_factor(speed_factor);
                }
                if let Some(observer_bandwidth) = adrc_settings.observer_bandwidth {
                    self.state_observer
                        .set_observer_bandwidth(observer_bandwidth);
                }
                if let Some(controller_bandwidth) = adrc_settings.controller_bandwidth {
                    self.state_observer
                        .set_controller_bandwidth(controller_bandwidth);
                }

                let (b0, speed_factor, observer_bandwidth, controller_bandwidth, _, _, _) =
                    self.state_observer.get_params();
            }
            // SerialCommand::SetZeroElectricalAngle { id, angle } => {
            //     self.zero_electric_angle = angle;
            // }
            SerialCommand::SetThermalConfig { id } => {
                unimplemented!("SetThermalConfig command is not implemented yet");
            }
            SerialCommand::ResetADRC { id } => {
                self.state_observer.reset();
            }
            SerialCommand::SendEncoderCalibration { id } => {
                unimplemented!("SendEncoderCalibration command is not implemented yet");
            }
            SerialCommand::SetEncoderCalibrationData { id, index, chunk } => {
                unimplemented!("SetEncoderCalibrationData command is not implemented yet");
            }
        }

        #[cfg(feature = "nope")]
        match cmd {
            SerialCommand::SetEncoderCalibration { id, enable } => {
                debug!(
                    "Received SetEncoderCalibration command: id: {}, enable: {}",
                    id, enable
                );
                unimplemented!()
            }
            SerialCommand::ZeroPosition { id } => {
                debug!("Received ZeroPosition command: id: {}", id);
                self.encoder.reset_position();
            }
            SerialCommand::SetLPF {
                id,
                lpf_vel,
                lpf_angle,
            } => {
                if let Some(lpf_vel) = lpf_vel {
                    self.lpf_velocity.tf = lpf_vel;
                }
                if let Some(lpf_angle) = lpf_angle {
                    self.lpf_angle.tf = lpf_angle;
                }
                debug!(
                    "Received SetLPF command: id: {}, lpf_vel: {:?}, lpf_angle: {:?}",
                    id, lpf_vel, lpf_angle
                );
            }
            SerialCommand::SetDebugRate { id, rate_hz } => {
                self.set_debug_freq(rate_hz as u64);
                debug!(
                    "Received SetDebugRate command: id: {}, rate_hz: {}",
                    id, rate_hz
                );
            }
            SerialCommand::SetVoltageLimit { id, voltage_limit } => {
                self.set_voltage_limit(voltage_limit);
                debug!(
                    "Received SetVoltageLimit command: id: {}, voltage_limit: {}",
                    id, voltage_limit
                );
            }
            // SerialCommand::SetSensorOffset { id, offset } => {
            //     if id == self.id {
            //         debug!(
            //             "Received SetSensorOffset command: id: {}, current offset: {}, sensor_offset: {}",
            //             id, self.sensor_offset, offset
            //         );
            //         match offset {
            //             Some(offset) => self.sensor_offset = offset,
            //             None => self.sensor_offset = 0.0,
            //         }
            //         // self.sensor_offset = offset;
            //         // self.set_zero_angle();
            //         // let position = self.encoder.get_mechanical_angle();
            //         // self.zero_electric_angle = position;
            //     }
            // }
            SerialCommand::SetFeedForward { id, ff } => {
                self.feed_forward_torque = ff;
                debug!(
                    "Received SetFeedForward command: id: {}, feed_forward_torque: {}",
                    id, ff
                );
            }
            SerialCommand::RequestSettings { id } => {
                debug!("Received RequestSettings command: id: {}", id);
                self.usb_logger.send_log_msg(SerialLogMessage::MotorPID {
                    id: self.id,
                    vel_p: self.pid_velocity.get_p(),
                    vel_i: self.pid_velocity.get_i(),
                    vel_d: self.pid_velocity.get_d(),
                    vel_ramp: self.pid_velocity.get_ramp(),
                    vel_limit: self.pid_velocity.get_limit(),
                    angle_p: self.pid_angle.get_p(),
                    angle_i: self.pid_angle.get_i(),
                    angle_d: self.pid_angle.get_d(),
                    angle_ramp: self.pid_angle.get_ramp(),
                    angle_limit: self.pid_angle.get_limit(),
                    lpf_angle: self.lpf_angle.tf,
                    lpf_vel: self.lpf_velocity.tf,
                });
            }
            SerialCommand::RequestDebugData { id } => {
                debug!("Received RequestDebugData command: id: {}", id);

                // if let Some(logger) = &mut self.usb_logger {
                //     logger.send_log_msg(SerialLogMessage::DebugData {
                //         id,
                //         timestamp: embassy_time::Instant::now().as_micros(),
                //         zero_electrical_angle: self.zero_electric_angle,
                //     });
                // }
                self.usb_logger.send_log_msg(SerialLogMessage::DebugData {
                    id,
                    timestamp: embassy_time::Instant::now().as_micros(),
                    zero_electrical_angle: self.zero_electric_angle,
                });
            }
            SerialCommand::SetEnabled { id, enabled } => {
                if enabled {
                    self.enable();
                } else {
                    self.disable();
                }
                debug!(
                    "Received SetEnabled command: id: {}, enabled: {}",
                    id, enabled
                );
            }
            SerialCommand::SetMotorTarget { id, target } => {
                match self.motion_control {
                    MotionControlType::Torque => self.set_target_torque(target),
                    MotionControlType::Velocity => self.set_target_velocity(target),
                    MotionControlType::Angle => self.set_target_position(target),
                    MotionControlType::VelocityOpenLoop => self.set_target_velocity(target),
                }
                // self.set_target_position(target);
                debug!(
                    "Received SetMotorTarget command: id: {}, target: {}",
                    id, target
                );
            }
            SerialCommand::SetModeTorque { id } => {
                self.set_motion_control(MotionControlType::Torque);
                debug!("Received SetModeTorque command: id: {}", id);
            }
            SerialCommand::SetModeAngle { id } => {
                self.set_motion_control(MotionControlType::Angle);
                debug!("Received SetModeAngle command: id: {}", id);
            }
            SerialCommand::SetModeVelocity { id } => {
                self.set_motion_control(MotionControlType::Velocity);
                debug!("Received SetModeVelocity command: id: {}", id);
            }
            SerialCommand::SetModeVelocityOpenLoop { id } => {
                self.set_motion_control(MotionControlType::VelocityOpenLoop);
                debug!("Received SetModeVelocityOpenLoop command: id: {}", id);
            }
            SerialCommand::SetVelocityPID {
                id,
                p,
                i,
                d,
                ramp,
                limit,
            } => {
                if let Some(p) = p {
                    self.pid_velocity.set_p(p);
                }
                if let Some(i) = i {
                    self.pid_velocity.set_i(i);
                }
                if let Some(d) = d {
                    self.pid_velocity.set_d(d);
                }
                if let Some(limit) = limit {
                    self.pid_velocity.set_limit(limit);
                }
                if let Some(ramp) = ramp {
                    self.pid_velocity.set_ramp(ramp);
                }
                debug!(
                    "Received SetPID command: id: {}, p: {:?}, i: {:?}, d: {:?}, limit: {:?}",
                    id, p, i, d, limit
                );
            }
            SerialCommand::SetAnglePID {
                id,
                p,
                i,
                d,
                ramp,
                limit,
            } => {
                if let Some(p) = p {
                    self.pid_angle.set_p(p);
                }
                if let Some(i) = i {
                    self.pid_angle.set_i(i);
                }
                if let Some(d) = d {
                    self.pid_angle.set_d(d);
                }
                if let Some(limit) = limit {
                    self.pid_angle.set_limit(limit);
                }
                if let Some(ramp) = ramp {
                    self.pid_angle.set_ramp(ramp);
                }
                debug!(
                    "Received SetPID command: id: {}, p: {:?}, i: {:?}, d: {:?}, limit: {:?}",
                    id, p, i, d, limit
                );
            }
            SerialCommand::SetZeroElectricalAngle { id, angle } => {
                self.zero_electric_angle = angle;
                debug!(
                    "Received SetZeroElectricalAngle command: id: {}, zero_electric_angle: {}",
                    id, angle
                );
            }
        }
    }
}

/// async commands
impl<'a, ENCODER: EncoderSensor, CURRENT: CurrentSensor> SimpleFOC<'a, ENCODER, CURRENT> {
    pub async fn process_async_commands(&mut self) {
        while let Some(cmd) = self.async_cmd_queue.pop_front() {
            self.process_async_command(cmd).await;
        }
    }

    async fn process_async_command(&mut self, cmd: SerialCommand) {
        match cmd {
            SerialCommand::InitMotor { motor_id } => {
                self.init();
                self.init_foc().await;
                self.state_observer.reset();
                self.debug_queue.clear();
            }
            SerialCommand::SaveConfigToFlash { motor_id } => {
                //
            }
            SerialCommand::LoadConfigFromFlash { motor_id } => {
                //
            }
            _ => {}
        }
    }

    // fn clear_command_queue(&mut self) {
    // }
}

/// EEPROM
impl<'a, ENCODER: EncoderSensor, CURRENT: CurrentSensor> SimpleFOC<'a, ENCODER, CURRENT> {
    #[cfg(feature = "nope")]
    async fn save_config_reboot(&mut self) {
        let adrc = {
            let (b0, r, wo, wc, inertia, torque_constant, phase_resistance) =
                self.state_observer.get_params();
            robotarm_protocol::types::ADRCSettings {
                b0: Some(b0),
                speed_factor: Some(r),
                observer_bandwidth: Some(wo),
                controller_bandwidth: Some(wc),
            }
        };

        let config = SavedConfig {
            id: self.id,
            // motor_direction_cw: self.sensor_direction == super::types::SensorDirection::Cw,
            motor_direction_cw: match self.sensor_direction {
                super::types::SensorDirection::Unknown => None,
                super::types::SensorDirection::CW => Some(true),
                super::types::SensorDirection::CCW => Some(false),
            },
            motor_pole_pairs: if self.motor.pole_pairs == 0 {
                None
            } else {
                Some(self.motor.pole_pairs)
            },
            motor_phase_resistance: self.motor.phase_resistance,
            motor_kv: self.motor.motor_kv,
            motor_zero_electrical_angle: if self.zero_electric_angle == NOT_SET {
                None
            } else {
                Some(self.zero_electric_angle)
            },
            motor_voltage_limit: self.pwm_driver.voltage_limit,

            encoder_calibration: if let Some(calibration) =
                self.encoder.get_encoder_calibration_lut()
            {
                Some(robotarm_protocol::saved_config::EncoderCalibration { calibration })
            } else {
                None
            },

            adrc: Some(adrc),
        };

        self.memory.save_config(&config).await;

        //
    }

    #[cfg(feature = "nope")]
    async fn load_config(&mut self) {
        let Some(config) = self.memory.load_config().await else {
            error!("Failed to load configuration from memory");
            return;
        };

        if self.id != config.motor_id {
            error!("Configuration ID does not match");
            return;
        }

        //
    }
}
