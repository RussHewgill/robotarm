use defmt::{debug, error, info, trace, warn};
use embassy_rp::gpio::Output;
use robotarm_protocol::{MotorId, MsgID, TorqueControlType, types::MotionControlType};

use crate::{
    comms::logger::CommsLogger,
    hardware::{
        current_sensor::{self, CurrentSensor},
        encoder_sensor::EncoderSensor,
        // mt_6701_adc::MT6701,
    },
    simplefoc::{
        bldc::BLDCMotor,
        lowpass::LowPassFilter,
        memory::MemoryController,
        pid::PIDController,
        types::{DQCurrents, DQVoltages, NOT_SET, PhaseVoltages, SensorDirection},
    },
};

// #[derive(defmt::Format)]
#[cfg(feature = "nope")]
pub enum FOCStatus {
    // Motor is not yet initialized
    MotorUninitialized = 0x00,
    // Motor intiialization is in progress
    MotorInitializing = 0x01,
    // Motor is initialized, but not calibrated (open loop possible)
    MotorUncalibrated = 0x02,
    // Motor calibration in progress
    MotorCalibrating = 0x03,
    // Motor is initialized and calibrated (closed loop possible)
    MotorReady = 0x04,
    // Motor is in error state (recoverable, e.g. overcurrent protection active)
    MotorError = 0x08,
    // Motor calibration failed (possibly recoverable)
    MotorCalibFailed = 0x0E,
    // Motor initialization failed (not recoverable)
    MotorInitFailed = 0x0F,
}

#[derive(defmt::Format, Clone, Copy, PartialEq)]
pub enum FOCModulation {
    SinePWM,
    SpaceVectorPWM,
}

pub struct SimpleFOC<'a, ENCODER: EncoderSensor, CURRENT = ()> {
    pub id: MotorId,

    pub prev_t_us: u64,

    // pub(super) encoder: AS5600<embassy_rp::i2c::I2c<'a, I2C, embassy_rp::i2c::Async>>,
    // pub(super) encoder: MT6701<embassy_rp::i2c::I2c<'a, I2C, embassy_rp::i2c::Async>>,
    // pub(super) encoder: MT6701<'a, DMA>,
    // pub encoder: MT6701<'a, DMA>,
    pub encoder: ENCODER,

    pub status_leds: crate::hardware::rgb_led::StatusLEDs,
    // pub status_led_queue: heapless::Deque<crate::hardware::rgb_led::LEDState, 4>,
    pub status_led_state: Option<crate::hardware::rgb_led::LEDState>,

    pub current_sensor: Option<CURRENT>,
    // pub current_sensor_channel_rx: Option<CurrentReadRx>,
    // pub current_sensor_elec_angle_tx: Option<ElecAngleReadTx>,

    // encoder:
    //     MT6701<embassy_rp::i2c::I2c<'a, I2C, embassy_rp::i2c::Async>>,
    pub(super) pwm_driver: crate::simplefoc::pwm_driver::PWMDriver<'a>,

    // pub(super) enable_pin: Output<'a>,
    // pub usb_logger: Option<UsbLogger>,
    pub logger: CommsLogger,

    pub memory: MemoryController,

    // pub(super) debug: bool,
    pub debug_queue: heapless::Deque<robotarm_protocol::SerialCommand, 8>,
    pub async_cmd_queue: heapless::Deque<robotarm_protocol::SerialCommand, 8>,

    // pub(super) prev_debug_us: u64,
    // // debug_freq_hz: u64,
    // debug_us_interval: u64,
    pub motion_downsample: u32,
    pub(super) motion_downsample_counter: u32,

    // sensor_us_interval: u64,
    // pub(super) prev_sensor_us: u64,
    // pub angle_sensor_downsample: u32,
    // pub(super) angle_sensor_downsample_counter: u32,
    /// (sample_rate_hz, next_sample_us)
    // angle_sensor_sample_rate_hz: Option<(u32, u64)>,
    pub current_sensor_downsample: u32,
    pub(super) current_sensor_downsample_counter: u32,

    // pub(super) motor_status: FOCStatus,
    pub(super) enabled: bool,

    pub(super) motor: BLDCMotor,

    pub(super) phase_v: PhaseVoltages,

    pub(super) modulation: FOCModulation,

    pub(super) sensor_direction: SensorDirection,
    // pub(super) sensor_offset: f32,
    pub(super) zero_electric_angle: f32,

    pub output_sensor_direction: SensorDirection,
    pub output_sensor_offset: f32,
    pub lpf_output: LowPassFilter,

    pub(super) motion_control: MotionControlType,
    pub torque_controller: TorqueControlType,

    pub feed_forward_torque: f32,
    pub feed_forward_voltage: DQVoltages,
    pub feed_forward_current: DQCurrents,

    // pub(super) pid_current_q: PIDController,
    // pub(super) pid_current_d: PIDController,

    // // not used except with current sensor
    // // pub(super) lpf_current_q: LowPassFilter,
    // // pub(super) lpf_current_d: LowPassFilter,
    // pub pid_velocity: PIDController<f32>,
    // pub pid_angle: PIDController<f32>,

    // pub state_observer: crate::simplefoc::luenberger::LuenbergerObserver<f32, 3, 1, 1>,
    pub state_observer: crate::simplefoc::algorithms::adrc::motor_adrc::MotorADRC,

    // pub(super) pid_velocity_tuner: Option<crate::simplefoc::pid_tuning::PidTuner>,
    // // pub(super) pid_velocity_tuner: Option<crate::simplefoc::pid_tuning_vel::VelocityAutoTuner>,
    // pub(super) pid_angle_tuner: Option<crate::simplefoc::pid_tuning::PidTuner>,

    // pub(super) lpf_velocity: LowPassFilter,
    pub(super) lpf_velocity: LowPassFilter,
    pub(super) lpf_angle: LowPassFilter,

    pub(super) pid_current_q: PIDController<f32>,
    pub(super) pid_current_d: PIDController<f32>,

    pub(super) lpf_current_q: LowPassFilter,
    pub(super) lpf_current_d: LowPassFilter,
    // pub(super) max_current: f32,
    pub(super) openloop_shaft_angle: f32,

    pub(super) shaft_velocity: f32,
}

impl<'a, ENCODER: EncoderSensor, CURRENT: CurrentSensor> SimpleFOC<'a, ENCODER, CURRENT> {
    #[cfg(feature = "nope")]
    pub fn new(
        id: MotorId,
        // encoder: AS5600<embassy_rp::i2c::I2c<'a, I2C, embassy_rp::i2c::Async>>,
        // encoder: MT6701<embassy_rp::i2c::I2c<'a, I2C, embassy_rp::i2c::Async>>,
        encoder: ENCODER,
        current_sensor: Option<CURRENT>,
        // current_sensor_channel_rx: Option<CurrentReadRx>,
        // current_sensor_elec_angle_tx: Option<ElecAngleReadTx>,
        driver: crate::simplefoc::pwm_driver::PWMDriver<'a>,

        motor: BLDCMotor,

        logger: CommsLogger,
        memory: MemoryController,
    ) -> Self {
        // const PID_CURRENT_KP: f32 = 3.;
        // const PID_CURRENT_KI: f32 = 300.;
        // const PID_CURRENT_KD: f32 = 0.;
        // const PID_CURRENT_RAMP: f32 = 0.;
        // const PID_CURRENT_LIMIT: f32 = 12.0;

        // const CURR_LPF_TF: f32 = 0.005;

        // const PID_VELOCITY_KP: f32 = 0.05;
        // const PID_VELOCITY_KI: f32 = 1_000_000.0;
        const PID_VELOCITY_KI: f32 = 10_000.0;
        // const PID_VELOCITY_KI: f32 = 0.1;
        // const PID_VELOCITY_KI: f32 = 0.0;
        // const PID_VELOCITY_KI: f32 = 0.1;
        // const PID_VELOCITY_KD: f32 = 0.0005;
        // const PID_VELOCITY_KD: f32 = 0.005;
        // const PID_VELOCITY_KD: f32 = 0.5;
        const PID_VELOCITY_KD: f32 = 0.0;

        const PID_VELOCITY_KP: f32 = 0.4;
        // const PID_VELOCITY_KI: f32 = 0.1;
        // const PID_VELOCITY_KD: f32 = 0.025;
        // const PID_VELOCITY_FEED_FORWARD: f32 = 0.01;

        const PID_VELOCITY_RAMP: f32 = 1000.0;
        // const PID_VELOCITY_RAMP: f32 = 0.0;
        // const PID_VELOCITY_LIMIT: f32 = 100.;
        const PID_VELOCITY_LIMIT: f32 = 10.;

        // const VEL_LPF_TF: f32 = 0.;
        // const VEL_LPF_TF: f32 = 0.01;
        const VEL_LPF_TF: f32 = 0.05;
        // const VEL_LPF_TF: f32 = 0.1;

        // const PID_ANGLE_KP: f32 = 20.0;
        const PID_ANGLE_KP: f32 = 500.0;
        const PID_ANGLE_KI: f32 = 10_000.0;
        // const PID_ANGLE_KI: f32 = 0.0;
        // const PID_ANGLE_KD: f32 = 0.0;
        const PID_ANGLE_KD: f32 = 0.005;
        // const PID_ANGLE_LIMIT: f32 = 20.0;
        // const PID_ANGLE_LIMIT: f32 = 10.0;
        // const PID_ANGLE_LIMIT: f32 = 5.0;
        const PID_ANGLE_LIMIT: f32 = 15.0;

        // const ANGLE_LPF_TF: f32 = 0.;
        const ANGLE_LPF_TF: f32 = 0.005;

        const PID_CURR_KP: f32 = 3.0;
        const PID_CURR_KI: f32 = 300.0;
        const PID_CURR_KD: f32 = 0.0;
        const PID_CURR_RAMP: f32 = 0.0;
        const PID_CURR_LIMIT: f32 = 12.0;

        let mut pid_velocity = PIDController::new(
            PID_VELOCITY_KP,
            PID_VELOCITY_KI,
            PID_VELOCITY_KD,
            PID_VELOCITY_RAMP,
            PID_VELOCITY_LIMIT,
        );
        // pid_velocity.set_feed_forward(PID_VELOCITY_FEED_FORWARD);

        #[cfg(feature = "nope")]
        let state_observer = {
            use nalgebra::SMatrix;

            let a = SMatrix::<f32, 2, 2>::zeros();
            let b = SMatrix::<f32, 2, 1>::zeros();
            let c = SMatrix::<f32, 1, 2>::new(1.0, 0.0);
            let d = SMatrix::<f32, 1, 1>::zeros();
            let l = SMatrix::<f32, 2, 1>::zeros();

            crate::simplefoc::luenberger::LuenbergerObserver::new(
                crate::simplefoc::luenberger::LuenbergerParam { a, b, c, d, l },
                nalgebra::SVector::<f32, 2>::new(0.0, 0.0),
                // 0.0,
                // 0.0,
                0.000_035_5,
                // 0.45,
                if let Some(kv) = motor.motor_kv {
                    9.549 / kv
                } else {
                    0.0
                },
            )
        };

        #[cfg(feature = "nope")]
        let state_observer: crate::simplefoc::luenberger::LuenbergerObserver<f32, 3, 1, 1> = {
            use nalgebra::SMatrix;

            let a = SMatrix::<f32, 3, 3>::zeros();
            let b = SMatrix::<f32, 3, 1>::zeros();
            let c = SMatrix::<f32, 1, 3>::new(1.0, 0.0, 0.0);
            let d = SMatrix::<f32, 1, 1>::zeros();
            let l = SMatrix::<f32, 3, 1>::zeros();

            crate::simplefoc::luenberger::LuenbergerObserver::new(
                crate::simplefoc::luenberger::LuenbergerParam { a, b, c, d, l },
                nalgebra::SVector::<f32, 3>::new(0.0, 0.0, 0.0),
                // 0.0,
                // 0.0,
                0.000_035_5,
                // 0.45,
                if let Some(kv) = motor.motor_kv {
                    9.549 / kv
                } else {
                    0.0
                },
                motor.phase_resistance.unwrap_or(0.0),
            )
        };

        let state_observer = {
            // let kv = motor.motor_kv.unwrap_or(0.0);
            let torque_constant = if let Some(kv) = motor.motor_kv {
                9.549 / kv
            } else {
                0.0
            };

            let adrc = crate::simplefoc::algorithms::adrc::motor_adrc::MotorADRC::new_default(
                // motor.rotor_inertia.unwrap_or(0.0),
                0.0,
                torque_constant,
                motor.phase_resistance.unwrap_or(0.0),
                driver.voltage_limit,
                0.01,
            );
            adrc
        };

        SimpleFOC {
            id,

            // prev_t_us: embassy_time::Instant::now().as_micros() as u64,
            prev_t_us: 0,

            encoder,
            current_sensor,
            // current_sensor_channel_rx,
            // current_sensor_elec_angle_tx,
            pwm_driver: driver,
            motor,

            logger,
            memory,

            debug: false,
            prev_debug_us: 0,
            // debug_freq_hz: 10,
            debug_us_interval: 100_000,

            motion_downsample: 0,
            motion_downsample_counter: 0,

            // sensor_us_interval: 00,
            // prev_sensor_us: 0,
            // angle_sensor_downsample: 1,
            // angle_sensor_downsample_counter: 0,
            // angle_sensor_sample_rate_hz: None,
            current_sensor_downsample: 1,
            current_sensor_downsample_counter: 0,

            // motor_status: FOCStatus::MotorUninitialized,
            enabled: false,

            sensor_direction: SensorDirection::Unknown,
            // sensor_offset: 0.0,
            zero_electric_angle: NOT_SET,

            output_sensor_direction: SensorDirection::Unknown,
            output_sensor_offset: 0.0,
            lpf_output: LowPassFilter::new(0.1),

            motion_control: MotionControlType::Angle,
            torque_controller: TorqueControlType::Voltage,

            feed_forward_torque: 0.0,
            feed_forward_voltage: DQVoltages::default(),
            feed_forward_current: DQCurrents::default(),

            phase_v: PhaseVoltages::default(),

            // modulation: FOCModulation::SinePWM,
            modulation: FOCModulation::SpaceVectorPWM,
            pid_velocity,

            // pid_angle: PIDController::new(
            //     PID_ANGLE_KP,
            //     PID_ANGLE_KI,
            //     PID_ANGLE_KD,
            //     0.0,
            //     PID_ANGLE_LIMIT,
            // ),
            state_observer,

            // pid_angle_tuner: None,
            // pid_velocity_tuner: None,
            lpf_velocity: LowPassFilter::new(VEL_LPF_TF),
            lpf_angle: LowPassFilter::new(ANGLE_LPF_TF),

            lpf_current_q: LowPassFilter::new(0.0001),
            lpf_current_d: LowPassFilter::new(0.0001),

            pid_current_q: PIDController::new(
                PID_CURR_KP,
                PID_CURR_KI,
                PID_CURR_KD,
                PID_CURR_RAMP,
                PID_CURR_LIMIT,
            ),
            pid_current_d: PIDController::new(
                PID_CURR_KP,
                PID_CURR_KI,
                PID_CURR_KD,
                PID_CURR_RAMP,
                PID_CURR_LIMIT,
            ),
            // max_current: 2.0,
            openloop_shaft_angle: 0.,
            shaft_velocity: 0.0,
        }
    }

    pub fn new(
        encoder: ENCODER,
        current_sensor: Option<CURRENT>,
        pwm_driver: crate::simplefoc::pwm_driver::PWMDriver<'a>,
        motor: BLDCMotor,
        logger: CommsLogger,
        memory: MemoryController,
        status_leds: crate::hardware::rgb_led::StatusLEDs,
    ) -> Self {
        const VEL_LPF_TF: f32 = 0.05;
        const ANGLE_LPF_TF: f32 = 0.005;

        const PID_CURR_KP: f32 = 3.0;
        const PID_CURR_KI: f32 = 300.0;
        const PID_CURR_KD: f32 = 0.0;
        const PID_CURR_RAMP: f32 = 0.0;
        const PID_CURR_LIMIT: f32 = 12.0;

        let state_observer = {
            // let kv = motor.motor_kv.unwrap_or(0.0);
            let torque_constant = if let Some(kv) = motor.motor_kv {
                9.549 / kv
            } else {
                0.0
            };

            let adrc = crate::simplefoc::algorithms::adrc::motor_adrc::MotorADRC::new_default(
                // motor.rotor_inertia.unwrap_or(0.0),
                0.0,
                torque_constant,
                motor.phase_resistance.unwrap_or(0.0),
                pwm_driver.voltage_limit,
                0.01,
            );
            adrc
        };

        Self {
            id: MotorId::UNSET,
            prev_t_us: 0,
            encoder,
            current_sensor,
            pwm_driver,
            logger,
            memory,

            status_leds,
            status_led_state: None,

            // debug: false,
            debug_queue: heapless::Deque::new(),
            async_cmd_queue: heapless::Deque::new(),
            // prev_debug_us: 0,
            // debug_us_interval: 0,
            motion_downsample: 0,
            motion_downsample_counter: 0,

            current_sensor_downsample: 0,
            current_sensor_downsample_counter: 0,

            enabled: false,
            motor,

            sensor_direction: SensorDirection::Unknown,

            zero_electric_angle: NOT_SET,

            output_sensor_direction: SensorDirection::Unknown,
            output_sensor_offset: 0.0,

            lpf_output: LowPassFilter::new(0.1),
            motion_control: MotionControlType::Angle,
            torque_controller: TorqueControlType::Voltage,

            feed_forward_torque: 0.0,
            feed_forward_voltage: DQVoltages::default(),
            feed_forward_current: DQCurrents::default(),

            phase_v: PhaseVoltages::default(),

            modulation: FOCModulation::SpaceVectorPWM,
            // pid_velocity,
            state_observer,

            lpf_velocity: LowPassFilter::new(VEL_LPF_TF),
            lpf_angle: LowPassFilter::new(ANGLE_LPF_TF),

            lpf_current_q: LowPassFilter::new(0.0001),
            lpf_current_d: LowPassFilter::new(0.0001),

            pid_current_q: PIDController::new(
                PID_CURR_KP,
                PID_CURR_KI,
                PID_CURR_KD,
                PID_CURR_RAMP,
                PID_CURR_LIMIT,
            ),
            pid_current_d: PIDController::new(
                PID_CURR_KP,
                PID_CURR_KI,
                PID_CURR_KD,
                PID_CURR_RAMP,
                PID_CURR_LIMIT,
            ),
            // max_current: 2.0,
            openloop_shaft_angle: 0.,
            shaft_velocity: 0.0,
        }
    }

    // pub fn set_debug_freq(&mut self, freq_hz: u64) {
    //     if freq_hz == 0 {
    //         self.debug_us_interval = 0;
    //     } else {
    //         self.debug_us_interval = 1_000_000 / freq_hz;
    //     }
    // }

    // pub fn debug_us_interval(&self) -> u64 {
    //     self.debug_us_interval
    // }

    // pub fn set_sensor_update_freq(&mut self, freq_hz: u64) {
    //     if freq_hz == 0 {
    //         self.sensor_us_interval = 0;
    //     } else {
    //         self.sensor_us_interval = 1_000_000 / freq_hz;
    //     }
    // }

    // pub fn sensor_update_us_interval(&self) -> u64 {
    //     self.sensor_us_interval
    // }

    pub fn set_zero_electric_angle(&mut self, zero_electric_angle: f32) {
        self.zero_electric_angle = zero_electric_angle;
    }

    // pub fn set_angle_sensor_sample_rate(&mut self, sample_rate_hz: Option<u32>) {
    //     if let Some(rate) = sample_rate_hz {
    //         let now_us = embassy_time::Instant::now().as_micros() as u64;
    //         let next_sample_us = now_us + (1_000_000 / rate as u64);
    //         self.angle_sensor_sample_rate_hz = Some((rate, next_sample_us));
    //     } else {
    //         self.angle_sensor_sample_rate_hz = None;
    //     }
    // }

    // pub fn get_angle_sensor_next_sample_time(&self) -> Option<u64> {
    //     self.angle_sensor_sample_rate_hz
    //         .map(|(_, next_sample_us)| next_sample_us)
    // }

    // pub fn set_angle_sensor_next_sample_time(&mut self, t_us: u64) {
    //     if let Some((rate, _)) = self.angle_sensor_sample_rate_hz {
    //         self.angle_sensor_sample_rate_hz = Some((rate, t_us + (1_000_000 / rate as u64)));
    //     }
    // }

    // used to temporarily save and later restore state when it needs to be changed for calibration
    pub fn save_config(&self) -> SavedFOCState {
        super::foc_types::SavedFOCState {
            id: self.id,
            prev_t_us: self.prev_t_us,

            // debug: self.debug,
            // debug_us_interval: self.debug_us_interval,
            motion_downsample: self.motion_downsample,
            // angle_sensor_sample_rate_hz: self.angle_sensor_sample_rate_hz,
            current_sensor_downsample: self.current_sensor_downsample,
            enabled: self.enabled,
            motor: self.motor,
            sensor_direction: self.sensor_direction,
            zero_electric_angle: self.zero_electric_angle,
            output_sensor_direction: self.output_sensor_direction,
            output_sensor_offset: self.output_sensor_offset,
            motion_control: self.motion_control,
            torque_controller: self.torque_controller,
            state_observer: self.state_observer,
        }
    }

    pub fn restore_config(&mut self, saved: SavedFOCState) {
        self.id = saved.id;
        self.prev_t_us = saved.prev_t_us;

        // self.debug = saved.debug;
        // self.debug_us_interval = saved.debug_us_interval;
        self.motion_downsample = saved.motion_downsample;
        // self.angle_sensor_sample_rate_hz = saved.angle_sensor_sample_rate_hz;
        self.current_sensor_downsample = saved.current_sensor_downsample;
        self.enabled = saved.enabled;
        self.motor = saved.motor;
        self.sensor_direction = saved.sensor_direction;
        self.zero_electric_angle = saved.zero_electric_angle;
        self.output_sensor_direction = saved.output_sensor_direction;
        self.output_sensor_offset = saved.output_sensor_offset;
        self.motion_control = saved.motion_control;
        self.torque_controller = saved.torque_controller;
        self.state_observer = saved.state_observer;
    }
}

pub struct SavedFOCState {
    pub id: MotorId,
    pub prev_t_us: u64,
    // pub debug: bool,
    // pub debug_us_interval: u64,
    pub motion_downsample: u32,
    // pub angle_sensor_sample_rate_hz: Option<(u32, u64)>,
    pub current_sensor_downsample: u32,
    pub enabled: bool,
    pub motor: BLDCMotor,
    pub sensor_direction: SensorDirection,
    pub zero_electric_angle: f32,
    pub output_sensor_direction: SensorDirection,
    pub output_sensor_offset: f32,
    pub motion_control: MotionControlType,
    pub torque_controller: TorqueControlType,
    pub state_observer: crate::simplefoc::algorithms::adrc::motor_adrc::MotorADRC,
}
