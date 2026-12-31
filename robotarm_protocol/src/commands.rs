use postcard::experimental::max_size::MaxSize;
use serde::{Deserialize, Serialize};

// use crate::BAUD_RATE;
use crate::ENCODER_CALIBRATION_CHUNK_SIZE;
use crate::MsgID;
use crate::types::*;

/// Handshake:
/// 1. control app sends handshake request command
/// 2. MCU responds with handshake acknowledgment, containing unique hardware ID
/// 3. control app assigns a 1 byte ID to each MCU

// /// Data from Controller to MCU
// // #[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize, MaxSize)]
// // #[cfg_attr(feature = "defmt", derive(defmt::Format))]
// pub enum SerialCommand {
//     BroadcastPositions {
//         positions: [(MotorId, f32); 6],
//     },
//     HandshakeRequest {
//         //
//     },
//     HandshakeAssignment {
//         hardware_id: u64,
//         new_id: MotorId,
//     },
//     Init {
//         id: MotorId,
//     },
//     PingRequest {
//         id: MotorId,
//         hardware_id: u64,
//     },
//     SaveConfigToFlash {
//         id: MotorId,
//     },
//     SetMotorConfig {
//         id: MotorId,
//         config: MotorConfigValue,
//     },
//     RequestSettings {
//         id: MotorId,
//     },
//     RequestDebugData {
//         id: MotorId,
//     },
//     SetEnabled {
//         id: MotorId,
//         enabled: bool,
//     },
//     SetDebugRate {
//         id: MotorId,
//         rate_hz: u16,
//     },
//     SetEncoderCalibration {
//         id: MotorId,
//         enable: bool,
//     },
//     SetMotionControl {
//         id: MotorId,
//         control_type: MotionControlType,
//     },
//     SetADRCParam {
//         id: MotorId,
//         adrc_settings: ADRCSettings,
//     },
//     SetMotorTarget {
//         id: MotorId,
//         target: f32,
//     },
//     ZeroPosition {
//         id: MotorId,
//     },
//     SetThermalConfig {
//         id: MotorId,
//         // TODO
//     },
//     ResetADRC {
//         id: MotorId,
//     },
//     SendEncoderCalibration {
//         id: MotorId,
//     },
//     SetEncoderCalibrationData {
//         id: MotorId,
//         index: usize,
//         chunk: [f32; ENCODER_CALIBRATION_CHUNK_SIZE],
//     },
// }

pub type Timeout = u32;

#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize, MaxSize)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum SerialCommand {
    BroadcastPositions {
        positions: [(MotorId, f32); 6],
    },
    HandshakeRequest {
        msg_id: MsgID,
    },
    HandshakeAssignment {
        hardware_id: u64,
        new_id: MotorId,
    },
    PingRequest {
        motor_id: MotorId,
        hardware_id: u64,
        timeout: Timeout,
        msg_id: MsgID,
    },
    InitMotor {
        motor_id: MotorId,
    },
    SetMotorConfig {
        motor_id: MotorId,
        config: MotorConfigValue,
    },
    /// For debugging, broadcast used normally
    SetMotorTarget {
        motor_id: MotorId,
        motion_control: MotionControlType,
        target: f32,
    },
    SetMotorControlType {
        motor_id: MotorId,
        control_type: MotionControlType,
    },
    SetMotorEnabled {
        motor_id: MotorId,
        enabled: bool,
    },
    ResetADRC {
        motor_id: MotorId,
    },
    RequestSettings {
        motor_id: MotorId,
        msg_id: MsgID,
        timeout: Timeout,
    },
    /// expects a MotorData response
    RequestMotorStatus {
        motor_id: MotorId,
        msg_id: MsgID,
        timeout: Timeout,
    },
    // expects an ADRCData response
    RequestADRCStatus {
        motor_id: MotorId,
        msg_id: MsgID,
        timeout: Timeout,
    },
    SetADRCParam {
        motor_id: MotorId,
        adrc_param: ADRCParam,
    },
    SetEncoderCalibrationData {
        motor_id: MotorId,
        index: usize,
        chunk: [f32; ENCODER_CALIBRATION_CHUNK_SIZE],
    },
    SaveConfigToFlash {
        motor_id: MotorId,
    },
    LoadConfigFromFlash {
        motor_id: MotorId,
    },
}

impl SerialCommand {
    pub fn is_handshake(&self) -> bool {
        match self {
            SerialCommand::HandshakeRequest { .. } => true,
            SerialCommand::HandshakeAssignment { .. } => true,
            _ => false,
        }
    }

    pub const fn is_broadcast(&self) -> bool {
        match self {
            SerialCommand::HandshakeRequest { .. } => true,
            SerialCommand::HandshakeAssignment { .. } => true,
            SerialCommand::BroadcastPositions { .. } => true,
            _ => false,
        }
    }

    pub const fn motor_id(&self) -> MotorId {
        match self {
            SerialCommand::BroadcastPositions { .. } => MotorId::UNSET,
            SerialCommand::HandshakeRequest { .. } => MotorId::UNSET,
            SerialCommand::HandshakeAssignment { .. } => MotorId::UNSET,
            SerialCommand::PingRequest { motor_id: id, .. } => *id,
            SerialCommand::InitMotor { motor_id: id } => *id,
            SerialCommand::SetMotorConfig { motor_id: id, .. } => *id,
            SerialCommand::SetMotorTarget { motor_id: id, .. } => *id,
            SerialCommand::SetMotorEnabled { motor_id: id, .. } => *id,
            SerialCommand::RequestSettings { motor_id: id, .. } => *id,
            SerialCommand::RequestMotorStatus { motor_id: id, .. } => *id,
            SerialCommand::SetADRCParam { motor_id: id, .. } => *id,
            SerialCommand::RequestADRCStatus { motor_id: id, .. } => *id,
            SerialCommand::SetEncoderCalibrationData { motor_id: id, .. } => *id,
            SerialCommand::LoadConfigFromFlash { motor_id: id } => *id,
            SerialCommand::SaveConfigToFlash { motor_id: id } => *id,
            SerialCommand::ResetADRC { motor_id: id } => *id,
            SerialCommand::SetMotorControlType { motor_id: id, .. } => *id,
            // _ => MotorId::UNSET,
        }
    }

    pub fn msg_id(&self) -> Option<MsgID> {
        match self {
            SerialCommand::HandshakeRequest { msg_id, .. } => Some(*msg_id),
            SerialCommand::PingRequest { msg_id, .. } => Some(*msg_id),
            SerialCommand::RequestSettings { msg_id, .. } => Some(*msg_id),
            SerialCommand::RequestMotorStatus { msg_id, .. } => Some(*msg_id),
            SerialCommand::RequestADRCStatus { msg_id, .. } => Some(*msg_id),
            _ => None,
        }
    }

    pub fn set_msg_id(&mut self, msg_id: MsgID) {
        match self {
            SerialCommand::HandshakeRequest { msg_id: m, .. } => *m = msg_id,
            SerialCommand::PingRequest { msg_id: m, .. } => *m = msg_id,
            SerialCommand::RequestSettings { msg_id: m, .. } => *m = msg_id,
            SerialCommand::RequestMotorStatus { msg_id: m, .. } => *m = msg_id,
            SerialCommand::RequestADRCStatus { msg_id: m, .. } => *m = msg_id,
            _ => {}
        }
    }

    /// baud rate = 2 Mbps
    /// time to respond = packet size in bits / baud rate + margin
    /// on server, add time to transmit request
    ///
    /// processing time:
    /// FOC loop at 10-20 kHz
    /// assume one loop receive command, one to process, and one to send
    /// 3 periods, 100 - 200 us
    pub const fn response_expected(&self) -> Option<(MotorId, MsgID, Timeout)> {
        match self {
            SerialCommand::HandshakeRequest { msg_id, .. } => {
                let _ = msg_id;
                unimplemented!()
            }
            SerialCommand::RequestSettings {
                motor_id: id,
                msg_id,
                timeout,
            } => Some((*id, *msg_id, *timeout)),
            SerialCommand::RequestMotorStatus {
                motor_id: id,
                msg_id,
                timeout,
            } => Some((*id, *msg_id, *timeout)),
            SerialCommand::RequestADRCStatus {
                motor_id: id,
                msg_id,
                timeout,
            } => Some((*id, *msg_id, *timeout)),
            SerialCommand::PingRequest {
                motor_id: id,
                msg_id,
                timeout,
                ..
            } => Some((*id, *msg_id, *timeout)),
            _ => None,
        }
    }

    pub fn set_timeout(&mut self, timeout: Timeout) {
        match self {
            SerialCommand::RequestSettings { timeout: t, .. } => *t = timeout,
            SerialCommand::RequestMotorStatus { timeout: t, .. } => *t = timeout,
            SerialCommand::RequestADRCStatus { timeout: t, .. } => *t = timeout,
            SerialCommand::PingRequest { timeout: t, .. } => *t = timeout,
            _ => {}
        }
    }

    /// arbitrary order
    pub fn command_index(&self) -> u8 {
        match self {
            SerialCommand::RequestSettings { .. } => 0,
            SerialCommand::RequestMotorStatus { .. } => 1,
            SerialCommand::RequestADRCStatus { .. } => 2,
            SerialCommand::PingRequest { .. } => 3,
            SerialCommand::BroadcastPositions { .. } => 4,
            SerialCommand::HandshakeRequest { .. } => 5,
            SerialCommand::HandshakeAssignment { .. } => 6,
            SerialCommand::InitMotor { .. } => 7,
            SerialCommand::SaveConfigToFlash { .. } => 8,
            SerialCommand::SetMotorConfig { .. } => 9,
            SerialCommand::SetADRCParam { .. } => 10,
            SerialCommand::SetEncoderCalibrationData { .. } => 11,
            SerialCommand::SetMotorTarget { .. } => 12,
            SerialCommand::SetMotorEnabled { .. } => 13,
            SerialCommand::LoadConfigFromFlash { .. } => 14,
            SerialCommand::ResetADRC { .. } => 15,
            SerialCommand::SetMotorControlType { .. } => 16,
        }
    }
}

// impl SerializablePacket for SerialCommand {
//     fn is_command(&self) -> bool {
//         true
//     }

//     fn serialize(&self, buf: &mut [u8]) -> Option<usize> {
//         // crate::serialize::serialize(self, buf)
//         unimplemented!()
//     }

//     #[cfg(feature = "std")]
//     fn serialize_std(&self) -> Option<std::vec::Vec<u8>> {
//         // crate::serialize::serialize_std(self)
//         unimplemented!()
//     }
// }
