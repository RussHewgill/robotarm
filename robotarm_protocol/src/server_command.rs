use postcard::experimental::max_size::MaxSize;
use serde::{Deserialize, Serialize};

use crate::MotorId;

#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize, MaxSize)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum ServerCommand {
    // Ping,
    StartRequestTimer {
        motor_id: MotorId,
        frequency: u32,
        send_motor_status: bool,
        send_adrc_status: bool,
    },
}
