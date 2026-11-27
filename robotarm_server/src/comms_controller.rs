use anyhow::{Context, Result, anyhow, bail, ensure};
use tracing::{debug, error, info, trace, warn};

use std::collections::HashMap;
use tokio::sync::mpsc::{UnboundedReceiver, UnboundedSender};

use robotarm_protocol::{MotorId, MsgID, SerialCommand, SerialLogMessage, SerialPacket};

pub struct CommsController {
    // pub rx_command: UnboundedReceiver<SerialCommand>,
    // pub tx_command: UnboundedSender<SerialCommand>,

    // pub tx_msg: tokio::sync::broadcast::Sender<SerialLogMessage>,
    // pub rx_msg: tokio::sync::broadcast::S<SerialLogMessage>,
    pub rs485_rx: UnboundedReceiver<SerialPacket>,
    pub rs485_tx: UnboundedSender<SerialPacket>,

    pub web_rx: UnboundedReceiver<SerialPacket>,
    /// broadcast because multiple clients may be connected
    pub web_tx: tokio::sync::broadcast::Sender<SerialPacket>,

    timeouts: HashMap<u8, Option<robotarm_protocol::Timeout>>,
    // msg_id_counter: MsgID,
}

impl CommsController {
    pub fn new(
        rs485_rx: UnboundedReceiver<SerialPacket>,
        rs485_tx: UnboundedSender<SerialPacket>,
        web_rx: UnboundedReceiver<SerialPacket>,
        web_tx: tokio::sync::broadcast::Sender<SerialPacket>,
    ) -> Self {
        Self {
            // rx_command,
            // tx_command,
            // tx_msg,
            rs485_rx,
            rs485_tx,
            web_rx,
            web_tx,
            timeouts: HashMap::new(),
            // msg_id_counter: 0,
        }
    }

    #[cfg(feature = "rpi")]
    pub async fn init(
        &mut self,
        port: &str,
        baud_rate: u32,
        websocket_addr: &str,
        //
    ) {
        let (tx_command, rx_command) = tokio::sync::mpsc::unbounded_channel();
        // let (tx_msg, rx_msg) = tokio::sync::mpsc::unbounded_channel();
        let (tx_msg, rx_msg) = tokio::sync::broadcast::channel(32);

        let port = port.to_string();
        let tx_msg2 = tx_msg.clone();
        let rs485_handle = tokio::spawn(async move {
            // let mut rs485 =
            //     crate::rs485_listener::Rs485Listener::new(rx_command, tx_msg2, port, baud_rate);
            loop {
                // if let Err(e) = rs485.listen().await {
                //     error!("Error in RS485 listener: {:?}", e);
                // }
                unimplemented!()
            }
        });

        let server_addr = websocket_addr.to_string();
        let websocket_handle = tokio::spawn(async move {
            let mut websocket_listener = crate::websocket_listener::WebsocketListener {
                server_addr,
                tx_command,
                tx_msg,
            };
            if let Err(e) = websocket_listener.run().await {
                error!("Error in WebSocket listener: {:?}", e);
            }
        });

        let _ = tokio::join!(rs485_handle, websocket_handle);
    }

    pub fn get_timeout(size: usize) -> robotarm_protocol::Timeout {
        // debug!("Calculating timeout for size: {}", size);

        let bits = size as f32 * 8.;

        // convert to bits / us
        let baud_rate = robotarm_protocol::BAUD_RATE as f32 / 1_000_000.;
        let time = bits / baud_rate;

        let time = time.ceil() as robotarm_protocol::Timeout;

        let processing_time = 150; // ~6500 Hz loop freq

        time + processing_time
    }

    pub fn calculate_timeout(&mut self, cmd: &SerialCommand) -> Option<robotarm_protocol::Timeout> {
        if let Some(timeout) = self.timeouts.get(&cmd.command_index()) {
            *timeout
        } else {
            let response = match cmd {
                SerialCommand::PingRequest { .. } => SerialLogMessage::PingResponse {
                    motor_id: MotorId(u8::MAX),
                    msg_id: MsgID::MAX,
                },
                SerialCommand::RequestMotorStatus { .. } => SerialLogMessage::MotorStatus {
                    motor_id: MotorId(u8::MAX),
                    timestamp: u64::MAX,
                    msg_id: MsgID::MAX,
                    position: 0.,
                    output_position: 0.,
                },
                SerialCommand::RequestSettings { .. } => {
                    // absolute worst case?
                    let mut configs = robotarm_protocol::MotorConfigs::empty();
                    for _ in 0..configs.configs.capacity() {
                        configs
                            .configs
                            .push(robotarm_protocol::MotorConfigValue::MotorParams {
                                pole_pairs: u8::MAX,
                                phase_resistance: 0.,
                                motor_kv: 0.,
                            })
                            .unwrap();
                    }
                    SerialLogMessage::MotorsConfigs {
                        motor_id: MotorId(u8::MAX),
                        msg_id: MsgID::MAX,
                        configs,
                    }
                }
                SerialCommand::RequestADRCStatus { .. } => {
                    unimplemented!()
                }
                _ => return None,
            };

            let size0 =
                robotarm_protocol::serialize_std(robotarm_protocol::SerialPacket::Command(*cmd))
                    .unwrap();
            let size1 = robotarm_protocol::serialize_std(
                robotarm_protocol::SerialPacket::LogMessage(response),
            )
            .unwrap();

            debug!("size 0 = {}", size0.len());
            debug!("size 1 = {}", size1.len());

            let time = Self::get_timeout(size0.len() + size1.len());

            self.timeouts.insert(cmd.command_index(), Some(time));

            Some(time)
        }
    }
}
