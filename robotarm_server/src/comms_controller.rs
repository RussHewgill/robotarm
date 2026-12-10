use anyhow::{Context, Result, anyhow, bail, ensure};
use tracing::{debug, error, info, trace, warn};

use std::{collections::HashMap, time::Duration};
use tokio::{
    sync::mpsc::{UnboundedReceiver, UnboundedSender},
    task::JoinHandle,
    time::Interval,
};

use robotarm_protocol::{
    MotorId, MsgID, SerialCommand, SerialLogMessage, SerialPacket, server_command::ServerCommand,
};

pub struct CommsController {
    /// get packets from RS485
    rs485_rx: UnboundedReceiver<SerialPacket>,
    /// send packets to RS485
    rs485_tx: UnboundedSender<SerialPacket>,

    /// get packets from the web clients
    web_rx: UnboundedReceiver<SerialPacket>,
    /// broadcast because multiple clients may be connected
    web_tx: tokio::sync::broadcast::Sender<SerialPacket>,

    timeouts: HashMap<u8, Option<robotarm_protocol::Timeout>>,
    // msg_id_counter: MsgID,
    motor_status_timers: HashMap<MotorId, JoinHandle<()>>,
    motor_status_timers_rx: tokio::sync::mpsc::Receiver<(MotorId, bool, bool)>,
    motor_status_timers_tx: tokio::sync::mpsc::Sender<(MotorId, bool, bool)>,

    msg_id_counter: MsgID,
}

impl CommsController {
    fn new(
        rs485_rx: UnboundedReceiver<SerialPacket>,
        rs485_tx: UnboundedSender<SerialPacket>,
        web_rx: UnboundedReceiver<SerialPacket>,
        web_tx: tokio::sync::broadcast::Sender<SerialPacket>,
    ) -> Self {
        let (motor_status_timers_tx, motor_status_timers_rx) = tokio::sync::mpsc::channel(12);
        Self {
            rs485_rx,
            rs485_tx,
            web_rx,
            web_tx,
            timeouts: HashMap::new(),
            motor_status_timers: HashMap::new(),
            motor_status_timers_rx,
            motor_status_timers_tx,
            msg_id_counter: 0,
        }
    }

    #[cfg(feature = "rpi")]
    pub fn init(
        port: &str,
        baud_rate: u32,
        websocket_addr: &str,
        //
    ) {
        /// packets from rs485 to control
        let (tx0_rs485, rx0_rs485) = tokio::sync::mpsc::unbounded_channel::<SerialPacket>();
        /// packets from control to rs485
        let (tx1_rs485, rx1_rs485) = tokio::sync::mpsc::unbounded_channel::<SerialPacket>();

        /// packet from websocket to control
        let (tx0_web, rx0_web) = tokio::sync::mpsc::unbounded_channel::<SerialPacket>();
        /// packets from control to websocket
        let (tx1_web, _) = tokio::sync::broadcast::channel::<SerialPacket>(32);

        // let test_tx = tx0_rs485.clone();

        let mut rs485 = crate::rs485_listener::Rs485Listener::init(
            rx1_rs485,
            tx0_rs485,
            port.to_string(),
            baud_rate,
        );

        let rt = tokio::runtime::Builder::new_multi_thread()
            .worker_threads(2)
            .enable_all()
            .build()
            .unwrap();

        let server_addr = websocket_addr.to_string();
        let tx1_web2 = tx1_web.clone();
        rt.block_on(async {
            let websocket_handle = tokio::spawn(async move {
                let mut websocket_listener = crate::websocket_listener::WebsocketListener {
                    server_addr,
                    tx_command: tx0_web,
                    rx_msg: tx1_web2,
                };
                if let Err(e) = websocket_listener.run().await {
                    error!("Error in WebSocket listener: {:?}", e);
                }
            });

            // tokio::spawn(async move {
            //     let mut n = 0;
            //     loop {
            //         let packet = SerialPacket::LogMessage(SerialLogMessage::MotorStatus {
            //             motor_id: MotorId(n),
            //             timestamp: std::time::Instant::now().elapsed().as_micros() as u64,
            //             msg_id: n as MsgID,
            //             position: 0.,
            //             output_position: 0.,
            //             velocity: 0.,
            //         });
            //         n = (n + 1) % 255;
            //         test_tx.send(packet).unwrap();
            //         tokio::time::sleep(std::time::Duration::from_millis(1000)).await;
            //     }
            // });

            let mut control = Self::new(rx0_rs485, tx1_rs485, rx0_web, tx1_web);

            control.control_loop().await;
        });
    }

    pub fn calc_timeout(size: usize) -> robotarm_protocol::Timeout {
        // debug!("Calculating timeout for size: {}", size);

        let bits = size as f32 * 8.;

        // convert to bits / us
        let baud_rate = robotarm_protocol::BAUD_RATE as f32 / 1_000_000.;
        let time = bits / baud_rate;

        let time = time.ceil() as robotarm_protocol::Timeout;

        let processing_time = 150; // ~6500 Hz loop freq

        time + processing_time
    }

    fn get_or_calculate_timeout(
        &mut self,
        cmd: &SerialCommand,
    ) -> Option<robotarm_protocol::Timeout> {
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
                    velocity: 0.,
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
                SerialCommand::RequestADRCStatus { .. } => SerialLogMessage::ADRCDebugData {
                    motor_id: MotorId(u8::MAX),
                    timestamp: u64::MAX,
                    msg_id: MsgID::MAX,
                    vs: [0.; 2],
                    state: [0.; 3],
                    u: 0.,
                    u0: 0.,
                },
                _ => return None,
            };

            let size0 =
                robotarm_protocol::serialize_std(robotarm_protocol::SerialPacket::Command(*cmd))
                    .unwrap();
            let size1 = robotarm_protocol::serialize_std(
                robotarm_protocol::SerialPacket::LogMessage(response),
            )
            .unwrap();

            // debug!("size 0 = {}", size0.len());
            // debug!("size 1 = {}", size1.len());

            let time = Self::calc_timeout(size0.len() + size1.len());

            let time = time + 1500;

            self.timeouts.insert(cmd.command_index(), Some(time));

            Some(time)
        }
    }
}

impl CommsController {
    pub async fn control_loop(&mut self) {
        loop {
            tokio::select! {
                Some(packet) = self.rs485_rx.recv() => self.handle_rs485_packet(packet).await,
                Some(packet) = self.web_rx.recv() => self.handle_websocket_packet(packet).await,
                Some((motor_id, send_motor_status, send_adrc_status)) = self.motor_status_timers_rx.recv() => {
                    self.send_timed_motor_status_request(motor_id, send_motor_status, send_adrc_status).await;
                    //
                }
            }
        }
    }

    async fn send_timed_motor_status_request(
        &mut self,
        motor_id: MotorId,
        send_motor_status: bool,
        send_adrc_status: bool,
    ) {
        if send_motor_status {
            let mut cmd = SerialCommand::RequestMotorStatus {
                motor_id,
                msg_id: self.msg_id_counter,
                timeout: 0,
            };
            self.msg_id_counter = self.msg_id_counter.wrapping_add(1);

            let timeout = self.get_or_calculate_timeout(&cmd);
            cmd.set_timeout(timeout.unwrap());

            let _ = self.rs485_tx.send(SerialPacket::Command(cmd));
        }

        if send_adrc_status {
            let mut cmd = SerialCommand::RequestADRCStatus {
                motor_id,
                msg_id: self.msg_id_counter,
                timeout: 0,
            };
            self.msg_id_counter = self.msg_id_counter.wrapping_add(1);

            let timeout = self.get_or_calculate_timeout(&cmd);
            cmd.set_timeout(timeout.unwrap());

            let _ = self.rs485_tx.send(SerialPacket::Command(cmd));
        }
    }

    async fn handle_websocket_packet(&mut self, packet: SerialPacket) {
        match packet {
            SerialPacket::Server(cmd) => self.handle_server_command(cmd).await,
            SerialPacket::LogMessage(msg) => {
                error!("Received log message from websocket: {:?}", msg);
            }
            SerialPacket::Command(mut cmd) => {
                if let Some(_) = cmd.response_expected() {
                    if let Some(timeout) = self.get_or_calculate_timeout(&cmd) {
                        cmd.set_timeout(timeout);
                    }
                }

                if let Some(_) = cmd.msg_id() {
                    cmd.set_msg_id(self.msg_id_counter);
                    self.msg_id_counter = self.msg_id_counter.wrapping_add(1);
                }

                debug!("Sending command to RS485: {:?}", cmd);
                let _ = self.rs485_tx.send(SerialPacket::Command(cmd));
            }
        }
    }

    async fn handle_rs485_packet(&mut self, packet: SerialPacket) {
        // debug!("forwarding serial packet from RS485 to websocket");
        let _ = self.web_tx.send(packet);
    }

    async fn handle_server_command(&mut self, cmd: ServerCommand) {
        // error!("TODO: Handle server command: {:?}", cmd);
        match cmd {
            ServerCommand::StartRequestTimer {
                motor_id,
                frequency,
                send_motor_status,
                send_adrc_status,
            } => {
                debug!("Starting request timer for motor_id: {:?}", motor_id);

                if let Some(handle) = self.motor_status_timers.get(&motor_id) {
                    handle.abort();
                }

                let mut interval =
                    tokio::time::interval(Duration::from_micros(1_000_000 / frequency as u64));
                // self.motor_status_timers.insert(motor_id, interval.clone());

                let tx = self.motor_status_timers_tx.clone();
                let handle = tokio::spawn(async move {
                    loop {
                        interval.tick().await;
                        // debug!("Request timer tick for motor_id: {:?}", motor_id);

                        tx.send((motor_id, send_motor_status, send_adrc_status))
                            .await
                            .unwrap();
                        // let _ = tx.send((motor_id, send_motor_status, send_adrc_status)).await;
                    }
                });
                self.motor_status_timers.insert(motor_id, handle);
            }
        }
    }
}
