#![allow(unused_variables)]
#![allow(unused_imports)]
#![allow(unused_mut)]
#![allow(dead_code)]
#![allow(unused_doc_comments)]
#![allow(unexpected_cfgs)]

pub mod comms_controller;
pub mod logging;
#[cfg(feature = "rpi")]
pub mod rs485_listener;
#[cfg(feature = "rpi")]
pub mod websocket_listener;
// pub mod websocket_server;

use anyhow::{Context, Result, anyhow, bail, ensure};
use tracing::{debug, error, info, trace, warn};

// use serialport::SerialPortType;
use tokio::net::TcpListener;
// use tokio_serial::SerialPortBuilderExt;

use robotarm_protocol::{MsgID, SerialCommand, SerialLogMessage, SerialPacket};
use tracing_subscriber::fmt::time;

use crate::comms_controller::CommsController;

pub const SERVER_ADDR: &str = "0.0.0.0:8080";

#[cfg(feature = "nope")]
fn main() {
    logging::init_logs();

    let (tx_command, rx_command) = tokio::sync::mpsc::unbounded_channel();
    let (tx_msg, rx_msg) = tokio::sync::broadcast::channel(32);

    let mut comms = comms_controller::CommsController::new(rx_command, tx_command, tx_msg);

    let cmd = SerialCommand::RequestMotorStatus {
        id: robotarm_protocol::MotorId(0),
        timeout: 0,
    };

    let timeout = comms.calculate_timeout(&cmd);

    debug!("Calculated timeout: {:?}", timeout);

    //
}

/// MARK: Main
// #[tokio::main]
#[cfg(feature = "nope")]
async fn main() -> Result<()> {
    logging::init_logs();

    // unsafe {
    //     // Prevent page-fault stalls
    //     libc::mlockall(libc::MCL_CURRENT | libc::MCL_FUTURE);
    //     // Set SCHED_FIFO priority 70 (keep UART IRQ thread higher, e.g., 85)
    //     let param = libc::sched_param { sched_priority: 70 };
    //     libc::sched_setscheduler(0, libc::SCHED_FIFO, &param);
    // }

    // assert!(set_current_thread_priority(ThreadPriority::).is_ok());

    // // Pin to an isolated core (e.g., core 3 with isolcpus=3 in cmdline.txt)
    // core_affinity::set_for_current(core_affinity::CoreId { id: 3 });

    debug!("Starting RS485 test");

    // for port in serialport::available_ports().unwrap() {
    //     debug!("Found port: {:?}", port);
    // }

    // let port = "/dev/ttyS0";
    let port = "/dev/ttyAMA0";
    // let baud_rate = 9600;
    // let baud_rate = 115_200;
    // let baud_rate = 921_600;
    // let baud_rate = 921_600 * 2;
    let baud_rate = robotarm_protocol::BAUD_RATE;

    // let (tx_command, rx_command) = tokio::sync::mpsc::unbounded_channel();
    // let (tx_msg, rx_msg) = tokio::sync::broadcast::channel(32);

    // let mut rs485 =
    //     crate::rs485_listener::Rs485Listener::new(rx_command, tx_msg, port.to_string(), baud_rate);

    // crate::rs485_listener::Rs485Listener::init(rx_command, tx_msg, port.to_string(), baud_rate);

    // let mut port = tokio_serial::new(port, baud_rate).open_native_async()?;
    // port.set_exclusive(false)
    //     .expect("Unable to set serial port non-exclusive");

    // tokio::spawn(async move {
    //     let mut rs485 = crate::rs485_listener::Rs485Listener::new(
    //         rx_command,
    //         tx_msg,
    //         port.to_string(),
    //         baud_rate as u32,
    //     );
    //     loop {
    //         if let Err(e) = rs485.listen().await {
    //             error!("RS485 listener error: {:?}", e);
    //         }
    //     }
    // });

    // crate::comms_controller::CommsController::init(port, baud_rate, &SERVER_ADDR).await;

    /// packets from rs485 to control
    let (tx0_rs485, rx0_rs485) = tokio::sync::mpsc::unbounded_channel::<SerialPacket>();
    /// packets from control to rs485
    let (mut tx1_rs485, rx1_rs485) = tokio::sync::mpsc::unbounded_channel::<SerialPacket>();

    let mut rs485 = crate::rs485_listener::Rs485Listener::init(
        rx1_rs485,
        tx0_rs485,
        port.to_string(),
        baud_rate,
    );

    // let gpio = rpi_pal::gpio::Gpio::new().unwrap();
    // let mut pin = gpio.get(4).unwrap().into_output();

    // pin.set_high();

    // rs485.listen().await.unwrap();

    // loop {
    //     //
    //     tokio::time::sleep(std::time::Duration::from_millis(1000)).await;
    // }

    let mut n = 0;
    // #[cfg(feature = "nope")]
    loop {
        // debug!("Looping");

        // let cmd = SerialCommand::PingRequest {
        //     id: robotarm_protocol::MotorId(0),
        //     hardware_id: 0,
        // };

        let timeout = u32::MAX;
        // let timeout = 1806; // 115200 baud
        // let timeout = 226; // 1 Mbps

        let cmd = SerialCommand::RequestMotorStatus {
            motor_id: robotarm_protocol::MotorId(u8::MAX),
            msg_id: MsgID::MAX,
            timeout,
        };
        let response = SerialLogMessage::MotorStatus {
            motor_id: robotarm_protocol::MotorId(u8::MAX),
            timestamp: u64::MAX,
            msg_id: MsgID::MAX,
            position: 0.,
            output_position: 0.,
        };

        let size0 = robotarm_protocol::serialize_std(robotarm_protocol::SerialPacket::Command(cmd))
            .unwrap();
        let size1 =
            robotarm_protocol::serialize_std(robotarm_protocol::SerialPacket::LogMessage(response))
                .unwrap();

        // debug!("Size 0 = {}", size0.len());
        // debug!("Size 1 = {}", size1.len());

        let timeout = CommsController::calc_timeout(size0.len() + size1.len());

        let timeout = timeout * 10;

        // debug!("Timeout for baud rate {}: {}", baud_rate, timeout);

        let cmd = SerialCommand::RequestMotorStatus {
            motor_id: robotarm_protocol::MotorId(0),
            msg_id: n as MsgID,
            timeout: timeout,
        };

        // if let Some(packet) = robotarm_protocol::serialize_std(SerialPacket::Command(cmd)) {
        //     // debug!("packet: {:02x?}", packet);
        //     if let Err(e) = port.try_write(&packet) {
        //         error!("Error writing to serial port: {:?}", e);
        //     }
        // }

        // debug!("Sending status request, n = {}", n);
        // n += 1;

        // debug!("Sending command, timeout: {:?} us", timeout);
        tx1_rs485.send(SerialPacket::Command(cmd)).unwrap();

        tokio::time::sleep(std::time::Duration::from_millis(1000)).await;
    }

    // let mut x = 0;
    #[cfg(feature = "nope")]
    loop {
        let msg = SerialCommand::PingRequest {
            id: robotarm_protocol::MotorId(0),
            hardware_id: x,
            timeout: u32::MAX,
        };
        x += 1;

        // let buf = robotarm_protocol::serialize_std(SerialPacket::Command(msg)).unwrap();

        debug!("Sending PingRequest");
        tx_command.send(msg).unwrap();

        // match port.try_write(&buf) {
        //     Ok(n) => {
        //         debug!("Wrote {} bytes", n);
        //     }
        //     Err(e) => {
        //         error!("Error writing to serial port: {:?}", e);
        //     }
        // }

        std::thread::sleep(std::time::Duration::from_millis(1000));
    }

    // let mut port = serial2::SerialPort::open(port, baud_rate)?;

    // let mut buf = [0u8];
    // loop {
    //     match port.read(&mut buf) {
    //         Ok(n) => {
    //             debug!("Read {} bytes: {:02x?}", n, &buf[..n]);
    //         }
    //         Err(e) => {
    //             error!("Error reading from serial port: {:?}", e);
    //         }
    //     }
    // }

    // loop {
    //     // let buf = [n, 2, 3, 4];
    //     let buf = [n];
    //     n += 1;
    //     debug!("Writing, x = {}", n);
    //     match port.write_all(&buf) {
    //         Ok(()) => {
    //             debug!("Wrote {} bytes", buf.len());
    //         }
    //         Err(e) => {
    //             error!("Error writing to serial port: {:?}", e);
    //         }
    //     }
    //     std::thread::sleep(std::time::Duration::from_millis(1000));
    // }

    // debug!("Starting RS485 listener");
    // rs485.listen().await?;

    // use postcard::experimental::max_size::MaxSize;
    // let size = robotarm_protocol::SerialLogMessage::POSTCARD_MAX_SIZE;

    // debug!("SerialLogMessage max size: {}", size);

    // let size = std::mem::size_of::<heapless::index_map::FnvIndexMap<u8, f32, 4>>();
    // let map = std::collections::HashMap::<u8, f32>::with_capacity(8);
    // let size = std::mem::size_of_val(&map);

    // debug!("Size: {}", size);

    // Ok(())
}

/// Main
// #[cfg(feature = "nope")]
fn main() -> Result<()> {
    logging::init_logs();

    debug!("Starting");

    let port = "/dev/ttyAMA0";
    let baud_rate = robotarm_protocol::BAUD_RATE;

    crate::comms_controller::CommsController::init(port, baud_rate, SERVER_ADDR);

    // let Ok(listener) = TcpListener::bind(&SERVER_ADDR).await else {
    //     error!("Failed to bind to server address: {}", &SERVER_ADDR);
    //     bail!("Failed to bind to server address: {}", &SERVER_ADDR);
    // };
    // info!("Listening on: {}", SERVER_ADDR);

    // while let Ok((stream, _)) = listener.accept().await {
    //     tokio::spawn(async move { accept_connection(stream).await });
    // }

    // let cmd = robotarm_protocol::SerialCommand::RequestMotorStatus {
    //     motor_id: robotarm_protocol::MotorId(0),
    //     msg_id: 0,
    //     timeout: 0,
    // };
    // let val = robotarm_protocol::SerialPacket::Command(cmd);

    // let buf = robotarm_protocol::serialize_std(val.clone()).unwrap();
    // debug!("buf: {:02x?}", buf);

    // let mut buf = postcard::to_stdvec(&val).unwrap();
    // debug!("buf0: {:02x?}", buf);

    // let crc = robotarm_protocol::CRC.checksum(&buf);
    // let crc = crc.to_le_bytes();
    // debug!("crc: {:02x?}", crc);

    // buf.extend_from_slice(&crc);
    // let buf2 = postcard::to_stdvec_cobs(&buf).unwrap();
    // debug!("buf2: {:02x?}", buf2);

    Ok(())
}

async fn accept_connection(stream: tokio::net::TcpStream) {
    let addr = stream
        .peer_addr()
        .expect("connected streams should have a peer address");
    let ws_stream = tokio_tungstenite::accept_async(stream)
        .await
        .expect("Error during the websocket handshake occurred");
    info!("New WebSocket connection: {}", addr);

    let (mut write, mut read) = futures_util::StreamExt::split(ws_stream);

    loop {
        if let Some(msg) = futures_util::StreamExt::next(&mut read).await {
            match msg {
                Ok(msg) => {
                    info!("Received message: {:?}", msg);
                }
                Err(e) => {
                    error!("Error receiving message: {:?}", e);
                }
            }
        }
    }

    //
}
