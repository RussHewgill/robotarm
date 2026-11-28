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

/// RS485 test
fn main() {
    logging::init_logs();

    debug!("Starting RS485 test");

    let port = "/dev/ttyAMA0";
    let baud_rate = robotarm_protocol::BAUD_RATE;

    let mut port = serial2::SerialPort::open(port, baud_rate).unwrap();

    let gpio = rpi_pal::gpio::Gpio::new().unwrap();
    let mut pin = gpio.get(4).unwrap().into_output();

    loop {
        pin.set_high();
        port.write_all(&[1, 2, 3, 4]).unwrap();
        std::thread::sleep(std::time::Duration::from_millis(50));
        pin.set_low();

        std::thread::sleep(std::time::Duration::from_millis(1000));
    }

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

    //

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
// #[tokio::main]
#[cfg(feature = "nope")]
async fn main() -> Result<()> {
    logging::init_logs();

    debug!("Starting");

    tokio::spawn(async move {
        loop {
            //
        }
    });

    let state =
        websocket_server::PeerMap::new(std::sync::Mutex::new(std::collections::HashMap::new()));

    let try_socket = TcpListener::bind(&SERVER_ADDR).await;
    let listener = try_socket.expect("Failed to bind");
    info!("Listening on: {}", SERVER_ADDR);

    while let Ok((stream, _)) = listener.accept().await {
        tokio::spawn(websocket_server::accept_connection(stream));
    }

    // rs485 test
    {
        // yellow:  GPIO 14, TX
        // orange:  GPIO 15, RX
        // red:     GPIO 18, EN

        // let port = "/dev/ttyS0";

        // let mut port = tokio_serial::new(port, 9600).open_native_async()?;

        // port.set_exclusive(false)
        //     .expect("Unable to set serial port exclusive to false");

        //
    }

    Ok(())
}
