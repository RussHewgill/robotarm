use anyhow::{Context, Result, anyhow, bail, ensure};
use tracing::{debug, error, info, trace, warn};

use bytes::{Buf, BytesMut};
use nix::{poll::PollFlags, unistd::read};
use postcard::accumulator::FeedResult;
use serial2::SerialPort;
use std::{
    io,
    os::fd::{AsFd, AsRawFd},
    time::{Duration, Instant},
};
use tokio::sync::mpsc::{UnboundedReceiver, UnboundedSender};

// use serialport::SerialPort;
// use tokio::{
//     io::AsyncReadExt,
//     sync::mpsc::{UnboundedReceiver, UnboundedSender},
//     time::Instant,
// };
// use tokio_serial::SerialPortBuilderExt;

use robotarm_protocol::{MotorId, MsgID, SerialCommand, SerialLogMessage, SerialPacket};

enum Rs485State {
    Idle,
    WaitingForResponse(MotorId, MsgID, Instant, Instant),
}

pub struct Rs485Listener {
    /// get commands from control
    rx: UnboundedReceiver<SerialPacket>,
    /// send messages to control
    tx: UnboundedSender<SerialPacket>,

    port: String,
    baud_rate: u32,

    bytes: BytesMut,
    raw_buf: [u8; 1024],
    accum: postcard::accumulator::CobsAccumulator<1024>,

    pin: rpi_pal::gpio::OutputPin,

    state: Rs485State,
}

impl Rs485Listener {
    pub fn init(
        rx: UnboundedReceiver<SerialPacket>,
        tx: UnboundedSender<SerialPacket>,
        port: String,
        baud_rate: u32,
    ) {
        std::thread::spawn(move || {
            // unsafe {
            //     // Prevent page-fault stalls
            //     libc::mlockall(libc::MCL_CURRENT | libc::MCL_FUTURE);

            //     // Set SCHED_FIFO priority 85
            //     let param = libc::sched_param { sched_priority: 85 };
            //     libc::sched_setscheduler(0, libc::SCHED_FIFO, &param);
            // }

            let gpio = rpi_pal::gpio::Gpio::new().unwrap();
            let mut pin = gpio.get(4).unwrap().into_output_low();

            let mut listener = Self {
                rx,
                tx,
                port,
                baud_rate,
                bytes: BytesMut::new(),
                raw_buf: [0; 1024],
                accum: postcard::accumulator::CobsAccumulator::new(),
                pin,
                state: Rs485State::Idle,
            };

            loop {
                if let Err(e) = listener.listen() {
                    error!("Error in RS485 listener: {:?}", e);
                }
                std::thread::sleep(Duration::from_millis(1000));
            }
        });
    }

    fn listen(&mut self) -> Result<()> {
        // let mut port = tokio_serial::new(&self.port, self.baud_rate).open_native_async()?;
        // port.set_exclusive(false)
        //     .expect("Unable to set serial port non-exclusive");
        // port.set_timeout(Duration::from_micros(1))
        //     .expect("Failed to set serial port timeout");

        let mut port =
            serial2::SerialPort::open(self.port.clone(), |mut settings: serial2::Settings| {
                settings.set_raw();
                settings.set_baud_rate(self.baud_rate)?;
                settings.set_char_size(serial2::CharSize::Bits8);
                settings.set_stop_bits(serial2::StopBits::One);
                settings.set_parity(serial2::Parity::None);
                settings.set_flow_control(serial2::FlowControl::None);
                Ok(settings)
            })?;

        port.set_read_timeout(Duration::from_millis(50))?;
        port.set_write_timeout(Duration::from_millis(50))?;

        // debug!("port read timeout = {:?}", port.get_read_timeout());
        // debug!("port write timeout = {:?}", port.get_write_timeout());

        port.discard_buffers()?;

        debug!("Opened serial port: {}", &self.port);

        loop {
            match self.state {
                Rs485State::Idle => {
                    // debug!("Listening");
                    self._listen_cmd(&mut port)?;
                }
                Rs485State::WaitingForResponse(id, msg_id, t0, timeout) => {
                    if Instant::now() > timeout {
                        warn!("Response timeout for motor {:?}, msg_id {:?}", id, msg_id);
                        self.state = Rs485State::Idle;
                        // port.flush().unwrap();
                        // self.pin.set_low();
                    } else {
                        // debug!("Waiting for response");
                        // self.receive_message(&mut port, t0, timeout)?;
                        match self.receive_message(&mut port, t0, timeout) {
                            Ok(_) => {}
                            Err(e) => {
                                error!("Error receiving message: {:?}", e);
                            }
                        }
                    }
                }
            }
            // self._listen(&mut port).await?;
        }

        // Ok(())
    }

    fn _listen_cmd(&mut self, port: &mut SerialPort) -> Result<()> {
        if let Ok(cmd) = self.rx.try_recv() {
            // debug!("Received command to send on port: {:?}", cmd);

            match cmd {
                SerialPacket::Command(cmd) => {
                    // debug!("Sending command");
                    self.send_command(port, cmd)?;
                }
                _ => {}
            }

            return Ok(());
        }

        // // read but ignore
        // if let Err(e) = port.read(&mut self.raw_buf) {
        //     error!("Error reading from serial port: {:?}", e);
        // }

        Ok(())
    }

    fn send_command(&mut self, port: &mut SerialPort, cmd: SerialCommand) -> Result<()> {
        let packet = robotarm_protocol::serialize_std(SerialPacket::Command(cmd))
            .context("Failed to serialize command")?;

        port.discard_input_buffer()?;
        self.pin.set_high();
        let tx_start = Instant::now();
        match port.write_all(&packet) {
            Ok(()) => {
                if let Some((id, msg_id, timeout)) = cmd.response_expected() {
                    // debug!(
                    //     "Sent rs485 packet, setting state to WaitingForResponse with timeout {:?}",
                    //     timeout
                    // );
                    self.state = Rs485State::WaitingForResponse(
                        id,
                        msg_id,
                        tx_start,
                        tx_start + Duration::from_micros(timeout as u64),
                    );
                }
            }
            Err(e) => {
                std::thread::sleep(std::time::Duration::from_millis(50));
                self.pin.set_low();
                error!("Error writing to serial port: {:?}", e);
                bail!("Error writing to serial port: {:?}", e);
            }
        }

        // std::thread::sleep(std::time::Duration::from_millis(50));
        // if let Err(e) = port.flush() {
        //     error!("Error flushing serial port: {:?}", e);
        // }
        self.wait_transmit_complete(port.as_raw_fd(), packet.len(), tx_start)?;
        self.pin.set_low();

        // unimplemented!()
        Ok(())
    }

    fn wait_transmit_complete(
        &mut self,
        fd: std::os::fd::RawFd,
        tx_len: usize,
        tx_start: Instant,
    ) -> Result<()> {
        const TIOCSER_TEMT: libc::c_int = 0x01;

        // 10 bits per byte for 8N1 (1 start + 8 data + 1 stop)
        let wire_ns = (tx_len as u64) * 10 * 1_000_000_000 / (self.baud_rate as u64);
        let pre_wait = Duration::from_nanos(wire_ns.saturating_mul(9) / 10);

        // For short frames (< ~1 ms) on an isolated RT core, spinning avoids wakeup jitter.
        // For longer frames, sleep most of pre_wait first.
        while tx_start.elapsed() < pre_wait {
            std::hint::spin_loop();
        }

        // debug!("Waiting for transmit to complete: wire_ns = {}", wire_ns);

        // Confirm PL011 FIFO + shift register are physically empty
        let mut lsr: libc::c_int = 0;
        loop {
            let rc = unsafe { libc::ioctl(fd, libc::TIOCSERGETLSR as _, &mut lsr) };
            if rc != 0 || (lsr & TIOCSER_TEMT) != 0 {
                break;
            }
            std::hint::spin_loop();
        }

        Ok(())
    }

    fn receive_message(
        &mut self,
        port: &mut SerialPort,
        t0: Instant,
        timeout: Instant,
    ) -> Result<()> {
        match port.read(&mut self.raw_buf) {
            Ok(n) => {
                // debug!("Read {} bytes", n);
                // debug!("Read {} bytes: {:02x?}", n, &self.raw_buf[..n]);
                self.bytes.extend_from_slice(&self.raw_buf[..n]);
                match self.run_accum(n) {
                    Ok(Some(SerialPacket::LogMessage(msg))) => {
                        // if the message ID matches the expected response ID, update the state to Idle
                        match self.state {
                            Rs485State::WaitingForResponse(motor_id, msg_id, t0, timeout) => {
                                if msg.motor_id() == motor_id && msg.msg_id() == msg_id {
                                    // debug!(
                                    //     "Got response, setting state to idle, actual time: {:?}",
                                    //     t0.elapsed().as_micros()
                                    // );
                                    // debug!("Response: {:?}", msg);
                                    self.state = Rs485State::Idle;
                                } else {
                                    warn!(
                                        "Unexpected response: expected motor_id {:?} and msg_id {:?}, got motor_id {:?} and msg_id {:?}",
                                        motor_id,
                                        msg_id,
                                        msg.motor_id(),
                                        msg.msg_id()
                                    );
                                }
                            }
                            Rs485State::Idle => {
                                error!("State already set to idle?");
                                // unimplemented!()
                                panic!()
                            }
                        }

                        self.tx.send(SerialPacket::LogMessage(msg))?;

                        Ok(())
                    }
                    Ok(Some(msg)) => {
                        //
                        Ok(())
                    }
                    Ok(None) => Ok(()),
                    Err(e) => {
                        // bail!("Error processing serial data: {e}");
                        warn!("Error processing serial data: {:?}", e);
                        Ok(())
                    }
                }
            }
            Err(e) => {
                if e.kind() == std::io::ErrorKind::TimedOut {
                    bail!("Serial read timed out");
                } else if e.kind() == std::io::ErrorKind::WouldBlock {
                    // debug!("Serial read would block");
                    Ok(())
                } else {
                    bail!("Error reading from serial port: {:?}", e);
                }
            }
        }
    }

    #[cfg(feature = "nope")]
    fn receive_message(
        &mut self,
        port: &mut SerialPort,
        t0: Instant,
        timeout: Instant,
    ) -> Result<()> {
        loop {
            let Some(remaining) = timeout.checked_duration_since(Instant::now()) else {
                bail!("Timeout expired while waiting for response")
            };

            let mut pfd = nix::poll::PollFd::new(port.as_fd(), nix::poll::PollFlags::POLLIN);
            let ts = nix::sys::time::TimeSpec::from_duration(remaining);

            match nix::poll::ppoll(std::slice::from_mut(&mut pfd), Some(ts), None) {
                Ok(0) => {
                    error!("Timeout expired while waiting for response");
                    bail!("Timeout expired while waiting for response");
                }
                Ok(_) => {}
                Err(nix::errno::Errno::EINTR) => {
                    warn!("ppoll interrupted by signal, retrying");
                    continue;
                }
                Err(e) => bail!("Error during ppoll: {:?}", e),
            }

            if let Some(revents) = pfd.revents() {
                if revents.intersects(PollFlags::POLLERR | PollFlags::POLLHUP | PollFlags::POLLNVAL)
                {
                    bail!("Serial fd error: {:?}", revents);
                }
            }

            // Drain whatever bytes the kernel has buffered right now
            let n = match read(port.as_fd(), &mut self.raw_buf) {
                // Ok(0) => return Err(io::Error::new(io::ErrorKind::UnexpectedEof, "serial EOF")),
                Ok(0) => bail!("Serial port returned EOF"),
                Ok(n) => n,
                Err(nix::errno::Errno::EINTR | nix::errno::Errno::EAGAIN) => continue,
                Err(e) => bail!("Error reading from serial port: {:?}", e),
            };

            self.bytes.extend_from_slice(&self.raw_buf[..n]);

            match self.run_accum(n) {
                Ok(Some(msg)) => {
                    // if the message ID matches the expected response ID, update the state to Idle
                    match self.state {
                        Rs485State::WaitingForResponse(id, t0, timeout) => {
                            if msg.id() == id {
                                debug!(
                                    "Got response, setting state to idle, actual time: {:?}",
                                    t0.elapsed().as_micros()
                                );
                                self.state = Rs485State::Idle;
                                return Ok(());
                            }
                        }
                        Rs485State::Idle => {
                            error!("State already set to idle?");
                            // unimplemented!()
                            panic!()
                        }
                    }

                    self.tx_msg.send(msg)?;
                }
                Ok(None) => {}
                Err(e) => {
                    // bail!("Error processing serial data: {e}");
                    warn!("Error processing serial data: {:?}", e);
                    bail!("Error processing serial data: {:?}", e);
                }
            }
        }
    }

    fn run_accum(&mut self, n: usize) -> Result<Option<SerialPacket>> {
        // debug!("Running accumulator with {} bytes", n);
        if n == 0 {
            return Ok(None);
        }

        loop {
            let len = self.bytes.len();

            match self
                .accum
                .feed::<heapless::Vec<u8, 64>>(&mut self.bytes[..])
            {
                FeedResult::Success { data, remaining } => {
                    // advance src by the number of bytes consumed and return the deserialized message
                    let consumed = len - remaining.len();
                    self.bytes.advance(consumed);
                    // debug!("Received message: {:?}", data);

                    let data: heapless::Vec<u8, 64> = data;
                    let crc0 = robotarm_protocol::CRCType::from_le_bytes(
                        data[data.len() - robotarm_protocol::CRC_SIZE..]
                            .try_into()
                            .context("Failed to parse CRC")?,
                    );

                    let crc1 = robotarm_protocol::CRC
                        .checksum(&data[..data.len() - robotarm_protocol::CRC_SIZE]);

                    if crc0 != crc1 {
                        error!("CRC mismatch: expected {:08x}, got {:08x}", crc0, crc1);
                        // return Err(anyhow!("CRC mismatch"));
                    }

                    let msg: SerialPacket =
                        postcard::from_bytes(&data[..data.len() - robotarm_protocol::CRC_SIZE])
                            .context("Failed to deserialize message")?;

                    // match msg {
                    //     SerialPacket::Command(_) => {
                    //         error!("server received command packet, this should never happen");
                    //         return Ok(None);
                    //     }
                    //     SerialPacket::LogMessage(msg) => {
                    //         // debug!("Deserialized message: {:?}", msg);
                    //         return Ok(Some(msg));
                    //     }
                    // }

                    // self.tx_msg.send(data)?;
                    return Ok(Some(msg));
                }
                FeedResult::Consumed => {
                    self.bytes.clear();
                    return Ok(None);
                }
                FeedResult::OverFull(w) => {
                    error!("Accumulator overflow");
                    panic!("Accumulator overflow");
                }
                FeedResult::DeserError(w) => {
                    error!("Deserialization error: {len}, {}", w.len());
                    let new_len = w.len();
                    self.bytes.advance(len - new_len);
                    // skip the current message by advancing src until the next 0x00 byte
                    // break;
                }
            }
        }
    }
}

// async
#[cfg(feature = "nope")]
impl Rs485Listener {
    pub fn new(
        rx_command: UnboundedReceiver<SerialCommand>,
        tx_msg: tokio::sync::broadcast::Sender<SerialLogMessage>,
        port: String,
        baud_rate: u32,
    ) -> Self {
        Self {
            rx_command,
            tx_msg,
            port,
            baud_rate,
            bytes: BytesMut::new(),
            raw_buf: [0; 1024],
            accum: postcard::accumulator::CobsAccumulator::new(),

            state: Rs485State::Idle,
        }
    }

    pub async fn listen(&mut self) -> Result<()> {
        // let mut port = tokio_serial::new(&self.port, self.baud_rate).open_native_async()?;
        // port.set_exclusive(false)
        //     .expect("Unable to set serial port non-exclusive");
        // port.set_timeout(Duration::from_micros(1))
        //     .expect("Failed to set serial port timeout");

        let mut port = serial2::SerialPort::open(self.port, self.baud_rate);

        debug!("Opened serial port: {}", &self.port);

        loop {
            match self.state {
                Rs485State::Idle => {
                    // debug!("Listening");
                    self._listen(&mut port).await?;
                }
                Rs485State::WaitingForResponse(id, t0, timeout) => {
                    if Instant::now() > timeout {
                        warn!("Response timeout for motor {:?}", id);
                        self.state = Rs485State::Idle;
                    } else {
                        // debug!("Waiting for response");
                        self.receive_message(&mut port).await?;
                    }
                }
            }
            // self._listen(&mut port).await?;
        }

        // Ok(())
    }

    // shouldn't ever receive a message when idle, only when waiting for response
    async fn _listen(&mut self, port: &mut tokio_serial::SerialStream) -> Result<()> {
        tokio::select! {
            Some(cmd) = self.rx_command.recv() => {
                self.send_command(port, cmd).await?;
            }
            res = port.readable() => {
                self.receive_message(port).await?;
            }
        }

        Ok(())
    }

    async fn send_command(
        &mut self,
        port: &mut tokio_serial::SerialStream,
        cmd: SerialCommand,
    ) -> Result<()> {
        if let Some(packet) = robotarm_protocol::serialize_std(SerialPacket::Command(cmd)) {
            match port.try_write(&packet) {
                Ok(_) => {
                    if let Some((id, timeout)) = cmd.response_expected() {
                        // debug!(
                        //     "Setting state to WaitingForResponse for motor {:?}, timeout {} us",
                        //     id, timeout
                        // );
                        let now = Instant::now();
                        self.state = Rs485State::WaitingForResponse(
                            id,
                            now,
                            now + Duration::from_micros(timeout as u64),
                        );
                    }
                }
                Err(e) => {
                    debug!("Error writing to serial port: {:?}", e);
                }
            }
            Ok(())
        } else {
            bail!("Failed to serialize command");
        }
    }

    async fn receive_message(&mut self, port: &mut tokio_serial::SerialStream) -> Result<()> {
        match port.try_read(&mut self.raw_buf) {
            Ok(n) => {
                // debug!("Read {} bytes", n);
                // debug!("Read {} bytes: {:?}", n, &self.raw_buf[..n]);
                self.bytes.extend_from_slice(&self.raw_buf[..n]);
                match self.run_accum(n) {
                    Ok(Some(msg)) => {
                        // if the message ID matches the expected response ID, update the state to Idle
                        match self.state {
                            Rs485State::WaitingForResponse(id, t0, timeout) => {
                                if msg.id() == id {
                                    debug!(
                                        "Got response, setting state to idle, actual time: {:?}",
                                        t0.elapsed().as_micros()
                                    );
                                    self.state = Rs485State::Idle;
                                }
                            }
                            Rs485State::Idle => {
                                error!("State already set to idle?");
                                // unimplemented!()
                                panic!()
                            }
                        }

                        self.tx_msg.send(msg)?;

                        Ok(())
                    }
                    Ok(None) => Ok(()),
                    Err(e) => {
                        // bail!("Error processing serial data: {e}");
                        warn!("Error processing serial data: {:?}", e);
                        Ok(())
                    }
                }
            }
            Err(e) => {
                if e.kind() == std::io::ErrorKind::TimedOut {
                    bail!("Serial read timed out");
                } else if e.kind() == std::io::ErrorKind::WouldBlock {
                    // debug!("Serial read would block");
                    Ok(())
                } else {
                    bail!("Error reading from serial port: {:?}", e);
                }
            }
        }
    }

    fn run_accum(&mut self, n: usize) -> Result<Option<SerialLogMessage>> {
        // debug!("Running accumulator with {} bytes", n);
        if n == 0 {
            return Ok(None);
        }

        loop {
            let len = self.bytes.len();

            match self
                .accum
                .feed::<heapless::Vec<u8, 64>>(&mut self.bytes[..])
            {
                FeedResult::Success { data, remaining } => {
                    // advance src by the number of bytes consumed and return the deserialized message
                    let consumed = len - remaining.len();
                    self.bytes.advance(consumed);
                    // debug!("Received message: {:?}", data);

                    let data: heapless::Vec<u8, 64> = data;
                    let crc0 = robotarm_protocol::CRCType::from_le_bytes(
                        data[data.len() - robotarm_protocol::CRC_SIZE..]
                            .try_into()
                            .context("Failed to parse CRC")?,
                    );

                    let crc1 = robotarm_protocol::CRC
                        .checksum(&data[..data.len() - robotarm_protocol::CRC_SIZE]);

                    if crc0 != crc1 {
                        error!("CRC mismatch: expected {:08x}, got {:08x}", crc0, crc1);
                        // return Err(anyhow!("CRC mismatch"));
                    }

                    let msg: SerialPacket =
                        postcard::from_bytes(&data[..data.len() - robotarm_protocol::CRC_SIZE])
                            .context("Failed to deserialize message")?;

                    match msg {
                        SerialPacket::Command(_) => {
                            error!("server received command packet, this should never happen");
                            return Ok(None);
                        }
                        SerialPacket::LogMessage(msg) => {
                            // debug!("Deserialized message: {:?}", msg);
                            return Ok(Some(msg));
                        }
                    }

                    // self.tx_msg.send(data)?;
                    // return Ok(Some(msg));
                }
                FeedResult::Consumed => {
                    self.bytes.clear();
                    return Ok(None);
                }
                FeedResult::OverFull(w) => {
                    error!("Accumulator overflow");
                    panic!("Accumulator overflow");
                }
                FeedResult::DeserError(w) => {
                    error!("Deserialization error: {len}, {}", w.len());
                    let new_len = w.len();
                    self.bytes.advance(len - new_len);
                    // skip the current message by advancing src until the next 0x00 byte
                    // break;
                }
            }
        }
    }
}
