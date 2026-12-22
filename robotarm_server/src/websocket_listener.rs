use anyhow::{Context, Result, anyhow, bail, ensure};
use tracing::{debug, error, info, trace, warn};

use futures_util::{SinkExt, StreamExt, future, pin_mut, stream::TryStreamExt};
use tokio::{
    net::{TcpListener, TcpStream},
    sync::mpsc::{UnboundedReceiver, UnboundedSender},
};
use tokio_tungstenite::tungstenite::Message;

use robotarm_protocol::{SerialCommand, SerialLogMessage, SerialPacket};

pub struct WebsocketListener {
    pub server_addr: String,
    /// send commands to control
    pub tx_command: UnboundedSender<SerialPacket>,
    /// get messages from control
    /// sender so multiple clients can subscribe to messages
    pub rx_msg: tokio::sync::broadcast::Sender<SerialPacket>,
}

impl WebsocketListener {
    pub async fn run(&mut self) -> Result<()> {
        debug!("Starting WebSocket listener");
        let Ok(listener) = TcpListener::bind(&self.server_addr).await else {
            error!("Failed to bind to server address: {}", &self.server_addr);
            bail!("Failed to bind to server address: {}", &self.server_addr);
        };
        info!("Listening on: {}", self.server_addr);

        while let Ok((stream, _)) = listener.accept().await {
            let tx_command = self.tx_command.clone();
            let rx_msg = self.rx_msg.subscribe();
            tokio::spawn(async move { Self::accept_connection(tx_command, rx_msg, stream).await });
        }

        error!("WebSocket listener stopped unexpectedly");

        Ok(())
    }

    async fn accept_connection(
        mut tx_command: UnboundedSender<SerialPacket>,
        mut rx_msg: tokio::sync::broadcast::Receiver<SerialPacket>,
        stream: TcpStream,
    ) {
        debug!("Accepting new WebSocket connection");
        let addr = stream
            .peer_addr()
            .expect("connected streams should have a peer address");
        let ws_stream = tokio_tungstenite::accept_async(stream)
            .await
            .expect("Error during the websocket handshake occurred");
        info!("New WebSocket connection: {}", addr);

        let (mut write, mut read) = ws_stream.split();

        loop {
            tokio::select! {
                Ok(msg) = rx_msg.recv() => {
                    Self::handle_message_from_control(msg, &mut write).await;
                },
                // cmd = read.next() => Self::handle_message_from_websocket(cmd, &mut tx_command).await,
                cmd = read.next() => {
                    match cmd {
                        Some(Ok(Message::Binary(bytes))) => {
                            if let Err(e) = Self::handle_message_from_websocket(bytes::Bytes::from(bytes), &mut tx_command).await {
                                error!("Failed to handle message from websocket: {:?}", e);
                            }
                        }
                        Some(Ok(_)) => {
                            error!("Unexpected WebSocket message");
                        }
                        Some(Err(e)) => {
                            error!("WebSocket read error: {:?}", e);
                        },
                        None => {
                            info!("WebSocket connection closed");
                            break;
                        }
                    }
                }
            }
        }
    }

    async fn handle_message_from_websocket(
        cmd: bytes::Bytes,
        tx_command: &mut UnboundedSender<SerialPacket>,
    ) -> Result<()> {
        let mut bytes = cmd.to_vec();

        let Ok(buf) = postcard::from_bytes_cobs::<Vec<u8>>(&mut bytes[..]) else {
            panic!("Failed to deserialize message");
        };

        let crc0 = robotarm_protocol::CRCType::from_le_bytes(
            buf[buf.len() - robotarm_protocol::CRC_SIZE..]
                .try_into()
                .unwrap(),
        );

        let data = &buf[..buf.len() - robotarm_protocol::CRC_SIZE];
        let crc1 = robotarm_protocol::CRC.checksum(data);

        if crc0 != crc1 {
            error!("CRC mismatch: expected {:04x}, got {:04x}", crc1, crc0);
            let buf = bytes.iter().as_slice();
            debug!("Received bytes: {:02x?}", buf);
            debug!("data: {:02x?}", data.iter().as_slice());
            bail!("CRC mismatch");
        }

        let mut buf = buf[..buf.len() - robotarm_protocol::CRC_SIZE].to_vec();
        let msg: Result<SerialPacket, _> = postcard::from_bytes(&buf);

        match msg {
            Ok(cmd) => {
                if let Err(e) = tx_command.send(cmd) {
                    error!("Failed to send command: {:?}", e);
                    bail!("Failed to send command: {:?}", e);
                }
            }
            Err(e) => {
                error!("Failed to deserialize command: {:?}", e);
                bail!("Failed to deserialize command: {:?}", e);
            }
        }

        Ok(())
    }

    async fn handle_message_from_control(
        msg: SerialPacket,
        write: &mut futures_util::stream::SplitSink<
            tokio_tungstenite::WebSocketStream<TcpStream>,
            Message,
        >,
    ) {
        // debug!("Websocket: got packet from control: {:?}", msg);
        match &msg {
            SerialPacket::LogMessage(_) => {
                let Some(buf) = robotarm_protocol::serialize_std(msg) else {
                    panic!("Failed to serialize message");
                };

                // debug!("Websocket: sending LogMessage to control: {:02x?}", buf);

                if let Err(e) = write
                    .send(Message::Binary(bytes::Bytes::from_owner(buf)))
                    .await
                {
                    error!("WebSocket write error: {:?}", e);
                }
            }
            SerialPacket::Command(_) => {
                error!("Can't send Command to WebSocket client")
            }
            SerialPacket::Server(_) => {
                error!("Can't send ServerCommand to WebSocket client")
            }
        }
    }
}
