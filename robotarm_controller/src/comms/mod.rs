// pub mod codec;

// pub mod serial;
pub mod usb_raw;

use anyhow::{Context, Result, anyhow, bail, ensure};
use tracing::{debug, error, info, trace, warn};

use bytes::{Buf as _, BufMut, BytesMut};
use postcard::accumulator::FeedResult;
use std::time::Duration;

// use futures::{SinkExt as _, StreamExt};
// use tokio_serial::{SerialPort as _, SerialStream};
// use tokio_util::codec::Decoder as _;

// use crate::serial::codec::SerialCodec;
use robotarm_protocol::{SerialCommand, SerialLogMessage};
