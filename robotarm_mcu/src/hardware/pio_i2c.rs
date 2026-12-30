use defmt::{debug, error, info, warn};

use core::future::Future;
use core::pin::pin;
use core::task::Poll;

use embassy_futures::poll_once;
use embassy_futures::select::{Either, select};
use embassy_rp::Peri;
use embassy_rp::dma;
use embassy_rp::gpio::{Level, Pull};
use embassy_rp::pio::program::pio_asm;
use embassy_rp::pio::{
    Common, Config, Direction, Instance, Irq, LoadedProgram, Pin, PioPin, ShiftConfig,
    ShiftDirection, StateMachine,
};
use embassy_rp::pio_programs::clock_divider::calculate_pio_clock_divider;
use embassy_time::{Duration, Instant, Timer, block_for, with_timeout};
use embedded_hal::i2c::{ErrorKind, ErrorType, NoAcknowledgeSource, Operation};

/// PIO cycles per SCL period, fixed by the delays in the PIO program.
const CYCLES_PER_BIT: u32 = 16;
/// Slack for clock stretching, on top of twice the nominal transfer time.
const STRETCH_ALLOWANCE: Duration = Duration::from_millis(25);
/// The byte count travels in a 27-bit field.
const MAX_TRANSFER: usize = 1 << 27;

#[derive(Debug, Clone, Copy, PartialEq, Eq, defmt::Format)]
pub enum Error {
    /// Nobody acknowledged the address.
    AddressNack,
    /// The target refused a data byte.
    DataNack,
    /// The bus did not finish in time (SCL stuck low, or missing pull-ups).
    Timeout,
    /// A zero-length read (I2C cannot express it) or more than 2^27 - 1 bytes.
    InvalidLength,
}

impl embedded_hal::i2c::Error for Error {
    fn kind(&self) -> ErrorKind {
        match self {
            Error::AddressNack => ErrorKind::NoAcknowledge(NoAcknowledgeSource::Address),
            Error::DataNack => ErrorKind::NoAcknowledge(NoAcknowledgeSource::Data),
            Error::Timeout | Error::InvalidLength => ErrorKind::Other,
        }
    }
}

/// How to pass the time. Transfers are the same code either way, but embassy's
/// `Timer` panics when polled outside its executor, so blocking calls avoid it.
#[derive(Clone, Copy)]
enum Mode {
    Async,
    Blocking,
}

impl Mode {
    async fn delay(self, duration: Duration) {
        match self {
            Mode::Async => Timer::after(duration).await,
            Mode::Blocking => block_for(duration),
        }
    }
}

/// Busy-poll a future to completion, or return `None` at the time limit.
///
/// The PIO and DMA futures check the hardware on every poll, so this does not
/// depend on wakeups.
fn block_with_timeout<F: Future>(limit: Duration, future: F) -> Option<F::Output> {
    let deadline = Instant::now() + limit;
    let mut future = pin!(future);
    loop {
        if let Poll::Ready(output) = poll_once(future.as_mut()) {
            return Some(output);
        }
        if Instant::now() >= deadline {
            return None;
        }
    }
}

#[derive(Clone, Copy)]
struct Routines {
    start: u8,
    stop: u8,
    read: u8,
    data_nak: u8,
}

/// The loaded PIO program. It contains the SCL pin number, so it serves one bus.
struct I2cProgram<'d, PIO: Instance> {
    loaded: LoadedProgram<'d, PIO>,
    routines: Routines,
}

impl<'d, PIO: Instance> I2cProgram<'d, PIO> {
    fn load(common: &mut Common<'d, PIO>, scl: &Pin<'d, PIO>) -> Self {
        // Open drain: the output *value* is always 0 and only the pin
        // *direction* changes. pindir 1 = pull low, pindir 0 = release.
        //
        // Command word: [31:5] byte count - 1, [4:0] routine address.
        // `start` is followed in the FIFO by the bytes to write, address first.
        let mut prg = pio_asm!(
            r#"
            .side_set 1 opt pindirs     ; side-set drives SCL

            ; Must come first: `set_config` jumps to the first instruction, which
            ; is how the driver restarts a halted state machine.
            public stop:
                set pindirs, 1          [7]     ; SDA low while SCL is low
                wait 1 gpio 0   side 0  [7]     ; release SCL
                set pindirs, 0          [7]     ; SDA rises while SCL is high
                push block                      ; tell the CPU we are done

            .wrap_target
            idle:
                pull block                      ; SCL and SDA keep their state here
                out x, 27                       ; bytes - 1
                out pc, 5                       ; jump to the routine

            public start:                       ; (repeated) start, then write
                mov y, x                [7]     ; y == x until the address is ACKed
                wait 1 gpio 0   side 0  [7]     ; release SCL, wait until it is high
                set pindirs, 1          [7]     ; SDA falls while SCL is high
            wbyte:
                pull block      side 1          ; SCL low; next byte, from DMA
                mov osr, ~osr                   ; a 0 bit means "pull low"
            wbit:
                out pindirs, 1          [6]     ; SCL is low: change SDA
                wait 1 gpio 0   side 0  [5]     ; SCL high, honours stretching
                jmp !osre, wbit side 1  [1]     ; 8 bits (pull threshold)
                set pindirs, 0          [6]     ; release SDA for the ACK
                wait 1 gpio 0   side 0  [2]
                jmp pin, nak            [2]     ; SDA high = not acknowledged
                jmp x--, wbyte  side 1
            .wrap

            nak:                                ; tell the CPU, then halt so that bytes
                irq 0 rel       side 1          ; still in the FIFO are not run as commands
            public data_nak:                    ; where it halts says what was refused
                jmp x!=y, data_nak
            address_nak:
                jmp address_nak

            public read:
                set y, 7
            rbit:
                set pindirs, 0          [6]     ; SDA belongs to the target
                wait 1 gpio 0   side 0  [2]
                in pins, 1              [2]     ; autopush after 8 bits, to DMA
                jmp y--, rbit   side 1  [1]
                jmp !x, ack                [6]  ; last byte: leave SDA high (NACK)
                set pindirs, 1          [1]     ; otherwise ACK
            ack:
                wait 1 gpio 0   side 0  [5]
                jmp x--, read   side 1
                jmp idle
            "#
        );
        // Point every `wait 1 gpio 0` at the real SCL pin.
        const WAIT_GPIO: u16 = 0x2080;
        const IGNORE_DELAY_AND_SIDE_SET: u16 = 0xe0ff;
        for instr in prg.program.code.iter_mut() {
            if *instr & IGNORE_DELAY_AND_SIDE_SET == WAIT_GPIO {
                *instr |= scl.pin() as u16;
            }
        }
        let loaded = common.load_program(&prg.program);
        // `out pc` takes an absolute address, so add the load offset.
        let addr = |label: i32| loaded.origin + label as u8;
        let routines = Routines {
            start: addr(prg.public_defines.start),
            stop: addr(prg.public_defines.stop),
            read: addr(prg.public_defines.read),
            data_nak: addr(prg.public_defines.data_nak),
        };
        Self { loaded, routines }
    }
}

pub struct PioI2c<'d, PIO: Instance, const SM: usize> {
    engine: Engine<'d, PIO, SM>,
    /// Raised by the state machine when a byte is not acknowledged. Kept apart
    /// from `engine` so both can be awaited at the same time.
    nak: Irq<'d, PIO, SM>,
    /// The bus must be recovered first: this is the first transaction, or the
    /// previous one timed out or its future was dropped.
    dirty: bool,
}

struct Engine<'d, PIO: Instance, const SM: usize> {
    sm: StateMachine<'d, PIO, SM>,
    config: Config<'d, PIO>,
    sda: Pin<'d, PIO>,
    scl: Pin<'d, PIO>,
    tx_dma: dma::Channel<'d>,
    rx_dma: dma::Channel<'d>,
    routines: Routines,
    frequency_hz: u32,
}

impl<'d, PIO: Instance, const SM: usize> PioI2c<'d, PIO, SM> {
    /// SDA and SCL can be any two GPIOs below 32, in either order.
    ///
    /// Panics if the PIO block already holds another program.
    #[allow(clippy::too_many_arguments)]
    pub fn new(
        common: &mut Common<'d, PIO>,
        mut sm: StateMachine<'d, PIO, SM>,
        irq: Irq<'d, PIO, SM>,
        sda: Peri<'d, impl PioPin>,
        scl: Peri<'d, impl PioPin>,
        tx_dma: dma::Channel<'d>,
        rx_dma: dma::Channel<'d>,
        frequency_hz: u32,
    ) -> Self {
        let mut sda = common.make_pio_pin(sda);
        let mut scl = common.make_pio_pin(scl);
        assert!(
            sda.pin() < 32 && scl.pin() < 32,
            "I2C pins must be below GPIO32"
        );
        // Weak (~50k) pulls, a fallback only.
        sda.set_pull(Pull::Up);
        scl.set_pull(Pull::Up);

        let program = I2cProgram::load(common, &scl);
        let mut cfg = Config::default();
        cfg.use_program(&program.loaded, &[&scl]); // side-set pin
        cfg.set_set_pins(&[&sda]);
        cfg.set_out_pins(&[&sda]);
        cfg.set_in_pins(&[&sda]);
        cfg.set_jmp_pin(&sda);
        cfg.clock_divider = calculate_pio_clock_divider(frequency_hz * CYCLES_PER_BIT);
        // MSB first. An 8-bit DMA write is replicated across the whole FIFO
        // word, so the byte is also in the top bits, where `out` takes it from.
        cfg.shift_out = ShiftConfig {
            auto_fill: false,
            threshold: 8,
            direction: ShiftDirection::Left,
        };
        cfg.shift_in = ShiftConfig {
            auto_fill: true,
            threshold: 8,
            direction: ShiftDirection::Left,
        };
        sm.set_config(&cfg);

        sm.set_pin_dirs(Direction::In, &[&sda, &scl]); // released
        sm.set_pins(Level::Low, &[&sda, &scl]); // low whenever driven

        let engine = Engine {
            sm,
            config: cfg,
            sda,
            scl,
            tx_dma,
            rx_dma,
            routines: program.routines,
            frequency_hz,
        };
        Self {
            engine,
            nak: irq,
            // Our own reset may have interrupted a transfer, so start by freeing the
            // bus. This also starts the state machine.
            dirty: true,
        }
    }
}

impl<PIO: Instance, const SM: usize> Engine<'_, PIO, SM> {
    /// Queue a routine, waiting for FIFO space if needed.
    async fn command(&mut self, routine: u8, bytes: usize) {
        let word = ((bytes - 1) as u32) << 5 | routine as u32;
        self.sm.tx().wait_push(word).await;
    }

    /// Run all operations and the final stop. Never returns after a NACK,
    /// because the state machine halts: race this against `nak`.
    async fn transfer(&mut self, address: u8, ops: &mut [Operation<'_>]) {
        for group in ops.chunk_by_mut(|a, b| is_read(a) == is_read(b)) {
            let read = is_read(&group[0]);
            let len = group_len(group);

            // The address byte is written by the CPU, the data by DMA.
            self.command(self.routines.start, if read { 1 } else { 1 + len })
                .await;
            let address_byte = (address as u32) << 1 | read as u32;
            self.sm.tx().wait_push(address_byte << 24).await;
            if read {
                self.command(self.routines.read, len).await;
            }

            for op in group {
                match op {
                    Operation::Read(buf) if !buf.is_empty() => {
                        self.sm.rx().dma_pull(&mut self.rx_dma, buf, false).await
                    }
                    Operation::Write(buf) if !buf.is_empty() => {
                        self.sm.tx().dma_push(&mut self.tx_dma, buf, false).await
                    }
                    _ => {}
                }
            }
        }
        self.finish().await;
    }

    /// Send a stop and wait until it is on the bus.
    async fn finish(&mut self) {
        self.command(self.routines.stop, 1).await;
        self.sm.rx().wait_pull().await;
    }

    /// The state machine has halted with SCL low after a NACK: find out which
    /// byte was refused, then stop.
    async fn handle_nak(&mut self, mode: Mode) -> Error {
        // The interrupt fires just before the halt; allow one SCL period.
        let period = Duration::from_micros(1 + 1_000_000 / self.frequency_hz as u64);
        mode.delay(period).await;
        let error = if self.sm.get_addr() == self.routines.data_nak {
            Error::DataNack
        } else {
            Error::AddressNack
        };
        self.restart_with_stop().await;
        error
    }

    /// Restart the state machine at `stop`, dropping anything queued. The pins
    /// keep their state until then.
    async fn restart_with_stop(&mut self) {
        self.sm.set_enable(false);
        self.sm.restart();
        self.sm.set_config(&self.config); // jumps to the first instruction
        self.sm.clear_fifos();
        self.sm.set_enable(true);
        self.sm.rx().wait_pull().await;
    }

    /// Free the bus, whatever a target was doing.
    ///
    /// Attempts a stop on each of ten clocks. A target can hold SDA low for at
    /// most eight in a row, so at least one attempt gets through.
    async fn recover(&mut self, mode: Mode) {
        const PULL_LOW: Direction = Direction::Out;
        const RELEASE: Direction = Direction::In;
        const STEP: Duration = Duration::from_micros(5);

        self.sm.set_enable(false);
        self.sm.restart();
        for _ in 0..9 {
            self.sm.set_pin_dirs(PULL_LOW, &[&self.scl]);
            mode.delay(STEP).await;
            self.sm.set_pin_dirs(PULL_LOW, &[&self.sda]);
            mode.delay(STEP).await;
            self.sm.set_pin_dirs(RELEASE, &[&self.scl]);
            mode.delay(STEP).await;
            self.sm.set_pin_dirs(RELEASE, &[&self.sda]);
            mode.delay(STEP).await;
        }
        self.sm.set_pin_dirs(PULL_LOW, &[&self.scl]);
        mode.delay(STEP).await;
        self.restart_with_stop().await; // the tenth
    }

    fn time_limit(&self, ops: &[Operation<'_>]) -> Duration {
        // One address byte per operation is an upper bound.
        let bytes = (group_len(ops) + ops.len()) as u64;
        let nominal_us = bytes * 9 * 1_000_000 / self.frequency_hz as u64;
        Duration::from_micros(2 * nominal_us) + STRETCH_ALLOWANCE
    }
}

fn is_read(op: &Operation<'_>) -> bool {
    matches!(op, Operation::Read(_))
}

fn group_len(ops: &[Operation<'_>]) -> usize {
    ops.iter()
        .map(|op| match op {
            Operation::Read(buf) => buf.len(),
            Operation::Write(buf) => buf.len(),
        })
        .sum()
}

/// Adjacent operations of the same kind form one transfer on the bus, so the
/// length limits apply to each such group.
fn validate(ops: &[Operation<'_>]) -> Result<(), Error> {
    for group in ops.chunk_by(|a, b| is_read(a) == is_read(b)) {
        let len = group_len(group);
        if len >= MAX_TRANSFER || (len == 0 && is_read(&group[0])) {
            return Err(Error::InvalidLength);
        }
    }
    Ok(())
}

impl<PIO: Instance, const SM: usize> ErrorType for PioI2c<'_, PIO, SM> {
    type Error = Error;
}

impl<PIO: Instance, const SM: usize> PioI2c<'_, PIO, SM> {
    /// Run a validated transaction. If this is dropped before it completes,
    /// `dirty` stays set and the next transaction recovers the bus.
    async fn run(
        &mut self,
        address: u8,
        ops: &mut [Operation<'_>],
        mode: Mode,
    ) -> Result<(), Error> {
        let recover = core::mem::replace(&mut self.dirty, true);
        if recover {
            self.engine.recover(mode).await;
            let _ = poll_once(self.nak.wait()); // clear a stale NACK flag
        }
        let result = match select(self.nak.wait(), self.engine.transfer(address, ops)).await {
            Either::First(()) => Err(self.engine.handle_nak(mode).await),
            Either::Second(()) => Ok(()),
        };
        self.dirty = false;
        result
    }

    /// Blocking version of `transaction`.
    pub fn blocking_transaction(
        &mut self,
        address: u8,
        ops: &mut [Operation<'_>],
    ) -> Result<(), Error> {
        if ops.is_empty() {
            return Ok(());
        }
        validate(ops)?;
        let limit = self.engine.time_limit(ops);
        block_with_timeout(limit, self.run(address, ops, Mode::Blocking))
            .unwrap_or(Err(Error::Timeout))
    }

    /// Blocking version of `read`.
    pub fn blocking_read(&mut self, address: u8, read: &mut [u8]) -> Result<(), Error> {
        self.blocking_transaction(address, &mut [Operation::Read(read)])
    }

    /// Blocking version of `write`.
    pub fn blocking_write(&mut self, address: u8, write: &[u8]) -> Result<(), Error> {
        self.blocking_transaction(address, &mut [Operation::Write(write)])
    }

    /// Blocking version of `write_read`.
    pub fn blocking_write_read(
        &mut self,
        address: u8,
        write: &[u8],
        read: &mut [u8],
    ) -> Result<(), Error> {
        self.blocking_transaction(
            address,
            &mut [Operation::Write(write), Operation::Read(read)],
        )
    }
}

/// `read`, `write` and `write_read` are provided by the trait.
impl<PIO: Instance, const SM: usize> embedded_hal_async::i2c::I2c for PioI2c<'_, PIO, SM> {
    async fn transaction(&mut self, address: u8, ops: &mut [Operation<'_>]) -> Result<(), Error> {
        if ops.is_empty() {
            return Ok(());
        }
        validate(ops)?;
        let limit = self.engine.time_limit(ops);
        with_timeout(limit, self.run(address, ops, Mode::Async))
            .await
            .unwrap_or(Err(Error::Timeout))
    }
}

/// `read`, `write` and `write_read` are provided by the trait.
impl<PIO: Instance, const SM: usize> embedded_hal::i2c::I2c for PioI2c<'_, PIO, SM> {
    fn transaction(&mut self, address: u8, ops: &mut [Operation<'_>]) -> Result<(), Error> {
        self.blocking_transaction(address, ops)
    }
}
