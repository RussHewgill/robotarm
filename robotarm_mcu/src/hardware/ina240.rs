use defmt::{debug, error, info, warn};

use embassy_rp::{gpio::Output, spi::Instance};
use embedded_hal::spi::{SpiBus, SpiDevice};

use crate::hardware::current_sensor::CurrentSensor;

/// using a ADC122S051 ADC over SPI
pub struct INA240<T: Instance + 'static> {
    // pub struct INA240 {
    spi: embassy_embedded_hal::shared_bus::blocking::spi::SpiDeviceWithConfig<
        'static,
        embassy_sync::blocking_mutex::raw::NoopRawMutex,
        embassy_rp::spi::Spi<'static, T, embassy_rp::spi::Blocking>,
        Output<'static>,
    >,

    // spi: embassy_rp::spi::Spi<'static, embassy_rp::peripherals::SPI0, embassy_rp::spi::Blocking>,
    // cs: Output<'static>,
    prev_phase_currents: Option<crate::simplefoc::types::PhaseCurrents>,
    prev_foc_currents: Option<crate::simplefoc::types::DQCurrents>,

    offset: u16,
    prev_raw: (f32, f32),
}

impl<T: embassy_rp::spi::Instance + 'static> INA240<T> {
    // impl INA240 {
    pub fn new(
        mut spi: embassy_embedded_hal::shared_bus::blocking::spi::SpiDeviceWithConfig<
            'static,
            embassy_sync::blocking_mutex::raw::NoopRawMutex,
            embassy_rp::spi::Spi<'static, T, embassy_rp::spi::Blocking>,
            Output<'static>,
        >,
        // mut spi: embassy_rp::spi::Spi<
        //     'static,
        //     embassy_rp::peripherals::SPI0,
        //     embassy_rp::spi::Blocking,
        // >,
        // cs: Output<'static>,
    ) -> Self {
        use embassy_embedded_hal::SetConfig;

        let mut config = embassy_rp::spi::Config::default();
        // config.frequency = 4_000_000;
        config.frequency = 8_000_000;

        config.polarity = embassy_rp::spi::Polarity::IdleHigh;
        config.phase = embassy_rp::spi::Phase::CaptureOnSecondTransition;

        spi.set_config(config);

        Self {
            spi,
            // cs,
            prev_phase_currents: None,
            prev_foc_currents: None,
            offset: 2048,
            prev_raw: (0.0, 0.0),
        }
    }

    pub fn find_offset(&mut self) {
        let mut avg_a = 0i32;
        let mut avg_b = 0i32;

        let n = 100;
        for i in 0..n {
            let (a, b) = self.read_raw();
            avg_a += a as i32;
            avg_b += b as i32;

            embassy_time::block_for(embassy_time::Duration::from_millis(3));
        }

        avg_a /= n;
        avg_b /= n;

        self.offset = ((avg_a + avg_b) / 2) as u16;

        debug!("Setting current sensor offset: {}", self.offset);
    }

    fn read_raw(&mut self) -> (u16, u16) {
        let (addr0, addr1) = (0x00 << 3, 0x01 << 3);

        let mut buf0 = [0u8; 2];
        // self.cs.set_low();
        if let Err(e) = self.spi.transfer(&mut buf0, &[addr1, 0x00]) {
            error!("Failed to transfer SPI");
        }
        // self.cs.set_high();

        // debug!("bits: {:08b} {:08b}", buf0[0], buf0[1]);
        // let raw0 = u16::from_be_bytes(buf0) & 0x0FFF;
        // debug!("bits: {:08b} {:08b}, raw: {}", buf0[0], buf0[1], raw0);

        let mut buf1 = [0u8; 2];
        // self.cs.set_low();
        if let Err(e) = self.spi.transfer(&mut buf1, &[addr0, 0x00]) {
            error!("Failed to transfer SPI");
        }
        // self.cs.set_high();

        // range: 0-4096, 2048 = 0
        let voltage0 = u16::from_be_bytes(buf0) & 0x0FFF;
        let voltage1 = u16::from_be_bytes(buf1) & 0x0FFF;

        (voltage0, voltage1)
    }

    /// first read always returns IN1
    pub fn read_currents(&mut self) -> (f32, f32) {
        let (voltage0, voltage1) = self.read_raw();

        // let offset = 2048.0;

        // debug!("Raw voltages: {}, {}", voltage0, voltage1);

        let current0 = self.raw_to_amps(voltage0 as f32, self.offset as f32);
        let current1 = self.raw_to_amps(voltage1 as f32, self.offset as f32);

        // debug!("Current0: {}", current0);
        // debug!("Current1: {}", current1);

        // let current0 = -current0;
        // let current1 = -current1;

        self.prev_raw = (current0, current1);

        (current0, current1)
    }

    fn raw_to_amps(&self, raw: f32, offset: f32) -> f32 {
        const GAIN: f32 = 50.0; // 50 V/V
        const RESISTANCE: f32 = 0.025; // 25 mOhm

        const VREF: f32 = 3.3;
        // (raw - offset) / (vref / (4096. * resistance * gain))

        const AMPS_PER_BIT: f32 = VREF / (4096. * RESISTANCE * GAIN);

        (raw - offset) * AMPS_PER_BIT
    }
}

impl<T: embassy_rp::spi::Instance + 'static> CurrentSensor for INA240<T> {
    // impl CurrentSensor for INA240 {
    type Error = ();

    fn driver_align(
        &mut self,
        _voltage: f32,
        _modulation_centered: bool,
    ) -> Result<(), Self::Error> {
        Ok(())
    }

    fn init(&mut self) -> Result<(), Self::Error> {
        // self.calibrate();
        warn!("TODO: Implement INA240 initialization");
        Ok(())
        // unimplemented!()
    }

    fn prev_phase_currents(&self) -> Option<crate::simplefoc::types::PhaseCurrents> {
        self.prev_phase_currents
    }

    fn prev_foc_currents(&self) -> Option<crate::simplefoc::types::DQCurrents> {
        self.prev_foc_currents
    }

    fn set_prev_foc_currents(&mut self, currents: crate::simplefoc::types::DQCurrents) {
        self.prev_foc_currents = Some(currents);
    }

    fn prev_raw_currents(&self) -> (f32, f32) {
        (self.prev_raw.0 as f32, self.prev_raw.1 as f32)
    }

    /// A, C hardcoded by PCB layout
    fn get_phase_currents(
        &mut self,
    ) -> Result<crate::simplefoc::types::PhaseCurrents, Self::Error> {
        // let (a, c) = self.read_currents();
        let (c, a) = self.read_currents();

        let currents = crate::simplefoc::types::PhaseCurrents { a, b: 0.0, c };
        // let currents = crate::simplefoc::types::PhaseCurrents { a, b: c, c: 0.0 };

        self.prev_phase_currents = Some(currents);

        Ok(currents)
    }
}
