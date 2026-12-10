use defmt::{debug, error, info, warn};

use embassy_rp::{gpio::Output, spi::Instance};
use embedded_hal::spi::SpiDevice;

use crate::hardware::current_sensor::CurrentSensor;

/// using a ADC122S051 ADC over SPI
pub struct INA240<T: Instance + 'static> {
    spi: embassy_embedded_hal::shared_bus::blocking::spi::SpiDeviceWithConfig<
        'static,
        embassy_sync::blocking_mutex::raw::NoopRawMutex,
        embassy_rp::spi::Spi<'static, T, embassy_rp::spi::Blocking>,
        Output<'static>,
    >,

    prev_phase_currents: Option<crate::simplefoc::types::PhaseCurrents>,
    prev_foc_currents: Option<crate::simplefoc::types::DQCurrents>,

    prev_raw: (f32, f32),
}

impl<T: embassy_rp::spi::Instance + 'static> INA240<T> {
    pub fn new(
        mut spi: embassy_embedded_hal::shared_bus::blocking::spi::SpiDeviceWithConfig<
            'static,
            embassy_sync::blocking_mutex::raw::NoopRawMutex,
            embassy_rp::spi::Spi<'static, T, embassy_rp::spi::Blocking>,
            Output<'static>,
        >,
    ) -> Self {
        use embassy_embedded_hal::SetConfig;

        let mut config = embassy_rp::spi::Config::default();
        config.frequency = 4_000_000;

        config.polarity = embassy_rp::spi::Polarity::IdleHigh;
        config.phase = embassy_rp::spi::Phase::CaptureOnSecondTransition;

        spi.set_config(config);

        Self {
            spi,
            prev_phase_currents: None,
            prev_foc_currents: None,
            prev_raw: (0.0, 0.0),
        }
    }

    /// first read always returns IN1
    pub fn read_currents(&mut self) {
        let (addr0, addr1) = (0x00 << 3, 0x01 << 3);

        // let mut buf0 = [0u8; 2];
        // if let Err(e) = self.spi.transfer(&mut buf0, &[addr1, 0x00]) {
        //     error!("Failed to transfer SPI");
        // }

        let mut buf0 = [0u8; 2];
        if let Err(e) = self.spi.transfer(&mut buf0, &[addr0, 0x00]) {
            error!("Failed to transfer SPI");
        }

        // debug!("bits: {:08b} {:08b}", buf0[0], buf0[1]);
        let raw0 = u16::from_be_bytes(buf0) & 0x0FFF;
        debug!("bits: {:08b} {:08b}, raw: {}", buf0[0], buf0[1], raw0);

        // let mut buf1 = [0u8; 2];
        // if let Err(e) = self.spi.transfer(&mut buf1, &[addr0, 0x00]) {
        //     error!("Failed to transfer SPI");
        // }

        // let raw0 = u16::from_be_bytes(buf0) & 0x0FFF;
        // let raw1 = u16::from_be_bytes(buf1) & 0x0FFF;

        // debug!("raw0: {}", raw0);
        // debug!("raw1: {}", raw1);
        // debug!("raw0: {} raw1: {}", raw0, raw1);

        //
    }
}

impl<T: embassy_rp::spi::Instance + 'static> CurrentSensor for INA240<T> {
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
        // Ok(())
        unimplemented!()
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
        self.prev_raw
    }

    fn get_phase_currents(
        &mut self,
    ) -> Result<crate::simplefoc::types::PhaseCurrents, Self::Error> {
        // debug!("Reading currents from INA240");
        // let (a, b) = self.read_voltage().await;

        // let (a, b) = (1.0, 0.0);

        // let currents = crate::simplefoc::types::PhaseCurrents::Two { a, b };
        // let currents = crate::simplefoc::types::PhaseCurrents { a, b };

        // self.prev_phase_currents = Some(currents);

        // Ok(currents)
        unimplemented!()
    }
}
