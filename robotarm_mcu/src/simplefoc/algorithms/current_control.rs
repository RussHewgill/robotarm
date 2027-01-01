use defmt::{debug, error, info, trace, warn};
use embassy_time::{Duration, block_for};

use crate::{
    hardware::{current_sensor::CurrentSensor, encoder_sensor::EncoderSensor},
    simplefoc::foc_types::SimpleFOC,
};

impl<'a, ENCODER: EncoderSensor, CURRENT: CurrentSensor> SimpleFOC<'a, ENCODER, CURRENT> {
    /// FOCMotor::tuneCurrentController
    pub async fn tune_current_control(&mut self) {
        unimplemented!()
    }

    /// CurrentSense::alignBLDCDriver
    ///
    /// 1. find which pin corresponds to which phase of the motor
    /// 2. if the currents measured have good polarity
    //      when we apply a voltage to a phase A of the driver what we expect to measure is the current I on the phase A
    //      and -I/2 on the phase B and I/2 on the phase C
    pub async fn align_current_sensor(&mut self, voltage: f32, modulation_centered: bool) {
        unimplemented!()
    }
}

pub async fn align_current_sensor(
    driver: &mut crate::simplefoc::pwm_driver::PWMDriver<'_>,
    encoder: &mut crate::hardware::ina240::INA240<embassy_rp::peripherals::SPI0>,
    // encoder: &mut crate::hardware::ina240::INA240,
    voltage: f32,
    modulation_centered: bool,
) {
    debug!("Starting current sensor alignment");

    driver.enable();

    // set phase A active and phases B and C down
    // 300 ms of ramping
    for i in 0..100 {
        // driver.set_duty_cycles_f32(voltage / 100.0 * (i as f32), 0., 0.);
        driver.set_duty_cycles_f32(0., 0., voltage / 100.0 * (i as f32));
        block_for(Duration::from_millis(3));
    }

    block_for(Duration::from_millis(3));
    let c_a = encoder.get_average_currents().unwrap();
    driver.set_duty_cycles_f32(0., 0., 0.);

    debug!("Current sensor alignment: c_a = {:?}", c_a);

    let threshold = 0.01;
    if c_a.a.abs() < threshold && c_a.b.abs() < threshold && c_a.c.abs() < threshold {
        error!("Current sensor alignment failed: all currents are near zero");
    }

    driver.disable();

    debug!("Done current sensor alignment");
    //
}
