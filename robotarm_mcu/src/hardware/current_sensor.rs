use defmt::{debug, error, info, trace, warn};

use micromath::F32Ext;

use crate::simplefoc::types::{_1_SQRT3, _2_SQRT3, ABCurrents, DQCurrents, PhaseCurrents};

pub trait CurrentSensor {
    type Error: core::fmt::Debug;

    fn driver_align(&mut self, voltage: f32, modulation_centered: bool) -> Result<(), Self::Error>;

    fn init(&mut self) -> Result<(), Self::Error>;

    fn prev_phase_currents(&self) -> Option<PhaseCurrents>;
    fn prev_foc_currents(&self) -> Option<DQCurrents>;
    fn set_prev_foc_currents(&mut self, currents: DQCurrents);

    fn prev_raw_currents(&self) -> (f32, f32);

    fn get_foc_currents(&mut self, electrical_angle: f32) -> Result<DQCurrents, Self::Error> {
        // let currents = self.get_phase_currents().await?;
        let currents = self.get_phase_currents()?;

        // let currents = PhaseCurrents { a: 0.0, b: 0.0 };

        let ab_currents = self.get_ab_currents(currents);

        let dq_currents = self.get_dq_currents(ab_currents, electrical_angle);

        // let dq_currents = DQCurrents { d: 1.0, q: 0.5 };
        // let dq_currents = DQCurrents { d: currents.};
        // let dq_currents = DQCurrents {
        //     d: ab_currents.alpha,
        //     q: ab_currents.beta,
        // };

        self.set_prev_foc_currents(dq_currents);

        Ok(dq_currents)
    }

    fn get_dc_current(&mut self, electrical_angle: f32) -> Result<f32, Self::Error> {
        // let currents = self.get_phase_currents().await?;
        let currents = self.get_phase_currents()?;

        // let ab_currents = self.get_ab_currents(currents).await;
        let ab_currents = self.get_ab_currents(currents);

        // let st = libm::sinf(electrical_angle);
        // let ct = libm::cosf(electrical_angle);
        let (st, ct) = crate::TRIG_TABLE.sin_cos(electrical_angle);

        // (ABcurrent.beta*ct - ABcurrent.alpha*st) > 0 ? 1 : -1;
        let sign = if ab_currents.beta * ct - ab_currents.alpha * st > 0.0 {
            1.0
        } else {
            -1.0
        };

        Ok(sign
            * (ab_currents.alpha * ab_currents.alpha + ab_currents.beta * ab_currents.beta).sqrt())
    }

    fn get_phase_currents(&mut self) -> Result<PhaseCurrents, Self::Error>;

    fn get_ab_currents(&mut self, current: PhaseCurrents) -> ABCurrents {
        // calculate clarke transform

        // let alpha;
        // let beta;

        // match current {
        //     PhaseCurrents::Three { a, b, c } => {
        //         unimplemented!()
        //     }
        //     PhaseCurrents::Two { a, b } => {
        //         alpha = a;
        //         beta = _1_SQRT3 * a + _2_SQRT3 * b;
        //     }
        // }

        if current.c == 0.0 {
            let alpha = current.a;
            let beta = _1_SQRT3 * current.a + _2_SQRT3 * current.b;
            ABCurrents { alpha, beta }
        } else if current.a == 0.0 {
            let a = -current.c - current.b;
            let alpha = a;
            let beta = _1_SQRT3 * a + _2_SQRT3 * current.b;
            ABCurrents { alpha, beta }
        } else if current.b == 0.0 {
            let b = -current.a - current.c;
            let alpha = current.a;
            let beta = _1_SQRT3 * current.a + _2_SQRT3 * b;
            ABCurrents { alpha, beta }
        } else {
            // signal filtering using identity a + b + c = 0. Assumes measurement error is normally distributed.
            let mid = (1. / 3.) * (current.a + current.b + current.c);
            let a = current.a - mid;
            let b = current.b - mid;
            let alpha = a;
            let beta = _1_SQRT3 * a + _2_SQRT3 * b;
            ABCurrents { alpha, beta }
        }
    }

    fn get_dq_currents(&mut self, ab_current: ABCurrents, electrical_angle: f32) -> DQCurrents {
        // calculate park transform
        // let st = libm::sinf(electrical_angle);
        // let ct = libm::cosf(electrical_angle);
        let (st, ct) = crate::TRIG_TABLE.sin_cos(electrical_angle);
        DQCurrents {
            d: ab_current.alpha * ct + ab_current.beta * st,
            q: ab_current.beta * ct - ab_current.alpha * st,
        }
    }

    fn get_average_currents(&mut self) -> Result<PhaseCurrents, Self::Error> {
        let mut a = 0.0;
        // let mut b = 0.0;
        let mut c = 0.0;

        for i in 0..100 {
            let currents = self.get_phase_currents()?;

            a = a * 0.6 + 0.4 * currents.a;
            // b = b * 0.6 + 0.4 * currents.b;
            c = c * 0.6 + 0.4 * currents.c;
            // a += currents.a;
            // b += currents.b;
            // c += currents.c;

            embassy_time::block_for(embassy_time::Duration::from_millis(3));
        }

        // a /= 100.0;
        // b /= 100.0;
        // c /= 100.0;

        let b = -a - c;

        Ok(PhaseCurrents { a, b, c })
    }

    // async fn update(&mut self, ts_us: u64) -> Result<(), Self::Error>;
}

impl CurrentSensor for () {
    type Error = ();

    fn init(&mut self) -> Result<(), Self::Error> {
        unimplemented!()
    }

    fn prev_foc_currents(&self) -> Option<DQCurrents> {
        unimplemented!()
    }
    fn set_prev_foc_currents(&mut self, currents: DQCurrents) {
        unimplemented!()
    }
    fn prev_raw_currents(&self) -> (f32, f32) {
        unimplemented!()
    }
    fn prev_phase_currents(&self) -> Option<PhaseCurrents> {
        unimplemented!()
    }

    fn driver_align(&mut self, voltage: f32, modulation_centered: bool) -> Result<(), Self::Error> {
        unimplemented!()
    }

    fn get_phase_currents(&mut self) -> Result<PhaseCurrents, Self::Error> {
        unimplemented!()
    }
}
