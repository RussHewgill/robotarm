use defmt::{debug, error, info};

use embassy_rp::{Peri, pio::PioPin};
use embassy_time::Timer;
use smart_leds::RGB8;

use crate::{
    hardware::{current_sensor::CurrentSensor, encoder_sensor::EncoderSensor, rgb_led},
    simplefoc::foc_types::SimpleFOC,
};

mod colors {
    use smart_leds::RGB8;

    // const MULT: f64 = 0.4;
    const MULT: f64 = 0.2;

    pub const OFF: RGB8 = RGB8 { r: 0, g: 0, b: 0 };
    pub const RED: RGB8 = RGB8 {
        r: (255.0 * MULT) as u8,
        g: 0,
        b: 0,
    };
    // pub const ORANGE: RGB8 = RGB8 {
    //     r: 102,
    //     g: 15,
    //     b: 0,
    // };
    pub const YELLOW: RGB8 = RGB8 {
        r: (255.0 * MULT) as u8,
        g: (255.0 * MULT) as u8,
        b: 0,
    };
    // pub const LIME: RGB8 = RGB8 {
    //     r: 46,
    //     g: 102,
    //     b: 0,
    // };
    pub const GREEN: RGB8 = RGB8 {
        r: 0,
        g: (255.0 * MULT) as u8,
        b: 0,
    };
    pub const CYAN: RGB8 = RGB8 {
        r: 0,
        g: (255.0 * MULT) as u8,
        b: (255.0 * MULT) as u8,
    };
    pub const BLUE: RGB8 = RGB8 {
        r: 0,
        g: 0,
        b: (255.0 * MULT) as u8,
    };
    // pub const PURPLE: RGB8 = RGB8 {
    //     r: 40,
    //     g: 0,
    //     b: 102,
    // };
    pub const MAGENTA: RGB8 = RGB8 {
        r: (255.0 * MULT) as u8,
        g: 0,
        b: (255.0 * MULT) as u8,
    };
    pub const WHITE: RGB8 = RGB8 {
        r: (255.0 * MULT) as u8,
        g: (255.0 * MULT) as u8,
        b: (255.0 * MULT) as u8,
    };
}

impl<'a, ENCODER: EncoderSensor, CURRENT: CurrentSensor> SimpleFOC<'a, ENCODER, CURRENT> {
    pub async fn update_leds(&mut self) {
        if let Some(state) = self.status_led_state {
            self.status_leds.set_state(state);

            self.status_led_state = None;
        }
    }

    pub fn set_status(&mut self, state: LEDState) {
        if self.status_led_state.is_none() {
            self.status_led_state = Some(state);
        } else {
            self.status_led_state = Some(self.status_led_state.unwrap().update(state));
        }
    }
}

pub const NUM_LEDS: usize = 2;

#[derive(defmt::Format, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub enum LEDState {
    Off,
    NominalEnabled,
    Disabled,
    Warning,
    Error,
    Panic,
}

impl LEDState {
    /// Higher priority states take priority
    pub fn update(&self, new_state: LEDState) -> LEDState {
        if (*self as u8) < (new_state as u8) {
            new_state
        } else {
            *self
        }
    }

    fn to_color(&self) -> smart_leds::RGB8 {
        match self {
            LEDState::Off => colors::OFF,
            LEDState::NominalEnabled => colors::GREEN,
            LEDState::Disabled => colors::BLUE,
            LEDState::Warning => colors::MAGENTA,
            LEDState::Error => colors::YELLOW,
            LEDState::Panic => colors::RED,
        }
        // colors::OFF
    }
}

pub struct StatusLEDs {
    sm: embassy_rp::pio::StateMachine<'static, embassy_rp::peripherals::PIO0, 0>,
    // pin_pwr: embassy_rp::gpio::Output<'static>,
    // num_leds: usize,
}

impl StatusLEDs {
    pub fn new(
        pio: Peri<'static, embassy_rp::peripherals::PIO0>,
        // pin: Peri<'static, embassy_rp::peripherals::PIN_22>,
        pin: Peri<'static, embassy_rp::peripherals::PIN_16>,
        // num_leds: usize,
        // pin_pwr: Peri<'static, embassy_rp::peripherals::PIN_23>,
    ) -> Self {
        // 10 cycles/bit @ 8 MHz = 1.25 us/bit (800 kbps).
        // High times: 0-bit = 2 cycles (250 ns), 1-bit = 5 cycles (625 ns) — centered on SK6812 specs.
        let prg = embassy_rp::pio::program::pio_asm!(
            ".side_set 1",
            ".wrap_target",
            "bitloop:",
            "    out x, 1       side 0 [4]", // stalls here with pin LOW when FIFO empty (reset/latch)
            "    jmp !x do_zero side 1 [1]",
            "    jmp bitloop    side 1 [2]",
            "do_zero:",
            "    nop            side 0 [2]",
            ".wrap",
        );

        let embassy_rp::pio::Pio {
            mut common,
            mut sm0,
            ..
        } = embassy_rp::pio::Pio::new(pio, crate::Irqs);
        let out_pin = common.make_pio_pin(pin);
        sm0.set_pin_dirs(embassy_rp::pio::Direction::Out, &[&out_pin]);

        let mut cfg = embassy_rp::pio::Config::default();
        cfg.use_program(&common.load_program(&prg.program), &[&out_pin]);

        // Divide in kHz so clk_sys_freq() / 1000 fits safely inside U24F8
        let bit_freq_khz = fixed::types::U24F8::from_num(800u32 * 10);
        let clk_khz = fixed::types::U24F8::from_num(embassy_rp::clocks::clk_sys_freq() / 1000);
        cfg.clock_divider = clk_khz / bit_freq_khz;

        cfg.fifo_join = embassy_rp::pio::FifoJoin::TxOnly;
        cfg.shift_out = embassy_rp::pio::ShiftConfig {
            auto_fill: true,
            threshold: 24,
            direction: embassy_rp::pio::ShiftDirection::Left,
        };

        sm0.set_config(&cfg);
        sm0.set_enable(true);

        // let pin_pwr = embassy_rp::gpio::Output::new(pin_pwr, embassy_rp::gpio::Level::High);

        // Self { sm: sm0, pin_pwr }
        Self { sm: sm0 }
    }

    // #[inline(never)]
    // #[inline(always)]
    pub fn set_color0(&mut self, color: smart_leds::RGB8) {
        // debug!("Setting color: {:?}", (color[0].r, color[0].g, color[0].b));
        // for c in color {
        //     self._set_color(c);
        // }
        self._set_color0(color);
    }

    fn _set_color0(&mut self, color: smart_leds::RGB8) {
        let grb: u32 =
            ((color.g as u32) << 24) | ((color.r as u32) << 16) | ((color.b as u32) << 8);

        self.sm.tx().try_push(grb);
    }

    pub fn disable(&mut self) {
        for _ in 0..NUM_LEDS {
            self.sm.tx().try_push(0);
        }
    }

    pub fn set_colors(&mut self, colors: &[smart_leds::RGB8]) {
        for i in 0..NUM_LEDS {
            if i < colors.len() {
                self._set_color0(colors[i]);
            }
        }
    }

    // pub fn set_color_raw(&mut self, )

    // #[inline(never)]
    // #[inline(always)]
    pub fn set_state(&mut self, state: LEDState) {
        // self.set_color([state.to_color(), colors::YELLOW]);
        self.set_color0(state.to_color());
    }
}
