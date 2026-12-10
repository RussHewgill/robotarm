use defmt::{debug, error, info, warn};

use cortex_m::peripheral::DWT;
use embassy_rp::gpio::{Level, Output};
use smart_leds::RGB8;

use core::{
    panic::PanicInfo,
    ptr::write_volatile,
    sync::atomic::{AtomicBool, Ordering},
};

pub fn hard_fault() -> ! {
    // If `UsageFault` is enabled, we disable that first, since otherwise `udf` will cause that
    // exception instead of `HardFault`.
    #[cfg(not(any(armv6m, armv8m_base)))]
    {
        const SHCSR: *mut u32 = 0xE000ED24usize as _;
        const USGFAULTENA: usize = 18;

        unsafe {
            let mut shcsr = core::ptr::read_volatile(SHCSR);
            shcsr &= !(1 << USGFAULTENA);
            core::ptr::write_volatile(SHCSR, shcsr);
        }
    }

    cortex_m::asm::udf();
}

#[panic_handler]
fn panic(info: &PanicInfo) -> ! {
    static PANICKED: AtomicBool = AtomicBool::new(false);

    cortex_m::interrupt::disable();

    // Guard against infinite recursion, just in case.
    if !PANICKED.load(Ordering::Relaxed) {
        PANICKED.store(true, Ordering::Relaxed);

        // print_defmt(info);
        defmt::error!("{}", defmt::Display2Format(info));
    }

    ws2812_panic_red();

    // TODO: loop, hard fault, or other?
    // hard_fault();
    // loop {}
    loop {
        cortex_m::asm::nop();
    }
}

#[inline(always)]
fn wait_cycles(cycles: u32) {
    let start = cortex_m::peripheral::DWT::cycle_count();
    while cortex_m::peripheral::DWT::cycle_count().wrapping_sub(start) < cycles {}
}

#[inline(never)]
fn send_grb(grb: u32, t0h: u32, t1h: u32, t_bit: u32) {
    const SIO_GPIO_OUT_SET: *mut u32 = 0xD000_0018 as *mut u32;
    const SIO_GPIO_OUT_CLR: *mut u32 = 0xD000_0020 as *mut u32;
    const PIN_22_MASK: u32 = 1 << 22;

    for i in (0..24).rev() {
        let high_cycles = if (grb >> i) & 1 != 0 { t1h } else { t0h };
        let start = DWT::cycle_count();
        unsafe { write_volatile(SIO_GPIO_OUT_SET, PIN_22_MASK) };
        while DWT::cycle_count().wrapping_sub(start) < high_cycles {}
        unsafe { write_volatile(SIO_GPIO_OUT_CLR, PIN_22_MASK) };
        while DWT::cycle_count().wrapping_sub(start) < t_bit {}
    }
}

pub fn ws2812_panic_red() {
    // Prevent interrupts from stretching WS2812 bit timings.
    cortex_m::interrupt::disable();

    // Enable Cortex-M33 DWT cycle counter (1 tick = 1 clk_sys cycle).
    let mut cp = unsafe { cortex_m::Peripherals::steal() };
    cp.DCB.enable_trace();
    cp.DWT.enable_cycle_counter();

    let freq = match embassy_rp::clocks::clk_sys_freq() {
        0 => 150_000_000,
        f => f,
    };

    // let pin = 25;
    // let pin_pwr = 23;
    use embassy_rp::pac;

    let pwr = Output::new(
        unsafe { embassy_rp::peripherals::PIN_23::steal() },
        Level::High,
    );
    let mut data = Output::new(
        unsafe { embassy_rp::peripherals::PIN_22::steal() },
        Level::Low,
    );

    wait_cycles(freq / 100);

    let ns_to_cycles = |ns: u64| -> u32 { ((freq as u64 * ns) / 1_000_000_000) as u32 };
    let t_bit = ns_to_cycles(1250);
    let t0h = ns_to_cycles(250);
    let t1h = ns_to_cycles(750);
    let t_reset = ns_to_cycles(300_000);

    // Choose panic color (R, G, B) — kept at moderate brightness.
    let (r, g, b): (u8, u8, u8) = (64, 0, 0);
    // WS2812 expects 24-bit GRB, MSB first.
    let grb: u32 = ((g as u32) << 16) | ((r as u32) << 8) | (b as u32);

    // loop {
    //     for j in 0..(256 * 5) {
    //         const NUM_LEDS: u16 = 1;
    //         let i = 0;
    //         let color = wheel((((i * 256) as u16 / NUM_LEDS as u16 + j as u16) & 255) as u8);
    //         let (r, g, b) = (color.r, color.g, color.b);
    //         let grb: u32 = ((g as u32) << 16) | ((r as u32) << 8) | (b as u32);

    //         send_grb(grb, t0h, t1h, t_bit);

    //         cortex_m::asm::delay(ns_to_cycles(1_000_000));
    //         //
    //     }
    // }

    send_grb(grb, t0h, t1h, t_bit);
    wait_cycles(t_reset);
    send_grb(grb, t0h, t1h, t_bit);
    wait_cycles(t_reset);

    loop {
        cortex_m::asm::nop();
    }

    //
}

/// Input a value 0 to 255 to get a color value
/// The colours are a transition r - g - b - back to r.
fn wheel(mut wheel_pos: u8) -> RGB8 {
    wheel_pos = 255 - wheel_pos;
    if wheel_pos < 85 {
        return (255 - wheel_pos * 3, 0, wheel_pos * 3).into();
    }
    if wheel_pos < 170 {
        wheel_pos -= 85;
        return (0, wheel_pos * 3, 255 - wheel_pos * 3).into();
    }
    wheel_pos -= 170;
    (wheel_pos * 3, 255 - wheel_pos * 3, 0).into()
}

#[cfg(feature = "nope")]
pub fn ws2812_panic_red() {
    let freq = match embassy_rp::clocks::clk_sys_freq() {
        0 => 150_000_000,
        f => f,
    };

    let pin = 25;
    let pin_pwr = 23;
    use embassy_rp::pac;

    let init_sio_output = |pin: usize| {
        // 1. Force GPIO to SIO mode (FUNCSEL = SIO)
        pac::IO_BANK0.gpio(pin).ctrl().write(|w| {
            w.set_funcsel(pac::io::vals::Gpio0ctrlFuncsel::SIOB_PROC_0 as u8);
        });

        // 2. Clear pad isolation (ISO) and Output Disable (OD)
        pac::PADS_BANK0.gpio(pin).modify(|w| {
            w.set_iso(false);
            w.set_od(false);
        });

        // 3. Enable output driver in SIO
        let bank = pin / 32;
        let mask = 1u32 << (pin % 32);
        pac::SIO.gpio_oe(bank).value_set().write_value(mask);
    };

    init_sio_output(pin_pwr);
    let pwr_bank = pin_pwr / 32;
    let pwr_mask = 1u32 << (pin_pwr % 32);
    pac::SIO
        .gpio_out(pwr_bank)
        .value_set()
        .write_value(pwr_mask);

    let power_up_delay = ((5_000_000u64 * freq as u64) / 3_000_000_000) as u32;
    cortex_m::asm::delay(power_up_delay);

    // set pin to SIO
    pac::IO_BANK0.gpio(pin).ctrl().write(|w| {
        w.set_funcsel(pac::io::vals::Gpio0ctrlFuncsel::SIOB_PROC_0 as u8);
    });

    pac::PADS_BANK0.gpio(pin).modify(|w| {
        w.set_iso(false); // clear pad isolation
        w.set_od(false); // clear output disable
    });

    assert!(pin < 32);

    let pin_mask = 1u32 << pin;

    // set pin as output in SIO
    pac::SIO.gpio_oe(pin).value_set().write(|w| pin_mask);

    // let out_set_ptr = pac::SIO.gpio_oe(pin).as_ptr();
    // let out_clr_ptr = out_clr.as_ptr();

    //
}
