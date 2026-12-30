use defmt::{debug, error, info, warn};

use cortex_m::peripheral::DWT;
use embassy_rp::{
    gpio::{Level, Output},
    pac,
};
use smart_leds::RGB8;

use core::{
    panic::PanicInfo,
    ptr::write_volatile,
    sync::atomic::{AtomicBool, Ordering},
};

const SYSTICK_MASK: u32 = 0x00ff_ffff;
const PIN: u32 = 16;

use crate::hardware::rgb_led::NUM_LEDS;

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
        core::sync::atomic::compiler_fence(Ordering::SeqCst);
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

/// Durations in clk_sys cycles.
struct Timing {
    t0h: u32,
    t1h: u32,
    bit: u32,
    reset: u32,
}

/// Runs from RAM so flash (XIP) cache misses can't stretch a pulse.
#[inline(never)]
#[unsafe(link_section = ".data.ram_func")]
fn send(pixels: &[u32; NUM_LEDS], t: &Timing) {
    let mask = 1u32 << PIN;
    let set = pac::SIO.gpio_out(0).value_set();
    let clr = pac::SIO.gpio_out(0).value_clr();

    // The panic may have interrupted a frame: reset the chain first.
    wait_until(now(), t.reset);

    for &pixel in pixels {
        let mut bits = pixel;
        for _ in 0..24 {
            let high = if bits & 0x8000_0000 != 0 {
                t.t1h
            } else {
                t.t0h
            };
            bits <<= 1;

            let start = now();
            set.write_value(mask);
            wait_until(start, high);
            clr.write_value(mask);
            wait_until(start, t.bit);
        }
    }

    // Latch.
    wait_until(now(), t.reset);
}

#[inline(always)]
fn now() -> u32 {
    // SAFETY: read-only access to a register with no read side effects here.
    unsafe { (*cortex_m::peripheral::SYST::PTR).cvr.read() }
}

/// Spin until `cycles` clk_sys cycles after `start` (SysTick counts down).
#[inline(always)]
fn wait_until(start: u32, cycles: u32) {
    while start.wrapping_sub(now()) & SYSTICK_MASK < cycles {}
}

// #[cfg(feature = "nope")]
fn ws2812_panic_red() {
    let sys_hz = embassy_rp::clocks::clk_sys_freq();

    const T0H_NS: u32 = 300;
    const T1H_NS: u32 = 600;
    const T_BIT_NS: u32 = 1200;
    /// Low time that latches the data (datasheet minimum is 80 us).
    const T_RESET_NS: u32 = 100_000;

    // Rounded to the nearest clk_sys cycle.
    let cycles = |ns: u32| ((sys_hz as u64 * ns as u64 + 500_000_000) / 1_000_000_000) as u32;
    let timing = Timing {
        t0h: cycles(T0H_NS),
        t1h: cycles(T1H_NS),
        bit: cycles(T_BIT_NS),
        reset: cycles(T_RESET_NS),
    };

    // Free-running 24-bit down counter at clk_sys. SysTick may already be in
    // use by the application, but nothing else will run after a panic.
    // SAFETY: interrupts are off and we never return.
    let mut syst = unsafe { cortex_m::Peripherals::steal() }.SYST;
    syst.disable_counter();
    syst.disable_interrupt();
    syst.set_clock_source(cortex_m::peripheral::syst::SystClkSource::Core);
    syst.set_reload(SYSTICK_MASK);
    syst.clear_current();
    syst.enable_counter();

    // Take the pin over from whatever was using it (SIO, PIO, ...), driving low.
    let mask = 1u32 << PIN;
    pac::SIO.gpio_out(0).value_clr().write_value(mask);
    pac::SIO.gpio_oe(0).value_set().write_value(mask);
    pac::PADS_BANK0.gpio(PIN as usize).modify(|w| {
        w.set_od(false); // output driver enabled
        w.set_iso(false); // RP2350 pads are isolated out of reset
    });
    pac::IO_BANK0.gpio(PIN as usize).ctrl().write(|w| {
        w.set_funcsel(pac::io::vals::Gpio0ctrlFuncsel::SIOB_PROC_0 as _);
    });

    let (r, g, b) = (64, 0, 0);

    // The LEDs take GRB, most significant bit first; left-align the 24 bits.
    let grb = u32::from_be_bytes([g, r, b, 0]);
    send(&[grb; NUM_LEDS], &timing);
}
