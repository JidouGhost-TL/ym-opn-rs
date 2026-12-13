//! Yamaha YM2203 (OPN / PC-9801-26K) sound chip model.
//!
//! Combines the 3-channel 4-operator FM synthesizer ([`FmCore`]), the embedded
//! 3-channel SSG ([`Ssg`]), and the dual interval timers ([`Timers`]) behind the
//! standard register-latched bus interface (`write_address`, `write_data`,
//! `read_status`, `read_data`).

use crate::fm::FmCore;
use crate::ssg::Ssg;
use crate::timers::{Ch3Mode, Timers};

/// Standard PC-9801-26K master clock for the YM2203 (`3.9936 MHz`).
pub const YM2203_CLOCK_HZ: u32 = 3_993_600;

/// Native FM output sample rate (`3,993,600 / 72 = 55,466.67 Hz`, rounded).
pub const NATIVE_SAMPLE_RATE_HZ: u32 = 55_467;

/// Yamaha YM2203 (OPN) chip instance.
#[derive(Clone, Debug)]
pub struct Ym2203 {
    fm: FmCore,
    ssg: Ssg,
    timers: Timers,
    latched_addr: u8,

    // Resampler state (exact rational: 3_993_600 / (72 * sample_rate))
    sample_rate: u32,
    resample_accum: u64,
    last_sample: i16,
}

impl Default for Ym2203 {
    fn default() -> Self {
        Self::new()
    }
}

impl Ym2203 {
    /// Exact native FM output sample rate as `(numerator, denominator)` Hz
    /// (`3,993,600 / 72 = 166,400 / 3 ≈ 55,466.67 Hz`).
    pub const NATIVE_SAMPLE_RATE_FRACTION: (u32, u32) = (YM2203_CLOCK_HZ / 24, 72 / 24);

    /// Creates a new YM2203 running at the native FM sample rate (`55,467 Hz`).
    pub fn new() -> Self {
        Self::with_sample_rate(NATIVE_SAMPLE_RATE_HZ)
    }

    /// Creates a new YM2203 configured to render at `sample_rate` Hz.
    pub fn with_sample_rate(sample_rate: u32) -> Self {
        Self {
            fm: FmCore::new(3, false),
            ssg: Ssg::new(),
            timers: Timers::new(),
            latched_addr: 0,
            sample_rate: sample_rate.max(1),
            resample_accum: 0,
            last_sample: 0,
        }
    }

    /// Returns the configured output sample rate in Hz.
    #[must_use]
    pub const fn sample_rate(&self) -> u32 {
        self.sample_rate
    }

    /// Updates the output sample rate in Hz (clamped to at least 1 Hz).
    ///
    /// Resets the fractional resampler accumulator when the rate changes.
    pub fn set_sample_rate(&mut self, hz: u32) {
        let clamped = hz.max(1);
        if clamped != self.sample_rate {
            self.sample_rate = clamped;
            self.resample_accum = 0;
        }
    }

    /// Resets the chip to its power-on state.
    pub fn reset(&mut self) {
        self.fm.reset();
        self.ssg.reset();
        self.timers.reset();
        self.latched_addr = 0;
        self.resample_accum = 0;
        self.last_sample = 0;
    }

    /// Latches a register address (`0x00`..=`0xFF`, PC-98 port `0x188` write).
    pub fn write_address(&mut self, addr: u8) {
        self.latched_addr = addr;
    }

    /// Writes `data` to the currently latched register (PC-98 port `0x18A` write).
    pub fn write_data(&mut self, data: u8) {
        let addr = self.latched_addr;
        match addr {
            0x00..=0x0F => self.ssg.write_register(addr, data),
            0x24 => self.timers.write_ta_hi(data),
            0x25 => self.timers.write_ta_lo(data),
            0x26 => self.timers.write_tb(data),
            0x27 => self.timers.write_control(data),
            0x28 => self.fm.write_key_on(data, self.timers.ch3_mode()),
            0x30..=0xB6 => self.fm.write_register(0, addr, data),
            _ => {}
        }
    }

    /// Reads the status register (PC-98 port `0x188` read):
    /// bit 7 = BUSY, bit 1 = Timer B overflow, bit 0 = Timer A overflow.
    pub fn read_status(&self) -> u8 {
        self.timers.status()
    }

    /// Reads data from the latched register (PC-98 port `0x18A` read).
    ///
    /// Returns SSG register contents for `0x00..=0x0F`. For `0xFF`, returns
    /// `0x00` (distinguishing YM2203 OPN from YM2608 OPNA, which returns `0x01`).
    pub fn read_data(&self) -> u8 {
        match self.latched_addr {
            0x00..=0x0F => self.ssg.read_register(self.latched_addr),
            _ => 0x00,
        }
    }

    /// Returns `true` if either Timer A or Timer B has a pending IRQ flag.
    pub fn irq_pending(&self) -> bool {
        self.timers.irq_pending()
    }

    /// Returns a reference to the 3-channel FM core.
    pub fn fm(&self) -> &FmCore {
        &self.fm
    }

    /// Returns a reference to the embedded SSG unit.
    pub fn ssg(&self) -> &Ssg {
        &self.ssg
    }

    /// Returns a reference to the timer unit.
    pub fn timers(&self) -> &Timers {
        &self.timers
    }

    /// Returns a mutable reference to the timer unit.
    pub fn timers_mut(&mut self) -> &mut Timers {
        &mut self.timers
    }

    /// Advances only the interval timers by `native_ticks` native FM clock ticks
    /// (`55,466.67 Hz`) without running FM or SSG synthesis.
    ///
    /// Useful for headless emulation or advancing Timer A/B IRQs between audio
    /// frames. If Channel 3 is in CSM mode and Timer A overflows, CSM key-on is
    /// triggered on the FM core.
    pub fn advance_timers(&mut self, native_ticks: u32) {
        let events = self.timers.advance(native_ticks);
        if events.timer_a_overflow && self.timers.ch3_mode() == Ch3Mode::Csm {
            self.fm.trigger_csm();
        }
    }

    /// Advances the YM2203 by one native FM clock tick (`55,466.67 Hz`) and
    /// returns the stereo sample `(s, s)` (mono duplicated to L and R).
    pub fn tick(&mut self) -> (i16, i16) {
        let events = self.timers.tick();
        let ch3_mode = self.timers.ch3_mode();
        if events.timer_a_overflow && ch3_mode == Ch3Mode::Csm {
            self.fm.trigger_csm();
        }

        let (fm_l, _) = self.fm.tick(ch3_mode);
        let ssg = self.ssg.tick();
        let mixed = (fm_l + ssg).clamp(i16::MIN as i32, i16::MAX as i32) as i16;
        self.last_sample = mixed;
        (mixed, mixed)
    }

    /// Renders interleaved stereo `[L, R, L, R, ...]` samples into `out` at the
    /// configured sample rate.
    pub fn render_stereo(&mut self, out: &mut [i16]) {
        let step_num = Self::NATIVE_SAMPLE_RATE_FRACTION.0 as u64;
        let step_den = (Self::NATIVE_SAMPLE_RATE_FRACTION.1 as u64) * (self.sample_rate as u64);

        for frame in out.chunks_exact_mut(2) {
            self.resample_accum += step_num;
            let mut acc: i32 = 0;
            let mut count: i32 = 0;
            while self.resample_accum >= step_den {
                self.resample_accum -= step_den;
                let (s, _) = self.tick();
                acc += s as i32;
                count += 1;
            }
            let sample = match count {
                0 => self.last_sample,
                1 => acc as i16,
                2 => (acc >> 1) as i16,
                _ => (acc / count) as i16,
            };
            frame[0] = sample;
            frame[1] = sample;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn probe_register_ff_returns_zero_for_ym2203() {
        let mut chip = Ym2203::new();
        chip.write_address(0x00);
        chip.write_data(0xA5);
        assert_eq!(chip.read_data(), 0xA5);

        chip.write_address(0xFF);
        assert_eq!(chip.read_data(), 0x00);
    }

    #[test]
    fn render_stereo_at_44100_produces_nonzero_mono_duplicated_audio() {
        let mut chip = Ym2203::with_sample_rate(44_100);
        // Enable SSG tone A
        chip.write_address(0x00);
        chip.write_data(0x80);
        chip.write_address(0x01);
        chip.write_data(0x01);
        chip.write_address(0x07);
        chip.write_data(0x3E);
        chip.write_address(0x08);
        chip.write_data(0x0F);

        let mut buf = [0i16; 256];
        chip.render_stereo(&mut buf);
        assert!(buf.iter().any(|&s| s != 0));
        for frame in buf.chunks_exact(2) {
            assert_eq!(frame[0], frame[1]);
        }
    }

    #[test]
    fn sample_rate_getter_and_setter_clamp_and_update() {
        let mut chip = Ym2203::new();
        assert_eq!(chip.sample_rate(), NATIVE_SAMPLE_RATE_HZ);

        chip.set_sample_rate(44_100);
        assert_eq!(chip.sample_rate(), 44_100);

        chip.set_sample_rate(0);
        assert_eq!(chip.sample_rate(), 1);
    }

    #[test]
    fn advance_timers_matches_tick_overflow_timing_exactly() {
        let mut a = Ym2203::new();
        let mut b = Ym2203::new();

        // Timer A: 1024 - 1011 = 13 ticks; Timer B: (256 - 253) * 16 = 48 ticks.
        let ta = 1011u16;
        for chip in [&mut a, &mut b] {
            chip.write_address(0x24);
            chip.write_data((ta >> 2) as u8);
            chip.write_address(0x25);
            chip.write_data((ta & 3) as u8);
            chip.write_address(0x26);
            chip.write_data(253);
            chip.write_address(0x27);
            chip.write_data(0x0F); // Load + Enable both A and B
        }

        // Advance 12 ticks: neither timer should overflow yet
        a.advance_timers(12);
        for _ in 0..12 {
            b.tick();
        }
        assert_eq!(a.read_status(), b.read_status());
        assert_eq!(a.read_status() & 0x03, 0);
        assert!(!a.irq_pending());

        // 1 more tick (total 13): Timer A overflows
        a.advance_timers(1);
        b.tick();
        assert_eq!(a.read_status(), b.read_status());
        assert_eq!(a.read_status() & 0x03, 0x01);
        assert!(a.irq_pending());

        // Clear Timer A flag, advance 34 more ticks (total 47): Timer B still not overflowed
        for chip in [&mut a, &mut b] {
            chip.write_address(0x27);
            chip.write_data(0x1F); // Reset A flag, keep both running
        }
        a.advance_timers(34);
        for _ in 0..34 {
            b.tick();
        }
        assert_eq!(a.read_status(), b.read_status());
        assert_eq!(a.read_status() & 0x02, 0);

        // 1 more tick (total 48): Timer B overflows
        a.advance_timers(1);
        b.tick();
        assert_eq!(a.read_status(), b.read_status());
        assert_eq!(a.read_status() & 0x02, 0x02);
        assert!(a.irq_pending());
    }
}
