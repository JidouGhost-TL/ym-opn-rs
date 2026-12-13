//! Yamaha YM2608 (OPNA / PC-9801-86) sound chip model.
//!
//! Combines the 6-channel stereo 4-operator FM synthesizer with LFO ([`FmCore`]),
//! embedded 3-channel SSG ([`Ssg`]), dual interval timers ([`Timers`]), 6-channel
//! ADPCM-A rhythm unit ([`AdpcmA`]), and 1-channel ADPCM-B Delta-T unit ([`AdpcmB`]).
//!
//! Exposes both Bank 0 (`write_address`/`write_data`/`read_status`/`read_data`,
//! PC-98 ports `0x188`/`0x18A`) and Bank 1 (`write_address_hi`/`write_data_hi`/
//! `read_ext_status`/`read_data_hi`, PC-98 ports `0x18C`/`0x18E`).

#[cfg(feature = "alloc")]
use alloc::vec::Vec;

use crate::adpcm::{AdpcmA, AdpcmARom, AdpcmB};
use crate::fm::FmCore;
use crate::ssg::Ssg;
use crate::timers::{Ch3Mode, Timers};
use crate::ym2203::NATIVE_SAMPLE_RATE_HZ;

/// Standard PC-9801-86 master clock for the YM2608 (`7.9872 MHz`).
pub const YM2608_CLOCK_HZ: u32 = 7_987_200;

/// Hardware ID byte returned when reading Bank 0 register `0xFF` on a YM2608.
pub const YM2608_ID_BYTE: u8 = 0x01;

/// Yamaha YM2608 (OPNA) chip instance.
#[derive(Clone, Debug)]
pub struct Ym2608 {
    fm: FmCore,
    ssg: Ssg,
    timers: Timers,
    adpcm_a: AdpcmA,
    adpcm_b: AdpcmB,

    latched_addr_lo: u8,
    latched_addr_hi: u8,
    /// Register `0x29`: bit 7 = 6-ch SCH mode enable, bits `[4:0]` = IRQ enable mask
    /// (bit 0 = Timer A, bit 1 = Timer B, bit 2 = ADPCM-B EOS, bit 3 = ZERO, bit 4 = BRDY).
    sch_irq_reg: u8,

    #[cfg(feature = "alloc")]
    attached_ram: Vec<u8>,

    // Resampler state (exact rational: 7_987_200 / (144 * sample_rate))
    sample_rate: u32,
    resample_accum: u64,
    last_left: i16,
    last_right: i16,
}

impl Default for Ym2608 {
    fn default() -> Self {
        Self::new()
    }
}

impl Ym2608 {
    /// Exact native FM output sample rate as `(numerator, denominator)` Hz
    /// (`7,987,200 / 144 = 166,400 / 3 ≈ 55,466.67 Hz`).
    pub const NATIVE_SAMPLE_RATE_FRACTION: (u32, u32) = (YM2608_CLOCK_HZ / 48, 144 / 48);

    /// Creates a new YM2608 running at the native FM sample rate (`55,467 Hz`).
    pub fn new() -> Self {
        Self::with_sample_rate(NATIVE_SAMPLE_RATE_HZ)
    }

    /// Creates a new YM2608 configured to render at `sample_rate` Hz.
    pub fn with_sample_rate(sample_rate: u32) -> Self {
        Self {
            fm: FmCore::new(6, true),
            ssg: Ssg::new(),
            timers: Timers::new(),
            adpcm_a: AdpcmA::new(),
            adpcm_b: AdpcmB::new(),
            latched_addr_lo: 0,
            latched_addr_hi: 0,
            sch_irq_reg: 0x83,
            #[cfg(feature = "alloc")]
            attached_ram: Vec::new(),
            sample_rate: sample_rate.max(1),
            resample_accum: 0,
            last_left: 0,
            last_right: 0,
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

    /// Resets the YM2608 to its power-on state (preserving any attached ADPCM-B RAM buffer).
    pub fn reset(&mut self) {
        self.fm.reset();
        self.ssg.reset();
        self.timers.reset();
        self.adpcm_a.reset();
        self.adpcm_b.reset();
        self.latched_addr_lo = 0;
        self.latched_addr_hi = 0;
        self.sch_irq_reg = 0x83;
        self.resample_accum = 0;
        self.last_left = 0;
        self.last_right = 0;
    }

    /// Attaches an owned ADPCM-B external RAM buffer (typically up to 256 KiB).
    ///
    /// Used automatically by [`Self::write_data_hi`], [`Self::read_data_hi`],
    /// [`Self::tick`], and [`Self::render_stereo`].
    #[cfg(feature = "alloc")]
    pub fn attach_adpcm_b_ram(&mut self, ram: Vec<u8>) {
        self.attached_ram = ram;
    }

    /// Returns the attached ADPCM-B RAM slice (empty if none attached).
    #[cfg(feature = "alloc")]
    pub fn adpcm_b_ram(&self) -> &[u8] {
        &self.attached_ram
    }

    /// Returns a mutable slice of the attached ADPCM-B RAM.
    #[cfg(feature = "alloc")]
    pub fn adpcm_b_ram_mut(&mut self) -> &mut [u8] {
        &mut self.attached_ram
    }

    /// Latches a Bank 0 register address (`0x00`..=`0xFF`, PC-98 port `0x188` write).
    pub fn write_address(&mut self, addr: u8) {
        self.latched_addr_lo = addr;
    }

    /// Writes `data` to the latched Bank 0 register (PC-98 port `0x18A` write).
    pub fn write_data(&mut self, data: u8) {
        let addr = self.latched_addr_lo;
        match addr {
            0x00..=0x0F => self.ssg.write_register(addr, data),
            0x10..=0x1F => self.adpcm_a.write_register(addr, data),
            0x22 => self.fm.write_lfo(data),
            0x24 => self.timers.write_ta_hi(data),
            0x25 => self.timers.write_ta_lo(data),
            0x26 => self.timers.write_tb(data),
            0x27 => self.timers.write_control(data),
            0x28 => self.fm.write_key_on(data, self.timers.ch3_mode()),
            0x29 => self.sch_irq_reg = data,
            0x30..=0xB6 => self.fm.write_register(0, addr, data),
            _ => {}
        }
    }

    /// Latches a Bank 1 extended register address (`0x00`..=`0xFF`, PC-98 port `0x18C` write).
    pub fn write_address_hi(&mut self, addr: u8) {
        self.latched_addr_hi = addr;
    }

    /// Writes `data` to the latched Bank 1 register (PC-98 port `0x18E` write),
    /// using the attached `alloc` ADPCM-B RAM buffer if present.
    pub fn write_data_hi(&mut self, data: u8) {
        let addr = self.latched_addr_hi;
        match addr {
            0x00..=0x10 => {
                #[cfg(feature = "alloc")]
                let ram = if self.attached_ram.is_empty() {
                    None
                } else {
                    Some(self.attached_ram.as_mut_slice())
                };
                #[cfg(not(feature = "alloc"))]
                let ram: Option<&mut [u8]> = None;
                self.adpcm_b.write_register(addr, data, ram);
            }
            0x30..=0xB6 => self.fm.write_register(1, addr, data),
            _ => {}
        }
    }

    /// Writes `data` to the latched Bank 1 register with a caller-supplied
    /// mutable ADPCM-B RAM buffer (for `no_std` / zero-allocation callers).
    pub fn write_data_hi_with_ram(&mut self, data: u8, adpcm_b_ram: &mut [u8]) {
        let addr = self.latched_addr_hi;
        match addr {
            0x00..=0x10 => self.adpcm_b.write_register(addr, data, Some(adpcm_b_ram)),
            0x30..=0xB6 => self.fm.write_register(1, addr, data),
            _ => {}
        }
    }

    /// Reads the Bank 0 base status register (PC-98 port `0x188` read):
    /// bit 7 = BUSY, bit 1 = Timer B overflow, bit 0 = Timer A overflow.
    pub fn read_status(&self) -> u8 {
        self.timers.status()
    }

    /// Reads the Bank 1 extended status register (PC-98 port `0x18C` read):
    /// bit 7 = BUSY, bit 5 = ADPCM-B PLAY, bit 4 = BRDY, bit 3 = ZERO,
    /// bit 2 = EOS, bit 1 = Timer B overflow, bit 0 = Timer A overflow.
    pub fn read_ext_status(&self) -> u8 {
        self.timers.status() | self.adpcm_b.status_bits()
    }

    /// Reads data from the latched Bank 0 register (PC-98 port `0x18A` read).
    ///
    /// - `0x00..=0x0F`: SSG register readback.
    /// - `0xFF`: returns [`YM2608_ID_BYTE`] (`0x01`), matching retail PC-98
    ///   OPNA detection probes.
    pub fn read_data(&self) -> u8 {
        match self.latched_addr_lo {
            0x00..=0x0F => self.ssg.read_register(self.latched_addr_lo),
            0xFF => YM2608_ID_BYTE,
            _ => 0x00,
        }
    }

    /// Reads data from the latched Bank 1 register (PC-98 port `0x18E` read),
    /// using the attached `alloc` ADPCM-B RAM buffer if present.
    pub fn read_data_hi(&mut self) -> u8 {
        if self.latched_addr_hi == 0x08 {
            #[cfg(feature = "alloc")]
            let ram = if self.attached_ram.is_empty() {
                None
            } else {
                Some(self.attached_ram.as_slice())
            };
            #[cfg(not(feature = "alloc"))]
            let ram: Option<&[u8]> = None;
            return self.adpcm_b.read_data(ram);
        }
        0x00
    }

    /// Reads data from the latched Bank 1 register with a caller-supplied
    /// ADPCM-B RAM buffer.
    pub fn read_data_hi_with_ram(&mut self, adpcm_b_ram: &[u8]) -> u8 {
        if self.latched_addr_hi == 0x08 {
            return self.adpcm_b.read_data(Some(adpcm_b_ram));
        }
        0x00
    }

    /// Returns `true` if any enabled IRQ source (Timer A/B or ADPCM-B EOS/ZERO/BRDY,
    /// masked by register `0x29` bits `[4:0]`) is currently pending.
    pub fn irq_pending(&self) -> bool {
        let status = (self.timers.status() & 0x03) | (self.adpcm_b.status_bits() & 0x1C);
        (status & (self.sch_irq_reg & 0x1F)) != 0
    }

    /// Returns the stored value of register `0x29` (SCH / IRQ enable).
    ///
    /// Bit 7 (`0x80`) selects 6-channel OPNA (`SCH`) mode (default enabled on reset;
    /// Bank 1 channels remain accessible regardless for compatibility). Bits `[4:0]`
    /// mask the IRQ sources reported by [`Self::irq_pending`] (bit 0 = Timer A,
    /// bit 1 = Timer B, bit 2 = ADPCM-B EOS, bit 3 = ADPCM-B ZERO, bit 4 = ADPCM-B BRDY;
    /// default `0x83` enables Timer A/B IRQs).
    pub fn sch_irq_reg(&self) -> u8 {
        self.sch_irq_reg
    }

    /// Returns a reference to the 6-channel FM core.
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

    /// Returns a reference to the ADPCM-A rhythm unit.
    pub fn adpcm_a(&self) -> &AdpcmA {
        &self.adpcm_a
    }

    /// Returns a reference to the ADPCM-B Delta-T unit.
    pub fn adpcm_b(&self) -> &AdpcmB {
        &self.adpcm_b
    }

    #[inline]
    fn tick_internal(&mut self, rhythm: &AdpcmARom<'_>, adpcm_b_ram: Option<&[u8]>) -> (i16, i16) {
        let events = self.timers.tick();
        let ch3_mode = self.timers.ch3_mode();
        if events.timer_a_overflow && ch3_mode == Ch3Mode::Csm {
            self.fm.trigger_csm();
        }

        let (fm_l, fm_r) = self.fm.tick(ch3_mode);
        let ssg = self.ssg.tick();
        let (ra_l, ra_r) = self.adpcm_a.tick(rhythm);
        let (rb_l, rb_r) = match adpcm_b_ram {
            Some(ram) => self.adpcm_b.tick(ram),
            None => {
                #[cfg(feature = "alloc")]
                {
                    self.adpcm_b.tick(&self.attached_ram)
                }
                #[cfg(not(feature = "alloc"))]
                {
                    (0, 0)
                }
            }
        };

        let left = (fm_l + ssg + ra_l + rb_l).clamp(i16::MIN as i32, i16::MAX as i32) as i16;
        let right = (fm_r + ssg + ra_r + rb_r).clamp(i16::MIN as i32, i16::MAX as i32) as i16;
        self.last_left = left;
        self.last_right = right;
        (left, right)
    }

    /// Advances only the interval timers by `native_ticks` native FM clock ticks
    /// (`55,466.67 Hz`) without running FM, SSG, or ADPCM synthesis.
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

    /// Advances the YM2608 by one native FM clock tick (`55,466.67 Hz`) using
    /// an empty rhythm ROM and any attached `alloc` ADPCM-B RAM.
    pub fn tick(&mut self) -> (i16, i16) {
        let empty_rom = AdpcmARom::empty();
        self.tick_internal(&empty_rom, None)
    }

    /// Advances the YM2608 by one native FM clock tick (`55,466.67 Hz`) with
    /// caller-supplied ADPCM-A rhythm ROM slices and ADPCM-B external RAM.
    pub fn tick_with_memory(&mut self, rhythm: &AdpcmARom<'_>, adpcm_b_ram: &[u8]) -> (i16, i16) {
        self.tick_internal(rhythm, Some(adpcm_b_ram))
    }

    fn render_stereo_internal(
        &mut self,
        out: &mut [i16],
        rhythm: &AdpcmARom<'_>,
        adpcm_b_ram: Option<&[u8]>,
    ) {
        let step_num = Self::NATIVE_SAMPLE_RATE_FRACTION.0 as u64;
        let step_den = (Self::NATIVE_SAMPLE_RATE_FRACTION.1 as u64) * (self.sample_rate as u64);

        for frame in out.chunks_exact_mut(2) {
            self.resample_accum += step_num;
            let mut acc_l: i32 = 0;
            let mut acc_r: i32 = 0;
            let mut count: i32 = 0;
            while self.resample_accum >= step_den {
                self.resample_accum -= step_den;
                let (l, r) = self.tick_internal(rhythm, adpcm_b_ram);
                acc_l += l as i32;
                acc_r += r as i32;
                count += 1;
            }
            match count {
                0 => {
                    frame[0] = self.last_left;
                    frame[1] = self.last_right;
                }
                1 => {
                    frame[0] = acc_l as i16;
                    frame[1] = acc_r as i16;
                }
                2 => {
                    frame[0] = (acc_l >> 1) as i16;
                    frame[1] = (acc_r >> 1) as i16;
                }
                _ => {
                    frame[0] = (acc_l / count) as i16;
                    frame[1] = (acc_r / count) as i16;
                }
            }
        }
    }

    /// Renders interleaved stereo `[L, R, L, R, ...]` samples into `out` at the
    /// configured sample rate using an empty rhythm ROM and any attached `alloc`
    /// ADPCM-B RAM.
    pub fn render_stereo(&mut self, out: &mut [i16]) {
        let empty_rom = AdpcmARom::empty();
        self.render_stereo_internal(out, &empty_rom, None);
    }

    /// Renders interleaved stereo `[L, R, L, R, ...]` samples into `out` with
    /// caller-supplied ADPCM-A rhythm ROM slices and the attached `alloc`
    /// ADPCM-B RAM (or empty RAM when `alloc` is disabled).
    pub fn render_stereo_with_rhythm(&mut self, out: &mut [i16], rhythm: &AdpcmARom<'_>) {
        self.render_stereo_internal(out, rhythm, None);
    }

    /// Renders interleaved stereo `[L, R, L, R, ...]` samples into `out` with
    /// caller-supplied ADPCM-A rhythm ROM slices and ADPCM-B external RAM.
    pub fn render_stereo_with_memory(
        &mut self,
        out: &mut [i16],
        rhythm: &AdpcmARom<'_>,
        adpcm_b_ram: &[u8],
    ) {
        self.render_stereo_internal(out, rhythm, Some(adpcm_b_ram));
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn retail_pc98_opna_probe_sequence_succeeds() {
        let mut chip = Ym2608::new();
        // Retail probe: write 0xA5 to SSG reg 0, verify readback, then read reg 0xFF == 0x01
        chip.write_address(0x00);
        chip.write_data(0xA5);
        assert_eq!(chip.read_data(), 0xA5);

        assert_eq!(chip.read_status() & 0x80, 0);
        chip.write_address(0xFF);
        assert_eq!(chip.read_data(), 0x01);
    }

    #[test]
    fn bank1_fm_channels_4_to_6_produce_stereo_audio() {
        let mut chip = Ym2608::new();
        // Configure Bank 1 Ch 0 (FM Ch 4) as a pure carrier on Op4, panned Right only
        chip.write_address_hi(0x3C);
        chip.write_data_hi(0x01); // MUL=1
        chip.write_address_hi(0x4C);
        chip.write_data_hi(0x00); // TL=0
        chip.write_address_hi(0x5C);
        chip.write_data_hi(0x1F); // AR=31
        chip.write_address_hi(0x8C);
        chip.write_data_hi(0x0F);
        chip.write_address_hi(0xB0);
        chip.write_data_hi(0x07); // Algo 7
        chip.write_address_hi(0xB4);
        chip.write_data_hi(0x40); // Right only
        chip.write_address_hi(0xA4);
        chip.write_data_hi(0x22);
        chip.write_address_hi(0xA0);
        chip.write_data_hi(0x69);

        // Key-on Bank 1 Ch 0 (ch_bits = 4, slot = Op4 => 0x84)
        chip.write_address(0x28);
        chip.write_data(0x84);

        let mut left_energy = 0i64;
        let mut right_energy = 0i64;
        for _ in 0..256 {
            let (l, r) = chip.tick();
            left_energy += l.abs() as i64;
            right_energy += r.abs() as i64;
        }
        assert_eq!(left_energy, 0);
        assert!(right_energy > 0);
    }

    #[test]
    fn reg_29_masks_timer_irqs() {
        let mut chip = Ym2608::new();
        // Configure Timer A to overflow after 4 ticks
        let ta = 1024u16 - 4;
        chip.write_address(0x24);
        chip.write_data((ta >> 2) as u8);
        chip.write_address(0x25);
        chip.write_data((ta & 3) as u8);
        chip.write_address(0x27);
        chip.write_data(0x05); // Load A + Enable A

        for _ in 0..4 {
            chip.tick();
        }
        assert_eq!(chip.read_status() & 0x01, 0x01);
        // Default reg 0x29 = 0x83 enables Timer A/B IRQs
        assert!(chip.irq_pending());

        // Mask off Timer A IRQ via reg 0x29 = 0x80
        chip.write_address(0x29);
        chip.write_data(0x80);
        assert!(!chip.irq_pending());

        // Re-enable Timer A IRQ via reg 0x29 = 0x81
        chip.write_address(0x29);
        chip.write_data(0x81);
        assert!(chip.irq_pending());
    }

    #[test]
    fn render_stereo_with_rhythm_plays_rhythm_and_attached_ram() {
        use crate::adpcm::RhythmSample;

        let mut chip = Ym2608::with_sample_rate(44_100);
        let kick: [i16; 8] = [0, 8000, 16000, 12000, -8000, -16000, -4000, 0];
        let mut rom = AdpcmARom::empty();
        rom.channels[0] = RhythmSample::Pcm16(&kick);

        chip.write_address(0x11);
        chip.write_data(0x3F);
        chip.write_address(0x18);
        chip.write_data(0x9F); // Left only
        chip.write_address(0x10);
        chip.write_data(0x01); // Key-on BD

        #[cfg(feature = "alloc")]
        {
            let mut ram = alloc::vec![0u8; 128];
            for (i, b) in ram[0..32].iter_mut().enumerate() {
                *b = if i % 2 == 0 { 0x35 } else { 0xBD };
            }
            chip.attach_adpcm_b_ram(ram);
            chip.write_address_hi(0x01);
            chip.write_data_hi(0x44); // Right only, 4-byte unit
            chip.write_address_hi(0x04);
            chip.write_data_hi(0x07);
            chip.write_address_hi(0x0A);
            chip.write_data_hi(0x60);
            chip.write_address_hi(0x0B);
            chip.write_data_hi(0xFF);
            chip.write_address_hi(0x00);
            chip.write_data_hi(0x80);
        }

        let mut out = [0i16; 256];
        chip.render_stereo_with_rhythm(&mut out, &rom);

        let left_peak = out
            .chunks_exact(2)
            .map(|f| f[0].saturating_abs())
            .max()
            .unwrap_or(0);
        assert!(left_peak > 0);

        #[cfg(feature = "alloc")]
        {
            let right_peak = out
                .chunks_exact(2)
                .map(|f| f[1].saturating_abs())
                .max()
                .unwrap_or(0);
            assert!(right_peak > 0);
        }
    }

    #[test]
    fn sample_rate_getter_and_setter_clamp_and_update() {
        let mut chip = Ym2608::new();
        assert_eq!(chip.sample_rate(), NATIVE_SAMPLE_RATE_HZ);

        chip.set_sample_rate(48_000);
        assert_eq!(chip.sample_rate(), 48_000);

        chip.set_sample_rate(0);
        assert_eq!(chip.sample_rate(), 1);
    }

    #[test]
    fn advance_timers_matches_tick_overflow_timing_exactly() {
        let mut a = Ym2608::new();
        let mut b = Ym2608::new();

        // Timer A: 1024 - 1015 = 9 ticks; Timer B: (256 - 254) * 16 = 32 ticks.
        let ta = 1015u16;
        for chip in [&mut a, &mut b] {
            chip.write_address(0x24);
            chip.write_data((ta >> 2) as u8);
            chip.write_address(0x25);
            chip.write_data((ta & 3) as u8);
            chip.write_address(0x26);
            chip.write_data(254);
            chip.write_address(0x27);
            chip.write_data(0x0F); // Load + Enable both A and B
        }

        // Advance 8 ticks: no overflow yet
        a.advance_timers(8);
        for _ in 0..8 {
            b.tick();
        }
        assert_eq!(a.read_status(), b.read_status());
        assert_eq!(a.read_status() & 0x03, 0);
        assert!(!a.irq_pending());

        // 1 more tick (total 9): Timer A overflows
        a.advance_timers(1);
        b.tick();
        assert_eq!(a.read_status(), b.read_status());
        assert_eq!(a.read_status() & 0x03, 0x01);
        assert!(a.irq_pending());

        // Clear Timer A flag, advance 22 ticks (total 31): Timer B still not overflowed
        for chip in [&mut a, &mut b] {
            chip.write_address(0x27);
            chip.write_data(0x1F);
        }
        a.advance_timers(22);
        for _ in 0..22 {
            b.tick();
        }
        assert_eq!(a.read_status(), b.read_status());
        assert_eq!(a.read_status() & 0x02, 0);

        // 1 more tick (total 32): Timer B overflows
        a.advance_timers(1);
        b.tick();
        assert_eq!(a.read_status(), b.read_status());
        assert_eq!(a.read_status() & 0x02, 0x02);
        assert!(a.irq_pending());
    }
}
