//! YM2608 (OPNA) ADPCM-A (6-channel rhythm) and ADPCM-B (1-channel Delta-T) engines.
//!
//! **Clean-room notice:** This module contains zero Yamaha mask-ROM rhythm data.
//! Callers supply rhythm slices via [`AdpcmARom`] (either raw 16-bit PCM or 4-bit
//! ADPCM-A nibbles) and external ADPCM-B RAM via `&[u8]` / `&mut [u8]` slices.

use crate::tables::ADPCM_A_STEP;

/// Number of ADPCM-A rhythm channels (BD, SD, TOP, HH, TOM, RIM).
pub const ADPCM_A_CHANNELS: usize = 6;

/// Caller-supplied sample data for a single ADPCM-A rhythm channel.
#[derive(Copy, Clone, Debug, Default)]
pub enum RhythmSample<'a> {
    /// No sample data loaded (channel outputs silence).
    #[default]
    Empty,
    /// Caller-supplied signed 16-bit PCM samples at ~18.5 kHz.
    Pcm16(&'a [i16]),
    /// Caller-supplied 4-bit Yamaha ADPCM-A encoded bytes (high nibble first).
    Adpcm4(&'a [u8]),
}

/// Caller-supplied rhythm sample bank for the 6 ADPCM-A channels.
///
/// Channel order matches YM2608 registers `0x10` and `0x18`–`0x1D`:
/// `0 = BD`, `1 = SD`, `2 = TOP`, `3 = HH`, `4 = TOM`, `5 = RIM`.
#[derive(Copy, Clone, Debug, Default)]
pub struct AdpcmARom<'a> {
    /// Sample slices for each of the 6 rhythm channels.
    pub channels: [RhythmSample<'a>; ADPCM_A_CHANNELS],
}

impl<'a> AdpcmARom<'a> {
    /// Creates an empty rhythm bank (all channels silent).
    pub const fn empty() -> Self {
        Self {
            channels: [RhythmSample::Empty; ADPCM_A_CHANNELS],
        }
    }
}

#[derive(Clone, Debug, Default)]
struct RhythmChannel {
    active: bool,
    pan_left: bool,
    pan_right: bool,
    level: u8, // 5-bit (0..=31, 31 = loudest)
    pos: usize,
    nibble_hi: bool,
    adpcm_acc: i32,
    step_idx: i32,
    current_sample: i32,
}

impl RhythmChannel {
    fn new() -> Self {
        Self {
            active: false,
            pan_left: true,
            pan_right: true,
            level: 0x1F,
            pos: 0,
            nibble_hi: true,
            adpcm_acc: 0,
            step_idx: 0,
            current_sample: 0,
        }
    }

    fn key_on(&mut self) {
        self.active = true;
        self.pos = 0;
        self.nibble_hi = true;
        self.adpcm_acc = 0;
        self.step_idx = 0;
        self.current_sample = 0;
    }

    fn key_off(&mut self) {
        self.active = false;
        self.current_sample = 0;
    }
}

/// YM2608 6-channel ADPCM-A rhythm unit (registers `0x10`–`0x1F`).
#[derive(Clone, Debug)]
pub struct AdpcmA {
    channels: [RhythmChannel; ADPCM_A_CHANNELS],
    total_level: u8, // 6-bit (0..=63, 63 = loudest on YM2608 reg 0x11)
    prescaler: u8,   // ÷3 from 55,467 Hz -> 18,489 Hz
}

impl Default for AdpcmA {
    fn default() -> Self {
        Self::new()
    }
}

impl AdpcmA {
    /// Creates a new ADPCM-A rhythm unit in reset state.
    pub fn new() -> Self {
        Self {
            channels: [
                RhythmChannel::new(),
                RhythmChannel::new(),
                RhythmChannel::new(),
                RhythmChannel::new(),
                RhythmChannel::new(),
                RhythmChannel::new(),
            ],
            total_level: 0x3F,
            prescaler: 0,
        }
    }

    /// Resets all rhythm channels and levels.
    pub fn reset(&mut self) {
        for ch in &mut self.channels {
            *ch = RhythmChannel::new();
        }
        self.total_level = 0x3F;
        self.prescaler = 0;
    }

    /// Writes an ADPCM-A register (`0x10`..=`0x1F`).
    pub fn write_register(&mut self, reg: u8, val: u8) {
        match reg {
            0x10 => {
                let dump = (val & 0x80) != 0;
                for ch_idx in 0..ADPCM_A_CHANNELS {
                    if (val & (1 << ch_idx)) != 0 {
                        if dump {
                            self.channels[ch_idx].key_off();
                        } else {
                            self.channels[ch_idx].key_on();
                        }
                    }
                }
            }
            0x11 => {
                self.total_level = val & 0x3F;
            }
            0x18..=0x1D => {
                let ch_idx = (reg - 0x18) as usize;
                let ch = &mut self.channels[ch_idx];
                ch.pan_left = (val & 0x80) != 0;
                ch.pan_right = (val & 0x40) != 0;
                ch.level = val & 0x1F;
            }
            _ => {}
        }
    }

    /// Returns `true` if rhythm channel `idx` (`0..6`) is currently playing.
    pub fn is_channel_active(&self, idx: usize) -> bool {
        idx < ADPCM_A_CHANNELS && self.channels[idx].active
    }

    /// Advances the rhythm unit by one native FM sample tick (`55,466.67 Hz`)
    /// and returns the stereo mixed `(left, right)` output.
    pub fn tick(&mut self, rom: &AdpcmARom<'_>) -> (i32, i32) {
        self.prescaler += 1;
        if self.prescaler >= 3 {
            self.prescaler = 0;
            for ch_idx in 0..ADPCM_A_CHANNELS {
                self.step_channel(ch_idx, rom.channels[ch_idx]);
            }
        }

        let mut left = 0i32;
        let mut right = 0i32;
        let tl_scale = (self.total_level as i32) + 1; // 1..=64

        for ch in &self.channels {
            if !ch.active {
                continue;
            }
            let ch_scale = (ch.level as i32) + 1; // 1..=32
            let scaled = (ch.current_sample * ch_scale * tl_scale) >> 11;
            if ch.pan_left {
                left += scaled;
            }
            if ch.pan_right {
                right += scaled;
            }
        }

        (left, right)
    }

    fn step_channel(&mut self, ch_idx: usize, sample: RhythmSample<'_>) {
        let ch = &mut self.channels[ch_idx];
        if !ch.active {
            return;
        }
        match sample {
            RhythmSample::Empty => {
                ch.active = false;
                ch.current_sample = 0;
            }
            RhythmSample::Pcm16(pcm) => {
                if ch.pos >= pcm.len() {
                    ch.active = false;
                    ch.current_sample = 0;
                } else {
                    ch.current_sample = (pcm[ch.pos] as i32) >> 3; // scale to ~12-bit range
                    ch.pos += 1;
                }
            }
            RhythmSample::Adpcm4(bytes) => {
                if ch.pos >= bytes.len() {
                    ch.active = false;
                    ch.current_sample = 0;
                    return;
                }
                let byte = bytes[ch.pos];
                let nibble = if ch.nibble_hi {
                    ch.nibble_hi = false;
                    (byte >> 4) & 0x0F
                } else {
                    ch.nibble_hi = true;
                    ch.pos += 1;
                    byte & 0x0F
                };

                let step = ADPCM_A_STEP[ch.step_idx as usize];
                let mag = (nibble & 0x07) as i32;
                let mut delta = ((2 * mag + 1) * step) >> 3;
                if (nibble & 0x08) != 0 {
                    delta = -delta;
                }
                ch.adpcm_acc = (ch.adpcm_acc + delta).clamp(-2048, 2047);

                let idx_delta = match mag {
                    0..=3 => -1,
                    4 => 2,
                    5 => 5,
                    6 => 7,
                    _ => 9,
                };
                ch.step_idx = (ch.step_idx + idx_delta).clamp(0, 48);
                ch.current_sample = ch.adpcm_acc * 2;
            }
        }
    }
}

/// YM2608 1-channel ADPCM-B (Delta-T) unit (Bank 1 registers `0x00`–`0x10`, i.e. `0x100`–`0x110`).
#[derive(Clone, Debug)]
pub struct AdpcmB {
    // Registers
    control1: u8,
    control2: u8,
    start_addr: u16,
    stop_addr: u16,
    prescale: u16,
    delta_n: u16,
    level: u8,
    limit_addr: u16,
    flag_mask: u8,

    // Playback / DMA state
    playing: bool,
    cur_addr: usize,
    nibble_hi: bool,
    phase_acc: u32,
    adpcm_acc: i32,
    prev_acc: i32,
    step_size: i32,
    read_dummy_pending: bool,

    // Status bits (bit 2 = EOS, bit 3 = ZERO, bit 4 = BRDY, bit 5 = PCM/PLAY)
    status_flags: u8,
}

impl Default for AdpcmB {
    fn default() -> Self {
        Self::new()
    }
}

impl AdpcmB {
    /// Creates a new ADPCM-B unit in reset state.
    pub fn new() -> Self {
        Self {
            control1: 0,
            control2: 0xC0, // L+R enabled by default
            start_addr: 0,
            stop_addr: 0,
            prescale: 0,
            delta_n: 0,
            level: 0xFF,
            limit_addr: 0xFFFF,
            flag_mask: 0,
            playing: false,
            cur_addr: 0,
            nibble_hi: true,
            phase_acc: 0,
            adpcm_acc: 0,
            prev_acc: 0,
            step_size: 127,
            read_dummy_pending: false,
            status_flags: 0x08, // ZERO flag set
        }
    }

    /// Resets all ADPCM-B registers and playback state.
    pub fn reset(&mut self) {
        *self = Self::new();
    }

    #[inline]
    fn addr_shift(&self) -> u32 {
        // Control 2 bit 2 selects 8-bit RAM (4-byte unit) vs 1-bit 256 KiB DRAM (32-byte unit).
        if (self.control2 & 0x04) != 0 {
            2
        } else {
            5
        }
    }

    #[inline]
    fn start_byte_addr(&self) -> usize {
        (self.start_addr as usize) << self.addr_shift()
    }

    #[inline]
    fn stop_byte_addr(&self) -> usize {
        (((self.stop_addr as usize) + 1) << self.addr_shift()).saturating_sub(1)
    }

    #[inline]
    fn limit_byte_addr(&self) -> usize {
        (((self.limit_addr as usize) + 1) << self.addr_shift()).saturating_sub(1)
    }

    /// Returns `true` if ADPCM-B playback is active.
    pub fn is_playing(&self) -> bool {
        self.playing
    }

    /// Returns the ADPCM-B status bits for YM2608 extended status (`0x18C` read):
    /// bit 5 = PLAY, bit 4 = BRDY, bit 3 = ZERO, bit 2 = EOS.
    pub fn status_bits(&self) -> u8 {
        let play_bit = if self.playing { 0x20 } else { 0x00 };
        let masked = self.status_flags & !(self.flag_mask & 0x1C);
        play_bit | (masked & 0x1C)
    }

    /// Writes a Bank 1 ADPCM-B register (`0x00`..=`0x10`), optionally writing to
    /// external ADPCM-B RAM when register `0x08` is accessed in memory-write mode.
    pub fn write_register(&mut self, reg: u8, val: u8, ram: Option<&mut [u8]>) {
        match reg {
            0x00 => {
                self.control1 = val;
                if (val & 0x01) != 0 {
                    // Reset bit
                    self.playing = false;
                    self.adpcm_acc = 0;
                    self.prev_acc = 0;
                    self.step_size = 127;
                    self.phase_acc = 0;
                    self.status_flags &= !0x14; // clear EOS & BRDY
                    self.status_flags |= 0x08; // ZERO
                } else if (val & 0x80) != 0 {
                    // Start playback
                    self.playing = true;
                    self.cur_addr = self.start_byte_addr();
                    self.nibble_hi = true;
                    self.phase_acc = 0;
                    self.adpcm_acc = 0;
                    self.prev_acc = 0;
                    self.step_size = 127;
                    self.status_flags &= !0x04; // clear EOS
                } else if (val & 0x60) == 0x60 || (val & 0x20) != 0 {
                    // CPU memory read/write mode
                    self.playing = false;
                    self.cur_addr = self.start_byte_addr();
                    self.read_dummy_pending = true;
                    self.status_flags |= 0x10; // BRDY
                } else {
                    self.playing = false;
                }
            }
            0x01 => {
                self.control2 = val;
            }
            0x02 => {
                self.start_addr = (self.start_addr & 0xFF00) | (val as u16);
            }
            0x03 => {
                self.start_addr = (self.start_addr & 0x00FF) | ((val as u16) << 8);
            }
            0x04 => {
                self.stop_addr = (self.stop_addr & 0xFF00) | (val as u16);
            }
            0x05 => {
                self.stop_addr = (self.stop_addr & 0x00FF) | ((val as u16) << 8);
            }
            0x06 => {
                self.prescale = (self.prescale & 0xFF00) | (val as u16);
            }
            0x07 => {
                self.prescale = (self.prescale & 0x00FF) | ((val as u16) << 8);
            }
            0x08 => {
                // CPU RAM write when REC (bit 6) and MEMDATA (bit 5) are set
                if (self.control1 & 0x60) == 0x60 {
                    if let Some(buf) = ram {
                        if !buf.is_empty() {
                            let idx = self.cur_addr % buf.len();
                            buf[idx] = val;
                        }
                    }
                    self.cur_addr = self.cur_addr.wrapping_add(1);
                    if self.cur_addr > self.stop_byte_addr() {
                        self.status_flags |= 0x04; // EOS
                    }
                    self.status_flags |= 0x10; // BRDY
                }
            }
            0x09 => {
                self.delta_n = (self.delta_n & 0xFF00) | (val as u16);
            }
            0x0A => {
                self.delta_n = (self.delta_n & 0x00FF) | ((val as u16) << 8);
            }
            0x0B => {
                self.level = val;
            }
            0x0C => {
                self.limit_addr = (self.limit_addr & 0xFF00) | (val as u16);
            }
            0x0D => {
                self.limit_addr = (self.limit_addr & 0x00FF) | ((val as u16) << 8);
            }
            0x10 => {
                if (val & 0x80) != 0 {
                    // IRQ / status flag reset
                    self.status_flags &= !0x1C;
                } else {
                    self.flag_mask = val;
                }
            }
            _ => {}
        }
    }

    /// Reads ADPCM-B CPU memory data (`0x08`) from external RAM.
    pub fn read_data(&mut self, ram: Option<&[u8]>) -> u8 {
        if (self.control1 & 0x20) == 0 {
            return 0;
        }
        if self.read_dummy_pending {
            self.read_dummy_pending = false;
            return 0;
        }
        let byte = match ram {
            Some(buf) if !buf.is_empty() => buf[self.cur_addr % buf.len()],
            _ => 0,
        };
        self.cur_addr = self.cur_addr.wrapping_add(1);
        if self.cur_addr > self.stop_byte_addr() {
            self.status_flags |= 0x04; // EOS
        }
        self.status_flags |= 0x10; // BRDY
        byte
    }

    /// Advances ADPCM-B by one native FM sample tick (`55,466.67 Hz`) using
    /// caller-supplied RAM and returns stereo `(left, right)` output.
    pub fn tick(&mut self, ram: &[u8]) -> (i32, i32) {
        if !self.playing || ram.is_empty() || self.delta_n == 0 {
            return (0, 0);
        }

        self.phase_acc += self.delta_n as u32;
        while self.phase_acc >= 0x1_0000 {
            self.phase_acc -= 0x1_0000;
            self.decode_next_nibble(ram);
            if !self.playing {
                break;
            }
        }

        // Linear interpolation between prev_acc and adpcm_acc using fractional phase
        let frac = (self.phase_acc >> 8) as i32; // 0..255
        let interp = self.prev_acc + (((self.adpcm_acc - self.prev_acc) * frac) >> 8);
        let scaled = (interp * (self.level as i32)) >> 10;

        let l = if (self.control2 & 0x80) != 0 {
            scaled
        } else {
            0
        };
        let r = if (self.control2 & 0x40) != 0 {
            scaled
        } else {
            0
        };
        (l, r)
    }

    #[inline]
    fn ram_index(addr: usize, len: usize) -> usize {
        if addr < len {
            addr
        } else {
            let wrapped = addr - len;
            if wrapped < len {
                wrapped
            } else {
                addr % len
            }
        }
    }

    fn decode_next_nibble(&mut self, ram: &[u8]) {
        if self.cur_addr > self.stop_byte_addr() {
            if (self.control1 & 0x10) != 0 {
                // Repeat mode
                self.cur_addr = self.start_byte_addr();
                self.nibble_hi = true;
                self.adpcm_acc = 0;
                self.step_size = 127;
            } else {
                self.playing = false;
                self.status_flags |= 0x04; // EOS
                return;
            }
        }

        let byte = ram[Self::ram_index(self.cur_addr, ram.len())];
        let nibble = if self.nibble_hi {
            self.nibble_hi = false;
            (byte >> 4) & 0x0F
        } else {
            self.nibble_hi = true;
            self.cur_addr = self.cur_addr.wrapping_add(1);
            if self.cur_addr > self.limit_byte_addr() {
                self.cur_addr = 0;
            }
            byte & 0x0F
        };

        self.prev_acc = self.adpcm_acc;

        let mag = (nibble & 0x07) as i32;
        let mut delta = ((2 * mag + 1) * self.step_size) >> 3;
        if (nibble & 0x08) != 0 {
            delta = -delta;
        }
        self.adpcm_acc = (self.adpcm_acc + delta).clamp(-32768, 32767);

        if self.adpcm_acc == 0 {
            self.status_flags |= 0x08;
        } else {
            self.status_flags &= !0x08;
        }

        // Yamaha Delta-T step multipliers (in 1/64ths):
        // 0..3 => 0.9 (57/64), 4 => 1.2 (77/64), 5 => 1.6 (102/64),
        // 6 => 2.0 (128/64), 7 => 2.4 (153/64).
        let mul = match mag {
            0..=3 => 57,
            4 => 77,
            5 => 102,
            6 => 128,
            _ => 153,
        };
        self.step_size = ((self.step_size * mul) >> 6).clamp(127, 24576);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn adpcm_a_plays_caller_supplied_pcm_and_adpcm4_slices() {
        let pcm_drum: [i16; 8] = [0, 8000, 16000, 12000, -8000, -16000, -4000, 0];
        let adpcm_drum: [u8; 8] = [0x37, 0x52, 0x9A, 0xCB, 0x14, 0x8F, 0x26, 0xA1];
        let mut rom = AdpcmARom::empty();
        rom.channels[0] = RhythmSample::Pcm16(&pcm_drum);
        rom.channels[1] = RhythmSample::Adpcm4(&adpcm_drum);

        let mut unit = AdpcmA::new();
        unit.write_register(0x11, 0x3F); // Max total level
        unit.write_register(0x18, 0xDF); // Ch 0 L+R, max level
        unit.write_register(0x19, 0x9F); // Ch 1 L only, max level
        unit.write_register(0x10, 0x03); // Key-on Ch 0 & Ch 1

        assert!(unit.is_channel_active(0));
        assert!(unit.is_channel_active(1));

        let mut peak_l = 0i32;
        let mut peak_r = 0i32;
        for _ in 0..100 {
            let (l, r) = unit.tick(&rom);
            peak_l = peak_l.max(l.abs());
            peak_r = peak_r.max(r.abs());
        }
        assert!(peak_l > 0);
        assert!(peak_r > 0);
        // After 100 FM ticks (~33 rhythm ticks), both 8-sample / 16-nibble drums finish
        assert!(!unit.is_channel_active(0));
        assert!(!unit.is_channel_active(1));
    }

    #[test]
    fn adpcm_b_decodes_delta_t_from_caller_ram_and_sets_eos() {
        let mut ram = [0u8; 256];
        // Fill bytes 0..32 with alternating positive/negative Delta-T nibbles
        for (i, b) in ram[0..32].iter_mut().enumerate() {
            *b = if i % 2 == 0 { 0x45 } else { 0xCD };
        }

        let mut b = AdpcmB::new();
        b.write_register(0x01, 0xC4, None); // L+R, 4-byte address unit (x8 mode)
        b.write_register(0x02, 0x00, None); // Start = 0
        b.write_register(0x03, 0x00, None);
        b.write_register(0x04, 0x07, None); // Stop = 7 => byte 31
        b.write_register(0x05, 0x00, None);
        b.write_register(0x09, 0x00, None); // Delta-N = 0x8000 (half native rate)
        b.write_register(0x0A, 0x80, None);
        b.write_register(0x0B, 0xFF, None); // Max volume
        b.write_register(0x00, 0x80, None); // Start (one-shot)

        assert!(b.is_playing());
        let mut peak = 0i32;
        for _ in 0..200 {
            let (l, r) = b.tick(&ram);
            assert_eq!(l, r);
            peak = peak.max(l.abs());
        }
        assert!(peak > 0, "ADPCM-B should decode non-zero waveform");
        assert!(!b.is_playing(), "one-shot ADPCM-B should stop at stop_addr");
        assert_ne!(b.status_bits() & 0x04, 0, "EOS flag should be set");
    }
}
