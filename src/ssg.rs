//! Embedded 3-channel SSG (AY-3-8910 / YM2149 compatible, registers `0x00`–`0x0F`).
//!
//! Models the three 12-bit square-wave tone generators, 17-bit LFSR noise
//! generator, mixer (`0x07`), per-channel 4-bit volume / envelope select
//! (`0x08`–`0x0A`), 16-bit hardware envelope generator (`0x0B`–`0x0D` with all
//! 16 shapes), and I/O port latches (`0x0E`–`0x0F`).

use crate::tables::SSG_VOL;

/// Register count for the SSG block (`0x00`..=`0x0F`).
pub const SSG_REG_COUNT: usize = 16;

/// Embedded 3-channel SSG unit shared by YM2203 and YM2608.
#[derive(Clone, Debug)]
pub struct Ssg {
    regs: [u8; SSG_REG_COUNT],

    // Fractional clock accumulator: each native FM tick (55,466.67 Hz) equals
    // 9/2 SSG tone half-period ticks (249,600 Hz).
    clock_accum: u8,
    half_div: bool,

    // Tone channels A, B, C
    tone_period: [u16; 3],
    tone_counter: [u16; 3],
    tone_out: [bool; 3],

    // 17-bit LFSR noise generator (x^17 + x^3 + 1)
    noise_period: u8,
    noise_counter: u8,
    noise_lfsr: u32,

    // 16-bit hardware envelope generator
    env_period: u16,
    env_counter: u16,
    env_level: u8,
    env_attacking: bool,
    env_holding: bool,
}

impl Default for Ssg {
    fn default() -> Self {
        Self::new()
    }
}

impl Ssg {
    /// Creates a new SSG instance in its power-on reset state.
    pub fn new() -> Self {
        let mut ssg = Self {
            regs: [0; SSG_REG_COUNT],
            clock_accum: 0,
            half_div: false,
            tone_period: [1; 3],
            tone_counter: [0; 3],
            tone_out: [false; 3],
            noise_period: 1,
            noise_counter: 0,
            noise_lfsr: 1,
            env_period: 1,
            env_counter: 0,
            env_level: 0,
            env_attacking: false,
            env_holding: true,
        };
        ssg.reset();
        ssg
    }

    /// Resets all SSG registers and internal counters.
    pub fn reset(&mut self) {
        self.regs = [0; SSG_REG_COUNT];
        // Mixer default: tone & noise disabled on all channels until configured.
        self.regs[0x07] = 0x3F;
        self.clock_accum = 0;
        self.half_div = false;
        self.tone_period = [1; 3];
        self.tone_counter = [0; 3];
        self.tone_out = [false; 3];
        self.noise_period = 1;
        self.noise_counter = 0;
        self.noise_lfsr = 1;
        self.env_period = 1;
        self.env_counter = 0;
        self.env_level = 0;
        self.env_attacking = false;
        self.env_holding = true;
    }

    /// Writes an SSG register (`0x00`..=`0x0F`).
    pub fn write_register(&mut self, reg: u8, val: u8) {
        let idx = (reg & 0x0F) as usize;
        let masked = match idx {
            0x01 | 0x03 | 0x05 | 0x0D => val & 0x0F,
            0x06 | 0x08..=0x0A => val & 0x1F,
            _ => val,
        };
        self.regs[idx] = masked;

        match idx {
            0x00..=0x05 => {
                let ch = idx >> 1;
                let lo = self.regs[ch * 2] as u16;
                let hi = (self.regs[ch * 2 + 1] & 0x0F) as u16;
                let p = (hi << 8) | lo;
                self.tone_period[ch] = if p == 0 { 1 } else { p };
            }
            0x06 => {
                self.noise_period = if masked == 0 { 1 } else { masked };
            }
            0x0B | 0x0C => {
                let p = ((self.regs[0x0C] as u16) << 8) | (self.regs[0x0B] as u16);
                self.env_period = if p == 0 { 1 } else { p };
            }
            0x0D => {
                self.restart_envelope(masked);
            }
            _ => {}
        }
    }

    /// Reads an SSG register (`0x00`..=`0x0F`).
    pub fn read_register(&self, reg: u8) -> u8 {
        self.regs[(reg & 0x0F) as usize]
    }

    /// Returns the current 4-bit envelope level (`0..=15`).
    pub fn envelope_level(&self) -> u8 {
        self.env_level
    }

    /// Returns the current 17-bit noise LFSR state.
    pub fn noise_lfsr(&self) -> u32 {
        self.noise_lfsr
    }

    fn restart_envelope(&mut self, shape: u8) {
        let attack = (shape & 0x04) != 0;
        self.env_counter = 0;
        self.env_attacking = attack;
        self.env_holding = false;
        self.env_level = if attack { 0 } else { 15 };
    }

    fn step_half_tick(&mut self) {
        for ch in 0..3 {
            self.tone_counter[ch] = self.tone_counter[ch].wrapping_add(1);
            if self.tone_counter[ch] >= self.tone_period[ch] {
                self.tone_counter[ch] = 0;
                self.tone_out[ch] = !self.tone_out[ch];
            }
        }

        self.half_div = !self.half_div;
        if self.half_div {
            // Noise and envelope counters run at half the tone toggle rate.
            self.noise_counter = self.noise_counter.wrapping_add(1);
            if self.noise_counter >= self.noise_period {
                self.noise_counter = 0;
                let feedback = (self.noise_lfsr ^ (self.noise_lfsr >> 3)) & 1;
                self.noise_lfsr = (self.noise_lfsr >> 1) | (feedback << 16);
            }

            self.env_counter = self.env_counter.wrapping_add(1);
            if self.env_counter >= self.env_period {
                self.env_counter = 0;
                self.step_envelope();
            }
        }
    }

    fn step_envelope(&mut self) {
        if self.env_holding {
            return;
        }
        let shape = self.regs[0x0D];
        let cont = (shape & 0x08) != 0;
        let alternate = (shape & 0x02) != 0;
        let hold = (shape & 0x01) != 0;

        if self.env_attacking {
            if self.env_level < 15 {
                self.env_level += 1;
            } else if !cont {
                self.env_level = 0;
                self.env_holding = true;
            } else if hold {
                if alternate {
                    self.env_level = 0;
                }
                self.env_holding = true;
            } else if alternate {
                self.env_attacking = false;
                self.env_level = 15;
            } else {
                self.env_level = 0;
            }
        } else if self.env_level > 0 {
            self.env_level -= 1;
        } else if !cont {
            self.env_level = 0;
            self.env_holding = true;
        } else if hold {
            if alternate {
                self.env_level = 15;
            }
            self.env_holding = true;
        } else if alternate {
            self.env_attacking = true;
            self.env_level = 0;
        } else {
            self.env_level = 15;
        }
    }

    /// Advances the SSG by one native OPN/OPNA FM sample tick (`55,466.67 Hz`)
    /// and returns the mixed mono SSG sample.
    pub fn tick(&mut self) -> i32 {
        self.clock_accum += 9;
        while self.clock_accum >= 2 {
            self.clock_accum -= 2;
            self.step_half_tick();
        }
        self.sample()
    }

    /// Computes the current mixed mono output sample across all 3 SSG channels.
    pub fn sample(&self) -> i32 {
        let mixer = self.regs[0x07];
        let noise_bit = (self.noise_lfsr & 1) != 0;
        let mut sum: i32 = 0;

        for ch in 0..3 {
            let tone_disabled = (mixer & (1 << ch)) != 0;
            let noise_disabled = (mixer & (1 << (ch + 3))) != 0;
            let amp_reg = self.regs[0x08 + ch];
            let level = if (amp_reg & 0x10) != 0 {
                self.env_level
            } else {
                amp_reg & 0x0F
            };
            let amp = SSG_VOL[level as usize] as i32;
            if amp == 0 {
                continue;
            }
            let gate = (self.tone_out[ch] || tone_disabled) && (noise_bit || noise_disabled);
            // Bipolar output centered around 0 avoids DC offset when mixed with FM.
            if gate {
                sum += amp;
            } else if !tone_disabled || !noise_disabled {
                sum -= amp;
            }
        }
        sum
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn register_readback_masks_unused_bits() {
        let mut ssg = Ssg::new();
        ssg.write_register(0x00, 0xA5);
        assert_eq!(ssg.read_register(0x00), 0xA5);
        ssg.write_register(0x01, 0xFF);
        assert_eq!(ssg.read_register(0x01), 0x0F);
        ssg.write_register(0x06, 0xFF);
        assert_eq!(ssg.read_register(0x06), 0x1F);
        ssg.write_register(0x08, 0xFF);
        assert_eq!(ssg.read_register(0x08), 0x1F);
        ssg.write_register(0x0D, 0xFF);
        assert_eq!(ssg.read_register(0x0D), 0x0F);
    }

    #[test]
    fn tone_generator_produces_expected_frequency() {
        let mut ssg = Ssg::new();
        // Period = 284 => 124,800 / 284 = 439.4 Hz (~A4)
        ssg.write_register(0x00, (284 & 0xFF) as u8);
        ssg.write_register(0x01, (284 >> 8) as u8);
        ssg.write_register(0x07, 0b0011_1110); // Enable tone A only
        ssg.write_register(0x08, 15); // Max volume

        let mut prev = ssg.tick();
        let mut rising_edges = 0u32;
        let samples = 55_467; // 1 second at native FM rate
        for _ in 0..samples {
            let cur = ssg.tick();
            if prev <= 0 && cur > 0 {
                rising_edges += 1;
            }
            prev = cur;
        }
        // Expect ~439 Hz within +-2 Hz
        assert!(
            (437..=442).contains(&rising_edges),
            "expected ~439 Hz, got {rising_edges} Hz"
        );
    }

    #[test]
    fn noise_lfsr_advances_and_varies_output() {
        let mut ssg = Ssg::new();
        ssg.write_register(0x06, 1);
        ssg.write_register(0x07, 0b0011_0111); // Enable noise A only
        ssg.write_register(0x08, 15);

        let initial_lfsr = ssg.noise_lfsr();
        let mut saw_pos = false;
        let mut saw_neg = false;
        for _ in 0..500 {
            let s = ssg.tick();
            if s > 0 {
                saw_pos = true;
            } else if s < 0 {
                saw_neg = true;
            }
        }
        assert_ne!(ssg.noise_lfsr(), initial_lfsr);
        assert!(saw_pos && saw_neg);
    }

    #[test]
    fn all_16_envelope_shapes_behave_per_datasheet() {
        for shape in 0u8..16 {
            let mut ssg = Ssg::new();
            ssg.write_register(0x0B, 1);
            ssg.write_register(0x0C, 0);
            ssg.write_register(0x0D, shape);

            let start = ssg.envelope_level();
            let attack = (shape & 0x04) != 0;
            assert_eq!(start, if attack { 0 } else { 15 });

            // Advance enough ticks to pass several full 16-step envelope cycles.
            let mut levels = [0u8; 64];
            for slot in &mut levels {
                ssg.tick();
                *slot = ssg.envelope_level();
            }

            let cont = (shape & 0x08) != 0;
            let alt = (shape & 0x02) != 0;
            let hold = (shape & 0x01) != 0;
            let last = levels[63];

            if !cont {
                assert_eq!(last, 0, "shape {shape} (CONT=0) should end at 0");
            } else if hold {
                let expected_hold = if attack ^ alt { 15 } else { 0 };
                assert_eq!(
                    last, expected_hold,
                    "shape {shape} (HOLD=1) should hold at {expected_hold}"
                );
            } else {
                // Repeating shape: verify non-constant across the second half.
                let min_l = levels[32..].iter().copied().min().unwrap();
                let max_l = levels[32..].iter().copied().max().unwrap();
                assert!(
                    max_l > min_l,
                    "shape {shape} (repeating) should oscillate, got {min_l}..={max_l}"
                );
            }
        }
    }
}
