//! Shared 4-operator FM synthesis core for Yamaha YM2203 (3-ch OPN) and YM2608 (6-ch OPNA).
//!
//! Implements:
//! - 20-bit phase generator with 11-bit F-Number, 3-bit Block, Detune (`DT1`),
//!   Multiplier (`MUL`), Key Code, and Channel 3 Special / CSM per-operator frequencies.
//! - 10-bit ADSR envelope generator (`AR`, `D1R`, `D1L`, `D2R`, `RR`, `KS`, `TL`)
//!   and `SSG-EG` (`0x90`–`0x9F`).
//! - All 8 Yamaha 4-operator algorithms (`CON` 0..7) and Operator 1 self-feedback (`FB` 0..7).
//! - YM2608 LFO (`0x22`) with AM (`AMS` + per-op `AM`) and PM (`PMS`), plus L/R stereo panning (`0xB4`–`0xB6`).

use crate::tables::eval_operator;
use crate::timers::Ch3Mode;

/// Maximum FM channel count supported by the shared core (6 for YM2608).
pub const MAX_FM_CHANNELS: usize = 6;

/// Envelope generator state for a single FM operator.
#[derive(Copy, Clone, Debug, Eq, PartialEq)]
pub enum EgState {
    /// Attack phase: attenuation decreases exponentially toward 0.
    Attack,
    /// Primary decay phase: attenuation increases toward `D1L` sustain level.
    Decay,
    /// Secondary decay (sustain) phase: attenuation increases at `D2R` toward silence.
    Sustain,
    /// Release phase after key-off: attenuation increases at `RR` toward silence.
    Release,
    /// Fully attenuated / inactive.
    Off,
}

/// Single FM operator state.
#[derive(Clone, Debug)]
pub struct FmOperator {
    // Registers
    dt1: u8,
    mul: u8,
    tl: u8,
    ks: u8,
    ar: u8,
    am_enable: bool,
    d1r: u8,
    d2r: u8,
    d1l: u8,
    rr: u8,
    ssg_eg: u8,

    // Phase generator
    phase_acc: u32,

    // Envelope generator
    eg_state: EgState,
    eg_atten: u16, // 0..=1023 (10-bit, 0 = max volume, 1023 = silence)
    key_on: bool,
    ssg_inverted: bool,
    ssg_holding: bool,
}

impl Default for FmOperator {
    fn default() -> Self {
        Self::new()
    }
}

impl FmOperator {
    /// Creates a silent operator in reset state.
    pub fn new() -> Self {
        Self {
            dt1: 0,
            mul: 0,
            tl: 0x7F,
            ks: 0,
            ar: 0,
            am_enable: false,
            d1r: 0,
            d2r: 0,
            d1l: 0,
            rr: 0,
            ssg_eg: 0,
            phase_acc: 0,
            eg_state: EgState::Off,
            eg_atten: 1023,
            key_on: false,
            ssg_inverted: false,
            ssg_holding: false,
        }
    }

    /// Returns the current envelope state.
    pub fn eg_state(&self) -> EgState {
        self.eg_state
    }

    /// Returns the current 10-bit envelope attenuation (`0` = loudest, `1023` = silent).
    pub fn eg_attenuation(&self) -> u16 {
        self.eg_atten
    }

    fn sustain_level_atten(&self) -> u16 {
        if self.d1l == 15 {
            992
        } else {
            (self.d1l as u16) << 5
        }
    }

    fn key_on(&mut self, key_code: u8) {
        if self.key_on {
            return;
        }
        self.key_on = true;
        self.phase_acc = 0;
        self.ssg_inverted = false;
        self.ssg_holding = false;
        let eff_ar = effective_rate(self.ar, self.ks, key_code);
        if eff_ar >= 62 {
            self.eg_atten = 0;
            self.eg_state = EgState::Decay;
        } else {
            self.eg_state = EgState::Attack;
        }
    }

    fn key_off(&mut self) {
        if !self.key_on {
            return;
        }
        self.key_on = false;
        if self.eg_state != EgState::Off {
            let ssg_enabled = (self.ssg_eg & 0x08) != 0;
            if ssg_enabled && self.ssg_holding {
                let ssg_att = (self.ssg_eg & 0x04) != 0;
                if self.ssg_inverted ^ ssg_att {
                    self.eg_atten = 0;
                }
            } else if ssg_enabled && self.ssg_inverted && self.eg_atten < 512 {
                self.eg_atten = 512 - self.eg_atten;
            }
            self.ssg_inverted = false;
            self.ssg_holding = false;
            self.eg_state = EgState::Release;
        }
    }

    fn csm_key_on(&mut self, key_code: u8) {
        if !self.key_on {
            self.phase_acc = 0;
            self.ssg_inverted = false;
            self.ssg_holding = false;
            let eff_ar = effective_rate(self.ar, self.ks, key_code);
            if eff_ar >= 62 {
                self.eg_atten = 0;
                self.eg_state = EgState::Decay;
            } else {
                self.eg_state = EgState::Attack;
            }
        }
    }

    fn step_envelope(&mut self, eg_counter: u32, key_code: u8) {
        let ssg_enabled = (self.ssg_eg & 0x08) != 0;
        if ssg_enabled
            && self.ssg_holding
            && matches!(self.eg_state, EgState::Decay | EgState::Sustain)
        {
            self.eg_atten = 512;
            return;
        }

        match self.eg_state {
            EgState::Off => {
                self.eg_atten = 1023;
            }
            EgState::Attack => {
                let rate = effective_rate(self.ar, self.ks, key_code);
                let step = eg_rate_step(rate, eg_counter);
                if step > 0 {
                    let delta = ((self.eg_atten as u32 * step as u32) >> 4) + 1;
                    self.eg_atten = self.eg_atten.saturating_sub(delta as u16);
                    if self.eg_atten == 0 {
                        self.eg_state = EgState::Decay;
                    }
                }
            }
            EgState::Decay => {
                let sl = self.sustain_level_atten();
                if self.eg_atten >= sl {
                    self.eg_state = EgState::Sustain;
                } else {
                    let rate = effective_rate(self.d1r, self.ks, key_code);
                    let mut step = eg_rate_step(rate, eg_counter);
                    if ssg_enabled {
                        step = step.saturating_mul(4);
                    }
                    self.eg_atten = (self.eg_atten + step as u16).min(1023);
                    if self.eg_atten >= sl {
                        self.eg_state = EgState::Sustain;
                    }
                }
            }
            EgState::Sustain => {
                let rate = effective_rate(self.d2r, self.ks, key_code);
                let mut step = eg_rate_step(rate, eg_counter);
                if ssg_enabled {
                    step = step.saturating_mul(4);
                }
                self.eg_atten = (self.eg_atten + step as u16).min(1023);
                if !ssg_enabled && self.eg_atten >= 1023 {
                    self.eg_state = EgState::Off;
                }
            }
            EgState::Release => {
                // 4-bit RR maps to 5-bit rate (rr * 2 + 1)
                let rr_5bit = (self.rr << 1) | 1;
                let rate = effective_rate(rr_5bit, self.ks, key_code);
                let step = eg_rate_step(rate, eg_counter);
                self.eg_atten = (self.eg_atten + step as u16).min(1023);
                if self.eg_atten >= 1023 {
                    self.eg_state = EgState::Off;
                }
            }
        }

        // SSG-EG wrap / alternate / hold at attenuation 512 (0x200)
        if ssg_enabled
            && matches!(self.eg_state, EgState::Decay | EgState::Sustain)
            && self.eg_atten >= 512
        {
            let alt = (self.ssg_eg & 0x02) != 0;
            let hold = (self.ssg_eg & 0x01) != 0;
            if hold {
                if !self.ssg_holding {
                    if alt {
                        self.ssg_inverted = !self.ssg_inverted;
                    }
                    self.ssg_holding = true;
                }
                self.eg_atten = 512;
            } else {
                if alt {
                    self.ssg_inverted = !self.ssg_inverted;
                } else {
                    self.phase_acc = 0;
                }
                let eff_ar = effective_rate(self.ar, self.ks, key_code);
                if eff_ar >= 62 {
                    self.eg_atten = 0;
                    self.eg_state = EgState::Decay;
                } else {
                    self.eg_atten = 511;
                    self.eg_state = EgState::Attack;
                }
            }
        }
    }

    #[inline]
    fn step_phase(&mut self, fnum: u16, block: u8, key_code: u8, pm_offset: i32) {
        let fnum_mod = ((fnum as i32) + pm_offset).clamp(0, 2047) as u32;
        let base_inc = (fnum_mod << block) >> 1;
        let dt_delta = detune_delta(self.dt1, key_code);
        let detuned = (base_inc as i32 + dt_delta).max(0) as u32;
        let inc = if self.mul == 0 {
            detuned >> 1
        } else {
            detuned.wrapping_mul(self.mul as u32)
        };
        self.phase_acc = (self.phase_acc.wrapping_add(inc)) & 0x000F_FFFF;
    }

    #[inline]
    fn output(&self, phase_mod: i32, lfo_am: u16) -> i32 {
        let ssg_enabled = (self.ssg_eg & 0x08) != 0;
        let ssg_att = (self.ssg_eg & 0x04) != 0;
        let eg = if ssg_enabled && (self.ssg_inverted ^ ssg_att) {
            512u16.saturating_sub(self.eg_atten)
        } else {
            self.eg_atten
        };

        let am = if self.am_enable { lfo_am } else { 0 };
        // Combine 10-bit EG + 7-bit TL (<<3) + AM, then shift <<2 into 4.8 fixed point.
        let total_10bit = (eg as u32) + ((self.tl as u32) << 3) + (am as u32);
        if total_10bit >= 1023 {
            return 0;
        }
        let atten_4_8 = total_10bit << 2;
        let phase_10bit = ((self.phase_acc >> 10) as i32 + phase_mod) as u32 & 0x3FF;
        eval_operator(phase_10bit, atten_4_8)
    }
}

/// Computes the 5-bit OPN/OPNA Key Code from 11-bit F-Number and 3-bit Block.
#[inline]
fn compute_key_code(fnum: u16, block: u8) -> u8 {
    let f11 = ((fnum >> 10) & 1) as u8;
    let f10 = ((fnum >> 9) & 1) as u8;
    let f9 = ((fnum >> 8) & 1) as u8;
    let f8 = ((fnum >> 7) & 1) as u8;
    let n0 = (f11 & (f10 | f9 | f8)) | ((f11 ^ 1) & f10 & f9 & f8);
    ((block & 0x07) << 2) | (f11 << 1) | n0
}

/// Computes the effective 6-bit envelope rate (`0..=63`) with Key Scale Rate (`KS`).
#[inline]
fn effective_rate(base_rate: u8, ks: u8, key_code: u8) -> u8 {
    if base_rate == 0 {
        return 0;
    }
    let ksr = key_code >> (3 - (ks & 0x03));
    let r = (base_rate as u16) * 2 + (ksr as u16);
    r.min(63) as u8
}

/// Computes the envelope attenuation step for a given 6-bit effective rate and EG tick counter.
#[inline]
fn eg_rate_step(rate: u8, eg_counter: u32) -> u8 {
    if rate == 0 {
        return 0;
    }
    if rate >= 60 {
        return 8;
    }
    if rate >= 48 {
        let group = (rate - 48) >> 2; // 0, 1, 2
        let rem = (rate & 3) as u32;
        let base = 1u8 << group;
        let phase = eg_counter & 3;
        return if phase < rem { base * 2 } else { base };
    }
    let shift = 11 - (rate >> 2);
    let mask = (1u32 << shift) - 1;
    if (eg_counter & mask) != 0 {
        return 0;
    }
    let rem = rate & 3;
    let cycle = ((eg_counter >> shift) & 7) as u8;
    // 4..7 active ticks out of every 8 cycles for sub-rates 0..3.
    let active = match rem {
        0 => (cycle & 1) == 0,
        1 => (cycle & 1) == 0 || cycle == 5,
        2 => (cycle & 1) == 0 || cycle == 1 || cycle == 5,
        _ => cycle != 7,
    };
    u8::from(active)
}

/// Computes signed phase detune offset from `DT1` (3-bit) and 5-bit `key_code`.
#[inline]
fn detune_delta(dt1: u8, key_code: u8) -> i32 {
    let mag = (dt1 & 0x03) as i32;
    if mag == 0 {
        return 0;
    }
    let oct = ((key_code >> 2) & 0x07) as u32;
    let note = (key_code & 0x03) as i32;
    // Smooth exponential growth across octaves, matching OPN detune range (0..=22).
    let base = 1i32 << (oct >> 1);
    let scaled = ((base * mag * (4 + note)) + 2) >> 3;
    let clamped = scaled.clamp(1, 22);
    if (dt1 & 0x04) != 0 {
        -clamped
    } else {
        clamped
    }
}

/// Single 4-operator FM channel.
#[derive(Clone, Debug)]
pub struct FmChannel {
    /// Four operators in logical order: `[Op1(S1), Op2(S2), Op3(S3), Op4(S4)]`.
    ops: [FmOperator; 4],
    fnum: u16,
    block: u8,
    key_code: u8,
    fnum_hi_latch: u8,

    // Channel 3 Special Mode per-operator frequencies (only used on Ch 2)
    ch3_fnum: [u16; 3],
    ch3_block: [u8; 3],
    ch3_key_code: [u8; 3],
    ch3_hi_latch: [u8; 3],

    feedback: u8,
    algorithm: u8,
    pan_left: bool,
    pan_right: bool,
    ams: u8,
    pms: u8,

    // Op 1 self-feedback delay line
    op1_prev: [i32; 2],
}

impl Default for FmChannel {
    fn default() -> Self {
        Self::new()
    }
}

impl FmChannel {
    /// Creates a new FM channel in reset state (stereo L+R enabled).
    pub fn new() -> Self {
        Self {
            ops: [
                FmOperator::new(),
                FmOperator::new(),
                FmOperator::new(),
                FmOperator::new(),
            ],
            fnum: 0,
            block: 0,
            key_code: 0,
            fnum_hi_latch: 0,
            ch3_fnum: [0; 3],
            ch3_block: [0; 3],
            ch3_key_code: [0; 3],
            ch3_hi_latch: [0; 3],
            feedback: 0,
            algorithm: 0,
            pan_left: true,
            pan_right: true,
            ams: 0,
            pms: 0,
            op1_prev: [0; 2],
        }
    }

    /// Returns a reference to one of the 4 operators (`0..4`).
    pub fn operator(&self, idx: usize) -> &FmOperator {
        &self.ops[idx]
    }

    /// Returns the configured algorithm (`0..=7`).
    pub fn algorithm(&self) -> u8 {
        self.algorithm
    }

    /// Returns `(pan_left, pan_right)`.
    pub fn panning(&self) -> (bool, bool) {
        (self.pan_left, self.pan_right)
    }

    #[inline]
    fn op_freq_kc(&self, op_idx: usize, special_mode: bool) -> (u16, u8, u8) {
        if special_mode && op_idx < 3 {
            (
                self.ch3_fnum[op_idx],
                self.ch3_block[op_idx],
                self.ch3_key_code[op_idx],
            )
        } else {
            (self.fnum, self.block, self.key_code)
        }
    }

    fn key_on_mask(&mut self, mask: u8, special_mode: bool) {
        for op_idx in 0..4 {
            let (_, _, kc) = self.op_freq_kc(op_idx, special_mode);
            if (mask & (1 << op_idx)) != 0 {
                self.ops[op_idx].key_on(kc);
            } else {
                self.ops[op_idx].key_off();
            }
        }
    }

    fn csm_trigger(&mut self) {
        for op_idx in 0..4 {
            let (_, _, kc) = self.op_freq_kc(op_idx, true);
            self.ops[op_idx].csm_key_on(kc);
        }
    }

    fn step_envelopes(&mut self, eg_counter: u32, special_mode: bool) {
        for op_idx in 0..4 {
            let (_, _, kc) = self.op_freq_kc(op_idx, special_mode);
            self.ops[op_idx].step_envelope(eg_counter, kc);
        }
    }

    fn eval(&mut self, special_mode: bool, lfo_am_raw: u16, lfo_pm_raw: i32) -> (i32, i32) {
        // Short-circuit completely silent channels
        if self.ops[0].eg_state == EgState::Off
            && self.ops[1].eg_state == EgState::Off
            && self.ops[2].eg_state == EgState::Off
            && self.ops[3].eg_state == EgState::Off
        {
            self.op1_prev = [0; 2];
            return (0, 0);
        }

        // Compute channel LFO AM attenuation offset
        let lfo_am = match self.ams {
            0 => 0,
            1 => lfo_am_raw >> 3,
            2 => lfo_am_raw >> 1,
            _ => lfo_am_raw,
        };

        // Advance phase for each operator
        for op_idx in 0..4 {
            let (fnum, block, kc) = self.op_freq_kc(op_idx, special_mode);
            let pm_offset = if self.pms == 0 {
                0
            } else {
                let depth = 1i32 << (self.pms - 1);
                ((fnum as i32) * lfo_pm_raw * depth) >> 12
            };
            self.ops[op_idx].step_phase(fnum, block, kc, pm_offset);
        }

        // Operator 1 with self-feedback
        let fb_mod = if self.feedback == 0 {
            0
        } else {
            (self.op1_prev[0] + self.op1_prev[1]) >> (10 - self.feedback)
        };
        let o1 = self.ops[0].output(fb_mod, lfo_am);
        self.op1_prev[1] = self.op1_prev[0];
        self.op1_prev[0] = o1;

        // Modulation shift: 13-bit operator output -> 10-bit phase modulation
        let m1 = o1 >> 1;

        let out = match self.algorithm {
            // 0: 1 -> 2 -> 3 -> 4
            0 => {
                let o2 = self.ops[1].output(m1, lfo_am);
                let o3 = self.ops[2].output(o2 >> 1, lfo_am);
                self.ops[3].output(o3 >> 1, lfo_am)
            }
            // 1: (1 + 2) -> 3 -> 4
            1 => {
                let o2 = self.ops[1].output(0, lfo_am);
                let o3 = self.ops[2].output((o1 + o2) >> 1, lfo_am);
                self.ops[3].output(o3 >> 1, lfo_am)
            }
            // 2: (1 + (2 -> 3)) -> 4
            2 => {
                let o2 = self.ops[1].output(0, lfo_am);
                let o3 = self.ops[2].output(o2 >> 1, lfo_am);
                self.ops[3].output((o1 + o3) >> 1, lfo_am)
            }
            // 3: ((1 -> 2) + 3) -> 4
            3 => {
                let o2 = self.ops[1].output(m1, lfo_am);
                let o3 = self.ops[2].output(0, lfo_am);
                self.ops[3].output((o2 + o3) >> 1, lfo_am)
            }
            // 4: (1 -> 2) + (3 -> 4)
            4 => {
                let o2 = self.ops[1].output(m1, lfo_am);
                let o3 = self.ops[2].output(0, lfo_am);
                let o4 = self.ops[3].output(o3 >> 1, lfo_am);
                o2 + o4
            }
            // 5: 1 -> (2 + 3 + 4)
            5 => {
                let o2 = self.ops[1].output(m1, lfo_am);
                let o3 = self.ops[2].output(m1, lfo_am);
                let o4 = self.ops[3].output(m1, lfo_am);
                o2 + o3 + o4
            }
            // 6: (1 -> 2) + 3 + 4
            6 => {
                let o2 = self.ops[1].output(m1, lfo_am);
                let o3 = self.ops[2].output(0, lfo_am);
                let o4 = self.ops[3].output(0, lfo_am);
                o2 + o3 + o4
            }
            // 7: 1 + 2 + 3 + 4
            _ => {
                let o2 = self.ops[1].output(0, lfo_am);
                let o3 = self.ops[2].output(0, lfo_am);
                let o4 = self.ops[3].output(0, lfo_am);
                o1 + o2 + o3 + o4
            }
        };

        let l = if self.pan_left { out } else { 0 };
        let r = if self.pan_right { out } else { 0 };
        (l, r)
    }
}

/// Shared 4-operator FM engine supporting 3 channels (YM2203) or 6 channels (YM2608).
#[derive(Clone, Debug)]
pub struct FmCore {
    num_channels: usize,
    has_lfo_and_pan: bool,
    channels: [FmChannel; MAX_FM_CHANNELS],

    // Envelope generator prescaler (÷3) and tick counter
    eg_prescaler: u8,
    eg_counter: u32,

    // YM2608 LFO state (register 0x22)
    lfo_enabled: bool,
    lfo_rate: u8,
    lfo_prescaler: u16,
    lfo_step: u8, // 0..=127
}

impl FmCore {
    /// Creates a new FM core for `num_channels` (`3` for YM2203, `6` for YM2608).
    pub fn new(num_channels: usize, has_lfo_and_pan: bool) -> Self {
        let clamped = num_channels.clamp(1, MAX_FM_CHANNELS);
        Self {
            num_channels: clamped,
            has_lfo_and_pan,
            channels: [
                FmChannel::new(),
                FmChannel::new(),
                FmChannel::new(),
                FmChannel::new(),
                FmChannel::new(),
                FmChannel::new(),
            ],
            eg_prescaler: 0,
            eg_counter: 0,
            lfo_enabled: false,
            lfo_rate: 0,
            lfo_prescaler: 0,
            lfo_step: 0,
        }
    }

    /// Resets all channels, envelopes, phase accumulators, and LFO state.
    pub fn reset(&mut self) {
        for ch in &mut self.channels {
            *ch = FmChannel::new();
        }
        self.eg_prescaler = 0;
        self.eg_counter = 0;
        self.lfo_enabled = false;
        self.lfo_rate = 0;
        self.lfo_prescaler = 0;
        self.lfo_step = 0;
    }

    /// Returns a reference to FM channel `idx` (`0..num_channels`).
    pub fn channel(&self, idx: usize) -> Option<&FmChannel> {
        if idx < self.num_channels {
            Some(&self.channels[idx])
        } else {
            None
        }
    }

    /// Writes the YM2608 LFO register (`0x22`).
    pub fn write_lfo(&mut self, val: u8) {
        if !self.has_lfo_and_pan {
            return;
        }
        self.lfo_enabled = (val & 0x08) != 0;
        self.lfo_rate = val & 0x07;
        if !self.lfo_enabled {
            self.lfo_step = 0;
            self.lfo_prescaler = 0;
        }
    }

    /// Writes the Key-On / Key-Off register (`0x28`).
    pub fn write_key_on(&mut self, val: u8, ch3_mode: Ch3Mode) {
        let ch_bits = val & 0x07;
        let ch_idx = match ch_bits {
            0..=2 => ch_bits as usize,
            4..=6 => (ch_bits - 1) as usize, // Bank 1 channels 3..5
            _ => return,
        };
        if ch_idx >= self.num_channels {
            return;
        }
        let slot_mask = (val >> 4) & 0x0F;
        let special = ch_idx == 2 && ch3_mode != Ch3Mode::Normal;
        self.channels[ch_idx].key_on_mask(slot_mask, special);
    }

    /// Triggers CSM key-on on Channel 3 (called when Timer A overflows in CSM mode).
    pub fn trigger_csm(&mut self) {
        self.channels[2].csm_trigger();
    }

    /// Writes an FM register in `bank` (`0` = channels 0..2, `1` = channels 3..5).
    pub fn write_register(&mut self, bank: usize, reg: u8, val: u8) {
        let base_ch = bank * 3;
        if base_ch >= self.num_channels {
            return;
        }

        // Operator registers: 0x30..=0x9F
        if (0x30..=0x9F).contains(&reg) {
            let ch_off = (reg & 0x03) as usize;
            if ch_off == 3 {
                return;
            }
            let ch_idx = base_ch + ch_off;
            if ch_idx >= self.num_channels {
                return;
            }
            // Yamaha slot order in register space: +0=S1(0), +4=S3(2), +8=S2(1), +12=S4(3)
            let slot_bits = (reg >> 2) & 0x03;
            let op_idx = match slot_bits {
                0 => 0,
                1 => 2,
                2 => 1,
                _ => 3,
            };
            let op = &mut self.channels[ch_idx].ops[op_idx];
            match reg & 0xF0 {
                0x30 => {
                    op.dt1 = (val >> 4) & 0x07;
                    op.mul = val & 0x0F;
                }
                0x40 => {
                    op.tl = val & 0x7F;
                }
                0x50 => {
                    op.ks = (val >> 6) & 0x03;
                    op.ar = val & 0x1F;
                }
                0x60 => {
                    op.am_enable = self.has_lfo_and_pan && (val & 0x80) != 0;
                    op.d1r = val & 0x1F;
                }
                0x70 => {
                    op.d2r = val & 0x1F;
                }
                0x80 => {
                    op.d1l = (val >> 4) & 0x0F;
                    op.rr = val & 0x0F;
                }
                0x90 => {
                    op.ssg_eg = val & 0x0F;
                    op.ssg_holding = false;
                }
                _ => {}
            }
            return;
        }

        // Channel frequency & algorithm registers: 0xA0..=0xB6
        match reg {
            0xA0..=0xA2 => {
                let ch_idx = base_ch + (reg - 0xA0) as usize;
                if ch_idx < self.num_channels {
                    let ch = &mut self.channels[ch_idx];
                    ch.block = (ch.fnum_hi_latch >> 3) & 0x07;
                    ch.fnum = (((ch.fnum_hi_latch & 0x07) as u16) << 8) | (val as u16);
                    ch.key_code = compute_key_code(ch.fnum, ch.block);
                }
            }
            0xA4..=0xA6 => {
                let ch_idx = base_ch + (reg - 0xA4) as usize;
                if ch_idx < self.num_channels {
                    self.channels[ch_idx].fnum_hi_latch = val;
                }
            }
            // Channel 3 Special Mode per-operator frequencies (Bank 0 only):
            // 0xA9/0xAD => Op 1 (S1, idx 0)
            // 0xAA/0xAE => Op 2 (S2, idx 1)
            // 0xA8/0xAC => Op 3 (S3, idx 2)
            0xA8..=0xAA if bank == 0 => {
                let op_idx = match reg {
                    0xA9 => 0,
                    0xAA => 1,
                    _ => 2,
                };
                let ch = &mut self.channels[2];
                let hi = ch.ch3_hi_latch[op_idx];
                ch.ch3_block[op_idx] = (hi >> 3) & 0x07;
                ch.ch3_fnum[op_idx] = (((hi & 0x07) as u16) << 8) | (val as u16);
                ch.ch3_key_code[op_idx] =
                    compute_key_code(ch.ch3_fnum[op_idx], ch.ch3_block[op_idx]);
            }
            0xAC..=0xAE if bank == 0 => {
                let op_idx = match reg {
                    0xAD => 0,
                    0xAE => 1,
                    _ => 2,
                };
                self.channels[2].ch3_hi_latch[op_idx] = val;
            }
            0xB0..=0xB2 => {
                let ch_idx = base_ch + (reg - 0xB0) as usize;
                if ch_idx < self.num_channels {
                    let ch = &mut self.channels[ch_idx];
                    ch.feedback = (val >> 3) & 0x07;
                    ch.algorithm = val & 0x07;
                }
            }
            0xB4..=0xB6 if self.has_lfo_and_pan => {
                let ch_idx = base_ch + (reg - 0xB4) as usize;
                if ch_idx < self.num_channels {
                    let ch = &mut self.channels[ch_idx];
                    ch.pan_left = (val & 0x80) != 0;
                    ch.pan_right = (val & 0x40) != 0;
                    ch.ams = (val >> 4) & 0x03;
                    ch.pms = val & 0x07;
                }
            }
            _ => {}
        }
    }

    #[inline]
    fn step_lfo(&mut self) -> (u16, i32) {
        if !self.lfo_enabled {
            return (0, 0);
        }
        // Datasheet LFO frequencies: 3.98, 5.56, 6.02, 6.37, 6.88, 9.63, 48.1, 72.2 Hz
        // Divider in native FM ticks (55,467 Hz) per 1/128th LFO cycle:
        let period: u16 = match self.lfo_rate {
            0 => 109,
            1 => 78,
            2 => 72,
            3 => 68,
            4 => 63,
            5 => 45,
            6 => 9,
            _ => 6,
        };
        self.lfo_prescaler += 1;
        if self.lfo_prescaler >= period {
            self.lfo_prescaler = 0;
            self.lfo_step = (self.lfo_step + 1) & 0x7F;
        }

        // Triangle AM waveform: 0..=126
        let am = if self.lfo_step < 64 {
            (self.lfo_step as u16) * 2
        } else {
            ((127 - self.lfo_step) as u16) * 2
        };

        // Signed triangle PM waveform: -32..=+32
        let pm = if self.lfo_step < 32 {
            self.lfo_step as i32
        } else if self.lfo_step < 96 {
            64 - self.lfo_step as i32
        } else {
            self.lfo_step as i32 - 128
        };

        (am, pm)
    }

    /// Advances the FM engine by one native sample tick (`55,466.67 Hz`) and
    /// returns the stereo mixed `(left, right)` sum across all active FM channels.
    pub fn tick(&mut self, ch3_mode: Ch3Mode) -> (i32, i32) {
        // Step envelope generators every 3 FM samples
        self.eg_prescaler += 1;
        if self.eg_prescaler >= 3 {
            self.eg_prescaler = 0;
            self.eg_counter = self.eg_counter.wrapping_add(1);
            for ch_idx in 0..self.num_channels {
                let special = ch_idx == 2 && ch3_mode != Ch3Mode::Normal;
                self.channels[ch_idx].step_envelopes(self.eg_counter, special);
            }
        }

        let (lfo_am, lfo_pm) = self.step_lfo();

        let mut left = 0i32;
        let mut right = 0i32;
        for ch_idx in 0..self.num_channels {
            let special = ch_idx == 2 && ch3_mode != Ch3Mode::Normal;
            let (l, r) = self.channels[ch_idx].eval(special, lfo_am, lfo_pm);
            left += l;
            right += r;
        }

        (left, right)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn configure_simple_voice(fm: &mut FmCore, ch: u8, algo: u8, fb: u8) {
        let bank = (ch / 3) as usize;
        let c = ch % 3;
        // Set all 4 operators to fast attack, moderate decay, audible level
        for slot in [0u8, 4, 8, 12] {
            fm.write_register(bank, 0x30 + slot + c, 0x01); // DT1=0, MUL=1
            fm.write_register(bank, 0x40 + slot + c, 0x10); // TL=16
            fm.write_register(bank, 0x50 + slot + c, 0x1F); // KS=0, AR=31 (instant attack)
            fm.write_register(bank, 0x60 + slot + c, 0x08); // D1R=8
            fm.write_register(bank, 0x70 + slot + c, 0x04); // D2R=4
            fm.write_register(bank, 0x80 + slot + c, 0x48); // D1L=4, RR=8
            fm.write_register(bank, 0x90 + slot + c, 0x00); // SSG-EG off
        }
        fm.write_register(bank, 0xB0 + c, (fb << 3) | algo);
        fm.write_register(bank, 0xA4 + c, 0x22); // Block 4, F-Num hi=2
        fm.write_register(bank, 0xA0 + c, 0x69); // F-Num lo=0x69 (~440 Hz)
    }

    #[test]
    fn adsr_envelope_progresses_attack_decay_sustain_release() {
        let mut fm = FmCore::new(3, false);
        fm.write_register(0, 0x3C, 0x01); // Op4 MUL=1
        fm.write_register(0, 0x4C, 0x00); // Op4 TL=0
        fm.write_register(0, 0x5C, 0x18); // Op4 AR=24 (audible attack ramp)
        fm.write_register(0, 0x6C, 0x18); // Op4 D1R=24
        fm.write_register(0, 0x7C, 0x10); // Op4 D2R=16
        fm.write_register(0, 0x8C, 0x4C); // Op4 D1L=4 (atten 128), RR=12
        fm.write_register(0, 0xB0, 0x07); // Algo 7 (all carriers)
        fm.write_register(0, 0xA4, 0x22);
        fm.write_register(0, 0xA0, 0x69);

        fm.write_key_on(0x80, Ch3Mode::Normal); // Key on Op4 on Ch 0
        assert_eq!(
            fm.channel(0).unwrap().operator(3).eg_state(),
            EgState::Attack
        );

        let mut saw_decay = false;
        let mut saw_sustain = false;
        for _ in 0..4000 {
            fm.tick(Ch3Mode::Normal);
            match fm.channel(0).unwrap().operator(3).eg_state() {
                EgState::Decay => saw_decay = true,
                EgState::Sustain => {
                    saw_sustain = true;
                    break;
                }
                _ => {}
            }
        }
        assert!(saw_decay, "should enter Decay after Attack");
        assert!(saw_sustain, "should enter Sustain after Decay reaches D1L");

        // Key off => Release => Off
        fm.write_key_on(0x00, Ch3Mode::Normal);
        assert_eq!(
            fm.channel(0).unwrap().operator(3).eg_state(),
            EgState::Release
        );
        for _ in 0..8000 {
            fm.tick(Ch3Mode::Normal);
            if fm.channel(0).unwrap().operator(3).eg_state() == EgState::Off {
                break;
            }
        }
        assert_eq!(fm.channel(0).unwrap().operator(3).eg_state(), EgState::Off);
    }

    #[test]
    fn all_8_algorithms_and_feedback_produce_nonzero_audio() {
        for algo in 0u8..8 {
            let mut fm = FmCore::new(3, false);
            configure_simple_voice(&mut fm, 0, algo, 5);
            fm.write_key_on(0xF0, Ch3Mode::Normal);

            let mut max_abs = 0i32;
            for _ in 0..512 {
                let (l, r) = fm.tick(Ch3Mode::Normal);
                assert_eq!(l, r);
                max_abs = max_abs.max(l.abs());
            }
            assert!(max_abs > 100, "algorithm {algo} produced silence");
        }
    }

    #[test]
    fn stereo_panning_and_lfo_work_on_opna() {
        let mut fm = FmCore::new(6, true);
        configure_simple_voice(&mut fm, 0, 7, 0);
        // Pan left only (L=1, R=0)
        fm.write_register(0, 0xB4, 0x80);
        fm.write_key_on(0xF0, Ch3Mode::Normal);

        let mut left_energy = 0i64;
        let mut right_energy = 0i64;
        for _ in 0..256 {
            let (l, r) = fm.tick(Ch3Mode::Normal);
            left_energy += l.abs() as i64;
            right_energy += r.abs() as i64;
        }
        assert!(left_energy > 0);
        assert_eq!(right_energy, 0);

        // Pan right only (L=0, R=1) + enable LFO
        fm.write_lfo(0x0F); // Enable LFO at fastest rate (72.2 Hz)
        fm.write_register(0, 0xB4, 0x40 | 0x30 | 0x07); // R only, max AMS/PMS
        left_energy = 0;
        right_energy = 0;
        for _ in 0..256 {
            let (l, r) = fm.tick(Ch3Mode::Normal);
            left_energy += l.abs() as i64;
            right_energy += r.abs() as i64;
        }
        assert_eq!(left_energy, 0);
        assert!(right_energy > 0);
    }

    #[test]
    fn ch3_special_mode_uses_per_operator_frequencies() {
        let mut fm = FmCore::new(3, false);
        configure_simple_voice(&mut fm, 2, 7, 0);
        // Set Ch3 base frequency to 0, but set Op1 (0xA9/0xAD) to audible pitch
        fm.write_register(0, 0xA6, 0x00);
        fm.write_register(0, 0xA2, 0x00);
        fm.write_register(0, 0xAD, 0x22);
        fm.write_register(0, 0xA9, 0x69);
        fm.write_key_on(0x12, Ch3Mode::Special); // Op1 on Ch3

        let mut peak = 0i32;
        for _ in 0..256 {
            let (l, _) = fm.tick(Ch3Mode::Special);
            peak = peak.max(l.abs());
        }
        assert!(peak > 100, "Ch3 special mode Op1 should oscillate");
    }

    #[test]
    fn ssg_eg_hold_alt_freezes_without_oscillating() {
        // Test both 0x0B (Enable + Alt + Hold, Attack=0 => holds at max volume)
        // and 0x0F (Enable + Attack + Alt + Hold => holds at silence).
        for (ssg_reg, expect_inverted) in [(0x0Bu8, true), (0x0Fu8, true)] {
            let mut fm = FmCore::new(3, false);
            fm.write_register(0, 0x3C, 0x01); // Op4 MUL=1
            fm.write_register(0, 0x4C, 0x00); // Op4 TL=0
            fm.write_register(0, 0x5C, 0x1F); // Op4 AR=31 (instant attack)
            fm.write_register(0, 0x6C, 0x1F); // Op4 D1R=31 (fast decay to 512)
            fm.write_register(0, 0x7C, 0x1F); // Op4 D2R=31
            fm.write_register(0, 0x8C, 0xFF); // Op4 D1L=15, RR=15
            fm.write_register(0, 0x9C, ssg_reg);
            fm.write_register(0, 0xB0, 0x07); // Algo 7
            fm.write_register(0, 0xA4, 0x22);
            fm.write_register(0, 0xA0, 0x69);

            fm.write_key_on(0x80, Ch3Mode::Normal); // Key on Op4 on Ch 0

            // Advance until SSG-EG reaches hold (eg_atten == 512)
            for _ in 0..2000 {
                fm.tick(Ch3Mode::Normal);
                if fm.channel(0).unwrap().operator(3).ssg_holding {
                    break;
                }
            }
            let op = fm.channel(0).unwrap().operator(3);
            assert!(op.ssg_holding, "SSG-EG {ssg_reg:#04X} should enter hold");
            assert_eq!(op.ssg_inverted, expect_inverted);
            assert_eq!(op.eg_attenuation(), 512);

            // Step 300 more FM ticks (100 EG ticks) and verify ssg_inverted and eg_atten stay frozen
            for _ in 0..300 {
                fm.tick(Ch3Mode::Normal);
                let op = fm.channel(0).unwrap().operator(3);
                assert!(op.ssg_holding);
                assert_eq!(
                    op.ssg_inverted, expect_inverted,
                    "SSG-EG {ssg_reg:#04X} must not oscillate while held"
                );
                assert_eq!(op.eg_attenuation(), 512);
            }
        }
    }
}
