//! Timer A (10-bit), Timer B (8-bit), mode/control (`0x27`), and status register.
//!
//! Timing is expressed in native OPN/OPNA FM sample clocks (`55,466.67 Hz`,
//! i.e. `YM2203_CLOCK / 72` or `YM2608_CLOCK / 144`):
//! - Timer A overflows every `1024 - TA` FM ticks (`18.03 us` .. `18.46 ms`).
//! - Timer B overflows every `(256 - TB) * 16` FM ticks (`288.46 us` .. `73.85 ms`).

/// Channel 3 operating mode selected by bits `[7:6]` of register `0x27`.
#[derive(Copy, Clone, Debug, Eq, PartialEq)]
pub enum Ch3Mode {
    /// Normal single-frequency mode (`00`).
    Normal,
    /// Per-operator independent frequency mode (`01` or `11`).
    Special,
    /// Composite Sine Mode (`10`): per-operator frequencies + auto key-on on Timer A overflow.
    Csm,
}

/// Overflow events produced during a single native FM clock tick.
#[derive(Copy, Clone, Debug, Default, Eq, PartialEq)]
pub struct TimerEvents {
    /// True if Timer A overflowed on this tick.
    pub timer_a_overflow: bool,
    /// True if Timer B overflowed on this tick.
    pub timer_b_overflow: bool,
}

/// OPN/OPNA dual interval timer block (`0x24`–`0x27`).
#[derive(Clone, Debug)]
pub struct Timers {
    // Reload registers
    ta_latch: u16,
    tb_latch: u8,

    // Running counters
    ta_counter: u16,
    tb_counter: u16,
    tb_prescaler: u8,

    // Control bits from reg 0x27
    load_a: bool,
    load_b: bool,
    enable_a: bool,
    enable_b: bool,
    ch3_mode: Ch3Mode,

    // Status bits (bit 0 = Timer A flag, bit 1 = Timer B flag)
    status_flags: u8,
    busy_ticks: u8,
}

impl Default for Timers {
    fn default() -> Self {
        Self::new()
    }
}

impl Timers {
    /// Creates a new timer block in reset state.
    pub fn new() -> Self {
        Self {
            ta_latch: 0,
            tb_latch: 0,
            ta_counter: 0,
            tb_counter: 0,
            tb_prescaler: 0,
            load_a: false,
            load_b: false,
            enable_a: false,
            enable_b: false,
            ch3_mode: Ch3Mode::Normal,
            status_flags: 0,
            busy_ticks: 0,
        }
    }

    /// Resets all timer registers, counters, and overflow flags.
    pub fn reset(&mut self) {
        *self = Self::new();
    }

    /// Writes register `0x24` (Timer A high 8 bits `[9:2]`).
    pub fn write_ta_hi(&mut self, val: u8) {
        self.ta_latch = (self.ta_latch & 0x0003) | ((val as u16) << 2);
    }

    /// Writes register `0x25` (Timer A low 2 bits `[1:0]`).
    pub fn write_ta_lo(&mut self, val: u8) {
        self.ta_latch = (self.ta_latch & 0x03FC) | ((val & 0x03) as u16);
    }

    /// Writes register `0x26` (Timer B 8-bit reload value).
    pub fn write_tb(&mut self, val: u8) {
        self.tb_latch = val;
    }

    /// Writes register `0x27` (Channel 3 mode, timer load/enable/reset).
    pub fn write_control(&mut self, val: u8) {
        self.ch3_mode = match (val >> 6) & 0x03 {
            0 => Ch3Mode::Normal,
            2 => Ch3Mode::Csm,
            _ => Ch3Mode::Special,
        };

        // Flag reset bits (bit 4 = Timer A, bit 5 = Timer B)
        if (val & 0x10) != 0 {
            self.status_flags &= !0x01;
        }
        if (val & 0x20) != 0 {
            self.status_flags &= !0x02;
        }

        // IRQ/flag enable bits (bit 2 = Timer A, bit 3 = Timer B)
        self.enable_a = (val & 0x04) != 0;
        self.enable_b = (val & 0x08) != 0;

        // Start/load bits (bit 0 = Timer A, bit 1 = Timer B)
        let new_load_a = (val & 0x01) != 0;
        if new_load_a && !self.load_a {
            self.ta_counter = self.ta_latch;
        }
        self.load_a = new_load_a;

        let new_load_b = (val & 0x02) != 0;
        if new_load_b && !self.load_b {
            self.tb_counter = self.tb_latch as u16;
            self.tb_prescaler = 0;
        }
        self.load_b = new_load_b;
    }

    /// Returns the current Channel 3 mode from register `0x27`.
    pub fn ch3_mode(&self) -> Ch3Mode {
        self.ch3_mode
    }

    /// Sets an optional BUSY countdown (in native FM ticks) reflected on status bit 7.
    pub fn set_busy_ticks(&mut self, ticks: u8) {
        self.busy_ticks = ticks;
    }

    /// Reads the base status byte: bit 7 = BUSY, bit 1 = Timer B flag, bit 0 = Timer A flag.
    pub fn status(&self) -> u8 {
        let busy = if self.busy_ticks > 0 { 0x80 } else { 0x00 };
        busy | (self.status_flags & 0x03)
    }

    /// Returns `true` if either Timer A or Timer B overflow flag is set.
    pub fn irq_pending(&self) -> bool {
        (self.status_flags & 0x03) != 0
    }

    /// Advances both timers by one native FM sample tick (`55,466.67 Hz`).
    pub fn tick(&mut self) -> TimerEvents {
        let mut events = TimerEvents::default();

        if self.busy_ticks > 0 {
            self.busy_ticks -= 1;
        }

        if self.load_a {
            self.ta_counter += 1;
            if self.ta_counter >= 1024 {
                self.ta_counter = self.ta_latch;
                events.timer_a_overflow = true;
                if self.enable_a {
                    self.status_flags |= 0x01;
                }
            }
        }

        if self.load_b {
            self.tb_prescaler += 1;
            if self.tb_prescaler >= 16 {
                self.tb_prescaler = 0;
                self.tb_counter += 1;
                if self.tb_counter >= 256 {
                    self.tb_counter = self.tb_latch as u16;
                    events.timer_b_overflow = true;
                    if self.enable_b {
                        self.status_flags |= 0x02;
                    }
                }
            }
        }

        events
    }

    /// Advances both timers by `native_ticks` native FM sample ticks (`55,466.67 Hz`)
    /// in O(1) time, matching the exact counter and overflow state of calling
    /// [`Self::tick`] `native_ticks` times.
    pub fn advance(&mut self, native_ticks: u32) -> TimerEvents {
        let mut events = TimerEvents::default();
        if native_ticks == 0 {
            return events;
        }

        let ticks = u64::from(native_ticks);

        if self.busy_ticks > 0 {
            let dec = native_ticks.min(u32::from(self.busy_ticks)) as u8;
            self.busy_ticks -= dec;
        }

        if self.load_a {
            let cur = u64::from(self.ta_counter);
            let latch = u64::from(self.ta_latch & 0x03FF);
            let rem = 1024u64.saturating_sub(cur).max(1);
            if ticks < rem {
                self.ta_counter = (cur + ticks) as u16;
            } else {
                let period = 1024 - latch;
                let after = (ticks - rem) % period;
                self.ta_counter = (latch + after) as u16;
                events.timer_a_overflow = true;
                if self.enable_a {
                    self.status_flags |= 0x01;
                }
            }
        }

        if self.load_b {
            let cur = u64::from(self.tb_counter) * 16 + u64::from(self.tb_prescaler);
            let latch = u64::from(self.tb_latch) * 16;
            let rem = 4096u64.saturating_sub(cur).max(1);
            if ticks < rem {
                let next = cur + ticks;
                self.tb_counter = (next / 16) as u16;
                self.tb_prescaler = (next % 16) as u8;
            } else {
                let period = 4096 - latch;
                let after = (ticks - rem) % period;
                let next = latch + after;
                self.tb_counter = (next / 16) as u16;
                self.tb_prescaler = (next % 16) as u8;
                events.timer_b_overflow = true;
                if self.enable_b {
                    self.status_flags |= 0x02;
                }
            }
        }

        events
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn timer_a_overflows_after_exact_tick_count() {
        let mut t = Timers::new();
        // TA = 1014 => overflows after 1024 - 1014 = 10 FM ticks.
        let ta = 1014u16;
        t.write_ta_hi((ta >> 2) as u8);
        t.write_ta_lo((ta & 0x03) as u8);
        t.write_control(0x05); // Load A + Enable A

        for i in 0..9 {
            let ev = t.tick();
            assert!(
                !ev.timer_a_overflow,
                "unexpected early overflow at tick {i}"
            );
            assert_eq!(t.status() & 0x01, 0);
        }
        let ev = t.tick();
        assert!(ev.timer_a_overflow);
        assert_eq!(t.status() & 0x01, 0x01);
        assert!(t.irq_pending());

        // Reset flag via bit 4 of reg 0x27
        t.write_control(0x15);
        assert_eq!(t.status() & 0x01, 0);
        assert!(!t.irq_pending());
    }

    #[test]
    fn timer_b_overflows_after_exact_prescaled_ticks() {
        let mut t = Timers::new();
        // TB = 254 => overflows after (256 - 254) * 16 = 32 FM ticks.
        t.write_tb(254);
        t.write_control(0x0A); // Load B + Enable B

        for i in 0..31 {
            let ev = t.tick();
            assert!(
                !ev.timer_b_overflow,
                "unexpected early overflow at tick {i}"
            );
            assert_eq!(t.status() & 0x02, 0);
        }
        let ev = t.tick();
        assert!(ev.timer_b_overflow);
        assert_eq!(t.status() & 0x02, 0x02);
        assert!(t.irq_pending());

        // Reset flag via bit 5 of reg 0x27
        t.write_control(0x2A);
        assert_eq!(t.status() & 0x02, 0);
        assert!(!t.irq_pending());
    }

    #[test]
    fn ch3_mode_decodes_bits_7_6() {
        let mut t = Timers::new();
        t.write_control(0x00);
        assert_eq!(t.ch3_mode(), Ch3Mode::Normal);
        t.write_control(0x40);
        assert_eq!(t.ch3_mode(), Ch3Mode::Special);
        t.write_control(0x80);
        assert_eq!(t.ch3_mode(), Ch3Mode::Csm);
        t.write_control(0xC0);
        assert_eq!(t.ch3_mode(), Ch3Mode::Special);
    }

    #[test]
    fn advance_matches_repeated_tick_across_boundaries_and_multi_overflows() {
        let mut fast = Timers::new();
        let mut slow = Timers::new();

        // TA = 1007 => period 17; TB = 251 => period 5 * 16 = 80; busy = 25 ticks.
        let ta = 1007u16;
        for t in [&mut fast, &mut slow] {
            t.write_ta_hi((ta >> 2) as u8);
            t.write_ta_lo((ta & 0x03) as u8);
            t.write_tb(251);
            t.write_control(0x0F); // Load + Enable A and B
            t.set_busy_ticks(25);
        }

        // Exercise 0, sub-period, exact boundary, multi-overflow, and arbitrary steps.
        for step in [0u32, 1, 7, 9, 1, 17, 63, 1, 1000, 13] {
            let ev_fast = fast.advance(step);
            let mut ev_slow = TimerEvents::default();
            for _ in 0..step {
                let e = slow.tick();
                ev_slow.timer_a_overflow |= e.timer_a_overflow;
                ev_slow.timer_b_overflow |= e.timer_b_overflow;
            }
            assert_eq!(ev_fast, ev_slow, "mismatch on step {step}");
            assert_eq!(
                fast.status(),
                slow.status(),
                "status mismatch on step {step}"
            );
            assert_eq!(fast.ta_counter, slow.ta_counter);
            assert_eq!(fast.tb_counter, slow.tb_counter);
            assert_eq!(fast.tb_prescaler, slow.tb_prescaler);
            assert_eq!(fast.busy_ticks, slow.busy_ticks);

            // Clear flags periodically to verify fresh overflow detection
            if (fast.status() & 0x03) != 0 {
                fast.write_control(0x3F);
                slow.write_control(0x3F);
            }
        }
    }
}
