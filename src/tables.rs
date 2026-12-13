//! Compile-time pure-math lookup tables for Yamaha OPN/OPNA synthesis (`no_std`).
//!
//! All tables (`LOG_SIN`, `EXP_ATTEN`, `SSG_VOL`, `ADPCM_A_STEP`) are computed at
//! compile time using 56-bit fractional (`Q56`) integer fixed-point math directly
//! from their mathematical definitions (quarter-wave logarithmic sine, base-2
//! exponential attenuation, 3 dB/step SSG volume, and `16 * 1.1^i` ADPCM-A step
//! sizes), avoiding both runtime `f64` code and per-instance struct storage.

const FRAC_BITS: u32 = 56;
const ONE: i128 = 1i128 << FRAC_BITS;
const HALF: i128 = 1i128 << (FRAC_BITS - 1);

// Mathematical constants in Q56 fixed point: round(c * 2^56).
const PI_Q: i128 = 226_375_608_064_910_080;
const LN_2_Q: i128 = 49_946_518_145_322_872;
const SQRT_2_Q: i128 = 101_904_826_760_412_368;
const FRAC_1_SQRT_2_Q: i128 = 50_952_413_380_206_176;

#[inline]
const fn mul_q(a: i128, b: i128) -> i128 {
    (a * b) >> FRAC_BITS
}

#[inline]
const fn div_q(a: i128, b: i128) -> i128 {
    (a << FRAC_BITS) / b
}

/// Computes `sin(x)` for `x` in `[0, pi/2]` (Q56) via Taylor series.
const fn sin_quarter_q(x: i128) -> i128 {
    let x2 = mul_q(x, x);
    let mut term = x;
    let mut sum = x;
    let mut n = 1i128;
    while n <= 9 {
        let denom = (2 * n) * (2 * n + 1);
        term = -mul_q(term, x2) / denom;
        sum += term;
        n += 1;
    }
    sum
}

/// Computes `ln(x)` for `x > 0` (Q56) via power-of-two range reduction and
/// `ln((1 + y) / (1 - y)) = 2 * (y + y^3/3 + y^5/5 + ...)`.
const fn ln_positive_q(mut x: i128) -> i128 {
    let mut k: i128 = 0;
    while x >= SQRT_2_Q {
        x >>= 1;
        k += 1;
    }
    while x < FRAC_1_SQRT_2_Q {
        x <<= 1;
        k -= 1;
    }
    let y = div_q(x - ONE, x + ONE);
    let y2 = mul_q(y, y);
    let mut power = y;
    let mut series = 0i128;
    let mut denom = 1i128;
    let mut i = 0u32;
    while i < 12 {
        series += power / denom;
        power = mul_q(power, y2);
        denom += 2;
        i += 1;
    }
    2 * series + k * LN_2_Q
}

/// Computes `2^x` for real `x` (Q56) via integer/fractional split and `exp` Taylor series.
const fn exp2_q(x: i128) -> i128 {
    let k = (x >> FRAC_BITS) as i32;
    let frac = x - ((k as i128) << FRAC_BITS);
    let z = mul_q(frac, LN_2_Q);
    let mut term = ONE;
    let mut sum = ONE;
    let mut n = 1i128;
    while n <= 16 {
        term = mul_q(term, z) / n;
        sum += term;
        n += 1;
    }
    if k >= 0 {
        sum << (k as u32)
    } else {
        sum >> ((-k) as u32)
    }
}

/// Rounds a non-negative Q56 value to the nearest `u16`.
const fn round_q_to_u16(val: i128) -> u16 {
    if val <= 0 {
        0
    } else {
        let rounded = (val + HALF) >> FRAC_BITS;
        if rounded >= u16::MAX as i128 {
            u16::MAX
        } else {
            rounded as u16
        }
    }
}

const fn build_log_sin() -> [u16; 256] {
    let mut table = [0u16; 256];
    let mut i = 0usize;
    while i < 256 {
        // angle = (i + 0.5) * pi / 512 = (2*i + 1) * pi / 1024
        let angle = ((2 * i + 1) as i128 * PI_Q) / 1024;
        let s = sin_quarter_q(angle);
        let log2_s = div_q(ln_positive_q(s), LN_2_Q);
        table[i] = round_q_to_u16(-log2_s * 256);
        i += 1;
    }
    table
}

const fn build_exp_atten() -> [u16; 256] {
    let mut table = [0u16; 256];
    let mut i = 0usize;
    while i < 256 {
        let exp_val = exp2_q(-((i as i128) * ONE) / 256) * 8192;
        table[i] = round_q_to_u16(exp_val);
        i += 1;
    }
    table
}

const fn build_ssg_vol(peak: i128) -> [i16; 16] {
    let mut table = [0i16; 16];
    let mut level = 1usize;
    while level < 16 {
        let atten_steps = (15 - level) as i128;
        let amp = peak * exp2_q(-(atten_steps * ONE) / 2);
        table[level] = ((amp + HALF) >> FRAC_BITS) as i16;
        level += 1;
    }
    table
}

const fn build_adpcm_a_step() -> [i32; 49] {
    let log2_1_1 = div_q(ln_positive_q((11 * ONE) / 10), LN_2_Q);
    let mut table = [16i32; 49];
    let mut i = 0usize;
    while i < 49 {
        let s = 16 * exp2_q((i as i128) * log2_1_1);
        table[i] = ((s + HALF) >> FRAC_BITS) as i32;
        i += 1;
    }
    table
}

/// Quarter-wave `-log2(sin((i + 0.5) * pi / 512)) * 256` in 4.8 fixed point.
pub(crate) const LOG_SIN: [u16; 256] = build_log_sin();

/// Fractional attenuation `round(2^(-i / 256) * 8192)` for `i in 0..256`.
pub(crate) const EXP_ATTEN: [u16; 256] = build_exp_atten();

/// 16-level SSG amplitude table (3 dB per step, peak = 3200, level 0 = mute).
pub(crate) const SSG_VOL: [i16; 16] = build_ssg_vol(3200);

/// 49-step Yamaha ADPCM-A step table: `round(16 * 1.1^i)`.
pub(crate) const ADPCM_A_STEP: [i32; 49] = build_adpcm_a_step();

/// Evaluates a 10-bit phase (`0..1024`) with a 12-bit 4.8 attenuation value,
/// returning a signed 14-bit operator sample in `[-8192, 8192]`.
#[inline]
pub(crate) fn eval_operator(phase_10bit: u32, atten_4_8: u32) -> i32 {
    let idx = (phase_10bit & 0x3FF) as usize;
    let negative = (idx & 0x200) != 0;
    let quarter = if (idx & 0x100) != 0 {
        255 - (idx & 0xFF)
    } else {
        idx & 0xFF
    };

    let total = atten_4_8.saturating_add(LOG_SIN[quarter] as u32);
    let shift = total >> 8;
    if shift >= 14 {
        return 0;
    }
    let mag = (EXP_ATTEN[(total & 0xFF) as usize] as i32) >> shift;
    if negative {
        -mag
    } else {
        mag
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const PI: f64 = core::f64::consts::PI;
    const LN_2: f64 = core::f64::consts::LN_2;

    fn sin_quarter(x: f64) -> f64 {
        let x2 = x * x;
        let mut term = x;
        let mut sum = x;
        let mut n = 1u32;
        while n <= 9 {
            let denom = ((2 * n) * (2 * n + 1)) as f64;
            term = -term * x2 / denom;
            sum += term;
            n += 1;
        }
        sum
    }

    fn ln_positive(mut x: f64) -> f64 {
        let mut k: i32 = 0;
        while x >= core::f64::consts::SQRT_2 {
            x *= 0.5;
            k += 1;
        }
        while x < core::f64::consts::FRAC_1_SQRT_2 {
            x *= 2.0;
            k -= 1;
        }
        let y = (x - 1.0) / (x + 1.0);
        let y2 = y * y;
        let mut power = y;
        let mut series = 0.0;
        let mut denom = 1.0;
        let mut i = 0u32;
        while i < 12 {
            series += power / denom;
            power *= y2;
            denom += 2.0;
            i += 1;
        }
        2.0 * series + (k as f64) * LN_2
    }

    fn exp2_approx(x: f64) -> f64 {
        let mut k = x as i32;
        if (k as f64) > x {
            k -= 1;
        }
        let frac = x - (k as f64);
        let z = frac * LN_2;
        let mut term = 1.0;
        let mut sum = 1.0;
        let mut n = 1u32;
        while n <= 16 {
            term *= z / (n as f64);
            sum += term;
            n += 1;
        }
        if k >= 0 {
            let mut scale = 1.0;
            let mut i = 0;
            while i < k {
                scale *= 2.0;
                i += 1;
            }
            sum * scale
        } else {
            let mut scale = 1.0;
            let mut i = 0;
            while i < -k {
                scale *= 0.5;
                i += 1;
            }
            sum * scale
        }
    }

    #[test]
    fn const_tables_match_f64_reference_exactly() {
        for i in 0..256 {
            let angle = ((i as f64) + 0.5) * (PI / 512.0);
            let s = sin_quarter(angle);
            let log2_s = ln_positive(s) / LN_2;
            let expected_log_sin = (-log2_s * 256.0 + 0.5) as u16;
            assert_eq!(LOG_SIN[i], expected_log_sin, "LOG_SIN mismatch at {i}");

            let expected_exp = (exp2_approx(-(i as f64) / 256.0) * 8192.0 + 0.5) as u16;
            assert_eq!(EXP_ATTEN[i], expected_exp, "EXP_ATTEN mismatch at {i}");
        }

        assert_eq!(SSG_VOL[0], 0);
        for (level, &actual) in SSG_VOL.iter().enumerate().skip(1) {
            let atten_steps = (15 - level) as f64;
            let expected = (3200.0 * exp2_approx(-0.5 * atten_steps) + 0.5) as i16;
            assert_eq!(actual, expected, "SSG_VOL mismatch at {level}");
        }

        let log2_1_1 = ln_positive(1.1) / LN_2;
        for (i, &actual) in ADPCM_A_STEP.iter().enumerate() {
            let expected = (16.0 * exp2_approx((i as f64) * log2_1_1) + 0.5) as i32;
            assert_eq!(actual, expected, "ADPCM_A_STEP mismatch at {i}");
        }
    }

    #[test]
    fn fm_tables_sine_symmetry_and_attenuation() {
        // Peak positive at quarter wave (phase 255 / 256)
        let pos_peak = eval_operator(255, 0);
        let neg_peak = eval_operator(255 + 512, 0);
        assert!(pos_peak > 8000);
        assert_eq!(pos_peak, -neg_peak);
        // 256 units of attenuation = 6 dB (halves amplitude)
        let half_peak = eval_operator(255, 256);
        assert!((half_peak * 2 - pos_peak).abs() <= 2);
        // Full attenuation produces silence
        assert_eq!(eval_operator(255, 14 * 256), 0);
    }

    #[test]
    fn ssg_volume_table_is_monotonic() {
        assert_eq!(SSG_VOL[0], 0);
        assert_eq!(SSG_VOL[15], 3200);
        for i in 1..15 {
            assert!(SSG_VOL[i] < SSG_VOL[i + 1]);
        }
    }
}
