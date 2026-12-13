# ym-opn

**Pure Rust, zero-dependency, `no_std`-compatible clean-room model of the Yamaha YM2203 (OPN) and YM2608 (OPNA) sound chips.**

[![License](https://img.shields.io/badge/license-MIT%2FApache--2.0-blue.svg)](#license)
[![no_std](https://img.shields.io/badge/no__std-compatible-success.svg)](#features)

`ym-opn` implements both the **Yamaha YM2203 (OPN, PC-9801-26K)** and the **Yamaha YM2608 (OPNA, PC-9801-86)** on top of one shared 4-operator FM, SSG, Timer, and ADPCM core. It exposes the hardware register-latched bus (`0x188`/`0x18A` and YM2608 extended `0x18C`/`0x18E`) and renders stereo 16-bit PCM directly from register writes.

All synthesis tables (quarter-wave log-sine, base-2 exponential attenuation, 3 dB/step SSG volume, ADPCM-A step table) are derived from mathematical definitions at initialization time. No copyrighted Yamaha rhythm ROM data is embedded.

---

## Features

- **Zero dependencies**: `[dependencies]` is empty.
- **`#![no_std]`**: `default = ["std"]`, `std = ["alloc"]`, `alloc = []`; both `Ym2203` and `Ym2608` run without an allocator (`Ym2608::attach_adpcm_b_ram` is an optional convenience under `alloc`).
- **`#![forbid(unsafe_code)]`** and **`#![warn(missing_docs)]`**.
- **Shared 4-operator FM core**: 3 channels (YM2203) or 6 stereo channels (YM2608), 8 algorithms (`CON` 0–7), Operator 1 self-feedback (`FB` 0–7), 20-bit phase generator (`F-Num`, `Block`, `DT1`, `MUL`, Key Code), Channel 3 Special & CSM modes, 10-bit ADSR + `SSG-EG`, YM2608 LFO (`0x22` AM/PM) and L/R panning (`0xB4`–`0xB6`).
- **Embedded 3-channel SSG (`0x00`–`0x0F`)**: 12-bit square-wave tone channels, 17-bit LFSR noise (`x^17 + x^3 + 1`), mixer, 4-bit volume / envelope select, and 16-bit hardware envelope generator with all 16 shapes.
- **Dual interval timers (`0x24`–`0x27`)**: 10-bit Timer A, 8-bit prescaled Timer B, overflow flags, IRQ line state, and CSM auto-key-on.
- **YM2608 ADPCM-A & ADPCM-B**: 6-channel rhythm engine accepting caller-supplied PCM16 or 4-bit ADPCM-A slices (`AdpcmARom`), and 1-channel Delta-T variable-rate ADPCM-B engine operating on caller-supplied RAM (`&[u8]` / `&mut [u8]`).

---

## Quickstart

```rust
use ym_opn::Ym2608;

let mut chip = Ym2608::with_sample_rate(44_100);

// Retail PC-98 OPNA probe: register 0xFF returns 0x01
chip.write_address(0xFF);
assert_eq!(chip.read_data(), 0x01);

// Configure SSG channel A (~439 Hz square wave)
chip.write_address(0x00); chip.write_data(0x1C);
chip.write_address(0x01); chip.write_data(0x01);
chip.write_address(0x07); chip.write_data(0x3E);
chip.write_address(0x08); chip.write_data(0x0F);

let mut stereo = [0i16; 256];
chip.render_stereo(&mut stereo);
assert!(stereo.iter().any(|&s| s != 0));
```

---

## Accuracy, honestly

| Part | Status | Source |
| --- | --- | --- |
| Register layout, address latches, YM2203 vs YM2608 `0xFF` ID probe (`0x00` vs `0x01`), SSG readback | **datasheet-exact** | Yamaha YM2203 / YM2608 Application Manuals; PC-98 retail probe behavior |
| Timer A (`1024 - TA` FM ticks) and Timer B (`(256 - TB) * 16` FM ticks) overflow timing, status/reset bits, CSM trigger | **datasheet-exact** | Yamaha YM2203 / YM2608 Application Manuals |
| SSG tone period (`124,800 / TP` Hz), 17-bit LFSR noise (`x^17 + x^3 + 1`), all 16 envelope shapes | **datasheet-exact** | GI AY-3-8910 / YM2149 datasheets |
| FM 8 algorithms, Op 1 feedback, 20-bit phase generator, Key Code, 10-bit log-sin / exp attenuation | **formula-derived** | Yamaha OPN/OPNA mathematical definitions (computed in pure Rust) |
| FM ADSR rate scheduling, `DT1` detune curve, `SSG-EG` wrap/invert/hold, YM2608 LFO AM/PM depth | **modelled** | Datasheet functional descriptions; not yet cycle-verified against silicon decaps |
| ADPCM-A 6-ch rhythm (`18.5 kHz` ÷3 prescaler, 49-step `16 * 1.1^i` decoder) | **modelled, BYO ROM** | Yamaha ADPCM-A specification; zero copyrighted rhythm ROM bytes embedded |
| ADPCM-B Delta-T (`127..=24576` step range, `0.9..2.4` multipliers, linear interpolation, EOS/BRDY/ZERO flags) | **modelled** | Yamaha YM2608 Application Manual; 4-byte (`x8`) and 32-byte (`x1` DRAM) addressing |
| BUSY status bit 7 | **ready by default** | Defaults to `0` so register-stream callers without cycle-accurate waits do not stall; optional countdown via `Timers::set_busy_ticks` |
| Output resampling (`render_stereo`) | **modelled** | Exact rational box-averaging accumulator from `55,466.67 Hz` to target sample rate |

Nothing here was measured on real Yamaha silicon. Clean-room implementation derived solely from public datasheets and standard DSP mathematics.

---

## License

Licensed under either of:
- Apache License, Version 2.0 ([LICENSE-APACHE](LICENSE-APACHE))
- MIT license ([LICENSE-MIT](LICENSE-MIT))
