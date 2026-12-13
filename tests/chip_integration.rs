//! Integration tests covering YM2203 (OPN) and YM2608 (OPNA) end-to-end behavior.

#![no_std]

use ym_opn::{AdpcmARom, RhythmSample, Ym2203, Ym2608, YM2608_ID_BYTE};

fn write_opn(chip: &mut Ym2203, reg: u8, val: u8) {
    chip.write_address(reg);
    chip.write_data(val);
}

fn write_opna_lo(chip: &mut Ym2608, reg: u8, val: u8) {
    chip.write_address(reg);
    chip.write_data(val);
}

fn write_opna_hi(chip: &mut Ym2608, reg: u8, val: u8) {
    chip.write_address_hi(reg);
    chip.write_data_hi(val);
}

#[test]
fn ym2203_vs_ym2608_hardware_id_probe() {
    let mut opn = Ym2203::new();
    let mut opna = Ym2608::new();

    // SSG register 0 readback works on both
    write_opn(&mut opn, 0x00, 0x5A);
    write_opna_lo(&mut opna, 0x00, 0x5A);
    assert_eq!(opn.read_data(), 0x5A);
    assert_eq!(opna.read_data(), 0x5A);

    // Register 0xFF distinguishes OPNA (0x01) from OPN (0x00)
    opn.write_address(0xFF);
    opna.write_address(0xFF);
    assert_eq!(opn.read_data(), 0x00);
    assert_eq!(opna.read_data(), YM2608_ID_BYTE);
}

#[test]
fn ym2203_fm_and_timers_csm_integration() {
    let mut opn = Ym2203::new();

    // Configure FM Channel 3 (index 2) Op 4 as pure sine carrier
    write_opn(&mut opn, 0x3E, 0x01); // Op4 Ch3 MUL=1
    write_opn(&mut opn, 0x4E, 0x00); // TL=0
    write_opn(&mut opn, 0x5E, 0x1F); // AR=31
    write_opn(&mut opn, 0x8E, 0x0F); // D1L=0, RR=15
    write_opn(&mut opn, 0xB2, 0x07); // Ch3 Algo 7
    write_opn(&mut opn, 0xA6, 0x22);
    write_opn(&mut opn, 0xA2, 0x69);

    // Configure Timer A for 8 ticks and enable CSM mode (bits [7:6] = 10 => 0x80)
    let ta = 1024u16 - 8;
    write_opn(&mut opn, 0x24, (ta >> 2) as u8);
    write_opn(&mut opn, 0x25, (ta & 3) as u8);
    write_opn(&mut opn, 0x27, 0x85); // CSM + Enable A + Load A

    // Before Timer A overflows, Ch3 is silent
    for _ in 0..7 {
        let (l, r) = opn.tick();
        assert_eq!(l, 0);
        assert_eq!(r, 0);
        assert!(!opn.irq_pending());
    }

    // Tick 8 overflows Timer A, sets IRQ, and auto-triggers CSM key-on
    let _ = opn.tick();
    assert!(opn.irq_pending());
    assert_eq!(opn.read_status() & 0x01, 0x01);

    // Subsequent ticks produce audible FM output from Ch3
    let mut peak = 0i16;
    for _ in 0..128 {
        let (l, r) = opn.tick();
        assert_eq!(l, r);
        peak = peak.max(l.saturating_abs());
    }
    assert!(peak > 500, "CSM should have keyed on Channel 3");
}

#[test]
fn ym2608_adpcm_a_rhythm_and_adpcm_b_delta_t_no_std() {
    let mut opna = Ym2608::with_sample_rate(44_100);

    // Caller-supplied synthetic rhythm kick slice (zero Yamaha ROM bytes)
    let kick: [i16; 16] = [
        0, 6000, 12000, 16000, 12000, 6000, 0, -6000, -12000, -16000, -12000, -6000, 0, 3000,
        -3000, 0,
    ];
    let mut rhythm = AdpcmARom::empty();
    rhythm.channels[0] = RhythmSample::Pcm16(&kick);

    // Trigger ADPCM-A BD (channel 0) panned Left only
    write_opna_lo(&mut opna, 0x11, 0x3F);
    write_opna_lo(&mut opna, 0x18, 0x9F); // L only, max level
    write_opna_lo(&mut opna, 0x10, 0x01); // Key-on BD

    // Caller-supplied ADPCM-B RAM buffer (written via CPU RAM transfer or directly)
    let mut adpcm_b_ram = [0u8; 128];
    for (i, slot) in adpcm_b_ram[0..32].iter_mut().enumerate() {
        *slot = if i % 2 == 0 { 0x35 } else { 0xBD };
    }

    // Configure ADPCM-B panned Right only
    write_opna_hi(&mut opna, 0x01, 0x44); // Right only, x8 RAM mode (4-byte unit)
    write_opna_hi(&mut opna, 0x02, 0x00);
    write_opna_hi(&mut opna, 0x03, 0x00);
    write_opna_hi(&mut opna, 0x04, 0x07); // Stop at byte 31
    write_opna_hi(&mut opna, 0x05, 0x00);
    write_opna_hi(&mut opna, 0x09, 0x00);
    write_opna_hi(&mut opna, 0x0A, 0x60); // Delta-N = 0x6000
    write_opna_hi(&mut opna, 0x0B, 0xFF); // Max volume
    write_opna_hi(&mut opna, 0x00, 0x80); // Start playback

    let mut out = [0i16; 256];
    opna.render_stereo_with_memory(&mut out, &rhythm, &adpcm_b_ram);

    let left_peak = out
        .chunks_exact(2)
        .map(|f| f[0].saturating_abs())
        .max()
        .unwrap_or(0);
    let right_peak = out
        .chunks_exact(2)
        .map(|f| f[1].saturating_abs())
        .max()
        .unwrap_or(0);

    assert!(left_peak > 0, "ADPCM-A BD should appear on left channel");
    assert!(
        right_peak > 0,
        "ADPCM-B Delta-T should appear on right channel"
    );
}
