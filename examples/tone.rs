//! Render a two-operator FM note to a new stereo PCM WAV file.

use opn2::{ChipVariant, Opn2};
use std::fs::File;
use std::io::{self, BufWriter, Write};

const RATE: u32 = 48_000;
const FRAMES: usize = RATE as usize;

fn play_note() -> Vec<[f32; 2]> {
    let mut chip = Opn2::new(ChipVariant::Ym3438Cmos);

    // Algorithm 4 routes S1 into S2. Leave S3 and S4 keyed off.
    // The operator offsets in register order are S1, S3, S2, S4.
    chip.write_register(0, 0xB0, 4);
    chip.write_register(0, 0xB4, 0xC0); // both speakers
    for (offset, multiple, attenuation) in [(0, 2, 24), (8, 1, 0)] {
        chip.write_register(0, 0x30 + offset, multiple);
        chip.write_register(0, 0x40 + offset, attenuation);
        chip.write_register(0, 0x50 + offset, 0x1F); // fast attack
        chip.write_register(0, 0x80 + offset, 0x0C); // release rate
    }

    // Block 4, F-number 0x43B, roughly 440 Hz at the default clock.
    // The low byte commits the pitch, so write the high byte first.
    chip.write_register(0, 0xA4, 0x24);
    chip.write_register(0, 0xA0, 0x3B);
    let mut frames = vec![[0.0; 2]; FRAMES];
    let (held, release) = frames.split_at_mut(FRAMES * 3 / 4);
    chip.write_register(0, 0x28, 0x30); // key on S1 and S2 of channel 1
    chip.render_stereo_f32(RATE, held);
    chip.write_register(0, 0x28, 0x00); // key off
    chip.render_stereo_f32(RATE, release);
    frames
}

fn main() -> io::Result<()> {
    let mut args = std::env::args_os().skip(1);
    let Some(path) = args.next().filter(|_| args.next().is_none()) else {
        return Err(io::Error::new(
            io::ErrorKind::InvalidInput,
            "usage: cargo run --release --example tone -- tone.wav",
        ));
    };
    let mut out = BufWriter::new(File::create_new(path)?);
    let frames = play_note();
    let data_len = u32::try_from(frames.len() * 4).expect("one second fits in a WAV file");
    out.write_all(b"RIFF")?;
    out.write_all(&(36 + data_len).to_le_bytes())?;
    out.write_all(b"WAVEfmt ")?;
    out.write_all(&16_u32.to_le_bytes())?; // PCM format chunk size
    out.write_all(&1_u16.to_le_bytes())?; // linear PCM
    out.write_all(&2_u16.to_le_bytes())?; // stereo
    out.write_all(&RATE.to_le_bytes())?;
    out.write_all(&(RATE * 4).to_le_bytes())?;
    out.write_all(&4_u16.to_le_bytes())?; // bytes per frame
    out.write_all(&16_u16.to_le_bytes())?; // bits per sample
    out.write_all(b"data")?;
    out.write_all(&data_len.to_le_bytes())?;
    for sample in frames.into_iter().flatten() {
        out.write_all(&((sample * 32768.0).round() as i16).to_le_bytes())?;
    }
    out.flush()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_note_sounds_on_both_sides_then_releases() {
        let frames = play_note();
        assert_eq!(frames.len(), FRAMES);
        assert!(frames.iter().all(|[l, r]| l == r && l.is_finite()));
        let body = &frames[FRAMES / 4..FRAMES / 2];
        assert!(body.iter().any(|[l, _]| *l > 0.05));
        assert!(body.iter().any(|[l, _]| *l < -0.05));
        assert!(frames[FRAMES - 512..].iter().all(|[l, _]| *l == 0.0));
    }
}
