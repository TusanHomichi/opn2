//! Render an uncompressed Mega Drive / Genesis `.vgm` file to a 16-bit stereo WAV file.
//!
//! Usage:
//! ```sh
//! cargo run --release --example vgm -- input.vgm output.wav [--ym2612|--ym3438] [--linear|--band-limited] [--rate 44100]
//! ```

use opn2::{ChipVariant, NTSC_MASTER_CLOCK_HZ, Opn2, ResampleMode};
use std::fs::{self, File};
use std::io::{self, BufWriter, Write};

const VGM_BASE_RATE: u32 = 44_100;

struct VgmHeader {
    ym2612_clock: u32,
    data_offset: usize,
}

fn read_u32_le(data: &[u8], offset: usize) -> Option<u32> {
    let bytes: [u8; 4] = data.get(offset..offset + 4)?.try_into().ok()?;
    Some(u32::from_le_bytes(bytes))
}

fn read_u16_le(data: &[u8], offset: usize) -> Option<u16> {
    let bytes: [u8; 2] = data.get(offset..offset + 2)?.try_into().ok()?;
    Some(u16::from_le_bytes(bytes))
}

fn parse_header(data: &[u8]) -> Result<VgmHeader, &'static str> {
    if data.len() < 0x40 || &data[0..4] != b"Vgm " {
        return Err("not an uncompressed VGM file (missing \"Vgm \" header)");
    }
    let version = read_u32_le(data, 0x08).ok_or("truncated VGM version")?;
    let raw_clock = read_u32_le(data, 0x2C).unwrap_or(0) & 0x3FFF_FFFF;
    let ym2612_clock = if raw_clock == 0 {
        NTSC_MASTER_CLOCK_HZ
    } else {
        raw_clock
    };
    let data_offset = if version >= 0x150 {
        let rel = read_u32_le(data, 0x34).unwrap_or(0) as usize;
        if rel == 0 { 0x40 } else { 0x34 + rel }
    } else {
        0x40
    };
    if data_offset > data.len() {
        return Err("VGM data offset points past end of file");
    }
    Ok(VgmHeader {
        ym2612_clock,
        data_offset,
    })
}

/// Renders an uncompressed `.vgm` byte stream into 16-bit stereo PCM frames at `output_rate_hz`.
fn render_vgm(
    data: &[u8],
    variant: ChipVariant,
    resample_mode: ResampleMode,
    output_rate_hz: u32,
) -> Result<Vec<[i16; 2]>, &'static str> {
    let header = parse_header(data)?;
    let mut chip = Opn2::new(variant)
        .with_master_clock(header.ym2612_clock)
        .with_resample_mode(resample_mode);

    let mut pcm_bank: Vec<u8> = Vec::new();
    let mut pcm_pos: usize = 0;
    let mut frames: Vec<[i16; 2]> = Vec::new();
    // Exact accumulator converting 44,100 Hz VGM waits into `output_rate_hz` frames.
    let mut wait_rem: u64 = 0;
    let mut pos = header.data_offset;

    let mut render_wait = |chip: &mut Opn2, vgm_samples: u32| {
        if vgm_samples == 0 {
            return;
        }
        let numer = u64::from(vgm_samples) * u64::from(output_rate_hz) + wait_rem;
        let out_frames = (numer / u64::from(VGM_BASE_RATE)) as usize;
        wait_rem = numer % u64::from(VGM_BASE_RATE);
        if out_frames > 0 {
            let start = frames.len();
            frames.resize(start + out_frames, [0; 2]);
            chip.render_stereo_i16(output_rate_hz, &mut frames[start..]);
        }
    };

    while pos < data.len() {
        let cmd = data[pos];
        pos += 1;
        match cmd {
            0x52 => {
                let reg = *data.get(pos).ok_or("truncated 0x52 command")?;
                let val = *data.get(pos + 1).ok_or("truncated 0x52 command")?;
                pos += 2;
                chip.write_register(0, reg, val);
            }
            0x53 => {
                let reg = *data.get(pos).ok_or("truncated 0x53 command")?;
                let val = *data.get(pos + 1).ok_or("truncated 0x53 command")?;
                pos += 2;
                chip.write_register(1, reg, val);
            }
            0x61 => {
                let wait = read_u16_le(data, pos).ok_or("truncated 0x61 wait")?;
                pos += 2;
                render_wait(&mut chip, u32::from(wait));
            }
            0x62 => render_wait(&mut chip, 735),
            0x63 => render_wait(&mut chip, 882),
            0x66 => break,
            0x67 => {
                let marker = *data.get(pos).ok_or("truncated data block")?;
                if marker != 0x66 {
                    return Err("invalid VGM data block marker");
                }
                let block_type = *data.get(pos + 1).ok_or("truncated data block")?;
                let block_len = read_u32_le(data, pos + 2).ok_or("truncated data block")? as usize;
                pos += 6;
                let block = data
                    .get(pos..pos + block_len)
                    .ok_or("truncated data block payload")?;
                if block_type == 0x00 {
                    pcm_bank.extend_from_slice(block);
                }
                pos += block_len;
            }
            0x70..=0x7F => {
                render_wait(&mut chip, u32::from(cmd - 0x70) + 1);
            }
            0x80..=0x8F => {
                if let Some(&sample) = pcm_bank.get(pcm_pos) {
                    chip.write_register(0, 0x2A, sample);
                    pcm_pos += 1;
                }
                render_wait(&mut chip, u32::from(cmd - 0x80));
            }
            0xE0 => {
                let offset = read_u32_le(data, pos).ok_or("truncated 0xE0 seek")? as usize;
                pos += 4;
                pcm_pos = offset;
            }
            // Non-YM2612 VGM commands skipped with their defined operand lengths.
            0x30..=0x3F | 0x4F | 0x50 => pos += 1,
            0x40..=0x4E | 0x51 | 0x54..=0x5F | 0xA0..=0xBF => pos += 2,
            0xC0..=0xDF => pos += 3,
            0xE1..=0xFF => pos += 4,
            0x90 | 0x91 | 0x95 => pos += 4,
            0x92 => pos += 5,
            0x93 => pos += 10,
            0x94 => pos += 1,
            0x68 => pos += 11,
            _ => return Err("unsupported VGM command"),
        }
    }
    Ok(frames)
}

fn write_wav(path: &str, rate_hz: u32, frames: &[[i16; 2]]) -> io::Result<()> {
    let mut out = BufWriter::new(File::create_new(path)?);
    let data_len = u32::try_from(frames.len() * 4)
        .map_err(|_| io::Error::new(io::ErrorKind::InvalidInput, "WAV exceeds 4 GiB"))?;
    out.write_all(b"RIFF")?;
    out.write_all(&(36 + data_len).to_le_bytes())?;
    out.write_all(b"WAVEfmt ")?;
    out.write_all(&16_u32.to_le_bytes())?;
    out.write_all(&1_u16.to_le_bytes())?;
    out.write_all(&2_u16.to_le_bytes())?;
    out.write_all(&rate_hz.to_le_bytes())?;
    out.write_all(&(rate_hz * 4).to_le_bytes())?;
    out.write_all(&4_u16.to_le_bytes())?;
    out.write_all(&16_u16.to_le_bytes())?;
    out.write_all(b"data")?;
    out.write_all(&data_len.to_le_bytes())?;
    for &[left, right] in frames {
        out.write_all(&left.to_le_bytes())?;
        out.write_all(&right.to_le_bytes())?;
    }
    out.flush()
}

fn main() -> io::Result<()> {
    let mut args = std::env::args().skip(1);
    let mut input = None;
    let mut output = None;
    let mut variant = ChipVariant::Ym2612Discrete;
    let mut resample_mode = ResampleMode::BandLimited;
    let mut rate_hz = 48_000u32;

    while let Some(arg) = args.next() {
        match arg.as_str() {
            "--ym2612" => variant = ChipVariant::Ym2612Discrete,
            "--ym3438" => variant = ChipVariant::Ym3438Cmos,
            "--linear" => resample_mode = ResampleMode::Linear,
            "--band-limited" => resample_mode = ResampleMode::BandLimited,
            "--rate" => {
                let raw = args.next().ok_or_else(|| {
                    io::Error::new(io::ErrorKind::InvalidInput, "missing value for --rate")
                })?;
                rate_hz = raw.parse().map_err(|_| {
                    io::Error::new(io::ErrorKind::InvalidInput, "invalid --rate value")
                })?;
                if rate_hz == 0 {
                    return Err(io::Error::new(
                        io::ErrorKind::InvalidInput,
                        "--rate must be positive",
                    ));
                }
            }
            _ if input.is_none() => input = Some(arg),
            _ if output.is_none() => output = Some(arg),
            _ => {
                return Err(io::Error::new(
                    io::ErrorKind::InvalidInput,
                    "usage: vgm <input.vgm> <output.wav> [--ym2612|--ym3438] [--linear|--band-limited] [--rate <hz>]",
                ));
            }
        }
    }

    let (Some(input), Some(output)) = (input, output) else {
        return Err(io::Error::new(
            io::ErrorKind::InvalidInput,
            "usage: vgm <input.vgm> <output.wav> [--ym2612|--ym3438] [--linear|--band-limited] [--rate <hz>]",
        ));
    };

    let data = fs::read(&input)?;
    let frames = render_vgm(&data, variant, resample_mode, rate_hz)
        .map_err(|msg| io::Error::new(io::ErrorKind::InvalidData, msg))?;
    write_wav(&output, rate_hz, &frames)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn synthetic_vgm() -> Vec<u8> {
        let mut vgm = vec![0u8; 0x40];
        vgm[0..4].copy_from_slice(b"Vgm ");
        vgm[0x08..0x0C].copy_from_slice(&0x150u32.to_le_bytes());
        vgm[0x2C..0x30].copy_from_slice(&NTSC_MASTER_CLOCK_HZ.to_le_bytes());
        vgm[0x34..0x38].copy_from_slice(&0x0Cu32.to_le_bytes()); // data starts at 0x40

        // PCM data block (type 0x00, 64 bytes of triangle wave).
        vgm.extend_from_slice(&[0x67, 0x66, 0x00]);
        vgm.extend_from_slice(&64u32.to_le_bytes());
        for i in 0..64u8 {
            let sample = if i < 32 {
                0x80 + i * 3
            } else {
                0x80 - (i - 32) * 3
            };
            vgm.push(sample);
        }

        // Program channel 1 FM sine and key on.
        for (reg, val) in [
            (0xB0, 0x07),
            (0xB4, 0xC0),
            (0x30, 0x01),
            (0x40, 0x10),
            (0x50, 0x1F),
            (0x80, 0x0F),
            (0xA4, 0x24),
            (0xA0, 0x3B),
            (0x28, 0x10),
        ] {
            vgm.extend_from_slice(&[0x52, reg, val]);
        }
        // Enable DAC on channel 6 and pan to right.
        vgm.extend_from_slice(&[0x53, 0xB6, 0x40]);
        vgm.extend_from_slice(&[0x52, 0x2B, 0x80]);

        // Wait 735 samples (1 NTSC frame) of FM tone.
        vgm.push(0x62);
        // Seek PCM bank to 0 and stream 64 DAC samples via 0x80..=0x8F.
        vgm.push(0xE0);
        vgm.extend_from_slice(&0u32.to_le_bytes());
        for _ in 0..64 {
            vgm.push(0x84); // write $2A, wait 4 samples
        }
        // Key off channel 1 and wait 500 samples.
        vgm.extend_from_slice(&[0x52, 0x28, 0x00]);
        vgm.push(0x61);
        vgm.extend_from_slice(&500u16.to_le_bytes());
        // End of stream.
        vgm.push(0x66);
        vgm
    }

    #[test]
    fn renders_synthetic_vgm_with_fm_and_dac_streaming() {
        let vgm = synthetic_vgm();
        let frames = render_vgm(
            &vgm,
            ChipVariant::Ym3438Cmos,
            ResampleMode::BandLimited,
            48_000,
        )
        .expect("valid synthetic VGM");
        assert!(frames.len() > 1500);
        assert!(
            frames.iter().any(|&[l, _]| l.abs() > 1000),
            "FM left audible"
        );
        assert!(
            frames.iter().any(|&[l, r]| (r - l).abs() > 500),
            "right-panned DAC creates stereo difference"
        );
    }
}
