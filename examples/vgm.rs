//! Render an uncompressed Mega Drive / Genesis `.vgm` file to a 16-bit stereo WAV file.
//!
//! Supports YM2612 register writes (`0x52`/`0x53`), PCM data blocks (`0x67`),
//! direct DAC streaming (`0x80`–`0x8F`, `0xE0`), VGM v1.60+ DAC Stream Control
//! (`0x90`–`0x95`), loop playback, fade-out, channel mute masks, band-limited
//! resampling and optional Mega Drive analog low-pass filters.
//!
//! Usage:
//! ```sh
//! cargo run --release --example vgm -- input.vgm output.wav \
//!     [--ym2612|--ym3438|--ym3438-asic] [--linear|--band-limited] \
//!     [--filter none|md1|md1-va3|md2|dc-block|lp:<hz>] [--rate 48000] \
//!     [--loops 1] [--fade 0] [--mute 0]
//! ```

use opn2::{ChipVariant, NTSC_MASTER_CLOCK_HZ, Opn2, OutputFilter, ResampleMode};
use std::collections::HashMap;
use std::fs::{self, File};
use std::io::{self, BufWriter, Write};

const VGM_BASE_RATE: u32 = 44_100;
const VGM_CHIP_YM2612: u8 = 0x02;

struct VgmHeader {
    ym2612_clock: u32,
    data_offset: usize,
    loop_offset: Option<usize>,
}

struct RenderConfig {
    variant: ChipVariant,
    resample_mode: ResampleMode,
    output_filter: OutputFilter,
    output_rate_hz: u32,
    loops: u32,
    fade_seconds: f64,
    mute_mask: u8,
}

impl Default for RenderConfig {
    fn default() -> Self {
        Self {
            variant: ChipVariant::Ym2612Discrete,
            resample_mode: ResampleMode::BandLimited,
            output_filter: OutputFilter::None,
            output_rate_hz: 48_000,
            loops: 1,
            fade_seconds: 0.0,
            mute_mask: 0,
        }
    }
}

#[derive(Default)]
struct DataBank {
    bytes: Vec<u8>,
    blocks: Vec<(usize, usize)>,
}

impl DataBank {
    fn push_block(&mut self, data: &[u8]) {
        let start = self.bytes.len();
        self.bytes.extend_from_slice(data);
        self.blocks.push((start, data.len()));
    }
}

#[derive(Clone, Debug, Default)]
struct DacStream {
    chip_type: u8,
    port: u8,
    register: u8,
    bank_id: u8,
    step_size: usize,
    step_base: usize,
    freq_hz: u32,
    active: bool,
    looping: bool,
    reverse: bool,
    start_offset: usize,
    cur_offset: usize,
    remaining_steps: usize,
    total_steps: usize,
    phase: u64,
}

impl DacStream {
    fn tick(&mut self, banks: &HashMap<u8, DataBank>, chip: &mut Opn2) {
        if !self.active || self.freq_hz == 0 {
            return;
        }
        let Some(bank) = banks.get(&self.bank_id) else {
            self.active = false;
            return;
        };
        let step_size = self.step_size.max(1);
        self.phase += u64::from(self.freq_hz);
        while self.phase >= u64::from(VGM_BASE_RATE) {
            self.phase -= u64::from(VGM_BASE_RATE);
            if self.remaining_steps == 0 {
                if self.looping && self.total_steps > 0 {
                    self.cur_offset = self.start_offset;
                    self.remaining_steps = self.total_steps;
                } else {
                    self.active = false;
                    break;
                }
            }
            if let Some(&byte) = bank.bytes.get(self.cur_offset) {
                if (self.chip_type & 0x7F) == VGM_CHIP_YM2612 {
                    chip.write_register(self.port, self.register, byte);
                }
            } else {
                self.active = false;
                break;
            }
            self.remaining_steps -= 1;
            if self.reverse {
                if let Some(next) = self.cur_offset.checked_sub(step_size) {
                    self.cur_offset = next;
                } else {
                    self.remaining_steps = 0;
                }
            } else {
                self.cur_offset = self.cur_offset.saturating_add(step_size);
            }
        }
    }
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
    let loop_rel = read_u32_le(data, 0x1C).unwrap_or(0) as usize;
    let loop_offset = (loop_rel != 0 && 0x1C + loop_rel < data.len()).then_some(0x1C + loop_rel);
    Ok(VgmHeader {
        ym2612_clock,
        data_offset,
        loop_offset,
    })
}

/// Renders an uncompressed `.vgm` byte stream into 16-bit stereo PCM frames.
fn render_vgm(data: &[u8], config: &RenderConfig) -> Result<Vec<[i16; 2]>, &'static str> {
    let header = parse_header(data)?;
    let mut chip = Opn2::new(config.variant)
        .with_master_clock(header.ym2612_clock)
        .with_resample_mode(config.resample_mode)
        .with_output_filter(config.output_filter);
    chip.set_channel_mute_mask(config.mute_mask);

    let mut banks: HashMap<u8, DataBank> = HashMap::new();
    let mut streams: HashMap<u8, DacStream> = HashMap::new();
    let mut pcm_pos: usize = 0;
    let mut frames: Vec<[i16; 2]> = Vec::new();
    let mut wait_rem: u64 = 0;
    let mut pos = header.data_offset;
    let mut loops_remaining = config.loops.saturating_sub(1);

    let mut render_batch = |chip: &mut Opn2, vgm_samples: u32| {
        if vgm_samples == 0 {
            return;
        }
        let numer = u64::from(vgm_samples) * u64::from(config.output_rate_hz) + wait_rem;
        let out_frames = (numer / u64::from(VGM_BASE_RATE)) as usize;
        wait_rem = numer % u64::from(VGM_BASE_RATE);
        if out_frames > 0 {
            let start = frames.len();
            frames.resize(start + out_frames, [0; 2]);
            chip.render_stereo_i16(config.output_rate_hz, &mut frames[start..]);
        }
    };

    while pos < data.len() {
        let cmd = data[pos];
        pos += 1;
        let wait_samples = match cmd {
            0x52 => {
                let reg = *data.get(pos).ok_or("truncated 0x52 command")?;
                let val = *data.get(pos + 1).ok_or("truncated 0x52 command")?;
                pos += 2;
                chip.write_register(0, reg, val);
                0
            }
            0x53 => {
                let reg = *data.get(pos).ok_or("truncated 0x53 command")?;
                let val = *data.get(pos + 1).ok_or("truncated 0x53 command")?;
                pos += 2;
                chip.write_register(1, reg, val);
                0
            }
            0x61 => {
                let wait = read_u16_le(data, pos).ok_or("truncated 0x61 wait")?;
                pos += 2;
                u32::from(wait)
            }
            0x62 => 735,
            0x63 => 882,
            0x66 => {
                if loops_remaining > 0
                    && let Some(loop_pos) = header.loop_offset
                {
                    loops_remaining -= 1;
                    pos = loop_pos;
                    continue;
                }
                break;
            }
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
                if block_type <= 0x3F {
                    banks.entry(block_type).or_default().push_block(block);
                }
                pos += block_len;
                0
            }
            0x70..=0x7F => u32::from(cmd - 0x70) + 1,
            0x80..=0x8F => {
                if let Some(bank) = banks.get(&0x00)
                    && let Some(&sample) = bank.bytes.get(pcm_pos)
                {
                    chip.write_register(0, 0x2A, sample);
                    pcm_pos += 1;
                }
                u32::from(cmd - 0x80)
            }
            0x90 => {
                let ss = *data.get(pos).ok_or("truncated 0x90")?;
                let tt = *data.get(pos + 1).ok_or("truncated 0x90")?;
                let pp = *data.get(pos + 2).ok_or("truncated 0x90")?;
                let cc = *data.get(pos + 3).ok_or("truncated 0x90")?;
                pos += 4;
                let entry = streams.entry(ss).or_default();
                entry.chip_type = tt;
                entry.port = pp;
                entry.register = cc;
                entry.step_size = entry.step_size.max(1);
                0
            }
            0x91 => {
                let ss = *data.get(pos).ok_or("truncated 0x91")?;
                let dd = *data.get(pos + 1).ok_or("truncated 0x91")?;
                let ll = *data.get(pos + 2).ok_or("truncated 0x91")?;
                let bb = *data.get(pos + 3).ok_or("truncated 0x91")?;
                pos += 4;
                let entry = streams.entry(ss).or_default();
                entry.bank_id = dd;
                entry.step_size = usize::from(ll).max(1);
                entry.step_base = usize::from(bb);
                0
            }
            0x92 => {
                let ss = *data.get(pos).ok_or("truncated 0x92")?;
                let freq = read_u32_le(data, pos + 1).ok_or("truncated 0x92")?;
                pos += 5;
                streams.entry(ss).or_default().freq_hz = freq;
                0
            }
            0x93 => {
                let ss = *data.get(pos).ok_or("truncated 0x93")?;
                let start_raw = read_u32_le(data, pos + 1).ok_or("truncated 0x93")?;
                let mode = *data.get(pos + 5).ok_or("truncated 0x93")?;
                let len_raw = read_u32_le(data, pos + 6).ok_or("truncated 0x93")?;
                pos += 10;
                if let Some(stream) = streams.get_mut(&ss) {
                    let bank_len = banks
                        .get(&stream.bank_id)
                        .map_or(0, |bank| bank.bytes.len());
                    if start_raw != 0xFFFF_FFFF {
                        stream.start_offset = (start_raw as usize) + stream.step_base;
                        stream.cur_offset = stream.start_offset;
                    }
                    let step_size = stream.step_size.max(1);
                    let steps = match mode & 0x0F {
                        0 => stream.remaining_steps,
                        1 => len_raw as usize,
                        2 => ((u64::from(len_raw) * u64::from(stream.freq_hz)) / 1000) as usize,
                        3 => bank_len.saturating_sub(stream.cur_offset) / step_size,
                        _ => 0,
                    };
                    stream.looping = mode & 0x80 != 0;
                    stream.reverse = mode & 0x10 != 0;
                    stream.total_steps = steps;
                    stream.remaining_steps = steps;
                    stream.phase = u64::from(VGM_BASE_RATE); // emit first sample immediately
                    stream.active = steps > 0;
                }
                0
            }
            0x94 => {
                let ss = *data.get(pos).ok_or("truncated 0x94")?;
                pos += 1;
                if ss == 0xFF {
                    for stream in streams.values_mut() {
                        stream.active = false;
                    }
                } else if let Some(stream) = streams.get_mut(&ss) {
                    stream.active = false;
                }
                0
            }
            0x95 => {
                let ss = *data.get(pos).ok_or("truncated 0x95")?;
                let block_id = read_u16_le(data, pos + 1).ok_or("truncated 0x95")? as usize;
                let flags = *data.get(pos + 3).ok_or("truncated 0x95")?;
                pos += 4;
                if let Some(stream) = streams.get_mut(&ss)
                    && let Some(bank) = banks.get(&stream.bank_id)
                    && let Some(&(start, len)) = bank.blocks.get(block_id)
                {
                    let step_size = stream.step_size.max(1);
                    let steps = len / step_size;
                    stream.reverse = flags & 0x10 != 0;
                    stream.looping = flags & 0x01 != 0;
                    stream.start_offset = if stream.reverse && len >= step_size {
                        start + len - step_size
                    } else {
                        start + stream.step_base
                    };
                    stream.cur_offset = stream.start_offset;
                    stream.total_steps = steps;
                    stream.remaining_steps = steps;
                    stream.phase = u64::from(VGM_BASE_RATE);
                    stream.active = steps > 0;
                }
                0
            }
            0xE0 => {
                let offset = read_u32_le(data, pos).ok_or("truncated 0xE0 seek")? as usize;
                pos += 4;
                pcm_pos = offset;
                0
            }
            // Non-YM2612 VGM commands skipped with their defined operand lengths.
            0x30..=0x3F | 0x4F | 0x50 => {
                pos += 1;
                0
            }
            0x40..=0x4E | 0x51 | 0x54..=0x5F | 0xA0..=0xBF => {
                pos += 2;
                0
            }
            0xC0..=0xDF => {
                pos += 3;
                0
            }
            0xE1..=0xFF => {
                pos += 4;
                0
            }
            0x68 => {
                pos += 11;
                0
            }
            _ => return Err("unsupported VGM command"),
        };

        if wait_samples > 0 {
            let any_active = streams.values().any(|s| s.active);
            if any_active {
                for _ in 0..wait_samples {
                    for stream in streams.values_mut() {
                        stream.tick(&banks, &mut chip);
                    }
                    render_batch(&mut chip, 1);
                }
            } else {
                render_batch(&mut chip, wait_samples);
            }
        }
    }

    // Optional tail fade-out.
    if config.fade_seconds > 0.0 && !frames.is_empty() {
        let fade_frames = (config.fade_seconds * f64::from(config.output_rate_hz)).round() as usize;
        let fade_frames = fade_frames.min(frames.len());
        let start = frames.len() - fade_frames;
        for (i, frame) in frames[start..].iter_mut().enumerate() {
            let gain = if fade_frames <= 1 {
                0.0
            } else {
                1.0 - (i as f64) / ((fade_frames - 1) as f64)
            };
            frame[0] = (f64::from(frame[0]) * gain).round() as i16;
            frame[1] = (f64::from(frame[1]) * gain).round() as i16;
        }
    }

    Ok(frames)
}

fn parse_filter(spec: &str) -> Result<OutputFilter, io::Error> {
    match spec {
        "none" => Ok(OutputFilter::None),
        "md1" => Ok(OutputFilter::MegaDriveModel1),
        "md1-va3" => Ok(OutputFilter::MegaDriveModel1Va3),
        "md2" => Ok(OutputFilter::MegaDriveModel2),
        "dc-block" => Ok(OutputFilter::DcBlock),
        other => {
            if let Some(hz) = other.strip_prefix("lp:")
                && let Ok(cutoff_hz) = hz.parse::<u32>()
            {
                return Ok(OutputFilter::LowPass { cutoff_hz });
            }
            Err(io::Error::new(
                io::ErrorKind::InvalidInput,
                "invalid --filter (expected none, md1, md1-va3, md2, dc-block, or lp:<hz>)",
            ))
        }
    }
}

fn parse_u8_mask(raw: &str) -> Result<u8, io::Error> {
    let parsed = if let Some(hex) = raw.strip_prefix("0x").or_else(|| raw.strip_prefix("0X")) {
        u8::from_str_radix(hex, 16)
    } else {
        raw.parse::<u8>()
    };
    parsed.map_err(|_| io::Error::new(io::ErrorKind::InvalidInput, "invalid --mute mask"))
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

fn usage() -> io::Error {
    io::Error::new(
        io::ErrorKind::InvalidInput,
        "usage: vgm <input.vgm> <output.wav> [--ym2612|--ym3438|--ym3438-asic] [--linear|--band-limited] [--filter none|md1|md1-va3|md2|dc-block|lp:<hz>] [--rate <hz>] [--loops <n>] [--fade <secs>] [--mute <mask>]",
    )
}

fn main() -> io::Result<()> {
    let mut args = std::env::args().skip(1);
    let mut input = None;
    let mut output = None;
    let mut config = RenderConfig::default();

    while let Some(arg) = args.next() {
        match arg.as_str() {
            "--ym2612" => config.variant = ChipVariant::Ym2612Discrete,
            "--ym3438" => config.variant = ChipVariant::Ym3438Cmos,
            "--ym3438-asic" => config.variant = ChipVariant::Ym3438Asic,
            "--linear" => config.resample_mode = ResampleMode::Linear,
            "--band-limited" => config.resample_mode = ResampleMode::BandLimited,
            "--filter" => {
                let spec = args.next().ok_or_else(usage)?;
                config.output_filter = parse_filter(&spec)?;
            }
            "--rate" => {
                let raw = args.next().ok_or_else(usage)?;
                config.output_rate_hz = raw
                    .parse()
                    .map_err(|_| io::Error::new(io::ErrorKind::InvalidInput, "invalid --rate"))?;
                if config.output_rate_hz == 0 {
                    return Err(io::Error::new(
                        io::ErrorKind::InvalidInput,
                        "--rate must be positive",
                    ));
                }
            }
            "--loops" => {
                let raw = args.next().ok_or_else(usage)?;
                config.loops = raw
                    .parse()
                    .map_err(|_| io::Error::new(io::ErrorKind::InvalidInput, "invalid --loops"))?;
                if config.loops == 0 {
                    return Err(io::Error::new(
                        io::ErrorKind::InvalidInput,
                        "--loops must be at least 1",
                    ));
                }
            }
            "--fade" => {
                let raw = args.next().ok_or_else(usage)?;
                config.fade_seconds = raw
                    .parse()
                    .map_err(|_| io::Error::new(io::ErrorKind::InvalidInput, "invalid --fade"))?;
                if !config.fade_seconds.is_finite() || config.fade_seconds < 0.0 {
                    return Err(io::Error::new(
                        io::ErrorKind::InvalidInput,
                        "--fade must be non-negative",
                    ));
                }
            }
            "--mute" => {
                let raw = args.next().ok_or_else(usage)?;
                config.mute_mask = parse_u8_mask(&raw)?;
            }
            _ if input.is_none() => input = Some(arg),
            _ if output.is_none() => output = Some(arg),
            _ => return Err(usage()),
        }
    }

    let (Some(input), Some(output)) = (input, output) else {
        return Err(usage());
    };

    let data = fs::read(&input)?;
    let frames = render_vgm(&data, &config)
        .map_err(|msg| io::Error::new(io::ErrorKind::InvalidData, msg))?;
    write_wav(&output, config.output_rate_hz, &frames)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn synthetic_vgm(with_loop: bool) -> Vec<u8> {
        let mut vgm = vec![0u8; 0x40];
        vgm[0..4].copy_from_slice(b"Vgm ");
        vgm[0x08..0x0C].copy_from_slice(&0x160u32.to_le_bytes());
        vgm[0x2C..0x30].copy_from_slice(&NTSC_MASTER_CLOCK_HZ.to_le_bytes());
        vgm[0x34..0x38].copy_from_slice(&0x0Cu32.to_le_bytes()); // data starts at 0x40

        // PCM data block 0 (type 0x00, 64 bytes of triangle wave).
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

        if with_loop {
            let loop_pos = vgm.len();
            let rel = u32::try_from(loop_pos - 0x1C).expect("small vgm");
            vgm[0x1C..0x20].copy_from_slice(&rel.to_le_bytes());
        }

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
    fn renders_synthetic_vgm_with_fm_dac_loops_and_fade() {
        let vgm = synthetic_vgm(true);
        let base = RenderConfig {
            variant: ChipVariant::Ym3438Cmos,
            ..RenderConfig::default()
        };
        let once = render_vgm(&vgm, &base).expect("single pass");
        let twice = render_vgm(
            &vgm,
            &RenderConfig {
                loops: 2,
                fade_seconds: 0.01,
                output_filter: OutputFilter::MegaDriveModel1,
                ..base
            },
        )
        .expect("looped pass");
        assert!(once.len() > 1500);
        assert!(twice.len() > once.len() + 1400, "looping extends render");
        assert_eq!(twice.last(), Some(&[0, 0]), "fade ends at zero");
        assert!(once.iter().any(|&[l, _]| l.abs() > 1000), "FM left audible");
        assert!(
            once.iter().any(|&[l, r]| (r - l).abs() > 500),
            "right-panned DAC creates stereo difference"
        );
    }

    #[test]
    fn dac_stream_control_commands_drive_channel_6_pcm() {
        let mut vgm = vec![0u8; 0x40];
        vgm[0..4].copy_from_slice(b"Vgm ");
        vgm[0x08..0x0C].copy_from_slice(&0x160u32.to_le_bytes());
        vgm[0x2C..0x30].copy_from_slice(&NTSC_MASTER_CLOCK_HZ.to_le_bytes());
        vgm[0x34..0x38].copy_from_slice(&0x0Cu32.to_le_bytes());

        // Block 0: 32 bytes of strong positive PCM (0xE0) in bank 0.
        vgm.extend_from_slice(&[0x67, 0x66, 0x00]);
        vgm.extend_from_slice(&32u32.to_le_bytes());
        vgm.extend_from_slice(&[0xE0; 32]);

        // Enable DAC on channel 6, both speakers.
        vgm.extend_from_slice(&[0x53, 0xB6, 0xC0]);
        vgm.extend_from_slice(&[0x52, 0x2B, 0x80]);

        // 0x90: stream 0 -> YM2612 (0x02), port 0, reg $2A.
        vgm.extend_from_slice(&[0x90, 0x00, VGM_CHIP_YM2612, 0x00, 0x2A]);
        // 0x91: stream 0 -> bank 0, step 1, base 0.
        vgm.extend_from_slice(&[0x91, 0x00, 0x00, 0x01, 0x00]);
        // 0x92: stream 0 -> 11,025 Hz.
        vgm.extend_from_slice(&[0x92, 0x00]);
        vgm.extend_from_slice(&11_025u32.to_le_bytes());
        // 0x95: fast-call start stream 0, block 0, no loop.
        vgm.extend_from_slice(&[0x95, 0x00, 0x00, 0x00, 0x00]);
        // Wait 200 VGM samples while stream plays, then stop all streams (0x94 0xFF).
        vgm.push(0x61);
        vgm.extend_from_slice(&200u16.to_le_bytes());
        vgm.extend_from_slice(&[0x94, 0xFF]);
        vgm.push(0x66);

        let frames = render_vgm(
            &vgm,
            &RenderConfig {
                variant: ChipVariant::Ym3438Cmos,
                ..RenderConfig::default()
            },
        )
        .expect("DAC stream VGM");
        assert!(
            frames.iter().any(|&[l, r]| l > 2000 && l == r),
            "DAC stream 0x90-0x95 should emit loud positive PCM on both sides"
        );
    }
}
