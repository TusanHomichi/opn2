//! Measure native and resampled OPN2 synthesis throughput with a busy
//! six-channel patch (FM, feedback, LFO AM+PM, SSG-EG, Channel 3 special
//! mode, timers and DAC).
//!
//! Run with optimizations:
//! ```sh
//! cargo run --release --example bench
//! ```

use opn2::{ChipVariant, Opn2, OutputFilter, ResampleMode};
use std::hint::black_box;
use std::time::Instant;

fn busy_patch(variant: ChipVariant, mode: ResampleMode) -> Opn2 {
    let mut chip = Opn2::new(variant).with_resample_mode(mode);
    chip.write_register(0, 0x22, 0x0D); // LFO enabled
    chip.write_register(0, 0x24, 0xF0);
    chip.write_register(0, 0x25, 0x01);
    chip.write_register(0, 0x26, 0xE0);
    chip.write_register(0, 0x27, 0x4F); // ch3 special + timers A & B

    for ch in 0..6u8 {
        let bank = ch / 3;
        let offset = ch % 3;
        chip.write_register(bank, 0xB0 + offset, (5 << 3) | (ch & 7));
        chip.write_register(bank, 0xB4 + offset, 0xF5);
        for op in 0..4u8 {
            let slot = offset + op * 4;
            chip.write_register(bank, 0x30 + slot, 0x21 + op);
            chip.write_register(bank, 0x40 + slot, 0x08 + op * 4);
            chip.write_register(bank, 0x50 + slot, 0x5E);
            chip.write_register(bank, 0x60 + slot, 0x86);
            chip.write_register(bank, 0x70 + slot, 0x04);
            chip.write_register(bank, 0x80 + slot, 0x38);
            chip.write_register(bank, 0x90 + slot, if op == 0 { 0x08 } else { 0x00 });
        }
        chip.write_register(bank, 0xA4 + offset, 0x24);
        chip.write_register(bank, 0xA0 + offset, 0x40 + ch * 17);
        let key_ch = if bank == 0 { offset } else { 4 + offset };
        chip.write_register(0, 0x28, 0xF0 | key_ch);
    }
    chip
}

fn bench_native(seconds: u32) -> (f64, i64) {
    let mut chip = busy_patch(ChipVariant::Ym2612Discrete, ResampleMode::Linear);
    let samples = (chip.native_sample_rate_hz() * f64::from(seconds)) as usize;
    let start = Instant::now();
    let mut acc = 0i64;
    for _ in 0..samples {
        let [l, r] = chip.clock_native_sample();
        acc = acc.wrapping_add(i64::from(l)).wrapping_add(i64::from(r));
    }
    let elapsed = start.elapsed().as_secs_f64();
    (f64::from(seconds) / elapsed, acc)
}

fn bench_native_batch(seconds: u32) -> (f64, i64) {
    let mut chip = busy_patch(ChipVariant::Ym2612Discrete, ResampleMode::Linear);
    let total = (chip.native_sample_rate_hz() * f64::from(seconds)) as usize;
    let mut buf = vec![[0i32; 2]; 1024];
    let start = Instant::now();
    let mut done = 0;
    let mut acc = 0i64;
    while done < total {
        let chunk = (total - done).min(buf.len());
        chip.clock_native_samples(&mut buf[..chunk]);
        let [l, r] = buf[chunk - 1];
        acc = acc.wrapping_add(i64::from(l)).wrapping_add(i64::from(r));
        done += chunk;
    }
    let elapsed = start.elapsed().as_secs_f64();
    (f64::from(seconds) / elapsed, acc)
}

fn bench_resampled(
    mode: ResampleMode,
    filter: OutputFilter,
    rate_hz: u32,
    seconds: u32,
    driver_60hz: bool,
) -> (f64, f64) {
    let mut chip = busy_patch(ChipVariant::Ym2612Discrete, mode).with_output_filter(filter);
    let chunk_size = if driver_60hz {
        (rate_hz / 60) as usize
    } else {
        1024
    };
    let mut buf = vec![[0.0_f32; 2]; chunk_size];
    let total_frames = (rate_hz as usize) * (seconds as usize);
    let start = Instant::now();
    let mut done = 0;
    let mut tick = 0u32;
    let mut acc = 0.0_f64;
    while done < total_frames {
        let chunk = (total_frames - done).min(buf.len());
        if driver_60hz {
            let ch = (tick % 6) as u8;
            let bank = ch / 3;
            let offset = ch % 3;
            chip.write_register(bank, 0xA4 + offset, 0x24);
            chip.write_register(bank, 0xA0 + offset, 0x40 + ((tick * 13) & 0x7F) as u8);
            if tick.is_multiple_of(8) {
                let key_ch = if bank == 0 { offset } else { 4 + offset };
                chip.write_register(0, 0x28, key_ch);
                chip.write_register(0, 0x28, 0xF0 | key_ch);
            }
            tick += 1;
        }
        chip.render_stereo_f32(rate_hz, &mut buf[..chunk]);
        acc += f64::from(buf[chunk - 1][0]);
        done += chunk;
    }
    let elapsed = start.elapsed().as_secs_f64();
    (f64::from(seconds) / elapsed, acc)
}

fn main() {
    let seconds = 5;
    let (native_x, native_acc) = bench_native(seconds);
    let (batch_x, batch_acc) = bench_native_batch(seconds);
    let (linear_x, linear_acc) = bench_resampled(
        ResampleMode::Linear,
        OutputFilter::None,
        48_000,
        seconds,
        false,
    );
    let (sinc_x, sinc_acc) = bench_resampled(
        ResampleMode::BandLimited,
        OutputFilter::None,
        48_000,
        seconds,
        false,
    );
    let (driver_x, driver_acc) = bench_resampled(
        ResampleMode::BandLimited,
        OutputFilter::MegaDriveModel1,
        48_000,
        seconds,
        true,
    );
    black_box((native_acc, batch_acc, linear_acc, sinc_acc, driver_acc));

    println!(
        "opn2 efficiency: size_of::<Opn2>() = {} bytes, STATE_SIZE = {} bytes",
        std::mem::size_of::<Opn2>(),
        opn2::STATE_SIZE
    );
    println!("opn2 throughput ({seconds}s busy 6-channel patch):");
    println!("  clock_native_sample:                      {native_x:6.1}x realtime");
    println!("  clock_native_samples (batch):             {batch_x:6.1}x realtime");
    println!("  render_stereo_f32 Linear 48k:             {linear_x:6.1}x realtime");
    println!("  render_stereo_f32 Sinc 48k:               {sinc_x:6.1}x realtime");
    println!("  render_stereo_f32 Sinc+MD1 48k (60Hz wr): {driver_x:6.1}x realtime");
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn busy_patch_renders_finite_audio() {
        let mut chip = busy_patch(ChipVariant::Ym2612Discrete, ResampleMode::BandLimited);
        let mut buf = [[0.0_f32; 2]; 256];
        chip.render_stereo_f32(48_000, &mut buf);
        assert!(buf.iter().all(|[l, r]| l.is_finite() && r.is_finite()));
        assert!(buf.iter().any(|[l, _]| l.abs() > 0.05));
    }
}
