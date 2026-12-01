//! REQ-014 M05-2a Chunk 原始帧 vs lz4 块压缩对比探针(零网络零驱动)。
//!
//! 运行示例:
//! `cargo run -j 10 -p e2e --example chunk_lz4_probe -- --out target/probe_selftest.json`

use std::path::PathBuf;
use std::time::Instant;

use serde::{Deserialize, Serialize};
use sim_api::proto::{S2C, encode_frame};
use types::{ChunkPos, WorldSeed};
use voxel::{Chunk, SeededScatter, Superflat, WorldGenerator};

/// 首连 289 块突发口径(REQ-014 §5:视距 8 → 17×17 = 289 chunk)。
pub const BURST_CHUNKS: u64 = 289;

/// 单个 chunk 的原始帧 vs lz4 块压缩实测结果。
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ChunkProbe {
    pub raw_frame_bytes: usize,
    pub raw_payload_bytes: usize,
    pub lz4_bytes: usize,
    pub ratio: f64,
    pub compress_ms: f64,
    pub roundtrip_ok: bool,
}

/// 探针完整报告(`Superflat::classic` 与 `SeededScatter`)。
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ProbeReport {
    pub seed: u64,
    pub density: f32,
    pub superflat: ChunkProbe,
    pub scatter: ChunkProbe,
    pub burst_chunks: u64,
}

fn probe_chunk(chunk: Chunk) -> ChunkProbe {
    let raw = encode_frame(&S2C::ChunkData {
        pos: ChunkPos::new(0, 0),
        chunk,
    });
    let raw_frame_bytes = raw.len();
    let payload = &raw[4..];
    let raw_payload_bytes = payload.len();

    #[allow(clippy::disallowed_methods)]
    let t0 = Instant::now();
    let compressed = lz4_flex::compress_prepend_size(payload);
    #[allow(clippy::disallowed_methods)]
    let compress_ms = t0.elapsed().as_secs_f64() * 1000.0;

    let lz4_bytes = compressed.len();
    let ratio = (lz4_bytes as f64) / (raw_payload_bytes as f64);
    let roundtrip_ok =
        lz4_flex::decompress_size_prepended(&compressed).is_ok_and(|back| back == payload);

    ChunkProbe {
        raw_frame_bytes,
        raw_payload_bytes,
        lz4_bytes,
        ratio,
        compress_ms,
        roundtrip_ok,
    }
}

/// 对 `Superflat::classic()` 与 `SeededScatter::new(density)` 在 `(seed, (0, 0))` 执行探针对比。
pub fn probe_metrics(seed: u64, density: f32) -> ProbeReport {
    let world_seed = WorldSeed(seed);
    let pos = ChunkPos::new(0, 0);
    let superflat_chunk = Superflat::classic().generate(world_seed, pos);
    let scatter_chunk = SeededScatter::new(density).generate(world_seed, pos);
    ProbeReport {
        seed,
        density,
        superflat: probe_chunk(superflat_chunk),
        scatter: probe_chunk(scatter_chunk),
        burst_chunks: BURST_CHUNKS,
    }
}

struct CliArgs {
    seed: u64,
    density: f32,
    out: Option<PathBuf>,
}

fn parse_cli<I: IntoIterator<Item = String>>(args: I) -> Result<CliArgs, String> {
    let mut cfg = CliArgs {
        seed: 42,
        density: 0.3,
        out: None,
    };
    let mut iter = args.into_iter().skip(1);
    while let Some(flag) = iter.next() {
        let mut next_val = |name: &str| -> Result<String, String> {
            iter.next().ok_or_else(|| format!("{name} 缺少参数值"))
        };
        match flag.as_str() {
            "--seed" => {
                let v = next_val("--seed")?;
                cfg.seed = v.parse().map_err(|e| format!("--seed 非法值 {v:?}: {e}"))?;
            }
            "--density" => {
                let v = next_val("--density")?;
                cfg.density = v
                    .parse()
                    .map_err(|e| format!("--density 非法值 {v:?}: {e}"))?;
            }
            "--out" => {
                let v = next_val("--out")?;
                cfg.out = Some(PathBuf::from(v));
            }
            other => return Err(format!("未知参数: {other}")),
        }
    }
    Ok(cfg)
}

fn format_summary(report: &ProbeReport) -> String {
    let burst = report.burst_chunks as f64;
    let mb = 1024.0 * 1024.0;
    let fmt_line = |name: &str, p: &ChunkProbe| {
        let burst_raw_mb = burst * (p.raw_frame_bytes as f64) / mb;
        let burst_lz4_mb = burst * (p.lz4_bytes as f64) / mb;
        format!(
            "{name:<10} raw_frame={}B raw_payload={}B lz4={}B ratio={:.4} compress={:.3}ms roundtrip={} | {}x raw={:.2} MB, {}x lz4={:.2} MB",
            p.raw_frame_bytes,
            p.raw_payload_bytes,
            p.lz4_bytes,
            p.ratio,
            p.compress_ms,
            p.roundtrip_ok,
            report.burst_chunks,
            burst_raw_mb,
            report.burst_chunks,
            burst_lz4_mb,
        )
    };
    format!(
        "chunk_lz4_probe (seed={}, density={}, burst_chunks={})\n{}\n{}",
        report.seed,
        report.density,
        report.burst_chunks,
        fmt_line("superflat", &report.superflat),
        fmt_line("scatter", &report.scatter),
    )
}

#[allow(dead_code)]
fn main() {
    let cli = parse_cli(std::env::args()).unwrap_or_else(|e| {
        eprintln!("参数错误: {e}");
        std::process::exit(2);
    });
    let report = probe_metrics(cli.seed, cli.density);
    println!("{}", format_summary(&report));
    if let Some(path) = cli.out {
        if let Some(parent) = path.parent()
            && !parent.as_os_str().is_empty()
        {
            std::fs::create_dir_all(parent).expect("创建输出目录失败");
        }
        let json = serde_json::to_string_pretty(&report).expect("ProbeReport JSON 序列化失败");
        std::fs::write(&path, json).expect("写出探针 JSON 失败");
    }
}
