//! REQ-014 M05-1 多客户端负载与测量工具(只测量不设硬门禁判据)。
//!
//! 运行示例:
//! `cargo run -p e2e --example load_matrix -- --clients 4 --layout spread --dogs 8 --ticks 1200 --out target/load/demo`

use std::collections::BTreeMap;
use std::net::SocketAddr;
use std::path::{Path, PathBuf};
use std::sync::Arc;
use std::sync::atomic::{AtomicU64, Ordering};
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

use app::config::{Config, STARTUP_AGENTS_MAX, StartupAgentConfig, StartupController};
use app::driver::{
    DriverArgs, DriverCommand, bootstrap, spawn_driver_thread, wire_provider_and_new_sim,
};
use app::net::{ConnCounters, OutboundHub, assemble_network};
use client_core::entities::{AgentView, EntityMirror};
use client_core::interp::{
    DEFAULT_BUFFER_TICKS, InterpBuffer, InterpStatsSnapshot, RenderClock, sync_agent_interp,
};
use messaging::InputSource;
use serde::{Deserialize, Serialize};
use sim_api::proto::{C2S, FRAME_MAX, S2C, decode_frame, encode_c2s_frame};
use sim_api::quant::{unpack_lite_pos, unpack_origin_chunk};
use tokio::io::{AsyncReadExt, AsyncWriteExt};
use tokio::net::{TcpListener, TcpStream};
use tokio::sync::{mpsc, watch};
use types::glam::Vec3;
use types::{BodyHash, EntityId};
use voxel::SimpleRegistry;

/// Superflat classic 地表顶面高度(世界 y = -60.0)。
const GROUND_TOP_Y: f32 = types::WORLD_Y_MIN as f32 + 4.0;
/// 观察者高度(地表 + 2m = -58.0)。
const OBSERVER_Y: f32 = GROUND_TOP_Y + 2.0;
/// 主体出生高度(地表 + 0.45m = -59.55,R1-3/R1-4/R1-5;供四足狗使用)。
pub const AGENT_SPAWN_Y: f32 = GROUND_TOP_Y + 0.45;
/// 玩家胶囊出生高度(地表 + 0.95m = -59.05,胶囊半高 0.9m + 0.05m 余量,落定 -59.10;R2-A)。
const CAPSULE_SPAWN_Y: f32 = GROUND_TOP_Y + 0.95;
/// 无法解码帧的兜底分类名(R1-B:仅累加器用,不在 S2C 映射表)。
pub const UNDECODABLE_CLASS: &str = "undecodable";
/// Cluster 布局中心 xz。
const CLUSTER_CENTER_X: f32 = 8.0;
const CLUSTER_CENTER_Z: f32 = 8.0;
/// 首连突发期 L0 间隙统计拍数窗口。
const BURST_L0_TICKS: u64 = 300;
/// 默认视距(chunk)。
const DEFAULT_VIEW_DISTANCE: u8 = 8;
/// 丢包 RTO 近似声明(写入报告)。
pub const LOSS_APPROX_NOTE: &str =
    "TCP 不可真丢字节;代理每读出一段按 loss_pct% 概率追加 +200ms 延迟作为 RTO 近似";
/// tier 2(Lite)额外采样延迟(tick;与 `crates/client/src/entities.rs::L2_EXTRA_DELAY_TICKS` 同值 24.0,
/// 总缓冲 12 + 24 = 36 拍 = 600ms,REQ-014 §6)。
pub const L2_EXTRA_DELAY_TICKS: f64 = 24.0;
/// 模拟客户端 60Hz 渲染帧采样间隔(微秒;16_667us ≈ 1/60s)。
const RENDER_FRAME_INTERVAL_MICROS: u64 = 16_667;

// ===================================================================== 纯逻辑

/// 内联 64 位 LCG(零第三方依赖;公式由 M05-1 §5.4 T9 钉死)。
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Lcg {
    state: u64,
}

impl Lcg {
    pub const MUL: u64 = 6_364_136_223_846_793_005;
    pub const INC: u64 = 1_442_695_040_888_963_407;

    pub const fn new(seed: u64) -> Self {
        Self { state: seed }
    }

    pub fn next_u64(&mut self) -> u64 {
        self.state = self.state.wrapping_mul(Self::MUL).wrapping_add(Self::INC);
        self.state
    }

    /// 均匀 `[0.0, 1.0)` 浮点抽样(取高 53 位)。
    pub fn next_f64(&mut self) -> f64 {
        ((self.next_u64() >> 11) as f64) / ((1u64 << 53) as f64)
    }
}

/// 按 1-based `ceil(q × n)` 秩计算秒桶字节数 `(p50, p95, p99)`;空返回 `(0, 0, 0)`。
pub fn bucket_percentiles(buckets: &[u64]) -> (u64, u64, u64) {
    if buckets.is_empty() {
        return (0, 0, 0);
    }
    let mut sorted = buckets.to_vec();
    sorted.sort_unstable();
    let n = sorted.len();
    let pick = |q: f64| {
        let rank = (q * n as f64).ceil() as usize;
        sorted[rank - 1]
    };
    (pick(0.50), pick(0.95), pick(0.99))
}

/// 按 S2C 帧型分类(REQ-014 M05-2a §4.1)。
pub fn classify_frame(s2c: &S2C) -> &'static str {
    match s2c {
        S2C::Welcome { .. } => "welcome",
        S2C::ChunkData { .. } => "chunk_data",
        S2C::ChunkUnload { .. } => "chunk_unload",
        S2C::EntityStates { .. } => "entity_states",
        S2C::BlockUpdates { .. } => "block_updates",
        S2C::Pong => "pong",
        S2C::Bye { .. } => "bye",
        S2C::Spawned { .. } => "spawned",
        S2C::EntityShapes { .. } => "entity_shapes",
        S2C::DebugStats { .. } => "debug_stats",
        S2C::AgentStates { .. } => "agent_states",
        S2C::Possessed { .. } => "possessed",
        S2C::InputAck { .. } => "input_ack",
        S2C::Correction { .. } => "correction",
        S2C::PerfStats { .. } => "perf_stats",
        S2C::AgentMeta { .. } => "meta",
        S2C::AgentStatesLite { .. } => "lite",
        S2C::AgentStatesCompact { tier, full, .. } => match (*tier, *full) {
            (0, _) => "compact_l0",
            (1, true) => "compact_l1_full",
            (1, false) => "compact_l1_incr",
            _ => "compact_other",
        },
        S2C::ChunkDataCompressed { .. } => "chunk_data_compressed",
    }
}

/// 计算 `SpawnAgent`/`Possess` 重试间隔(ms):基础 300ms + `2 * rtt_ms`(饱和运算),
/// 避免弱网(`rtt >= 30ms`)下首条 `SpawnAgent` 回执尚未抵达即重发产生孤儿胶囊。
pub fn spawn_retry_interval_ms(rtt_ms: u64) -> u64 {
    rtt_ms.saturating_mul(2).saturating_add(300)
}

/// 单帧型累计统计(帧数、满帧字节数、逐秒字节桶)。
#[derive(Debug, Clone, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct TypeStat {
    pub frames: u64,
    pub bytes: u64,
    pub sec_buckets: Vec<u64>,
}

/// 逐帧型累加器:递增帧数、字节数并将满帧长度计入第 `sec` 秒桶(§4.2)。
pub fn accumulate_type(
    stats: &mut BTreeMap<&'static str, TypeStat>,
    class: &'static str,
    sec: usize,
    frame_len: u64,
) {
    let entry = stats.entry(class).or_default();
    entry.frames += 1;
    entry.bytes += frame_len;
    if entry.sec_buckets.len() <= sec {
        entry.sec_buckets.resize(sec + 1, 0);
    }
    entry.sec_buckets[sec] += frame_len;
}

/// 停机收尾帧累加(R1-B:`sent_goodbye` 后只计帧数与满帧字节数,不写入秒桶)。
fn accumulate_type_totals_only(
    stats: &mut BTreeMap<&'static str, TypeStat>,
    class: &'static str,
    frame_len: u64,
) {
    let entry = stats.entry(class).or_default();
    entry.frames += 1;
    entry.bytes += frame_len;
}

/// L0 端到端时延(ms;可为负,不钳零;§4.3)。
pub fn l0_latency_ms(welcome_wall_ms: f64, welcome_tick: u64, recv_wall_ms: f64, tick: u64) -> f64 {
    recv_wall_ms - (welcome_wall_ms + (tick.saturating_sub(welcome_tick) as f64) * (1000.0 / 60.0))
}

/// 时延样本 `[p50, p95, p99]`(`total_cmp` 升序 + `ceil(p * n) - 1` 秩;空返回 `[0.0; 3]`;§4.3)。
pub fn latency_percentiles(samples: &[f64]) -> [f64; 3] {
    if samples.is_empty() {
        return [0.0; 3];
    }
    let mut sorted = samples.to_vec();
    sorted.sort_by(f64::total_cmp);
    let n = sorted.len();
    let pick = |p: f64| {
        let idx = ((p * n as f64).ceil() as usize)
            .saturating_sub(1)
            .min(n - 1);
        sorted[idx]
    };
    [pick(0.50), pick(0.95), pick(0.99)]
}

/// 按 LOD 档位计算插值采样时刻(`tier == 2` 减 `L2_EXTRA_DELAY_TICKS`,其余原值,不钳零;
/// 对齐 `crates/client/src/entities.rs:331-335`)。
pub fn sample_tick_for_tier(render_tick: f64, tier: u8) -> f64 {
    if tier == 2 {
        render_tick - L2_EXTRA_DELAY_TICKS
    } else {
        render_tick
    }
}

/// 欠载率(`underrun / total`, `total == 0` 返回 `0.0`)。
pub fn underrun_rate(stats: InterpStatsSnapshot) -> f64 {
    if stats.total == 0 {
        0.0
    } else {
        stats.underrun as f64 / stats.total as f64
    }
}

/// 执行一帧插值采样并通过采样前后 `InterpBuffer::stats()` 差值分档累加到 `l1` / `l2`
/// (零 `client-core` 改动)。`tier == 1` 计入 `l1`,`tier == 2` 计入 `l2`,其余(含 `tier == 0` L0 旁路)跳过。
pub fn sample_interp_frame(
    interp_buf: &InterpBuffer<AgentView>,
    agent_tiers: &BTreeMap<EntityId, u8>,
    render_tick: f64,
    l1: &mut InterpStatsSnapshot,
    l2: &mut InterpStatsSnapshot,
) {
    for (&id, &tier) in agent_tiers {
        let target = match tier {
            1 => &mut *l1,
            2 => &mut *l2,
            _ => continue,
        };
        let sample_tick = sample_tick_for_tier(render_tick, tier);
        let before = interp_buf.stats();
        let _ = interp_buf.sample(id, sample_tick);
        let after = interp_buf.stats();
        target.total += after.total - before.total;
        target.underrun += after.underrun - before.underrun;
        target.clamped += after.clamped - before.clamped;
        target.past_frozen += after.past_frozen - before.past_frozen;
    }
}

/// 单向代理延迟抽样(ms):基础 `rtt_ms / 2.0` + 均匀抖动 `±jitter_ms / 2.0` +
/// 概率 `loss_pct / 100.0` 追加 `+200.0ms`(TCP RTO 近似);结果下限 0.0。
pub fn sample_one_way_delay_ms(rng: &mut Lcg, rtt_ms: u64, jitter_ms: u64, loss_pct: f64) -> f64 {
    let base = rtt_ms as f64 / 2.0;
    let jitter = if jitter_ms > 0 {
        (rng.next_f64() - 0.5) * jitter_ms as f64
    } else {
        0.0
    };
    let rto = if loss_pct > 0.0 && rng.next_f64() * 100.0 < loss_pct {
        200.0
    } else {
        0.0
    };
    (base + jitter + rto).max(0.0)
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum Layout {
    Spread,
    Cluster,
}

impl Layout {
    pub fn as_str(self) -> &'static str {
        match self {
            Self::Spread => "spread",
            Self::Cluster => "cluster",
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum DogController {
    Policy,
    Trot,
}

impl DogController {
    pub fn as_str(self) -> &'static str {
        match self {
            Self::Policy => "policy",
            Self::Trot => "trot",
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum DogMotion {
    All,
    Half,
    Still,
}

impl DogMotion {
    pub fn as_str(self) -> &'static str {
        match self {
            Self::All => "all",
            Self::Half => "half",
            Self::Still => "still",
        }
    }
}

/// 负载工具运行参数(CLI 解析产物)。
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct LoadConfig {
    pub clients: usize,
    pub layout: Layout,
    pub dogs: usize,
    pub dog_controller: DogController,
    pub dog_motion: DogMotion,
    pub ticks: u64,
    pub rtt_ms: u64,
    pub jitter_ms: u64,
    pub loss_pct: f64,
    pub seed: u64,
    pub out_dir: PathBuf,
}

impl Default for LoadConfig {
    fn default() -> Self {
        Self {
            clients: 4,
            layout: Layout::Spread,
            dogs: 0,
            dog_controller: DogController::Policy,
            dog_motion: DogMotion::All,
            ticks: 1200,
            rtt_ms: 0,
            jitter_ms: 0,
            loss_pct: 0.0,
            seed: 42,
            out_dir: default_out_dir(),
        }
    }
}

fn default_out_dir() -> PathBuf {
    #[allow(clippy::disallowed_methods)]
    let secs = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .unwrap_or(Duration::ZERO)
        .as_secs();
    PathBuf::from("target").join("load").join(format!("{secs}"))
}

/// 计算第 `i` 个客户端的观察者位置(§5.1)。
pub fn client_observer_pos(layout: Layout, index: usize, total: usize) -> Vec3 {
    match layout {
        Layout::Spread => Vec3::new((index * 64) as f32, OBSERVER_Y, (index * 32) as f32),
        Layout::Cluster => {
            if total <= 1 {
                Vec3::new(CLUSTER_CENTER_X, OBSERVER_Y, CLUSTER_CENTER_Z)
            } else {
                let angle = std::f32::consts::TAU * (index as f32) / (total as f32);
                let radius = 3.5_f32;
                Vec3::new(
                    CLUSTER_CENTER_X + radius * angle.cos(),
                    OBSERVER_Y,
                    CLUSTER_CENTER_Z + radius * angle.sin(),
                )
            }
        }
    }
}

/// 构造 `D` 只启动狗的 `StartupAgentConfig`(R1-3 / M05-2a §4.4 运动变体)。
pub fn build_dog_configs(
    dogs: usize,
    controller: DogController,
    motion: DogMotion,
) -> Vec<StartupAgentConfig> {
    (0..dogs)
        .map(|i| {
            let x = CLUSTER_CENTER_X + 3.0 * ((i % 8) as f32);
            let z = CLUSTER_CENTER_Z + 3.0 * ((i / 8) as f32);
            match controller {
                DogController::Policy => {
                    let intent = match motion {
                        DogMotion::All => [0.5, 0.0, 0.0],
                        DogMotion::Still => [0.0; 3],
                        DogMotion::Half => {
                            if i.is_multiple_of(2) {
                                [0.5, 0.0, 0.0]
                            } else {
                                [0.0; 3]
                            }
                        }
                    };
                    StartupAgentConfig {
                        body: "quad".to_string(),
                        position: [x, AGENT_SPAWN_Y, z],
                        yaw_deg: 0.0,
                        controller: StartupController::Policy,
                        leash_m: 32.0,
                        policy: Some("quad_gpu1".to_string()),
                        intent,
                    }
                }
                DogController::Trot => StartupAgentConfig {
                    body: "quad".to_string(),
                    position: [x, AGENT_SPAWN_Y, z],
                    yaw_deg: 0.0,
                    controller: StartupController::QuadTrot,
                    leash_m: 32.0,
                    policy: None,
                    intent: [0.0; 3],
                },
            }
        })
        .collect()
}

/// 解析 CLI 参数(手写零依赖)。
pub fn parse_args<I: IntoIterator<Item = String>>(args: I) -> Result<LoadConfig, String> {
    let mut cfg = LoadConfig::default();
    let mut iter = args.into_iter().skip(1);
    while let Some(flag) = iter.next() {
        let mut next_val = |name: &str| -> Result<String, String> {
            iter.next().ok_or_else(|| format!("{name} 缺少参数值"))
        };
        match flag.as_str() {
            "--clients" => {
                let v = next_val("--clients")?;
                cfg.clients = v
                    .parse()
                    .map_err(|e| format!("--clients 非法值 {v:?}: {e}"))?;
            }
            "--layout" => {
                let v = next_val("--layout")?;
                cfg.layout = match v.as_str() {
                    "spread" => Layout::Spread,
                    "cluster" => Layout::Cluster,
                    other => return Err(format!("--layout 须为 spread|cluster,得到 {other:?}")),
                };
            }
            "--dogs" => {
                let v = next_val("--dogs")?;
                cfg.dogs = v.parse().map_err(|e| format!("--dogs 非法值 {v:?}: {e}"))?;
            }
            "--dog-controller" => {
                let v = next_val("--dog-controller")?;
                cfg.dog_controller = match v.as_str() {
                    "policy" => DogController::Policy,
                    "trot" => DogController::Trot,
                    other => {
                        return Err(format!("--dog-controller 须为 policy|trot,得到 {other:?}"));
                    }
                };
            }
            "--dog-motion" => {
                let v = next_val("--dog-motion")?;
                cfg.dog_motion = match v.as_str() {
                    "all" => DogMotion::All,
                    "half" => DogMotion::Half,
                    "still" => DogMotion::Still,
                    other => {
                        return Err(format!("--dog-motion 须为 all|half|still,得到 {other:?}"));
                    }
                };
            }
            "--ticks" => {
                let v = next_val("--ticks")?;
                cfg.ticks = v
                    .parse()
                    .map_err(|e| format!("--ticks 非法值 {v:?}: {e}"))?;
            }
            "--rtt-ms" => {
                let v = next_val("--rtt-ms")?;
                cfg.rtt_ms = v
                    .parse()
                    .map_err(|e| format!("--rtt-ms 非法值 {v:?}: {e}"))?;
            }
            "--jitter-ms" => {
                let v = next_val("--jitter-ms")?;
                cfg.jitter_ms = v
                    .parse()
                    .map_err(|e| format!("--jitter-ms 非法值 {v:?}: {e}"))?;
            }
            "--loss-pct" => {
                let v = next_val("--loss-pct")?;
                cfg.loss_pct = v
                    .parse()
                    .map_err(|e| format!("--loss-pct 非法值 {v:?}: {e}"))?;
            }
            "--seed" => {
                let v = next_val("--seed")?;
                cfg.seed = v.parse().map_err(|e| format!("--seed 非法值 {v:?}: {e}"))?;
            }
            "--out" => {
                let v = next_val("--out")?;
                cfg.out_dir = PathBuf::from(v);
            }
            other => return Err(format!("未知参数: {other}")),
        }
    }
    validate_load_config(&cfg)?;
    Ok(cfg)
}

fn validate_load_config(cfg: &LoadConfig) -> Result<(), String> {
    if !(1..=16).contains(&cfg.clients) {
        return Err(format!("--clients 须在 1..=16,得到 {}", cfg.clients));
    }
    if cfg.dogs > STARTUP_AGENTS_MAX {
        return Err(format!(
            "--dogs 须在 0..={STARTUP_AGENTS_MAX},得到 {}",
            cfg.dogs
        ));
    }
    if !cfg.loss_pct.is_finite() || !(0.0..=100.0).contains(&cfg.loss_pct) {
        return Err(format!("--loss-pct 须在 0.0..=100.0,得到 {}", cfg.loss_pct));
    }
    Ok(())
}

// ===================================================================== 报告结构

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct TypeStatReport {
    pub frames: u64,
    pub bytes: u64,
    pub bytes_per_sec_p50: u64,
    pub bytes_per_sec_p95: u64,
    pub bytes_per_sec_p99: u64,
    pub sec_buckets: Vec<u64>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ClientReport {
    pub client_index: usize,
    pub player_id: u32,
    pub layout_pos: [f32; 3],
    pub self_entity: Option<u64>,
    pub wire_bytes: u64,
    pub wire_frames: u64,
    pub client_recv_bytes: u64,
    pub frames: u64,
    pub bytes_per_sec_p50: u64,
    pub bytes_per_sec_p95: u64,
    pub bytes_per_sec_p99: u64,
    pub l0_frames_received: u64,
    pub max_l0_gap_ms_burst: f64,
    pub handshake_rtt_ms: f64,
    pub type_stats: BTreeMap<String, TypeStatReport>,
    pub l0_latency_p50_ms: f64,
    pub l0_latency_p95_ms: f64,
    pub l0_latency_p99_ms: f64,
    pub l0_latency_samples: u64,
    pub interp: InterpStatsSnapshot,
    pub underrun_rate: f64,
    pub sec_buckets: Vec<u64>,
    pub welcome_tick: u64,
    pub last_tick: u64,
    pub interp_render_frames: u64,
    pub interp_l1: InterpStatsSnapshot,
    pub l1_underrun_rate: f64,
    pub interp_l2: InterpStatsSnapshot,
    pub l2_underrun_rate: f64,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ServerReport {
    pub ticks_run: u64,
    pub phase_p50_ms: [f32; 4],
    pub phase_p95_ms: [f32; 4],
    pub phase_p99_ms: [f32; 4],
    pub phase_samples: [u64; 4],
    pub policy_infer_count: u64,
    pub policy_timeouts: u64,
    pub dog_controller_requested: String,
    pub dog_controller_actual: String,
    pub dogs_spawned: u64,
    pub dog_displacements_m: Vec<(u64, f32)>,
    pub dog_min_displacement_m: f32,
    pub dog_max_displacement_m: f32,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct LoadReport {
    pub params: LoadConfig,
    pub loss_model_note: String,
    pub clients: Vec<ClientReport>,
    pub server: ServerReport,
}

/// 渲染 Markdown 报告(只报告实测数,不写硬门禁判据;M05-1 §5.3)。
pub fn render_markdown(report: &LoadReport) -> String {
    let mut md = String::new();
    md.push_str("# REQ-014 M05 负载测量报告\n\n");
    md.push_str("## 参数与注入说明\n\n");
    md.push_str(&format!(
        "- clients={}, layout={}, dogs={}, dog_controller={} (实际挂载: {}), dog_motion={}\n",
        report.params.clients,
        report.params.layout.as_str(),
        report.params.dogs,
        report.params.dog_controller.as_str(),
        report.server.dog_controller_actual,
        report.params.dog_motion.as_str(),
    ));
    md.push_str(&format!(
        "- ticks={}, rtt_ms={}, jitter_ms={}, loss_pct={:.2}%, seed={}\n",
        report.params.ticks,
        report.params.rtt_ms,
        report.params.jitter_ms,
        report.params.loss_pct,
        report.params.seed,
    ));
    md.push_str(&format!("- 丢包模型声明: {}\n", report.loss_model_note));
    md.push_str("- 插值欠载测量说明: 60Hz 定时采样(16.667ms); tier==1 按 render_clock.now(), tier==2 按 render_clock.now()-24.0(对齐客户端 L2_EXTRA_DELAY_TICKS); tier==0 L0 旁路; EntityMirror 不调 set_defs(只关心根轨道时序)\n\n");

    md.push_str("## 服务器四相位耗时与策略统计\n\n");
    md.push_str(&format!(
        "- ticks_run={}, dogs_spawned={}, policy_infer_count={}, policy_timeouts={}\n",
        report.server.ticks_run,
        report.server.dogs_spawned,
        report.server.policy_infer_count,
        report.server.policy_timeouts,
    ));
    md.push_str(&format!(
        "- 狗根位移(客户端采样): count={}, min={:.3}m, max={:.3}m\n\n",
        report.server.dog_displacements_m.len(),
        report.server.dog_min_displacement_m,
        report.server.dog_max_displacement_m,
    ));
    md.push_str("| 相位 | samples | P50 (ms) | P95 (ms) | P99 (ms) |\n");
    md.push_str("|---|---|---|---|---|\n");
    for (idx, name) in ["Control", "Sim", "Orchestrate", "Emit"].iter().enumerate() {
        md.push_str(&format!(
            "| {name} | {} | {:.3} | {:.3} | {:.3} |\n",
            report.server.phase_samples[idx],
            report.server.phase_p50_ms[idx],
            report.server.phase_p95_ms[idx],
            report.server.phase_p99_ms[idx],
        ));
    }

    md.push_str("\n## 每客户端流量、L0 时延与插值欠载\n\n");
    md.push_str("| idx | player | wire_bytes | recv_bytes | frames | B/s P50 | B/s P95 | B/s P99 | L0 帧 | burst L0 max gap (ms) | handshake RTT (ms) | L0 lat P50/P95/P99 (ms) | interp total/underrun/clamped/past | underrun% | render_frames | L1 t/u/c/p (u%) | L2 t/u/c/p (u%) |\n");
    md.push_str("|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|\n");
    for c in &report.clients {
        md.push_str(&format!(
            "| {} | {} | {} | {} | {} | {} | {} | {} | {} | {:.2} | {:.2} | {:.2}/{:.2}/{:.2} | {}/{}/{}/{} | {:.2}% | {} | {}/{}/{}/{} ({:.2}%) | {}/{}/{}/{} ({:.2}%) |\n",
            c.client_index,
            c.player_id,
            c.wire_bytes,
            c.client_recv_bytes,
            c.frames,
            c.bytes_per_sec_p50,
            c.bytes_per_sec_p95,
            c.bytes_per_sec_p99,
            c.l0_frames_received,
            c.max_l0_gap_ms_burst,
            c.handshake_rtt_ms,
            c.l0_latency_p50_ms,
            c.l0_latency_p95_ms,
            c.l0_latency_p99_ms,
            c.interp.total,
            c.interp.underrun,
            c.interp.clamped,
            c.interp.past_frozen,
            c.underrun_rate * 100.0,
            c.interp_render_frames,
            c.interp_l1.total,
            c.interp_l1.underrun,
            c.interp_l1.clamped,
            c.interp_l1.past_frozen,
            c.l1_underrun_rate * 100.0,
            c.interp_l2.total,
            c.interp_l2.underrun,
            c.interp_l2.clamped,
            c.interp_l2.past_frozen,
            c.l2_underrun_rate * 100.0,
        ));
    }

    md.push_str("\n## 逐帧型流量分解\n\n");
    md.push_str("| idx | class | frames | bytes | share% | B/s P50 | B/s P95 | B/s P99 |\n");
    md.push_str("|---|---|---|---|---|---|---|---|\n");
    for c in &report.clients {
        for (class, st) in &c.type_stats {
            let share_pct = if c.wire_bytes == 0 {
                0.0
            } else {
                (st.bytes as f64) * 100.0 / (c.wire_bytes as f64)
            };
            md.push_str(&format!(
                "| {} | {} | {} | {} | {:.2}% | {} | {} | {} |\n",
                c.client_index,
                class,
                st.frames,
                st.bytes,
                share_pct,
                st.bytes_per_sec_p50,
                st.bytes_per_sec_p95,
                st.bytes_per_sec_p99,
            ));
        }
    }
    md
}

pub fn write_reports(report: &LoadReport, out_dir: &Path) -> std::io::Result<()> {
    std::fs::create_dir_all(out_dir)?;
    let json = serde_json::to_string_pretty(report)
        .map_err(|e| std::io::Error::other(format!("report.json 序列化失败: {e}")))?;
    std::fs::write(out_dir.join("report.json"), json)?;
    let md = render_markdown(report);
    std::fs::write(out_dir.join("report.md"), md)?;
    Ok(())
}

// ===================================================================== 本地延迟代理

/// 为单个客户端启动本地双向延迟代理(保留 TCP 严格 FIFO 序)。
async fn spawn_delay_proxy(
    target: SocketAddr,
    rtt_ms: u64,
    jitter_ms: u64,
    loss_pct: f64,
    seed: u64,
) -> std::io::Result<(SocketAddr, tokio::task::JoinHandle<()>)> {
    let listener = TcpListener::bind("127.0.0.1:0").await?;
    let local_addr = listener.local_addr()?;
    let handle = tokio::spawn(async move {
        let Ok((inbound, _)) = listener.accept().await else {
            return;
        };
        let _ = inbound.set_nodelay(true);
        let Ok(outbound) = TcpStream::connect(target).await else {
            return;
        };
        let _ = outbound.set_nodelay(true);
        let (in_r, in_w) = inbound.into_split();
        let (out_r, out_w) = outbound.into_split();
        let c2s = tokio::spawn(pump_delayed(
            in_r,
            out_w,
            rtt_ms,
            jitter_ms,
            loss_pct,
            Lcg::new(seed ^ 0xA5A5_5A5A_1234_5678),
        ));
        let s2c = tokio::spawn(pump_delayed(
            out_r,
            in_w,
            rtt_ms,
            jitter_ms,
            loss_pct,
            Lcg::new(seed ^ 0x5A5A_A5A5_8765_4321),
        ));
        let _ = tokio::join!(c2s, s2c);
    });
    Ok((local_addr, handle))
}

async fn pump_delayed(
    mut reader: tokio::net::tcp::OwnedReadHalf,
    mut writer: tokio::net::tcp::OwnedWriteHalf,
    rtt_ms: u64,
    jitter_ms: u64,
    loss_pct: f64,
    mut rng: Lcg,
) {
    let (tx, mut rx) = mpsc::unbounded_channel::<(Instant, Vec<u8>)>();
    let writer_task = tokio::spawn(async move {
        while let Some((deliver_at, data)) = rx.recv().await {
            #[allow(clippy::disallowed_methods)]
            let now = Instant::now();
            if deliver_at > now {
                tokio::time::sleep(deliver_at - now).await;
            }
            if writer.write_all(&data).await.is_err() {
                return;
            }
        }
        let _ = writer.shutdown().await;
    });

    let mut buf = [0u8; 16 * 1024];
    let mut last_deliver: Option<Instant> = None;
    loop {
        match reader.read(&mut buf).await {
            Ok(0) | Err(_) => break,
            Ok(n) => {
                let delay_ms = sample_one_way_delay_ms(&mut rng, rtt_ms, jitter_ms, loss_pct);
                #[allow(clippy::disallowed_methods)]
                let now = Instant::now();
                let mut deliver_at = now + Duration::from_secs_f64(delay_ms / 1000.0);
                if let Some(prev) = last_deliver
                    && deliver_at < prev
                {
                    deliver_at = prev;
                }
                last_deliver = Some(deliver_at);
                if tx.send((deliver_at, buf[..n].to_vec())).is_err() {
                    break;
                }
            }
        }
    }
    drop(tx);
    let _ = writer_task.await;
}

// ===================================================================== 客户端任务

#[derive(Debug, Clone, Copy)]
struct DogTrack {
    first_tick: u64,
    first_pos: Vec3,
    last_tick: u64,
    last_pos: Vec3,
}

impl DogTrack {
    fn update(&mut self, tick: u64, pos: Vec3) {
        if tick < self.first_tick {
            self.first_tick = tick;
            self.first_pos = pos;
        }
        if tick >= self.last_tick {
            self.last_tick = tick;
            self.last_pos = pos;
        }
    }

    fn merge(&mut self, other: Self) {
        if other.first_tick < self.first_tick {
            self.first_tick = other.first_tick;
            self.first_pos = other.first_pos;
        }
        if other.last_tick > self.last_tick {
            self.last_tick = other.last_tick;
            self.last_pos = other.last_pos;
        }
    }
}

struct ClientRunOutput {
    client_index: usize,
    player_id: InputSource,
    layout_pos: [f32; 3],
    self_entity: Option<EntityId>,
    client_recv_bytes: u64,
    frames: u64,
    sec_buckets: Vec<u64>,
    l0_frames_received: u64,
    max_l0_gap_ms_burst: f64,
    handshake_rtt_ms: f64,
    type_stats: BTreeMap<&'static str, TypeStat>,
    l0_latency_samples_ms: Vec<f64>,
    interp: InterpStatsSnapshot,
    dog_tracks: BTreeMap<EntityId, DogTrack>,
    welcome_tick: u64,
    last_tick: u64,
    interp_render_frames: u64,
    interp_l1: InterpStatsSnapshot,
    interp_l2: InterpStatsSnapshot,
}

fn s2c_tick(msg: &S2C) -> Option<u64> {
    match msg {
        S2C::Welcome { tick, .. }
        | S2C::EntityStates { tick, .. }
        | S2C::DebugStats { tick, .. }
        | S2C::AgentStates { tick, .. }
        | S2C::InputAck { tick, .. }
        | S2C::Correction { tick, .. }
        | S2C::PerfStats { tick, .. }
        | S2C::AgentStatesCompact { tick, .. }
        | S2C::AgentStatesLite { tick, .. } => Some(tick.0),
        _ => None,
    }
}

fn try_pop_wire_frame(buf: &mut Vec<u8>) -> Option<Vec<u8>> {
    if buf.len() < 4 {
        return None;
    }
    let len = u32::from_le_bytes([buf[0], buf[1], buf[2], buf[3]]) as usize;
    if len > FRAME_MAX {
        return None;
    }
    let total = 4 + len;
    if buf.len() < total {
        return None;
    }
    Some(buf.drain(..total).collect())
}

#[allow(clippy::too_many_arguments)]
async fn run_client_task(
    client_index: usize,
    connect_addr: SocketAddr,
    layout_pos: Vec3,
    quad_hash: Option<BodyHash>,
    retry_interval_ms: u64,
    global_max_tick: Arc<AtomicU64>,
    welcome_tx: mpsc::UnboundedSender<(usize, InputSource)>,
    mut stop_rx: watch::Receiver<bool>,
) -> ClientRunOutput {
    let stream = TcpStream::connect(connect_addr)
        .await
        .expect("客户端 TCP 连入");
    let _ = stream.set_nodelay(true);
    let (mut r, mut w) = stream.into_split();

    #[allow(clippy::disallowed_methods)]
    let handshake_t0 = Instant::now();
    let init_msgs = [
        C2S::Hello {
            client_id: (client_index as u64) + 1,
        },
        C2S::Subscribe {
            view_distance: DEFAULT_VIEW_DISTANCE,
        },
        C2S::SetAgentStream { lod: true },
        C2S::SubscribeDebug,
        C2S::MoveObserver {
            position: layout_pos,
        },
    ];
    for msg in &init_msgs {
        w.write_all(&encode_c2s_frame(msg))
            .await
            .expect("客户端初始化帧写入");
    }

    let capsule_pos = Vec3::new(layout_pos.x, CAPSULE_SPAWN_Y, layout_pos.z);

    let mut read_buf: Vec<u8> = Vec::with_capacity(64 * 1024);
    let mut chunk = [0u8; 16 * 1024];
    let mut client_recv_bytes: u64 = 0;
    let mut frames: u64 = 0;
    let mut player_id: Option<InputSource> = None;
    let mut handshake_rtt_ms: f64 = 0.0;
    let mut welcome_tick: u64 = 0;
    let mut welcome_wall_ms: f64 = 0.0;
    let mut self_entity: Option<EntityId> = None;
    let mut possessed = false;
    let mut sent_goodbye = false;

    let mut l0_frames_received: u64 = 0;
    let mut last_l0_at: Option<Instant> = None;
    let mut max_l0_gap_ms_burst: f64 = 0.0;
    let mut l0_latency_samples_ms: Vec<f64> = Vec::new();
    let mut type_stats: BTreeMap<&'static str, TypeStat> = BTreeMap::new();

    let mut mirror = EntityMirror::new();
    let mut interp_buf: InterpBuffer<AgentView> = InterpBuffer::new();
    let mut render_clock = RenderClock::new(DEFAULT_BUFFER_TICKS);
    let mut client_max_tick: u64 = 0;
    let mut interp_render_frames: u64 = 0;
    let mut interp_l1 = InterpStatsSnapshot::default();
    let mut interp_l2 = InterpStatsSnapshot::default();

    let mut agent_hashes: BTreeMap<EntityId, BodyHash> = BTreeMap::new();
    let mut dog_tracks: BTreeMap<EntityId, DogTrack> = BTreeMap::new();

    #[allow(clippy::disallowed_methods)]
    let start_instant = Instant::now();
    let mut sec_buckets: Vec<u64> = Vec::new();
    let mut retry_ticker = tokio::time::interval(Duration::from_millis(retry_interval_ms));
    retry_ticker.set_missed_tick_behavior(tokio::time::MissedTickBehavior::Skip);
    retry_ticker.tick().await;
    let mut keepalive_ticker = tokio::time::interval(Duration::from_secs(2));
    keepalive_ticker.set_missed_tick_behavior(tokio::time::MissedTickBehavior::Skip);
    keepalive_ticker.tick().await;
    let mut render_ticker =
        tokio::time::interval(Duration::from_micros(RENDER_FRAME_INTERVAL_MICROS));
    render_ticker.set_missed_tick_behavior(tokio::time::MissedTickBehavior::Skip);
    render_ticker.tick().await;
    #[allow(clippy::disallowed_methods)]
    let mut last_advance = Instant::now();

    loop {
        tokio::select! {
            biased;

            changed = stop_rx.changed(), if !sent_goodbye => {
                if changed.is_ok() && *stop_rx.borrow() {
                    sent_goodbye = true;
                    let _ = w.write_all(&encode_c2s_frame(&C2S::Goodbye)).await;
                    let _ = w.flush().await;
                }
            }

            _ = retry_ticker.tick(), if !sent_goodbye && player_id.is_some() && !possessed => {
                match self_entity {
                    None => {
                        let _ = w.write_all(&encode_c2s_frame(&C2S::SpawnAgent {
                            body: "capsule".to_string(),
                            position: capsule_pos,
                            yaw: 0.0,
                        })).await;
                    }
                    Some(entity) => {
                        let _ = w.write_all(&encode_c2s_frame(&C2S::Possess { entity })).await;
                    }
                }
            }

            _ = keepalive_ticker.tick(), if !sent_goodbye => {
                let _ = w.write_all(&encode_c2s_frame(&C2S::Ping)).await;
            }

            _ = render_ticker.tick(), if !sent_goodbye => {
                #[allow(clippy::disallowed_methods)]
                let now = Instant::now();
                let dt_wall_secs = now.duration_since(last_advance).as_secs_f64();
                last_advance = now;
                render_clock.advance(dt_wall_secs * 60.0);
                interp_render_frames += 1;
                sample_interp_frame(
                    &interp_buf,
                    &mirror.agent_tiers,
                    render_clock.now(),
                    &mut interp_l1,
                    &mut interp_l2,
                );
            }

            read_res = r.read(&mut chunk) => {
                match read_res {
                    Ok(0) | Err(_) => break,
                    Ok(n) => {
                        client_recv_bytes += n as u64;
                        if !sent_goodbye {
                            #[allow(clippy::disallowed_methods)]
                            let sec = start_instant.elapsed().as_secs() as usize;
                            if sec_buckets.len() <= sec {
                                sec_buckets.resize(sec + 1, 0);
                            }
                            sec_buckets[sec] += n as u64;
                        }
                        read_buf.extend_from_slice(&chunk[..n]);
                        while let Some(raw) = try_pop_wire_frame(&mut read_buf) {
                            frames += 1;
                            let frame_len = raw.len() as u64;
                            let decoded = decode_frame(&raw);
                            let class = decoded.as_ref().map_or(UNDECODABLE_CLASS, classify_frame);
                            if !sent_goodbye {
                                #[allow(clippy::disallowed_methods)]
                                let sec = start_instant.elapsed().as_secs() as usize;
                                accumulate_type(&mut type_stats, class, sec, frame_len);
                            } else {
                                accumulate_type_totals_only(&mut type_stats, class, frame_len);
                            }
                            let Some(s2c) = decoded else {
                                continue;
                            };
                            mirror.apply(&s2c);
                            match &s2c {
                                S2C::AgentStatesCompact {
                                    tick,
                                    states,
                                    removed,
                                    full,
                                    ..
                                } => {
                                    let ids: Vec<EntityId> =
                                        states.iter().map(|s| s.entity).collect();
                                    sync_agent_interp(
                                        &mut interp_buf,
                                        &mut render_clock,
                                        &mirror,
                                        tick.0,
                                        &ids,
                                        removed,
                                        *full,
                                    );
                                }
                                S2C::AgentStatesLite {
                                    tick,
                                    states,
                                    removed,
                                    full,
                                    ..
                                } => {
                                    let ids: Vec<EntityId> =
                                        states.iter().map(|s| s.entity).collect();
                                    sync_agent_interp(
                                        &mut interp_buf,
                                        &mut render_clock,
                                        &mirror,
                                        tick.0,
                                        &ids,
                                        removed,
                                        *full,
                                    );
                                }
                                S2C::AgentStates {
                                    tick,
                                    states,
                                    removed,
                                    full,
                                } => {
                                    let ids: Vec<EntityId> =
                                        states.iter().map(|(id, _, _)| *id).collect();
                                    sync_agent_interp(
                                        &mut interp_buf,
                                        &mut render_clock,
                                        &mirror,
                                        tick.0,
                                        &ids,
                                        removed,
                                        *full,
                                    );
                                }
                                _ => {}
                            }
                            if let Some(t) = s2c_tick(&s2c) {
                                client_max_tick = client_max_tick.max(t);
                                global_max_tick.fetch_max(t, Ordering::Relaxed);
                            }
                            match s2c {
                                S2C::Welcome { player_id: pid, tick } => {
                                    if player_id.is_none() {
                                        #[allow(clippy::disallowed_methods)]
                                        {
                                            handshake_rtt_ms =
                                                handshake_t0.elapsed().as_secs_f64() * 1000.0;
                                            welcome_wall_ms =
                                                start_instant.elapsed().as_secs_f64() * 1000.0;
                                        }
                                        welcome_tick = tick.0;
                                        player_id = Some(pid);
                                        let _ = welcome_tx.send((client_index, pid));
                                        // 立即发首轮胶囊生成请求(后续若 chunk 未就绪由 retry_ticker 定时重试)。
                                        let _ = w.write_all(&encode_c2s_frame(&C2S::SpawnAgent {
                                            body: "capsule".to_string(),
                                            position: capsule_pos,
                                            yaw: 0.0,
                                        })).await;
                                        retry_ticker.reset();
                                    }
                                }
                                S2C::Spawned { entity } => {
                                    if self_entity.is_none() {
                                        self_entity = Some(entity);
                                        let _ = w.write_all(&encode_c2s_frame(&C2S::Possess { entity })).await;
                                        retry_ticker.reset();
                                    }
                                }
                                S2C::Possessed { entity } => {
                                    if entity.is_some() && entity == self_entity {
                                        possessed = true;
                                    }
                                }
                                S2C::AgentMeta { entries } => {
                                    for (id, hash) in entries {
                                        agent_hashes.insert(id, hash);
                                    }
                                }
                                S2C::AgentStatesCompact { tick, tier, states, .. } => {
                                    if tier == 0
                                        && states.iter().any(|p| Some(p.entity) == self_entity)
                                    {
                                        #[allow(clippy::disallowed_methods)]
                                        let recv_wall_ms =
                                            start_instant.elapsed().as_secs_f64() * 1000.0;
                                        l0_latency_samples_ms.push(l0_latency_ms(
                                            welcome_wall_ms,
                                            welcome_tick,
                                            recv_wall_ms,
                                            tick.0,
                                        ));
                                    }
                                    for pose in states {
                                        let pos = Vec3::from_array(pose.root_pos);
                                        if tier == 0 && Some(pose.entity) == self_entity {
                                            l0_frames_received += 1;
                                            if tick.0 <= welcome_tick.saturating_add(BURST_L0_TICKS) {
                                                #[allow(clippy::disallowed_methods)]
                                                let now = Instant::now();
                                                if let Some(prev) = last_l0_at {
                                                    let gap_ms =
                                                        now.duration_since(prev).as_secs_f64() * 1000.0;
                                                    if gap_ms > max_l0_gap_ms_burst {
                                                        max_l0_gap_ms_burst = gap_ms;
                                                    }
                                                }
                                                last_l0_at = Some(now);
                                            }
                                        }
                                        if let Some(qh) = quad_hash
                                            && agent_hashes.get(&pose.entity) == Some(&qh)
                                        {
                                            dog_tracks
                                                .entry(pose.entity)
                                                .and_modify(|tr| tr.update(tick.0, pos))
                                                .or_insert(DogTrack {
                                                    first_tick: tick.0,
                                                    first_pos: pos,
                                                    last_tick: tick.0,
                                                    last_pos: pos,
                                                });
                                        }
                                    }
                                }
                                S2C::AgentStatesLite {
                                    tick,
                                    origin_chunk,
                                    states,
                                    ..
                                } => {
                                    let (cx, cz) = unpack_origin_chunk(&origin_chunk);
                                    let origin = Vec3::new((cx * 16) as f32, 0.0, (cz * 16) as f32);
                                    for pose in states {
                                        if let Some(qh) = quad_hash
                                            && agent_hashes.get(&pose.entity) == Some(&qh)
                                        {
                                            let pos = origin + unpack_lite_pos(&pose.rel_pos);
                                            dog_tracks
                                                .entry(pose.entity)
                                                .and_modify(|tr| tr.update(tick.0, pos))
                                                .or_insert(DogTrack {
                                                    first_tick: tick.0,
                                                    first_pos: pos,
                                                    last_tick: tick.0,
                                                    last_pos: pos,
                                                });
                                        }
                                    }
                                }
                                S2C::AgentStates { tick, states, .. } => {
                                    for (id, hash, links) in states {
                                        agent_hashes.insert(id, hash);
                                        if let Some(root) = links.first()
                                            && let Some(qh) = quad_hash
                                            && hash == qh
                                        {
                                            let pos = root.translation;
                                            dog_tracks
                                                .entry(id)
                                                .and_modify(|tr| tr.update(tick.0, pos))
                                                .or_insert(DogTrack {
                                                    first_tick: tick.0,
                                                    first_pos: pos,
                                                    last_tick: tick.0,
                                                    last_pos: pos,
                                                });
                                        }
                                    }
                                }
                                _ => {}
                            }
                        }
                    }
                }
            }
        }
    }

    ClientRunOutput {
        client_index,
        player_id: player_id.expect("客户端退出前必须已收到 Welcome"),
        layout_pos: layout_pos.to_array(),
        self_entity,
        client_recv_bytes,
        frames,
        sec_buckets,
        l0_frames_received,
        max_l0_gap_ms_burst,
        handshake_rtt_ms,
        type_stats,
        l0_latency_samples_ms,
        interp: interp_buf.stats(),
        dog_tracks,
        welcome_tick,
        last_tick: client_max_tick,
        interp_render_frames,
        interp_l1,
        interp_l2,
    }
}

// ===================================================================== 负载主入口

/// 构造仓库根 `assets/` 绝对路径(`CARGO_MANIFEST_DIR/../../assets`,R1-3)。
pub fn repo_assets_dir(sub: &str) -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("../../assets")
        .join(sub)
}

/// 运行一次完整负载场景并写出 `report.json` 与 `report.md`。
pub fn run_load(cfg: LoadConfig) -> LoadReport {
    validate_load_config(&cfg).expect("load_matrix 参数合法");
    let data_dir = tempfile::Builder::new()
        .prefix("load_matrix_")
        .tempdir()
        .expect("创建临时 data_dir");

    let mut server_cfg = Config::load(None).expect("Config::load(None)");
    server_cfg.data_dir = data_dir.path().to_path_buf();
    server_cfg.listen_addr = "127.0.0.1:0".to_string();
    server_cfg.bodies_dir = repo_assets_dir("bodies");
    server_cfg.policies_dir = repo_assets_dir("policies");
    server_cfg.agents = build_dog_configs(cfg.dogs, cfg.dog_controller, cfg.dog_motion);

    let (session, log, store, _resume_from, spawn_next_seq, resume) =
        bootstrap(&server_cfg, || Box::new(SimpleRegistry::builtin())).expect("bootstrap 装配");
    let (provider, new_sim, bodies) = wire_provider_and_new_sim(server_cfg.clone(), &store, || {
        Box::new(SimpleRegistry::builtin())
    })
    .expect("wire_provider_and_new_sim");
    let quad_hash = bodies.hash_of("quad");

    let net_rt = tokio::runtime::Builder::new_current_thread()
        .enable_all()
        .build()
        .expect("网络 runtime 构建失败");

    let network = net_rt
        .block_on(assemble_network(&server_cfg))
        .expect("网络监听启动失败");
    let server_addr = network.addr;
    let hub: Arc<OutboundHub> = network.observe.hub.clone();

    let (cmd_tx, cmd_rx) = tokio::sync::mpsc::channel::<DriverCommand>(server_cfg.inbox_capacity);
    let (driver_thread, outcome_rx) = spawn_driver_thread(DriverArgs {
        config: server_cfg,
        session,
        store,
        log,
        commands: cmd_rx,
        listen_ctrl_c: false,
        provider,
        new_sim,
        observe: Some(network.observe),
        spawn_next_seq,
        bodies,
        resume,
    });

    let use_proxy = cfg.rtt_ms > 0 || cfg.jitter_ms > 0 || cfg.loss_pct > 0.0;
    let global_max_tick = Arc::new(AtomicU64::new(0));
    let (stop_tx, stop_rx) = watch::channel(false);
    let (welcome_tx, mut welcome_rx) = mpsc::unbounded_channel::<(usize, InputSource)>();

    let (client_outputs, conn_counters, outcome) = net_rt.block_on(async move {
        let mut proxy_handles = Vec::new();
        let mut client_handles = Vec::new();

        for i in 0..cfg.clients {
            let connect_addr = if use_proxy {
                let (addr, ph) = spawn_delay_proxy(
                    server_addr,
                    cfg.rtt_ms,
                    cfg.jitter_ms,
                    cfg.loss_pct,
                    cfg.seed
                        .wrapping_add((i as u64 + 1).wrapping_mul(0x9E37_79B9)),
                )
                .await
                .expect("启动本地代理");
                proxy_handles.push(ph);
                addr
            } else {
                server_addr
            };
            let pos = client_observer_pos(cfg.layout, i, cfg.clients);
            client_handles.push(tokio::spawn(run_client_task(
                i,
                connect_addr,
                pos,
                quad_hash,
                spawn_retry_interval_ms(cfg.rtt_ms),
                global_max_tick.clone(),
                welcome_tx.clone(),
                stop_rx.clone(),
            )));
        }
        drop(welcome_tx);

        // 等待全部客户端完成握手并抓取每连接 Arc<ConnCounters>(先于断连注销)。
        let wall_budget = Duration::from_secs(cfg.ticks / 60 + 60);
        #[allow(clippy::disallowed_methods)]
        let deadline = Instant::now() + wall_budget;
        let mut player_ids: BTreeMap<usize, InputSource> = BTreeMap::new();
        let mut counters_map: BTreeMap<usize, Arc<ConnCounters>> = BTreeMap::new();

        while player_ids.len() < cfg.clients {
            #[allow(clippy::disallowed_methods)]
            let now = Instant::now();
            if now >= deadline {
                panic!(
                    "load_matrix 等待全部客户端 Welcome 超时({} / {}, 上限 {}s)",
                    player_ids.len(),
                    cfg.clients,
                    wall_budget.as_secs()
                );
            }
            let remain = deadline - now;
            match tokio::time::timeout(remain, welcome_rx.recv()).await {
                Ok(Some((idx, pid))) => {
                    player_ids.insert(idx, pid);
                    // net.rs 先写 Welcome 再 register_counters:短轮询确保拿到计数器 Arc。
                    let mut got = None;
                    for _ in 0..500 {
                        if let Some(c) = hub.counters(&pid) {
                            got = Some(c);
                            break;
                        }
                        tokio::time::sleep(Duration::from_millis(1)).await;
                    }
                    let c =
                        got.unwrap_or_else(|| panic!("hub.counters({pid:?}) 在 Welcome 后未注册"));
                    counters_map.insert(idx, c);
                }
                Ok(None) => panic!("客户端 Welcome 通道提前关闭"),
                Err(_) => panic!("等待 Welcome 超时"),
            }
        }

        // 等客户端收到的最大拍号达到目标 ticks(超时 fail-stop)。
        loop {
            if global_max_tick.load(Ordering::Relaxed) >= cfg.ticks {
                break;
            }
            #[allow(clippy::disallowed_methods)]
            if Instant::now() >= deadline {
                panic!(
                    "load_matrix 等待 tick >= {} 超时(当前最大 tick = {}, 上限 {}s)",
                    cfg.ticks,
                    global_max_tick.load(Ordering::Relaxed),
                    wall_budget.as_secs()
                );
            }
            tokio::time::sleep(Duration::from_millis(10)).await;
        }

        // 1. 先停驱动(不再往出站队列入新帧)并收 DriverOutcome。
        cmd_tx
            .send(DriverCommand::Shutdown)
            .await
            .expect("发送 DriverCommand::Shutdown");
        let outcome = tokio::time::timeout(Duration::from_secs(30), outcome_rx)
            .await
            .expect("等待 DriverOutcome 超时")
            .expect("驱动线程 panic(fail-stop)");

        // 2. 通知各客户端发 Goodbye 并读尽至 EOF(确保 wire_bytes == client_recv_bytes 逐位相等)。
        let _ = stop_tx.send(true);
        let mut outputs = Vec::with_capacity(client_handles.len());
        for h in client_handles {
            let out = tokio::time::timeout(Duration::from_secs(20), h)
                .await
                .expect("等待客户端读尽 EOF 超时")
                .expect("客户端任务 panic");
            outputs.push(out);
        }
        for ph in proxy_handles {
            let _ = tokio::time::timeout(Duration::from_secs(10), ph).await;
        }
        (outputs, counters_map, outcome)
    });

    network.shutdown.shutdown();
    net_rt.shutdown_timeout(Duration::from_secs(1));
    driver_thread.join().expect("驱动线程 join 失败");

    // 汇总每客户端指标与狗根位移(跨全部客户端合并最早首样本与最晚末样本)。
    let mut merged_dogs: BTreeMap<EntityId, DogTrack> = BTreeMap::new();
    let mut clients = Vec::with_capacity(client_outputs.len());
    for out in client_outputs {
        for (eid, tr) in out.dog_tracks {
            merged_dogs
                .entry(eid)
                .and_modify(|cur| cur.merge(tr))
                .or_insert(tr);
        }
        let counters = &conn_counters[&out.client_index];
        let (bps_p50, bps_p95, bps_p99) = bucket_percentiles(&out.sec_buckets);
        let type_stats: BTreeMap<String, TypeStatReport> = out
            .type_stats
            .into_iter()
            .map(|(class, st)| {
                let (p50, p95, p99) = bucket_percentiles(&st.sec_buckets);
                (
                    class.to_string(),
                    TypeStatReport {
                        frames: st.frames,
                        bytes: st.bytes,
                        bytes_per_sec_p50: p50,
                        bytes_per_sec_p95: p95,
                        bytes_per_sec_p99: p99,
                        sec_buckets: st.sec_buckets,
                    },
                )
            })
            .collect();
        let [l0_latency_p50_ms, l0_latency_p95_ms, l0_latency_p99_ms] =
            latency_percentiles(&out.l0_latency_samples_ms);
        let l0_latency_samples = out.l0_latency_samples_ms.len() as u64;
        let total_underrun_rate = underrun_rate(out.interp);
        let l1_underrun_rate = underrun_rate(out.interp_l1);
        let l2_underrun_rate = underrun_rate(out.interp_l2);
        clients.push(ClientReport {
            client_index: out.client_index,
            player_id: out.player_id.0,
            layout_pos: out.layout_pos,
            self_entity: out.self_entity.map(|e| e.to_bits()),
            wire_bytes: counters.wire_bytes.load(Ordering::Relaxed),
            wire_frames: counters.frames.load(Ordering::Relaxed),
            client_recv_bytes: out.client_recv_bytes,
            frames: out.frames,
            bytes_per_sec_p50: bps_p50,
            bytes_per_sec_p95: bps_p95,
            bytes_per_sec_p99: bps_p99,
            l0_frames_received: out.l0_frames_received,
            max_l0_gap_ms_burst: out.max_l0_gap_ms_burst,
            handshake_rtt_ms: out.handshake_rtt_ms,
            type_stats,
            l0_latency_p50_ms,
            l0_latency_p95_ms,
            l0_latency_p99_ms,
            l0_latency_samples,
            interp: out.interp,
            underrun_rate: total_underrun_rate,
            sec_buckets: out.sec_buckets,
            welcome_tick: out.welcome_tick,
            last_tick: out.last_tick,
            interp_render_frames: out.interp_render_frames,
            interp_l1: out.interp_l1,
            l1_underrun_rate,
            interp_l2: out.interp_l2,
            l2_underrun_rate,
        });
    }
    clients.sort_by_key(|c| c.client_index);

    let mut dog_displacements_m: Vec<(u64, f32)> = merged_dogs
        .into_iter()
        .map(|(eid, tr)| (eid.to_bits(), (tr.last_pos - tr.first_pos).length()))
        .collect();
    dog_displacements_m.sort_by_key(|(id, _)| *id);
    let (dog_min_displacement_m, dog_max_displacement_m) = if dog_displacements_m.is_empty() {
        (0.0, 0.0)
    } else {
        let mut mn = f32::INFINITY;
        let mut mx = 0.0_f32;
        for &(_, d) in &dog_displacements_m {
            mn = mn.min(d);
            mx = mx.max(d);
        }
        (mn, mx)
    };

    let dog_controller_actual = if cfg.dogs == 0 {
        "None".to_string()
    } else {
        match cfg.dog_controller {
            DogController::Policy => "Policy(quad_gpu1)".to_string(),
            DogController::Trot => "Script(QuadTrot)".to_string(),
        }
    };

    let report = LoadReport {
        params: cfg.clone(),
        loss_model_note: LOSS_APPROX_NOTE.to_string(),
        clients,
        server: ServerReport {
            ticks_run: outcome.ticks_run,
            phase_p50_ms: outcome.phase_percentiles.p50_ms,
            phase_p95_ms: outcome.phase_percentiles.p95_ms,
            phase_p99_ms: outcome.phase_percentiles.p99_ms,
            phase_samples: outcome.phase_percentiles.samples,
            policy_infer_count: outcome.controller_counters.policy_inferences,
            policy_timeouts: outcome.controller_counters.policy_timeouts,
            dog_controller_requested: cfg.dog_controller.as_str().to_string(),
            dog_controller_actual,
            dogs_spawned: outcome.startup_counters.spawned,
            dog_displacements_m,
            dog_min_displacement_m,
            dog_max_displacement_m,
        },
    };

    write_reports(&report, &cfg.out_dir).expect("写出 load_matrix 报告");
    report
}

#[allow(dead_code)]
fn main() {
    let cfg = parse_args(std::env::args()).unwrap_or_else(|e| {
        eprintln!("参数错误: {e}");
        std::process::exit(2);
    });
    let report = run_load(cfg);
    println!(
        "load_matrix 完成: ticks={}, clients={}, dogs={}, sim_p50={:.3}ms, sim_p95={:.3}ms, out={}",
        report.server.ticks_run,
        report.clients.len(),
        report.server.dogs_spawned,
        report.server.phase_p50_ms[1],
        report.server.phase_p95_ms[1],
        report.params.out_dir.display(),
    );
}
