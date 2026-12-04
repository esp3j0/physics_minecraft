//! REQ-014 M05-1 自证测试(仿 `s02_stress_baseline.rs`,经 `#[path]` 引入 example):
//! - T2:跨 runtime 真 TCP 全链路(`assemble_network` + `spawn_driver_thread` + 双客户端
//!   编辑互见 + 附身互斥抽查);
//! - T8(R1-1):秒桶百分位 20 桶 `[50,100,...,1000]` → `p50=500, p95=950, p99=1000`;
//! - T9:LCG(seed=42) 前 3 输出与架构师独立 BigInt 手算逐位相等;
//! - T10(含 T7/R1-2/R1-4):2 客户端 spread + 2 狗 + 300 ticks 无注入集成自证;
//! - T11:1 客户端 `--rtt-ms 40` 代理延迟下界锚(`Hello→Welcome >= 35ms` 且报告回显 `rtt_ms=40`)。

#[allow(dead_code)]
#[path = "../examples/load_matrix.rs"]
mod load_matrix;

#[allow(dead_code)]
#[path = "../examples/chunk_lz4_probe.rs"]
mod chunk_lz4_probe;

use std::collections::BTreeMap;
use std::net::SocketAddr;
use std::time::{Duration, Instant};

use app::config::{Config, StartupController};
use app::driver::{
    DriverArgs, DriverCommand, bootstrap, spawn_driver_thread, wire_provider_and_new_sim,
};
use app::net::assemble_network;
use client_core::entities::AgentView;
use client_core::interp::{InterpBuffer, InterpStatsSnapshot};
use load_matrix::{
    AGENT_SPAWN_Y, DogController, DogMotion, L2_EXTRA_DELAY_TICKS, Layout, Lcg, LoadConfig,
    TypeStat, accumulate_type, bucket_percentiles, build_dog_configs, classify_frame,
    l0_latency_ms, latency_percentiles, repo_assets_dir, sample_interp_frame, sample_tick_for_tier,
    spawn_retry_interval_ms, underrun_rate,
};
use messaging::{InputSource, SimCommand};
use sim_api::proto::{C2S, DebugCounters, S2C, decode_frame, encode_c2s_frame};
use tokio::io::{AsyncReadExt, AsyncWriteExt};
use tokio::net::TcpStream;
use tokio::sync::mpsc;
use types::glam::{Quat, Vec3};
use types::{BlockId, BlockPos, BodyHash, ChunkPos, EntityId, EntityState, Tick};
use voxel::{Chunk, SimpleRegistry};

/// T2 迷你 TCP 客户端(真时钟跨 runtime 通信)。
struct MiniTcp {
    w: tokio::net::tcp::OwnedWriteHalf,
}

impl MiniTcp {
    async fn send(&mut self, c2s: &C2S) -> std::io::Result<()> {
        self.w.write_all(&encode_c2s_frame(c2s)).await
    }
}

async fn connect_tcp(addr: SocketAddr) -> (MiniTcp, mpsc::UnboundedReceiver<S2C>) {
    let stream = TcpStream::connect(addr).await.expect("TCP 连入");
    let _ = stream.set_nodelay(true);
    let (mut r, w) = stream.into_split();
    let (tx, rx) = mpsc::unbounded_channel::<S2C>();
    tokio::spawn(async move {
        let mut buf: Vec<u8> = Vec::with_capacity(16 * 1024);
        let mut chunk = [0u8; 16 * 1024];
        loop {
            let frame = loop {
                if buf.len() >= 4 {
                    let len = u32::from_le_bytes([buf[0], buf[1], buf[2], buf[3]]) as usize + 4;
                    if buf.len() >= len {
                        break buf.drain(..len).collect::<Vec<u8>>();
                    }
                }
                match r.read(&mut chunk).await {
                    Ok(0) | Err(_) => return,
                    Ok(n) => buf.extend_from_slice(&chunk[..n]),
                }
            };
            if let Some(s2c) = decode_frame(&frame)
                && tx.send(s2c).is_err()
            {
                return;
            }
        }
    });
    (MiniTcp { w }, rx)
}

async fn join_tcp(c: &mut MiniTcp, rx: &mut mpsc::UnboundedReceiver<S2C>, view: u8) -> InputSource {
    c.send(&C2S::Hello { client_id: 1 })
        .await
        .expect("Hello 写入");
    c.send(&C2S::Subscribe {
        view_distance: view,
    })
    .await
    .expect("Subscribe 写入");
    #[allow(clippy::disallowed_methods)]
    let deadline = Instant::now() + Duration::from_secs(5);
    loop {
        #[allow(clippy::disallowed_methods)]
        let now = Instant::now();
        assert!(now < deadline, "5s 内未收到 Welcome");
        match tokio::time::timeout(deadline - now, rx.recv()).await {
            Ok(Some(S2C::Welcome { player_id, .. })) => return player_id,
            Ok(Some(_)) => continue,
            Ok(None) => panic!("等 Welcome 时连接断开"),
            Err(_) => panic!("5s 内未收到 Welcome"),
        }
    }
}

/// M05-1 T2(§2.3):跨 runtime 全链路真 TCP 验收(`assemble_network` + `spawn_driver_thread` +
/// 2 客户端:A SetBlock → B 及时可见 + 附身互斥抽查)。
#[test]
fn s05_t2_cross_runtime_driver_thread_tcp() {
    let dir = tempfile::Builder::new()
        .prefix("s05_t2_")
        .tempdir()
        .expect("tempdir");
    let mut cfg = Config::load(None).expect("Config::load(None)");
    cfg.data_dir = dir.path().to_path_buf();
    cfg.listen_addr = "127.0.0.1:0".to_string();
    cfg.bodies_dir = repo_assets_dir("bodies");
    cfg.policies_dir = repo_assets_dir("policies");
    cfg.cohesion.enabled = false;

    let (session, log, store, _resume_from, spawn_next_seq, resume) =
        bootstrap(&cfg, || Box::new(SimpleRegistry::builtin())).expect("bootstrap");
    let (provider, new_sim, bodies) =
        wire_provider_and_new_sim(cfg.clone(), &store, || Box::new(SimpleRegistry::builtin()))
            .expect("wire_provider_and_new_sim");

    let net_rt = tokio::runtime::Builder::new_current_thread()
        .enable_all()
        .build()
        .expect("网络 runtime");
    let network = net_rt
        .block_on(assemble_network(&cfg))
        .expect("assemble_network");
    let addr = network.addr;

    let (cmd_tx, cmd_rx) = tokio::sync::mpsc::channel::<DriverCommand>(cfg.inbox_capacity);
    let (driver_thread, outcome_rx) = spawn_driver_thread(DriverArgs {
        config: cfg,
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

    let outcome = net_rt.block_on(async move {
        let (mut a, mut rx_a) = connect_tcp(addr).await;
        let (mut b, mut rx_b) = connect_tcp(addr).await;

        let _pa = join_tcp(&mut a, &mut rx_a, 4).await;
        let _pb = join_tcp(&mut b, &mut rx_b, 4).await;

        let obs = Vec3::new(8.0, -58.0, 8.0);
        a.send(&C2S::MoveObserver { position: obs })
            .await
            .expect("A MoveObserver");
        b.send(&C2S::MoveObserver { position: obs })
            .await
            .expect("B MoveObserver");

        // 等 chunk(0,0) 在服务端加载并下发给 A(证明区块已装载且链路就绪)。
        #[allow(clippy::disallowed_methods)]
        let chunk_deadline = Instant::now() + Duration::from_secs(10);
        let mut saw_chunk_0_0 = false;
        while !saw_chunk_0_0 {
            #[allow(clippy::disallowed_methods)]
            let now = Instant::now();
            assert!(now < chunk_deadline, "10s 内未收到 ChunkData(0,0)");
            if let Ok(Some(S2C::ChunkData { pos, .. })) =
                tokio::time::timeout(Duration::from_millis(200), rx_a.recv()).await
                && pos == ChunkPos::new(0, 0)
            {
                saw_chunk_0_0 = true;
            }
        }
        while rx_a.try_recv().is_ok() {}
        while rx_b.try_recv().is_ok() {}

        // 1. A SetBlock → B 收到 BlockUpdates(真时钟,≤ 2 拍+本地 RTT,留宽松上限 500ms 兼顾 debug 调度)。
        let target = (BlockPos::new(10, -58, 10), BlockId(1));
        #[allow(clippy::disallowed_methods)]
        let edit_t0 = Instant::now();
        a.send(&C2S::Command(SimCommand::SetBlock {
            pos: target.0,
            block: target.1,
        }))
        .await
        .expect("A SetBlock");

        let mut b_hit = false;
        #[allow(clippy::disallowed_methods)]
        let edit_deadline = Instant::now() + Duration::from_secs(5);
        while !b_hit {
            #[allow(clippy::disallowed_methods)]
            let now = Instant::now();
            assert!(now < edit_deadline, "5s 内 B 未收到 A 的 SetBlock 广播");
            if let Ok(Some(S2C::BlockUpdates { updates })) =
                tokio::time::timeout(Duration::from_millis(100), rx_b.recv()).await
                && updates.contains(&target)
            {
                b_hit = true;
            }
        }
        #[allow(clippy::disallowed_methods)]
        let edit_ms = edit_t0.elapsed().as_secs_f64() * 1000.0;
        assert!(
            edit_ms < 1000.0,
            "跨 runtime 编辑互见延迟过大: {edit_ms:.2} ms"
        );

        // 2. 附身互斥抽查:A SpawnAgent(capsule) → Possess 成功 → B 抢附身被拒。
        let mut entity_a: Option<EntityId> = None;
        #[allow(clippy::disallowed_methods)]
        let spawn_deadline = Instant::now() + Duration::from_secs(5);
        while entity_a.is_none() {
            #[allow(clippy::disallowed_methods)]
            let now = Instant::now();
            assert!(now < spawn_deadline, "5s 内 A 未收到 capsule Spawned");
            a.send(&C2S::SpawnAgent {
                body: "capsule".to_string(),
                position: Vec3::new(8.0, -59.55, 8.0),
                yaw: 0.0,
            })
            .await
            .expect("A SpawnAgent");
            if let Ok(Some(msg)) =
                tokio::time::timeout(Duration::from_millis(100), rx_a.recv()).await
            {
                if let S2C::Spawned { entity } = msg {
                    entity_a = Some(entity);
                }
                while let Ok(m) = rx_a.try_recv() {
                    if let S2C::Spawned { entity } = m {
                        entity_a = Some(entity);
                    }
                }
            }
        }
        let entity_a = entity_a.expect("已拿到 A 身体 ID");

        let mut a_possessed = false;
        #[allow(clippy::disallowed_methods)]
        let pos_deadline = Instant::now() + Duration::from_secs(5);
        while !a_possessed {
            #[allow(clippy::disallowed_methods)]
            let now = Instant::now();
            assert!(now < pos_deadline, "5s 内 A 未收到 Possessed(Some)");
            a.send(&C2S::Possess { entity: entity_a })
                .await
                .expect("A Possess");
            if let Ok(Some(msg)) =
                tokio::time::timeout(Duration::from_millis(100), rx_a.recv()).await
            {
                if msg
                    == (S2C::Possessed {
                        entity: Some(entity_a),
                    })
                {
                    a_possessed = true;
                }
                while let Ok(m) = rx_a.try_recv() {
                    if m == (S2C::Possessed {
                        entity: Some(entity_a),
                    }) {
                        a_possessed = true;
                    }
                }
            }
        }

        // B 尝试附身 A 的身体 → 必须被拒绝(无 Possessed 回执,且 outcome.agent.possess_rejected >= 1)。
        while rx_b.try_recv().is_ok() {}
        b.send(&C2S::Possess { entity: entity_a })
            .await
            .expect("B 抢附身");
        #[allow(clippy::disallowed_methods)]
        let reject_wait = Instant::now() + Duration::from_millis(250);
        loop {
            #[allow(clippy::disallowed_methods)]
            let now = Instant::now();
            if now >= reject_wait {
                break;
            }
            if let Ok(Some(S2C::Possessed { entity })) =
                tokio::time::timeout(reject_wait - now, rx_b.recv()).await
            {
                panic!("附身互斥失效:B 不应收到 Possessed({entity:?})");
            }
        }

        cmd_tx
            .send(DriverCommand::Shutdown)
            .await
            .expect("发送 Shutdown");
        tokio::time::timeout(Duration::from_secs(10), outcome_rx)
            .await
            .expect("10s 内收回 DriverOutcome")
            .expect("驱动线程未 panic")
    });

    network.shutdown.shutdown();
    net_rt.shutdown_timeout(Duration::from_secs(1));
    driver_thread.join().expect("驱动线程 join 成功");

    assert!(
        outcome.agent.possess_rejected >= 1,
        "B 抢附身必须记入 possess_rejected(实得 {})",
        outcome.agent.possess_rejected
    );
    assert_eq!(
        outcome.phase_percentiles.samples, [outcome.ticks_run; 4],
        "四相位样本数恒等于 ticks_run"
    );
}

/// M05-1 T8(R1-1 手算修订):秒桶 20 桶 `[50, 100, ..., 1000]` → `p50=500, p95=950, p99=1000`。
#[test]
fn s05_t8_bucket_percentiles_20_buckets() {
    let buckets: Vec<u64> = (1..=20).map(|i| i * 50).collect();
    assert_eq!(buckets.len(), 20);
    assert_eq!(bucket_percentiles(&buckets), (500, 950, 1000));

    // 乱序输入结果一致(杀未排序变异)。
    let mut shuffled = buckets.clone();
    shuffled.reverse();
    assert_eq!(bucket_percentiles(&shuffled), (500, 950, 1000));

    // 空输入全 0。
    assert_eq!(bucket_percentiles(&[]), (0, 0, 0));
}

/// M05-1 T9(LCG):架构师独立 BigInt 手算三常数直接写死。
#[test]
fn s05_t9_lcg_sequence_seed_42() {
    let mut rng = Lcg::new(42);
    assert_eq!(rng.next_u64(), 10_481_999_410_520_546_993);
    assert_eq!(rng.next_u64(), 4_159_066_171_780_167_020);
    assert_eq!(rng.next_u64(), 7_615_522_811_268_512_075);
}

/// M05-1 T10(含 T7/R1-2/R1-4):2 客户端 spread + 2 狗(默认 policy)+ 300 ticks 无注入。
#[test]
fn s05_t10_integration_2_clients_2_dogs_300_ticks() {
    let out = tempfile::Builder::new()
        .prefix("s05_t10_")
        .tempdir()
        .expect("tempdir");
    let cfg = LoadConfig {
        clients: 2,
        layout: Layout::Spread,
        dogs: 2,
        dog_controller: DogController::Policy,
        dog_motion: DogMotion::All,
        ticks: 300,
        rtt_ms: 0,
        jitter_ms: 0,
        loss_pct: 0.0,
        seed: 42,
        out_dir: out.path().to_path_buf(),
    };
    let report = load_matrix::run_load(cfg);

    let json_path = out.path().join("report.json");
    let md_path = out.path().join("report.md");
    assert!(json_path.exists(), "report.json 必须存在");
    assert!(md_path.exists(), "report.md 必须存在");
    let raw = std::fs::read_to_string(&json_path).expect("可读 report.json");
    let parsed: serde_json::Value = serde_json::from_str(&raw).expect("report.json 合法 JSON");
    assert_eq!(parsed["clients"].as_array().map(Vec::len), Some(2));

    // T7:每连接 wire_bytes == client_recv_bytes > 0;R1-4:每客户端收到自身实体 tier=0 帧。
    assert_eq!(report.clients.len(), 2);
    for c in &report.clients {
        assert!(
            c.wire_bytes > 0,
            "客户端 {} wire_bytes 必须 > 0",
            c.client_index
        );
        assert_eq!(
            c.wire_bytes, c.client_recv_bytes,
            "T7:客户端 {} wire_bytes({}) 必须逐位等于 client_recv_bytes({})",
            c.client_index, c.wire_bytes, c.client_recv_bytes
        );
        assert!(
            c.self_entity.is_some() && c.l0_frames_received > 0,
            "R1-4:客户端 {} 必须收到自身实体 tier=0 帧(self={:?}, l0_frames={})",
            c.client_index,
            c.self_entity,
            c.l0_frames_received
        );
    }

    // R1-2:四相位 samples 恒等于 ticks_run;phase_sim p50 > 0。
    assert!(
        report.server.ticks_run >= 300,
        "ticks_run({}) 应 >= 300",
        report.server.ticks_run
    );
    assert_eq!(
        report.server.phase_samples, [report.server.ticks_run; 4],
        "R1-2:四相位 samples 必须各等于 ticks_run"
    );
    assert!(
        report.server.phase_p50_ms[1] > 0.0,
        "phase_sim p50 必须 > 0(实得 {})",
        report.server.phase_p50_ms[1]
    );

    // 狗根位移 > 0.5m(客户端采样)。
    assert_eq!(
        report.server.dogs_spawned, 2,
        "应成功生成 2 只狗(实得 {})",
        report.server.dogs_spawned
    );
    assert!(
        report.server.policy_infer_count > 0,
        "默认 policy 控制者必须发生推理"
    );
    assert!(
        !report.server.dog_displacements_m.is_empty(),
        "客户端必须采样到狗的根位姿"
    );
    assert!(
        report.server.dog_max_displacement_m > 0.5,
        "狗根位移必须 > 0.5m(实得 {:?})",
        report.server.dog_displacements_m
    );
}

/// M05-1 T11(注入):1 客户端 `--rtt-ms 40` → Hello→Welcome 实测 >= 35ms,报告 rtt 回显 40。
#[test]
fn s05_t11_proxy_rtt_40ms_lower_bound() {
    let out = tempfile::Builder::new()
        .prefix("s05_t11_")
        .tempdir()
        .expect("tempdir");
    let cfg = LoadConfig {
        clients: 1,
        layout: Layout::Spread,
        dogs: 0,
        dog_controller: DogController::Policy,
        dog_motion: DogMotion::All,
        ticks: 60,
        rtt_ms: 40,
        jitter_ms: 0,
        loss_pct: 0.0,
        seed: 42,
        out_dir: out.path().to_path_buf(),
    };
    let report = load_matrix::run_load(cfg);

    let json_path = out.path().join("report.json");
    let raw = std::fs::read_to_string(&json_path).expect("可读 report.json");
    let parsed: serde_json::Value = serde_json::from_str(&raw).expect("report.json 合法 JSON");
    assert_eq!(parsed["params"]["rtt_ms"].as_u64(), Some(40));
    assert_eq!(report.params.rtt_ms, 40);

    assert_eq!(report.clients.len(), 1);
    let rtt = report.clients[0].handshake_rtt_ms;
    assert!(
        rtt >= 35.0,
        "T11 延迟下界锚:--rtt-ms 40 时 Hello→Welcome 必须 >= 35ms(实测 {rtt:.2}ms)"
    );
}

/// M05-2a / M05b T13:覆盖 S2C 全部 18 个非 Compact 变体 + Compact 4 分支(共 22 例)。
#[test]
fn s05_t13_classify_frame_all_variants() {
    let eid = EntityId::from_parts(0, 1);
    let zero_state = EntityState {
        translation: Vec3::ZERO,
        rotation: Quat::IDENTITY,
        linvel: Vec3::ZERO,
        angvel: Vec3::ZERO,
    };
    let cases: Vec<(S2C, &'static str)> = vec![
        (
            S2C::Welcome {
                player_id: InputSource(1),
                tick: Tick(0),
            },
            "welcome",
        ),
        (
            S2C::ChunkData {
                pos: ChunkPos::new(0, 0),
                chunk: Chunk::air(),
            },
            "chunk_data",
        ),
        (
            S2C::ChunkUnload {
                pos: ChunkPos::new(0, 0),
            },
            "chunk_unload",
        ),
        (
            S2C::EntityStates {
                tick: Tick(0),
                states: vec![],
                removed: vec![],
                full: false,
            },
            "entity_states",
        ),
        (S2C::BlockUpdates { updates: vec![] }, "block_updates"),
        (S2C::Pong, "pong"),
        (
            S2C::Bye {
                reason: String::new(),
            },
            "bye",
        ),
        (S2C::Spawned { entity: eid }, "spawned"),
        (S2C::EntityShapes { shapes: vec![] }, "entity_shapes"),
        (
            S2C::DebugStats {
                tick: Tick(0),
                counters: DebugCounters::default(),
                recent: vec![],
            },
            "debug_stats",
        ),
        (
            S2C::AgentStates {
                tick: Tick(0),
                states: vec![],
                removed: vec![],
                full: false,
            },
            "agent_states",
        ),
        (S2C::Possessed { entity: None }, "possessed"),
        (
            S2C::InputAck {
                seq: 0,
                tick: Tick(0),
            },
            "input_ack",
        ),
        (
            S2C::Correction {
                entity: eid,
                state: zero_state,
                tick: Tick(0),
            },
            "correction",
        ),
        (
            S2C::PerfStats {
                tick: Tick(0),
                sim_p95_ms: 0.0,
                sim_samples: 0,
                policy_infer_count: 0,
                policy_total_us: 0,
                policy_max_us: 0,
            },
            "perf_stats",
        ),
        (S2C::AgentMeta { entries: vec![] }, "meta"),
        (
            S2C::AgentStatesLite {
                tick: Tick(0),
                origin_chunk: [0u8; 8],
                states: vec![],
                removed: vec![],
                full: true,
            },
            "lite",
        ),
        (
            S2C::AgentStatesCompact {
                tick: Tick(0),
                tier: 0,
                states: vec![],
                removed: vec![],
                full: false,
            },
            "compact_l0",
        ),
        (
            S2C::AgentStatesCompact {
                tick: Tick(0),
                tier: 1,
                states: vec![],
                removed: vec![],
                full: true,
            },
            "compact_l1_full",
        ),
        (
            S2C::AgentStatesCompact {
                tick: Tick(0),
                tier: 1,
                states: vec![],
                removed: vec![],
                full: false,
            },
            "compact_l1_incr",
        ),
        (
            S2C::AgentStatesCompact {
                tick: Tick(0),
                tier: 2,
                states: vec![],
                removed: vec![],
                full: false,
            },
            "compact_other",
        ),
        (
            S2C::ChunkDataCompressed {
                pos: ChunkPos::new(0, 0),
                lz4: vec![],
            },
            "chunk_data_compressed",
        ),
    ];
    assert_eq!(cases.len(), 22);
    for (msg, expected) in &cases {
        assert_eq!(classify_frame(msg), *expected);
    }
}

/// M05-2a T14:逐型累加器帧数、满帧字节与稀疏秒桶扩容。
#[test]
fn s05_t14_accumulate_type() {
    let mut stats: BTreeMap<&'static str, TypeStat> = BTreeMap::new();
    accumulate_type(&mut stats, "lite", 0, 100);
    accumulate_type(&mut stats, "lite", 0, 50);
    accumulate_type(&mut stats, "compact_l1_incr", 1, 200);

    assert_eq!(stats.len(), 2);
    assert_eq!(
        stats["lite"],
        TypeStat {
            frames: 2,
            bytes: 150,
            sec_buckets: vec![150],
        }
    );
    assert_eq!(
        stats["compact_l1_incr"],
        TypeStat {
            frames: 1,
            bytes: 200,
            sec_buckets: vec![0, 200],
        }
    );
}

/// M05-2a T15:时延百分位(升序/乱序/单样本/空样本)。
#[test]
fn s05_t15_latency_percentiles() {
    assert_eq!(
        latency_percentiles(&[10.0, 20.0, 30.0, 40.0]),
        [20.0, 40.0, 40.0]
    );
    assert_eq!(
        latency_percentiles(&[40.0, 10.0, 30.0, 20.0]),
        [20.0, 40.0, 40.0]
    );
    assert_eq!(latency_percentiles(&[7.5]), [7.5, 7.5, 7.5]);
    assert_eq!(latency_percentiles(&[]), [0.0, 0.0, 0.0]);
}

/// M05-2a T16:L0 端到端时延公式与 saturating_sub 边界。
#[test]
fn s05_t16_l0_latency_ms() {
    let a = l0_latency_ms(1000.0, 100, 1500.0, 112);
    assert!((a - 300.0).abs() < 1e-9, "实得 {a}, 期望 300.0");

    let b = l0_latency_ms(1000.0, 100, 1500.0, 100);
    assert!((b - 500.0).abs() < 1e-9, "实得 {b}, 期望 500.0");

    let c = l0_latency_ms(1000.0, 100, 1500.0, 99);
    assert!((c - 500.0).abs() < 1e-9, "实得 {c}, 期望 500.0");
}

/// M05-2a T17:狗运动变体(Half/Still/All × Policy/Trot)与位置不变性。
#[test]
fn s05_t17_build_dog_configs_motion() {
    let half_policy = build_dog_configs(6, DogController::Policy, DogMotion::Half);
    let half_intents: Vec<[f32; 3]> = half_policy.iter().map(|c| c.intent).collect();
    assert_eq!(
        half_intents,
        vec![
            [0.5, 0.0, 0.0],
            [0.0, 0.0, 0.0],
            [0.5, 0.0, 0.0],
            [0.0, 0.0, 0.0],
            [0.5, 0.0, 0.0],
            [0.0, 0.0, 0.0],
        ]
    );

    let still_policy = build_dog_configs(6, DogController::Policy, DogMotion::Still);
    assert!(still_policy.iter().all(|c| c.intent == [0.0, 0.0, 0.0]));

    let all_policy = build_dog_configs(6, DogController::Policy, DogMotion::All);
    assert!(all_policy.iter().all(|c| c.intent == [0.5, 0.0, 0.0]));

    let half_trot = build_dog_configs(6, DogController::Trot, DogMotion::Half);
    assert!(half_trot.iter().all(|c| c.intent == [0.0, 0.0, 0.0]));
    assert!(
        half_trot
            .iter()
            .all(|c| c.controller == StartupController::QuadTrot)
    );

    let expected_pos5 = [23.0, AGENT_SPAWN_Y, 8.0];
    for variant in [&half_policy, &still_policy, &all_policy, &half_trot] {
        assert_eq!(variant[5].position, expected_pos5);
        for (a, b) in variant.iter().zip(&half_policy) {
            assert_eq!(a.position, b.position);
        }
    }
}

/// M05-2a T18:chunk lz4 探针字节手算(98_316 / 98_312)、压缩率、roundtrip 与确定性。
#[test]
fn s05_t18_chunk_lz4_probe_metrics() {
    let r1 = chunk_lz4_probe::probe_metrics(42, 0.3);
    assert_eq!(r1.seed, 42);
    assert_eq!(r1.density, 0.3);
    assert_eq!(r1.burst_chunks, 289);

    assert_eq!(r1.superflat.raw_frame_bytes, 98_316);
    assert_eq!(r1.superflat.raw_payload_bytes, 98_312);
    assert!(
        r1.superflat.lz4_bytes < 10_000,
        "superflat lz4_bytes={} 应 < 10_000",
        r1.superflat.lz4_bytes
    );
    assert!(r1.superflat.roundtrip_ok);

    assert_eq!(r1.scatter.raw_frame_bytes, 98_316);
    assert_eq!(r1.scatter.raw_payload_bytes, 98_312);
    assert!(
        r1.scatter.lz4_bytes < r1.scatter.raw_payload_bytes,
        "scatter lz4_bytes={} 应 < raw_payload_bytes={}",
        r1.scatter.lz4_bytes,
        r1.scatter.raw_payload_bytes
    );
    assert!(r1.scatter.roundtrip_ok);

    let r2 = chunk_lz4_probe::probe_metrics(42, 0.3);
    assert_eq!(r1.seed, r2.seed);
    assert_eq!(r1.density, r2.density);
    assert_eq!(r1.burst_chunks, r2.burst_chunks);
    assert_eq!(r1.superflat.raw_frame_bytes, r2.superflat.raw_frame_bytes);
    assert_eq!(
        r1.superflat.raw_payload_bytes,
        r2.superflat.raw_payload_bytes
    );
    assert_eq!(r1.superflat.lz4_bytes, r2.superflat.lz4_bytes);
    assert_eq!(r1.superflat.ratio, r2.superflat.ratio);
    assert_eq!(r1.superflat.roundtrip_ok, r2.superflat.roundtrip_ok);
    assert_eq!(r1.scatter.raw_frame_bytes, r2.scatter.raw_frame_bytes);
    assert_eq!(r1.scatter.raw_payload_bytes, r2.scatter.raw_payload_bytes);
    assert_eq!(r1.scatter.lz4_bytes, r2.scatter.lz4_bytes);
    assert_eq!(r1.scatter.ratio, r2.scatter.ratio);
    assert_eq!(r1.scatter.roundtrip_ok, r2.scatter.roundtrip_ok);
}

/// M05-2a T19:集成不变量(逐型字节守恒、L0 帧/时延对齐、无重生锚、插值采样非零、report.json 新字段、狗位移)。
#[test]
fn s05_t19_integration_metrics_invariants() {
    let out = tempfile::Builder::new()
        .prefix("s05_t19_")
        .tempdir()
        .expect("tempdir");
    let cfg = LoadConfig {
        clients: 2,
        layout: Layout::Spread,
        dogs: 4,
        dog_controller: DogController::Policy,
        dog_motion: DogMotion::All,
        ticks: 250,
        rtt_ms: 0,
        jitter_ms: 0,
        loss_pct: 0.0,
        seed: 42,
        out_dir: out.path().to_path_buf(),
    };
    let report = load_matrix::run_load(cfg);

    let json_path = out.path().join("report.json");
    let raw = std::fs::read_to_string(&json_path).expect("可读 report.json");
    let parsed: serde_json::Value = serde_json::from_str(&raw).expect("report.json 合法 JSON");
    let json_clients = parsed["clients"].as_array().expect("clients 数组");
    assert_eq!(json_clients.len(), 2);

    assert_eq!(report.clients.len(), 2);
    for (c, jc) in report.clients.iter().zip(json_clients.iter()) {
        let type_bytes_sum: u64 = c.type_stats.values().map(|s| s.bytes).sum();
        assert_eq!(
            type_bytes_sum, c.wire_bytes,
            "客户端 {} Σ type_stats.bytes({}) 必须等于 wire_bytes({})",
            c.client_index, type_bytes_sum, c.wire_bytes
        );
        assert!(
            c.l0_frames_received > 0,
            "客户端 {} l0_frames_received 必须 > 0",
            c.client_index
        );
        assert_eq!(
            c.type_stats.get("compact_l0").map(|s| s.frames),
            Some(c.l0_frames_received),
            "客户端 {} type_stats[compact_l0].frames 必须等于 l0_frames_received",
            c.client_index
        );
        assert_eq!(
            c.l0_latency_samples, c.l0_frames_received,
            "客户端 {} l0_latency_samples 必须等于 l0_frames_received",
            c.client_index
        );
        assert_eq!(
            c.type_stats.get("spawned").map(|s| s.frames),
            Some(1),
            "R2-A:客户端 {} 不应发生压垮重生(spawned.frames 必须 == 1)",
            c.client_index
        );
        assert_eq!(
            c.type_stats.get("chunk_unload").map_or(0, |s| s.frames),
            0,
            "R2-A:静态观察者客户端 {} 不应发生区块卸载(chunk_unload.frames 必须 == 0)",
            c.client_index
        );
        assert!(
            c.interp.total > 0,
            "客户端 {} interp.total 必须 > 0",
            c.client_index
        );
        assert!(jc.get("type_stats").is_some(), "report.json 缺 type_stats");
        assert!(
            jc.get("l0_latency_p95_ms").is_some(),
            "report.json 缺 l0_latency_p95_ms"
        );
        assert!(jc.get("interp").is_some(), "report.json 缺 interp");
        assert!(
            jc.get("underrun_rate").is_some(),
            "report.json 缺 underrun_rate"
        );

        // M05-2a-fix:分档守恒、分档欠载率、60Hz 渲染帧上界、拍号与秒桶自洽、report.json 新字段。
        assert_eq!(
            c.interp_l1.total + c.interp_l2.total,
            c.interp.total,
            "客户端 {} L1+L2 total 必须等于总 interp.total",
            c.client_index
        );
        assert_eq!(
            c.interp_l1.underrun + c.interp_l2.underrun,
            c.interp.underrun,
            "客户端 {} L1+L2 underrun 必须等于总 interp.underrun",
            c.client_index
        );
        assert_eq!(
            c.interp_l1.clamped + c.interp_l2.clamped,
            c.interp.clamped,
            "客户端 {} L1+L2 clamped 必须等于总 interp.clamped",
            c.client_index
        );
        assert_eq!(
            c.interp_l1.past_frozen + c.interp_l2.past_frozen,
            c.interp.past_frozen,
            "客户端 {} L1+L2 past_frozen 必须等于总 interp.past_frozen",
            c.client_index
        );
        assert!(
            (c.l1_underrun_rate - underrun_rate(c.interp_l1)).abs() < 1e-12,
            "客户端 {} l1_underrun_rate 公式不一致",
            c.client_index
        );
        assert!(
            (c.l2_underrun_rate - underrun_rate(c.interp_l2)).abs() < 1e-12,
            "客户端 {} l2_underrun_rate 公式不一致",
            c.client_index
        );
        assert!(
            c.interp_render_frames > 0,
            "客户端 {} interp_render_frames 必须 > 0",
            c.client_index
        );
        assert!(
            c.interp.total <= c.interp_render_frames * 6,
            "客户端 {} interp.total({}) 必须 <= interp_render_frames({}) * 6",
            c.client_index,
            c.interp.total,
            c.interp_render_frames
        );
        assert!(
            c.last_tick >= c.welcome_tick,
            "客户端 {} last_tick({}) 必须 >= welcome_tick({})",
            c.client_index,
            c.last_tick,
            c.welcome_tick
        );
        assert!(
            !c.sec_buckets.is_empty(),
            "客户端 {} sec_buckets 必须非空",
            c.client_index
        );
        assert_eq!(
            bucket_percentiles(&c.sec_buckets),
            (
                c.bytes_per_sec_p50,
                c.bytes_per_sec_p95,
                c.bytes_per_sec_p99,
            ),
            "客户端 {} sec_buckets 百分位自洽失败",
            c.client_index
        );
        for (class, st) in &c.type_stats {
            assert_eq!(
                bucket_percentiles(&st.sec_buckets),
                (
                    st.bytes_per_sec_p50,
                    st.bytes_per_sec_p95,
                    st.bytes_per_sec_p99,
                ),
                "客户端 {} type_stats[{class}] sec_buckets 百分位自洽失败",
                c.client_index
            );
        }
        assert!(
            jc.get("sec_buckets")
                .and_then(serde_json::Value::as_array)
                .is_some(),
            "report.json 缺 sec_buckets 数组"
        );
        assert!(
            jc.get("welcome_tick").is_some(),
            "report.json 缺 welcome_tick"
        );
        assert!(jc.get("last_tick").is_some(), "report.json 缺 last_tick");
        assert!(
            jc.get("interp_render_frames").is_some(),
            "report.json 缺 interp_render_frames"
        );
        assert!(jc.get("interp_l1").is_some(), "report.json 缺 interp_l1");
        assert!(
            jc.get("l1_underrun_rate").is_some(),
            "report.json 缺 l1_underrun_rate"
        );
        assert!(jc.get("interp_l2").is_some(), "report.json 缺 interp_l2");
        assert!(
            jc.get("l2_underrun_rate").is_some(),
            "report.json 缺 l2_underrun_rate"
        );
        assert!(
            jc["type_stats"]["chunk_data_compressed"]["sec_buckets"].is_array(),
            "report.json type_stats[chunk_data_compressed].sec_buckets 必须为数组"
        );
        assert_eq!(
            c.type_stats.get("chunk_data_compressed").map(|s| s.frames),
            Some(289),
            "客户端 {} type_stats[chunk_data_compressed].frames 必须 == 289",
            c.client_index
        );
        assert_eq!(
            c.type_stats.get("chunk_data").map_or(0, |s| s.frames),
            0,
            "客户端 {} type_stats[chunk_data].frames 必须 == 0",
            c.client_index
        );
        assert!(
            c.type_stats["chunk_data_compressed"].bytes < 500_000,
            "客户端 {} chunk_data_compressed 总字节({}) 必须 < 500_000",
            c.client_index,
            c.type_stats["chunk_data_compressed"].bytes
        );
    }

    assert!(
        report.server.dog_max_displacement_m > 0.5,
        "狗根位移必须 > 0.5m(实得 {:?})",
        report.server.dog_displacements_m
    );

    assert!(
        report.clients.iter().map(|c| c.last_tick).max() >= Some(250),
        "至少一个客户端 last_tick 必须 >= 250(实得 {:?})",
        report
            .clients
            .iter()
            .map(|c| c.last_tick)
            .collect::<Vec<_>>()
    );
    let c0 = &report.clients[0];
    assert!(
        c0.interp_l1.total > 0 && c0.interp_l2.total > 0,
        "client 0 应同时含 L1 与 L2 采样(l1={:?}, l2={:?})",
        c0.interp_l1,
        c0.interp_l2
    );
    let c1 = &report.clients[1];
    assert!(
        c1.interp_l2.total > 0 && c1.interp_l2.total > c1.interp_l1.total,
        "client 1 应以 L2 采样为主(l1={:?}, l2={:?})",
        c1.interp_l1,
        c1.interp_l2
    );
    assert!(
        c1.l2_underrun_rate < 0.25,
        "client 1 L2 欠载率必须 < 0.25(实得 {:.4}, l2={:?})",
        c1.l2_underrun_rate,
        c1.interp_l2
    );
}

/// M05-2a-fix T20:分档采样时刻(`sample_tick_for_tier`)与欠载率(`underrun_rate`)手算期望。
#[test]
fn s05_t20_sample_tick_for_tier_and_underrun_rate() {
    assert_eq!(L2_EXTRA_DELAY_TICKS, 24.0);
    assert_eq!(sample_tick_for_tier(50.0, 0), 50.0);
    assert_eq!(sample_tick_for_tier(50.0, 1), 50.0);
    assert_eq!(sample_tick_for_tier(50.0, 2), 26.0);
    assert_eq!(sample_tick_for_tier(10.0, 2), -14.0);
    assert_eq!(underrun_rate(InterpStatsSnapshot::default()), 0.0);
    assert_eq!(
        underrun_rate(InterpStatsSnapshot {
            total: 8,
            underrun: 2,
            clamped: 1,
            past_frozen: 1,
        }),
        0.25
    );
}

/// M05-2a-fix T21:`sample_interp_frame` 分档累加、L0 旁路、无轨道忽略与 L2 额外 24 拍延迟(零墙钟手算期望)。
#[test]
fn s05_t21_sample_interp_frame_tier_split_and_l2_delay() {
    let make_view = || AgentView {
        hash: BodyHash::fnv1a(b"t21"),
        poses: vec![EntityState {
            translation: Vec3::ZERO,
            rotation: Quat::IDENTITY,
            linvel: Vec3::ZERO,
            angvel: Vec3::ZERO,
        }],
    };
    let snap = |total, underrun, clamped, past_frozen| InterpStatsSnapshot {
        total,
        underrun,
        clamped,
        past_frozen,
    };

    let e0 = EntityId::from_parts(0, 1);
    let e1 = EntityId::from_parts(0, 2);
    let e2 = EntityId::from_parts(0, 3);
    let e3 = EntityId::from_parts(0, 4);

    let mut buf = InterpBuffer::<AgentView>::new();
    buf.push(10, e0, make_view());
    buf.push(16, e0, make_view());
    buf.push(40, e1, make_view());
    buf.push(46, e1, make_view());
    buf.push(10, e2, make_view());
    buf.push(40, e2, make_view());

    let mut agent_tiers = BTreeMap::new();
    agent_tiers.insert(e0, 0);
    agent_tiers.insert(e1, 1);
    agent_tiers.insert(e2, 2);
    agent_tiers.insert(e3, 2);

    let mut l1 = InterpStatsSnapshot::default();
    let mut l2 = InterpStatsSnapshot::default();

    // 1. render_tick = 43.0: e1@43 区间内; e2@19 区间内; e0 跳过; e3 无轨。
    sample_interp_frame(&buf, &agent_tiers, 43.0, &mut l1, &mut l2);
    assert_eq!(l1, snap(1, 0, 0, 0));
    assert_eq!(l2, snap(1, 0, 0, 0));
    assert_eq!(buf.stats(), snap(2, 0, 0, 0));

    // 2. render_tick = 50.0: e1@50 raw_dt=4.0>3.0 → underrun+clamped; e2@26 区间内。
    sample_interp_frame(&buf, &agent_tiers, 50.0, &mut l1, &mut l2);
    assert_eq!(l1, snap(2, 1, 1, 0));
    assert_eq!(l2, snap(2, 0, 0, 0));
    assert_eq!(buf.stats(), snap(4, 1, 1, 0));

    // 3. render_tick = 34.0: e1@34 <= 40 → past_frozen; e2@10 <= 10 → past_frozen。
    sample_interp_frame(&buf, &agent_tiers, 34.0, &mut l1, &mut l2);
    assert_eq!(l1, snap(3, 1, 1, 1));
    assert_eq!(l2, snap(3, 0, 0, 1));
    assert_eq!(buf.stats(), snap(6, 1, 1, 2));

    // 4. render_tick = 66.0: e1@66 raw_dt=20.0 → underrun+clamped; e2@42 raw_dt=2.0<=3.0 → underrun 不 clamped。
    sample_interp_frame(&buf, &agent_tiers, 66.0, &mut l1, &mut l2);
    assert_eq!(l1, snap(4, 2, 2, 1));
    assert_eq!(l2, snap(4, 1, 0, 1));
    assert_eq!(buf.stats(), snap(8, 3, 2, 2));
}

/// M05b T22:`spawn_retry_interval_ms` 纯函数手算期望 + 弱网单次生成与压缩区块全量锚。
#[test]
fn s05_t22_spawn_retry_interval_and_weak_net_single_spawn() {
    assert_eq!(spawn_retry_interval_ms(0), 300);
    assert_eq!(spawn_retry_interval_ms(40), 380);
    assert_eq!(spawn_retry_interval_ms(100), 500);
    assert_eq!(spawn_retry_interval_ms(u64::MAX), u64::MAX);

    let out = tempfile::Builder::new()
        .prefix("s05_t22_")
        .tempdir()
        .expect("tempdir");
    let cfg = LoadConfig {
        clients: 1,
        layout: Layout::Cluster,
        dogs: 0,
        dog_controller: DogController::Policy,
        dog_motion: DogMotion::All,
        ticks: 120,
        rtt_ms: 40,
        jitter_ms: 10,
        loss_pct: 0.0,
        seed: 42,
        out_dir: out.path().to_path_buf(),
    };
    let report = load_matrix::run_load(cfg);
    assert_eq!(report.clients.len(), 1);
    let c = &report.clients[0];
    assert_eq!(
        c.type_stats.get("spawned").map(|s| s.frames),
        Some(1),
        "弱网(rtt=40ms, jitter=10ms)下不得重复生胶囊(spawned.frames 必须 == 1)"
    );
    assert_eq!(
        c.type_stats.get("chunk_data_compressed").map(|s| s.frames),
        Some(289),
        "弱网下应完整收到 289 块压缩区块"
    );
}
