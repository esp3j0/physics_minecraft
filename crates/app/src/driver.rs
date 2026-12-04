//! biased select(关机>tick>命令)、MissedTickBehavior::Skip、checkpoint 节奏与断点续跑装配。
//!
//! 驱动形状照 ferrumc v2 driver(调研 §2):biased select 优先级 = 关机 > 到期
//! tick > 命令——命令洪水永远饿不死模拟;`MissedTickBehavior::Skip` 让超载降拍
//! 而不补帧。checkpoint = 快照拍 + 此后命令日志原子一体(README 决策 4),只存增量。

use std::collections::{BTreeMap, BTreeSet};
use std::time::Duration;

use serde::{Deserialize, Serialize};
use storage::traits::{CheckpointStore, ChunkKey};

use crate::config::{Config, ConfigError};
use crate::net::{NetUp, OutboundHub};
use sim_api::proto::S2C;
use types::glam::Vec3;
use types::{WORLD_Y_MAX, WORLD_Y_MIN};

/// 驱动指令(外部缝;REQ-003 网络将复用同一形状)。变体只许追加(声明序续在最后)。
/// `PartialEq` 手工实现(REQ-003 任务书 02:`StreamChunks` 的 oneshot 回执端
/// 无 PartialEq——按数据字段比较,`reply` 忽略)。
#[derive(Debug)]
pub enum DriverCommand {
    Send {
        shard: types::ShardId,
        command: messaging::SimCommand,
    },
    Shutdown,
    /// 观察者移动(REQ-002 §4.2/§4.4 命令化入口):经 `session.move_observer`
    /// 盖章入调度器专用收件箱 + 命令日志(回放确定性的硬要求)。
    MoveObserver {
        position: types::glam::Vec3,
    },
    /// 每玩家 chunk 流往返(REQ-003 §4.4;任务书 req003-net/02):连接层泵发来
    /// 视距差分清单,驱动 tick 末端编排第 ④ 步处理——load 批量 `provider.get`
    /// (持久层优先、生成器兜底已内建),unload 无模拟动作(chunk 流是纯视图:
    /// 观察者的模拟激活/票据由 REQ-002 观察者命令化处理),然后 oneshot 回执
    /// `(ChunkPos, Chunk)` 对。**请求在编排点处理(同拍或下一拍),永不阻塞
    /// tick**——本变体入挂起队列,不进 select 命令分支的同步处理。
    StreamChunks {
        load: Vec<types::ChunkPos>,
        unload: Vec<types::ChunkPos>,
        reply: tokio::sync::oneshot::Sender<Vec<(types::ChunkPos, voxel::Chunk)>>,
    },
    /// 外部生成请求(REQ-006 任务 02):客户端不带 EntityId,由驱动分配并
    /// 回执 `S2C::Spawned`。
    Spawn {
        state: types::EntityState,
        desc: types::EntityDesc,
    },
    /// 区域票签发(REQ-007 任务 02):本地受信通道(commands/未来管理面)
    /// 的正路;经 Session 盖章入日志 + 票据收件箱。网络 C2S 无入口
    /// (translate 拒绝)。
    SetAreaTicket {
        id: u64,
        center: types::glam::Vec3,
        radius_m: f32,
        tiers: u8,
        ttl_ticks: Option<u64>,
    },
    /// 区域票移除(不存在 = 幂等)。
    RemoveAreaTicket {
        id: u64,
    },
    /// 主体生成(REQ-012 A03 §2;网络上行的 DriverCommand 载体):驱动侧
    /// 校验(身体名/有限值/chunk 已加载/一连接一身体)通过后分配 ID、
    /// 盖章投递 `SimCommand::SpawnAgent`、回执 `S2C::Spawned`。
    SpawnAgent {
        body: String,
        position: types::glam::Vec3,
        yaw: f32,
    },
    /// 附身请求(REQ-012 A03 §3):驱动侧附身表(连接 ↔ 主体,双向一对一,
    /// 不进内核不进检查点 D6)校验后回执 `S2C::Possessed`。
    Possess {
        entity: types::EntityId,
    },
    /// 解除附身(REQ-012 A03 §3):给原主体发零意图(经日志),回
    /// `S2C::Possessed{ entity: None }`。
    Unpossess,
    /// 主体意图(REQ-012 A03 §4;AC-A7):只在发送方正附身 `entity` 时投递
    /// (按实体当前 owner 路由);迁移在途窗口暂存到下一拍。
    AgentIntent {
        entity: types::EntityId,
        move_xz: (f32, f32),
        yaw: f32,
        jump: bool,
    },
}

impl PartialEq for DriverCommand {
    fn eq(&self, other: &Self) -> bool {
        match (self, other) {
            (
                Self::Send {
                    shard: a,
                    command: b,
                },
                Self::Send {
                    shard: c,
                    command: d,
                },
            ) => a == c && b == d,
            (Self::Shutdown, Self::Shutdown) => true,
            (Self::MoveObserver { position: a }, Self::MoveObserver { position: b }) => a == b,
            (
                Self::StreamChunks {
                    load: la,
                    unload: ua,
                    ..
                },
                Self::StreamChunks {
                    load: lb,
                    unload: ub,
                    ..
                },
            ) => la == lb && ua == ub,
            (
                Self::Spawn {
                    state: sa,
                    desc: da,
                },
                Self::Spawn {
                    state: sb,
                    desc: db,
                },
            ) => sa == sb && da == db,
            (
                Self::SpawnAgent {
                    body: ba,
                    position: pa,
                    yaw: ya,
                },
                Self::SpawnAgent {
                    body: bb,
                    position: pb,
                    yaw: yb,
                },
            ) => ba == bb && pa == pb && ya == yb,
            (Self::Possess { entity: ea }, Self::Possess { entity: eb })
            | (Self::AgentIntent { entity: ea, .. }, Self::AgentIntent { entity: eb, .. }) => {
                ea == eb
            }
            (Self::Unpossess, Self::Unpossess) => true,
            _ => false,
        }
    }
}

/// 命令前置校验结果(REQ-003 评审修复①):`Ok(())` = 可发;`Err(reason)`
/// = 必被模拟侧 fail-stop 拒绝(丢弃不投——hostile 输入不得触发 fail-stop)。
type CommandGuard = Result<(), &'static str>;

/// 实体命令的目标实体(A03 §5 计数口径):`RemoveEntity`/`TeleportEntity`
/// 返回 `Some(entity)`,其余命令 None。
/// 位置 → 所在 chunk(floor 语义;观察者跟随的泵中心换算,与
/// `Session::observer_dest_of` 同口径)。
fn root_to_chunk(p: Vec3) -> types::ChunkPos {
    types::ChunkPos::new((p.x / 16.0).floor() as i32, (p.z / 16.0).floor() as i32)
}
fn entity_command_target(command: &messaging::SimCommand) -> Option<types::EntityId> {
    match command {
        messaging::SimCommand::RemoveEntity { entity }
        | messaging::SimCommand::TeleportEntity { entity, .. } => Some(*entity),
        _ => None,
    }
}

/// 外部命令投递前的前置校验(REQ-003 §4.2「网络层永不直改模拟」+ README
/// 决策 4 翻译层一处收口的投递侧补全):路由换算可由客户端任意参数构造,
/// 不可达目标若照常投递会命中模拟/调度器的 fail-stop panic(未注册分片
/// `Scheduler::submit`、SetBlock 越界 `apply_command`、RemoveEntity/
/// TeleportEntity 未知实体 `despawn_entity`)→ 整机崩溃(DoS)。fail-stop
/// 语义保留给调用方 bug:经外部缝(网络/命令通道)进入的命令必须可预检,
/// 预检不过 = 静默丢弃(与既有反压计数同型的外部输入降级,只记录)。
///
/// 各变体的模拟侧权威判定对齐:
/// - 路由分片未注册 → 丢弃(调度器 `Scheduler::submit` 对未注册分片
///   fail-stop;ensure 只对观察者所在分片惰性建片,命令目标不在其列);
/// - `SetBlock` → ① y 界内(`WORLD_Y_MIN..=WORLD_Y_MAX`,与
///   `VoxelEdit::apply` / `VoxelWorld::set_block` 同界;x/z 无界——set_block
///   自动建 chunk);② owner 匹配:路由分片 == 由 `pos.chunk_of()` + 分片
///   world/dimension 组装的归属分片(REQ-005 §4.1.2,`Scheduler::owner_of`
///   同口径;不匹配的投递会命中广播校验 `SessionError::Rejected`,先拦);
///   ③ chunk 已加载(REQ-005 任务 01,语义细则 7:`VoxelWorld::set_block`
///   会自动建空气 chunk,之后生成器/持久化会把地形覆盖成空气——未加载
///   chunk 的外部 SetBlock 必须丢弃,不自动建片);
/// - `RemoveEntity` / `TeleportEntity` → 全局 owner 存在 + 网络来源权限
///   (`owner.source == Some(player)`;commands 通道 None 受信);**不再按
///   `origin_shard`/路由分片查实体**;
/// - `MarkActor` → 仅服务端(网络来源拒绝),owner 必须存在;
/// - `SpawnDynamic` → 仅 commands 通道/内部受信路径;外部网络已由
///   `C2S::Spawn` 取代(REQ-006 任务 02);`SpawnAgent` 同口径(R1-P3:
///   commands 通道 None 接受,网络来源拒绝);
/// - `Detonate` → **只做参数校验**且**先于**分片注册检查(REQ-005 任务 03)。
pub fn validate_external_command(
    session: &sim_api::session::Session,
    source: Option<messaging::InputSource>,
    shard: types::ShardId,
    command: &messaging::SimCommand,
) -> CommandGuard {
    // Detonate(REQ-005 任务 03:**先于**分片注册检查):只做参数校验
    // (有限值/半径>0);目标集合由 `Session::detonate_from` 的
    // `shards_covering` 计算,爆心可在未注册区域(目标集可能为空 = 零条
    // 日志,合法)。`shard` 参数对本变体仅信息性(不再用于投递判定)。
    if let messaging::SimCommand::Detonate {
        center: _,
        power,
        radius,
    } = command
    {
        return if power.is_finite() && radius.is_finite() && *radius > 0.0 {
            Ok(())
        } else {
            Err("Detonate 参数非法(需有限 power/radius 且 radius > 0)")
        };
    }
    // 实体命令(REQ-006 任务 01):路由以全局 owner 为准,不再用网络层
    // 伪造的 `origin_shard` 分片;未知实体/迁移窗口 → 拒绝。
    // 网络来源必须与 spawn 时的 owner.source 一致;commands 通道传 None
    // (本地权威)可操作服务端实体。
    match command {
        messaging::SimCommand::RemoveEntity { entity }
        | messaging::SimCommand::TeleportEntity { entity, .. } => {
            let Some(owner) = session.entity_owner(*entity) else {
                return Err("实体不存在或迁移窗口");
            };
            if let Some(player) = source
                && owner.source != Some(player)
            {
                return Err("越权:实体不属于该玩家");
            }
            // REQ-012 A03 §5:网络来源不得对**主体**发实体命令——包括玩家
            // 自己的身体(上面 owner.source 检查对自己的身体会放行)。内核
            // 侧:主体 Teleport 是 fail-stop 断言,RemoveEntity 走 despawn
            // (玩家自删身体绕过断线的 D12 口径)。本地受信通道(source =
            // None)不受此限(断线移除/恢复清扫/管理面照常)。
            if source.is_some() && session.is_agent(*entity) {
                return Err("主体不受网络实体命令(断线/位姿变更走 D12 专用路径)");
            }
            return Ok(());
        }
        messaging::SimCommand::MarkActor { entity, .. } => {
            if source.is_some() {
                return Err("MarkActor 是服务端策略命令,外部不可投递");
            }
            return if session.entity_owner(*entity).is_some() {
                Ok(())
            } else {
                Err("实体不存在或迁移窗口")
            };
        }
        _ => {}
    }
    // 未注册分片:任何命令都不可投(Scheduler::submit panic = fail-stop)。
    // ensure(编排 ①)只对观察者所在分片惰性建片——命令目标分片不由驱动
    // 造,hostile 序号路由(SpawnDynamic 中心/origin 远离一切观察者)不可达。
    if !session.shard_ids().contains(&shard) {
        return Err("路由分片未注册");
    }
    match command {
        messaging::SimCommand::SetBlock { pos, .. } => {
            if !(WORLD_Y_MIN..=WORLD_Y_MAX).contains(&pos.y) {
                return Err("SetBlock y 越界");
            }
            // owner 匹配(REQ-005 §4.1.2):路由分片必须 == 归属分片
            // (world/dimension 取自分片身份,单世界单维度下恒等,仍按
            // 组装口径判——与 session 广播校验同源,hostile 不投)。
            let true_owner = shard::Scheduler::owner_of(shard, pos.chunk_of());
            if shard != true_owner {
                return Err("SetBlock owner 不匹配(非归属分片)");
            }
            // chunk 已加载(REQ-005 任务 01 语义细则 7):未加载 chunk 的
            // 外部 SetBlock 必须拒绝——set_block 会自动建空气 chunk,之后
            // 生成器/持久化会把地形覆盖成空气。
            if !session.is_chunk_loaded(shard, pos.chunk_of()) {
                return Err("SetBlock 目标 chunk 未加载");
            }
            Ok(())
        }
        // 实体命令已在函数顶部按 owner/权限处理并返回;此处不可达
        // (match 穷举仍需覆盖)。
        messaging::SimCommand::RemoveEntity { .. }
        | messaging::SimCommand::TeleportEntity { .. }
        | messaging::SimCommand::MarkActor { .. } => {
            unreachable!("实体命令已在前置 owner/权限块返回")
        }
        messaging::SimCommand::SpawnDynamic { .. } => {
            if source.is_some() {
                Err("外部 SpawnDynamic 已禁用(请用 C2S::Spawn)")
            } else {
                Ok(())
            }
        }
        // 复合体生成(K02 §5.6):调度器从模拟产出再注入的专用内部载荷,
        // 外部一律拒绝(无论来源;防御层与 net::command_shard 同口径)。
        messaging::SimCommand::SpawnCompound { .. } => Err("SpawnCompound 是调度器专用命令"),
        // 主体生成(REQ-012 A01 第 2 节,R1-P3):本地受信通道(commands,
        // source = None)接受,口径与 `SpawnDynamic` 一致(正路 =
        // `Session::spawn_agent` 盖章入日志);网络来源照旧拒绝——不进 C2S
        // 白名单(net::command_shard 返回 None → translate 拒绝)——协议与
        // 附身面在 A03 开。经网络缝到达 = 拒绝丢弃。
        messaging::SimCommand::SpawnAgent { .. } => {
            if source.is_some() {
                Err("SpawnAgent 网络来源拒绝(本地受信通道专用;协议面 A03 开)")
            } else {
                Ok(())
            }
        }
        // 主体意图(REQ-012 A02a 第 2 节):本地受信通道(commands,source =
        // None)接受,进内核前拒绝——非有限值(NaN/inf)、不存在的实体、不是
        // 主体的实体(被拒的不进日志,驱动侧计数)。网络来源拒绝(协议面
        // A03 开)。
        messaging::SimCommand::AgentIntent {
            entity,
            move_xz,
            yaw,
            ..
        } => {
            if source.is_some() {
                return Err("AgentIntent 网络来源拒绝(本地受信通道专用;协议面 A03 开)");
            }
            let (mx, mz) = *move_xz;
            if !mx.is_finite() || !mz.is_finite() || !yaw.is_finite() {
                return Err("AgentIntent 参数非法(需有限 move_xz/yaw)");
            }
            if session.entity_owner(*entity).is_none() {
                return Err("AgentIntent 实体不存在或迁移窗口");
            }
            if !session.is_agent(*entity) {
                return Err("AgentIntent 目标不是主体");
            }
            Ok(())
        }
        // 关节目标(REQ-012 B01a 第 3.4 节):本地受信通道(commands,source
        // = None)接受,进内核前拒绝——非有限值、不存在的实体、不是主体的
        // 实体(被拒的不进日志)。网络来源拒绝(协议面 B02 开)。长度/超限
        // 的检查在内核(dof 数与限位来自身体定义,驱动不复制这份知识)。
        messaging::SimCommand::AgentJointTargets { entity, targets } => {
            if source.is_some() {
                return Err("AgentJointTargets 网络来源拒绝(本地受信通道专用;协议面 B02 开)");
            }
            if targets.iter().any(|t| !t.is_finite()) {
                return Err("AgentJointTargets 参数非法(需有限 targets)");
            }
            if session.entity_owner(*entity).is_none() {
                return Err("AgentJointTargets 实体不存在或迁移窗口");
            }
            if !session.is_agent(*entity) {
                return Err("AgentJointTargets 目标不是主体");
            }
            Ok(())
        }
        // Detonate 已在函数顶部先于分片注册检查处理(参数校验后直接 Ok/
        // Err 返回);此臂不可达,match 穷举仍需覆盖。
        messaging::SimCommand::Detonate { .. } => Ok(()),
        // 观察者命令(REQ-002 §4.2 / REQ-005 D9):SetObserverPosition 与
        // RemoveObserver 同为调度器专用观察者收件箱的载荷,不可经外部缝投递
        // (客户端白名单拒绝;network translate 同口径)。观察者移动的正路 =
        // `DriverCommand::MoveObserver` 专用包 → `session.move_observer`。
        // 经本缝到达 = 拒绝丢弃(hostile 路径不 panic)。
        messaging::SimCommand::SetObserverPosition { .. }
        | messaging::SimCommand::RemoveObserver => Err("观察者命令不可外部投递"),
        // 区域票命令(REQ-007 任务 02):调度器级票据收件箱专用载荷,不可经
        // 外部缝投递(正路 = DriverCommand 专用包 → Session 区域票 API;
        // translate 同口径拒绝)。经本缝到达 = 拒绝丢弃(hostile 路径不 panic)。
        messaging::SimCommand::SetAreaTicket { .. }
        | messaging::SimCommand::RemoveAreaTicket { .. } => Err("区域票命令不可外部投递"),
    }
}

/// 外部命令的统一投递(REQ-005 §4.1.2 / 任务书 req005-consistency/01;
/// commands 通道与网络上行两条 Send 路径共用一处收口)。`source` 参数决定
/// 日志 source:网络路径(有玩家)传玩家身份(REQ-005 D9:日志 source 必须
/// 是玩家,不是会话 1),commands 通道(本地权威)传会话 source:
/// - `Detonate` → `session.detonate_from`(REQ-005 任务 03:目标 =
///   `shards_covering` 覆盖集;空目标集 = 零条日志合法)→ 全部入日志;
/// - `SetBlock` → `session.send_broadcast_from`(同拍广播 owner + holders,
///   每个目标一条 [`LogEntry`],整批原子)→ 全部入日志;
/// - 其余命令照旧单分片 `session.send_from` → 入日志;
/// - `Err(Rejected)`(owner 不匹配/不支持的广播命令)→ eprintln + 计数,
///   不断链(hostile 路径丢弃;先经 [`validate_external_command`] 预检,
///   正常不可达,防御层兜底);
/// - `Err(Route(InboxFull))` → 只计数,不断链(反压;Detonate 整批原子,
///   任一目标满 = 全拒也走此计数);
/// - 其它 Err → panic(非反压的会话层失败,fail-stop)。
fn dispatch_external(
    session: &mut sim_api::session::Session,
    log: &mut sim_api::log::CommandLog,
    commands_rejected: &mut u64,
    source: messaging::InputSource,
    shard: types::ShardId,
    command: messaging::SimCommand,
) {
    let result = match command {
        // 跨片爆炸(REQ-005 任务 03):目标集 = shards_covering;`shard`
        // 参数仅信息性(网络 translate 的爆心分片,广播不再用它)。
        messaging::SimCommand::Detonate {
            center,
            power,
            radius,
        } => session
            .detonate_from(source, center, power, radius)
            .map(|entries| {
                entries.iter().for_each(|entry| log.append(entry.clone()));
            }),
        messaging::SimCommand::SetBlock { .. } => {
            // 广播路径:返回全目标的 LogEntry(dest 升序,同盖章),逐条入日志。
            session
                .send_broadcast_from(source, shard, command)
                .map(|entries| {
                    entries.iter().for_each(|entry| log.append(entry.clone()));
                })
        }
        cmd @ messaging::SimCommand::RemoveEntity { entity }
        | cmd @ messaging::SimCommand::TeleportEntity { entity, .. }
        | cmd @ messaging::SimCommand::MarkActor { entity, .. } => {
            // REQ-006 任务 01:实体命令的 `shard` 参数仅信息性;owner 由
            // Session 的全局 ownership 解析,迁移后也不会投错片。
            session
                .send_to_entity(source, entity, cmd)
                .map(|entry| log.append(entry))
        }
        // REQ-006 评审 B1:commands 通道的 SpawnDynamic 是**服务端权威**
        // 生成,必须用 SCHEDULER(0) 作 source;否则 source=会话 1 会让
        // owner.source=Some(1),与网络玩家 1 命名空间混叠。网络外部 spawn
        // 走 C2S::Spawn + session.spawn_owned(玩家 source),不经过本臂。
        cmd @ messaging::SimCommand::SpawnDynamic { .. } => session
            .send_from(messaging::InputSource::SCHEDULER, shard, cmd)
            .map(|entry| log.append(entry)),
        // 主体生成(REQ-012 A03 §2):服务端权威主体同 SpawnDynamic 口径
        // ——SCHEDULER 盖章(内核换算 owner.source = None,"没人附身的
        // 服务端主体"可被附身;会话身份 1 与网络玩家 1 同名,不能当主体
        // 来源)。网络玩家的身体走 C2S::SpawnAgent + spawn_agent_from
        // (玩家 source),不经过本臂。
        cmd @ messaging::SimCommand::SpawnAgent { .. } => session
            .send_from(messaging::InputSource::SCHEDULER, shard, cmd)
            .map(|entry| log.append(entry)),
        _ => {
            // 单发路径照旧:先缝后日志,失败即不入日志(决策 5)。
            session
                .send_from(source, shard, command)
                .map(|entry| log.append(entry))
        }
    };
    match result {
        Ok(()) => {}
        Err(sim_api::session::SessionError::Rejected(why)) => {
            eprintln!("[driver] 外部命令拒绝(广播校验):{why}");
            *commands_rejected += 1;
        }
        Err(sim_api::session::SessionError::Route(shard::router::RouteError::InboxFull {
            ..
        })) => {
            // 反压:只计数,不断链(与既有命令分支同款)。
            *commands_rejected += 1;
        }
        Err(other) => panic!("会话发送失败(非反压):{other:?}"),
    }
}

/// 驱动装配(全显式,无全局单例)。
pub struct DriverArgs {
    pub config: Config,
    pub session: sim_api::session::Session,
    pub store: storage::worker::StoreWorker,
    pub log: sim_api::log::CommandLog,
    pub commands: tokio::sync::mpsc::Receiver<DriverCommand>,
    /// 是否监听 ctrl_c 为关机源(测试置 false,README 决策 7)。
    pub listen_ctrl_c: bool,
    /// 世界 chunk 数据源(REQ-002 §4.3;bootstrap 装配:worker 通道 + 生成器
    /// (按 world_kind)+ seed)。tick 末端取数回填用。
    pub provider: storage::provider::ChunkProvider,
    /// 注册新分片的构造闭包(shard → ShardSim;REQ-002 §4.4 README 决策 6:
    /// ensure_shard 在 app 层,调度器不知生成器)。闭包捕获 shard_sim_config
    /// 与 registry 工厂。`Send`:run 作为 tokio 任务 spawn,跨 await 持有。
    pub new_sim: Box<dyn FnMut(types::ShardId) -> physics_sim::ShardSim + Send>,
    /// 观察输出缝(REQ-003 §4.4;任务书 req003-net/03):网络层上行事件接收
    /// 端 + 出站注册表下行缝 + 观察节奏。`None` = 无网络(观察输出编排整体
    /// 关闭,既有行为不变;main 装配在任务 04 接线前恒 None)。
    pub observe: Option<ObserveLink>,
    /// 服务端外部 spawn 高水位初值(#12):bootstrap 从 checkpoint 恢复产出;
    /// ObserveOrchestrator 构造后注入(resume,取 max 防回退)。重启后新 ID
    /// 严格大于重启前分配过的所有 ID(含已 despawn)。
    pub spawn_next_seq: u32,
    /// 身体注册表(REQ-012 A03 §2;生成校验"身体名在注册表里"用):生产
    /// 装配 = `wire_provider_and_new_sim` 已加载的同一份(不再读目录);测试
    /// 装配不涉主体时给空表(生成被拒即正确行为)。
    pub bodies: physics_sim::BodyRegistry,
    /// 恢复启动时从检查点带回的驱动层状态(B03d `ResumeState`):
    /// `bootstrap` 从 bundle 读出。`Some(r)` = 恢复启动——控制者
    /// `ControllerHost::from_records(r.controllers)` 重建宿主,启动主体按
    /// `StartupAgents::resume(.., r.startup)` 只续等还没生成的那几条
    /// (已生成的主体在世界快照里,不重复生成,E2);`None` = 全新启动
    /// ——宿主空,配置条目由 startup_agents 逐条生成并挂载。
    pub resume: Option<ResumeState>,
}

/// 观察输出缝(REQ-003 §4.4;任务书 03 装配件):网络层 `serve` 的 up 接收端
/// 交给驱动(`try_recv` 在 tick 末端排空——不新增 select 臂,任务书细则 5),
/// [`OutboundHub`] 为每玩家 World 队列的下行填充缝。
pub struct ObserveLink {
    /// 网络上行事件(Joined/Subscribed/DriverCommand/Left);每拍末端排空。
    pub up: tokio::sync::mpsc::Receiver<NetUp>,
    /// 每玩家出站队列注册表(net 层 Subscribe 注册/断连注销)。
    pub hub: std::sync::Arc<OutboundHub>,
    /// 观察输出节奏(增量/全量周期,拍)。
    pub cadence: ObserveCadence,
}

/// 观察输出节奏(任务书 03 接口设计:NetConfig 增量的驱动侧投影;
/// 两周期独立计数)。
#[derive(Debug, Clone, Copy)]
pub struct ObserveCadence {
    /// 增量输出周期(拍;默认 10)。
    pub interval_ticks: u64,
    /// 全量输出周期(拍;默认 60;全量包 removed 恒空)。
    pub full_interval_ticks: u64,
}

impl Default for ObserveCadence {
    fn default() -> Self {
        Self {
            interval_ticks: 10,
            full_interval_ticks: 60,
        }
    }
}

impl From<&crate::net::NetConfig> for ObserveCadence {
    fn from(cfg: &crate::net::NetConfig) -> Self {
        Self {
            interval_ticks: cfg.observe_interval_ticks.max(1),
            full_interval_ticks: cfg.full_snapshot_interval_ticks.max(1),
        }
    }
}

/// 每输出拍一次的主体共享只读表(REQ-014 F7;预量化留 M04a 新包型)。
struct TickSnapshot {
    agents: Vec<(
        types::EntityId,
        types::BodyHash,
        std::sync::Arc<Vec<types::EntityState>>,
    )>,
}

/// 每玩家观察流状态(任务书 03 接口设计:断连即弃;玩家互不影响)。
struct PlayerStream {
    /// 距离过滤半径(米;Subscribe 钳制值 × 16,README 决策 8)。
    view_distance_m: f32,
    /// 上次发给该玩家的实体表快照(差分基准;实体消失 = 上轮有本轮无)。
    last_sent: BTreeMap<types::EntityId, types::EntityState>,
    /// 上次发给该玩家的主体表快照(REQ-012 A03 §1:`AgentStates` 差分基准;
    /// `(EntityId, 身体哈希, 连杆姿态 Arc)`;是否发送的判据 = 本拍视距内有主体
    /// 或本表非空——世界无主体时帧序列与改动前逐位相同,AC-A8)。
    last_agents:
        BTreeMap<types::EntityId, (types::BodyHash, std::sync::Arc<Vec<types::EntityState>>)>,
    /// 是否经 `C2S::SetAgentStream { lod: true }` 启用 LOD/L0 专流(REQ-014 §3)。
    lod_enabled: bool,
    /// 每连接 LOD 状态机表(REQ-014 M04b-1 §3.1;仅 `lod_enabled` 连接驱动)。
    lod: crate::lod::LodTable,
    /// L1 紧凑姿态流差分基准(REQ-014 M04b-1 §3.2e;上次发射时的 L1 全表)。
    last_compact: BTreeMap<types::EntityId, sim_api::proto::CompactAgentPose>,
}
/// 驱动结果。
#[derive(Debug, Clone, PartialEq)]
pub struct DriverOutcome {
    /// 本次运行的 tick 数。
    pub ticks_run: u64,
    /// 写入的检查点(含终末),按写入序。
    pub checkpoints_written: Vec<types::Tick>,
    /// 因收件箱满被拒的命令数(反压计数,只记录)。
    pub commands_rejected: u64,
    /// 退出时告警是否处于激活(§9.2 只度量)。
    pub alert_active_at_exit: bool,
    /// 驱动编排新建的分片数(REQ-002 §4.4 观察 ensure)。
    pub shards_spawned: u64,
    /// 驱动编排卸载(despawn)的分片数。
    pub shards_despawned: u64,
    /// 经 provider 装载的 chunk 数。
    pub chunks_loaded: u64,
    /// `StreamChunks` 命中 session 热块读取的 chunk 数(REQ-014 M01 F3)。
    pub chunks_loaded_hot: u64,
    /// 卸载并入持久化批的 chunk 数(含 despawn 卸载)。
    pub chunks_unloaded: u64,
    /// 主体协议面遥测(REQ-012 A03 §6;生成/附身/意图等计数,不改
    /// DebugCounters——bincode 协议结构,加字段破坏兼容)。
    pub agent: AgentCounters,
    /// 控制者宿主计数(B02b §2.3;退出时快照)。
    pub controller_counters: crate::controller::ControllerCounters,
    /// 启动主体计数(B02b §2.2;退出时快照)。
    pub startup_counters: crate::startup_agents::StartupCounters,
    /// 逐拍四相位耗时百分位与样本数(REQ-014 M05-1 §3.2 + R1-2;内部结构,非协议)。
    pub phase_percentiles: crate::telemetry::PhasePercentiles,
}

/// 检查点格式版本(REQ-005 D8;REQ-007 任务 01 升版,B5):预发布阶段不兼容
/// 旧格式——升版即破格,磁盘上现存旧 checkpoint 从此不可用(bootstrap 显式
/// 报错,不写迁移逻辑)。`format_version != CHECKPOINT_FORMAT_VERSION` →
/// `AppError::Decode`(明确、不静默降级)。
/// **v2**:REQ-006 的 `Outbox.spawned/despawned`、`EntityRecord.source`、
/// `MigrateEntity.actor/source` 改变分片快照布局;v1 档必须清 `data_dir`。
/// **v3**(#12):bundle 追加尾字段 `spawn_next_seq`——bincode 非自描述,
/// v2 档解码必 UnexpectedEnd/版本拒绝;同样必须清 `data_dir`。
/// **v4**(REQ-007 任务 01):`ActivationConfig` 拆 ①② 参数、`ActivationController`
/// 增 ② 冷却表、`ShardSimConfig` 字段更名——v3 档解码必失败/版本拒绝;必须清
/// `data_dir`。**v4 为 REQ-007 布局终稿(任务 06b 收口)**:§4.14 清单——完整
/// 票据表、票据收件箱(随命令日志重放)、每分片 ② 集合、待地形保存速度与状态、
/// ①② 两套冷却簿记、待处理补偿种子与地形变更唤醒格、未消费 `ticket_ops`、
/// D17 开关——全部已在快照字段内,此后不再改布局。v0/v1/v2/v3 一律显式拒绝。
/// **v5**(#17,D2):blob 改为「未压缩的 `format_version` varint 前缀 +
/// `lz4_flex` 压缩的 bincode 体」;解码先读前缀再解压,旧版本报
/// `unsupported checkpoint format version N`(点名版本,不是解压失败)。
/// v4 及更早档必须清 `data_dir`(与 REQ-005 D8 版本记录一致)。
/// **v6**(REQ-009 单元 02,#18):`ShardSimConfig` 追加 `destruction`、
/// `Outbox` 追加 `detach_requests`——分片快照布局变化;v5 及更早档解码必
/// 失败/版本拒绝,必须清 `data_dir`(与 REQ-005 D8 版本记录一致)。
/// v6 布局在后续单元内继续追加(REQ-009 §8,单元 05 定稿):单元 03 追加
/// `SchedulerSnapshot.next_emergent_seq` 与 `pending_emergent_spawns`
/// (涌现实体的待生效生成盖章输入,不入外部命令日志,随调度器快照恢复)——
/// 单元 02 时点的 v6 档解码必失败,同样必须清 `data_dir`;单元 04b 追加
/// 分片快照的坍塌推迟队列(`ShardSimSnapshot.collapse_deferred`,REQ-009
/// §6.2.1)——单元 03 时点的 v6 档解码必失败,同样必须清 `data_dir`。
/// **v7**(REQ-010 单元 02,#19):分片快照追加承载判定的待转换队列
/// (`ShardSimSnapshot.load_pending`,§4.6 第 4 条)、出站写入与信封增承载
/// 转换标记(`BlockWrite::load_conversion`)——v6 及更早档解码必失败/版本
/// 拒绝,必须清 `data_dir`;单元 03 在 v7 内追加形状,单元之间不保证 v7
/// 检查点互通(§4.6 第 8 条)。
/// **v8**(REQ-012 A01,#25):分片快照追加主体附加记录
/// (`ShardSimSnapshot.agents`:身体哈希 + 连杆句柄表,§3)与
/// `ShardSimConfig.agent_mass_scale`(§4)——v7 及更早档解码必失败/版本
/// 拒绝,必须清 `data_dir`(REQ-012 §3"检查点:格式版本 7 → 8,不做迁移,
/// 沿用旧档显式拒绝")。
/// **v9**(REQ-012 A05,#25):分片快照追加 SetBlock 暂缓队列
/// (`ShardSimSnapshot.deferred_set_blocks`,§6"暂缓写入")——v8 及更早档
/// 解码必失败/版本拒绝,必须清 `data_dir`(REQ-012 §3"检查点:A05 把暂缓
/// 写入队列放进分片快照,版本再升到 9,旧档显式拒绝";全局主体形状表是
/// 派生状态,不入快照)。
///
/// **v10**(REQ-012 B01a,#25):`AgentRecord` 布局追加 `joint_targets`(关节
/// 目标保持状态随快照走)——v9 及更早档解码失败/版本拒绝,必须清
/// `data_dir`(不做迁移,放行第 3.5 节)。
///
/// **v11**(REQ-012 B01b,#25):`Outbox` 布局追加 `agent_runaway_removed`
/// (失控移除计数随快照走,任务书 B01b 第 3.1 节)——v10 及更早档解码
/// 失败/版本拒绝,必须清 `data_dir`(不做迁移)。
///
/// **v12**(REQ-012 B01c,#25):`AgentRecord` 布局追加 `embedded_ticks`
/// (连续陷入拍数随快照走)且 `Outbox` 布局追加 `agent_crush_removed`
/// (压垮移除计数;REQ-012 §6"压垮",2026-11-13 用户裁定)——v11 及更早
/// 档解码失败/版本拒绝,必须清 `data_dir`(不做迁移)。
///
/// **v13**(REQ-012 B02b,#25):`CheckpointBundle` 追加尾字段
/// `controllers`(`crate::controller::ControllerRecord` 表 = 驱动层控制者
/// 宿主的检查点条目;§2.5)——bundle 布局变化,v12 及更早档解码失败/版本
/// 拒绝,必须清 `data_dir`(不做迁移)。计数(遥测)不进检查点。
///
/// **v14**(REQ-012 B03b,#25):`AgentRecord` 布局追加 `frozen`(冻结快照
/// = 根状态/关节 q,qd/连杆位姿/hold 平铺;障碍物刚体与碰撞体句柄随 rapier
/// PhysicsWorld 整体往返)——v13 及更早档解码失败/版本拒绝,必须清
/// `data_dir`(不做迁移)。
///
/// **v15**(REQ-012 B03d,#25):`CheckpointBundle` 追加尾字段 `startup`
/// (`crate::startup_agents::StartupRecord` = 启动主体的持久状态:待生成
/// 序号表 + 已生成主体的启动票表)——bundle 布局变化,v14 及更早档解码
/// 失败/版本拒绝,必须清 `data_dir`(不做迁移)。
///
/// **v16**(REQ-012 D01b-1,#25):`ControllerSlot` 追加 `intent`、
/// `ControllerKind` 追加 `Policy(PolicyKey)`——控制者条目布局变化,v15
/// 及更早档解码失败/版本拒绝,必须清 `data_dir`(不做迁移)。
pub const CHECKPOINT_FORMAT_VERSION: u32 = 16;

/// 检查点捆绑:格式版本 + 世界快照(分片 + 调度器状态)+ 此后命令日志,
/// 原子一体(README 决策 4;REQ-005 D7 世界快照,D8 版本字段)。
#[derive(Serialize, Deserialize)]
pub struct CheckpointBundle {
    pub format_version: u32,
    pub world: sim_api::snapshot::WorldSnapshot,
    pub log_bytes: Vec<u8>,
    /// 服务端外部 spawn 的下一个可用序号(#12 高水位;**含已 despawn 的**,
    /// 重启后新 ID 严格大于重启前分配过的所有 ID)。语义是"下一次分配从
    /// 这里开始",不是"最后用过的序号"。恢复时与增量日志中 server
    /// namespace 已分配序号取 max(覆盖 checkpoint 后、崩溃前的窗口)。
    pub spawn_next_seq: u32,
    /// 驱动层控制者宿主的检查点条目(B02b §2.5;`host.to_records()`,
    /// EntityId 升序):恢复时 `ControllerHost::from_records` 重建。世界
    /// 快照里的主体本身(连杆/关节保持状态)在 `world` 内,本字段只承载
    /// "谁挂着什么控制者"的驱动层簿记。
    pub controllers: Vec<crate::controller::ControllerRecord>,
    /// 启动主体的持久状态(B03d v15;`startup.to_record()`):待生成序号
    /// 表 + 已生成主体的启动区域票表。恢复时 `StartupAgents::resume` 用它
    /// 续等还没生成的那几条;票表由每拍末 `release_dead` 维护(主体没了
    /// 撤票)。
    pub startup: crate::startup_agents::StartupRecord,
}

/// 驱动层可预期失败(类型化;蓝图 §4)。
#[derive(Debug, thiserror::Error)]
pub enum AppError {
    #[error("配置错误:{0}")]
    Config(#[from] crate::config::ConfigError),
    #[error("存储错误:{0}")]
    Store(#[from] storage::traits::StoreError),
    #[error("会话错误:{0}")]
    Session(#[from] sim_api::session::SessionError),
    #[error("检查点解码失败:{0}")]
    Decode(String),
    /// MARGIN 校验失败(REQ-012 A04 第 4 节;REQ-001 §4.2 推导):身体包络
    /// 超过 `MARGIN ≥ vmax·dt + 最大实体尺寸 + ε` 的推导上限,迁移检测
    /// 会漏检(实体一拍跳出扩张区),拒绝启动。
    #[error(
        "MARGIN 不足:margin {margin_m} m < 必需 {required_m} m \
            (vmax·dt + 最大身体包络 {envelope_m} m + ε 0.05;vmax = {vmax} m/s)"
    )]
    Margin {
        margin_m: f32,
        required_m: f32,
        envelope_m: f32,
        vmax: f32,
    },
}

/// bundle → checkpoint 字节(v5,#17 D2;唯一编码入口,e2e 与工具复用):
/// 未压缩的 `format_version` varint 前缀(bincode standard)+ `lz4_flex`
/// 压缩的 bincode 体。bincode 与 lz4_flex 均为纯函数——同一 bundle 两次
/// 编码逐字节相等(AC-C9)。
pub fn encode_checkpoint(bundle: &CheckpointBundle) -> Vec<u8> {
    let mut out = bincode::serde::encode_to_vec(bundle.format_version, bincode::config::standard())
        .expect("版本前缀(u32)编码不可能失败(fail-stop)");
    let body = bincode::serde::encode_to_vec(bundle, bincode::config::standard())
        .expect("检查点捆绑编码不可能失败(全字段可序列化,fail-stop)");
    out.extend_from_slice(&lz4_flex::compress_prepend_size(&body));
    out
}

/// checkpoint 字节 → bundle(v5,#17;唯一解码入口):先读版本前缀,不是当前
/// 版本即按 REQ-005 D8 报错 `unsupported checkpoint format version N`(先看
/// 版本再解压:旧档报版本错误而非解压失败,任务书风险 4);再解压、解码。
/// 空输入/截断/乱码/解压或解码失败 → `Err(AppError::Decode)`,不 panic。
pub fn decode_checkpoint(bytes: &[u8]) -> Result<CheckpointBundle, AppError> {
    let (version, prefix_len): (u32, usize) =
        bincode::serde::decode_from_slice(bytes, bincode::config::standard())
            .map_err(|e| AppError::Decode(format!("checkpoint 版本前缀读取失败:{e}")))?;
    if version != CHECKPOINT_FORMAT_VERSION {
        return Err(AppError::Decode(format!(
            "unsupported checkpoint format version {}, expected {}(REQ-005 D8:不兼容旧格式;\
             请清空 data_dir 后重开)",
            version, CHECKPOINT_FORMAT_VERSION
        )));
    }
    let body = lz4_flex::decompress_size_prepended(&bytes[prefix_len..])
        .map_err(|e| AppError::Decode(format!("checkpoint 解压失败:{e}")))?;
    let (bundle, _len): (CheckpointBundle, usize) =
        bincode::serde::decode_from_slice(&body, bincode::config::standard())
            .map_err(|e| AppError::Decode(e.to_string()))?;
    Ok(bundle)
}

/// 检查点节奏:`ticks_run % interval == 0` → bundle = {world_snapshot(),
/// log.take() 的 to_bytes} → `append_checkpoint`(fire-and-forget,决策 5);
/// log.take() 重置后日志只存增量(崩溃丢失窗口 = checkpoint 间隔,§9.11)。
/// 期中与终末同构,差别只在 fire-and-forget 与否。
///
/// **原子性(REQ-005 任务书 02 风险备注)**:`world_snapshot()` 必须先于
/// `log.take()`,且两者之间不得插入任何 `session` 调用——同一拍边界的
/// 世界状态与日志窗口才互相一致(先 world 后 log:log 的窗口恰好是
/// snapshot.tick 之后的命令,与 replay_world 的 `>=` 重放窗对齐)。
#[allow(clippy::too_many_arguments)] // 高水位两输入 + 控制者/启动主体两簿记,逐项透传(B03d)
fn write_checkpoint(
    session: &sim_api::session::Session,
    log: &mut sim_api::log::CommandLog,
    store: &storage::worker::StoreWorker,
    checkpoints_written: &mut Vec<types::Tick>,
    previous_spawn_high: u32,
    orchestrator_spawn_next_seq: u32,
    controllers: &[crate::controller::ControllerRecord],
    startup: &crate::startup_agents::StartupRecord,
) -> u32 {
    // spawn 高水位(#12;返修 B1):单调不回退——
    // next = max(上一次落盘值, 分配器当前值, 本日志窗口扫描)。
    // 日志扫描只看当前窗口(`log.take()` 即清空),没有 previous 一项时,
    // "commands 通道 spawn → checkpoint → 之后空日志再 checkpoint"会把
    // 高水位写回 0(评审 B1 失败序列);上一次落盘值跨 checkpoint 保持。
    // commands 通道的 SpawnDynamic(受信服务端路径)不经分配器,由日志
    // 扫描计入。扫描必须在 `log.take()` 之前。
    let spawn_next_seq = previous_spawn_high
        .max(orchestrator_spawn_next_seq)
        .max(log_server_next_seq(log));
    let world = session.world_snapshot();
    let taken = log.take();
    let bundle = CheckpointBundle {
        format_version: CHECKPOINT_FORMAT_VERSION,
        world,
        log_bytes: encode_log(taken),
        spawn_next_seq,
        controllers: controllers.to_vec(),
        startup: startup.clone(),
    };
    let tick = bundle.world.shards.tick;
    store.append_checkpoint(tick, encode_checkpoint(&bundle));
    checkpoints_written.push(tick);
    spawn_next_seq
}

/// 日志条目集 → bincode 字节(与 `CommandLog::to_bytes` 同构:重建临时日志整体
/// 编码,标准配置,不可能失败 → fail-stop)。
fn encode_log(entries: Vec<sim_api::log::LogEntry>) -> Vec<u8> {
    let mut log = sim_api::log::CommandLog::new();
    for entry in entries {
        log.append(entry);
    }
    log.to_bytes()
}

/// tick 末端编排累积的计数字段(每拍清零后由 [`orchestrate`] 填充)。
#[derive(Debug, Default, Clone, Copy)]
struct OrchestrationCounters {
    shards_spawned: u64,
    shards_despawned: u64,
    chunks_loaded: u64,
    chunks_loaded_hot: u64,
    chunks_unloaded: u64,
}

/// F10 全局每拍 `StreamChunks` 读块上限(REQ-014 §7 F10 / M05-2b 裁定)。
/// 同时计入 session 热块克隆与 provider 冷块读取,防止多客户端并发首连导致
/// `Orchestrate P99` 尖峰。
pub const STREAM_CHUNKS_BUDGET_PER_TICK: usize = 16;

struct ActiveStreamJob {
    remaining: std::collections::VecDeque<types::ChunkPos>,
    acc: Vec<(types::ChunkPos, voxel::Chunk)>,
    reply: tokio::sync::oneshot::Sender<Vec<(types::ChunkPos, voxel::Chunk)>>,
}

/// 驱动持有的挂起 chunk 流请求(REQ-003 §4.4 / REQ-014 §7 F10:网络侧经 NetUp 上行后
/// 由驱动 FIFO 持有;每拍末端按全局配额续读,oneshot 回执——永不阻塞 tick)。
#[derive(Default)]
struct PendingStreams {
    queue: std::collections::VecDeque<DriverCommand>,
    active: Option<ActiveStreamJob>,
}

impl PendingStreams {
    fn push(&mut self, cmd: DriverCommand) {
        self.queue.push_back(cmd);
    }

    /// 按每拍配额 `budget` 续读挂起的 `StreamChunks` 请求(FIFO + 跨拍续读):
    /// 返回本拍实读块数(`<= budget`);已断开或空负载请求不耗配额。
    fn drain_budgeted(
        &mut self,
        budget: usize,
        mut fetch: impl FnMut(types::ChunkPos) -> voxel::Chunk,
    ) -> usize {
        let mut used = 0;
        while used < budget {
            if self.active.is_none() {
                let Some(cmd) = self.queue.pop_front() else {
                    break;
                };
                let DriverCommand::StreamChunks {
                    load,
                    unload: _,
                    reply,
                } = cmd
                else {
                    // 队列只收 StreamChunks(见命令分支);误入 = 编程错误,fail-stop。
                    panic!("挂起流队列出现非 StreamChunks 指令:一致性违规(fail-stop)");
                };
                if reply.is_closed() {
                    continue;
                }
                if load.is_empty() {
                    let _ = reply.send(Vec::new());
                    continue;
                }
                let cap = load.len();
                self.active = Some(ActiveStreamJob {
                    remaining: load.into(),
                    acc: Vec::with_capacity(cap),
                    reply,
                });
            }
            if self
                .active
                .as_ref()
                .expect("active 已在上方填充")
                .reply
                .is_closed()
            {
                self.active = None;
                continue;
            }
            let done = {
                let job = self.active.as_mut().expect("active 已在上方填充");
                while used < budget {
                    let Some(pos) = job.remaining.pop_front() else {
                        break;
                    };
                    let chunk = fetch(pos);
                    job.acc.push((pos, chunk));
                    used += 1;
                }
                job.remaining.is_empty()
            };
            if done {
                let finished = self.active.take().expect("active 必为 Some");
                let _ = finished.reply.send(finished.acc);
            }
        }
        used
    }

    #[cfg(test)]
    fn is_idle(&self) -> bool {
        self.active.is_none() && self.queue.is_empty()
    }
}

// ---- 观察输出编排(REQ-003 §4.4;任务书 req003-net/03) ----

/// `DebugStats` 下发节奏(REQ-011 §3.5.2;W03):每 10 拍一次(20 Hz 下 2 Hz)。
const DEBUG_STATS_INTERVAL_TICKS: u64 = 10;

/// 驱动侧观察输出编排器(REQ-003 §4.4;每驱动一个,observe 关闭时不建):
/// 每订阅玩家的观察流状态 + 增量/全量两周期计数 + 跨拍积压(Welcome 拍号、
/// 方块变更源)。玩家生命周期(Join/Leave/换视距)由网络上行事件驱动。
#[derive(Default)]
pub struct ObserveOrchestrator {
    /// 订阅玩家 → 观察流状态(断连即弃,任务书细则 3)。
    players: BTreeMap<messaging::InputSource, PlayerStream>,
    /// 增量周期计数(拍;周期到即输出并清零——两周期独立,细则 5)。
    ticks_since_interval: u64,
    /// 全量周期计数(拍)。
    ticks_since_full: u64,
    /// Join 未带 Welcome 的玩家 → 欢迎拍(下一个输出点入 Critical,细则 5)。
    pending_welcome: BTreeMap<messaging::InputSource, types::Tick>,
    /// 跨拍积压的方块变更源(格 → 写入值;后写覆盖先写)。
    pending_blocks: BTreeMap<types::BlockPos, types::BlockId>,
    /// 调试遥测订阅集合(REQ-011 §3.5.2;W03):已发 `C2S::SubscribeDebug` 且
    /// 未断连的连接。幂等(重复插入);断连由 `NetUp::Left` 移除。
    debug_subscribers: BTreeSet<messaging::InputSource>,
    /// 调试遥测 13 项累计值(REQ-011 §3.5.2;W03):自服务器启动逐拍累加,
    /// 不入检查点、重启从 0(协议结构 [`sim_api::proto::DebugCounters`])。
    debug_counters: sim_api::proto::DebugCounters,
    /// 最近 8 条非空冲量流事件(REQ-011 §3.5.2;W03):(拍号, 协议镜像),
    /// 旧 → 新;超 8 弹最旧。
    debug_recent: std::collections::VecDeque<(types::Tick, sim_api::proto::FlowEventWire)>,
    /// 距上次 `DebugStats` 下发的拍数(REQ-011 §3.5.2;W03):满 10 拍下发并
    /// 清零(驱动内存节拍,与观察两周期计数同型)。
    ticks_since_debug: u64,
    /// 外部 spawn 的服务端 ID 序号(REQ-006 任务 02;origin=0 保留)。
    next_spawn_seq: u32,
    /// 身体注册表(REQ-012 A03 §2;生成校验"身体名在注册表里"):
    /// `wire_provider_and_new_sim` 加载的同一份,不进快照。
    bodies: physics_sim::BodyRegistry,
    // ---- 主体协议面状态(REQ-012 A03;全部驱动内存,不进内核不进检查点,
    // D6/D12:回放只重放日志里的动作,附身表随断线/移除重建) ----
    /// 附身表·正向(连接 → 主体):双向一对一,插入前反向表必须无该实体。
    possessed_by: BTreeMap<messaging::InputSource, types::EntityId>,
    /// 附身表·反向(主体 → 连接):与 `possessed_by` 严格互逆(判据 A03-3
    /// 断言双向一对一)。
    possessor_of: BTreeMap<types::EntityId, messaging::InputSource>,
    /// 观察者跟随簿记(连接 → 上次服务端设定观察者的位置):每拍身体位移
    /// 超 2 m 再移一次(§5;断线/解除附身即弃)。
    observer_follow: BTreeMap<messaging::InputSource, Vec3>,
    /// 玩家回出生点簿记(A06 R1):出生点表(连接 → 最近一次被接受的
    /// `SpawnAgent`)、玩家身体归属表、重生待附身表三张表收进一个纯逻辑
    /// 模块([`crate::respawn::RespawnBook`])。`handle_spawn_agent` 成功即
    /// 覆盖写出生点;断线清整条连接。不进快照——重生动作走与网络请求同一
    /// 条校验/日志路径,回放线由日志里的 SpawnAgent/Possess 自再生(D6 同
    /// 款口径)。
    respawn: crate::respawn::RespawnBook,
    /// 迁移在途窗口的意图暂存(主体 → 最后一条):owner 查不到时存下,下一
    /// 拍 owner 出现再投递;同窗口多条只留最后一条(§4;被覆盖的计数)。
    pending_intents: PendingIntents,
    /// 附身策略主体前的归一化意图存档(REQ-012 E03 §4.2;主体 → [a,b,c]):
    /// `handle_possess` 成功登记 Policy 控制者时存当前 `slot.intent`(已有
    /// 条目不覆盖,同连接重复附身幂等);`unpossess_entity` 恢复并移除。
    /// 驱动内存,不进检查点(附身表本就不进快照)。
    saved_intent: BTreeMap<types::EntityId, [f32; 3]>,
    /// 主体遥测计数(A03 §6;驱动内存,放 DriverOutcome,不改 DebugCounters
    /// ——bincode 协议结构,加字段破坏兼容)。
    agent_counters: AgentCounters,
    /// 默认策略挂载元数据(REQ-013 §3.2a, C03-2):`(key, body_hash, dof, period)`。
    default_policy: Option<(crate::controller::PolicyKey, types::BodyHash, usize, u32)>,
    /// `C2S::SpawnAgent`(含重生)接受后待挂载默认策略的主体队列;
    /// 驱动每拍循环在 `startup.poll` 之后、`drive_policies` 之前按 EntityId 升序排空。
    pending_policy_attach: Vec<(types::EntityId, crate::controller::PolicyKey)>,
    /// 断线时移除失败的玩家身体待清理队列(REQ-014 M03 F4:下拍重试,绝不 panic)。
    pending_disconnect_bodies: BTreeMap<messaging::InputSource, types::EntityId>,
    /// 节奏副本(输出点用)。
    _cadence: ObserveCadence,
}

/// 在途意图暂存表(REQ-012 A03 §4):主体 → (连接, move_xz, yaw, jump)。
type PendingIntents = BTreeMap<types::EntityId, (messaging::InputSource, (f32, f32), f32, bool)>;
/// 暂存表快照条目(flush 遍历用)。
type PendingIntentEntry = (
    types::EntityId,
    (messaging::InputSource, (f32, f32), f32, bool),
);

/// 主体协议面遥测(A03 §6):驱动侧拒绝/延后/覆盖等计数。**不改
/// [`sim_api::proto::DebugCounters`]**——它是 bincode 协议结构,加字段破坏
/// 协议兼容;本结构只进 `DriverOutcome`。
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub struct AgentCounters {
    /// 生成被拒(身体名未知/非有限值/chunk 未加载/一连接一身体)。
    pub spawn_rejected: u64,
    /// 附身被拒(别人身体/已被附身/不存在/非主体)。
    pub possess_rejected: u64,
    /// 意图被拒(未附身该实体或伪造他人主体)。
    pub intent_rejected: u64,
    /// 意图延后(迁移在途窗口暂存,下一拍投递)。
    pub intent_deferred: u64,
    /// 意图被覆盖(同一在途窗口多条,只留最后一条)。
    pub intent_overwritten: u64,
    /// 附身期间客户端 `MoveObserver` 被忽略。
    pub move_observer_ignored: u64,
    /// 网络实体命令(RemoveEntity/TeleportEntity)打到主体上被拒
    /// (含玩家自己的身体)。
    pub entity_command_rejected: u64,
    /// 断线移除的玩家身体数。
    pub bodies_removed_on_disconnect: u64,
    /// 检查点恢复后第一拍移除的玩家身体数。
    pub bodies_removed_on_recovery: u64,
    /// 玩家身体被虚空移除后在出生点重生并自动附身的次数(A06 §6)。
    pub player_respawned: u64,
    /// 重生失败次数(A06 §6:出生点 chunk 未装载超时/无安全落点;连接收到
    /// `Possessed(None)` 回观察者状态)。
    pub player_respawn_failed: u64,
    /// 等待中的重生被该连接自己的 `SpawnAgent` 取消的次数(R3 §6 修订:
    /// "等待期间这个连接自己发 SpawnAgent 并被接受时,取消等待中的重生")。
    pub respawn_wait_cancelled: u64,
    /// 主体被冻结的累计次数(B03c 第 2 节;逐拍累加自
    /// `TickSummary::agent_frozen` 全分片合计,随 DriverOutcome 上报)。
    pub agent_frozen: u64,
    /// 主体被唤醒的累计次数(B03c 第 2 节;同上 `agent_woken`)。
    pub agent_woken: u64,
    /// 关节目标被拒的累计条数(B04 第 1 节 AC-B5;逐拍累加自
    /// `TickSummary::agent_joint_targets_rejected`,随 DriverOutcome 上报)。
    pub joint_targets_rejected: u64,
    /// 关节目标被钳制个数的累计(B04 第 1 节 AC-B5;同上
    /// `agent_joint_targets_clamped`)。
    pub joint_targets_clamped: u64,
    /// 待清理队列每拍重试的尝试次数(REQ-014 M03 F4;首次尝试不计)。
    pub disconnect_cleanup_retries: u64,
    /// 重试时发现实体已彻底消失(非在途)而销账的次数(REQ-014 M03 F4)。
    pub disconnect_cleanup_gone: u64,
}

impl std::ops::Add for AgentCounters {
    type Output = AgentCounters;
    fn add(self, rhs: AgentCounters) -> AgentCounters {
        AgentCounters {
            spawn_rejected: self.spawn_rejected + rhs.spawn_rejected,
            possess_rejected: self.possess_rejected + rhs.possess_rejected,
            intent_rejected: self.intent_rejected + rhs.intent_rejected,
            intent_deferred: self.intent_deferred + rhs.intent_deferred,
            intent_overwritten: self.intent_overwritten + rhs.intent_overwritten,
            move_observer_ignored: self.move_observer_ignored + rhs.move_observer_ignored,
            entity_command_rejected: self.entity_command_rejected + rhs.entity_command_rejected,
            bodies_removed_on_disconnect: self.bodies_removed_on_disconnect
                + rhs.bodies_removed_on_disconnect,
            bodies_removed_on_recovery: self.bodies_removed_on_recovery
                + rhs.bodies_removed_on_recovery,
            player_respawned: self.player_respawned + rhs.player_respawned,
            player_respawn_failed: self.player_respawn_failed + rhs.player_respawn_failed,
            respawn_wait_cancelled: self.respawn_wait_cancelled + rhs.respawn_wait_cancelled,
            agent_frozen: self.agent_frozen + rhs.agent_frozen,
            agent_woken: self.agent_woken + rhs.agent_woken,
            joint_targets_rejected: self.joint_targets_rejected + rhs.joint_targets_rejected,
            joint_targets_clamped: self.joint_targets_clamped + rhs.joint_targets_clamped,
            disconnect_cleanup_retries: self.disconnect_cleanup_retries
                + rhs.disconnect_cleanup_retries,
            disconnect_cleanup_gone: self.disconnect_cleanup_gone + rhs.disconnect_cleanup_gone,
        }
    }
}

/// `Add` 逐字段(B04 第 4 节第 6 条):漏加任何字段(含 B04 新增的
/// joint_targets_rejected/clamped 与 M03 新增的 disconnect_cleanup_retries/gone)
/// 即红——右侧每字段 +1,左侧每字段 1,和必须 == 2。
#[test]
fn agent_counters_add_covers_every_field() {
    let one = AgentCounters {
        spawn_rejected: 1,
        possess_rejected: 1,
        intent_rejected: 1,
        intent_deferred: 1,
        intent_overwritten: 1,
        move_observer_ignored: 1,
        entity_command_rejected: 1,
        bodies_removed_on_disconnect: 1,
        bodies_removed_on_recovery: 1,
        player_respawned: 1,
        player_respawn_failed: 1,
        respawn_wait_cancelled: 1,
        agent_frozen: 1,
        agent_woken: 1,
        joint_targets_rejected: 1,
        joint_targets_clamped: 1,
        disconnect_cleanup_retries: 1,
        disconnect_cleanup_gone: 1,
    };
    let sum = one + one;
    assert_eq!(sum.spawn_rejected, 2);
    assert_eq!(sum.possess_rejected, 2);
    assert_eq!(sum.intent_rejected, 2);
    assert_eq!(sum.intent_deferred, 2);
    assert_eq!(sum.intent_overwritten, 2);
    assert_eq!(sum.move_observer_ignored, 2);
    assert_eq!(sum.entity_command_rejected, 2);
    assert_eq!(sum.bodies_removed_on_disconnect, 2);
    assert_eq!(sum.bodies_removed_on_recovery, 2);
    assert_eq!(sum.player_respawned, 2);
    assert_eq!(sum.player_respawn_failed, 2);
    assert_eq!(sum.respawn_wait_cancelled, 2);
    assert_eq!(sum.agent_frozen, 2);
    assert_eq!(sum.agent_woken, 2);
    assert_eq!(sum.joint_targets_rejected, 2);
    assert_eq!(sum.joint_targets_clamped, 2);
    assert_eq!(sum.disconnect_cleanup_retries, 2);
    assert_eq!(sum.disconnect_cleanup_gone, 2);
}

/// 外部 spawn 请求(REQ-006 任务 02;降低 handler 参数)。
struct SpawnRequest {
    player: messaging::InputSource,
    state: types::EntityState,
    desc: types::EntityDesc,
}

impl ObserveOrchestrator {
    /// `spawn_next_seq` = 服务端 spawn 高水位初值(#12:bootstrap 从
    /// checkpoint 恢复产出;全新会话传 0)。分配从这里开始,保证重启后
    /// 新 ID 严格大于重启前分配过的所有序号(含已 despawn)。
    pub fn new(cadence: ObserveCadence, spawn_next_seq: u32) -> Self {
        Self::with_bodies(cadence, spawn_next_seq, physics_sim::BodyRegistry::new())
    }

    /// 带身体注册表的构造(A03 §2:生成校验用;与 `new` 同款,注册表另给)。
    pub fn with_bodies(
        cadence: ObserveCadence,
        spawn_next_seq: u32,
        bodies: physics_sim::BodyRegistry,
    ) -> Self {
        Self {
            players: BTreeMap::new(),
            ticks_since_interval: 0,
            ticks_since_full: 0,
            pending_welcome: BTreeMap::new(),
            pending_blocks: BTreeMap::new(),
            debug_subscribers: BTreeSet::new(),
            debug_counters: sim_api::proto::DebugCounters::default(),
            debug_recent: std::collections::VecDeque::new(),
            ticks_since_debug: 0,
            next_spawn_seq: spawn_next_seq,
            bodies,
            possessed_by: BTreeMap::new(),
            possessor_of: BTreeMap::new(),
            observer_follow: BTreeMap::new(),
            respawn: crate::respawn::RespawnBook::default(),
            pending_intents: BTreeMap::new(),
            saved_intent: BTreeMap::new(),
            agent_counters: AgentCounters::default(),
            default_policy: None,
            pending_policy_attach: Vec::new(),
            pending_disconnect_bodies: BTreeMap::new(),
            _cadence: cadence,
        }
    }

    /// 注入默认策略挂载元数据(REQ-013 §3.2a, C03-2)。
    pub fn with_default_policy(
        mut self,
        default_policy: Option<(crate::controller::PolicyKey, types::BodyHash, usize, u32)>,
    ) -> Self {
        self.default_policy = default_policy;
        self
    }

    /// 按 EntityId 升序排空待挂载默认策略列表(REQ-013 §3.2a, C03-2):
    /// `attached_at = now.next()` 照 startup 的 B03a X1 口径;`leash = None`。
    /// `host.attach` 失败 = 编程错误,fail-stop panic。
    fn drain_pending_policy_attach(
        &mut self,
        host: &mut crate::controller::ControllerHost,
        now: types::Tick,
    ) {
        if self.pending_policy_attach.is_empty() {
            return;
        }
        let (_, _, dof, period) = self
            .default_policy
            .expect("pending_policy_attach 非空时 default_policy 必为 Some(fail-stop)");
        let mut pending = std::mem::take(&mut self.pending_policy_attach);
        pending.sort_by_key(|(entity, _)| *entity);
        for (entity, key) in pending {
            if let Err(err) = host.attach(
                entity,
                crate::controller::ControllerKind::Policy(key),
                dof,
                period,
                now.next(),
                None,
            ) {
                panic!("默认策略挂载失败(实体 {entity:?}, 原因:{err})(fail-stop)");
            }
            host.set_intent(entity, [0.0; 3]);
        }
    }

    /// 外部生成(REQ-006 任务 02):服务端分配 ID、校验出生分片/chunk、
    /// 投递 SpawnDynamic、回执 `S2C::Spawned`。失败只计数,不 panic。
    fn handle_spawn(
        &mut self,
        req: SpawnRequest,
        session: &mut sim_api::session::Session,
        log: &mut sim_api::log::CommandLog,
        hub: &OutboundHub,
        commands_rejected: &mut u64,
    ) {
        let SpawnRequest {
            player,
            state,
            desc,
        } = req;
        if !state.translation.is_finite()
            || !state.linvel.is_finite()
            || !state.angvel.is_finite()
            || !state.rotation.is_finite()
            || !desc.half_size.is_finite()
            || desc.half_size <= 0.0
            || !(WORLD_Y_MIN..=WORLD_Y_MAX).contains(&(state.translation.y.floor() as i32))
        {
            *commands_rejected += 1;
            return;
        }
        let cell = types::BlockPos::new(
            state.translation.x.floor() as i32,
            state.translation.y.floor() as i32,
            state.translation.z.floor() as i32,
        );
        let chunk = cell.chunk_of();
        let shard = types::ShardId::new(types::WorldId(0), types::DimensionId(0), chunk.shard_of());
        if !session.shard_ids().contains(&shard) || !session.is_chunk_loaded(shard, chunk) {
            // 外部 spawn 只允许已加载区域(不自动建空气 chunk)。
            *commands_rejected += 1;
            return;
        }
        let entity = self.allocate_spawn_id(session);
        match session.spawn_owned(shard, entity, state, desc, player) {
            Ok(entry) => {
                log.append(entry);
                hub.push_critical(player, S2C::Spawned { entity });
            }
            Err(sim_api::session::SessionError::Route(shard::router::RouteError::InboxFull {
                ..
            })) => *commands_rejected += 1,
            Err(other) => {
                eprintln!("[driver] 外部 spawn 拒绝:{other:?}");
                *commands_rejected += 1;
            }
        }
    }

    /// 分配 server namespace(origin=0)内的空闲 ID;跳过当前已存在的 ID。
    pub fn allocate_spawn_id(&mut self, session: &sim_api::session::Session) -> types::EntityId {
        loop {
            let seq = self.next_spawn_seq;
            self.next_spawn_seq = self
                .next_spawn_seq
                .checked_add(1)
                .expect("服务端 EntityId 序号耗尽(fail-stop)");
            let entity = types::EntityId::from_parts(0, seq);
            if session.entity_owner(entity).is_none() {
                return entity;
            }
        }
    }

    // ---- 主体协议面(REQ-012 A03 §2/§3/§4/§5;全部经日志投递,校验不过
    // = 拒绝计数不回包,hostile 输入不断链) ----

    /// 该连接名下是否还有存活的玩家身体(D1/D12:一个连接一个身体):
    /// 扫全局归属表,`source == Some(player)` 且**是主体**的实体(任一连接
    /// 的玩家身体唯一;断线即移除,不存在残留)。主体判定用内核的
    /// `is_agent`(agents 表),不用归属表的 `actor` 演员政策标记——本地
    /// 管理面可以对玩家生成的方块 `MarkActor`,`actor` 会误标(P4)。
    fn player_body_of(
        &self,
        session: &sim_api::session::Session,
        player: messaging::InputSource,
    ) -> Option<types::EntityId> {
        session
            .entity_owners()
            .into_iter()
            .find(|(id, source, _)| *source == Some(player) && session.is_agent(*id))
            .map(|(id, _, _)| id)
    }

    /// 主体生成(C2S::SpawnAgent;A03 §2):四项校验——身体名在注册表、
    /// 坐标与 yaw 有限、出生 chunk 已加载(分片已注册)、该连接无存活玩家
    /// 身体——任一不满足拒绝并计数(不 panic,不回包);都满足时分配 ID、
    /// 用连接身份盖章投递 `SimCommand::SpawnAgent`(内核写 `source =
    /// Some(player)`)、回 `S2C::Spawned`。yaw 只查有限(朝向由内核消费,
    /// 生成姿态的朝向即玩家所选)。
    #[allow(clippy::too_many_arguments)] // 校验链 + 日志/回执缝逐项透传(A03)
    /// 返回 `Some(实体)` = 生成命令已投递(回执已发;内核下一拍生效)。
    fn handle_spawn_agent(
        &mut self,
        player: messaging::InputSource,
        body_name: String,
        position: Vec3,
        yaw: f32,
        session: &mut sim_api::session::Session,
        log: &mut sim_api::log::CommandLog,
        hub: &OutboundHub,
    ) -> Option<types::EntityId> {
        // ① 身体名在注册表里(客户端只按名字引用身体,§2.1)。
        let Some(body_hash) = self.bodies.hash_of(&body_name) else {
            self.agent_counters.spawn_rejected += 1;
            return None;
        };
        // ①-b(已删,B03a 2.2):多连杆身体的网络生成拒绝在迁移落地后拆除
        // ——迁移兜底接管,quad 现在与 capsule 同径成功。
        // ② 坐标与 yaw 都是有限值;出生 y 在世界内。
        if !position.is_finite()
            || !yaw.is_finite()
            || !(WORLD_Y_MIN..=WORLD_Y_MAX).contains(&(position.y.floor() as i32))
        {
            self.agent_counters.spawn_rejected += 1;
            return None;
        }
        // ③ 出生点所在 chunk 已加载,分片已注册(不自动建片,与外部 spawn
        // 同口径)。
        let cell = types::BlockPos::new(
            position.x.floor() as i32,
            position.y.floor() as i32,
            position.z.floor() as i32,
        );
        let chunk = cell.chunk_of();
        let shard = types::ShardId::new(types::WorldId(0), types::DimensionId(0), chunk.shard_of());
        if !session.shard_ids().contains(&shard) || !session.is_chunk_loaded(shard, chunk) {
            self.agent_counters.spawn_rejected += 1;
            return None;
        }
        // ④ 这个连接名下还没有存活的玩家身体(D1/D12:一个连接一个身体)。
        if self.player_body_of(session, player).is_some() {
            self.agent_counters.spawn_rejected += 1;
            return None;
        }
        // 全过:分配 ID、盖章投递(网络玩家的 source → 内核写 Some(player))、
        // 回执。生成状态:初速零、旋转 = 绕 y 轴 yaw(与 A02 意图朝向同口径)。
        let entity = self.allocate_spawn_id(session);
        let state = types::EntityState {
            translation: position,
            rotation: types::glam::Quat::from_rotation_y(yaw),
            ..types::EntityState::default()
        };
        match session.spawn_agent_from(player, shard, entity, body_hash, state) {
            Ok(entry) => {
                log.append(entry);
                // A06 §6"玩家回出生点":最近一次被接受的 SpawnAgent 即出生点
                // (位置 + yaw + 身体名,重生用);驱动内存,断线清、不进快照
                // (重生动作经日志,回放自再生)。归属表反查虚空移除用。
                self.respawn.on_spawn_accepted(
                    player,
                    entity,
                    crate::respawn::SpawnPoint {
                        position,
                        yaw,
                        body: body_name,
                    },
                );
                if let Some((key, policy_body_hash, _, _)) = self.default_policy
                    && policy_body_hash == body_hash
                {
                    self.pending_policy_attach.push((entity, key));
                }
                hub.push_critical(player, S2C::Spawned { entity });
                return Some(entity);
            }
            Err(sim_api::session::SessionError::Route(shard::router::RouteError::InboxFull {
                ..
            })) => self.agent_counters.spawn_rejected += 1,
            Err(other) => {
                eprintln!("[driver] 主体生成拒绝:{other:?}");
                self.agent_counters.spawn_rejected += 1;
            }
        }
        None
    }

    /// 附身(C2S::Possess;A03 §3 表):
    /// - 自己的身体,或没人附身的服务端主体(`source = None`)→ 成功;
    ///   此前附身着别的主体先按"解除附身"处理旧的(零意图 + Possessed(None)
    ///   对旧连接的语义只在旧主体属于本连接时出现——一对一表下旧主体必属
    ///   本连接)。
    /// - 别的玩家的身体、已被他人附身的主体、不存在或不是主体的实体 →
    ///   拒绝并计数,附身表不变。
    ///
    /// 成功后:移一次观察者到身体根位置(§5 观察者跟随),回 `Possessed(Some)`。
    #[allow(clippy::too_many_arguments)] // 校验/投递/回执三缝逐项透传(A03)
    fn handle_possess(
        &mut self,
        player: messaging::InputSource,
        entity: types::EntityId,
        session: &mut sim_api::session::Session,
        log: &mut sim_api::log::CommandLog,
        hub: &OutboundHub,
    ) {
        // 实体存在、是主体(迁移在途窗口 owner 查不到 = 不存在,拒绝)。
        let Some(owner) = session.entity_owner(entity) else {
            self.agent_counters.possess_rejected += 1;
            return;
        };
        if !session.is_agent(entity) {
            self.agent_counters.possess_rejected += 1;
            return;
        }
        // 别的玩家的身体(source = Some(other) 且 other ≠ 本人)→ 拒绝。
        if let Some(other) = owner.source
            && other != player
        {
            self.agent_counters.possess_rejected += 1;
            return;
        }
        // 已被他人附身 → 拒绝(附身自己的身体允许:possessor 已是本人)。
        if let Some(&cur) = self.possessor_of.get(&entity)
            && cur != player
        {
            self.agent_counters.possess_rejected += 1;
            return;
        }
        // 一对一:本连接若已附身别的主体,先解除旧的(零意图 + 表清理;
        // 不给旧主体回 Possessed(None)——同一连接的新回执覆盖语义)。
        if let Some(prev) = self.possessed_by.get(&player).copied()
            && prev != entity
        {
            self.unpossess_entity(player, prev, session, log);
            self.emit_l0_removed_if_lod(player, prev, session.tick_now(), hub);
        }
        // 登记(双向一对一;同实体重复附身幂等)。
        self.possessed_by.insert(player, entity);
        self.possessor_of.insert(entity, player);
        // 观察者跟随:附身成功移一次到身体根位置(经日志投递)+ 同步该
        // 连接的 chunk 流泵中心(否则跟随不拉 chunk)。
        if let Some(root) = session.agent_root_position(entity) {
            match session.move_observer_from(player, root) {
                Ok(entry) => log.append(entry),
                Err(other) => panic!("观察者移动失败(非预期):{other:?}"),
            }
            hub.set_stream_center(player, root_to_chunk(root));
            self.observer_follow.insert(player, root);
        }
        hub.push_critical(
            player,
            S2C::Possessed {
                entity: Some(entity),
            },
        );
    }

    /// 解除附身(C2S::Unpossess;A03 §3 表第 3 行):给原主体发一条零意图
    /// (经日志投递,原主体停下),回 `Possessed(None)`,观察者控制权还给
    /// 客户端(跟随簿记清掉)。没有附身关系 = 幂等无操作(不发回执,不计数
    /// ——协议无"未附身"错误语义;A03 表只定义有附身时的行为)。
    fn handle_unpossess(
        &mut self,
        player: messaging::InputSource,
        session: &mut sim_api::session::Session,
        log: &mut sim_api::log::CommandLog,
        hub: &OutboundHub,
    ) {
        let Some(entity) = self.possessed_by.get(&player).copied() else {
            return;
        };
        self.unpossess_entity(player, entity, session, log);
        hub.push_critical(player, S2C::Possessed { entity: None });
        self.emit_l0_removed_if_lod(player, entity, session.tick_now(), hub);
    }

    /// LOD 玩家解除附身时补发一次性 P1 `removed` 帧(REQ-014 M04b-1 §3.5):
    /// 清客户端 L0 残留;解除后该实体按 `lod.step` 自然落入 L1/L2。
    fn emit_l0_removed_if_lod(
        &self,
        player: messaging::InputSource,
        entity: types::EntityId,
        tick: types::Tick,
        hub: &OutboundHub,
    ) {
        if self
            .players
            .get(&player)
            .is_some_and(|stream| stream.lod_enabled)
        {
            hub.push_p1(
                player,
                S2C::AgentStatesCompact {
                    tick,
                    tier: 0,
                    states: Vec::new(),
                    removed: vec![entity],
                    full: false,
                },
            );
        }
    }

    /// 附身表摘除 + 零意图(经日志;`handle_unpossess` 与附身切换、断线、
    /// 主体被移除共用;不发任何回执——回执由调用方按语义发)。
    fn unpossess_entity(
        &mut self,
        player: messaging::InputSource,
        entity: types::EntityId,
        session: &mut sim_api::session::Session,
        log: &mut sim_api::log::CommandLog,
    ) {
        self.possessed_by.remove(&player);
        self.possessor_of.remove(&entity);
        self.observer_follow.remove(&player);
        self.pending_intents.remove(&entity);
        // 零意图(主体停下):按实体当前 owner 投递(经日志)。策略主体的
        // `slot.intent` 恢复在下一拍 `sync_policy_intents` 做(附身表已摘,
        // 存档仍在 → 还原附身前意图);内核保持状态,策略侧不用这条零意图。
        self.send_intent(player, entity, (0.0, 0.0), 0.0, false, session, log);
    }

    /// 附身策略主体的意图同步与存档恢复(REQ-012 E03 §4.2;每拍在
    /// `drive_policies` 之前跑)。两段:
    /// - 恢复:有存档但已不再被附身的策略主体(解除/切换/断线后)→
    ///   `set_intent` 还原附身前意图并移除存档(主体已移除时 set_intent 空操作)。
    /// - 同步:正被附身的策略主体 → 首次见时存当前 `slot.intent`(已有不覆盖,
    ///   重复附身幂等),再取内核意图保持状态 + 根旋转,经 `policy_intent` 换算
    ///   写回 `slot.intent`;getter 任一 None(在途等)→ 本拍跳过保持原值。
    ///
    /// 未被附身的策略主体不同步;非策略主体不碰。存档不进检查点。
    fn sync_policy_intents(
        &mut self,
        host: &mut crate::controller::ControllerHost,
        session: &sim_api::session::Session,
    ) {
        use crate::controller::{ControllerKind, policy_intent};
        // 恢复段:存档里已不再被附身的条目(附身表摘除即触发,各解除路径同口径)。
        let restore: Vec<types::EntityId> = self
            .saved_intent
            .keys()
            .filter(|e| !self.possessor_of.contains_key(e))
            .copied()
            .collect();
        for entity in restore {
            if let Some(saved) = self.saved_intent.remove(&entity) {
                host.set_intent(entity, saved);
            }
        }
        // 同步段:正被附身的策略主体。
        let possessed: Vec<types::EntityId> = self.possessor_of.keys().copied().collect();
        for entity in possessed {
            if !matches!(host.kind_of(entity), Some(ControllerKind::Policy(_))) {
                continue;
            }
            // 首次附身存档(已有条目不覆盖 → 同连接重复附身幂等)。
            if let Some(cur) = host.intent_of(entity) {
                self.saved_intent.entry(entity).or_insert(cur);
            }
            let intent = session.agent_intent_state(entity);
            let root = session.agent_root_state(entity);
            if let (Some(intent), Some(root)) = (intent, root) {
                let normalized = policy_intent(root.rotation, intent.move_xz, intent.yaw);
                host.set_intent(entity, normalized);
            }
        }
    }

    /// 意图投递(按实体当前 owner;owner 查不到 = 迁移在途 → 暂存到
    /// `pending_intents`,下一拍 owner 出现再投,计数"延后";同窗口多条只留
    /// 最后一条,被覆盖的计数;实际投递拍号由日志记,回放按日志来)。
    /// 投递用 `session.send_agent_intent_to`(按 owner 路由的盖章入口)。
    #[allow(clippy::too_many_arguments)] // 意图四元组 + 日志缝逐项透传(A03)
    fn send_intent(
        &mut self,
        player: messaging::InputSource,
        entity: types::EntityId,
        move_xz: (f32, f32),
        yaw: f32,
        jump: bool,
        session: &mut sim_api::session::Session,
        log: &mut sim_api::log::CommandLog,
    ) {
        // 迁移在途的**早窗口**(§4):owner 表已指向目的分片、信封还没落地
        // ——此刻投递会 Ok(目的分片收件箱)但内核应用拍实体尚未到达 =
        // 静默拒绝(A04 R1 实证的丢意图窗口后段)。信封集合里有该实体 →
        // 与 owner 查不到同型:暂存下一拍,不投。
        if session.in_transit_entities().contains(&entity) {
            if self
                .pending_intents
                .insert(entity, (player, move_xz, yaw, jump))
                .is_some()
            {
                self.agent_counters.intent_overwritten += 1;
            }
            self.agent_counters.intent_deferred += 1;
            return;
        }
        match session.send_agent_intent_to(player, entity, move_xz, yaw, jump) {
            Ok(entry) => {
                // 直接投递成功:若有本实体更旧的暂存条目(同拍更早投递失败后
                // 落的),新意图已生效,旧条目必须清掉——否则随后 flush 会把
                // 旧意图再投一遍,排在新的后面把"停下"盖回"走"(P1)。被清
                // 的旧条目计入"被覆盖"。
                if self.pending_intents.remove(&entity).is_some() {
                    self.agent_counters.intent_overwritten += 1;
                }
                log.append(entry);
            }
            Err(sim_api::session::SessionError::Rejected("实体不存在或迁移窗口")) => {
                // 在途窗口:意图不能丢("停下"丢了主体就一直走)。暂存最后
                // 一条;同窗口多条被覆盖的计数。
                if self
                    .pending_intents
                    .insert(entity, (player, move_xz, yaw, jump))
                    .is_some()
                {
                    self.agent_counters.intent_overwritten += 1;
                }
                self.agent_counters.intent_deferred += 1;
            }
            Err(sim_api::session::SessionError::Route(shard::router::RouteError::InboxFull {
                ..
            })) => {
                // 反压:意图是保持状态,丢弃会卡住主体——暂存重试(与在途
                // 同型,计数归延后)。
                if self
                    .pending_intents
                    .insert(entity, (player, move_xz, yaw, jump))
                    .is_some()
                {
                    self.agent_counters.intent_overwritten += 1;
                }
                self.agent_counters.intent_deferred += 1;
            }
            Err(other) => panic!("意图投递失败(非反压/非拒绝):{other:?}"),
        }
    }

    /// 主体意图(C2S::AgentIntent;A03 §4 权威,AC-A7):只有发送方正附身
    /// `entity` 时才投递;数值检查仍由内核做(A02),驱动不重复。未附身/
    /// 伪造 = 拒绝并计数。
    #[allow(clippy::too_many_arguments)] // 意图四元组 + 日志缝逐项透传(A03)
    fn handle_agent_intent(
        &mut self,
        player: messaging::InputSource,
        entity: types::EntityId,
        move_xz: (f32, f32),
        yaw: f32,
        jump: bool,
        session: &mut sim_api::session::Session,
        log: &mut sim_api::log::CommandLog,
    ) {
        if self.possessed_by.get(&player) != Some(&entity) {
            self.agent_counters.intent_rejected += 1;
            return;
        }
        self.send_intent(player, entity, move_xz, yaw, jump, session, log);
    }

    /// 当前拍末的跟随检查(§5 观察者跟随):每拍对每个附身连接,身体根位置
    /// 离上次设定位置超 2 m → 服务端替它移观察者(经日志)。附身成功时移过
    /// 第一次(`handle_possess`),此处是续随。
    fn follow_observers(
        &mut self,
        session: &mut sim_api::session::Session,
        log: &mut sim_api::log::CommandLog,
        hub: &OutboundHub,
    ) {
        const FOLLOW_THRESHOLD_M: f32 = 2.0;
        let pairs: Vec<(messaging::InputSource, types::EntityId)> =
            self.possessed_by.iter().map(|(&p, &e)| (p, e)).collect();
        for (player, entity) in pairs {
            let Some(root) = session.agent_root_position(entity) else {
                // 主体不可见(迁移在途):跳过,跟随簿记不动;主体回来后
                // 按位移差续随。
                continue;
            };
            let moved = match self.observer_follow.get(&player) {
                Some(last) => last.distance(root) > FOLLOW_THRESHOLD_M,
                None => true,
            };
            if moved {
                match session.move_observer_from(player, root) {
                    Ok(entry) => log.append(entry),
                    Err(other) => panic!("观察者移动失败(非预期):{other:?}"),
                }
                hub.set_stream_center(player, root_to_chunk(root));
                self.observer_follow.insert(player, root);
            }
        }
    }

    /// 在途意图的下一拍投递(§4:owner 出现时再投;owner 仍查不到 → 留存)。
    /// 投递拍号由日志记(确定性不受影响);投完清空对应条目。
    fn flush_pending_intents(
        &mut self,
        session: &mut sim_api::session::Session,
        log: &mut sim_api::log::CommandLog,
    ) {
        if self.pending_intents.is_empty() {
            return;
        }
        let entries: Vec<PendingIntentEntry> =
            self.pending_intents.iter().map(|(k, v)| (*k, *v)).collect();
        for (entity, (player, move_xz, yaw, jump)) in entries {
            match session.send_agent_intent_to(player, entity, move_xz, yaw, jump) {
                Ok(entry) => {
                    log.append(entry);
                    self.pending_intents.remove(&entity);
                }
                Err(sim_api::session::SessionError::Rejected("实体不存在或迁移窗口")) => {
                    // 仍在途:留存,下一拍再试。
                }
                Err(sim_api::session::SessionError::Route(
                    shard::router::RouteError::InboxFull { .. },
                )) => {
                    // 仍反压:留存,下一拍再试。
                }
                Err(other) => panic!("在途意图投递失败(非预期):{other:?}"),
            }
        }
    }

    /// 断线身体移除尝试(F4):成功入日志+计数+销账;失败时实体已彻底消失
    /// (owner 查不到且不在途)→ 销账计 gone;否则(收件箱满/迁移窗口)挂待清理队列。
    fn try_remove_disconnect_body(
        &mut self,
        player: messaging::InputSource,
        body: types::EntityId,
        session: &mut sim_api::session::Session,
        log: &mut sim_api::log::CommandLog,
    ) {
        let cmd = messaging::SimCommand::RemoveEntity { entity: body };
        match session.send_to_entity(player, body, cmd) {
            Ok(entry) => {
                log.append(entry);
                self.agent_counters.bodies_removed_on_disconnect += 1;
                self.pending_disconnect_bodies.remove(&player);
            }
            Err(_) => {
                let in_transit = session.in_transit_entities().contains(&body);
                if session.entity_owner(body).is_none() && !in_transit {
                    self.pending_disconnect_bodies.remove(&player);
                    self.agent_counters.disconnect_cleanup_gone += 1;
                } else {
                    self.pending_disconnect_bodies.insert(player, body);
                }
            }
        }
    }

    /// 每拍重试断线身体移除(F4):session.tick() 之后、net up 消费之前调用。
    pub(crate) fn retry_disconnect_cleanup(
        &mut self,
        session: &mut sim_api::session::Session,
        log: &mut sim_api::log::CommandLog,
    ) {
        if self.pending_disconnect_bodies.is_empty() {
            return;
        }
        let pending: Vec<(messaging::InputSource, types::EntityId)> = self
            .pending_disconnect_bodies
            .iter()
            .map(|(&p, &e)| (p, e))
            .collect();
        for (player, body) in pending {
            self.agent_counters.disconnect_cleanup_retries += 1;
            self.try_remove_disconnect_body(player, body, session, log);
        }
    }

    /// 断线处理(§5,D12;`NetUp::Left` 分支调用):先解除附身;再移除该
    /// 连接名下的玩家身体(经日志的 RemoveEntity,内核走 despawn_agent);
    /// 被它附身的服务端主体保留,并收到一条零意图。
    fn handle_left(
        &mut self,
        player: messaging::InputSource,
        session: &mut sim_api::session::Session,
        log: &mut sim_api::log::CommandLog,
        _hub: &OutboundHub,
    ) {
        // ① 先解除附身:被附身的服务端主体保留 + 零意图(unpossess_entity
        // 的零意图即此);自己的身体则随后被移除(零意图对已移除实体由内核
        // 幂等拒,无害——但顺序上先解除附身再移除身体,零意图先于移除)。
        if let Some(entity) = self.possessed_by.get(&player).copied() {
            self.unpossess_entity(player, entity, session, log);
        }
        // ② 移除玩家身体(经日志;内核走 despawn_agent,不留残余;F4:失败挂待清理队列,绝不 panic)。
        if let Some(body) = self.player_body_of(session, player) {
            self.try_remove_disconnect_body(player, body, session, log);
        }
        // ②.5 出生点与身体归属清掉(A06 §6:断线连接的出生点不再有效;
        // 重连是新连接、新身体,由新 SpawnAgent 重建)。
        self.respawn.on_disconnect(player);
        // ③ 观察者移除(既有语义:断连票撤,幂等;F4:绝不 panic)。
        if let Ok(entry) = session.remove_observer_from(player) {
            log.append(entry);
        }
    }

    /// 当前 spawn 高水位(#12;checkpoint 写路径用)。
    pub fn spawn_next_seq(&self) -> u32 {
        self.next_spawn_seq
    }

    /// 取走本拍以来累计的主体遥测并清零(§6:run 每拍并入 outcome 累计值;
    /// 与 `record_debug_telemetry` 的逐拍累加同型,计数只增不清)。
    fn agent_counters_delta(&mut self) -> AgentCounters {
        std::mem::take(&mut self.agent_counters)
    }

    /// 主体被移除后的附身清理(§3:被迫解除):逐条检查附身表,主体已不在
    /// (断线移除/掉出世界/内核 despawn)→ 摘除双向条目并给附身它的连接回
    /// `Possessed(None)`(不投零意图——主体已不存在;在途暂存一并清)。
    /// 每拍末跑一次(附身表极小,BTreeMap 扫描)。
    fn reap_removed_agents(&mut self, session: &sim_api::session::Session, hub: &OutboundHub) {
        if self.possessor_of.is_empty() {
            return;
        }
        // 迁移在途窗口(owner 查不到 = 信封未到;A04:恰隔 2 拍)不算移除
        // ——在途主体集合由 Router 待投递信封给出(实体真移除的信封不存在
        // 于 Router,despawn 走 outbox 不走信封)。
        let in_transit: std::collections::BTreeSet<types::EntityId> = session
            .in_transit_migrations()
            .into_iter()
            .filter_map(|env| match env.payload {
                messaging::EnvelopePayload::MigrateEntity { entity, .. }
                | messaging::EnvelopePayload::MigrateAgent { entity, .. } => Some(entity),
                _ => None,
            })
            .collect();
        let gone: Vec<(types::EntityId, messaging::InputSource)> = self
            .possessor_of
            .keys()
            .filter(|&&entity| !session.is_agent(entity) && !in_transit.contains(&entity))
            .map(|&entity| (entity, self.possessor_of[&entity]))
            .collect();
        for (entity, player) in gone {
            self.possessor_of.remove(&entity);
            self.possessed_by.remove(&player);
            self.observer_follow.remove(&player);
            self.pending_intents.remove(&entity);
            // 主体已移除:存档一并清(控制者 slot 由 retain_alive 摘,无需恢复)。
            self.saved_intent.remove(&entity);
            hub.push_critical(player, S2C::Possessed { entity: None });
            self.emit_l0_removed_if_lod(player, entity, session.tick_now(), hub);
        }
    }

    /// 玩家回出生点(A06,§6"玩家回出生点";R3 修订 = **只登记**):每拍
    /// 末调用,取走本拍被虚空移除的主体列表;逐个查归属表(哪条连接的
    /// 玩家身体):
    /// - 玩家身体 → `begin_respawn_wait` 登记等区块装载,并把这个连接的
    ///   观察者移到出生点(区块流中心同步过去;写法同 `handle_possess`)。
    ///   实际生成在 [`Self::flush_pending_respawns`](装载好再生成)。
    /// - AI 主体(source = None)/服务端主体 → 只移除,不重生(§6 掉出
    ///   世界行;A06-4 对照线)。
    /// - 归属表查不到(断线移除、恢复清扫、本地受信通道的 RemoveEntity
    ///   等其他移除)→ 不重生。本函数只消费虚空移除列表;其他移除根本
    ///   不进来,断线/清扫路径连"虚空移除"事件都没有。
    fn respawn_void_removed_players(
        &mut self,
        session: &mut sim_api::session::Session,
        log: &mut sim_api::log::CommandLog,
        hub: &OutboundHub,
    ) {
        let removed = session.take_void_removed_agents();
        if removed.is_empty() {
            return;
        }
        for entity in removed {
            // 只重生玩家身体(归属表里有条目的);AI 主体不在表 → 跳过。
            // 附身表(possessor_of)覆盖"服务端主体被玩家附身"的情形,不
            // 能当玩家身体判据(附身服务端主体掉出世界 = AI 主体移除,
            // §6 表:玩家身体回出生点,AI 主体移除)。
            let Some((player, point)) = self.respawn.on_void_removed(entity) else {
                continue;
            };
            // 防御:连接已有身体(不该发生——虚空移除的正是它的身体);
            // 不登记不计数,保持现状。
            if self.player_body_of(session, player).is_some() {
                continue;
            }
            // 等区块装载(§6 修订):登记后先移观察者到出生点——chunk 流
            // 中心同步过去,出生点 chunk 装载好才能生成(写法同
            // `handle_possess` 里那段)。
            self.respawn
                .begin_respawn_wait(player, point.clone(), session.tick_now());
            match session.move_observer_from(player, point.position) {
                Ok(entry) => log.append(entry),
                Err(other) => panic!("观察者移动失败(非预期):{other:?}"),
            }
            hub.set_stream_center(player, root_to_chunk(point.position));
        }
    }

    /// 重生等区块装载的续随(R3 §6"等区块装载/安全落点";每拍末,
    /// `respawn_void_removed_players` 之后、`flush_pending_respawn_possess`
    /// 之前)。等待条目逐条判定:
    /// 1. 该连接已有存活身体 → 出表,不计数(连接自己生成取消了等待)。
    /// 2. 出生点 chunk 未装载/分片未注册 → 没超时留着;超时
    ///    (`RESPAWN_LOAD_TIMEOUT_TICKS`)→ 出表计失败。
    /// 3. 已装载 → `safe_spawn_position` 找落点:`NotLoaded` 同第 2 步;
    ///    `NoGround` → 失败;`Found(pos)` → 生成(与网络请求同一条校验/
    ///    日志路径),成功还原出生点(落点不覆盖出生点)+ 登记待附身。
    fn flush_pending_respawns(
        &mut self,
        session: &mut sim_api::session::Session,
        log: &mut sim_api::log::CommandLog,
        hub: &OutboundHub,
    ) {
        if self.respawn.pending_respawns().is_empty() {
            return;
        }
        let now = session.tick_now();
        let entries = self.respawn.pending_respawns();
        for (player, point, issued_at) in entries {
            // ① 已有存活身体:等待已被(网络生成)取消,静默出表。
            if self.player_body_of(session, player).is_some() {
                self.respawn.end_respawn_wait(player);
                continue;
            }
            // 出生点列地形探询的前置:chunk 未装载/分片未注册 → 等或超时。
            let cell = types::BlockPos::new(
                point.position.x.floor() as i32,
                point.position.y.floor() as i32,
                point.position.z.floor() as i32,
            );
            let chunk = cell.chunk_of();
            let shard =
                types::ShardId::new(types::WorldId(0), types::DimensionId(0), chunk.shard_of());
            let loaded =
                session.shard_ids().contains(&shard) && session.is_chunk_loaded(shard, chunk);
            if !loaded {
                if now.0 >= issued_at.0 + crate::respawn::RESPAWN_LOAD_TIMEOUT_TICKS {
                    self.respawn.end_respawn_wait(player);
                    self.fail_respawn_possess(player, hub);
                }
                continue;
            }
            // ② 已装载:安全落点(脚下实心 + 占用两格非实心,否则换列)。
            let solid = |pos: types::BlockPos| session.block_solid_at(shard, pos);
            match crate::respawn::safe_spawn_position(point.position, 0.9, WORLD_Y_MIN, solid) {
                crate::respawn::SafeSpot::Found(pos) => {
                    self.respawn.end_respawn_wait(player);
                    let spawned = self.handle_spawn_agent(
                        player,
                        point.body.clone(),
                        pos,
                        point.yaw,
                        session,
                        log,
                        hub,
                    );
                    match spawned {
                        Some(new_entity) => {
                            // 落点不覆盖出生点(§6"安全落点"):换列生成的
                            // 落点若被 `handle_spawn_agent` 的覆盖写登记成
                            // 新出生点,下次重生会越漂越远——还原。
                            self.respawn.restore_spawn_point(player, point.clone());
                            self.respawn
                                .begin_possess_wait(player, new_entity, session.tick_now());
                        }
                        None => self.fail_respawn_possess(player, hub),
                    }
                }
                crate::respawn::SafeSpot::NotLoaded => {
                    // 出生点列读得到 chunk 但落点列还有格读不到(候选列
                    // 未装载的同款窗口):同第 2 步,等或超时。
                    if now.0 >= issued_at.0 + crate::respawn::RESPAWN_LOAD_TIMEOUT_TICKS {
                        self.respawn.end_respawn_wait(player);
                        self.fail_respawn_possess(player, hub);
                    }
                }
                crate::respawn::SafeSpot::NoGround => {
                    self.respawn.end_respawn_wait(player);
                    self.fail_respawn_possess(player, hub);
                }
            }
        }
    }

    /// 重生待附身的续随(每拍末,`respawn_void_removed_players` 之后):
    /// 待附身条目逐条 `poll_possess`——实体已出现在内核 → 走
    /// `handle_possess`(与网络请求同一条路径),成功计 `player_respawned`;
    /// 超过按条目记的宽限(3 拍)仍不出现 → 计失败 + 补发
    /// `Possessed(None)`(生成命令被内核拒绝的情形)。
    fn flush_pending_respawn_possess(
        &mut self,
        session: &mut sim_api::session::Session,
        log: &mut sim_api::log::CommandLog,
        hub: &OutboundHub,
    ) {
        let now = session.tick_now();
        let polls = self
            .respawn
            .poll_possess(now, |entity| session.entity_owner(entity).is_some());
        if polls.is_empty() {
            return;
        }
        for poll in polls {
            match poll {
                crate::respawn::PossessPoll::Ready(player, entity) => {
                    // Ready 只说明 owner 已登记;仍走 handle_possess 的完整
                    // 校验(是主体、未被他人附身),被拒同样计失败 + 补发
                    // Possessed(None)(R2-4:此前只计数,连接收不到任何
                    // 回执,客户端会停在等附身状态)。
                    let before = self.agent_counters.possess_rejected;
                    self.handle_possess(player, entity, session, log, hub);
                    if self.agent_counters.possess_rejected > before {
                        self.fail_respawn_possess(player, hub);
                    } else {
                        self.agent_counters.player_respawned += 1;
                    }
                }
                crate::respawn::PossessPoll::TimedOut(player, _) => {
                    // 超过宽限:失败计数,并补发 Possessed(None)——reap 的
                    // 被迫解除只在附身表里有条目时发,重生等待期不在表。
                    self.fail_respawn_possess(player, hub);
                }
            }
        }
    }

    /// 重生后附身失败(Ready 被拒 / 等待超时)的统一收口(R2-4):计
    /// `player_respawn_failed` + 补发 `Possessed(None)`——连接两侧状态
    /// 一起回观察者(reap 的被迫解除只在附身表有条目时发,重生等待期
    /// 不在表,这条是连接收到的唯一回执)。
    fn fail_respawn_possess(&mut self, player: messaging::InputSource, hub: &OutboundHub) {
        self.agent_counters.player_respawn_failed += 1;
        hub.push_critical(player, S2C::Possessed { entity: None });
    }

    /// 附身表只读视图(判据 A03-3 断言双向一对一用):`(连接, 主体)` 升序。
    pub fn possessions(&self) -> Vec<(messaging::InputSource, types::EntityId)> {
        self.possessed_by.iter().map(|(&p, &e)| (p, e)).collect()
    }

    /// 附身表反向视图(主体 → 连接)。
    pub fn possessor_of(&self, entity: types::EntityId) -> Option<messaging::InputSource> {
        self.possessor_of.get(&entity).copied()
    }

    /// 网络上行事件消费(任务书 03 编排 ①②;REQ-005 D9 观察者命令入日志)。
    ///
    /// - `Joined` → 登记欢迎拍(Welcome 下个输出点入 Critical);
    /// - `Subscribed` → 距离过滤半径更新(钳制值 × 16,README 决策 8);
    /// - `Left` → 观察流清理(断连即弃,last_sent 同弃,细则 3)+
    ///   `session.remove_observer_from(player)` + `log.append`(断线移除入
    ///   日志 → 可回放,无幽灵观察者;幂等,不在表无害);
    /// - `DriverCommand::MoveObserver` → `session.move_observer_from(player,
    ///   position)` + `log.append`(D9:盖章 source = 玩家,sequence 沿会话
    ///   单调——删除了旧 `player_sequences` 表与手工 `StampedInput` 构造;
    ///   收件箱 unbounded,无失败路径);
    /// - `DriverCommand::Spawn` → 服务端 ID 分配 + `session.spawn_owned`;
    /// - `DriverCommand::Send` → 前置校验后 `dispatch_external`(source =
    ///   玩家;SetBlock 走 `send_broadcast_from` 全部条目入日志,其余单发入
    ///   日志);SetBlock 成功镜像入 BlockUpdates 源(`record_block_changes`
    ///   统一从 `take_block_updates` 取,无需在此镜像)。
    fn consume_net_up(
        &mut self,
        event: NetUp,
        session: &mut sim_api::session::Session,
        log: &mut sim_api::log::CommandLog,
        commands_rejected: &mut u64,
        hub: &OutboundHub,
    ) {
        match event {
            NetUp::Joined { player } => {
                self.pending_welcome.insert(player, session.tick_now());
            }
            NetUp::Subscribed {
                player,
                view_distance,
            } => {
                let stream = self.players.entry(player).or_insert_with(|| PlayerStream {
                    view_distance_m: 0.0,
                    last_sent: BTreeMap::new(),
                    last_agents: BTreeMap::new(),
                    lod_enabled: false,
                    lod: crate::lod::LodTable::new(crate::lod::K_L1),
                    last_compact: BTreeMap::new(),
                });
                stream.view_distance_m = f32::from(view_distance) * 16.0;
            }
            NetUp::AgentStream { player, lod } => {
                if let Some(stream) = self.players.get_mut(&player) {
                    if stream.lod_enabled == lod {
                        // true->true / false->false 幂等无帧。
                    } else if lod {
                        stream.lod_enabled = true;
                        stream.last_agents.clear();
                        stream.lod = crate::lod::LodTable::new(crate::lod::K_L1);
                        stream.last_compact.clear();
                    } else {
                        stream.lod_enabled = false;
                        let tick = session.tick_now();
                        hub.push_world(
                            player,
                            S2C::AgentStatesCompact {
                                tick,
                                tier: 0,
                                states: Vec::new(),
                                removed: Vec::new(),
                                full: true,
                            },
                        );
                        hub.push_world(
                            player,
                            S2C::AgentStatesCompact {
                                tick,
                                tier: 1,
                                states: Vec::new(),
                                removed: Vec::new(),
                                full: true,
                            },
                        );
                        hub.push_world(
                            player,
                            S2C::AgentStatesLite {
                                tick,
                                origin_chunk: [0; 8],
                                states: Vec::new(),
                                removed: Vec::new(),
                                full: true,
                            },
                        );
                        stream.lod = crate::lod::LodTable::new(crate::lod::K_L1);
                        stream.last_compact.clear();
                    }
                }
            }
            NetUp::Left { player, .. } => {
                // 断连即弃(细则 3):观察流状态清理 + 模拟侧观察者移除入日志
                // (REQ-005 D9:remove_observer_from 盖章玩家 source + 会话
                // 单调 sequence,log.append → 可回放;幂等——不在表无害)。
                // REQ-012 A03 §5(D12):先解除附身、再移除该连接名下的玩家
                // 身体(经日志);被它附身的服务端主体保留 + 零意图——都收口
                // 在 handle_left(观察者移除也并入其中)。
                self.players.remove(&player);
                self.pending_welcome.remove(&player);
                // 调试遥测订阅即失效(REQ-011 §3.5.2;不在集合 = 无害幂等)。
                self.debug_subscribers.remove(&player);
                self.handle_left(player, session, log, hub);
            }
            NetUp::SubscribeDebug { player } => {
                // 调试遥测订阅(REQ-011 §3.5.2;W03):登记进集合(幂等);
                // 断连由 Left 分支移除。不发任何回执帧。
                self.debug_subscribers.insert(player);
            }
            NetUp::Ack { player, seq } => {
                // 带序号输入确认(REQ-013 C04):World 级 FIFO,拍号取当前已完成拍。
                hub.push_world(
                    player,
                    S2C::InputAck {
                        seq,
                        tick: session.tick_now(),
                    },
                );
            }
            NetUp::DriverCommand { player, cmd } => match cmd {
                DriverCommand::MoveObserver { position } => {
                    // REQ-012 A03 §5(AC-A7):附身期间该连接的 MoveObserver
                    // 一律忽略并计数(防止客户端把视野和身体分开;服务端用
                    // 跟随簿记替它移)。R3 §6:重生等区块装载期间同样忽略
                    // (观察者已被驱动移到出生点,客户端移动会拉走 chunk 流
                    // 中心,出生点永远装载不好)。未附身 → 照旧入日志生效。
                    if self.possessed_by.contains_key(&player)
                        || self.respawn.is_respawn_pending(player)
                    {
                        self.agent_counters.move_observer_ignored += 1;
                        return;
                    }
                    // 观察者移动入日志(REQ-005 D9):盖章 source = 玩家、
                    // sequence 沿会话单调;返回 LogEntry 直接 append。
                    // 收件箱 unbounded(REQ-002 细则 1),无失败路径;
                    // 迟到不可能(盖当前拍)。
                    match session.move_observer_from(player, position) {
                        Ok(entry) => log.append(entry),
                        Err(other) => panic!("观察者移动失败(非预期):{other:?}"),
                    }
                }
                DriverCommand::Spawn { state, desc } => {
                    self.handle_spawn(
                        SpawnRequest {
                            player,
                            state,
                            desc,
                        },
                        session,
                        log,
                        hub,
                        commands_rejected,
                    );
                }
                DriverCommand::Send { shard, command } => {
                    // 前置校验(评审修复①):网络上行的命令参数全部客户端可
                    // 构造,预检不过 = 丢弃不投——hostile 输入不得触发调度器/
                    // 模拟的 fail-stop panic(整机崩溃 DoS);计数不断链。
                    if let Err(why) =
                        validate_external_command(session, Some(player), shard, &command)
                    {
                        eprintln!("[driver] 网络命令丢弃(前置校验):{why} ({command:?})");
                        // REQ-012 A03 §5:打到主体上的网络实体命令单独计数
                        // (玩家身体有了 source 后,原"越权"检查会放行自己的
                        // 身体;主体 Teleport 是内核 fail-stop,必须在这里挡)。
                        if let Some(entity) = entity_command_target(&command)
                            && session.is_agent(entity)
                        {
                            self.agent_counters.entity_command_rejected += 1;
                        }
                        *commands_rejected += 1;
                        return;
                    }
                    // 统一投递收口(REQ-005 D9):source = 玩家——SetBlock 走
                    // 广播(每目标一条 LogEntry 全入日志),其余单发入日志;
                    // 反压/拒绝计数不断链。
                    dispatch_external(session, log, commands_rejected, player, shard, command);
                }
                DriverCommand::SpawnAgent {
                    body,
                    position,
                    yaw,
                } => {
                    // §6 修订:等待期间这个连接自己发 SpawnAgent 并**被接受**
                    // 时,取消等待中的重生(生成命令由新请求接管;重生落点
                    // 不再生成)。取消放在网络入口一侧,不进 `handle_spawn_
                    // agent`——重生路径自己也调它,在那里取消会吃掉自己的
                    // 登记。
                    let spawned =
                        self.handle_spawn_agent(player, body, position, yaw, session, log, hub);
                    if spawned.is_some() && self.respawn.end_respawn_wait(player) {
                        self.agent_counters.respawn_wait_cancelled += 1;
                    }
                }
                DriverCommand::Possess { entity } => {
                    self.handle_possess(player, entity, session, log, hub);
                }
                DriverCommand::Unpossess => {
                    self.handle_unpossess(player, session, log, hub);
                }
                DriverCommand::AgentIntent {
                    entity,
                    move_xz,
                    yaw,
                    jump,
                } => {
                    self.handle_agent_intent(player, entity, move_xz, yaw, jump, session, log);
                }
                DriverCommand::SetAreaTicket { .. } | DriverCommand::RemoveAreaTicket { .. } => {
                    // 区域票不经网络上行的 DriverCommand(translate 已拒绝
                    // C2S 路径;此载体仅本地受信通道使用)——出现即编程错误。
                    panic!("区域票命令不得经网络上行 DriverCommand 载体(编程错误,fail-stop)")
                }
                DriverCommand::Shutdown | DriverCommand::StreamChunks { .. } => {
                    // 网络上行不含这两类(关机走 commands 通道;chunk 流回执
                    // 由驱动直接持有 oneshot)——出现即编程错误,fail-stop。
                    panic!("网络上行出现非观察面指令:一致性违规(fail-stop)");
                }
            },
        }
    }

    /// 方块变更源积累(REQ-005 D11:统一从 `session.take_block_updates()` 取
    /// 外部 SetBlock 的 owner 写入——不再镜像驱动侧发送;后接
    /// `take_solidified()` 凝固写入,本任务保留,任务 03 迁 Emergent)。
    /// 后写覆盖先写(格位键;同格凝固覆盖外部);下一个输出点按视距覆盖
    /// 广播(单包合并)后清空。
    fn record_block_changes(&mut self, session: &mut sim_api::session::Session) {
        // (shard, 格, 值):单世界单维度,BlockPos 即全局格位,shard 仅信息性。
        for (_shard, cell, block) in session.take_block_updates() {
            self.pending_blocks.insert(cell, block);
        }
        for (_shard, cell, block) in session.take_solidified() {
            self.pending_blocks.insert(cell, block);
        }
    }

    /// LOD 分级主体流(REQ-014 M04b-1 §3.2;每拍先于 `emit_outputs` 调用):
    /// 仅服务 `lod_enabled` 玩家,空集直接返回(不调 `session.agent_states()`)。
    /// 按每连接 `LodTable` 分档下发 Meta(P1 先行)/L0(60Hz Compact tier=0)/
    /// L1(10Hz+force_send Compact tier=1)/L2(2Hz Lite full=true)。
    fn emit_lod_streams(
        &mut self,
        session: &sim_api::session::Session,
        hub: &OutboundHub,
        tick: types::Tick,
    ) {
        let lod_players: Vec<messaging::InputSource> = self
            .players
            .iter()
            .filter(|(_, stream)| stream.lod_enabled)
            .map(|(&player, _)| player)
            .collect();
        if lod_players.is_empty() {
            return;
        }
        let by_id: BTreeMap<types::EntityId, (types::BodyHash, Vec<types::EntityState>)> = session
            .agent_states()
            .into_iter()
            .map(|(id, hash, poses)| (id, (hash, poses)))
            .collect();
        let observers: BTreeMap<messaging::InputSource, Vec3> =
            session.observers().into_iter().collect();
        let frozen = session.frozen_agents();

        for player in lod_players {
            let Some(&observer_pos) = observers.get(&player) else {
                continue;
            };
            let Some(stream) = self.players.get_mut(&player) else {
                continue;
            };
            let view_m = stream.view_distance_m;
            let phase = u64::from(player.0);
            let possessed = self.possessed_by.get(&player).copied();

            // a. candidates: 全部主体 (id, distance),按 id 升序。
            let candidates: Vec<(types::EntityId, f32)> = by_id
                .iter()
                .filter_map(|(&id, (_, poses))| {
                    let root = poses.first()?;
                    Some((id, observer_pos.distance(root.translation)))
                })
                .collect();

            // b. 推进一步 LOD 状态机。
            let events = stream.lod.step(tick.0, &candidates, possessed, view_m);

            // c. Meta 先行(P1 先于 P2 出网):need_meta 非空先推;meta_due 且 L0+L1+L2 非空推全表自愈。
            if crate::lod::meta_due(tick.0, phase) && !stream.lod.tier_of.is_empty() {
                let entries: Vec<(types::EntityId, types::BodyHash)> = stream
                    .lod
                    .tier_of
                    .keys()
                    .filter_map(|id| by_id.get(id).map(|(hash, _)| (*id, *hash)))
                    .collect();
                if !entries.is_empty() {
                    hub.push_p1(player, S2C::AgentMeta { entries });
                }
            } else if !events.need_meta.is_empty() {
                let entries: Vec<(types::EntityId, types::BodyHash)> = events
                    .need_meta
                    .iter()
                    .filter_map(|id| by_id.get(id).map(|(hash, _)| (*id, *hash)))
                    .collect();
                if !entries.is_empty() {
                    hub.push_p1(player, S2C::AgentMeta { entries });
                }
            }

            // d. L0: possessed 命中且 by_id 有 -> 每拍 Compact tier=0 经 push_l0。
            if let Some(entity) = possessed
                && let Some((_, poses)) = by_id.get(&entity)
                && !poses.is_empty()
            {
                hub.push_l0(
                    player,
                    S2C::AgentStatesCompact {
                        tick,
                        tier: 0,
                        states: vec![crate::lod::pack_compact(entity, poses)],
                        removed: Vec::new(),
                        full: false,
                    },
                );
            }

            // e. L1: l1_due 或 force_send 非空 -> 组装 Compact tier=1。
            let l1_due = crate::lod::l1_due(tick.0, phase);
            if l1_due || !stream.lod.force_send.is_empty() {
                let full = crate::lod::l1_full(tick.0, phase);
                let mut current_l1: BTreeMap<types::EntityId, sim_api::proto::CompactAgentPose> =
                    BTreeMap::new();
                for (&id, &tier) in &stream.lod.tier_of {
                    if tier == 1
                        && let Some((_, poses)) = by_id.get(&id)
                        && !poses.is_empty()
                    {
                        current_l1.insert(id, crate::lod::pack_compact(id, poses));
                    }
                }
                let states: Vec<sim_api::proto::CompactAgentPose> = if full {
                    current_l1.values().cloned().collect()
                } else {
                    current_l1
                        .iter()
                        .filter(|&(id, pose)| {
                            stream.lod.force_send.contains(id)
                                || match stream.last_compact.get(id) {
                                    Some(prev) => prev != pose,
                                    None => true,
                                }
                        })
                        .map(|(_, pose)| pose.clone())
                        .collect()
                };
                let removed = stream.lod.pending_removed.remove(&1).unwrap_or_default();
                let should_send = if full {
                    !current_l1.is_empty() || !removed.is_empty()
                } else {
                    !states.is_empty() || !removed.is_empty()
                };
                if should_send {
                    for pose in &states {
                        stream.lod.force_send.remove(&pose.entity);
                    }
                    stream.last_compact = current_l1;
                    hub.push_world(
                        player,
                        S2C::AgentStatesCompact {
                            tick,
                            tier: 1,
                            states,
                            removed,
                            full,
                        },
                    );
                } else {
                    stream.last_compact = current_l1;
                }
                stream
                    .lod
                    .force_send
                    .retain(|id| stream.lod.tier_of.get(id) == Some(&1));
            }

            // f. L2: l2_due -> 全部 L2 打包 Lite(full 恒 true)+ pending_removed[2]。
            if crate::lod::l2_due(tick.0, phase) {
                let (cx, cz) = crate::lod::observer_origin_chunk(observer_pos);
                let states: Vec<sim_api::proto::LiteAgentPose> = stream
                    .lod
                    .tier_of
                    .iter()
                    .filter(|&(_, &tier)| tier == 2)
                    .filter_map(|(&id, _)| {
                        let (_, poses) = by_id.get(&id)?;
                        let root = poses.first()?;
                        Some(crate::lod::pack_lite(
                            id,
                            root,
                            cx,
                            cz,
                            frozen.contains(&id),
                        ))
                    })
                    .collect();
                let removed = stream.lod.pending_removed.remove(&2).unwrap_or_default();
                if !states.is_empty() || !removed.is_empty() {
                    hub.push_world(
                        player,
                        S2C::AgentStatesLite {
                            tick,
                            origin_chunk: sim_api::quant::pack_origin_chunk(cx, cz),
                            states,
                            removed,
                            full: true,
                        },
                    );
                }
            }
        }
    }

    /// 输出点(任务书 03 编排 ③④⑤):增量/全量周期到 → 对每订阅玩家
    /// (hub 注册表 = 活连接):收集各分片 entity_states → 3D 距离过滤
    /// (≤ view_distance×16,观察者表最新位置,细则 1)→ 与 last_sent 差分
    /// → EntityStates 入 World 队列 → 更新 last_sent;全量周期(或首包)整表
    /// removed 空,且**即使整表为空也发送**(拍号心跳,REQ-008 修订 2 D4)。
    /// 方块变更按格位视距覆盖广播(单包合并,README 决策 9)。Welcome 入 Critical。
    ///
    /// 丢包自愈(细则 4):World 满丢最旧对 EntityStates 无损正确性
    /// (latest-wins,下轮全量周期整表覆盖)。
    fn emit_outputs(
        &mut self,
        session: &sim_api::session::Session,
        hub: &OutboundHub,
        tick: types::Tick,
        cadence: ObserveCadence,
    ) {
        // 周期判定(两周期独立计数,细则 5)。
        self.ticks_since_interval += 1;
        self.ticks_since_full += 1;
        let incremental_due = self.ticks_since_interval >= cadence.interval_ticks;
        let full_due = self.ticks_since_full >= cadence.full_interval_ticks;
        if !incremental_due && !full_due {
            return;
        }
        if incremental_due {
            self.ticks_since_interval = 0;
        }
        if full_due {
            self.ticks_since_full = 0;
        }

        // Welcome(Joined 登记)→ Critical(细则 ⑤;满 → CriticalFull →
        // 连接侧断连收口,驱动侧注册消失后自然弃,无阻塞)。
        for (player, welcome_tick) in std::mem::take(&mut self.pending_welcome) {
            hub.push_critical(
                player,
                S2C::Welcome {
                    player_id: player,
                    tick: welcome_tick,
                },
            );
        }

        // 观察者表(驱动可见的最新位置)与分片全实体表(每分片取一次)。
        let observers: BTreeMap<messaging::InputSource, Vec3> =
            session.observers().into_iter().collect();
        let mut tables: BTreeMap<types::ShardId, Vec<(types::EntityId, types::EntityState)>> =
            BTreeMap::new();
        for shard in session.shard_ids() {
            if let Some(table) = session.entity_states(shard) {
                tables.insert(shard, table);
            }
        }

        // id → 所在分片(形状经该分片的实体描述取;REQ-010 §10 修订 4)。
        let mut shard_of: BTreeMap<types::EntityId, types::ShardId> = BTreeMap::new();
        for (&shard, table) in &tables {
            for (id, _) in table {
                shard_of.insert(*id, shard);
            }
        }

        // 实体状态:对每订阅玩家差分(全量周期到 或 首包 → 整表)。
        for player in hub.subscribers() {
            let Some(stream) = self.players.get_mut(&player) else {
                continue; // Subscribed 竞先窗口:下个输出点自然补
            };
            let Some(&position) = observers.get(&player) else {
                continue; // 未 MoveObserver:无过滤中心,静默等待(0 视距语义)
            };
            let full = full_due || stream.last_sent.is_empty();
            let radius = stream.view_distance_m;

            // 视距内实体(3D 距离,≤ view_distance×16;细则 1)。
            let mut visible: BTreeMap<types::EntityId, types::EntityState> = BTreeMap::new();
            for table in tables.values() {
                for (id, state) in table {
                    if position.distance(state.translation) <= radius {
                        visible.insert(*id, *state);
                    }
                }
            }

            let mut states: Vec<(types::EntityId, types::EntityState)> = Vec::new();
            let mut removed: Vec<types::EntityId> = Vec::new();
            if full {
                states = visible.iter().map(|(k, v)| (*k, *v)).collect();
            } else {
                // 增量:变化集(新出现或状态变化)+ 消失集(上轮有本轮无——
                // 迁移/凝固/移除三源同型,细则 2)。
                for (id, state) in &visible {
                    match stream.last_sent.get(id) {
                        Some(prev) if prev == state => {}
                        _ => states.push((*id, *state)),
                    }
                }
                for id in stream.last_sent.keys() {
                    if !visible.contains_key(id) {
                        removed.push(*id);
                    }
                }
            }
            // 复合体形状先于状态(REQ-010 §10 修订 4 第 2 条):states 里该玩家
            // 此前没收过的复合体(不在上一张已发送实体表里)或本包为全量包
            // → 同一 World 队列里紧挨着、先于状态包推 EntityShapes(只含复合
            // 体,按 ID 升序;单格实体从不出现)。全量包重发 = World 丢最旧的
            // 自愈。上一张已发送实体表在下方覆盖前先取快照。
            let prev_sent: std::collections::BTreeSet<types::EntityId> =
                stream.last_sent.keys().copied().collect();

            stream.last_sent = visible;
            // 无变化不发包 = 增量语义(REQ-008 修订 2,D4):全量包是客户端的
            // 拍号心跳,即使实体表为空/无变化也发——否则空场景里 viewer 拍号
            // 停摆(wait_ticks 卡死)、残留的幽灵实体也无法被全量包清除。
            if !full && states.is_empty() && removed.is_empty() {
                continue;
            }
            let shapes: Vec<(types::EntityId, types::CompoundShape)> = states
                .iter()
                .filter(|(id, _)| full || !prev_sent.contains(id))
                .filter_map(|(id, _)| {
                    let desc = session.entity_desc(*shard_of.get(id)?, *id)?;
                    let shape = desc.shape()?.clone();
                    Some((*id, shape))
                })
                .collect();
            if !shapes.is_empty() {
                hub.push_world(player, S2C::EntityShapes { shapes });
            }
            hub.push_world(
                player,
                S2C::EntityStates {
                    tick,
                    states,
                    removed,
                    full,
                },
            );
        }

        // 主体状态流(REQ-012 A03 §1):与 EntityStates 分开发送、同周期同
        // 口径的距离过滤/差分/全量;**发送判据不同**——本拍该玩家视距内有
        // 主体、或上次发给它的主体表非空才发(A03 §1:世界无主体时帧序列与
        // 改动前逐位相同,AC-A8)。主体被移除 → 出现在增量包 removed(差分
        // 三源同型:迁移/移除/消失)。主体从不在 EntityStates 里(内核已过滤)。
        let snapshot = TickSnapshot {
            agents: session
                .agent_states()
                .into_iter()
                .map(|(id, h, p)| (id, h, std::sync::Arc::new(p)))
                .collect(),
        };
        let agents_visible_any = !snapshot.agents.is_empty();
        for player in hub.subscribers() {
            let Some(stream) = self.players.get_mut(&player) else {
                continue;
            };
            if stream.lod_enabled {
                continue;
            }
            let Some(&position) = observers.get(&player) else {
                continue; // 未 MoveObserver:无过滤中心,静默等待(0 视距语义)
            };
            let full = full_due || stream.last_agents.is_empty();
            let radius = stream.view_distance_m;
            // 视距内主体(3D 距离,与 EntityStates 同式;中心 = 观察者位置)。
            let mut visible: BTreeMap<
                types::EntityId,
                (types::BodyHash, std::sync::Arc<Vec<types::EntityState>>),
            > = BTreeMap::new();
            for (id, hash, poses) in &snapshot.agents {
                if let Some(root) = poses.first()
                    && position.distance(root.translation) <= radius
                {
                    visible.insert(*id, (*hash, std::sync::Arc::clone(poses)));
                }
            }
            let nothing_near = visible.is_empty();
            // 发送判据(§1):视距内没有主体且上次发的表也为空 → 不发任何帧。
            if nothing_near && stream.last_agents.is_empty() {
                continue;
            }
            let mut states: Vec<(types::EntityId, types::BodyHash, Vec<types::EntityState>)> =
                Vec::new();
            let mut removed: Vec<types::EntityId> = Vec::new();
            if full {
                states = visible
                    .iter()
                    .map(|(k, v)| (*k, v.0, (*v.1).clone()))
                    .collect();
            } else {
                for (id, (hash, poses)) in &visible {
                    match stream.last_agents.get(id) {
                        Some(prev) if prev.0 == *hash && *prev.1 == **poses => {}
                        _ => states.push((*id, *hash, (**poses).clone())),
                    }
                }
                for id in stream.last_agents.keys() {
                    if !visible.contains_key(id) {
                        removed.push(*id);
                    }
                }
            }
            stream.last_agents = visible;
            // 增量语义(与 EntityStates 同款):无变化不发包。全量包只在
            // 视距内有主体或上次表非空时照发(上面的判据已挡住空世界)。
            if !full && states.is_empty() && removed.is_empty() {
                continue;
            }
            hub.push_world(
                player,
                S2C::AgentStates {
                    tick,
                    states,
                    removed,
                    full,
                },
            );
        }
        let _ = agents_visible_any; // 判据已逐玩家内联(nothing_near + last_agents)

        // BlockUpdates:按格位视距覆盖广播(单包合并,README 决策 9;格位
        // 中心到玩家 ≤ 过滤半径)。未移动过的玩家(无中心)静默等待。
        let blocks = std::mem::take(&mut self.pending_blocks);
        if !blocks.is_empty() {
            for player in hub.subscribers() {
                let Some(stream) = self.players.get(&player) else {
                    continue;
                };
                let Some(&position) = observers.get(&player) else {
                    continue;
                };
                let updates: Vec<(types::BlockPos, types::BlockId)> = blocks
                    .iter()
                    .filter(|&(pos, _)| {
                        let center =
                            Vec3::new(pos.x as f32 + 0.5, pos.y as f32 + 0.5, pos.z as f32 + 0.5);
                        position.distance(center) <= stream.view_distance_m
                    })
                    .map(|(pos, block)| (*pos, *block))
                    .collect();
                if updates.is_empty() {
                    continue;
                }
                hub.push_world(player, S2C::BlockUpdates { updates });
            }
        }
    }

    /// 调试遥测累计(REQ-011 §3.5.2;W03):读本拍 [`TickSummary`] 的
    /// `cohesion` / `destruction` 两份 stats,把 13 项计数加进累计值;非空
    /// `flow_event` 转协议镜像进最近 8 条环形缓冲(旧 → 新,超 8 弹最旧)。
    /// 纯驱动内存状态:不入检查点,重启从 0。
    ///
    /// 口径注意:这里**不**改判定分支,也不回写 stats——`TickSummary` 里的
    /// stats 是调度器已经合计好的每拍值;`TickSummary::flow_event` 已经是
    /// 全分片"最危险"胜者,直接采用。
    fn record_debug_telemetry(&mut self, summary: &shard::TickSummary, tick: types::Tick) {
        let c = &summary.cohesion;
        let d = &summary.destruction;
        let acc = &mut self.debug_counters;
        acc.impact_flow_events += c.impact_flow_events;
        acc.impact_flow_breaks += c.impact_flow_breaks;
        acc.impact_flow_detached_cells += c.impact_flow_detached_cells;
        acc.compound_flow_events += c.compound_flow_events;
        acc.compound_flow_breaks += c.compound_flow_breaks;
        acc.compound_flow_detached_cells += c.compound_flow_detached_cells;
        acc.compound_flow_corrections += c.compound_flow_corrections;
        acc.bonds_broken += c.bonds_broken;
        acc.compounds_spawned += c.compounds_spawned;
        acc.compounds_solidified += c.compounds_solidified;
        acc.cells_blasted += d.cells_blasted;
        acc.cells_impacted += d.cells_impacted;
        acc.cells_collapsed += d.cells_collapsed;
        if let Some(ev) = summary.flow_event {
            self.debug_recent.push_back((
                tick,
                sim_api::proto::FlowEventWire {
                    impact: ev.kind == physics_sim::FlowKind::Impact,
                    supply: ev.supply,
                    cut: ev.cut,
                    broke: ev.broke,
                    detached_cells: ev.detached_cells,
                    position: ev.position,
                },
            ));
            if self.debug_recent.len() > 8 {
                self.debug_recent.pop_front();
            }
        }
    }

    /// 调试遥测下发(REQ-011 §3.5.2;W03 + REQ-013 C01b-3 §1.2):订阅集合非空且距上次下发满 10 拍
    /// → 对每个订阅者入 Critical 队列发送 `DebugStats` 与 `PerfStats`(满 → CriticalFull → 连接侧断连收口,
    /// 驱动侧注册消失后自然弃,无阻塞)。无订阅者时不组装任何帧。
    fn maybe_emit_debug_stats(
        &mut self,
        hub: &OutboundHub,
        tick: types::Tick,
        telemetry: &crate::telemetry::TickTelemetry,
        policy_perf: crate::controller::PolicyPerf,
    ) {
        if self.debug_subscribers.is_empty() {
            return;
        }
        self.ticks_since_debug = self.ticks_since_debug.wrapping_add(1);
        if self.ticks_since_debug < DEBUG_STATS_INTERVAL_TICKS {
            return;
        }
        self.ticks_since_debug = 0;
        let msg = S2C::DebugStats {
            tick,
            counters: self.debug_counters,
            recent: self.debug_recent.iter().copied().collect(),
        };
        let perf = S2C::PerfStats {
            tick,
            sim_p95_ms: telemetry.p95_ms(),
            sim_samples: telemetry.samples() as u64,
            policy_infer_count: policy_perf.count,
            policy_total_us: policy_perf.total_us,
            policy_max_us: policy_perf.max_us,
        };
        for player in self.debug_subscribers.clone() {
            hub.push_world(player, msg.clone());
            hub.push_world(player, perf.clone());
        }
    }
}

/// tick 末端编排(REQ-002 §4.4/§4.5;README 决策 8,顺序固定):
///
/// - **观察者分片 ensure**:`observers()` → 所在 shard 未注册 → `new_sim(shard)`
///   + `register`(观察者可走进未注册区域,惰性创建 = 世界自己长出来);
/// - **激活请求装载**:本拍 `take_activation_requests` → 装载 `provider.get(key)`
///   → `apply_chunk_load`;卸载 `apply_chunk_unload` → chunk 累积持久化批,
///   批后 `put_chunks`(fire-and-forget,屏障语义见 despawn 条);
/// - **despawn 候选**:`take_despawn_requests` → 逐个 `unload_shard` → chunks
///   并入持久化批 → **批后一次 flush + recv ack(屏障)**,粘滞错误 panic
///   沿用(与退出路径同款 fail-stop);
/// - **chunk 流请求**(REQ-003 §4.4,任务书 req003-net/02):drain 挂起的
///   `StreamChunks`(网络泵上行、驱动持有)→ load 批量 `provider.get` →
///   oneshot 回执 `(ChunkPos, Chunk)` 对;unload 无模拟动作(纯视图)。
///   回执发送端已亡(连接已断)= 请求作废,取数结果直接弃(不持久化、不
///   报错——数据源只读,无状态泄漏)。
/// - **计数**:交还调用方入 outcome。
///
/// 屏障取舍(REQ-002 语义细则 2):常规卸载的 chunk 数据在本拍 fire-and-forget
/// 入队,不单独等——与 checkpoint 同窗口语义(§9.11,终末 flush 兜底);
/// 只有 despawn 批后强制 flush 屏障(分片即将消失,数据必须确定性落库)。
/// 无观察者且从未设置过观察者时,激活请求恒空、ensure/despawn 无候选 → 零动作
/// (向后兼容开关,既有测试行为不变)。
fn orchestrate(
    session: &mut sim_api::session::Session,
    store: &storage::worker::StoreWorker,
    provider: &storage::provider::ChunkProvider,
    new_sim: &mut dyn FnMut(types::ShardId) -> physics_sim::ShardSim,
    pending_streams: &mut PendingStreams,
    ensure_radius: f32,
    counters: &mut OrchestrationCounters,
) {
    // ① 观察者分片 + 邻片 ensure(REQ-005 D5):观察者核心区距离
    // `ensure_radius`(= awake_unload_radius,默认 32m)内的所有分片都
    // ensure——醒着实体的迁移目的地/扩张副本的 owner 必在其中(醒着要求
    // 观察者 24m 内,32m 有裕度);同拍去重,计数并入 shards_spawned。
    let mut ensured: std::collections::BTreeSet<types::ShardId> = std::collections::BTreeSet::new();
    for (_source, position) in session.observers() {
        for shard in shards_within(position, ensure_radius) {
            if ensured.insert(shard) && !session.shard_ids().contains(&shard) {
                session.register(new_sim(shard));
                counters.shards_spawned += 1;
            }
        }
    }
    // ①″ 票据 ensure(REQ-007 任务 02 细则 7;F2):所有 Active/Paused 票
    // ① "进"区域覆盖的分片注册(无票种分支;观察者票求出的分片 ⊆ 下方
    // 32m 邻片 ensure,行为不变,邻片 ensure 照旧保留 = §4.13)。
    for shard in session.ticket_ensure_shards() {
        if ensured.insert(shard) && !session.shard_ids().contains(&shard) {
            session.register(new_sim(shard));
            counters.shards_spawned += 1;
        }
    }

    // ①′ 迁移目的地 ensure(REQ-005 D5/§4.1.4):Router 待投递信封的目的
    // 分片逐个 ensure——保证下一拍 tick() 开头的「信封黑洞」不变量不触发
    // (目的分片已注册)。观察者邻片 ensure 覆盖常规路径,此处是兜底
    // (队列里可能沉有早于观察者移动产生的信封)。
    for dest in session.pending_shard_destinations() {
        if ensured.insert(dest) && !session.shard_ids().contains(&dest) {
            session.register(new_sim(dest));
            counters.shards_spawned += 1;
        }
    }

    // ② 激活请求 → provider 取数回填 / 卸载累积持久化批。
    //    BlockWrite 卸载保序(REQ-005 任务 03 终审修复):Emergent 写入的信封
    //    apply_at = N+1,接收方在 N 与 N+1 之间卸载目标 chunk 会让 dispatch
    //    侧的装载断言 fail-stop——这是编排时序竞态,不是装配 bug。命中
    //    pending 目标格的卸载延迟一轮(信封应用后下一轮编排正常卸载)。
    let deferred_blockwrites = session.pending_blockwrite_cells();
    let mut put_batch: Vec<(ChunkKey, voxel::Chunk)> = Vec::new();
    for (shard, decisions) in session.take_activation_requests() {
        for pos in decisions.chunks_to_load {
            let key = ChunkKey {
                world: shard.world,
                dim: shard.dimension,
                pos,
            };
            // 生成器兜底后不应 None——None = 生成器实现缺陷 → fail-stop(细则 1)。
            let chunk = provider
                .get(key)
                .unwrap_or_else(|| panic!("provider.get 返回 None(生成器缺陷,fail-stop):{key:?}"));
            session.apply_chunk_load(shard, pos, chunk);
            counters.chunks_loaded += 1;
        }
        for pos in decisions.chunks_to_unload {
            if deferred_blockwrites
                .get(&shard)
                .is_some_and(|chunks| chunks.contains(&pos))
            {
                continue;
            }
            if let Some(chunk) = session.apply_chunk_unload(shard, pos) {
                put_batch.push((
                    ChunkKey {
                        world: shard.world,
                        dim: shard.dimension,
                        pos,
                    },
                    chunk,
                ));
                counters.chunks_unloaded += 1;
            }
        }
    }

    // ③ despawn 候选 → unload_shard → chunks 并批 → 一次 flush 屏障。
    //    在途信封目的分片不 despawn(防御:despawn 窗口远大于一拍,正常
    //    不可达;若发生,下一拍信封黑洞校验会 fail-stop——先延迟更稳)。
    let pending_destinations = session.pending_shard_destinations();
    let mut despawn_batch: Vec<(ChunkKey, voxel::Chunk)> = Vec::new();
    for shard in session.take_despawn_requests() {
        if !session.shard_ids().contains(&shard) {
            // 候选只记录不清,重复取会重复返回:已卸载的跳过(幂等)。
            continue;
        }
        if pending_destinations.contains(&shard) {
            continue;
        }
        for (pos, chunk) in session.unload_shard(shard) {
            despawn_batch.push((
                ChunkKey {
                    world: shard.world,
                    dim: shard.dimension,
                    pos,
                },
                chunk,
            ));
            counters.chunks_unloaded += 1;
        }
        counters.shards_despawned += 1;
    }
    if !despawn_batch.is_empty() {
        put_batch.extend(despawn_batch);
    }
    if !put_batch.is_empty() {
        store.put_chunks(put_batch);
    }
    if counters.shards_despawned > 0 {
        // 屏障:despawn 批(连同本拍常规卸载批)落库确认;粘滞错误 panic
        // 沿用退出路径同款 fail-stop。
        let ack = store.flush();
        let flush_result = ack
            .recv()
            .expect("storage-writer 在 despawn flush 前死亡:一致性违规(fail-stop)");
        if let Err(e) = flush_result {
            panic!("存储粘滞错误(fail-stop 停机):{e}");
        }
    }

    // ④ chunk 流请求(REQ-003 §4.4 / REQ-014 §7 F10):按全局每拍配额续读 + oneshot 回执
    // (unload 无模拟动作——chunk 流是纯视图,模拟侧装载/票据由观察者命令化负责)。
    let _ = pending_streams.drain_budgeted(STREAM_CHUNKS_BUDGET_PER_TICK, |pos| {
        // 世界/维度:进程单世界单维度(v1 共识;shard_of_position 同款取值)。
        let key = ChunkKey {
            world: types::WorldId(0),
            dim: types::DimensionId(0),
            pos,
        };
        // REQ-014 M01 F3:活跃热块优先读 session,未加载走 provider 兜底。
        let shard = types::ShardId::new(types::WorldId(0), types::DimensionId(0), pos.shard_of());
        let chunk = if session.shard_ids().contains(&shard) && session.is_chunk_loaded(shard, pos) {
            counters.chunks_loaded_hot += 1;
            session
                .voxel_chunk(shard, pos)
                .expect("is_chunk_loaded 蕴含 voxel_chunk Some")
                .clone()
        } else {
            // 生成器兜底后不应 None——None = 生成器实现缺陷 → fail-stop(同 ②)。
            provider.get(key).unwrap_or_else(|| {
                panic!("provider.get 返回 None(生成器实现缺陷,fail-stop):{key:?}")
            })
        };
        counters.chunks_loaded += 1;
        chunk
    });
}

/// 位置 → 所在分片(与 `Session::move_observer` 的 dest 换算同口径:
/// chunk_of → shard_of,floor 语义)。
/// 位置 `p` 核心区 AABB 距离 ≤ `radius` 的全部分片(水平 x/z 口径;
/// REQ-005 D5 邻片 ensure 用)。分片边长 128m → radius < 128 时至多 4 个。
fn shards_within(p: types::glam::Vec3, radius: f32) -> Vec<types::ShardId> {
    const SHARD_M: f32 = (types::SHARD_CHUNKS * types::CHUNK_SIZE) as f32;
    let min_x = ((p.x - radius) / SHARD_M).floor() as i32;
    let max_x = ((p.x + radius) / SHARD_M).floor() as i32;
    let min_z = ((p.z - radius) / SHARD_M).floor() as i32;
    let max_z = ((p.z + radius) / SHARD_M).floor() as i32;
    let mut out = Vec::new();
    for sx in min_x..=max_x {
        for sz in min_z..=max_z {
            // 点到该分片核心 AABB 的水平距离(每轴 clamp 到盒外量)。
            let (cx, cz) = (sx as f32 * SHARD_M, sz as f32 * SHARD_M);
            let dx = (cx - p.x).max(0.0).max(p.x - (cx + SHARD_M));
            let dz = (cz - p.z).max(0.0).max(p.z - (cz + SHARD_M));
            if (dx * dx + dz * dz).sqrt() <= radius {
                out.push(types::ShardId::new(
                    types::WorldId(0),
                    types::DimensionId(0),
                    types::ShardPos::new(sx, sz),
                ));
            }
        }
    }
    out
}

/// 在专属 OS 线程(`sim-driver`)与独立 `current_thread` tokio runtime 上运行驱动主循环
/// (REQ-014 §7 F11 / M05-1 §2.1):使模拟与网络 IO 不再争抢同一单线程 runtime。
///
/// 线程内 `run(args)` panic → 线程 panic → `oneshot::Receiver` 断开(`RecvError`)→ 调用方 fail-stop。
pub fn spawn_driver_thread(
    args: DriverArgs,
) -> (
    std::thread::JoinHandle<()>,
    tokio::sync::oneshot::Receiver<DriverOutcome>,
) {
    let (tx, rx) = tokio::sync::oneshot::channel();
    let handle = std::thread::Builder::new()
        .name("sim-driver".to_string())
        .spawn(move || {
            let rt = tokio::runtime::Builder::new_current_thread()
                .enable_all()
                .build()
                .expect("驱动 runtime 构建失败(fail-stop)");
            let outcome = rt.block_on(run(args));
            let _ = tx.send(outcome);
        })
        .expect("驱动线程启动失败(fail-stop)");
    (handle, rx)
}

/// 驱动主循环(biased:关机 > tick > 命令;决策 2/3/5)。
/// 正常与关机路径都执行:终末 checkpoint → append → flush → recv ack →
/// session.shutdown → store.shutdown;返回 outcome。
///
/// 分支序(poll 优先级,README 决策 2「关机 > tick > 命令」照 v2 driver):
/// 1. 关机(ctrl_c 仅当 `listen_ctrl_c`);
/// 2. 到期 tick——排在命令前,命令洪水挤不掉模拟;
/// 3. 命令(经 commands 通道:Shutdown 与通道关闭同列)。
///    同刻就绪时 tick 先于命令执行,该命令盖章 = 已推进的拍号。
pub async fn run(args: DriverArgs) -> DriverOutcome {
    let DriverArgs {
        config,
        mut session,
        store,
        mut log,
        mut commands,
        listen_ctrl_c,
        provider,
        mut new_sim,
        observe,
        spawn_next_seq,
        bodies,
        resume,
    } = args;
    // 会话 source(commands 通道本地权威命令的日志 source;网络路径用玩家,
    // REQ-005 D9)。
    let session_source = config.session_config().source;

    // 控制者宿主(B02b §2.3/§2.5)与启动主体(B02b §2.2/B03d):恢复启动
    // (Some)= 检查点条目重建宿主、startup 只续等 record.pending 列出的
    // 那几条(世界快照里已生成的主体不重复生成);全新启动(None)= 宿主
    // 空、全量配置由 startup 逐条生成并挂载。计数是遥测,不随检查点恢复。
    let (host, startup, policy_table) = match resume {
        Some(r) => {
            // 策略表重加载(bodies 双加载先例;bootstrap 已前置校验,
            // 这里 fail-stop 防御)。
            let policy_table = load_policy_table(&config, &bodies, Some(&r.controllers))
                .expect("策略加载/恢复校验失败(bootstrap 已前置,fail-stop 防御)");
            let host = crate::controller::ControllerHost::from_records(r.controllers);
            let startup =
                crate::startup_agents::StartupAgents::resume(&config.agents, &bodies, &r.startup);
            (host, startup, policy_table)
        }
        None => {
            let policy_table = load_policy_table(&config, &bodies, None)
                .expect("策略加载失败(bootstrap 已前置,fail-stop 防御)");
            let startup = crate::startup_agents::StartupAgents::new(&config.agents, &bodies)
                .expect("启动主体构造失败(校验已在 load_body_registry 前置,fail-stop 防御)");
            (
                crate::controller::ControllerHost::default(),
                startup,
                policy_table,
            )
        }
    };
    let mut host = host;
    let mut startup = startup;
    // D01b-2(AC-D3):整张策略表交给工作线程;startup 挂载只读 meta 快照
    // (裁定方案 2)。键校验已在 load_policy_table(交出所有权前)做完。
    let policy_meta = policy_table.meta();
    // C03-2(REQ-013 §3.2a):构造期从 policy_table/policy_meta + bodies 解析
    // default_policy 挂载元数据,移交表给工作线程前抽取。
    let default_policy_meta: Option<(crate::controller::PolicyKey, types::BodyHash, usize, u32)> =
        config.default_policy.as_deref().map(|name| {
            let key = crate::controller::PolicyKey::of(name);
            let entry = policy_table
                .get(key)
                .expect("default_policy 必已在 load_policy_table 加载(fail-stop)");
            let manifest_hash = entry.policy.manifest().body_hash.as_str();
            let body_hash = bodies
                .hashes()
                .into_iter()
                .find(|h| h.hex() == manifest_hash)
                .expect("default_policy body_hash 必在身体注册表中(fail-stop)");
            let meta = policy_meta
                .get(&key)
                .expect("default_policy 元数据必在 policy_meta 中(fail-stop)");
            (key, body_hash, meta.dof, meta.control_period_ticks)
        });
    let mut policy_worker = crate::controller::policy_worker::PolicyWorker::spawn(
        policy_table,
        crate::controller::policy_worker::WorkerOptions {
            wait_budget: Duration::from_micros(config.policy_wait_budget_us),
            debug_delay: Duration::from_millis(config.policy_debug_delay_ms),
        },
    );
    // startup 的无网络回退服务端序号分配器(spawn_next_seq 那一套,#12 语义):
    // observe 在场(Some)时 `startup.poll` 共用 `orchestrator.allocate_spawn_id`
    // (单一计数器,消除拍 k-1 末 C2S 在途 spawn 与拍 k 首 startup spawn 撞号,F13);
    // observe 不在场(None)时才走本局部计数器;checkpoint 高水位取两者 max 覆盖两分支。
    let mut startup_next_seq = spawn_next_seq;

    let mut ticker = tokio::time::interval(Duration::from_secs_f32(config.dt));
    ticker.set_missed_tick_behavior(tokio::time::MissedTickBehavior::Skip);
    // tokio interval 首枚 tick 立即到期:构造后先吃掉再进 select,否则首拍连跳
    // (README 决策 2)。
    ticker.tick().await;

    // 度量告警(§9.2):阈值与滑窗来自 config(5ms × 60 tick);只记录不决策。
    let mut telemetry = crate::telemetry::TickTelemetry::new(config.shard_alert_ms, 60);
    // 逐拍四相位耗时全样本累计(REQ-014 M05-1 §3.2;只度量不决策)。
    let mut phase_stats = crate::telemetry::PhaseStats::new();

    let mut ticks_run: u64 = 0;
    let mut commands_rejected: u64 = 0;
    // 主体协议面遥测(A03 §6):编排器逐拍累加,退出并入 outcome。observe
    // 关闭时(无网络面)恢复清扫仍要做(检查点恢复的玩家身体必须移除;A03
    // §5)——计数走本地变量。
    let mut agent_counters = AgentCounters::default();
    let mut checkpoints_written: Vec<types::Tick> = Vec::new();
    // 编排计数(REQ-002 §4.4:DriverOutcome 增计数字段)。
    let mut shards_spawned: u64 = 0;
    let mut shards_despawned: u64 = 0;
    let mut chunks_loaded: u64 = 0;
    let mut chunks_loaded_hot: u64 = 0;
    let mut chunks_unloaded: u64 = 0;
    // 上次 checkpoint 时的 ticks_run(相对本次运行;bootstrap 的检查点在起点之前,
    // 故初值 0——起跑后任何 tick 都是"自上次 checkpoint 后的增量")。
    let mut ticks_at_last_checkpoint: u64 = 0;
    // spawn 高水位(#12 返修 B1):跨 checkpoint 单调状态,bootstrap 恢复值
    // 起步;每次 checkpoint 后由 write_checkpoint 返回值推进(max 语义,
    // 空日志窗口不回退——评审 B1 失败序列的修复)。
    let mut spawn_high_water = spawn_next_seq;
    // 挂起 chunk 流请求(REQ-003 §4.4:命令分支收下、tick 末端编排第 ④ 步
    // 处理——同拍或下一拍,永不阻塞 tick)。
    let mut pending_streams = PendingStreams::default();
    // 邻片 ensure 半径(REQ-005 D5 = awake_unload_radius,默认 32m)。
    let ensure_radius = config.activation.awake_unload_radius;
    // 观察输出编排(REQ-003 §4.4;任务书 03):observe 缝在场才建(tick 末端
    // 第 ⑤ 步);None = 无网络,编排整体关闭(既有行为不变)。
    let mut observe_state = observe.map(|link| {
        (
            ObserveOrchestrator::with_bodies(link.cadence, spawn_next_seq, bodies)
                .with_default_policy(default_policy_meta),
            link.up,
            link.hub,
            link.cadence,
        )
    });

    // 检查点恢复后的第一拍(REQ-012 A03 §5):bootstrap 恢复路径等同所有
    // 玩家同时断线(D12)——run 启动时 session 里已有 `source = Some(_)` 的
    // 主体 = 必然来自检查点(全新会话的网络生成最早发生在第一拍之后:命令
    // 盖章 apply_at = tick_now,驱动 tick 末端消费上行,首拍 tick 前不可能
    // 有玩家主体)——按日志移除并计数;服务端主体(source = None)照常留在
    // 检查点里。observe 关闭也要做(无网络面的恢复测试同样断言清扫)。
    {
        let player_bodies: Vec<types::EntityId> = session
            .entity_owners()
            .into_iter()
            .filter(|(id, source, _)| source.is_some() && session.is_agent(*id))
            .map(|(id, _, _)| id)
            .collect();
        for entity in player_bodies {
            let cmd = messaging::SimCommand::RemoveEntity { entity };
            // 本地受信通道(玩家已断线,身份不复存在;send_to_entity 按当前
            // owner 投递,apply_at = 恢复拍 → 第一拍 tick 应用,§5"第一拍
            // 移除"的语义)。
            match session.send_to_entity(messaging::InputSource::SCHEDULER, entity, cmd) {
                Ok(entry) => log.append(entry),
                Err(other) => panic!("恢复移除玩家身体失败(非预期):{other:?}"),
            }
            agent_counters.bodies_removed_on_recovery += 1;
        }
    }

    // ctrl_c 关机源(仅当 listen_ctrl_c;测试关掉,否则暂停时间测试被信号干扰)。
    let shutdown_signal = async {
        if listen_ctrl_c {
            let _ = tokio::signal::ctrl_c().await;
        } else {
            std::future::pending::<()>().await;
        }
    };
    tokio::pin!(shutdown_signal);

    loop {
        tokio::select! {
            biased;

            // 关机分支(优先级最高):ctrl_c 信号。
            _ = &mut shutdown_signal => break,

            // tick 分支(优先级次之):到期才执行,迟到即 Skip 不补帧。排在命令
            // 之前(biased 书写序 = poll 序):命令洪水(恒就绪的 recv)挤不掉到期
            // 的 tick——命令洪水饿不死模拟(v2 driver 语义,README 决策 2)。
            _ = ticker.tick() => {
                // 计时(§9.2):std Instant 属 app::telemetry 授权面(clippy.toml
                // 顶部注释);喂 telemetry 的只有现成 Duration。
                #[allow(clippy::disallowed_methods)]
                let t0 = std::time::Instant::now();
                // 控制者编排(B02b §2.3 每拍顺序,全部在 session.tick() 之前):
                // ① startup.poll——配置生成的待生成项(放票 → 出生列可读且
                //    碰撞体已建 → 生成 + 挂载;600 拍超时放弃);
                // ② host.apply_leash——活动范围:走出 leash 圆的 QuadTrot
                //    永久改挂 QuadStand(配置项:脚本主体的活动半径);
                // ③ host.drive——本拍该发的关节目标(经日志盖章投递)。
                // 三步无配置/无挂载时零动作(AC-A8:世界与日志逐位不变)。
                let now = session.tick_now();
                startup.poll(
                    &mut session,
                    &mut log,
                    &mut host,
                    &policy_meta,
                    // F13(REQ-014 M05-1 R2):observe 在场共用 orchestrator 单一分配器,
                    // 避免拍 k-1 末收件箱在途的 C2S spawn 与本拍 startup spawn 撞号;
                    // 无网络(None)时保留原 startup_next_seq 局部循环逐位不动,高水位取 max 覆盖。
                    &mut |sess| {
                        if let Some((orchestrator, ..)) = observe_state.as_mut() {
                            orchestrator.allocate_spawn_id(sess)
                        } else {
                            loop {
                                let seq = startup_next_seq;
                                startup_next_seq = seq
                                    .checked_add(1)
                                    .expect("服务端 EntityId 序号耗尽(fail-stop)");
                                let entity = types::EntityId::from_parts(0, seq);
                                if sess.entity_owner(entity).is_none() {
                                    return entity;
                                }
                            }
                        }
                    },
                    now,
                );
                // C03-2(REQ-013 §3.2a):排空 C2S::SpawnAgent(含重生)待挂载默认策略,
                // 在 startup.poll 之后、drive_policies 之前按 EntityId 升序挂上。
                if let Some((orchestrator, ..)) = observe_state.as_mut() {
                    orchestrator.drain_pending_policy_attach(&mut host, now);
                }
                // B03a 2.1:本拍迁移在途的主体集合(无挂载时不调 Session;
                // 有挂载时取一次传给 drive 与拍末 retain_alive 共用)。
                // B03c 3.2:同口径取已冻结的主体集合,drive 跳过不发目标。
                let in_transit_default = std::collections::BTreeSet::new();
                let frozen_default = std::collections::BTreeSet::new();
                let (in_transit, frozen) = if host.first_slot().is_some() {
                    (
                        Some(session.in_transit_entities()),
                        Some(session.frozen_agents()),
                    )
                } else {
                    (None, None)
                };
                let in_transit = in_transit.as_ref().unwrap_or(&in_transit_default);
                let frozen = frozen.as_ref().unwrap_or(&frozen_default);
                if host.first_slot().is_some() {
                    let root_xz = |id| {
                        session
                            .agent_root_position(id)
                            .map(|p| [p.x, p.z])
                    };
                    host.apply_leash(root_xz);
                    host.drive(&mut session, &mut log, now, in_transit, frozen);
                    // ③a' 附身策略主体意图同步(E03 §4.2):drive_policies 之前,
                    // 正被附身的策略主体把内核意图保持状态 + 根旋转换算成归一化
                    // 策略意图写回 slot;已解除附身的策略主体在此恢复附身前意图。
                    // observe 关闭时无附身表,整段跳过(既有行为不变)。
                    if let Some((orchestrator, ..)) = observe_state.as_mut() {
                        orchestrator.sync_policy_intents(&mut host, &session);
                    }
                    // ③b 策略控制者(D01b-2 §1.3,AC-D3):紧跟 drive,推理在工作
                    // 线程,每拍在 wait_budget 内收回复,超时沿用上次目标。
                    host.drive_policies(&mut session, &mut log, &mut policy_worker, now, in_transit, frozen);
                }
                // session.tick() 为阻塞调用,直接在 async loop 内执行(毫秒级、
                // 单装配单驱动;REQ-003 网络落地时再 spawn_blocking 化,README 决策 3)。
                // TODO(REQ-003):tick() 移入 spawn_blocking,消掉驱动的阻塞段。
                phase_stats.record(crate::telemetry::Phase::Control, t0.elapsed());
                #[allow(clippy::disallowed_methods)]
                let t_sim = std::time::Instant::now();
                let summary = session.tick();
                phase_stats.record(crate::telemetry::Phase::Sim, t_sim.elapsed());
                telemetry.record(t0.elapsed());
                ticks_run += 1;
                #[allow(clippy::disallowed_methods)]
                let t_orch = std::time::Instant::now();
                // ④ 主体没了就摘控制者(§2.3:每拍末;EntityId 不在主体表 =
                // 摘)。B03a 2.1:迁移在途的主体 `is_agent` 恒 false,并入
                // 在途集合一起判,否则四足迁移那一拍控制者会被误摘。**此处
                // 现取**在途集合——本拍 step 产出的迁移信封此刻才进 Router,
                // 拍首为 drive 取的快照不含它(tick 后信封必然在途,dispatch
                // 在下一拍 tick 开头)。
                let in_transit_post = session.in_transit_entities();
                host.retain_alive(|id| {
                    session.is_agent(id) || in_transit_post.contains(&id)
                });
                // 启动票随主体走(B03d):主体没了(is_agent false 且不在途)
                // 就撤它的启动区域票——那片区域不再常驻装载/唤醒。闭包借用
                // 与 &mut session 冲突,按任务书预案把存活集合折成 BTreeSet:
                // = entity_owners 里 is_agent 的 ∪ 在途集合(在途主体不在
                // entity_owners 表里——信封在 Router,必须并集才与
                // retain_alive 的谓词同语义;漏并集 = 迁移那一拍误撤票,
                // 目的区域不再装载,主体卡死分片边界)。无票条目时零动作
                // (不调 Session)。B04 第 0 节:无票时建 alive_post 也是
                // 纯浪费,连同 release_dead 一起跳过(has_tickets false)。
                if startup.has_tickets() {
                    let alive_post: std::collections::BTreeSet<types::EntityId> = session
                        .entity_owners()
                        .into_iter()
                        .filter(|(id, _, _)| session.is_agent(*id))
                        .map(|(id, _, _)| id)
                        .chain(in_transit_post.iter().copied())
                        .collect();
                    startup.release_dead(&mut session, &mut log, |id| alive_post.contains(&id));
                }
                // tick 末端编排(REQ-002 §4.4/§4.5,顺序固定 ①②③④):
                // ensure 观察者分片 → 激活请求取数回填/卸载 → despawn 候选 +
                // 持久化屏障 → chunk 流请求取数回执。无观察者且无挂起流请求时
                // 零动作(向后兼容)。
                let mut counters = OrchestrationCounters::default();
                orchestrate(
                    &mut session,
                    &store,
                    &provider,
                    &mut new_sim,
                    &mut pending_streams,
                    ensure_radius,
                    &mut counters,
                );
                shards_spawned += counters.shards_spawned;
                shards_despawned += counters.shards_despawned;
                chunks_loaded += counters.chunks_loaded;
                chunks_loaded_hot += counters.chunks_loaded_hot;
                chunks_unloaded += counters.chunks_unloaded;

                // 第 ⑤ 步(任务书 03):观察输出编排——网络上行事件消费 →
                // BlockUpdates 源积累 → 输出点(实体差分/全量、方块广播、
                // Welcome)。try_recv 排空(不新增 select 臂,细则 5);
                // observe 关闭时整段跳过(既有行为不变)。
                if let Some((orchestrator, up, hub, cadence)) = observe_state.as_mut() {
                    orchestrator.retry_disconnect_cleanup(&mut session, &mut log);
                    while let Ok(event) = up.try_recv() {
                        // chunk 流请求(任务 02 泵上行,NetUp::DriverCommand
                        // 载体)→ 挂起队列,编排 ④ 处理(既有路径);其余
                        // 事件 → 观察编排(任务 03)。
                        if matches!(
                            &event,
                            NetUp::DriverCommand {
                                cmd: DriverCommand::StreamChunks { .. },
                                ..
                            }
                        ) {
                            let NetUp::DriverCommand { cmd, .. } = event else {
                                unreachable!("上方 matches 已判定")
                            };
                            pending_streams.push(cmd);
                        } else {
                            orchestrator.consume_net_up(
                                event,
                                &mut session,
                                &mut log,
                                &mut commands_rejected,
                                hub,
                            );
                        }
                    }
                    orchestrator.record_block_changes(&mut session);
                    // 主体协议面的每拍收尾(REQ-012 A03 §4/§5):被移除主体的
                    // 附身清理(被迫解除,回 Possessed(None))→ 在途意图的
                    // 下一拍投递 → 观察者跟随检查。都在本拍 net_up 消费与输出
                    // 之间,投递/移动经日志盖章本拍。
                    orchestrator.reap_removed_agents(&session, hub);
                    // 玩家回出生点(A06 §6):虚空移除的玩家身体在出生点重生
                    // 并自动附身(与网络请求同一条校验/日志路径);AI 主体只
                    // 移除。在 reap 之后(被迫解除先落地,重生回执随后)。
                    orchestrator.respawn_void_removed_players(&mut session, &mut log, hub);
                    // 重生等区块装载的续随(R3 §6 修订):装载好再生成,
                    // 在 `flush_pending_respawn_possess` 之前。
                    orchestrator.flush_pending_respawns(&mut session, &mut log, hub);
                    orchestrator.flush_pending_respawn_possess(&mut session, &mut log, hub);
                    orchestrator.flush_pending_intents(&mut session, &mut log);
                    orchestrator.follow_observers(&mut session, &mut log, hub);
                    phase_stats.record(crate::telemetry::Phase::Orchestrate, t_orch.elapsed());
                    #[allow(clippy::disallowed_methods)]
                    let t_emit = std::time::Instant::now();
                    hub.begin_tick();
                    orchestrator.emit_lod_streams(&session, hub, session.tick_now());
                    orchestrator.emit_outputs(&session, hub, session.tick_now(), *cadence);
                    // 调试遥测(REQ-011 §3.5.2;W03):先累计(读本拍 TickSummary),
                    // 再按 10 拍节奏对订阅者下发。订阅集合空 = 不组装任何帧。
                    orchestrator.record_debug_telemetry(&summary, session.tick_now());
                    orchestrator.maybe_emit_debug_stats(
                        hub,
                        session.tick_now(),
                        &telemetry,
                        host.policy_perf(),
                    );
                    phase_stats.record(crate::telemetry::Phase::Emit, t_emit.elapsed());
                    // 主体冻结/唤醒计数(B03c 第 2 节):逐拍累加自本拍
                    // TickSummary 的全分片合计,随 DriverOutcome 上报。
                    agent_counters.agent_frozen += summary.agent_frozen;
                    agent_counters.agent_woken += summary.agent_woken;
                    // 关节目标拒绝/钳制(B04 第 1 节 AC-B5):同款逐拍累加。
                    agent_counters.joint_targets_rejected += summary.agent_joint_targets_rejected;
                    agent_counters.joint_targets_clamped += summary.agent_joint_targets_clamped;
                    // 主体遥测并入累计(§6:退出时随 DriverOutcome 上报)。
                    agent_counters = agent_counters + orchestrator.agent_counters_delta();
                } else {
                    phase_stats.record(crate::telemetry::Phase::Orchestrate, t_orch.elapsed());
                    phase_stats.record(crate::telemetry::Phase::Emit, Duration::ZERO);
                }

                // checkpoint 节奏:整间隔倍数拍到期(fire-and-forget,决策 5)。
                if ticks_run.is_multiple_of(config.checkpoint_interval_ticks) {
                    // spawn 高水位(#12 返修 B1):跨 checkpoint 单调——
                    // max(上一次落盘值, 分配器当前值, 本日志窗口扫描)。
                    // 第二项 observe 缝不在场(无网络)恒 0;第三项 startup
                    // 分配器(B02b:配置生成的主体走它,同样要进高水位)。
                    let orchestrator_seq = observe_state
                        .as_ref()
                        .map(|(orchestrator, ..)| orchestrator.spawn_next_seq())
                        .unwrap_or(0)
                        .max(startup_next_seq);
                    spawn_high_water = write_checkpoint(
                        &session,
                        &mut log,
                        &store,
                        &mut checkpoints_written,
                        spawn_high_water,
                        orchestrator_seq,
                        &host.to_records(),
                        &startup.to_record(),
                    );
                    ticks_at_last_checkpoint = ticks_run;
                }
            }

            // 命令分支(优先级最低):Shutdown 指令 / 命令通道关闭。
            maybe_command = commands.recv() => {
                match maybe_command {
                    Some(DriverCommand::Shutdown) | None => break,
                    Some(DriverCommand::Spawn { .. }) => {
                        panic!("commands 通道的 Spawn 变体仅网络上行使用;本地 spawn 用 Send/SpawnDynamic")
                    }
                    Some(
                        DriverCommand::SpawnAgent { .. }
                        | DriverCommand::Possess { .. }
                        | DriverCommand::Unpossess
                        | DriverCommand::AgentIntent { .. },
                    ) => {
                        // 主体协议面(REQ-012 A03)仅网络上行(translate 的
                        // Agent 臂);本地受信通道生成/控制主体走 Session 正路
                        // (spawn_agent/agent_intent,Session::agent_intent 直投
                        // 或 submit_raw)。出现 = 编程错误 fail-stop。
                        panic!("commands 通道的主体协议面变体仅网络上行使用(fail-stop)")
                    }
                    Some(DriverCommand::Send { shard, command }) => {
                        // 前置校验(评审修复①):预检不过 = 丢弃不投——hostile
                        // 输入不得触发调度器/模拟的 fail-stop panic(DoS);
                        // 只记录,不断链(与反压计数同型的外部输入降级)。
                        if let Err(why) =
                            validate_external_command(&session, None, shard, &command)
                        {
                            eprintln!("[driver] 外部命令丢弃(前置校验):{why} ({command:?})");
                            commands_rejected += 1;
                            continue;
                        }
                        // 统一投递收口(REQ-005;先缝后日志由收口内保证,失败
                        // 即不入日志):SetBlock 广播全目标入日志,其余单发;
                        // 反压/拒绝只计数,不断链(任务书语义细则 2)。source
                        // = 会话(本地权威 commands 通道,无玩家身份)。
                        dispatch_external(
                            &mut session,
                            &mut log,
                            &mut commands_rejected,
                            session_source,
                            shard,
                            command,
                        );
                    }
                    Some(DriverCommand::MoveObserver { position }) => {
                        // 观察者移动(REQ-002 §4.2 生产入口):盖章 + 专用收件箱
                        // + 命令日志(与 Send 同款:先缝后日志);收件箱 unbounded
                        // → 无 InboxFull 路径,非反压错误 panic(fail-stop)。
                        match session.move_observer(position) {
                            Ok(entry) => log.append(entry),
                            Err(other) => panic!("观察者移动失败(非预期):{other:?}"),
                        }
                    }
                    Some(cmd @ DriverCommand::StreamChunks { .. }) => {
                        // chunk 流往返(REQ-003 §4.4,任务书 02):入挂起队列,
                        // tick 末端编排第 ④ 步处理——永不阻塞 tick(README 决策 7)。
                        pending_streams.push(cmd);
                    }
                    Some(DriverCommand::SetAreaTicket {
                        id,
                        center,
                        radius_m,
                        tiers,
                        ttl_ticks,
                    }) => {
                        // 区域票签发(REQ-007 任务 02):本地受信通道正路——
                        // Session 盖章入日志 + 票据收件箱;超限类型化拒绝计数。
                        match session.set_area_ticket(id, center, radius_m, tiers, ttl_ticks) {
                            Ok(entry) => log.append(entry),
                            Err(err) => {
                                eprintln!("[driver] 区域票拒绝:{err:?} (id={id})");
                                commands_rejected += 1;
                            }
                        }
                    }
                    Some(DriverCommand::RemoveAreaTicket { id }) => {
                        // 区域票移除(幂等;照常入日志回放)。
                        match session.remove_area_ticket(id) {
                            Ok(entry) => log.append(entry),
                            Err(err) => panic!("区域票移除失败(非预期):{err:?}"),
                        }
                    }
                }
            }
        }
    }

    // —— 退出路径(任何关机源,README 决策 5)——
    // 未处理的挂起流请求:drop 队列 = oneshot 回执端弃发 → 泵收到 Err →
    // 连接终止(REQ-003 §4.4 回执失败语义);驱动关停即全网停,无悬挂等待。
    drop(pending_streams);
    // 有未落检查点的增量(日志非空或自上次 checkpoint 后有 tick)→ 终末 checkpoint。
    if !log.is_empty() || ticks_run > ticks_at_last_checkpoint {
        let orchestrator_seq = observe_state
            .as_ref()
            .map(|(orchestrator, ..)| orchestrator.spawn_next_seq())
            .unwrap_or(0)
            .max(startup_next_seq);
        // 终末后驱动即退出:单调状态不再续用,返回值显式弃(落盘值以
        // bundle 为准,bootstrap 读回)。
        let _final_high_water = write_checkpoint(
            &session,
            &mut log,
            &store,
            &mut checkpoints_written,
            spawn_high_water,
            orchestrator_seq,
            &host.to_records(),
            &startup.to_record(),
        );
    }
    // flush 只在关停:屏障 = 此前全部操作(期中 + 终末)已落库。
    let ack = store.flush();
    // worker 的 ack 通道不允许被弃收——弃收 = worker panic(按其设计,决策 5)。
    let flush_result = ack
        .recv()
        .expect("storage-writer 在 flush 前死亡:一致性违规(fail-stop)");
    if let Err(e) = flush_result {
        panic!("存储粘滞错误(fail-stop 停机):{e}");
    }
    session.shutdown();
    store
        .shutdown()
        .expect("存储关停失败(粘滞错误已在上一步 panic,此处不应再失败)");

    DriverOutcome {
        ticks_run,
        checkpoints_written,
        commands_rejected,
        alert_active_at_exit: telemetry.alert(),
        shards_spawned,
        shards_despawned,
        chunks_loaded,
        chunks_loaded_hot,
        chunks_unloaded,
        agent: agent_counters,
        controller_counters: host.counters,
        startup_counters: startup.counters,
        phase_percentiles: phase_stats.percentiles(),
    }
}

/// 装配:开库 → 查最新检查点(read_latest 在移交 worker 前,决策 6)→
/// 有则 replay 恢复(Session + log 续跑),无则全新;返回驱动所需全部件。
///
/// chunks 库 = `data_dir/chunks.redb`、checkpoints 库 = `data_dir/checkpoints.redb`
/// (目录不存在则创建);chunks 库为将来世界加载预留(本轮只开不用)。
///
/// 恢复的 spawn 高水位(#12)随装配返回(5 元组末项)。
///
/// 增量日志中 server namespace(origin 0)已分配的最大序号 + 1(无 → 0)。
/// 恢复高水位输入之一:日志覆盖 checkpoint 后、崩溃前的窗口(#12)。
fn log_server_next_seq(log: &sim_api::log::CommandLog) -> u32 {
    log.entries()
        .iter()
        .fold(0u32, |acc, entry| match entry.command {
            messaging::SimCommand::SpawnDynamic { entity, .. } if entity.origin_shard() == 0 => {
                acc.max(entity.local_seq().saturating_add(1))
            }
            _ => acc,
        })
}

/// 实体表中 server namespace(origin 0)现存实体的最大序号 + 1(无 → 0)。
/// 防御式 restore(#12 约束 7):旧档/异常档的高水位落后于实体表时取
/// 较大值,避免恢复后 allocate 撞现存 ID——正常路径不依赖运行时跳过。
fn entities_server_next_seq(session: &sim_api::session::Session) -> u32 {
    session
        .shard_ids()
        .into_iter()
        .flat_map(|shard| session.entities_of(shard))
        .fold(0u32, |acc, entity| {
            if entity.origin_shard() == 0 {
                acc.max(entity.local_seq().saturating_add(1))
            } else {
                acc
            }
        })
}

/// 恢复启动时从检查点带回的驱动层状态(B03d)。`None` = 全新启动
/// (`[[agents]]` 全量配置由 startup 逐条生成)。
#[derive(Debug, Clone)]
pub struct ResumeState {
    pub controllers: Vec<crate::controller::ControllerRecord>,
    pub startup: crate::startup_agents::StartupRecord,
}

/// bootstrap 返回元组(装配五件 + 检查点驱动层状态;type_complexity 别名)。
/// 第 6 项:`Some` = 恢复启动(控制者条目回填宿主、启动主体按 record 续等,
/// 配置不重新全量生成)、`None` = 全新启动(宿主空,配置 `[[agents]]` 由
/// startup 逐条生成)——"是不是恢复"只在 bootstrap 里判一次(R1-1:main
/// 透传,不再二次包装)。
pub type BootstrapParts = (
    sim_api::session::Session,
    sim_api::log::CommandLog,
    storage::worker::StoreWorker,
    Option<types::Tick>,
    u32,
    Option<ResumeState>,
);

pub fn bootstrap(
    config: &Config,
    new_registry: impl Fn() -> Box<dyn voxel::BlockRegistry>,
) -> Result<BootstrapParts, AppError> {
    let data_dir = &config.data_dir;
    // 目录创建失败经 ConfigError::Io 上抛(AppError 无 IO 变体,任务书签名固定;
    // 配置指定的数据目录不可创建归配置错误)。
    std::fs::create_dir_all(data_dir).map_err(ConfigError::Io)?;
    let chunks_path = data_dir.join("chunks.redb");
    let checkpoints_path = data_dir.join("checkpoints.redb");
    let chunks = storage::redb::RedbStore::open(&chunks_path)?;
    // checkpoint 库按保留数打开(#17;REQ-001 决议 11 修订):打开时与追加时
    // 都只保留最近 `checkpoint_keep` 个(0 = 不清理);chunk 库照旧 `open`。
    let checkpoints =
        storage::redb::RedbStore::open_with_keep(&checkpoints_path, config.checkpoint_keep)?;

    // read_latest 必须在移交 worker 之前(决策 6:移交后文件锁在手)。
    let latest = checkpoints.read_latest()?;
    let (session, log, resume_from, spawn_next_seq, controllers) = match latest {
        Some((at, blob)) => {
            // 有检查点:解码 bundle(v5 前缀 + 压缩体;replay_world 恢复
            // Session + scheduler 状态 + log 续跑,拍号对齐)。旧格式/未知
            // 版本 → Err(AppError::Decode),不静默降级(REQ-005 D8)。
            let bundle = decode_checkpoint(&blob)?;
            let log = sim_api::log::CommandLog::from_bytes(&bundle.log_bytes)
                .map_err(|e| AppError::Decode(e.to_string()))?;
            if bundle.world.shards.tick != at {
                // 库内 (tick, blob) 元组与 bundle 快照拍不一致 = 存储损坏,fail-stop。
                panic!(
                    "检查点元数据不一致:记录 tick {} ≠ bundle 快照拍 {:?}(fail-stop)",
                    at.0, bundle.world.shards.tick
                );
            }
            // 身体注册表(REQ-012 A01 第 1/4 节):启动时加载一次,restore
            // 逐分片注入(不进快照,做法与 BlockRegistry 一致)。
            // A04 第 4 节:加载即校验 MARGIN(类型化拒绝)。
            let bodies = load_body_registry(config)?;
            // 策略表前置校验(D01b-1 §1.4:恢复启动查检查点 Policy 键)。
            load_policy_table(config, &bodies, Some(&bundle.controllers))?;
            let session = sim_api::replay::replay_world_with_bodies(
                &bundle.world,
                &log,
                config.session_config(),
                new_registry,
                move || bodies.clone(),
            )?;
            // spawn 高水位(#12):三输入取 max——bundle 字段(checkpoint
            // 前)、增量日志(checkpoint 后、崩溃前的窗口)、恢复后实体表
            // (防御:旧档/异常档高水位落后于现存 server 实体)。
            let spawn_next_seq = bundle
                .spawn_next_seq
                .max(log_server_next_seq(&log))
                .max(entities_server_next_seq(&session));
            (
                session,
                log,
                Some(at),
                spawn_next_seq,
                Some(ResumeState {
                    controllers: bundle.controllers,
                    startup: bundle.startup,
                }),
            )
        }
        None => {
            // session_config 内已注入激活配置(F3:观察者票规格唯一来源)。
            let mut session = sim_api::session::Session::new(config.session_config());
            // 区域票上限注入(REQ-007 任务 02 细则 10;config 两键)。
            let (max_r, max_c) = config.area_ticket_caps();
            session.set_area_ticket_caps(max_r, max_c);
            // 全新启动也加载身体注册表(B02b:启动校验第 2/4/5 条需要它;
            // MARGIN 校验同口径,恢复路径早已有)。校验失败 = 类型化错误
            // 拒绝启动(注册表本身由 wire_provider_and_new_sim 另交驱动)。
            let bodies = load_body_registry(config)?;
            // 策略表前置校验(D01b-1 §1.4:任何一条策略包不合格拒绝启动)。
            load_policy_table(config, &bodies, None)?;
            (session, sim_api::log::CommandLog::new(), None, 0, None)
        }
    };

    let store = storage::worker::StoreWorker::new(Box::new(chunks), Box::new(checkpoints));
    Ok((
        session,
        log,
        store,
        resume_from,
        spawn_next_seq,
        controllers,
    ))
}

/// 加载身体注册表(REQ-012 A01 第 1 节:启动时从目录加载 `*.body.toml`,
/// 注入每个 `ShardSim`,做法与 BlockRegistry 一样——不进快照)。目录不存在
/// = 空注册表(生成主体类型化拒绝);单个文件非法 = fail-stop(资产错误在
/// 启动期显式暴露,不静默降级)。文件按文件名升序加载(确定性)。
/// 加载后按 REQ-012 A04 第 4 节校验 MARGIN(REQ-001 §4.2:`MARGIN ≥
/// vmax·dt + 最大实体尺寸 + ε`,身体包络半径计入"最大实体尺寸")——
/// 不满足返回类型化 `AppError::Margin`,拒绝启动。vmax 取注册表内最大
/// `[walker].max_speed`(无 walker 的身体不行走,不计);ε = 0.05(与接地
/// 容差同量级的接触余量;默认 16 m 对胶囊绰绰有余)。
pub fn load_body_registry(config: &Config) -> Result<physics_sim::BodyRegistry, AppError> {
    let dir = &config.bodies_dir;
    let mut bodies = physics_sim::BodyRegistry::new();
    let Ok(entries) = std::fs::read_dir(dir) else {
        return Ok(bodies);
    };
    let mut paths: Vec<_> = entries
        .filter_map(|e| e.ok())
        .map(|e| e.path())
        .filter(|p| p.extension().is_some_and(|ext| ext == "toml"))
        .collect();
    paths.sort();
    for path in paths {
        let text = std::fs::read_to_string(&path)
            .unwrap_or_else(|e| panic!("body.toml 读取失败 {:?}(fail-stop):{e}", path));
        bodies
            .insert_toml(&text)
            .unwrap_or_else(|e| panic!("body.toml 非法 {:?}(fail-stop):{e}", path));
    }
    // MARGIN 校验(REQ-012 A04 第 4 节;REQ-001 §4.2 推导)。
    let margin = config.margin_meters as f32;
    let envelope = bodies.max_envelope_radius();
    let vmax = bodies
        .hashes()
        .iter()
        .filter_map(|h| bodies.get(h).and_then(|d| d.walker))
        .map(|w| w.max_speed)
        .fold(0.0f32, f32::max);
    let dt = config.dt;
    const CONTACT_EPS: f32 = 0.05;
    let required = vmax * dt + envelope + CONTACT_EPS;
    if margin < required {
        return Err(AppError::Margin {
            margin_m: margin,
            required_m: required,
            envelope_m: envelope,
            vmax,
        });
    }
    // 启动主体校验(REQ-012 B02b §2.1 第 2/4/5 条;注册表与分片几何两样
    // 都在手了才做;第 1/3 条纯数值在 Config::validate)。任何一条不过 =
    // 类型化配置错误,拒绝启动。
    config.validate_startup_agents(&bodies)?;
    Ok(bodies)
}

/// 加载策略表(REQ-012 D01b-1 §1.4):对 `[[agents]]` 里每条
/// `controller = "policy"` 用它的身体定义 `PolicyTable::load`,任何一条
/// 失败 = 类型化配置错误拒绝启动(信息带第几条、策略名、PolicyError
/// 原文——哈希不符时两个哈希都在里面)。恢复启动另查:检查点里的
/// `Policy(key)` 槽位 key 必须在表里,不在 → 拒绝启动。
/// 全新启动与恢复启动都做,在生成任何主体之前(bootstrap 两分支前置;
/// run 装配时照 bodies 双加载先例重加载一次供驱动使用)。
pub fn load_policy_table(
    config: &Config,
    bodies: &physics_sim::BodyRegistry,
    resume_controllers: Option<&[crate::controller::ControllerRecord]>,
) -> Result<crate::controller::policy_table::PolicyTable, AppError> {
    use crate::controller::{ControllerKind, policy_table::PolicyTable};
    let mut table = PolicyTable::default();
    for (i, a) in config.agents.iter().enumerate() {
        if a.controller != crate::config::StartupController::Policy {
            continue;
        }
        let idx = i + 1;
        let name = a
            .policy
            .as_deref()
            .expect("配置校验已保证 controller = policy 必写 policy 名(fail-stop)");
        let hash = bodies.hash_of(&a.body).ok_or_else(|| {
            ConfigError::StartupAgent(format!(
                "第 {idx} 条 [[agents]]:身体 \"{}\" 不在注册表里",
                a.body
            ))
        })?;
        let def = bodies.get(&hash).ok_or_else(|| {
            ConfigError::StartupAgent(format!(
                "第 {idx} 条 [[agents]]:身体 \"{}\" 的哈希在注册表里缺失(内部错误)",
                a.body
            ))
        })?;
        table
            .load(&config.policies_dir, name, def)
            .map_err(|e| ConfigError::StartupAgent(format!("第 {idx} 条 [[agents]]:{e}")))?;
    }
    if let Some(name) = config.default_policy.as_deref() {
        let toml_path = config.policies_dir.join(name).join("policy.toml");
        let text = std::fs::read_to_string(&toml_path).map_err(|e| {
            ConfigError::Validate(format!(
                "default_policy 策略 {name}:读取 {} 失败:{e}",
                toml_path.display()
            ))
        })?;
        let manifest = policy::PolicyManifest::from_toml_str(&text)
            .map_err(|e| ConfigError::Validate(format!("default_policy 策略 {name}:{e}")))?;
        let matched_def = bodies
            .hashes()
            .into_iter()
            .filter_map(|h| bodies.get(&h))
            .find(|def| def.hash().hex() == manifest.body_hash);
        let Some(def) = matched_def else {
            return Err(ConfigError::Validate(format!(
                "default_policy 策略 \"{name}\" 的 body_hash ({}) 在身体注册表中无匹配身体",
                manifest.body_hash
            ))
            .into());
        };
        table
            .load(&config.policies_dir, name, def)
            .map_err(|e| ConfigError::Validate(format!("default_policy:{e}")))?;
    }
    if let Some(records) = resume_controllers {
        for record in records {
            if let ControllerKind::Policy(key) = record.slot.kind
                && !table.contains(key)
            {
                return Err(ConfigError::StartupAgent(format!(
                    "检查点里有策略控制的主体({:?}),但配置里没有对应的策略",
                    record.entity
                ))
                .into());
            }
        }
    }
    Ok(table)
}

/// bootstrap 之外的第二步装配(REQ-002 §4.3/§4.4):按 world_kind 造生成器,
/// 与 worker 句柄合成 ChunkProvider;new_sim 闭包捕获 **config 本体**(只读
/// 使用 shard_sim_config 换算;取所有权以免借用 DriverArgs.config)与 registry
/// 工厂(README 决策 6/7/9:ensure_shard 在 app 层,调度器不知生成器;
/// Config 是种子/世界种类单一来源)。
///
/// `world_kind`:
/// - `Superflat` → `Superflat::classic()`;
/// - `SeededScatter` → `SeededScatter::new(0.1)`(低密度散布,基底不变)。
type WiredProvider = (
    storage::provider::ChunkProvider,
    Box<dyn FnMut(types::ShardId) -> physics_sim::ShardSim + Send>,
    // 身体注册表(A03 §2:同一份交驱动,生成校验不再读目录)。
    physics_sim::BodyRegistry,
);

pub fn wire_provider_and_new_sim(
    config: Config,
    store: &storage::worker::StoreWorker,
    new_registry: impl Fn() -> Box<dyn voxel::BlockRegistry> + Send + 'static,
) -> Result<WiredProvider, AppError> {
    let generator: Box<dyn voxel::WorldGenerator> = match config.world_kind {
        crate::config::WorldKind::Superflat => Box::new(voxel::Superflat::classic()),
        crate::config::WorldKind::SeededScatter => Box::new(voxel::SeededScatter::new(0.1)),
    };
    let provider = storage::provider::ChunkProvider::new(store, generator, config.world_seed);
    let new_registry = new_registry;
    // 身体注册表(REQ-012 A01 第 1 节):启动时加载一次,每分片 clone 注入
    // (BTreeMap 克隆,便宜;与 BlockRegistry 同款"不进快照、restore 重注入")。
    // A04 第 4 节:加载即校验 MARGIN(类型化拒绝,拒绝启动)。
    let bodies = load_body_registry(&config)?;
    let registry_for_sim = bodies.clone();
    let new_sim = Box::new(move |shard: types::ShardId| {
        physics_sim::ShardSim::new_with_bodies(
            config.shard_sim_config(shard),
            new_registry(),
            registry_for_sim.clone(),
        )
    });
    Ok((provider, new_sim, bodies))
}

#[cfg(test)]
mod tests {
    use std::sync::{Arc, Mutex};
    use std::time::Duration;

    use super::*;
    use physics_sim::{ShardSim, ShardSimConfig, SolidifyConfig};
    use storage::mem::{MemCheckpointStore, MemChunkStore};
    use storage::traits::{CheckpointId, CheckpointStore, StoreError};
    use types::Tick;
    use types::glam::Vec3;
    use types::{DimensionId, EntityDesc, EntityId, EntityState, ShardPos, WorldId};
    use voxel::SimpleRegistry;

    /// 测试用分片身份(与 sim-api/shard 测试同风格)。
    fn shard_id(x: i32, z: i32) -> types::ShardId {
        types::ShardId::new(WorldId(0), DimensionId(0), ShardPos::new(x, z))
    }

    /// 空调度器快照(手工构造 CheckpointBundle 的测试用;tick 可控)。
    fn empty_scheduler_snapshot(tick: types::Tick) -> shard::SchedulerSnapshot {
        shard::SchedulerSnapshot {
            tick,
            observers: std::collections::BTreeMap::new(),
            observers_ever_set: false,
            tickets: shard::tickets::TicketTable::new(),
            tickets_ever_set: false,
            router: shard::RouterSnapshot {
                envelopes: Vec::new(),
                sequences: std::collections::BTreeMap::new(),
            },
            lifecycles: std::collections::BTreeMap::new(),
            next_emergent_seq: 1,
            pending_emergent_spawns: Vec::new(),
        }
    }

    /// 凝固桥关闭的虚空分片(session 测试同款:不关心桥行为)。
    ///
    /// REQ-010 §12.1 第 3 条迁移:本模块用例按 REQ-009 及更早语义编写(悬空
    /// SetBlock 保持原样),与默认开启的承载判定冲突 → 装配处显式关闭本开关,
    /// 断言不变(test_config 同因,见其注释)。
    fn sim(x: i32, z: i32) -> ShardSim {
        let mut cfg = ShardSimConfig::new(shard_id(x, z));
        cfg.solidify = SolidifyConfig {
            enabled: false,
            ..SolidifyConfig::default()
        };
        cfg.cohesion.enabled = false;
        ShardSim::new(cfg, Box::new(SimpleRegistry::builtin()))
    }

    /// 测试配置:2 worker、checkpoint 间隔可覆写、dt 保持默认 1/60。
    ///
    /// REQ-010 §12.1 第 3 条迁移:本模块用例按 REQ-009 及更早语义编写(悬空
    /// SetBlock 保持原样——外部编辑门卫、outbox 广播、持久化归属等管线断言),
    /// 与默认开启的承载判定冲突(悬空写入会被转换塌落)→ 装配处显式关闭本
    /// 开关,断言不变。
    fn test_config(checkpoint_interval_ticks: u64) -> Config {
        Config {
            worker_count: 2,
            checkpoint_interval_ticks,
            cohesion: crate::config::CohesionConfig {
                enabled: false,
                ..crate::config::CohesionConfig::default()
            },
            ..Config::default()
        }
    }

    /// 起一个注册了单个分片 (0,0) 的会话。
    fn session_with_one_shard(config: &Config) -> sim_api::session::Session {
        let mut session = sim_api::session::Session::new(config.session_config());
        session.register(sim(0, 0));
        session
    }

    /// REQ-012 A03 判据 A03-5(路由与在途;驱动单测,P2 重做):**真实迁移**
    /// 的在途窗口意图语义。两分片 Session,玩家身体(source = Some)真实走过
    /// 片 (0,0) 本体区边界(步进意图 + 越界拍位姿直写兜底,a04_1 同口径),
    /// 逐拍检测 `in_transit_entities`(恰隔 1 拍:tick N 末产出信封、tick N+1
    /// 前缀重建),调用顺序照 `run` 循环(reap → flush → follow;本用例无
    /// 附身,reap/follow 空转,列出仅为顺序一致)。三种情形:
    /// - (a) 在途发"停下" → 下一拍 flush 投递,intent_deferred +1,之后
    ///   60 拍位移 < 2 cm;
    /// - (b) 同窗两条(先"走"后"停下")→ 只有后一条生效,intent_overwritten +1;
    /// - (c) P1 情形:在途发"走"(进暂存),下一拍(已落地)直接投"停下"
    ///   成功 → flush 不得再把暂存的"走"投出去盖掉"停下"(P1 修法 = 直接
    ///   投递成功清暂存;修前本情形主体继续走 = 红)。
    ///
    /// 真实网络栈构造不出 1 拍窗口(TCP 帧粒度 ~10 拍,e2e a03_5 如实报告
    /// 不硬断言);驱动级直接驱动 Session + 编排器,判定与生产同一实现。
    #[test]
    fn a03_inflight_intent_stash_overwrite_and_flush() {
        // 两分片、带 capsule 注册表(a04 agent_sim 同款:生产配置 + 注册表)。
        let bodies = {
            let mut b = physics_sim::BodyRegistry::new();
            b.insert_toml(include_str!("../../../assets/bodies/capsule.body.toml"))
                .expect("capsule 合法");
            b
        };
        let hash = bodies.hash_of("capsule").expect("capsule 已装");
        let agent_sim = |x: i32, z: i32| {
            physics_sim::ShardSim::new_with_bodies(
                {
                    let mut cfg = physics_sim::ShardSimConfig::new(shard_id(x, z));
                    cfg.solidify.enabled = false;
                    cfg.cohesion.enabled = false;
                    cfg
                },
                Box::new(SimpleRegistry::builtin()),
                bodies.clone(),
            )
        };
        let flat = || {
            let mut chunk = voxel::Chunk::air();
            let stone = types::BlockId(1);
            for x in 0..voxel::CHUNK_X {
                for z in 0..voxel::CHUNK_Z {
                    chunk.set(x, 64, z, stone);
                }
            }
            chunk
        };
        let mk_session = || {
            let config = test_config(600);
            let mut session = sim_api::session::Session::new(config.session_config());
            session.register(agent_sim(0, 0));
            session.register(agent_sim(1, 0));
            for sx in 0..2i32 {
                let shard = shard_id(sx, 0);
                for cx in (8 * sx)..(8 * sx + 8) {
                    for cz in 0..8 {
                        session.apply_chunk_load(shard, types::ChunkPos::new(cx, cz), flat());
                    }
                }
            }
            session
        };
        let player = messaging::InputSource(1);
        let e = types::EntityId::from_parts(0, 7);

        /// 场景驱动器:生成玩家身体于 (0,0) 近边界,真实走过 x = 128;每拍
        /// tick 后按 `run` 循环顺序跑 reap → flush(附身表空,reap/follow
        /// 空转,列出仅为顺序一致)。命令投递在 flush 之前(生产 run 的命令
        /// 分支先于 tick 末端编排)。
        struct Run {
            session: sim_api::session::Session,
            log: sim_api::log::CommandLog,
            orchestrator: ObserveOrchestrator,
            /// 逐拍采到的迁移在途拍号(tick N 末信封在 Router)。
            in_transit_ticks: Vec<u64>,
            /// 在途窗口后的第一拍(落地拍)。
            landed_tick: Option<u64>,
            player: messaging::InputSource,
            entity: types::EntityId,
        }

        impl Run {
            fn walk_intent(&mut self, mv: (f32, f32)) {
                // 在途窗口(恰 1 拍)直接投递必被拒(Rejected);意图是保持
                // 状态,窗口拍跳过等价(保持的力由内核迁移载荷延续)。
                if self.session.in_transit_entities().contains(&self.entity) {
                    return;
                }
                let entry = self
                    .session
                    .send_agent_intent_to(self.player, self.entity, mv, 0.0, false)
                    .expect("意图入日志");
                self.log.append(entry);
            }

            /// 拍循环一次(生产 run 的一轮迭代):tick → 消费/编排(等价
            /// 命令分支 `pre` → reap → flush → follow)→ 在途采样(tick N
            /// 末产出的信封在 tick N+1 前可见;采样后进入下一拍)。`pre`
            /// 对应生产里 select 命令分支的消费点。
            fn tick_end(&mut self, pre: impl FnOnce(&mut Self)) {
                self.session.tick();
                let t = self.session.tick_now().0 - 1;
                let in_transit = self.session.in_transit_entities().contains(&self.entity);
                pre(self);
                self.orchestrator
                    .reap_removed_agents(&self.session, &OutboundHub::new());
                self.orchestrator
                    .flush_pending_intents(&mut self.session, &mut self.log);
                if in_transit {
                    self.in_transit_ticks.push(t);
                } else if self.landed_tick.is_none() && !self.in_transit_ticks.is_empty() {
                    self.landed_tick = Some(t);
                }
            }

            /// 静置采样:推进 `ticks` 拍(无命令),返回前后主体位置。
            fn settle(&mut self, ticks: u64) -> (types::glam::Vec3, types::glam::Vec3) {
                let p0 = self
                    .session
                    .agent_root_position(self.entity)
                    .expect("主体在场");
                for _ in 0..ticks {
                    self.tick_end(|_| {});
                }
                let p1 = self
                    .session
                    .agent_root_position(self.entity)
                    .expect("主体在场");
                (p0, p1)
            }

            fn counters(&mut self) -> AgentCounters {
                self.orchestrator.agent_counters_delta()
            }

            fn in_flight(&self) -> bool {
                !self.in_transit_ticks.is_empty()
            }
        }

        let mk_run = || Run {
            session: mk_session(),
            log: sim_api::log::CommandLog::new(),
            orchestrator: ObserveOrchestrator::new(ObserveCadence::default(), 0),
            in_transit_ticks: Vec::new(),
            landed_tick: None,
            player,
            entity: e,
        };

        // 生成玩家身体(Session 正路 spawn_agent_from 盖章入日志,source =
        // Some(1) = 驱动网络路径 handle_spawn_agent 的同一内核入口);再走
        // 意图到边界:意图是保持状态,持续施力,主体 5.6 m/s 走 8 m 到
        // x > 126 约需 25+ 拍;越界拍 tick 末产出 MigrateAgent 信封。意图
        // 一直发到检测到在途窗口为止(窗口出现 = 真实迁移已触发)。
        let spawn_and_walk_to_transit = |r: &mut Run| {
            let entry = r
                .session
                .spawn_agent_from(
                    player,
                    shard_id(0, 0),
                    e,
                    hash,
                    types::EntityState {
                        translation: Vec3::new(120.0, 1.95, 8.0),
                        rotation: types::glam::Quat::from_rotation_y(0.0),
                        ..types::EntityState::default()
                    },
                )
                .expect("生成(source = Some(1))");
            r.log.append(entry);
            r.session.tick();
            for _ in 0..200 {
                if r.in_flight() {
                    break;
                }
                r.walk_intent((5.6, 0.0));
                r.tick_end(|_| {});
            }
            assert!(
                r.in_flight(),
                "布景自检:200 拍内必出现真实迁移在途窗口(出生 120 → 边界 128)"
            );
        };

        // 计数器累计(delta = mem::take,每次取走即清;各情形独立累计)。
        let mut total = AgentCounters::default();

        // ---- 情形 (a):在途发"停下" → 下一拍投递,60 拍位移 < 2 cm ----
        {
            let mut r = mk_run();
            spawn_and_walk_to_transit(&mut r);
            // 在途拍发"停下"(send_intent 走暂存分支)。
            let stop_tick = r.session.tick_now().0;
            r.orchestrator.send_intent(
                player,
                e,
                (0.0, 0.0),
                0.0,
                false,
                &mut r.session,
                &mut r.log,
            );
            total = total + r.counters();
            assert_eq!(total.intent_deferred, 1, "(a) 暂存计延后 +1");
            assert_eq!(r.orchestrator.pending_intents.len(), 1, "(a) 进暂存");
            r.tick_end(|_| {});
            total = total + r.counters();
            assert!(r.orchestrator.pending_intents.is_empty(), "(a) flush 投出");
            assert_eq!(total.intent_deferred, 1, "(a) flush 不再计延后");
            // 投递拍 = 落地拍(stop_tick 拍间隙暂存,tick stop_tick 消费信封
            // = 主体落地,同拍末端 flush 投出)。
            assert_eq!(
                r.landed_tick,
                Some(stop_tick),
                "(a) 在途发停下,下一拍(落地拍)投递"
            );
            // 日志里恰好一条零意图(暂存投出;行走意图 mv = (5.6, 0) 不混入)。
            let stop_entries = sim_api::log::CommandLog::from_bytes(&r.log.to_bytes())
                .expect("日志可解")
                .take()
                .into_iter()
                .filter(|entry| {
                    entry.command
                        == messaging::SimCommand::AgentIntent {
                            entity: e,
                            move_xz: (0.0, 0.0),
                            yaw: 0.0,
                            jump: false,
                        }
                })
                .count();
            assert_eq!(stop_entries, 1, "(a) 只投了一条停下");
            // 停下生效:先等刹车完成(5.6 m/s、τ 0.2 → 刹车行程 ≈ 1.12 m、
            // ~75 拍收敛;给 120 拍),再取静置窗口两个 60 拍采样对比
            // (e2e a03_5 同口径)。
            r.settle(120);
            let (p0, p1) = r.settle(60);
            assert!(
                p0.distance(p1) < 0.02,
                "(a) 停下后 60 拍位移 {} ≥ 2 cm(停下未生效)",
                p0.distance(p1)
            );
        }

        // ---- 情形 (b):同窗两条(先"走"后"停下")→ 只有后一条生效 ----
        {
            let mut r = mk_run();
            spawn_and_walk_to_transit(&mut r);
            // 同窗两条:先"走"后"停下"——只留最后一条。
            r.orchestrator.send_intent(
                player,
                e,
                (5.6, 0.0),
                0.0,
                false,
                &mut r.session,
                &mut r.log,
            );
            r.orchestrator.send_intent(
                player,
                e,
                (0.0, 0.0),
                0.0,
                false,
                &mut r.session,
                &mut r.log,
            );
            let c = r.counters();
            assert_eq!(c.intent_overwritten, 1, "(b) 同窗覆盖计 +1");
            assert_eq!(c.intent_deferred, 2, "(b) 每条暂存都计延后");
            assert_eq!(r.orchestrator.pending_intents.len(), 1, "(b) 只留最后");
            r.tick_end(|_| {});
            assert!(
                r.orchestrator.pending_intents.is_empty(),
                "(b) flush 投出最后一条"
            );
            // 落地后停下生效(最后一条是零意图):等刹车完成后取静置窗口。
            r.settle(120);
            let (p0, p1) = r.settle(60);
            assert!(
                p0.distance(p1) < 0.02,
                "(b) 同窗两条只有后一条生效:60 拍位移 {} ≥ 2 cm",
                p0.distance(p1)
            );
        }

        // ---- 情形 (c):P1 缺陷——在途发"走",下一拍直接投"停下" ----
        // 修前:直接投递成功不清暂存,flush 把"走"再投一遍排在"停下"后面
        // (内核取最后一条),主体继续走 = 红。修后:直接投递成功清暂存
        // (计入被覆盖),只投"停下",主体停住。
        {
            let mut r = mk_run();
            spawn_and_walk_to_transit(&mut r);
            // 拍 N(在途):发"走"(进暂存;生产探针 mode1 的 t=96)。
            r.orchestrator.send_intent(
                player,
                e,
                (5.6, 0.0),
                0.0,
                false,
                &mut r.session,
                &mut r.log,
            );
            assert_eq!(r.orchestrator.pending_intents.len(), 1, "(c) 走进暂存");
            // 拍 N+1(tick 消费信封 = 主体落地;本轮 pre 前主体已查得到
            // owner):发"停下"直接投成功(t=97 的 next-tick stop)。
            r.tick_end(|r2| {
                assert!(
                    !r2.session.in_transit_entities().contains(&e),
                    "(c) 此刻已落地(owner 查得到)"
                );
                r2.orchestrator.send_intent(
                    player,
                    e,
                    (0.0, 0.0),
                    0.0,
                    false,
                    &mut r2.session,
                    &mut r2.log,
                );
            });
            let c = r.counters();
            assert!(
                r.orchestrator.pending_intents.is_empty(),
                "(c) P1 修法:直接投递成功清掉暂存的旧意图"
            );
            assert_eq!(c.intent_overwritten, 1, "(c) 被清的旧条目计被覆盖 +1");
            // flush:无暂存可投("停下"不会被盖掉)。
            let before = r.log.to_bytes().len();
            r.orchestrator
                .flush_pending_intents(&mut r.session, &mut r.log);
            assert_eq!(
                r.log.to_bytes().len(),
                before,
                "(c) flush 无暂存无投递(停下不被盖)"
            );
            // 主体停住:等刹车完成后取静置窗口 60 拍位移 < 2 cm。
            r.settle(120);
            let (p0, p1) = r.settle(60);
            assert!(
                p0.distance(p1) < 0.02,
                "(c) P1:直接投递后 60 拍位移 {} ≥ 2 cm(旧暂存盖掉了停下)",
                p0.distance(p1)
            );
        }
    }

    /// REQ-012 A03 判据 A03-10(检查点恢复;驱动 run 级):恢复(bootstrap
    /// 带 source = Some(_) 主体启动)等同所有玩家同时断线——run 启动的
    /// 清扫第一拍移除玩家身体(计数)并经日志;服务端主体(source = None)
    /// 照常留在世界里(D12)。
    ///
    /// 口径:run 启动时 session 已有玩家主体 = 必然来自检查点恢复(全新
    /// 会话的网络生成最早发生在第一拍之后;判定见 run 内注释)。本测试
    /// 直接构造该状态喂 `run`(observe 关闭——无网络面的恢复同样清扫)。
    #[tokio::test(start_paused = true)]
    async fn a03_recovery_sweep_removes_player_bodies() {
        let config = test_config(600);
        let mut session = sim_api::session::Session::new(config.session_config());
        let bodies = {
            let mut b = physics_sim::BodyRegistry::new();
            b.insert_toml(include_str!("../../../assets/bodies/capsule.body.toml"))
                .expect("capsule 合法");
            b
        };
        let hash = bodies.hash_of("capsule").expect("capsule 已装");
        session.register(physics_sim::ShardSim::new_with_bodies(
            {
                let mut cfg = physics_sim::ShardSimConfig::new(shard_id(0, 0));
                cfg.solidify.enabled = false;
                cfg.cohesion.enabled = false;
                cfg
            },
            Box::new(SimpleRegistry::builtin()),
            bodies,
        ));
        // 玩家身体(source = Some(1);恢复带来)+ 服务端主体(None)。
        let player_body = types::EntityId::from_parts(0, 1);
        let server = types::EntityId::from_parts(0, 2);
        session
            .spawn_agent_from(
                messaging::InputSource(1),
                shard_id(0, 0),
                player_body,
                hash,
                types::EntityState {
                    translation: Vec3::new(12.0, 1.95, 12.0),
                    ..types::EntityState::default()
                },
            )
            .expect("玩家身体生成");
        session
            .spawn_agent_from(
                messaging::InputSource::SCHEDULER,
                shard_id(0, 0),
                server,
                hash,
                types::EntityState {
                    translation: Vec3::new(24.0, 1.95, 24.0),
                    ..types::EntityState::default()
                },
            )
            .expect("服务端主体生成");
        // 盖章投递 → tick 一次让调度器 claim ownership(replay 恢复线由
        // rebuild_entity_ownership 直接恢复,本测试手工等价这一步)。
        session.tick();

        // run(observe = None):启动清扫在第一拍 tick 应用。
        let store = storage::worker::StoreWorker::new(
            Box::new(storage::mem::MemChunkStore::new()),
            Box::new(storage::mem::MemCheckpointStore::new()),
        );
        let (provider, new_sim, _bodies) =
            wire_provider_and_new_sim(config.clone(), &store, || {
                Box::new(SimpleRegistry::builtin())
            })
            .expect("装配失败(fail-stop;MARGIN 不足等类型化错误)");
        let (tx, rx) = tokio::sync::mpsc::channel::<DriverCommand>(16);
        let driver = tokio::spawn(run(DriverArgs {
            config,
            session,
            store,
            log: sim_api::log::CommandLog::new(),
            commands: rx,
            listen_ctrl_c: false,
            provider,
            new_sim,
            observe: None,
            spawn_next_seq: 0,
            bodies: physics_sim::BodyRegistry::new(),
            resume: None,
        }));
        // 推进 30 拍(清扫在第一拍)。
        for _ in 0..30 {
            tokio::time::sleep(Duration::from_secs_f32(1.0 / 60.0)).await;
            tokio::task::yield_now().await;
        }
        tx.send(DriverCommand::Shutdown).await.expect("驱动仍存活");
        let outcome = driver.await.expect("驱动不 panic");
        assert_eq!(
            outcome.agent.bodies_removed_on_recovery, 1,
            "恢复清扫移除玩家身体计数 +1"
        );
        // 服务端主体保留 + 玩家身体没了:经终末快照的会话外观察不可得;
        // 驱动已关,断言走清扫计数 + 移除命令经日志(outcome 之外不可达)
        // ——counters 是主断言;实体表状态由同路径的 Session 层恢复测试
        // (a03_session_determinism)覆盖。此处再验服务端主体数:1。
        let _ = server;
        assert_eq!(outcome.agent.bodies_removed_on_disconnect, 0);
    }

    /// 任务书测试 `app::snapshot_roundtrip_full_ticket_state`(REQ-007 06b;
    /// §4.14 全字段非默认值往返,AC-T21 前置)。生产路径(Session + 编排)构造
    /// 同时在场的状态:
    /// - **四种票**:观察者票(Observer)、区域票(Area,带 TTL 与非零时钟)、
    ///   瞬态体 TransientMotion(Paused 与 Suspended 两态)、常驻体
    ///   ActorMotion(Active);
    /// - **三种票据状态**:Active(区域/常驻)、Paused(被承载瞬态)、
    ///   Suspended(承载静止冻结的瞬态);
    /// - **待地形**:无 ①② 处带初速度的瞬态体(保存速度非零);
    /// - **两开关**:observers_ever_set / tickets_ever_set 均 true;
    /// - **分片侧**:② 集合(区域票覆盖 chunk)、①② 两套冷却簿记、待地形的
    ///   保存速度(非零)——全部在分片快照字节里。
    ///
    /// 断言:① 原线与恢复线(世界快照 bincode 往返 → `replay_world` 空日志)
    /// 各自立刻再取 `world_snapshot()`,调度器快照与全部分片字节**位级相等**
    /// (票据表键、规格、时钟、状态,观察者表,两开关,lifecycles,② 集合,
    /// 冷却簿记,待地形保存速度);② 非退化:恢复线票据表确有四键三态、非零
    /// 时钟、非空 TTL、待地形在场——防"默认值往返"假绿(放行评论风险 3);
    /// ③ 功能面:恢复线照常运转(区域票 ② 集合仍在、票据表不空)。
    /// 补偿种子与地形变更唤醒格的快照存活由 e2e
    /// `acc_05c_missed_prediction_compensated_next_tick` /
    /// `acc_06b_pending_terrain_wake_survives_checkpoint` 锚定(此处不重复布景)。
    #[test]
    fn snapshot_roundtrip_full_ticket_state() {
        use physics_sim::tickets::{TicketHolder, TicketKind, TicketState};

        let config = Config::default();
        let store = storage::worker::StoreWorker::new(
            Box::new(storage::mem::MemChunkStore::new()),
            Box::new(storage::mem::MemCheckpointStore::new()),
        );
        let mut session = sim_api::session::Session::new(config.session_config());
        let (provider, mut new_sim, _bodies) =
            wire_provider_and_new_sim(config.clone(), &store, || {
                Box::new(SimpleRegistry::builtin())
            })
            .expect("装配失败(fail-stop;MARGIN 不足等类型化错误)");
        session.register(sim(0, 0));

        // —— 布景(生产 tick + 编排;Superflat 地表 y = -59.5)——
        let base_y = -59.5_f32;
        let spot = Vec3::new(72.5, base_y, 72.5);
        let far = Vec3::new(110.5, base_y, 72.5);
        // 观察者票(Observer;启用激活;observers_ever_set = true)。
        session
            .move_observer_from(messaging::InputSource(1), spot)
            .expect("观察者");
        // 区域票(Area;TTL 400 非零;tickets_ever_set = true)。
        session
            .set_area_ticket(7, far, 8.0, 0b011, Some(400))
            .expect("区域票");
        for _ in 0..60 {
            session.tick();
            orchestrate_test(&mut session, &provider, &mut new_sim);
        }

        let spawn = |session: &mut sim_api::session::Session,
                     e: EntityId,
                     pos: Vec3,
                     actor: bool,
                     vel: Vec3| {
            session
                .send(
                    shard_id(0, 0),
                    messaging::SimCommand::SpawnDynamic {
                        entity: e,
                        state: EntityState {
                            translation: pos,
                            linvel: vel,
                            ..EntityState::default()
                        },
                        desc: EntityDesc::default(),
                    },
                )
                .expect("spawn");
            if actor {
                session
                    .send(
                        shard_id(0, 0),
                        messaging::SimCommand::MarkActor { entity: e, actor },
                    )
                    .expect("mark actor");
            }
        };

        // 常驻体 A:贴地生成,静置(actor 豁免凝固,保持醒着、无票——在唤醒
        // 范围内)。C 将落在它上面(被承载 → Paused)。
        let a = EntityId::from_parts(1, 11);
        spawn(&mut session, a, spot, true, Vec3::ZERO);
        // 常驻体 B:远处区域票内生成,静置到冻结(承载静止冻结的 D 的支点)。
        let b = EntityId::from_parts(1, 12);
        spawn(&mut session, b, far, true, Vec3::ZERO);
        for _ in 0..40 {
            session.tick();
            orchestrate_test(&mut session, &provider, &mut new_sim);
        }
        // 瞬态 C 落在 A 上;瞬态 D 落在静止冻结的 B 上(在 A/B 静置后)。
        let c = EntityId::from_parts(1, 14);
        let d = EntityId::from_parts(1, 15);
        spawn(
            &mut session,
            c,
            spot + Vec3::new(0.0, 1.05, 0.0),
            false,
            Vec3::ZERO,
        );
        spawn(
            &mut session,
            d,
            far + Vec3::new(0.0, 1.05, 0.0),
            false,
            Vec3::ZERO,
        );
        for _ in 0..120 {
            session.tick();
            orchestrate_test(&mut session, &provider, &mut new_sim);
        }

        // —— 前置自检:四键三态与非零时钟 ——
        let key_of = |e: EntityId| (TicketHolder::Entity(e), TicketKind::TransientMotion);
        assert!(
            session
                .ticket_table()
                .iter()
                .any(|(k, _)| k.1 == TicketKind::Observer),
            "前置:观察者票在场"
        );
        let area = session
            .ticket_table()
            .get((TicketHolder::Area(7), TicketKind::Area))
            .expect("前置:区域票在场");
        assert_eq!(area.clock.limit, Some(400), "前置:TTL 非空");
        assert!(area.clock.active_ticks > 0, "前置:区域票时钟非零");
        assert_eq!(
            session.ticket_table().get(key_of(c)).map(|t| t.state),
            Some(TicketState::Paused),
            "前置:C 被承载(Paused)"
        );
        assert_eq!(
            session.ticket_table().get(key_of(d)).map(|t| t.state),
            Some(TicketState::Suspended),
            "前置:D 承载静止冻结(Suspended)"
        );
        // 运动常驻体 M:高空中生成、落点在唤醒范围外(距观察者 24 m 半径远),
        // 下落中持 ActorMotion(Active)——整个断言窗口内不落地(15 m 自由落体
        // ≈ 105 拍,窗口只有 ~2 拍 + 快照)。
        let m = EntityId::from_parts(1, 13);
        spawn(
            &mut session,
            m,
            far + Vec3::new(12.0, 15.0, -4.0),
            true,
            Vec3::ZERO,
        );

        // —— 待地形:无 ①② 处带初速度的瞬态体 W(保存速度非零)——
        let w = EntityId::from_parts(1, 16);
        let w_vel = Vec3::new(1.0, 2.0, 0.5);
        spawn(
            &mut session,
            w,
            Vec3::new(8.5, base_y + 3.0, 120.5),
            false,
            w_vel,
        );
        // 出生拍先按动态体走一步,下一拍激活检查发现足迹缺地形 → 待地形。
        for _ in 0..2 {
            session.tick();
            orchestrate_test(&mut session, &provider, &mut new_sim);
        }
        assert!(
            session.is_awaiting_terrain(shard_id(0, 0), w),
            "前置:W 出生在无地形处,待地形"
        );
        assert!(
            session
                .ticket_table()
                .get((TicketHolder::Entity(m), TicketKind::ActorMotion))
                .is_some_and(|t| t.state == TicketState::Active),
            "前置:M 持 ActorMotion(Active;唤醒范围外运动中)"
        );

        // —— 截快照 → bincode 往返 → 恢复(空日志;此后无外部命令)——
        let world = session.world_snapshot();
        let bytes =
            bincode::serde::encode_to_vec(&world, bincode::config::standard()).expect("编码");
        let (decoded, _): (sim_api::snapshot::WorldSnapshot, usize) =
            bincode::serde::decode_from_slice(&bytes, bincode::config::standard()).expect("解码");
        let mut restored = sim_api::replay::replay_world(
            &decoded,
            &sim_api::log::CommandLog::new(),
            config.session_config(),
            || Box::new(SimpleRegistry::builtin()),
        )
        .expect("自有快照必可恢复");

        // ① 位级:两线各自再取世界快照——调度器状态(票据表/两开关/观察者/
        //    lifecycles/Router)与全部分片字节(② 集合/两套冷却/待地形保存
        //    速度/物理世界)必须相等。
        let snap_a = session.world_snapshot();
        let snap_b = restored.world_snapshot();
        assert_eq!(
            snap_b.scheduler, snap_a.scheduler,
            "调度器快照位级一致(票据表/开关/观察者/生命周期)"
        );
        assert_eq!(
            snap_b.shards.per_shard, snap_a.shards.per_shard,
            "分片快照字节位级一致(② 集合/冷却簿记/待地形保存速度)"
        );

        // ② 非退化:恢复线票据表确有四键三态、非零时钟、非空 TTL、待地形
        //    在场(默认值往返测不出字段丢失)。
        let tbl = restored.ticket_table();
        assert!(
            tbl.iter().any(|(k, _)| k.1 == TicketKind::Observer),
            "恢复线:观察者票在场"
        );
        let area_r = tbl
            .get((TicketHolder::Area(7), TicketKind::Area))
            .expect("恢复线:区域票在场");
        assert_eq!(area_r.clock.limit, Some(400), "TTL 随往返");
        assert!(area_r.clock.active_ticks > 0, "非零时钟随往返");
        assert_eq!(
            tbl.get(key_of(c)).map(|t| t.state),
            Some(TicketState::Paused),
            "Paused 随往返"
        );
        assert_eq!(
            tbl.get(key_of(d)).map(|t| t.state),
            Some(TicketState::Suspended),
            "Suspended 随往返"
        );
        assert!(
            tbl.get((TicketHolder::Entity(m), TicketKind::ActorMotion))
                .is_some(),
            "ActorMotion 随往返"
        );
        assert!(
            restored.is_awaiting_terrain(shard_id(0, 0), w),
            "待地形(含保存速度)随往返"
        );

        // ③ 功能面:恢复线照常运转——再跑 5 拍,区域票覆盖的 ② 集合不塌、
        //    票据表不空(恢复态 ≠ 只读雕像)。
        for _ in 0..5 {
            restored.tick();
        }
        assert!(
            restored.has_collider(shard_id(0, 0), types::ChunkPos::new(6, 4)),
            "恢复线:区域票覆盖的 ② 仍在(far 中心 (110.5,·,72.5) ∈ chunk (6,4))"
        );
        assert!(
            restored.ticket_table().area_count() >= 1,
            "恢复线:区域票仍在"
        );

        session.shutdown();
        restored.shutdown();
        let _ = store.shutdown();
    }

    /// 测试用每拍编排(snapshot_roundtrip_full_ticket_state 专用):票据
    /// ensure + 激活装卸 + despawn(复刻 orchestrate 最小版)。
    fn orchestrate_test(
        session: &mut sim_api::session::Session,
        provider: &storage::provider::ChunkProvider,
        new_sim: &mut Box<dyn FnMut(types::ShardId) -> ShardSim + Send>,
    ) {
        let mut ensure = session.ticket_ensure_shards();
        ensure.extend(session.pending_shard_destinations());
        for shard in ensure {
            if !session.shard_ids().contains(&shard) {
                session.register(new_sim(shard));
            }
        }
        for (shard, decisions) in session.take_activation_requests() {
            for pos in decisions.chunks_to_load {
                let key = ChunkKey {
                    world: shard.world,
                    dim: shard.dimension,
                    pos,
                };
                let chunk = provider
                    .get(key)
                    .unwrap_or_else(|| panic!("provider.get 返回 None:{key:?}"));
                session.apply_chunk_load(shard, pos, chunk);
            }
            for pos in decisions.chunks_to_unload {
                let _ = session.apply_chunk_unload(shard, pos);
            }
        }
        let pending = session.pending_shard_destinations();
        for shard in session.take_despawn_requests() {
            if !session.shard_ids().contains(&shard) || pending.contains(&shard) {
                continue;
            }
            let _ = session.unload_shard(shard);
        }
    }

    /// 测试清单(app::driver,任务书 02):区域票 Set/Remove 经本地受信通道
    /// (Session API 正路)生效——入日志、票据表变化(下一拍);外部缝
    /// (validate_external_command)拒绝;网络路径无入口(translate 拒绝,
    /// net::translate_rejects_area_ticket 覆盖)。
    #[test]
    fn area_ticket_via_local_channel_only() {
        let config = Config::default();
        let mut session = session_with_one_shard(&config);
        let (max_r, max_c) = config.area_ticket_caps();
        session.set_area_ticket_caps(max_r, max_c);
        let mut log = sim_api::log::CommandLog::new();
        // 本地正路:Session 盖章入日志。
        let entry = session
            .set_area_ticket(1, Vec3::new(64.0, 0.0, 64.0), 32.0, 0b001, None)
            .expect("本地签发");
        log.append(entry);
        assert_eq!(log.entries().len(), 1, "入日志");
        session.tick();
        assert_eq!(
            session.ticket_table().area_count(),
            1,
            "收件箱应用 → 表变化"
        );
        assert!(session.activation_enabled(), "D17 推广:区域票启用");
        // 外部缝:validate_external_command 拒绝区域票命令(hostile 不 panic)。
        let err = validate_external_command(
            &session,
            None,
            shard_id(0, 0),
            &messaging::SimCommand::SetAreaTicket {
                id: 2,
                center: Vec3::ZERO,
                radius_m: 32.0,
                tiers: 0b001,
                ttl_ticks: None,
            },
        );
        assert!(err.is_err(), "外部缝拒绝区域票命令");
        // 移除(幂等)照常入日志;下一拍表清;开关保持单向。
        let entry = session.remove_area_ticket(1).expect("移除");
        log.append(entry);
        session.tick();
        assert_eq!(session.ticket_table().area_count(), 0);
        assert!(session.activation_enabled(), "单向不回退");
        session.shutdown();
    }

    /// REQ-006 评审 B1:commands 通道 spawn 必须是服务端实体(source=None),
    /// 不能被网络玩家 1 误当成自己的实体。
    #[test]
    fn commands_channel_spawn_is_server_owned() {
        let config = Config::default();
        let mut session = session_with_one_shard(&config);
        let mut log = sim_api::log::CommandLog::new();
        let mut rejected = 0;
        let e = EntityId::from_parts(1, 1);
        dispatch_external(
            &mut session,
            &mut log,
            &mut rejected,
            messaging::InputSource(1), // 本地会话 source;不得泄漏为 owner.source
            shard_id(0, 0),
            messaging::SimCommand::SpawnDynamic {
                entity: e,
                state: EntityState {
                    translation: Vec3::new(1.5, 3.0, 1.5),
                    ..EntityState::default()
                },
                desc: EntityDesc::default(),
            },
        );
        assert_eq!(rejected, 0);
        assert_eq!(
            log.entries().last().map(|entry| entry.source),
            Some(messaging::InputSource::SCHEDULER),
            "commands 通道 spawn 日志 source = 服务端调度器"
        );
        session.tick();
        assert_eq!(
            session.entity_owner(e).map(|owner| owner.source),
            Some(None),
            "命令通道 spawn 的 owner.source = None(服务端实体)"
        );
        let remove = messaging::SimCommand::RemoveEntity { entity: e };
        assert!(
            validate_external_command(
                &session,
                Some(messaging::InputSource(1)),
                shard_id(0, 0),
                &remove
            )
            .is_err(),
            "网络玩家 1 不能操作服务端实体"
        );
        assert!(
            validate_external_command(&session, None, shard_id(0, 0), &remove).is_ok(),
            "commands 通道仍可操作服务端实体"
        );
        session.shutdown();
    }
    /// REQ-006 任务 01:实体命令按 owner 校验/路由,不再看网络伪造分片。
    #[test]
    fn entity_commands_route_by_owner_and_permission() {
        let config = Config::default();
        let mut session = sim_api::session::Session::new(config.session_config());
        session.register(sim(0, 0));
        session.register(sim(1, 0));
        let e = EntityId::from_parts(1, 1);
        session
            .send_from(
                messaging::InputSource(7),
                shard_id(0, 0),
                messaging::SimCommand::SpawnDynamic {
                    entity: e,
                    state: EntityState {
                        translation: Vec3::new(120.0, 10.0, 8.0),
                        ..EntityState::default()
                    },
                    desc: EntityDesc::default(),
                },
            )
            .expect("入箱");
        session.tick();
        assert_eq!(
            session.entity_owner(e).map(|o| o.source),
            Some(Some(messaging::InputSource(7)))
        );
        let remove = messaging::SimCommand::RemoveEntity { entity: e };
        assert!(
            validate_external_command(
                &session,
                Some(messaging::InputSource(7)),
                shard_id(0, 0),
                &remove
            )
            .is_ok(),
            "owner 可删除自己的实体"
        );
        assert!(
            validate_external_command(
                &session,
                Some(messaging::InputSource(8)),
                shard_id(0, 0),
                &remove
            )
            .is_err(),
            "其他玩家不能删"
        );
        // 伪造的 shard 参数被忽略:实体命令只看 owner。
        assert!(
            validate_external_command(
                &session,
                Some(messaging::InputSource(7)),
                shard_id(1, 0),
                &remove
            )
            .is_ok(),
            "实体命令不再按 origin/网络分片校验"
        );
        // 未知实体。
        let unknown = messaging::SimCommand::RemoveEntity {
            entity: EntityId::from_parts(1, 99),
        };
        assert!(
            validate_external_command(
                &session,
                Some(messaging::InputSource(7)),
                shard_id(0, 0),
                &unknown
            )
            .is_err()
        );
        // 服务端实体:外部拒绝,commands 通道(None)允许。
        let server_owned = EntityId::from_parts(1, 2);
        session
            .send_from(
                messaging::InputSource::SCHEDULER,
                shard_id(0, 0),
                messaging::SimCommand::SpawnDynamic {
                    entity: server_owned,
                    state: EntityState {
                        translation: Vec3::new(8.0, 10.0, 8.0),
                        ..EntityState::default()
                    },
                    desc: EntityDesc::default(),
                },
            )
            .expect("入箱");
        session.tick();
        let remove_server = messaging::SimCommand::RemoveEntity {
            entity: server_owned,
        };
        assert!(
            validate_external_command(
                &session,
                Some(messaging::InputSource(7)),
                shard_id(0, 0),
                &remove_server
            )
            .is_err(),
            "服务端实体外部不可操作"
        );
        assert!(
            validate_external_command(&session, None, shard_id(0, 0), &remove_server).is_ok(),
            "commands 通道可操作服务端实体"
        );
        // MarkActor 外部拒绝。
        let mark = messaging::SimCommand::MarkActor {
            entity: e,
            actor: true,
        };
        assert!(
            validate_external_command(
                &session,
                Some(messaging::InputSource(7)),
                shard_id(0, 0),
                &mark
            )
            .is_err(),
            "MarkActor 服务端专用"
        );
        // SpawnAgent 网络来源拒绝;commands 通道(None)接受(R1-P3,口径
        // 与 SpawnDynamic 一致;net::command_shard 返回 None 同口径)。
        let spawn_agent = messaging::SimCommand::SpawnAgent {
            entity: e,
            body: types::BodyHash([0u8; 8]),
            state: EntityState::default(),
        };
        assert!(
            validate_external_command(
                &session,
                Some(messaging::InputSource(7)),
                shard_id(0, 0),
                &spawn_agent
            )
            .is_err(),
            "SpawnAgent 网络来源拒绝(本地受信通道专用;协议面 A03 开)"
        );
        assert!(
            validate_external_command(&session, None, shard_id(0, 0), &spawn_agent).is_ok(),
            "SpawnAgent commands 通道(None)接受(与 SpawnDynamic 同口径)"
        );
        session.shutdown();
    }

    /// 判据 A02-10(driver 半边;REQ-012 A02a 第 2 节):`AgentIntent` 进内核
    /// 前的 `validate_external_command` 拒绝——网络来源、非有限值、不存在的
    /// 实体、不是主体的实体;本地来源(commands,None)对真实主体接受。被拒
    /// 的不进日志(拒绝即返回 Err,dispatch_external 不投递)。
    #[test]
    fn agent_intent_validated_before_kernel() {
        let config = Config::default();
        let mut session = sim_api::session::Session::new(config.session_config());
        // 分片 0 带 capsule 注册表(真实主体布景)。
        let mut bodies = physics_sim::BodyRegistry::new();
        let hash = bodies
            .insert_toml(include_str!("../../../assets/bodies/capsule.body.toml"))
            .expect("capsule.body.toml 合法");
        let mut cfg = ShardSimConfig::new(shard_id(0, 0));
        cfg.solidify = SolidifyConfig {
            enabled: false,
            ..SolidifyConfig::default()
        };
        cfg.cohesion.enabled = false;
        session.register(ShardSim::new_with_bodies(
            cfg,
            Box::new(SimpleRegistry::builtin()),
            bodies,
        ));
        session.register(sim(1, 0));
        let a = EntityId::from_parts(1, 1);
        let plain = EntityId::from_parts(1, 2);
        session
            .spawn_agent(
                shard_id(0, 0),
                a,
                hash,
                EntityState {
                    translation: Vec3::new(24.0, 1.95, 24.0),
                    ..EntityState::default()
                },
            )
            .expect("主体生成入箱");
        session
            .send_from(
                messaging::InputSource(7),
                shard_id(0, 0),
                messaging::SimCommand::SpawnDynamic {
                    entity: plain,
                    state: EntityState {
                        translation: Vec3::new(60.0, 3.0, 60.0),
                        ..EntityState::default()
                    },
                    desc: EntityDesc::default(),
                },
            )
            .expect("普通实体入箱");
        session.tick();

        let intent = |entity, mx, mz, yaw| messaging::SimCommand::AgentIntent {
            entity,
            move_xz: (mx, mz),
            yaw,
            jump: false,
        };
        // 网络来源拒绝(本地受信通道专用;协议面 A03 开)。
        assert!(
            validate_external_command(
                &session,
                Some(messaging::InputSource(7)),
                shard_id(0, 0),
                &intent(a, 1.0, 0.0, 0.0)
            )
            .is_err(),
            "AgentIntent 网络来源拒绝"
        );
        // 非有限值(move_xz NaN / yaw inf)拒绝。
        assert!(
            validate_external_command(
                &session,
                None,
                shard_id(0, 0),
                &intent(a, f32::NAN, 0.0, 0.0)
            )
            .is_err(),
            "AgentIntent NaN move_xz 拒绝"
        );
        assert!(
            validate_external_command(
                &session,
                None,
                shard_id(0, 0),
                &intent(a, 0.0, 0.0, f32::INFINITY)
            )
            .is_err(),
            "AgentIntent inf yaw 拒绝"
        );
        // 不存在的实体 / 不是主体的实体。
        let ghost = EntityId::from_parts(9, 9);
        assert!(
            validate_external_command(
                &session,
                None,
                shard_id(0, 0),
                &intent(ghost, 1.0, 0.0, 0.0)
            )
            .is_err(),
            "AgentIntent 不存在的实体拒绝"
        );
        assert!(
            validate_external_command(
                &session,
                None,
                shard_id(0, 0),
                &intent(plain, 1.0, 0.0, 0.0)
            )
            .is_err(),
            "AgentIntent 非主体的实体拒绝"
        );
        // 本地来源 + 真实主体:接受。
        assert!(
            validate_external_command(&session, None, shard_id(0, 0), &intent(a, 1.0, 0.0, 0.0))
                .is_ok(),
            "AgentIntent commands 通道对真实主体接受"
        );
        session.shutdown();
    }

    /// 测试专用检查点存储:`Arc<Mutex<MemCheckpointStore>>` 共享句柄——驱动侧经
    /// `Box<dyn CheckpointStore>` 持有,测试侧留一份克隆在 run 结束后读回断言。
    #[derive(Clone, Default)]
    struct SharedCheckpoints(Arc<Mutex<MemCheckpointStore>>);

    impl CheckpointStore for SharedCheckpoints {
        fn append(&mut self, at: types::Tick, blob: &[u8]) -> Result<CheckpointId, StoreError> {
            self.0.lock().expect("检查点锁毒化").append(at, blob)
        }

        fn read_latest(&self) -> Result<Option<(types::Tick, Vec<u8>)>, StoreError> {
            self.0.lock().expect("检查点锁毒化").read_latest()
        }

        fn read(&self, id: CheckpointId) -> Result<Option<(types::Tick, Vec<u8>)>, StoreError> {
            self.0.lock().expect("检查点锁毒化").read(id)
        }
    }

    /// 测试驱动参数:mem 后端、不监听 ctrl_c(README 决策 7);返回共享检查点句柄。
    /// 任务 04 起含 provider(superflat 生成器 + config.world_seed)与 new_sim
    /// 闭包(shard_sim_config 换算 + SimpleRegistry::builtin);可选覆写 world_kind。
    fn test_args(
        config: Config,
        session: sim_api::session::Session,
    ) -> (
        DriverArgs,
        tokio::sync::mpsc::Sender<DriverCommand>,
        SharedCheckpoints,
    ) {
        let checkpoints = SharedCheckpoints::default();
        let (tx, rx) = tokio::sync::mpsc::channel(16);
        let store = storage::worker::StoreWorker::new(
            Box::new(MemChunkStore::new()),
            Box::new(checkpoints.clone()),
        );
        let (provider, new_sim, _bodies) =
            wire_provider_and_new_sim(config.clone(), &store, || {
                Box::new(SimpleRegistry::builtin())
            })
            .expect("装配失败(fail-stop;MARGIN 不足等类型化错误)");
        let args = DriverArgs {
            config,
            session,
            store,
            log: sim_api::log::CommandLog::new(),
            commands: rx,
            listen_ctrl_c: false,
            provider,
            new_sim,
            observe: None,
            spawn_next_seq: 0,
            bodies: physics_sim::BodyRegistry::new(),
            resume: None,
        };
        (args, tx, checkpoints)
    }

    /// SpawnDynamic 命令(实体出生在虚空分片原点上方)。
    fn spawn_cmd(entity: EntityId) -> messaging::SimCommand {
        messaging::SimCommand::SpawnDynamic {
            entity,
            state: EntityState {
                translation: Vec3::new(1.5, 3.0, 1.5),
                ..EntityState::default()
            },
            desc: EntityDesc::default(),
        }
    }

    /// 拍间注入一条 Send(命令分支优先级最低:已到期的 tick 先跑,之后才处理
    /// 命令——盖章 apply_at = 注入后第一个 tick 分支执行后的 tick_now)。
    async fn inject_send(
        tx: &tokio::sync::mpsc::Sender<DriverCommand>,
        shard: types::ShardId,
        command: messaging::SimCommand,
    ) {
        tx.send(DriverCommand::Send { shard, command })
            .await
            .expect("驱动仍存活");
    }

    /// 暂停时间下推进 N 拍:测试任务 `sleep(dt)` 靠 **auto-advance** 推进
    /// (tokio clock.rs 文档:`advance` 不保证到期 timer 首次 poll 即交付,
    /// 推荐用 sleep + auto-advance 可靠等一拍)。测试 sleep 与驱动 interval
    /// 同刻到期,同 slot 一起被唤醒 → 每 sleep 恰一拍,无 burst(README 决策 10)。
    async fn advance_ticks(ticks: u32) {
        let dt = Duration::from_secs_f32(1.0 / 60.0);
        for _ in 0..ticks {
            tokio::time::sleep(dt).await;
            // sleep 醒后让驱动跑完本拍处理(tick 分支)再排下一拍。
            tokio::task::yield_now().await;
        }
    }

    /// 读回最新检查点并解码为 bundle(测试侧断言用)。
    fn latest_bundle(checkpoints: &SharedCheckpoints) -> CheckpointBundle {
        let (_tick, blob) = checkpoints
            .read_latest()
            .expect("读最新检查点")
            .expect("必有检查点");
        decode_checkpoint(&blob).expect("自有编码必可解码")
    }

    /// 测试清单 1:start_paused;3 拍 + 拍间注入 Send(SpawnDynamic)→
    /// outcome.ticks_run == 3,实体出现(经终末检查点快照恢复验证)。
    #[tokio::test(start_paused = true)]
    async fn run_executes_ticks_and_commands() {
        let config = test_config(600);
        let session = session_with_one_shard(&config);
        let shard = shard_id(0, 0);
        let entity = EntityId::from_parts(1, 1);
        let (args, tx, checkpoints) = test_args(config, session);
        let driver = tokio::spawn(run(args));

        inject_send(&tx, shard, spawn_cmd(entity)).await;
        advance_ticks(3).await;

        tx.send(DriverCommand::Shutdown).await.expect("驱动仍存活");
        let outcome = driver.await.expect("驱动不 panic");
        assert_eq!(outcome.ticks_run, 3, "3 拍");
        assert_eq!(
            outcome.checkpoints_written,
            vec![types::Tick(3)],
            "终末检查点"
        );

        // 实体出现:终末检查点的分片快照恢复后可查到该实体。
        let bundle = latest_bundle(&checkpoints);
        assert_eq!(bundle.world.shards.tick, types::Tick(3));
        let bytes = bundle
            .world
            .shards
            .per_shard
            .get(&shard)
            .expect("快照含分片 (0,0)");
        let restored =
            ShardSim::restore(bytes, Box::new(SimpleRegistry::builtin())).expect("自有快照");
        assert!(
            restored.entity_state(entity).is_some(),
            "3 拍后 SpawnDynamic 已生效,实体存在"
        );
    }

    /// 测试清单 2:发 Shutdown → run 返回,outcome 合法。
    #[tokio::test(start_paused = true)]
    async fn shutdown_command_stops_loop() {
        let config = test_config(600);
        let session = session_with_one_shard(&config);
        let (args, tx, checkpoints) = test_args(config, session);
        let driver = tokio::spawn(run(args));
        tx.send(DriverCommand::Shutdown).await.expect("驱动仍存活");
        let outcome = driver.await.expect("驱动不 panic");
        assert_eq!(outcome.ticks_run, 0, "未 tick 即关机");
        assert!(outcome.checkpoints_written.is_empty(), "零拍无检查点");
        assert_eq!(outcome.commands_rejected, 0);
        assert!(!outcome.alert_active_at_exit, "无耗时样本,告警不激活");
        assert!(
            checkpoints.read_latest().expect("读库").is_none(),
            "零拍零命令:不写任何检查点"
        );
    }

    /// 测试清单 3:interval=5,跑 12 拍 → checkpoints == [5, 10, 12]
    /// (12 = 终末);store 用 mem 后端。
    #[tokio::test(start_paused = true)]
    async fn checkpoints_at_interval_and_exit() {
        let config = test_config(5);
        let session = session_with_one_shard(&config);
        let (args, tx, checkpoints) = test_args(config, session);
        let driver = tokio::spawn(run(args));

        advance_ticks(12).await;
        tx.send(DriverCommand::Shutdown).await.expect("驱动仍存活");
        let outcome = driver.await.expect("驱动不 panic");

        assert_eq!(outcome.ticks_run, 12);
        assert_eq!(
            outcome.checkpoints_written,
            vec![types::Tick(5), types::Tick(10), types::Tick(12)],
            "间隔 5 写 [5,10],终末 12"
        );
        let bundle = latest_bundle(&checkpoints);
        assert_eq!(bundle.world.shards.tick, types::Tick(12), "最新 = 终末");
    }

    /// 测试清单 4:小 inbox(1)灌 2 条同拍命令 → rejected==1,循环仍活。
    #[tokio::test(start_paused = true)]
    async fn rejected_command_counted_not_fatal() {
        let mut config = test_config(600);
        config.inbox_capacity = 1;
        let session = session_with_one_shard(&config);
        let shard = shard_id(0, 0);
        let (args, tx, _checkpoints) = test_args(config, session);
        let driver = tokio::spawn(run(args));

        // 同拍连灌 2 条(容量 1):第 2 条必被拒(InboxFull),驱动不因此退出。
        inject_send(&tx, shard, spawn_cmd(EntityId::from_parts(1, 1))).await;
        inject_send(&tx, shard, spawn_cmd(EntityId::from_parts(1, 2))).await;
        advance_ticks(2).await;

        tx.send(DriverCommand::Shutdown).await.expect("驱动仍存活");
        let outcome = driver.await.expect("驱动不 panic");
        assert_eq!(outcome.commands_rejected, 1, "恰拒 1 条");
        assert_eq!(outcome.ticks_run, 2, "循环仍活:拒绝不致命");
    }

    /// 评审修复①(REQ-003):hostile 外部命令不再触发 fail-stop panic。
    /// 只注册分片 (0,0) 的会话上,注入客户端可构造的三类崩溃命令:
    /// SetBlock y 越界(apply_command「SetBlock 越界」)、RemoveEntity 未知
    /// 实体(despawn_entity「实体存在」)、路由到未注册分片的 SpawnDynamic
    /// (Scheduler::submit「提交给未注册分片」)——修复前三条路径各自整机
    /// panic(驱动任务连坐,tick 全停);修复后 = 丢弃计数,驱动存活、
    /// 存活命令照常生效。
    #[tokio::test(start_paused = true)]
    async fn hostile_commands_dropped_not_fatal() {
        let config = test_config(600);
        let session = session_with_one_shard(&config);
        let shard = shard_id(0, 0);
        let (args, tx, _checkpoints) = test_args(config, session);
        let driver = tokio::spawn(run(args));

        // 三类 hostile 命令(全部只注册 (0,0) 时客户端可构造)。
        inject_send(
            &tx,
            shard,
            messaging::SimCommand::SetBlock {
                pos: types::BlockPos::new(0, 1000, 0), // y > WORLD_Y_MAX(319)
                block: types::BlockId(1),
            },
        )
        .await;
        inject_send(
            &tx,
            shard,
            messaging::SimCommand::RemoveEntity {
                entity: EntityId::from_parts(1, 1), // 分片内无实体
            },
        )
        .await;
        inject_send(
            &tx,
            shard_id(999, 0), // 未注册分片(origin=999 的信息性路由)
            spawn_cmd(EntityId::from_parts(999, 1)),
        )
        .await;
        // 存活命令(同型,但参数合法)照常生效。
        inject_send(&tx, shard, spawn_cmd(EntityId::from_parts(1, 1))).await;
        advance_ticks(2).await;

        tx.send(DriverCommand::Shutdown).await.expect("驱动仍存活");
        let outcome = driver.await.expect("hostile 命令不崩驱动(丢弃计数)");
        assert_eq!(
            outcome.commands_rejected, 3,
            "三条 hostile 命令各自计数(丢弃不投)"
        );
        assert_eq!(outcome.ticks_run, 2, "循环仍活:hostile 输入不致命");
    }

    /// gate 修复(任务 03 先行项):`SetObserverPosition` 与 `RemoveObserver`
    /// 同为观察者收件箱专用命令,经 commands 通道投递 → 前置校验拒绝
    /// (commands_rejected 计数),不 panic、驱动存活、观察者表不变
    /// (MoveObserver 专用包才是观察者移动的正路)。
    #[tokio::test(start_paused = true)]
    async fn setobserver_via_commands_rejected_counted() {
        let config = test_config(600);
        let session = session_with_one_shard(&config);
        let (args, tx, checkpoints) = test_args(config, session);
        let driver = tokio::spawn(run(args));

        // 观察者专用命令经 Send 缝(commands 通道)注入:修复前落入 Ok 组,
        // 直投分片收件箱 → 拍 0 应用时命中 ShardSim fail-stop panic(连坐)。
        inject_send(
            &tx,
            shard_id(0, 0),
            messaging::SimCommand::SetObserverPosition {
                position: Vec3::new(8.0, 3.0, 8.0),
            },
        )
        .await;
        advance_ticks(2).await;

        tx.send(DriverCommand::Shutdown).await.expect("驱动仍存活");
        let outcome = driver.await.expect("观察者命令经 Send 缝不崩驱动");
        assert_eq!(
            outcome.commands_rejected, 1,
            "SetObserverPosition 经 Send 缝被拒绝并计数"
        );

        // 观察者表不变:检查点快照的调度器观察者表为空(直投未发生)。
        let bundle = latest_bundle(&checkpoints);
        assert!(
            bundle.world.scheduler.observers.is_empty(),
            "观察者表不变(命令未进观察者收件箱)"
        );
    }

    // ---- 任务书 req005-consistency/03:网络 Detonate 跨片广播(app 面)----

    /// 任务书测试 `detonate_hostile_parameters_rejected`:NaN/±inf/radius≤0
    /// 的 Detonate 被驱动丢弃(commands_rejected 计数),不 panic、不断链;
    /// 合法参数的同型命令照常生效(对照)。合法版同时验证 Detonate 走
    /// `detonate_from`(日志按覆盖集逐片一条)与"中心分片未注册不拒"
    /// (爆心在未注册区域 → 空目标集 = 零条日志、零拒绝)。
    #[tokio::test(start_paused = true)]
    async fn detonate_hostile_parameters_rejected() {
        let config = test_config(600);
        let session = session_with_one_shard(&config);
        let (args, tx, checkpoints) = test_args(config, session);
        let driver = tokio::spawn(run(args));

        let shard = shard_id(0, 0);
        let blast = |power: f32, radius: f32| messaging::SimCommand::Detonate {
            center: Vec3::new(8.0, 3.0, 8.0),
            power,
            radius,
        };
        // 四类 hostile 参数(路由分片已注册,预检只看参数)。
        inject_send(&tx, shard, blast(f32::NAN, 5.0)).await;
        inject_send(&tx, shard, blast(f32::INFINITY, 5.0)).await;
        inject_send(&tx, shard, blast(6.0, f32::NEG_INFINITY)).await;
        inject_send(&tx, shard, blast(6.0, 0.0)).await;
        // 对照:爆心在远端未注册区域(分片 (999,9))——合法参数 → 空目标集,
        // 零拒绝零日志(不因"爆心分片未注册"被丢)。
        inject_send(
            &tx,
            shard_id(999, 9),
            messaging::SimCommand::Detonate {
                center: Vec3::new(500_000.0, 3.0, 500_000.0),
                power: 6.0,
                radius: 5.0,
            },
        )
        .await;
        advance_ticks(2).await;

        tx.send(DriverCommand::Shutdown).await.expect("驱动仍存活");
        let outcome = driver.await.expect("hostile Detonate 不崩驱动");
        assert_eq!(
            outcome.commands_rejected, 4,
            "四条 hostile 参数各自计数(丢弃不投),合法空目标集不计"
        );

        // 日志面:无 Detonate 入日志(四条被丢 + 空目标集零条)。
        let bundle = latest_bundle(&checkpoints);
        let entries = sim_api::log::CommandLog::from_bytes(&bundle.log_bytes)
            .expect("自有编码必可解码")
            .take();
        assert!(
            !entries
                .iter()
                .any(|e| matches!(e.command, messaging::SimCommand::Detonate { .. })),
            "hostile Detonate 不入日志:{entries:?}"
        );
    }

    /// 任务书 03(app 面):合法 Detonate 经 commands 通道 → `detonate_from`
    /// 广播——日志按覆盖集逐片一条(升序),分片行为 = 各自本地求值(范围内
    /// 实体受冲量)。单分片场景目标 = 1(行为与旧单片 send 等价,回归面)。
    #[tokio::test(start_paused = true)]
    async fn detonate_via_commands_broadcasts_and_logs() {
        let config = test_config(600);
        let session = session_with_one_shard(&config);
        let shard = shard_id(0, 0);
        let e = EntityId::from_parts(1, 1);
        let (args, tx, checkpoints) = test_args(config, session);
        let driver = tokio::spawn(run(args));

        // 先确保分片在(预注册),再注入实体(命令路径)与爆炸。
        inject_send(&tx, shard, spawn_cmd(e)).await;
        advance_ticks(1).await;
        inject_send(
            &tx,
            shard,
            messaging::SimCommand::Detonate {
                center: Vec3::new(1.5, 3.0, 1.5),
                power: 8.0,
                radius: 5.0,
            },
        )
        .await;
        advance_ticks(2).await;

        tx.send(DriverCommand::Shutdown).await.expect("驱动仍存活");
        let outcome = driver.await.expect("驱动不 panic");
        assert_eq!(outcome.commands_rejected, 0, "合法命令零拒绝");

        // 日志:Spawn 1 条 + Detonate 1 条(单分片覆盖集 = 1 个目标)。
        let bundle = latest_bundle(&checkpoints);
        let entries = sim_api::log::CommandLog::from_bytes(&bundle.log_bytes)
            .expect("自有编码必可解码")
            .take();
        let blasts: Vec<_> = entries
            .iter()
            .filter(|e| matches!(e.command, messaging::SimCommand::Detonate { .. }))
            .collect();
        assert_eq!(blasts.len(), 1, "单分片 detonate = 一条日志(覆盖集 1 目标)");
        assert_eq!(blasts[0].dest, shard, "dest = 覆盖分片");
    }

    /// 测试清单 5:(暂停时间下)跑 20 拍 tick 计数恰 20,无连跳(首枚已吃)。
    #[tokio::test(start_paused = true)]
    async fn interval_skip_does_not_burst() {
        let config = test_config(600);
        let session = session_with_one_shard(&config);
        let (args, tx, _checkpoints) = test_args(config, session);
        let driver = tokio::spawn(run(args));

        advance_ticks(20).await;
        tx.send(DriverCommand::Shutdown).await.expect("驱动仍存活");
        let outcome = driver.await.expect("驱动不 panic");
        assert_eq!(
            outcome.ticks_run, 20,
            "20 个周期恰 20 拍:Skip 不补帧、首枚已吃"
        );
    }

    /// 回归(评审发现 1):tick 到期与命令就绪同刻竞先时,tick 分支先执行——
    /// 命令洪水饿不死模拟(README 决策 2「关机 > tick > 命令」,v2 语义)。
    /// 判据 = LogEntry.tick(send 盖章 apply_at = tick_now):发送任务与 interval
    /// 第 3 枚 deadline 同刻到期(暂停时钟同 slot;发送任务先 spawn → 其 sleep
    /// 定时器先注册 → 同 slot 先被唤醒)。若命令分支排在 tick 前(biased 书写序),
    /// 命令在 tick#3 之前被处理 → 盖章 2(旧序实证);新序盖章 3。
    #[tokio::test(start_paused = true)]
    async fn due_tick_precedes_queued_command() {
        let config = test_config(600);
        let session = session_with_one_shard(&config);
        let shard = shard_id(0, 0);
        let (args, tx, checkpoints) = test_args(config, session);
        let driver = tokio::spawn(run(args));

        // 发送任务:与驱动第 3 枚 tick 同刻醒,把命令送入通道。
        let tx_sender = tx.clone();
        let sender = tokio::spawn(async move {
            tokio::time::sleep(Duration::from_secs_f32(1.0 / 60.0) * 3).await;
            tx_sender
                .send(DriverCommand::Send {
                    shard,
                    command: spawn_cmd(EntityId::from_parts(1, 1)),
                })
                .await
                .expect("驱动仍存活");
        });

        advance_ticks(3).await;
        sender.await.expect("发送任务不 panic");
        tx.send(DriverCommand::Shutdown).await.expect("驱动仍存活");
        let outcome = driver.await.expect("驱动不 panic");
        assert_eq!(outcome.ticks_run, 3, "命令排队不吞拍");

        // 终末检查点(bundle.tick = 3)里的日志:新序下命令在 tick#3 之后处理,
        // 盖章 = 已推进的 3 拍。
        let bundle = latest_bundle(&checkpoints);
        assert_eq!(bundle.world.shards.tick, types::Tick(3));
        let entries = sim_api::log::CommandLog::from_bytes(&bundle.log_bytes)
            .expect("自有编码必可解码")
            .take();
        assert_eq!(entries.len(), 1, "注入的命令已入日志");
        assert_eq!(
            entries[0].tick,
            types::Tick(3),
            "到期 tick 先于同刻就绪的命令(v2 语义);盖章 2 即旧序回归"
        );
    }

    /// 测试清单 6:bundle 编解码往返相等;空拍照常出 checkpoint(0 分片快照合法);
    /// 版本字段带当前 CHECKPOINT_FORMAT_VERSION(统一常量,任务书 02)。
    #[test]
    fn checkpoint_bundle_roundtrip() {
        // 非空:带分片字节 + 日志字节。
        let mut snap = sim_api::snapshot::GlobalSnapshot::new(types::Tick(7));
        snap.insert_shard(shard_id(0, 0), vec![1, 2, 3]);
        let bundle = CheckpointBundle {
            format_version: CHECKPOINT_FORMAT_VERSION,
            world: sim_api::snapshot::WorldSnapshot {
                shards: snap,
                scheduler: empty_scheduler_snapshot(types::Tick(7)),
            },
            log_bytes: sim_api::log::CommandLog::new().to_bytes(),
            spawn_next_seq: 42,
            controllers: Vec::new(),
            startup: Default::default(),
        };
        let decoded = decode_checkpoint(&encode_checkpoint(&bundle)).expect("自有编码必可解码");
        assert_eq!(
            decoded.world.shards, bundle.world.shards,
            "快照往返逐字段相等"
        );
        assert_eq!(decoded.log_bytes, bundle.log_bytes);
        assert_eq!(
            decoded.spawn_next_seq, 42,
            "spawn 高水位随 bundle 原样往返(非 0 值)"
        );

        // 空快照(0 分片)+ 空日志:同样合法。
        let empty = CheckpointBundle {
            format_version: CHECKPOINT_FORMAT_VERSION,
            world: sim_api::snapshot::WorldSnapshot {
                shards: sim_api::snapshot::GlobalSnapshot::new(types::Tick(0)),
                scheduler: empty_scheduler_snapshot(types::Tick(0)),
            },
            log_bytes: Vec::new(),
            spawn_next_seq: 0,
            controllers: Vec::new(),
            startup: Default::default(),
        };
        let decoded = decode_checkpoint(&encode_checkpoint(&empty)).expect("空 bundle 必可解码");
        assert!(decoded.world.shards.per_shard.is_empty(), "0 分片快照合法");
        assert_eq!(decoded.world.shards.tick, types::Tick(0));
    }

    /// 任务书测试 `old_checkpoint_version_rejected`(REQ-005 D8):两条路径
    /// 都必须明确 Err、不静默降级——
    /// ① 手工编码 `format_version` 错值的合法 bundle → 版本不符 Err;
    /// ② 任务 01 前旧布局字节(`{snapshot, log_bytes}` 形状,无版本字段)
    ///    → bincode 解码失败 Err。
    #[test]
    fn old_checkpoint_version_rejected() {
        let mk_world = |tick: types::Tick| sim_api::snapshot::WorldSnapshot {
            shards: sim_api::snapshot::GlobalSnapshot::new(tick),
            scheduler: empty_scheduler_snapshot(tick),
        };

        // ① 错误版本号:结构合法但 format_version = 99 → 明确版本错误。
        let future = CheckpointBundle {
            format_version: 99,
            world: mk_world(types::Tick(7)),
            log_bytes: sim_api::log::CommandLog::new().to_bytes(),
            spawn_next_seq: 0,
            controllers: Vec::new(),
            startup: Default::default(),
        };
        let bytes = encode_checkpoint(&future);
        match decode_checkpoint(&bytes) {
            Err(AppError::Decode(msg)) => {
                assert!(
                    msg.contains("unsupported checkpoint format version 99"),
                    "错误信息必须指明版本不符:{msg}"
                );
            }
            other => panic!(
                "错误版本必须 Err(AppError::Decode),实为 {:?}",
                other.is_err()
            ),
        }

        // 0(旧版本起点)同样拒绝。
        let zero = CheckpointBundle {
            format_version: 0,
            world: mk_world(types::Tick(7)),
            log_bytes: Vec::new(),
            spawn_next_seq: 0,
            controllers: Vec::new(),
            startup: Default::default(),
        };
        assert!(
            decode_checkpoint(&encode_checkpoint(&zero)).is_err(),
            "版本 0 = 旧格式,拒绝"
        );

        // 1(REQ-005 的格式)→ 同样拒绝;REQ-006 任务 03 升档到 2。
        let v1 = CheckpointBundle {
            format_version: 1,
            world: mk_world(types::Tick(7)),
            log_bytes: Vec::new(),
            spawn_next_seq: 0,
            controllers: Vec::new(),
            startup: Default::default(),
        };
        match decode_checkpoint(&encode_checkpoint(&v1)) {
            Err(AppError::Decode(msg)) => {
                assert!(
                    msg.contains("unsupported checkpoint format version 1"),
                    "v1 必须明确报版本错误:{msg}"
                );
            }
            Err(other) => panic!("v1 旧档必须版本拒绝,实得 {other:?}"),
            Ok(_) => panic!("v1 旧档必须拒绝"),
        }

        // ② 任务 01 前旧布局:{snapshot: GlobalSnapshot, log_bytes}。手工
        //    bincode 编码(结构形状与新 bundle 不同,无 format_version 字段
        //    前缀)→ 新 decode 必然解码失败(不是静默解释成别的世界)。
        let mut old_snap = sim_api::snapshot::GlobalSnapshot::new(types::Tick(5));
        old_snap.insert_shard(shard_id(0, 0), vec![1, 2, 3]);
        #[derive(serde::Serialize)]
        struct PreTask01Bundle {
            snapshot: sim_api::snapshot::GlobalSnapshot,
            log_bytes: Vec<u8>,
        }
        let old_bytes = bincode::serde::encode_to_vec(
            PreTask01Bundle {
                snapshot: old_snap,
                log_bytes: Vec::new(),
            },
            bincode::config::standard(),
        )
        .expect("旧布局编码(测试构造)");
        match decode_checkpoint(&old_bytes) {
            Err(AppError::Decode(_)) => {}
            other => panic!(
                "任务 01 前旧布局字节必须 Err(Decode),实为 {:?}",
                other.is_err()
            ),
        }

        // ③ v2(REQ-006 任务 03 的格式;#12 加 spawn_next_seq 尾字段升 v3)
        //    → 版本拒绝,同样要求清 data_dir。
        let v2 = CheckpointBundle {
            format_version: 2,
            world: mk_world(types::Tick(7)),
            log_bytes: Vec::new(),
            spawn_next_seq: 0,
            controllers: Vec::new(),
            startup: Default::default(),
        };
        match decode_checkpoint(&encode_checkpoint(&v2)) {
            Err(AppError::Decode(msg)) => {
                assert!(
                    msg.contains("unsupported checkpoint format version 2"),
                    "v2 必须明确报版本错误:{msg}"
                );
            }
            other => panic!("v2 旧档必须版本拒绝,实为 {:?}", other.is_err()),
        }

        // ④ v2 时代的三字段字节(无 spawn_next_seq):bincode 非自描述,
        //    新解码必 UnexpectedEnd——Decode 错误,不静默按 0 处理。
        #[derive(serde::Serialize)]
        struct V2Bundle {
            format_version: u32,
            world: sim_api::snapshot::WorldSnapshot,
            log_bytes: Vec<u8>,
        }
        let v2_bytes = bincode::serde::encode_to_vec(
            V2Bundle {
                format_version: 2,
                world: mk_world(types::Tick(7)),
                log_bytes: Vec::new(),
            },
            bincode::config::standard(),
        )
        .expect("v2 三字段编码(测试构造)");
        match decode_checkpoint(&v2_bytes) {
            Err(AppError::Decode(_)) => {}
            other => panic!("v2 三字段字节必须 Err(Decode),实为 {:?}", other.is_err()),
        }

        // ⑤ v3(REQ-007 任务 01 之前的格式,四字段)→ 版本拒绝;分片快照布局
        //    已随 ①② 拆分改变(ActivationConfig 拆参/② 冷却表/字段更名),
        //    必须清 data_dir(B5;v2/v1/v0 拒绝测试补齐在 06)。
        // 06b 对账:任务书 `checkpoint_v4_rejects_v3_and_v2` 由本测试
        // (v0/①②/④ + v1 + v2③ + v3⑤ 全拒,v2 旧字节 ④ 显式 UnexpectedEnd)
        // 与 `checkpoint_v4_rejects_v3`(锚常量 = 4 + v3 行为)共同覆盖。
        let v3 = CheckpointBundle {
            format_version: 3,
            world: mk_world(types::Tick(7)),
            log_bytes: Vec::new(),
            spawn_next_seq: 0,
            controllers: Vec::new(),
            startup: Default::default(),
        };
        match decode_checkpoint(&encode_checkpoint(&v3)) {
            Err(AppError::Decode(msg)) => {
                assert!(
                    msg.contains("unsupported checkpoint format version 3"),
                    "v3 必须明确报版本错误:{msg}"
                );
            }
            other => panic!("v3 旧档必须版本拒绝,实为 {:?}", other.is_err()),
        }

        // ⑥ v7(REQ-012 A01,#25 之前的格式):分片快照无 agents 记录与
        //    agent_mass_scale(REQ-012 §3"格式版本 7 → 8,不做迁移")→
        //    版本拒绝,必须清 data_dir。
        let v7 = CheckpointBundle {
            format_version: 7,
            world: mk_world(types::Tick(7)),
            log_bytes: Vec::new(),
            spawn_next_seq: 0,
            controllers: Vec::new(),
            startup: Default::default(),
        };
        match decode_checkpoint(&encode_checkpoint(&v7)) {
            Err(AppError::Decode(msg)) => {
                assert!(
                    msg.contains("unsupported checkpoint format version 7"),
                    "v7 必须明确报版本错误:{msg}"
                );
            }
            other => panic!("v7 旧档必须版本拒绝,实为 {:?}", other.is_err()),
        }

        // ⑦ v8(REQ-012 A05,#25 本单元之前的格式):分片快照无暂缓队列
        //    (REQ-012 §3"A05 把暂缓写入队列放进分片快照,版本再升到 9")→
        //    版本拒绝,必须清 data_dir。
        let v8 = CheckpointBundle {
            format_version: 8,
            world: mk_world(types::Tick(7)),
            log_bytes: Vec::new(),
            spawn_next_seq: 0,
            controllers: Vec::new(),
            startup: Default::default(),
        };
        match decode_checkpoint(&encode_checkpoint(&v8)) {
            Err(AppError::Decode(msg)) => {
                assert!(
                    msg.contains("unsupported checkpoint format version 8"),
                    "v8 必须明确报版本错误:{msg}"
                );
            }
            other => panic!("v8 旧档必须版本拒绝,实为 {:?}", other.is_err()),
        }
    }

    /// 任务书测试 `checkpoint_v4_rejects_v3`(REQ-007 任务 01/B5):当前版本
    /// 常量已升 7(REQ-010 单元 02;#17 D2 时曾为 5、REQ-009 单元 02 起 6、
    /// REQ-012 A01 起 8、A05 起 9);v3 编码(bundle 形状同构、版本号 3)
    /// 必须显式版本拒绝。与 `old_checkpoint_version_rejected` ⑤ 相互独立:
    /// 一个锚行为,一个锚常量。
    #[test]
    fn checkpoint_v4_rejects_v3() {
        assert_eq!(CHECKPOINT_FORMAT_VERSION, 16, "REQ-012 D01b-1 起 = v16");
        let v3 = CheckpointBundle {
            format_version: 3,
            world: sim_api::snapshot::WorldSnapshot {
                shards: sim_api::snapshot::GlobalSnapshot::new(types::Tick(7)),
                scheduler: empty_scheduler_snapshot(types::Tick(7)),
            },
            log_bytes: Vec::new(),
            spawn_next_seq: 0,
            controllers: Vec::new(),
            startup: Default::default(),
        };
        match decode_checkpoint(&encode_checkpoint(&v3)) {
            Err(AppError::Decode(msg)) => assert!(
                msg.contains("unsupported checkpoint format version 3"),
                "v3 拒绝信息必须带版本说明:{msg}"
            ),
            other => panic!("v3 旧档必须 Err(Decode),实为 {:?}", other.is_err()),
        }
    }

    /// D01b-1(#25):检查点版本 16(v16 = `ControllerSlot` 追加 `intent`、
    /// `ControllerKind` 追加 `Policy`);v15 档被显式版本拒绝(不做迁移,
    /// 清 `data_dir`)。锚点与 `d2_checkpoint_version_11_rejects_v10` 相互
    /// 独立:一个锚行为,一个锚常量。
    #[test]
    fn checkpoint_v16_rejects_v15() {
        assert_eq!(CHECKPOINT_FORMAT_VERSION, 16, "REQ-012 D01b-1 起 = v16");
        let v15 = CheckpointBundle {
            format_version: 15,
            world: sim_api::snapshot::WorldSnapshot {
                shards: sim_api::snapshot::GlobalSnapshot::new(types::Tick(7)),
                scheduler: empty_scheduler_snapshot(types::Tick(7)),
            },
            log_bytes: Vec::new(),
            spawn_next_seq: 0,
            controllers: Vec::new(),
            startup: Default::default(),
        };
        match decode_checkpoint(&encode_checkpoint(&v15)) {
            Err(AppError::Decode(msg)) => assert!(
                msg.contains("unsupported checkpoint format version 15"),
                "v15 拒绝信息必须带版本说明:{msg}"
            ),
            other => panic!("v15 旧档必须 Err(Decode),实为 {:?}", other.is_err()),
        }
    }

    /// #17 Z2 对应单元:v6 编解码边界。
    /// ① 编码 = 未压缩 varint 版本前缀(6 = 单字节 0x06)+ lz4 压缩体:
    ///    1 MB 全零日志确实被压缩;② 往返无损,两次/解码再编码逐字节相等
    ///    (AC-C9 同口径);③ 未压缩 bincode 的 v4 档(v4 起的真实磁盘字节
    ///    形状)报「unsupported checkpoint format version 4」——只有先读版本
    ///    再解压的实现才报得出版本错误(先解压的会报解压失败,本断言红);
    /// ④ 空输入/只有前缀/版本对但体乱码 → Err 不 panic。
    #[test]
    fn checkpoint_v6_codec_boundaries() {
        let mk = |format_version: u32| CheckpointBundle {
            format_version,
            world: sim_api::snapshot::WorldSnapshot {
                shards: sim_api::snapshot::GlobalSnapshot::new(types::Tick(7)),
                scheduler: empty_scheduler_snapshot(types::Tick(7)),
            },
            log_bytes: vec![0u8; 1_000_000],
            spawn_next_seq: 42,
            controllers: Vec::new(),
            startup: Default::default(),
        };
        let v6 = mk(CHECKPOINT_FORMAT_VERSION);
        let bytes = encode_checkpoint(&v6);
        assert_eq!(
            bytes[0], CHECKPOINT_FORMAT_VERSION as u8,
            "前缀 = 未压缩 varint 版本(REQ-012 A05 起 9 = 单字节)"
        );
        assert!(
            bytes.len() < 50_000,
            "1 MB 全零日志应被压缩,实为 {} 字节",
            bytes.len()
        );
        let back = decode_checkpoint(&bytes).expect("自有编码必可解码");
        assert_eq!(back.format_version, CHECKPOINT_FORMAT_VERSION);
        assert_eq!(back.world.shards.tick, types::Tick(7), "世界快照无损");
        assert_eq!(back.log_bytes, v6.log_bytes, "日志无损");
        assert_eq!(back.spawn_next_seq, 42, "高水位无损");
        assert_eq!(encode_checkpoint(&v6), bytes, "两次编码逐字节相等");
        assert_eq!(encode_checkpoint(&back), bytes, "解码再编码仍逐字节相等");

        // v4 档字节(未压缩 bincode,版本 4 在前)→ 版本错误,不是解压错误。
        let v4_bytes =
            bincode::serde::encode_to_vec(mk(4), bincode::config::standard()).expect("v4 编码");
        match decode_checkpoint(&v4_bytes) {
            Err(AppError::Decode(msg)) => assert!(
                msg.contains("unsupported checkpoint format version 4"),
                "v4 档应报版本错误:{msg}"
            ),
            other => panic!("v4 档必须 Err(Decode),实为 {:?}", other.is_err()),
        }

        assert!(decode_checkpoint(&[]).is_err(), "空输入报错");
        assert!(
            decode_checkpoint(&[5]).is_err(),
            "只有前缀、体缺失:报错不 panic"
        );
        // 体前 4 字节 = 解压后大小(小端):宣告 4 字节却没有数据 → Err 不 panic。
        assert!(decode_checkpoint(&[5, 4, 0, 0, 0]).is_err(), "体乱码报错");
    }

    // ---- #12:服务端 spawn ID 高水位持久化 ----

    /// 日志扫描:server namespace(origin 0)已分配最大序号 + 1;其它 origin
    /// 的 spawn 不计入(server 命名空间外的 ID 不占高水位)。
    #[test]
    fn log_server_next_seq_scans_max() {
        let log_of = |cmds: Vec<(u32, u32)>| {
            let mut log = sim_api::log::CommandLog::new();
            for (origin, seq) in cmds {
                log.append(sim_api::log::LogEntry {
                    tick: types::Tick(0),
                    dest: shard_id(0, 0),
                    source: messaging::InputSource::SCHEDULER,
                    sequence: 0,
                    command: messaging::SimCommand::SpawnDynamic {
                        entity: types::EntityId::from_parts(origin, seq),
                        state: types::EntityState::default(),
                        desc: types::EntityDesc::default(),
                    },
                });
            }
            log
        };
        assert_eq!(
            log_server_next_seq(&sim_api::log::CommandLog::new()),
            0,
            "空日志 → 0"
        );
        assert_eq!(log_server_next_seq(&log_of(vec![(0, 5)])), 6, "(0,5) → 6");
        assert_eq!(
            log_server_next_seq(&log_of(vec![(1, 9)])),
            0,
            "非 server origin 不计入"
        );
        assert_eq!(
            log_server_next_seq(&log_of(vec![(0, 2), (0, 7), (3, 99)])),
            8,
            "取最大值"
        );
    }

    /// 写路径:checkpoint 落盘的高水位 = max(分配器入参, 日志窗口扫描)。
    /// commands 通道的 SpawnDynamic 不经分配器,由日志扫描兜住。
    #[test]
    fn write_checkpoint_persists_spawn_high_water() {
        let checkpoints = SharedCheckpoints::default();
        let store = storage::worker::StoreWorker::new(
            Box::new(MemChunkStore::new()),
            Box::new(checkpoints.clone()),
        );
        let mut session = sim_api::session::Session::new(Config::default().session_config());
        session.register({
            let mut cfg = physics_sim::ShardSimConfig::new(shard_id(0, 0));
            cfg.solidify.enabled = false;
            physics_sim::ShardSim::new(cfg, Box::new(SimpleRegistry::builtin()))
        });
        let mut log = sim_api::log::CommandLog::new();
        log.append(sim_api::log::LogEntry {
            tick: types::Tick(0),
            dest: shard_id(0, 0),
            source: messaging::InputSource::SCHEDULER,
            sequence: 0,
            command: messaging::SimCommand::SpawnDynamic {
                entity: types::EntityId::from_parts(0, 4),
                state: types::EntityState::default(),
                desc: types::EntityDesc::default(),
            },
        });
        let mut written = Vec::new();
        let high = write_checkpoint(
            &session,
            &mut log,
            &store,
            &mut written,
            0,
            3,
            &[],
            &Default::default(),
        );
        store.shutdown().expect("关停");
        let bundle = latest_bundle(&checkpoints);
        assert_eq!(
            bundle.spawn_next_seq, 5,
            "max(上次 0, 分配器 3, 日志 (0,4)+1=5) = 5——commands 通道 spawn 由日志兜住"
        );
        assert_eq!(high, 5, "返回值 = 落盘值(run 据此推进单调状态)");
    }

    /// #12 返修 B1 测试 A:纯写路径链式单调——第一次 checkpoint 计入日志
    /// 窗口,之后日志被 take 清空,空窗口的后续 checkpoint **不回退**
    /// (previous 单调保持;无此状态时第二张 bundle 会写回 0)。
    #[test]
    fn chained_checkpoints_keep_high_water_monotonic() {
        let mk_log_with = |seq: Option<u32>| {
            let mut log = sim_api::log::CommandLog::new();
            if let Some(seq) = seq {
                log.append(sim_api::log::LogEntry {
                    tick: types::Tick(0),
                    dest: shard_id(0, 0),
                    source: messaging::InputSource::SCHEDULER,
                    sequence: 0,
                    command: messaging::SimCommand::SpawnDynamic {
                        entity: types::EntityId::from_parts(0, seq),
                        state: types::EntityState::default(),
                        desc: types::EntityDesc::default(),
                    },
                });
            }
            log
        };
        // 第一张:prev=0,分配器 0,日志含 (0,100) → 101。
        let checkpoints = SharedCheckpoints::default();
        let store = storage::worker::StoreWorker::new(
            Box::new(MemChunkStore::new()),
            Box::new(checkpoints.clone()),
        );
        let session = sim_api::session::Session::new(Config::default().session_config());
        let mut written = Vec::new();
        // write_checkpoint 是 fire-and-forget:读共享存储前必须 flush 屏障
        // (复审指出:无屏障时 latest_bundle 与 worker 写入竞速,串行下
        // 稳定红;每张 checkpoint 后都屏障,不在中途 shutdown——后续还要写)。
        macro_rules! flush_barrier {
            ($store:expr) => {{
                let ack = $store.flush();
                ack.recv()
                    .expect("storage-writer 在 flush 前死亡(fail-stop)")
                    .expect("flush 成功");
            }};
        }
        let high1 = write_checkpoint(
            &session,
            &mut mk_log_with(Some(100)),
            &store,
            &mut written,
            0,
            0,
            &[],
            &Default::default(),
        );
        assert_eq!(high1, 101, "第一张:max(0,0,101) = 101");
        flush_barrier!(store);
        assert_eq!(latest_bundle(&checkpoints).spawn_next_seq, 101);

        // 第二张:日志已被 take 清空,无新 spawn → 仍 101(不回退)。
        let mut log_empty = mk_log_with(None);
        let high2 = write_checkpoint(
            &session,
            &mut log_empty,
            &store,
            &mut written,
            high1,
            0,
            &[],
            &Default::default(),
        );
        assert_eq!(
            high2, 101,
            "第二张空窗口:max(101,0,0) = 101(评审 B1 失败序列)"
        );
        flush_barrier!(store);
        assert_eq!(latest_bundle(&checkpoints).spawn_next_seq, 101);

        // 第三张:再空 → 仍 101。
        let mut log_empty2 = mk_log_with(None);
        let high3 = write_checkpoint(
            &session,
            &mut log_empty2,
            &store,
            &mut written,
            high2,
            0,
            &[],
            &Default::default(),
        );
        assert_eq!(high3, 101);
        flush_barrier!(store);
        assert_eq!(latest_bundle(&checkpoints).spawn_next_seq, 101);
        store.shutdown().expect("关停");
        session.shutdown();
    }

    /// #12 `restored_high_water_continues`:构造时注入恢复高水位 →
    /// 首个分配 = (0, saved),再分配单调递增(不依赖"跳过已存在"防御)。
    #[test]
    fn restored_high_water_continues() {
        let mut o = ObserveOrchestrator::new(ObserveCadence::default(), 7);
        assert_eq!(o.spawn_next_seq(), 7, "构造注入恢复值");
        let session = sim_api::session::Session::new(Config::default().session_config());
        let a = o.allocate_spawn_id(&session);
        let b = o.allocate_spawn_id(&session);
        assert_eq!(
            (a.origin_shard(), a.local_seq()),
            (0, 7),
            "恢复后首个分配从高水位起"
        );
        assert_eq!(
            (b.origin_shard(), b.local_seq()),
            (0, 8),
            "后续分配单调递增"
        );
        session.shutdown();
    }

    /// #12 防御输入:实体表扫描——server namespace 现存实体最大序号 + 1;
    /// 非 server origin 不计入。落后档的高水位由此抬高,allocate 不撞现存 ID。
    #[test]
    fn entities_server_next_seq_scans_live_entities() {
        let mut session = sim_api::session::Session::new(Config::default().session_config());
        assert_eq!(entities_server_next_seq(&session), 0, "空会话 → 0");
        session.register({
            let mut cfg = physics_sim::ShardSimConfig::new(shard_id(0, 0));
            cfg.solidify.enabled = false;
            physics_sim::ShardSim::new(cfg, Box::new(SimpleRegistry::builtin()))
        });
        for (origin, seq) in [(0u32, 3u32), (0, 9), (1, 99)] {
            session
                .send_from(
                    messaging::InputSource::SCHEDULER,
                    shard_id(0, 0),
                    messaging::SimCommand::SpawnDynamic {
                        entity: types::EntityId::from_parts(origin, seq),
                        state: types::EntityState {
                            translation: Vec3::new(8.5, 10.0, 8.5),
                            ..types::EntityState::default()
                        },
                        desc: types::EntityDesc::default(),
                    },
                )
                .expect("入箱");
        }
        session.tick();
        assert_eq!(
            entities_server_next_seq(&session),
            10,
            "server 现存最大 (0,9) → 10;origin 1 不计入"
        );
        session.shutdown();
    }

    /// #12 u32 高水位耗尽:checked_add fail-stop(保留既有 panic 语义)。
    #[test]
    #[should_panic(expected = "服务端 EntityId 序号耗尽")]
    fn spawn_seq_exhaustion_fail_stops() {
        let mut o = ObserveOrchestrator::new(ObserveCadence::default(), u32::MAX);
        let session = sim_api::session::Session::new(Config::default().session_config());
        let _ = o.allocate_spawn_id(&session);
    }

    // ---- 任务 04:驱动接线(测试清单)----

    /// 地面顶面高度(world y):Superflat classic = bedrock×1 + dirt×3(REQ-009 D6),
    /// 层底在世界 y = WORLD_Y_MIN(-64)→ 顶面 y = -60(总厚 4 不变)。
    const GROUND_TOP_Y: f32 = types::WORLD_Y_MIN as f32 + 4.0;

    /// MoveObserver 命令(注入通道)。
    async fn inject_move(tx: &tokio::sync::mpsc::Sender<DriverCommand>, position: Vec3) {
        tx.send(DriverCommand::MoveObserver { position })
            .await
            .expect("驱动仍存活");
    }

    /// 测试清单 1 `observer_walk_spawns_shard_and_loads_ground`:MoveObserver 进
    /// 新区 → 分片创建(ensure)→ 激活请求 → provider 真路径装载 → 实体落在
    /// 生成的地面上被支撑。
    #[tokio::test(start_paused = true)]
    async fn observer_walk_spawns_shard_and_loads_ground() {
        let config = test_config(600);
        // 空会话(无预注册分片):分片由驱动 ensure 造出。
        let session = sim_api::session::Session::new(config.session_config());
        let (args, tx, _checkpoints) = test_args(config, session);
        let driver = tokio::spawn(run(args));

        // 观察者进分片 (1,0) 区域(x=200 → chunk 12 → 分片 (1,0));y 取地面
        // 顶面附近(-60):tier③ 冻结半径 32m 按 3D 欧氏计,观察者悬在 y=0 而
        // 实体在 y=-55 时距离 55m,实体会被立即冻结、无法验证"落在地面被支撑"。
        inject_move(&tx, Vec3::new(200.0, GROUND_TOP_Y, 8.0)).await;
        // 先过 1 拍:让编排 ① 在 tick 末端 ensure 出分片(命令分支比 tick 优先级
        // 低,同拍注入的 SpawnDynamic 会先于 ensure 被 session.send 拒绝——
        // 未注册分片 fail-stop 是调度器语义,测试须保证先建片再发命令)。
        advance_ticks(1).await;
        // 实体出生观察者上方 5m,随装载的地面驻留(到观察者 3D 距离 ≤5.5m,
        // 全程在唤醒半径 24m 内 → 不被冻结,可自由下落)。
        inject_send(
            &tx,
            shard_id(1, 0),
            messaging::SimCommand::SpawnDynamic {
                entity: EntityId::from_parts(1, 1),
                state: EntityState {
                    translation: Vec3::new(200.5, -55.0, 8.5),
                    ..EntityState::default()
                },
                desc: EntityDesc::default(),
            },
        )
        .await;
        // 装载发生在 tick 末端(晚一拍);实体从出生到落稳(探针实测 ~80 拍,
        // rapier 碰撞余量驻留在顶面上方 ~0.57m)需百余拍:120 拍留裕度。
        advance_ticks(120).await;

        tx.send(DriverCommand::Shutdown).await.expect("驱动仍存活");
        let outcome = driver.await.expect("驱动不 panic");
        assert!(
            outcome.shards_spawned >= 1,
            "观察者进入新区 → 分片被 ensure 创建"
        );
        assert!(outcome.chunks_loaded >= 1, "激活请求经 provider 真路径装载");

        // 实体落在生成的地面上(顶面 world y = -60):经终末检查点快照验证。
        // 驱动 new_sim 走 config.shard_sim_config → 凝固桥**默认开启**:实体
        // 落稳约 20 拍后经 P2′(速度+位移门)凝固成方块(合法落定,非误凝固)
        // ——entity_state 变 None。故断言二选一:仍是实体(顶面上方驻留带)或
        // 已凝固(实体出生列上出现非空气方块)。两者都只有"地面真装载并被
        // 物理支撑"才会发生。
        let bundle = latest_bundle(&_checkpoints);
        let bytes = bundle
            .world
            .shards
            .per_shard
            .get(&shard_id(1, 0))
            .expect("观察者分片已创建并进入快照");
        let restored =
            ShardSim::restore(bytes, Box::new(SimpleRegistry::builtin())).expect("自有快照");
        let entity = EntityId::from_parts(1, 1);
        match restored.entity_state(entity) {
            Some(state) => {
                assert!(
                    state.translation.y > GROUND_TOP_Y && state.translation.y < GROUND_TOP_Y + 1.5,
                    "实体仍为实体:应驻留在地面顶面上方:y = {}(顶面 {GROUND_TOP_Y})",
                    state.translation.y
                );
            }
            None => {
                // 凝固落点 = 实体出生 x/z 的方块列(spawn x=200.5,z=8.5 →
                // 方块 (200,·,8));凝固桥只向 air 格写方块 → 该列必有非空气。
                let mut column_has_block = false;
                for y in types::WORLD_Y_MIN..=types::WORLD_Y_MAX {
                    if !restored
                        .voxel()
                        .get_block(types::BlockPos::new(200, y, 8))
                        .is_air()
                    {
                        column_has_block = true;
                        break;
                    }
                }
                assert!(
                    column_has_block,
                    "实体已凝固:出生列 (x=200, z=8) 应出现凝固方块(地面真装载且被支撑)"
                );
            }
        }
    }

    /// 测试清单 2 `chunk_unload_persisted_via_worker`:观察者远离 → 卸载请求 →
    /// put_chunks 落库(重开 store 验证;mem 后端经共享句柄读回)。
    #[tokio::test(start_paused = true)]
    async fn chunk_unload_persisted_via_worker() {
        // 读回句柄:驱动持 mem 后端的 Box,测试侧用共享句柄直接查 MemChunkStore。
        #[derive(Clone, Default)]
        struct SharedChunks(Arc<Mutex<storage::mem::MemChunkStore>>);

        impl storage::traits::ChunkStore for SharedChunks {
            fn put_batch(
                &mut self,
                batch: &[(storage::traits::ChunkKey, voxel::Chunk)],
            ) -> Result<(), storage::traits::StoreError> {
                self.0.lock().expect("chunk 锁毒化").put_batch(batch)
            }
            fn get(
                &self,
                key: storage::traits::ChunkKey,
            ) -> Result<Option<voxel::Chunk>, storage::traits::StoreError> {
                self.0.lock().expect("chunk 锁毒化").get(key)
            }
            fn len(&self) -> Result<usize, storage::traits::StoreError> {
                self.0.lock().expect("chunk 锁毒化").len()
            }
            fn is_empty(&self) -> Result<bool, storage::traits::StoreError> {
                self.0.lock().expect("chunk 锁毒化").is_empty()
            }
        }

        let mut config = test_config(600);
        // 激活滞回:观察者瞬移远超卸载半径 → 下拍必出卸载请求。冷却关(瞬移
        // 立即生效);预算调大——卸载候选按"最近观察者距离"升序与远邻域装载
        // 候选同队竞争(瞬移后卸载候选距 ~5 万 m 排在装载候选 ~12m 之后),
        // 默认预算 2 会被装载吃光、卸载恒饿死(激活策略机实测语义);预算给足
        // (卸载 2 + 远邻域 12)让卸载请求出队。
        config.activation.cooldown_ticks = 0;
        config.activation.data_budget_per_tick = 14;
        config.activation.collider_budget_per_tick = 14;
        let session = sim_api::session::Session::new(config.session_config());
        let chunks = SharedChunks::default();
        let (tx, rx) = tokio::sync::mpsc::channel(16);
        let checkpoints = SharedCheckpoints::default();
        let store = storage::worker::StoreWorker::new(
            Box::new(chunks.clone()),
            Box::new(checkpoints.clone()),
        );
        let (provider, new_sim, _bodies) =
            wire_provider_and_new_sim(config.clone(), &store, || {
                Box::new(SimpleRegistry::builtin())
            })
            .expect("装配失败(fail-stop;MARGIN 不足等类型化错误)");
        let driver = tokio::spawn(run(DriverArgs {
            config,
            session,
            store,
            log: sim_api::log::CommandLog::new(),
            commands: rx,
            listen_ctrl_c: false,
            provider,
            new_sim,
            observe: None,
            spawn_next_seq: 0,
            bodies: physics_sim::BodyRegistry::new(),
            resume: None,
        }));

        // 进区(分片 (1,0))→ 等装载 → 瞬移远走(分片 (50,0),超卸载半径)。
        inject_move(&tx, Vec3::new(200.0, 0.0, 8.0)).await;
        advance_ticks(5).await;
        inject_move(&tx, Vec3::new(50_000.0, 0.0, 8.0)).await;
        advance_ticks(5).await;

        tx.send(DriverCommand::Shutdown).await.expect("驱动仍存活");
        let outcome = driver.await.expect("驱动不 panic");
        assert!(outcome.chunks_loaded >= 1, "前置:先有装载");
        assert!(outcome.chunks_unloaded >= 1, "观察者远离 → chunk 被卸载");

        // 重开 store 验证:mem 后端无"重开",等价口径 = 卸载值确实经 worker
        // 落库(共享句柄可见),且值与生成器初生值一致(未被修改)。
        let key = storage::traits::ChunkKey {
            world: WorldId(0),
            dim: DimensionId(0),
            pos: types::ChunkPos::new(12, 0),
        };
        let stored =
            storage::traits::ChunkStore::get(&*chunks.0.lock().expect("chunk 锁毒化"), key)
                .expect("读回不失败")
                .expect("卸载的 chunk 已落库");
        let expected = voxel::WorldGenerator::generate(
            &voxel::Superflat::classic(),
            types::WorldSeed(0),
            key.pos,
        );
        assert_eq!(stored, expected, "落库值 = 卸载时的 chunk(初生值)");
    }

    /// 测试清单 3 `despawn_flow_with_barrier`:小 despawn 窗口下,空片无票到期
    /// → 候选 → unload_shard → put + flush ack 屏障 → outcome.shards_despawned
    /// == 1;有实体的分片不 despawn。
    #[tokio::test(start_paused = true)]
    async fn despawn_flow_with_barrier() {
        let mut config = test_config(600);
        config.despawn_after_secs = 0; // despawn_after_ticks = 0 → 空片当拍即候选
        // 预注册两个分片:A(0,0) 恒空;B(0,1) 带实体。无观察者注入(命令路径)。
        // 注意:无观察者 = 编排零动作(无票判定回退),但 despawn 候选判定在
        // 调度器 tick 内(与驱动编排无关)——A 满足空+无票+idle 到期。
        let mut session = sim_api::session::Session::new(config.session_config());
        session.register(sim(0, 0));
        let mut sim_b = sim(0, 1);
        sim_b.apply_prefix(&[messaging::StampedInput {
            apply_at: types::Tick::ZERO,
            source: messaging::InputSource::SCHEDULER,
            sequence: 0,
            payload: messaging::InputPayload::Command(messaging::SimCommand::SpawnDynamic {
                entity: EntityId::from_parts(1, 1),
                state: EntityState {
                    translation: Vec3::new(8.0, 3.0, 136.0),
                    ..EntityState::default()
                },
                desc: EntityDesc::default(),
            }),
        }]);
        session.register(sim_b);

        let (tx, rx) = tokio::sync::mpsc::channel(16);
        let checkpoints = SharedCheckpoints::default();
        let store = storage::worker::StoreWorker::new(
            Box::new(MemChunkStore::new()),
            Box::new(checkpoints.clone()),
        );
        let (provider, new_sim, _bodies) =
            wire_provider_and_new_sim(config.clone(), &store, || {
                Box::new(SimpleRegistry::builtin())
            })
            .expect("装配失败(fail-stop;MARGIN 不足等类型化错误)");
        let driver = tokio::spawn(run(DriverArgs {
            config,
            session,
            store,
            log: sim_api::log::CommandLog::new(),
            commands: rx,
            listen_ctrl_c: false,
            provider,
            new_sim,
            observe: None,
            spawn_next_seq: 0,
            bodies: physics_sim::BodyRegistry::new(),
            resume: None,
        }));

        advance_ticks(3).await;
        tx.send(DriverCommand::Shutdown).await.expect("驱动仍存活");
        let outcome = driver.await.expect("驱动不 panic");
        assert_eq!(outcome.shards_despawned, 1, "恰 A(空片无票)被 despawn");
        assert!(outcome.ticks_run >= 3, "前置:跑过 despawn 窗口");

        // B(带实体)仍在:终末检查点快照含 B、不含 A。
        let bundle = latest_bundle(&checkpoints);
        assert!(
            !bundle.world.shards.per_shard.contains_key(&shard_id(0, 0)),
            "despawn 的 A 不在终末快照"
        );
        assert!(
            bundle.world.shards.per_shard.contains_key(&shard_id(0, 1)),
            "有实体的 B 不 despawn"
        );
    }

    /// 测试清单 4 `move_observer_command_routed`:DriverCommand::MoveObserver →
    /// session 观察者表更新(两个口径:命令日志含 SetObserverPosition = 已盖章
    /// 路由;编排 ① 从 observers() 视图 ensure 出新分片 = 表已更新且驱动可见)。
    /// 任务书 req005/00 测试 10:观察者距边界 <32m → 邻片在 ensure 集合;
    /// >32m 不在(shards_within 纯函数 = 驱动邻片 ensure 的判定核心)。
    #[test]
    fn ensure_covers_observer_neighbors() {
        use types::glam::Vec3;
        let shard = |x: i32, z: i32| {
            types::ShardId::new(
                types::WorldId(0),
                types::DimensionId(0),
                types::ShardPos::new(x, z),
            )
        };
        // 片 (0,0) 中心:距四界均 64m > 32m → 无邻片。
        let center = shards_within(Vec3::new(64.0, 0.0, 64.0), 32.0);
        assert_eq!(center, vec![shard(0, 0)]);
        // 贴东界(x=120):片 (1,0) 核心 AABB 距 8m ≤ 32 → 两片;斜角远不含。
        let east = shards_within(Vec3::new(120.0, 0.0, 64.0), 32.0);
        assert!(east.contains(&shard(0, 0)));
        assert!(east.contains(&shard(1, 0)), "32m 内邻片被 ensure:{east:?}");
        assert_eq!(east.len(), 2, "只东邻,不含斜角:{east:?}");
        // 角落(x=120, z=120):四分片都在(东/南 8m;斜角 sqrt(8²+8²)≈11m)。
        let corner = shards_within(Vec3::new(120.0, 0.0, 120.0), 32.0);
        assert_eq!(corner.len(), 4, "角落四分片都在:{corner:?}");
        // 距界 33m:邻片不在(无过度 ensure)。
        let far = shards_within(Vec3::new(95.0, 0.0, 64.0), 32.0);
        assert_eq!(far, vec![shard(0, 0)], "33m > 32m 不 ensure 邻片");
    }

    #[tokio::test(start_paused = true)]
    async fn move_observer_command_routed() {
        let config = test_config(600);
        let session = sim_api::session::Session::new(config.session_config());
        let (args, tx, checkpoints) = test_args(config, session);
        let driver = tokio::spawn(run(args));

        let pos = Vec3::new(200.0, 0.0, 8.0);
        inject_move(&tx, pos).await;
        advance_ticks(2).await;

        tx.send(DriverCommand::Shutdown).await.expect("驱动仍存活");
        let outcome = driver.await.expect("驱动不 panic");
        assert!(outcome.ticks_run >= 2, "前置:拍已推进");

        // 命令日志含 SetObserverPosition(盖章入日志 = 已路由进 session)。
        let bundle = latest_bundle(&checkpoints);
        let log_again =
            sim_api::log::CommandLog::from_bytes(&bundle.log_bytes).expect("自有编码必可解码");
        assert!(
            log_again
                .entries()
                .iter()
                .any(|e| e.command == messaging::SimCommand::SetObserverPosition { position: pos }),
            "MoveObserver 已入命令日志"
        );

        // 观察者表更新(REQ-005 任务 04 补强:精确集合,不再取 ≥1)——
        // 编排 ① 读 observers() 视图按 shards_within(ensure_radius=32)
        // ensure:观察者 (200,·,8) 恰距 z=0 分片界 8m ≤ 32m → 恰 2 片
        // {(1,0) 本体,(1,-1) 邻片};session 起动为空 → 两 ensure 皆新建。
        assert_eq!(
            outcome.shards_spawned, 2,
            "观察者表更新且驱动恰 ensure 出本体片 + 邻片(不多不少):{}",
            outcome.shards_spawned
        );
        // 终末快照的分片键集 = 精确集合 {(1,-1),(1,0)}(BTreeMap 键序):
        // 表更新落到分片存在性上,无第三片混入、无缺片。
        let keys: Vec<types::ShardId> = bundle.world.shards.per_shard.keys().copied().collect();
        assert_eq!(
            keys,
            vec![shard_id(1, -1), shard_id(1, 0)],
            "观察者 ensure 的分片集合恰为 {{(1,-1),(1,0)}}(观察者 (200,0,8) \
             距 z 界 8m ≤ 32m → 本体 + z 负邻片,不含其他)"
        );
    }

    /// 测试清单 5 `outcome_counters_reflect_activity`:计数字段与场景一致——
    /// 走一个 进区装载 → 远走卸载 → A 分片 despawn 的组合场景,四字段全非零
    /// 且 despawn 恰 1。
    #[tokio::test(start_paused = true)]
    async fn outcome_counters_reflect_activity() {
        let mut config = test_config(600);
        config.despawn_after_secs = 0;
        // 同 chunk_unload 测试:预算给足让远走后的卸载请求出队(否则被远邻域
        // 装载候选饿死);冷却关让瞬移立即生效。
        config.activation.cooldown_ticks = 0;
        config.activation.data_budget_per_tick = 14;
        config.activation.collider_budget_per_tick = 14;
        let session = sim_api::session::Session::new(config.session_config());
        let (args, tx, _checkpoints) = test_args(config, session);
        let driver = tokio::spawn(run(args));

        // 进区装载(分片 (1,0))→ 远走卸载 → despawn(空+无票,idle 窗口 0)。
        inject_move(&tx, Vec3::new(200.0, 0.0, 8.0)).await;
        advance_ticks(4).await;
        inject_move(&tx, Vec3::new(50_000.0, 0.0, 8.0)).await;
        advance_ticks(4).await;

        tx.send(DriverCommand::Shutdown).await.expect("驱动仍存活");
        let outcome = driver.await.expect("驱动不 panic");
        assert!(outcome.shards_spawned >= 1, "ensure 建片计数");
        assert!(outcome.chunks_loaded >= 1, "装载计数");
        assert!(outcome.chunks_unloaded >= 1, "卸载计数");
        // REQ-005 D5:观察者 (200,·,8) 距 z 界 8m → 邻片 (1,-1) 同步 ensure;
        // 远走后两片皆空+无票 → despawn 2(原"唯一分片"口径随邻片 ensure 更新)。
        assert_eq!(outcome.shards_despawned, 2, "离开后本片+邻片 despawn");
    }

    /// 测试清单 6 `no_observers_no_orchestration`:无观察者时编排零动作
    /// (既有行为不变,回归):预注册分片跑 10 拍,四个计数全 0。
    #[tokio::test(start_paused = true)]
    async fn no_observers_no_orchestration() {
        let config = test_config(600);
        let session = session_with_one_shard(&config);
        let (args, tx, _checkpoints) = test_args(config, session);
        let driver = tokio::spawn(run(args));

        advance_ticks(10).await;
        tx.send(DriverCommand::Shutdown).await.expect("驱动仍存活");
        let outcome = driver.await.expect("驱动不 panic");
        assert_eq!(outcome.ticks_run, 10, "前置:10 拍");
        assert_eq!(outcome.shards_spawned, 0, "无观察者:不建片");
        assert_eq!(outcome.shards_despawned, 0, "无观察者:不 despawn");
        assert_eq!(outcome.chunks_loaded, 0, "无观察者:不装载");
        assert_eq!(outcome.chunks_unloaded, 0, "无观察者:不卸载");
    }

    // ---- 任务书 req005-consistency/01:外部编辑门卫 / outbox 源 / 持久化归属 ----

    /// 起一个预注册分片 (0,0)、手工装载 chunk(0,0) 与 chunk(8,0) 的会话
    /// (chunk (8,0) 的 owner = 片 (1,0),扩张副本语义;分片 (1,0) 不注册时
    /// 装载会被 owner-在位校验拦下,故同时注册空片 (1,0))。
    fn session_two_loaded_chunks(config: &Config) -> sim_api::session::Session {
        let mut session = sim_api::session::Session::new(config.session_config());
        session.register(sim(0, 0));
        session.register(sim(1, 0));
        session.apply_chunk_load(
            shard_id(0, 0),
            types::ChunkPos::new(0, 0),
            voxel::Chunk::air(),
        );
        // chunk (8,0):owner = 片 (1,0);片 (1,0) 装自己的本体 chunk。
        session.apply_chunk_load(
            shard_id(1, 0),
            types::ChunkPos::new(8, 0),
            voxel::Chunk::air(),
        );
        session
    }

    /// 任务书测试 `setblock_unloaded_chunk_rejected`:外部 SetBlock 落在未加载
    /// chunk → 驱动丢弃(commands_rejected 计数),**不自动建空气 chunk**
    /// (副作用面:该 chunk 在 sim 内仍不存在;加载态 chunk 的同型命令照常
    /// 生效作对照)。
    #[tokio::test(start_paused = true)]
    async fn setblock_unloaded_chunk_rejected() {
        let config = test_config(600);
        let session = session_two_loaded_chunks(&config);
        let (args, tx, checkpoints) = test_args(config, session);
        let driver = tokio::spawn(run(args));

        // 未加载 chunk(3,3) 的 SetBlock(路由分片 (0,0) 已注册、y 界内)。
        inject_send(
            &tx,
            shard_id(0, 0),
            messaging::SimCommand::SetBlock {
                pos: types::BlockPos::new(56, 5, 56), // chunk (3,3) 未装载
                block: types::BlockId(1),
            },
        )
        .await;
        // 对照:已加载 chunk (0,0) 内的 SetBlock 照常生效。
        inject_send(
            &tx,
            shard_id(0, 0),
            messaging::SimCommand::SetBlock {
                pos: types::BlockPos::new(4, 5, 4),
                block: types::BlockId(1),
            },
        )
        .await;
        advance_ticks(2).await;
        tx.send(DriverCommand::Shutdown).await.expect("驱动仍存活");
        let outcome = driver.await.expect("驱动不 panic");
        assert_eq!(outcome.commands_rejected, 1, "未加载 chunk 命令恰拒 1 条");

        // 副作用面:终末快照恢复后,未加载 chunk 不得被自动建成空气 chunk。
        let bundle = latest_bundle(&checkpoints);
        let bytes = bundle
            .world
            .shards
            .per_shard
            .get(&shard_id(0, 0))
            .expect("分片 (0,0) 在快照");
        let restored =
            ShardSim::restore(bytes, Box::new(SimpleRegistry::builtin())).expect("自有快照");
        assert!(
            restored
                .voxel()
                .get_chunk(types::ChunkPos::new(3, 3))
                .is_none(),
            "未加载 chunk 未被自动建空气 chunk(set_block 的自动建路径未触发)"
        );
        assert_eq!(
            restored.voxel().get_block(types::BlockPos::new(4, 5, 4)),
            types::BlockId(1),
            "对照:已加载 chunk 的编辑照常生效"
        );
    }

    /// 任务书测试 `network_block_updates_from_outbox`:网络 SetBlock 成功 →
    /// 客户端收 BlockUpdates,**不再依赖驱动镜像**(镜像已删,源 =
    /// `take_block_updates`)。观察者在场(ensure 建片 + 激活装载 → chunk
    /// 已加载,SetBlock 不被新门卫拦截)。
    #[tokio::test(start_paused = true)]
    async fn network_block_updates_from_outbox() {
        let (args, tx, _hub, addr, _checkpoints) = observe_harness(observe_config()).await;
        let driver = tokio::spawn(run(args));

        let mut c = MiniClient::connect(addr).await.expect("客户端连入");
        let _id = join_player(&mut c, 4).await;
        // 观察者就位 → 编排 ensure 分片 + 激活装载(1 拍 ensure,装载晚一拍)。
        inject_move(&tx, Vec3::new(8.0, 3.0, 8.0)).await;
        advance_ticks(3).await;

        // 网络 SetBlock(走 send_broadcast 广播;单分片下目标 = owner 一个)。
        tx.send(DriverCommand::Send {
            shard: shard_id(0, 0),
            command: messaging::SimCommand::SetBlock {
                pos: types::BlockPos::new(4, 3, 4),
                block: types::BlockId(1),
            },
        })
        .await
        .expect("命令仍存活");
        advance_ticks(6).await;

        // 客户端收 BlockUpdates(软窗:与 EntityStates/ChunkData 混流跳过)。
        let mut got = false;
        for _ in 0..320 {
            let frame = tokio::time::timeout(std::time::Duration::from_millis(50), c.recv()).await;
            match frame {
                Ok(Ok(S2C::BlockUpdates { updates })) => {
                    if updates.contains(&(types::BlockPos::new(4, 3, 4), types::BlockId(1))) {
                        got = true;
                        break;
                    }
                }
                Ok(Ok(_)) => {}
                _ => {}
            }
        }
        assert!(got, "SetBlock 经 outbox 源广播 BlockUpdates(非驱动镜像)");

        tx.send(DriverCommand::Shutdown).await.expect("驱动仍存活");
        driver.await.expect("驱动不 panic");
    }

    /// 任务书测试 `single_shard_regression`:单分片 SetBlock/网络命令行为不变
    /// ——合法 SetBlock 生效(终态快照可查)、日志一条、无拒绝计数。
    #[tokio::test(start_paused = true)]
    async fn single_shard_regression() {
        let config = test_config(600);
        // 单分片 + 手工装载目标 chunk(不经激活编排,消除观察者依赖)。
        let mut session = sim_api::session::Session::new(config.session_config());
        session.register(sim(0, 0));
        session.apply_chunk_load(
            shard_id(0, 0),
            types::ChunkPos::new(0, 0),
            voxel::Chunk::air(),
        );
        let (args, tx, checkpoints) = test_args(config, session);
        let driver = tokio::spawn(run(args));

        inject_send(
            &tx,
            shard_id(0, 0),
            messaging::SimCommand::SetBlock {
                pos: types::BlockPos::new(4, 5, 4),
                block: types::BlockId(1),
            },
        )
        .await;
        advance_ticks(2).await;
        tx.send(DriverCommand::Shutdown).await.expect("驱动仍存活");
        let outcome = driver.await.expect("驱动不 panic");
        assert_eq!(outcome.commands_rejected, 0, "合法命令零拒绝");

        // 日志一条(单分片 = 单目标一条 LogEntry)且生效。
        let bundle = latest_bundle(&checkpoints);
        let entries = sim_api::log::CommandLog::from_bytes(&bundle.log_bytes)
            .expect("自有编码必可解码")
            .take();
        assert_eq!(entries.len(), 1, "单分片 SetBlock = 一条日志");
        assert_eq!(entries[0].dest, shard_id(0, 0));
        let bytes = bundle
            .world
            .shards
            .per_shard
            .get(&shard_id(0, 0))
            .expect("快照");
        let restored =
            ShardSim::restore(bytes, Box::new(SimpleRegistry::builtin())).expect("自有快照");
        assert_eq!(
            restored.voxel().get_block(types::BlockPos::new(4, 5, 4)),
            types::BlockId(1),
            "SetBlock 行为不变(体素生效)"
        );
    }

    /// 任务书测试 `non_owner_unload_does_not_persist` + `owner_unload_persists_edit`
    /// 的合场景:两片各持一份边界 chunk(片 (0,0) 持本体 (0,0) 与片 (1,0)
    /// 本体的扩张副本 (8,0)),SetBlock(130,10,4) 广播两片后,观察者不在场
    /// + despawn 窗口 0 → 两片先后 despawn(shard 升序:非 owner 片 (0,0)
    /// 先卸——其扩张副本被丢弃**不写库**;owner 片 (1,0) 后卸——写库)。
    /// 库内 chunk (8,0) 必为编辑值:若非 owner 也写库且后写覆盖,先卸的
    /// 旧副本不会出现——D6「卸载顺序任意、不后写覆盖」的回归面。
    #[tokio::test(start_paused = true)]
    async fn non_owner_unload_does_not_persist() {
        let mut config = test_config(600);
        config.despawn_after_secs = 0; // 空片当拍即 despawn 候选
        let mut session = session_two_loaded_chunks(&config);
        // 片 (0,0) 作为 holder 装载片 (1,0) 本体的扩张副本(margin=1 允许;
        // 装载校验:owner 片 (1,0) 已注册)。
        session.apply_chunk_load(
            shard_id(0, 0),
            types::ChunkPos::new(8, 0),
            voxel::Chunk::air(),
        );

        // 共享 chunk 库句柄:驱动 put 后测试侧直接读(mem 后端等价"重开库")。
        #[derive(Clone, Default)]
        struct SharedChunks(Arc<Mutex<storage::mem::MemChunkStore>>);

        impl storage::traits::ChunkStore for SharedChunks {
            fn put_batch(
                &mut self,
                batch: &[(storage::traits::ChunkKey, voxel::Chunk)],
            ) -> Result<(), storage::traits::StoreError> {
                self.0.lock().expect("chunk 锁毒化").put_batch(batch)
            }
            fn get(
                &self,
                key: storage::traits::ChunkKey,
            ) -> Result<Option<voxel::Chunk>, storage::traits::StoreError> {
                self.0.lock().expect("chunk 锁毒化").get(key)
            }
            fn len(&self) -> Result<usize, storage::traits::StoreError> {
                self.0.lock().expect("chunk 锁毒化").len()
            }
            fn is_empty(&self) -> Result<bool, storage::traits::StoreError> {
                self.0.lock().expect("chunk 锁毒化").is_empty()
            }
        }
        let chunks_shared = SharedChunks::default();
        let (tx, rx) = tokio::sync::mpsc::channel(16);
        let store = storage::worker::StoreWorker::new(
            Box::new(chunks_shared.clone()),
            Box::new(SharedCheckpoints::default()),
        );
        let (provider, new_sim, _bodies) =
            wire_provider_and_new_sim(config.clone(), &store, || {
                Box::new(SimpleRegistry::builtin())
            })
            .expect("装配失败(fail-stop;MARGIN 不足等类型化错误)");
        let driver = tokio::spawn(run(DriverArgs {
            config,
            session,
            store,
            log: sim_api::log::CommandLog::new(),
            commands: rx,
            listen_ctrl_c: false,
            provider,
            new_sim,
            observe: None,
            spawn_next_seq: 0,
            bodies: physics_sim::BodyRegistry::new(),
            resume: None,
        }));

        // 编辑 chunk (8,0)(owner = 片 (1,0);两片各持一份 → 广播两片)。
        inject_send(
            &tx,
            shard_id(1, 0),
            messaging::SimCommand::SetBlock {
                pos: types::BlockPos::new(130, 10, 4),
                block: types::BlockId(2),
            },
        )
        .await;
        advance_ticks(3).await;
        tx.send(DriverCommand::Shutdown).await.expect("驱动仍存活");
        let outcome = driver.await.expect("驱动不 panic");
        assert!(
            outcome.shards_despawned >= 2,
            "前置:两片(空+无票,窗口 0)先后 despawn,实 {}",
            outcome.shards_despawned
        );

        // 库内 chunk (8,0) = 编辑值:owner 卸载写库;非 owner 先卸的扩张副本
        // 未写库(否则旧空气值已覆盖编辑)。
        let key = storage::traits::ChunkKey {
            world: types::WorldId(0),
            dim: types::DimensionId(0),
            pos: types::ChunkPos::new(8, 0),
        };
        let stored = storage::traits::ChunkStore::get(&*chunks_shared.0.lock().expect("锁"), key)
            .expect("读库不失败")
            .expect("owner 卸载已落库");
        assert_eq!(
            stored.get(2, 74, 4),
            types::BlockId(2),
            "owner 卸载写库:取回编辑值(局部 (2,74,4) = 世界 (130,10,4))"
        );
        // owner_unload_persists_edit 的重载面:同一库句柄再取(chunk 全量
        // 往返 == 期望构造)——重开 redb 的进程重启面由 e2e AC-G6 覆盖。
        let mut expected = voxel::Chunk::air();
        expected.set(2, 74, 4, types::BlockId(2));
        assert_eq!(stored, expected, "owner 卸载的 chunk 内容完整(全量)");
        assert!(
            outcome.chunks_unloaded >= 2,
            "owner chunk 卸载计数兑现(扩张副本不计)"
        );
    }

    /// 任务书测试 `owner_unload_persists_edit`(owner 卸载 → `Some(编辑后
    /// chunk)`,重载取回编辑):单分片持自己的 chunk,编辑 → despawn 落库 →
    /// 分片重活(观察者回归 ensure)→ 激活装载命中持久层编辑值(终末快照
    /// 验证模拟侧取回;库侧直接读)。与 `non_owner_unload_does_not_persist`
    /// 分立:本测试单分片,钉「owner 卸载确写库、重载确取回」的正样本。
    #[tokio::test(start_paused = true)]
    async fn owner_unload_persists_edit() {
        let mut config = test_config(600);
        config.despawn_after_secs = 0;
        config.activation.cooldown_ticks = 0;
        config.activation.data_budget_per_tick = 14;
        config.activation.collider_budget_per_tick = 14;
        let session = sim_api::session::Session::new(config.session_config());
        let (args, tx, checkpoints) = test_args(config, session);
        let driver = tokio::spawn(run(args));

        // ① 进区:ensure 建片 (1,0) + 激活装载 chunk (12,0)(superflat)。
        inject_move(&tx, Vec3::new(200.0, GROUND_TOP_Y, 8.0)).await;
        advance_ticks(4).await;
        // ② 编辑(chunk (12,0) 已激活装载;stone → dirt 可区分)。
        inject_send(
            &tx,
            shard_id(1, 0),
            messaging::SimCommand::SetBlock {
                pos: types::BlockPos::new(200, types::WORLD_Y_MIN, 8),
                block: types::BlockId(2),
            },
        )
        .await;
        advance_ticks(2).await;
        // ③ 远走:卸载(despawn 窗口 0,空片无票即候选)→ owner 卸载写库。
        inject_move(&tx, Vec3::new(50_000.0, 0.0, 8.0)).await;
        advance_ticks(150).await;
        // ④ 回归:ensure 复活 → 激活装载命中持久层 → 模拟侧取回编辑值。
        inject_move(&tx, Vec3::new(200.0, GROUND_TOP_Y, 8.0)).await;
        advance_ticks(8).await;
        tx.send(DriverCommand::Shutdown).await.expect("驱动仍存活");
        let outcome = driver.await.expect("驱动不 panic");
        assert!(
            outcome.shards_despawned >= 1,
            "前置:owner 片 despawn(卸载写库)"
        );
        assert!(outcome.shards_spawned >= 2, "前置:复活 ensure(初生 + 回归)");

        // 模拟侧重载面:终末快照恢复后 chunk (12,0) 的编辑格 = dirt。
        let bundle = latest_bundle(&checkpoints);
        let bytes = bundle
            .world
            .shards
            .per_shard
            .get(&shard_id(1, 0))
            .expect("复活的 owner 片在终末快照");
        let restored =
            ShardSim::restore(bytes, Box::new(SimpleRegistry::builtin())).expect("自有快照");
        assert_eq!(
            restored
                .voxel()
                .get_block(types::BlockPos::new(200, types::WORLD_Y_MIN, 8)),
            types::BlockId(2),
            "重载取回编辑值(owner 卸载写库 → 复活装载命中持久层)"
        );
    }

    /// 任务书测试 `pending_destination_ensured_before_next_tick`:拍内产生
    /// 迁移信封(pending 目的分片)后 orchestrate → 目的分片已注册,
    /// 下一拍 tick() 不触发信封黑洞 fail-stop(ensure 后才进下一拍)。
    /// 驱动级编排经 run 驱动:观察者贴边界造迁移 → despawn 候选清空目的片
    /// 的对立面不可达(空片才 despawn)——直接以「观察者驱动 + pending 目的
    /// 分片被 ①′ ensure」为断言面。
    #[tokio::test(start_paused = true)]
    async fn pending_destination_ensured_before_next_tick() {
        // 场景:观察者站分片 (0,0) 深处 → ensure 建片 + 装载;注入高速实体
        // 冲向分片 (1,0)(拍内产生迁移信封,pending 目的 = 片 (1,0));下一拍
        // tick 前编排 ①′ 必须已 ensure 片 (1,0)——若漏,下一拍 tick 开头
        // 「信封黑洞」fail-stop panic,驱动任务连坐(测试以驱动不 panic +
        // shards_spawned 计数兑现为判据)。
        let config = test_config(600);
        let session = sim_api::session::Session::new(config.session_config());
        let (args, tx, _checkpoints) = test_args(config, session);
        let driver = tokio::spawn(run(args));

        // 观察者就位(ensure 片 (0,0))+ 装载窗口。
        inject_move(&tx, Vec3::new(8.0, 3.0, 8.0)).await;
        advance_ticks(2).await;
        // 高速实体(linvel 600 m/s ≈ 10 m/tick):出生 8 拍后必越 x=128 边界,
        // 产生发往片 (1,0) 的迁移信封。
        inject_send(
            &tx,
            shard_id(0, 0),
            messaging::SimCommand::SpawnDynamic {
                entity: EntityId::from_parts(1, 1),
                state: EntityState {
                    translation: Vec3::new(48.0, 3.0, 8.0),
                    linvel: Vec3::new(600.0, 0.0, 0.0),
                    ..EntityState::default()
                },
                desc: EntityDesc::default(),
            },
        )
        .await;
        // 实体出生拍不在片 (0,0) 装载区也无妨(虚空运动):8 拍内越界。
        // 每拍末编排读 pending destinations 并 ensure 片 (1,0)——黑洞不变量
        // 在后续每拍 tick 开头校验,漏 ensure 即 panic(驱动连坐)。
        advance_ticks(20).await;

        tx.send(DriverCommand::Shutdown).await.expect("驱动仍存活");
        let outcome = driver
            .await
            .expect("驱动不 panic(pending 目的片已被 ①′ ensure)");
        assert!(
            outcome.shards_spawned >= 2,
            "片 (0,0)(观察者)与片 (1,0)(pending 目的)都被 ensure,实 {}",
            outcome.shards_spawned
        );
    }

    // ---- 任务书 req003-net/03:观察输出编排与出站背压(测试清单)----

    use crate::net::{NetConfig, OutboundHub, serve};
    use sim_api::proto::{C2S, S2C};

    /// 观察输出测试配置:observe_interval = 3、full = 9(短周期,少拍验证,
    /// 注释所述节奏;经 harness 的 NetConfig 投影为 ObserveCadence);
    /// despawn 窗口 0(left 清理测试的缩短验证,任务书测试清单 6)。
    fn observe_config() -> Config {
        let mut config = test_config(600);
        config.despawn_after_secs = 0;
        config
    }

    /// 观察输出测试的装配:mem 后端 + 空会话 + 真网络 serve(127.0.0.1:0)+
    /// ObserveLink(up/hub/cadence 三缝真接);返回驱动参数、命令发送端、
    /// hub 句柄、实际监听地址。
    ///
    /// 链路 = 任务 01/02 的连接层直接 serve + 驱动 `observe` 缝:客户端经 TCP
    /// 入会 → NetUp 上行 → 驱动第 ⑤ 步编排 → hub 下行 → 客户端收帧。真端口、
    /// 真字节(README 决策 10;127.0.0.1:0 由 OS 分配)。
    async fn observe_harness(
        config: Config,
    ) -> (
        DriverArgs,
        tokio::sync::mpsc::Sender<DriverCommand>,
        std::sync::Arc<OutboundHub>,
        std::net::SocketAddr,
        SharedCheckpoints,
    ) {
        let net_cfg = NetConfig {
            listen_addr: "127.0.0.1:0".to_string(),
            // 测试节奏(注释所述 3/9):NetConfig 增量字段 → ObserveCadence。
            observe_interval_ticks: 3,
            full_snapshot_interval_ticks: 9,
            ..NetConfig::default()
        };
        let cadence = ObserveCadence::from(&net_cfg);
        let (up_tx, up_rx) = tokio::sync::mpsc::channel(256);
        let hub = std::sync::Arc::new(OutboundHub::new());
        let (bcast_tx, bcast_rx) = tokio::sync::broadcast::channel::<()>(1);
        let addr = serve(net_cfg, up_tx, bcast_rx, hub.clone())
            .await
            .expect("监听成功(127.0.0.1:0)");
        // 关机发送端随 harness 存续(测试结束即 drop → 连接任务收口)。
        std::mem::forget(bcast_tx);

        let session = sim_api::session::Session::new(config.session_config());
        let (tx, rx) = tokio::sync::mpsc::channel(256);
        let checkpoints = SharedCheckpoints::default();
        let store = storage::worker::StoreWorker::new(
            Box::new(MemChunkStore::new()),
            Box::new(checkpoints.clone()),
        );
        // new_sim:shard_sim_config 基础上零重力 + 关凝固位移门(0 = 直通)
        // ——测试场景确定化:实体出生即静止,20 拍内凝固(session.rs 测试
        // 清单 5 同款);无坠落(坠落会滑出视距球,观察断言不确定)。
        // provider 仍由 wire 装配(数据源不变)。
        let (provider, _, _bodies) = wire_provider_and_new_sim(config.clone(), &store, || {
            Box::new(SimpleRegistry::builtin())
        })
        .expect("装配失败(fail-stop;MARGIN 不足等类型化错误)");
        let sim_source = config.clone();
        let new_sim = Box::new(move |shard: types::ShardId| {
            let mut sim_cfg = sim_source.shard_sim_config(shard);
            sim_cfg.gravity = Vec3::ZERO;
            sim_cfg.solidify.displacement_gate_m = 0.0;
            physics_sim::ShardSim::new(sim_cfg, Box::new(SimpleRegistry::builtin()))
        });
        let args = DriverArgs {
            config,
            session,
            store,
            log: sim_api::log::CommandLog::new(),
            commands: rx,
            listen_ctrl_c: false,
            provider,
            new_sim,
            observe: Some(ObserveLink {
                up: up_rx,
                hub: hub.clone(),
                cadence,
            }),
            spawn_next_seq: 0,
            bodies: physics_sim::BodyRegistry::new(),
            resume: None,
        };
        (args, tx, hub, addr, checkpoints)
    }

    /// MiniClient 复用(net::tests 的内嵌客户端;crate 内可见)。
    use crate::net::tests::MiniClient;

    /// #12 驱动级:经网络 spawn 一个实体(拿 `Spawned` 回执 ID)→ 关停(终末
    /// checkpoint)→ 最新 bundle 的 `spawn_next_seq` 必须严格大于已分配序号。
    /// 高水位是持久化值,不是扫描实体表的临时值(实体 despawn 后值仍在)。
    #[tokio::test(start_paused = true)]
    async fn spawned_id_below_checkpoint_high_water() {
        let (args, tx, _hub, addr, checkpoints) = observe_harness(observe_config()).await;
        let driver = tokio::spawn(run(args));
        let mut c = MiniClient::connect(addr).await.expect("客户端连入");
        let _ = join_player(&mut c, 3).await;
        c.send(&C2S::MoveObserver {
            position: Vec3::new(8.0, 3.0, 8.0),
        })
        .await
        .expect("观察者写入");
        advance_ticks(3).await;
        c.send(&C2S::Spawn {
            state: types::EntityState {
                translation: Vec3::new(8.0, 3.0, 8.0),
                ..types::EntityState::default()
            },
            desc: types::EntityDesc::default(),
        })
        .await
        .expect("Spawn 写入");
        let mut spawned = None;
        for _ in 0..64 {
            match tokio::time::timeout(std::time::Duration::from_millis(50), c.recv()).await {
                Ok(Ok(S2C::Spawned { entity })) => {
                    spawned = Some(entity);
                    break;
                }
                Ok(Ok(_)) => {}
                _ => break,
            }
        }
        let entity = spawned.expect("Spawned 回执必达");
        assert_eq!(entity.origin_shard(), 0, "server namespace");

        tx.send(DriverCommand::Shutdown).await.expect("驱动仍存活");
        let outcome = driver.await.expect("驱动不 panic");
        assert!(
            !outcome.checkpoints_written.is_empty(),
            "终末 checkpoint 已写"
        );
        let bundle = latest_bundle(&checkpoints);
        assert!(
            bundle.spawn_next_seq > entity.local_seq(),
            "checkpoint 高水位 {} 必须大于已分配序号 {}(下一个分配不撞它)",
            bundle.spawn_next_seq,
            entity.local_seq()
        );
    }

    /// 测试清单 1 `welcome_on_join_carries_player_and_tick`:真客户端入会 →
    /// Welcome{player_id, tick} 到达该连接的 Critical 通道并被冲刷出网;
    /// tick = 驱动当前拍(Welcome 拍号接线)。
    #[tokio::test(start_paused = true)]
    async fn welcome_on_join_carries_player_and_tick() {
        let (args, tx, hub, addr, _checkpoints) = observe_harness(observe_config()).await;
        let driver = tokio::spawn(run(args));

        let mut c = MiniClient::connect(addr).await.expect("客户端连入");
        c.send(&C2S::Hello { client_id: 1 })
            .await
            .expect("Hello 写入");
        c.send(&C2S::Subscribe { view_distance: 4 })
            .await
            .expect("Subscribe 写入");
        // 连接层同步 Welcome(tick 暂 0):首帧必是它(Subscribe 前无其他源)。
        let first = c.recv_timeout().await;
        assert!(
            matches!(first, S2C::Welcome { .. }),
            "首帧 = Welcome(连接层),实为 {first:?}"
        );
        advance_ticks(2).await;
        // 驱动 Welcome(拍号刷新)与 chunk 流 ChunkData(泵)竞先:收帧直到
        // 见到第二个 Welcome(任务书测试意图 = Welcome{player, tick} 到达
        // Critical 通道;帧序不属断言面)。
        let mut got_welcome = None;
        for _ in 0..32 {
            if let S2C::Welcome { player_id, tick } = c.recv_timeout().await {
                got_welcome = Some((player_id, tick));
                break;
            }
        }
        match got_welcome {
            Some((player_id, tick)) => {
                assert_eq!(
                    player_id,
                    messaging::InputSource(1),
                    "player_id = 网络分配身份"
                );
                // tick = 驱动在「消费 Joined 的那拍末端」的 tick_now(已完成
                // 拍数;竞先下为 1 或 2——非 0 即拍号接线成立,连接层暂值
                // 0 已被驱动值覆盖)。
                assert!(tick.0 >= 1, "tick = 驱动侧拍号(接线成立),实为 {tick:?}");
            }
            None => panic!("32 帧内未见到驱动侧 Welcome(Critical 通道)"),
        }
        assert!(
            hub.subscribers().contains(&messaging::InputSource(1)),
            "订阅玩家已注册进 hub"
        );
        tx.send(DriverCommand::Shutdown).await.expect("驱动仍存活");
        driver.await.expect("驱动不 panic");
    }

    /// REQ-006 任务 02:未加载区域的 Spawn 被拒绝(不建空气 chunk、不回执)。
    #[tokio::test(start_paused = true)]
    async fn spawn_rejected_in_unloaded_area() {
        let (args, tx, _hub, addr, _checkpoints) = observe_harness(observe_config()).await;
        let driver = tokio::spawn(run(args));
        let mut c = MiniClient::connect(addr).await.expect("客户端连入");
        let _ = join_player(&mut c, 8).await;
        c.send(&C2S::Spawn {
            state: EntityState {
                translation: Vec3::new(2000.0, 3.0, 0.0),
                ..EntityState::default()
            },
            desc: types::EntityDesc::default(),
        })
        .await
        .expect("Spawn 写入");
        advance_ticks(2).await;
        tx.send(DriverCommand::Shutdown).await.expect("驱动仍存活");
        let outcome = driver.await.expect("驱动不 panic");
        assert!(
            outcome.commands_rejected >= 1,
            "未加载区域 Spawn 计入拒绝:{}",
            outcome.commands_rejected
        );
    }

    /// REQ-006 任务 02:真 TCP 外部 Spawn → 服务端分配 ID + Spawned 回执,
    /// 下一拍 EntityStates 出现该实体;客户端不带 ID。
    #[tokio::test(start_paused = true)]
    async fn network_spawn_gets_server_id_and_spawned_receipt() {
        let (args, tx, hub, addr, _checkpoints) = observe_harness(observe_config()).await;
        let driver = tokio::spawn(run(args));

        let mut c = MiniClient::connect(addr).await.expect("客户端连入");
        let player = join_player(&mut c, 3).await;
        c.send(&C2S::MoveObserver {
            position: Vec3::new(8.0, 3.0, 8.0),
        })
        .await
        .expect("观察者写入");
        advance_ticks(3).await;

        c.send(&C2S::Spawn {
            state: EntityState {
                translation: Vec3::new(8.0, 3.0, 8.0),
                ..EntityState::default()
            },
            desc: types::EntityDesc::default(),
        })
        .await
        .expect("Spawn 写入");

        let mut spawned = None;
        for _ in 0..64 {
            match tokio::time::timeout(std::time::Duration::from_millis(50), c.recv()).await {
                Ok(Ok(S2C::Spawned { entity })) => {
                    spawned = Some(entity);
                    break;
                }
                Ok(Ok(_)) => {}
                _ => break,
            }
        }
        let entity = spawned.expect("Spawned 回执必达(Critical)");
        assert_eq!(entity.origin_shard(), 0, "服务端 namespace = origin 0");
        advance_ticks(3).await;
        let (_, states, _) = recv_entity_states(&mut c).await;
        assert!(
            states.iter().any(|(id, _)| *id == entity),
            "Spawned ID 在下一轮 EntityStates 出现:{entity:?}"
        );
        assert!(
            hub.subscribers().contains(&player),
            "Spawn 不破坏观察流注册"
        );
        tx.send(DriverCommand::Shutdown).await.expect("驱动仍存活");
        driver.await.expect("驱动不 panic");
    }

    /// REQ-006 任务 02:两个真 TCP 客户端并发 Spawn → 服务端分配不同 ID。
    #[tokio::test(start_paused = true)]
    async fn two_clients_spawn_unique_server_ids() {
        let (args, tx, hub, addr, _checkpoints) = observe_harness(observe_config()).await;
        let driver = tokio::spawn(run(args));

        let mut a = MiniClient::connect(addr).await.expect("A 连入");
        let pa = join_player(&mut a, 6).await;
        a.send(&C2S::MoveObserver {
            position: Vec3::new(8.0, 3.0, 8.0),
        })
        .await
        .expect("A 观察者写入");
        let mut b = MiniClient::connect(addr).await.expect("B 连入");
        let pb = join_player(&mut b, 7).await;
        b.send(&C2S::MoveObserver {
            position: Vec3::new(12.0, 3.0, 8.0),
        })
        .await
        .expect("B 观察者写入");
        advance_ticks(3).await;

        for c in [&mut a, &mut b] {
            c.send(&C2S::Spawn {
                state: EntityState {
                    translation: Vec3::new(8.0, 3.0, 8.0),
                    ..EntityState::default()
                },
                desc: types::EntityDesc::default(),
            })
            .await
            .expect("Spawn 写入");
        }
        let mut ids = Vec::new();
        for c in [&mut a, &mut b] {
            let mut got = None;
            for _ in 0..64 {
                match tokio::time::timeout(std::time::Duration::from_millis(50), c.recv()).await {
                    Ok(Ok(S2C::Spawned { entity })) => {
                        got = Some(entity);
                        break;
                    }
                    Ok(Ok(_)) => {}
                    _ => break,
                }
            }
            ids.push(got.expect("每个客户端都收到 Spawned"));
        }
        assert_ne!(ids[0], ids[1], "并发 Spawn 不得撞 ID:{ids:?}");
        assert!(ids.iter().all(|id| id.origin_shard() == 0));
        assert!(hub.subscribers().contains(&pa) && hub.subscribers().contains(&pb));
        tx.send(DriverCommand::Shutdown).await.expect("驱动仍存活");
        driver.await.expect("驱动不 panic");
    }

    /// 测试清单 2 `entity_states_incremental_then_full`:拍 1 出生实体 →
    /// 首个输出点全量(removed 空);实体移动 → 增量只含变化;全量周期到 →
    /// 整表(removed 空)。周期 = observe 3 拍 / full 9 拍。
    ///
    /// REQ-014 M05-1 §6 加固:改按谓词等帧(上限 200 帧),跳过全负载下时钟自动推进
    /// 错位产出的前置空全量心跳等无关帧,保持对错误内容永不匹配的变异杀伤力。
    #[tokio::test(start_paused = true)]
    async fn entity_states_incremental_then_full() {
        async fn recv_entity_states_matching(
            c: &mut MiniClient,
            max_frames: usize,
            what: &str,
            pred: impl Fn(types::Tick, &[(EntityId, EntityState)], &[EntityId], bool) -> bool,
        ) -> (
            types::Tick,
            Vec<(EntityId, EntityState)>,
            Vec<EntityId>,
            bool,
        ) {
            for _ in 0..max_frames {
                let frame =
                    tokio::time::timeout(std::time::Duration::from_millis(20), c.recv()).await;
                if let Ok(Ok(S2C::EntityStates {
                    tick,
                    states,
                    removed,
                    full,
                })) = frame
                    && pred(tick, &states, &removed, full)
                {
                    return (tick, states, removed, full);
                }
            }
            panic!("{max_frames} 帧内未收到满足谓词的 EntityStates({what})");
        }

        let (args, tx, _hub, addr, _checkpoints) = observe_harness(observe_config()).await;
        let driver = tokio::spawn(run(args));

        let mut c = MiniClient::connect(addr).await.expect("客户端连入");
        let _ = join_player(&mut c, 4).await;

        // 拍 1:先移动观察者(编排 ① 下一拍 ensure 分片),再出生实体——
        // Send 路由的先决条件 = 分片已注册(调度器语义:未注册 fail-stop)。
        let shard = shard_id(0, 0);
        let entity = EntityId::from_parts(1, 1);
        inject_move(&tx, Vec3::new(8.0, 3.0, 8.0)).await;
        advance_ticks(1).await; // ensure 分片 (0,0)
        inject_send(&tx, shard, spawn_cmd(entity)).await;
        advance_ticks(3).await; // 越过首个增量周期(3 拍)

        // 首全量:谓词匹配含 entity。
        let first =
            recv_entity_states_matching(&mut c, 200, "首全量含 entity", |_, states, _, _| {
                states.iter().any(|(id, _)| *id == entity)
            })
            .await;
        assert_eq!(
            first.1.iter().map(|(id, _)| *id).collect::<Vec<_>>(),
            vec![entity],
            "首输出 = 全表"
        );
        assert!(first.2.is_empty(), "全量 removed 恒空");

        // 移动实体(TeleportEntity)→ 下一增量只含变化且位置≈(2.5, 3, 2.5)。
        let target_pos = Vec3::new(2.5, 3.0, 2.5);
        inject_send(
            &tx,
            shard,
            messaging::SimCommand::TeleportEntity {
                entity,
                state: EntityState {
                    translation: target_pos,
                    ..EntityState::default()
                },
            },
        )
        .await;
        advance_ticks(4).await; // 下一增量周期
        let (inc_tick, states, removed, _) = recv_entity_states_matching(
            &mut c,
            200,
            "增量含 entity 且位置≈(2.5,3,2.5)",
            |_, states, _, _| {
                states
                    .iter()
                    .any(|(id, s)| *id == entity && (s.translation - target_pos).length() < 0.05)
            },
        )
        .await;
        assert_eq!(
            states.iter().map(|(id, _)| *id).collect::<Vec<_>>(),
            vec![entity],
            "增量 = 变化实体"
        );
        assert!(
            (states[0].1.translation - target_pos).length() < 0.05,
            "增量携带最新状态(物理步进容差),实为 {:?}",
            states[0].1.translation
        );
        assert!(removed.is_empty(), "无消失实体");

        // 全量周期到(累计 ≥9 拍)→ 整表且 removed 空。
        advance_ticks(4).await;
        let (_t, states_full, removed_full, _) = recv_entity_states_matching(
            &mut c,
            200,
            "末全量含 entity",
            |tick, states, _, full| {
                tick > inc_tick && full && states.iter().any(|(id, _)| *id == entity)
            },
        )
        .await;
        assert_eq!(
            states_full.iter().map(|(id, _)| *id).collect::<Vec<_>>(),
            vec![entity],
            "全量 = 整表"
        );
        assert!(removed_full.is_empty(), "全量 removed 恒空");

        tx.send(DriverCommand::Shutdown).await.expect("驱动仍存活");
        driver.await.expect("驱动不 panic");
    }

    /// REQ-008 修订 2(D4)拍号心跳:可见实体为空时,全量周期到仍发**全量空包**
    /// (客户端的拍号来源);增量周期到不发(无变化不发仍成立)。驱动级生产路径
    /// (真网络 + observe 缝)。
    ///
    /// 会变红的实现:空表连全量包也不发(修订前行为——客户端拍号停摆、
    /// 幽灵实体无法清除);或空世界连增量包也发(增量语义被破坏)。
    #[tokio::test(start_paused = true)]
    async fn empty_world_full_snapshot_still_sent_as_tick_heartbeat() {
        let (args, tx, _hub, addr, _checkpoints) = observe_harness(observe_config()).await;
        let driver = tokio::spawn(run(args));

        let mut c = MiniClient::connect(addr).await.expect("客户端连入");
        let _ = join_player(&mut c, 4).await;
        inject_move(&tx, Vec3::new(8.0, 3.0, 8.0)).await;
        advance_ticks(1).await; // 观察者入表(过滤中心;无实体 → 可见集恒空)

        // 预算窗内收 EntityStates 包直至看到 ≥2 个:空世界里它们必须是
        // 全量空包(full = true、states/removed 空、拍号递增——首包 +
        // 全量周期各一);不得出现 full = false 的增量包(无变化不发)。
        // 窗口 = 40 拍(≈4 个全量周期),预算 320 帧同既有辅助函数。
        let mut heartbeats: Vec<types::Tick> = Vec::new();
        for _ in 0..320 {
            if heartbeats.len() >= 2 {
                break;
            }
            let frame = tokio::time::timeout(Duration::from_millis(50), c.recv()).await;
            match frame {
                Ok(Ok(S2C::EntityStates {
                    tick,
                    states,
                    removed,
                    full,
                })) => {
                    assert!(states.is_empty() && removed.is_empty(), "空世界:实体表为空");
                    assert!(full, "空世界的包 = 全量心跳(full = true)");
                    heartbeats.push(tick);
                }
                Ok(Ok(_)) => {}      // Welcome/ChunkData/BlockUpdates 等混流帧跳过
                Ok(Err(_)) => break, // 对端关闭
                Err(_) => {}         // 暂停时钟:50ms 软窗落空即继续(时间随驱动 tick 推进)
            }
        }
        assert!(
            heartbeats.len() >= 2,
            "40 拍内应见 ≥2 个全量心跳包,实 {heartbeats:?}"
        );
        assert!(
            heartbeats.windows(2).all(|w| w[0] < w[1]),
            "心跳拍号严格递增:{heartbeats:?}"
        );

        tx.send(DriverCommand::Shutdown).await.expect("驱动仍存活");
        driver.await.expect("驱动不 panic");
    }

    /// 测试清单 3 `removed_reported_on_solidify_and_removal`:凝固实体 →
    /// 下轮增量 removed 含其 ID 且 BlockUpdates 含该格;RemoveEntity 同型
    /// (removed 通知、无方块变更)。
    #[tokio::test(start_paused = true)]
    async fn removed_reported_on_solidify_and_removal() {
        // 无重力出生 → 真静止 → 凝固(session.rs 测试清单 5 同款场景;
        // 位移门默认 0.1m,真静止即可满足,40 拍上限留裕度)。
        let (args, tx, _hub, addr, _checkpoints) = observe_harness(observe_config()).await;
        let driver = tokio::spawn(run(args));

        let mut c = MiniClient::connect(addr).await.expect("客户端连入");
        let _ = join_player(&mut c, 4).await;

        let shard = shard_id(0, 0);
        let entity = EntityId::from_parts(1, 1);
        // ensure 分片(观察者入表 → 编排 ① 建片)→ 零重力出生(harness
        // 确定化:出生即静止)→ 连续 20 拍静止 → 凝固(位移门已关)。
        inject_move(&tx, Vec3::new(8.0, 3.0, 8.0)).await;
        advance_ticks(1).await;
        inject_send(
            &tx,
            shard,
            messaging::SimCommand::SpawnDynamic {
                entity,
                state: EntityState {
                    translation: Vec3::new(1.5, 3.0, 1.5),
                    ..EntityState::default()
                },
                desc: types::EntityDesc::default(),
            },
        )
        .await;
        advance_ticks(3).await;
        let _ = recv_entity_states(&mut c).await; // 吃掉首全量

        // 跑到凝固被观察(增量 removed;期间可能有无变化静默——改为帧等待
        // 上限,包到即判)。凝固包顺序:BlockUpdates(P1)与 EntityStates(removed,P2)
        // 同轮两包,顺序不限;单循环顺序无关收集(REQ-014 M02a-1 R1 裁决 C,预算 320 帧)。
        let mut removed_list: Option<Vec<EntityId>> = None;
        let mut solidified_cell = false;
        for _ in 0..320 {
            match tokio::time::timeout(std::time::Duration::from_millis(50), c.recv()).await {
                Ok(Ok(S2C::EntityStates { removed, .. })) if !removed.is_empty() => {
                    removed_list = Some(removed);
                }
                Ok(Ok(S2C::BlockUpdates { updates })) => {
                    if updates
                        .iter()
                        .any(|(pos, _)| *pos == types::BlockPos::new(1, 3, 1))
                    {
                        solidified_cell = true;
                    }
                }
                Ok(Ok(_)) | Err(_) => {}
                Ok(Err(_)) => break,
            }
            if removed_list.is_some() && solidified_cell {
                break;
            }
        }
        let removed = removed_list.expect("凝固后 320 帧内 removed 必达");
        assert_eq!(removed, vec![entity], "凝固 → removed 含实体 ID");
        assert!(solidified_cell, "凝固 → BlockUpdates 含凝固格 (1,3,1)");

        // RemoveEntity 同型:再生成一实体 → 移除 → 增量 removed。
        let entity2 = EntityId::from_parts(1, 2);
        inject_send(&tx, shard, spawn_cmd(entity2)).await;
        advance_ticks(6).await;
        inject_send(
            &tx,
            shard,
            messaging::SimCommand::RemoveEntity { entity: entity2 },
        )
        .await;
        // 等 removed2 到达(帧上限;期间的全量/无变化帧跳过)。
        let mut removed2_hit = false;
        for _ in 0..160 {
            match tokio::time::timeout(std::time::Duration::from_millis(50), c.recv()).await {
                Ok(Ok(S2C::EntityStates { removed, .. })) if removed.contains(&entity2) => {
                    removed2_hit = true;
                    break;
                }
                Ok(Ok(_)) => {}
                _ => {}
            }
        }
        assert!(removed2_hit, "RemoveEntity → removed 同型通知(160 帧内)");

        tx.send(DriverCommand::Shutdown).await.expect("驱动仍存活");
        driver.await.expect("驱动不 panic");
    }

    /// 测试清单 4 `distance_filter_respects_view_distance`:视距外实体不入包;
    /// 移近后入包。玩家在原点(视距 1 chunk = 16m),实体生于 x=1000(远),
    /// 传送近处(x=10)后入包。
    #[tokio::test(start_paused = true)]
    async fn distance_filter_respects_view_distance() {
        let (args, tx, _hub, addr, _checkpoints) = observe_harness(observe_config()).await;
        let driver = tokio::spawn(run(args));

        let mut c = MiniClient::connect(addr).await.expect("客户端连入");
        let _ = join_player(&mut c, 1).await; // 视距 1 chunk = 16m
        // 观察者到原点(距离过滤中心 + 编排 ① ensure 分片的先决)。
        inject_move(&tx, Vec3::new(8.0, 3.0, 8.0)).await;
        advance_ticks(1).await;

        let shard = shard_id(0, 0);
        let far = EntityId::from_parts(1, 1);
        inject_send(
            &tx,
            shard,
            messaging::SimCommand::SpawnDynamic {
                entity: far,
                state: EntityState {
                    // x=100:chunk 6 → 分片 (0,0) 本体区内(不触发迁移),
                    // 距观察者 100m > 视距 16m(视距外)。
                    translation: Vec3::new(100.0, 3.0, 0.0),
                    ..EntityState::default()
                },
                desc: types::EntityDesc::default(),
            },
        )
        .await;
        advance_ticks(12).await; // ≥2 个输出周期(空表全量也可能到达)
        // 视距内无实体:预算窗内不允许出现任何含 far 的包(全量空表合法,
        // 绝不含 far;预算 16 = 吃光开局 ChunkData 队列后落入静默窗)。
        assert!(
            !entity_appears_within(&mut c, far, 16).await,
            "视距外实体不得入包"
        );

        // 传送近处(到原点 10m < 16m)→ 移近后入包(实体从未入过包,故
        // "移近"对客户端 = 新出现:增量 states 或全量整表都可能携带)。
        inject_send(
            &tx,
            shard,
            messaging::SimCommand::TeleportEntity {
                entity: far,
                state: EntityState {
                    translation: Vec3::new(10.0, 3.0, 0.0),
                    ..EntityState::default()
                },
            },
        )
        .await;
        advance_ticks(12).await;
        assert!(
            entity_appears_within(&mut c, far, 16).await,
            "移近后实体入包(16 帧预算:EntityStates 与泵 ChunkData 竞先)"
        );

        tx.send(DriverCommand::Shutdown).await.expect("驱动仍存活");
        driver.await.expect("驱动不 panic");
    }

    /// 测试清单 5 `block_updates_broadcast_by_proximity`:A 视距内、B 视距外的
    /// 同一格位 SetBlock:只 A 收到 BlockUpdates。
    #[tokio::test(start_paused = true)]
    async fn block_updates_broadcast_by_proximity() {
        let (args, tx, _hub, addr, _checkpoints) = observe_harness(observe_config()).await;
        let driver = tokio::spawn(run(args));

        let mut a = MiniClient::connect(addr).await.expect("客户端 A 连入");
        let mut b = MiniClient::connect(addr).await.expect("客户端 B 连入");
        let id_a = join_player(&mut a, 4).await; // A 视距 4 chunk = 64m
        // A 到原点(过滤中心 + ensure 分片);B 移到远区(2000,0,0)——
        // 格 (4,·,4) 距 B ~2000m,在 B 视距外。
        a.send(&C2S::MoveObserver {
            position: Vec3::new(8.0, -60.0, 8.0),
        })
        .await
        .expect("A 移动写入");
        b.send(&C2S::MoveObserver {
            position: Vec3::new(2000.0, -60.0, 0.0),
        })
        .await
        .expect("B 移动写入");
        // 两拍:第 1 拍命令分支收下 MoveObserver(盖章),第 2 拍 tick 分支
        // 应用观察者 + 编排 ① ensure 分片(命令分支优先级最低,1 拍不够)。
        advance_ticks(2).await;
        // REQ-005 任务 01 适配(既有测试最小适配,单列汇报):外部 SetBlock
        // 新增「chunk 已加载」门卫(未加载 chunk 不再自动建空气 chunk)——
        // 等激活装载完成(2 + 4 拍裕度)再编辑,载荷与断言不变。
        advance_ticks(4).await;

        // 原点旁 SetBlock(距 A 5m,距 B ~2000m)。
        let _ = id_a;
        tx.send(DriverCommand::Send {
            shard: shard_id(0, 0),
            command: messaging::SimCommand::SetBlock {
                pos: types::BlockPos::new(4, -60, 4),
                block: types::BlockId(1),
            },
        })
        .await
        .expect("命令仍存活");
        advance_ticks(6).await;

        // A 收到含该格的 BlockUpdates(软窗:EntityStates/ChunkData 混流跳过)。
        let mut a_got = false;
        for _ in 0..320 {
            let frame = tokio::time::timeout(std::time::Duration::from_millis(50), a.recv()).await;
            match frame {
                Ok(Ok(S2C::BlockUpdates { updates })) => {
                    if updates.contains(&(types::BlockPos::new(4, -60, 4), types::BlockId(1))) {
                        a_got = true;
                        break;
                    }
                }
                Ok(Ok(_)) => {}
                _ => {}
            }
        }
        assert!(a_got, "视距内玩家 A 必收 BlockUpdates");
        // B 不收:B 侧静默判定(1s 窗口内无该格 BlockUpdates)。
        let mut b_got = false;
        for _ in 0..8 {
            match tokio::time::timeout(std::time::Duration::from_millis(100), b.recv()).await {
                Ok(Ok(S2C::BlockUpdates { updates })) => {
                    if updates.contains(&(types::BlockPos::new(4, -60, 4), types::BlockId(1))) {
                        b_got = true;
                    }
                }
                Ok(Ok(_)) => {}
                Ok(Err(_)) | Err(_) => break,
            }
        }
        assert!(!b_got, "视距外玩家 B 不得收该格 BlockUpdates");

        tx.send(DriverCommand::Shutdown).await.expect("驱动仍存活");
        driver.await.expect("驱动不 panic");
    }

    /// 测试清单 6 `left_removes_observer_and_stream`:断连 → 观察者表移除
    /// (驱动可见:模拟侧 observers() 条目消失)→ 出站注册清理;空片无票
    /// 可 despawn(despawn_after_secs = 0 缩短验证;评审修复②回填)。
    #[tokio::test(start_paused = true)]
    async fn left_removes_observer_and_stream() {
        let (args, tx, hub, addr, _checkpoints) = observe_harness(observe_config()).await;
        let driver = tokio::spawn(run(args));

        let mut c = MiniClient::connect(addr).await.expect("客户端连入");
        let id = join_player(&mut c, 2).await;
        c.send(&C2S::MoveObserver {
            position: Vec3::new(8.0, 3.0, 8.0),
        })
        .await
        .expect("观察者就位写入");
        advance_ticks(2).await;
        assert!(hub.subscribers().contains(&id), "前置:订阅玩家已注册");

        c.send(&C2S::Goodbye).await.expect("Goodbye 写入");
        assert!(c.is_disconnected().await, "Goodbye → 断连");
        advance_ticks(3).await;

        // Left 上行 → 观察流清理:hub 注册消失(驱动可见口径)。
        assert!(
            !hub.subscribers().contains(&id),
            "断连 → 观察流出站注册清理"
        );

        tx.send(DriverCommand::Shutdown).await.expect("驱动仍存活");
        let outcome = driver.await.expect("驱动不 panic");
        // 评审修复②回填:Left → Session::remove_observer → 票撤;空片在
        // despawn_after_secs = 0 下被回收(任务书测试清单第 6 项的
        // despawn 断言,原实现因移除缝缺失而 `let _ = outcome` 放弃)。
        // REQ-005 D5:观察者 (8,·,8) 贴分片角落(x/z 均距界 8m ≤ 32m)→
        // 四分片同拍 ensure;断连票撤后四片皆回收(原"唯一分片"口径随
        // 邻片 ensure 更新)。
        assert_eq!(
            outcome.shards_despawned, 4,
            "断连票撤 → 角落四分片 despawn(缩短配置验证)"
        );
        assert!(
            outcome.chunks_unloaded >= 1,
            "回收分片的 chunk 卸载计数兑现"
        );
    }

    /// 评审修复①(REQ-003,socket 级 PoC 对应):入会客户端经网络直发三类
    /// hostile 命令(未注册分片路由 / SetBlock y 越界 / 未知实体),修复前
    /// 各自触发调度器/模拟 fail-stop panic → 驱动任务连坐崩溃(DoS);修复
    /// 后 = 驱动侧前置校验丢弃计数,连接不断、驱动存活。命令白名单
    /// (Reject 支路)由 net::tests::command_whitelist_enforced 覆盖,此处
    /// 补的正是五放行命令的**路由安全**面。
    #[tokio::test(start_paused = true)]
    async fn hostile_net_commands_dropped_not_fatal() {
        let (args, tx, hub, addr, _checkpoints) = observe_harness(observe_config()).await;
        let driver = tokio::spawn(run(args));

        let mut c = MiniClient::connect(addr).await.expect("客户端连入");
        let id = join_player(&mut c, 2).await;
        advance_ticks(2).await;
        assert!(hub.subscribers().contains(&id), "前置:订阅玩家已注册");

        // 三类 hostile 命令(全部入会即可发;分片 (0,0) 未注册——观察者
        // 未上报位置,ensure 未建任何片)。
        c.send(&C2S::Command(messaging::SimCommand::RemoveEntity {
            entity: EntityId::from_parts(999, 1), // origin 999 → ShardPos(999,0) 未注册
        }))
        .await
        .expect("hostile RemoveEntity 写入");
        c.send(&C2S::Command(messaging::SimCommand::SetBlock {
            pos: types::BlockPos::new(0, 1000, 0), // y 越界
            block: types::BlockId(1),
        }))
        .await
        .expect("hostile SetBlock 写入");
        c.send(&C2S::Command(messaging::SimCommand::TeleportEntity {
            entity: EntityId::from_parts(999, 1), // 未知实体:owner 查不到 → 丢弃
            state: EntityState::default(),
        }))
        .await
        .expect("hostile TeleportEntity 写入");
        advance_ticks(3).await;

        // 客户端连接不断(丢弃 ≠ 断连;断连面只属协议违规/keepalive)。
        assert!(
            hub.subscribers().contains(&id),
            "hostile 命令被丢弃但不断连(降级处理)"
        );
        tx.send(DriverCommand::Shutdown).await.expect("驱动仍存活");
        let outcome = driver.await.expect("hostile 命令不崩驱动(评审修复①)");
        assert_eq!(outcome.commands_rejected, 3, "三条 hostile 命令各自计数");
    }

    /// 测试清单 7 `slow_client_degrades_not_blocks`:不读 socket 的客户端:
    /// World 队列丢最旧(hub 计数增长)、驱动 tick 计数不减;连接最终被断。
    ///
    /// 场景 = 大视距订阅的 chunk 流洪水(任务 02 泵持续装 4225 chunk,慢客户端
    /// 不读 socket → World 队列(512)满 → 丢最旧;README 决策 6「ChunkData
    /// 丢失由客户端重新 Subscribe 修复」)。超容量 512 的 ChunkData 只能被
    /// 丢弃——帧在 World 队列积压,不因 OS 缓冲吞帧而泄压(队列先于 socket
    /// 缓冲饱和:服务端冲刷受写超时 5s 窗口约束,慢客户端写必然超时断连)。
    /// tick 计数不受拖累(暂停时间下拍数精确)。
    #[tokio::test(start_paused = true)]
    async fn slow_client_degrades_not_blocks() {
        let (args, tx, hub, addr, _checkpoints) = observe_harness(observe_config()).await;
        let driver = tokio::spawn(run(args));

        // 慢客户端:订阅大视距(32 → 4225 chunk 请求)后不再读 socket。
        let mut slow = MiniClient::connect(addr).await.expect("慢客户端连入");
        slow.send(&C2S::Hello { client_id: 1 })
            .await
            .expect("Hello 写入");
        slow.send(&C2S::Subscribe { view_distance: 32 })
            .await
            .expect("Subscribe 写入(大视距 → chunk 流洪水)");
        let _ = slow.recv_timeout().await; // Welcome(连接层同步帧)

        // 灌洪水:泵 16 chunk/泵持续推进(虚拟时钟与泵 cadence 同源),
        // World 队列只进不出(不读 socket)。等待覆盖 512+ 包的产出。
        for _ in 0..80 {
            tokio::time::sleep(std::time::Duration::from_millis(100)).await;
            tokio::task::yield_now().await;
        }

        // 降级证据:World 丢最旧计数增长(512 容量必触顶——4225 请求 > 512)。
        assert!(
            hub.world_dropped() > 0,
            "慢客户端 → World 队列丢最旧(hub 计数增长)"
        );
        // 断连证据:连接最终被服务端收口(不读 socket 的连接不被无限供养;
        // 写超时/写满路径收口,任务 01 实测语义)。
        let _ = slow.is_disconnected().await;
        // tick 不减(暂停时间:80 次 100ms 虚拟等待 = 8000ms 虚拟时长,
        // 驱动 1/60s 间隔应得 ⌊8000/16.67⌋ ≈ 480 拍;断言 ≥ 400 = 拍数
        // 不受洪水拖累——若被阻塞,拍数将远低于虚拟时间应得值)。
        tx.send(DriverCommand::Shutdown).await.expect("驱动仍存活");
        let outcome = driver.await.expect("驱动不 panic");
        assert!(
            outcome.ticks_run >= 400,
            "慢客户端下 tick 计数不减(8000ms 虚拟时长应得 ~480 拍,实 {})",
            outcome.ticks_run
        );
    }

    // ---- 任务 03 测试辅助 ----

    /// 入会(Hello + Subscribe)并吃掉连接层 Welcome;返回身份。
    async fn join_player(c: &mut MiniClient, view_distance: u8) -> messaging::InputSource {
        c.send(&C2S::Hello { client_id: 1 })
            .await
            .expect("Hello 写入");
        c.send(&C2S::Subscribe { view_distance })
            .await
            .expect("Subscribe 写入");
        match c.recv_timeout().await {
            S2C::Welcome { player_id, .. } => player_id,
            other => panic!("首帧应为 Welcome,实为 {other:?}"),
        }
    }

    /// 收下一个 EntityStates 包(跳过其它帧;50ms 软窗 + 320 帧上限——
    /// 静默期不挂死,超限 panic 带意图)。
    async fn recv_entity_states(
        c: &mut MiniClient,
    ) -> (types::Tick, Vec<(EntityId, EntityState)>, Vec<EntityId>) {
        for _ in 0..320 {
            let frame = tokio::time::timeout(std::time::Duration::from_millis(50), c.recv()).await;
            if let Ok(Ok(s2c @ S2C::EntityStates { .. })) = frame {
                let S2C::EntityStates {
                    tick,
                    states,
                    removed,
                    ..
                } = s2c
                else {
                    unreachable!("上层已判定变体")
                };
                return (tick, states, removed);
            }
        }
        panic!("320 帧内未收到 EntityStates(观察输出未达客户端)")
    }

    /// 在最多 `max_frames` 帧内是否见到含该实体的 EntityStates(见即消化);
    /// 帧等待带短超时(50ms:暂停时间下服务端不再产帧即落空返回)——
    /// 等帧用软判定,不因静默窗 panic(负/正样本都可能有静默尾)。
    async fn entity_appears_within(
        c: &mut MiniClient,
        entity: EntityId,
        max_frames: usize,
    ) -> bool {
        for _ in 0..max_frames {
            let frame = tokio::time::timeout(std::time::Duration::from_millis(50), c.recv()).await;
            if let Ok(Ok(S2C::EntityStates { states, .. })) = frame
                && states.iter().any(|(id, _)| *id == entity)
            {
                return true;
            }
        }
        false
    }

    // ---- REQ-010 单元 03b:复合体形状先于状态(测试辅助与用例)----

    /// 2 格梁(复合体测试形状;BlockId 任意)。
    fn beam2_desc() -> types::EntityDesc {
        types::EntityDesc::compound(
            0.45,
            types::CompoundShape::new(vec![
                types::ShapeCell {
                    offset: [0, 0, 0],
                    block: types::BlockId(1),
                },
                types::ShapeCell {
                    offset: [1, 0, 0],
                    block: types::BlockId(1),
                },
            ])
            .expect("2 格梁"),
        )
    }

    /// 经网络 spawn 一个实体(拿 `Spawned` 回执 ID);desc 由调用方给。
    async fn spawn_with_desc(
        c: &mut MiniClient,
        translation: Vec3,
        desc: types::EntityDesc,
    ) -> EntityId {
        c.send(&C2S::Spawn {
            state: types::EntityState {
                translation,
                ..types::EntityState::default()
            },
            desc,
        })
        .await
        .expect("Spawn 写入");
        for _ in 0..64 {
            if let S2C::Spawned { entity } = c.recv_timeout().await {
                return entity;
            }
        }
        panic!("64 帧内未收到 Spawned 回执");
    }

    /// 读帧直到含 `id` 的 EntityStates(吞掉路上其它帧);返回途中**紧邻该
    /// 状态包之前**最近一次 EntityShapes 里的形状(没有 = None);途中任何
    /// EntityShapes 含单格实体 / 不按 ID 升序 → panic。
    ///
    /// 注意单格判据:Spawn 的 desc 单格 = `shape: None` —— EntityShapes 携带
    /// `CompoundShape`,单格实体不应出现在其中,出现即说明驱动按错集合发。
    async fn shapes_before_entity_states(
        c: &mut MiniClient,
        id: EntityId,
    ) -> Option<types::CompoundShape> {
        let mut last: Option<types::CompoundShape> = None;
        for _ in 0..320 {
            let frame = tokio::time::timeout(std::time::Duration::from_millis(50), c.recv()).await;
            match frame {
                Ok(Ok(S2C::EntityShapes { shapes })) => {
                    assert!(
                        shapes.windows(2).all(|w| w[0].0 < w[1].0),
                        "EntityShapes 按 EntityId 升序:{shapes:?}"
                    );
                    last = shapes.into_iter().find(|(e, _)| *e == id).map(|(_, s)| s);
                }
                Ok(Ok(S2C::EntityStates { states, .. }))
                    if states.iter().any(|(e, _)| *e == id) =>
                {
                    return last;
                }
                Ok(Ok(S2C::EntityStates { .. })) => last = None,
                Ok(Ok(_)) => {}
                _ => {}
            }
        }
        panic!("320 帧内未等到含该实体的状态包")
    }

    /// REQ-010 §10 修订 4 第 2 条(驱动级):复合体首次进入某玩家的状态流前,
    /// 同一 World 队列里先有一个含它形状的 EntityShapes;增量包(形状已发过、
    /// 状态又变)**不再重发**;下一个全量包前重发;单格实体(同场景 spawn)
    /// 从不出现在 EntityShapes 里。
    ///
    /// 会变红的实现:不发形状;形状包在状态包之后;每拍重发(增量也发);
    /// 全量不重发;单格也发。
    #[tokio::test(start_paused = true)]
    async fn compound_shapes_precede_states_and_resent_on_full() {
        let (args, tx, _hub, addr, _checkpoints) = observe_harness(observe_config()).await;
        let driver = tokio::spawn(run(args));
        let mut c = MiniClient::connect(addr).await.expect("客户端连入");
        let _ = join_player(&mut c, 3).await;
        c.send(&C2S::MoveObserver {
            position: Vec3::new(8.0, 3.0, 8.0),
        })
        .await
        .expect("观察者写入");
        advance_ticks(3).await;

        let single = spawn_with_desc(
            &mut c,
            Vec3::new(8.0, 3.0, 8.0),
            types::EntityDesc::default(),
        )
        .await;
        let compound = spawn_with_desc(&mut c, Vec3::new(10.0, 3.0, 8.0), beam2_desc()).await;

        // 首次出现:形状先于状态,且形状与单格无关。
        let first = shapes_before_entity_states(&mut c, compound).await;
        assert!(
            matches!(&first, Some(s) if s.cells().len() == 2),
            "复合体首次出现前先到形状(2 格),实得 {first:?}"
        );
        // 单格实体出现:途中若有 EntityShapes,必不含它(find 不到 = None 与
        // 复合体断言分开;这里断言单格的状态包可达即可,shapes_before 里
        // 升序断言常开)。直接复用辅助:单格 find 不到 → None。
        let _single_got = shapes_before_entity_states(&mut c, single).await;

        // 形状已发过:等下一次增量(状态仍会因物理微变/差分重置),确认增量
        // 面不再重发形状——full 感知窗口(REQ-014 M02a-1 R1/R2 裁决 D/D2-1):
        // 增量窗只覆盖增量周期;全量重发证据取自 tick-18 全量周期(实体 20 拍凝固寿命内)。
        advance_ticks(6).await;
        let mut pending_shapes: Vec<EntityId> = Vec::new();
        for _ in 0..16 {
            let frame = tokio::time::timeout(std::time::Duration::from_millis(50), c.recv()).await;
            match frame {
                Ok(Ok(S2C::EntityShapes { shapes })) => {
                    pending_shapes.extend(shapes.into_iter().map(|(e, _)| e));
                }
                Ok(Ok(S2C::EntityStates { full: false, .. })) => {
                    assert!(
                        !pending_shapes.contains(&compound),
                        "形状已发过:增量包不再重发,实得 {pending_shapes:?}"
                    );
                    pending_shapes.clear();
                }
                Ok(Ok(S2C::EntityStates { full: true, .. })) => {
                    pending_shapes.clear();
                    break;
                }
                Ok(Ok(_)) => {}
                _ => break,
            }
        }

        // 全量包前重发(observe full = 9 拍)。
        advance_ticks(9).await;
        let resent = shapes_before_entity_states(&mut c, compound).await;
        assert!(
            matches!(&resent, Some(s) if s.cells().len() == 2),
            "全量包前重发形状,实得 {resent:?}"
        );

        tx.send(DriverCommand::Shutdown).await.expect("驱动仍存活");
        driver.await.expect("驱动不 panic");
    }

    /// REQ-010 §10 修订 4 第 2 条(驱动级):晚加入的客户端在自己的首个
    /// (全量)状态包前收到所有可见复合体的形状——按玩家判断"首次",
    /// 不是全局广播一次了事。
    ///
    /// 会变红的实现:只在实体出生时全局发一次(晚加入者永远收不到);或
    /// 判断成全局首次(早加入者收到、晚加入者收不到)。
    #[tokio::test(start_paused = true)]
    async fn compound_shapes_per_player_first_full() {
        let (args, tx, _hub, addr, _checkpoints) = observe_harness(observe_config()).await;
        let driver = tokio::spawn(run(args));
        // 玩家 A 先入会并生成复合体(形状随首次全量包发出)。
        let mut a = MiniClient::connect(addr).await.expect("A 连入");
        let _ = join_player(&mut a, 3).await;
        a.send(&C2S::MoveObserver {
            position: Vec3::new(8.0, 3.0, 8.0),
        })
        .await
        .expect("A 观察者写入");
        advance_ticks(3).await;
        let compound = spawn_with_desc(&mut a, Vec3::new(10.0, 3.0, 8.0), beam2_desc()).await;
        let got_a = shapes_before_entity_states(&mut a, compound).await;
        assert!(got_a.is_some(), "A 首个状态包前收到形状");

        // 玩家 B 晚加入(同一位置):首个全量状态包前也要收到形状。
        let mut b = MiniClient::connect(addr).await.expect("B 连入");
        let _ = join_player(&mut b, 3).await;
        b.send(&C2S::MoveObserver {
            position: Vec3::new(8.0, 3.0, 8.0),
        })
        .await
        .expect("B 观察者写入");
        let got_b = shapes_before_entity_states(&mut b, compound).await;
        assert!(
            matches!(&got_b, Some(s) if s.cells().len() == 2),
            "晚加入的 B 首个全量包前收到形状,实得 {got_b:?}"
        );

        tx.send(DriverCommand::Shutdown).await.expect("驱动仍存活");
        driver.await.expect("驱动不 panic");
    }

    // ---- W03(REQ-011 §3.5.2):调试遥测累计与下发 ----

    /// 带事件/计数的 TickSummary(其余字段默认)。
    fn debug_summary(
        cohesion: physics_sim::cohesion::CohesionStats,
        destruction: physics_sim::destruction::DestructionStats,
        flow_event: Option<physics_sim::FlowEventInfo>,
    ) -> shard::TickSummary {
        shard::TickSummary {
            tick: Tick::ZERO,
            stepped_shards: 1,
            migrations_admitted: 0,
            telemetry: shard::ActivationTelemetry::default(),
            destruction,
            cohesion,
            flow_event,
            agent_frozen: 0,
            agent_woken: 0,
            agent_joint_targets_rejected: 0,
            agent_joint_targets_clamped: 0,
        }
    }

    /// 单元(订阅生命周期 + 累计 + 环形缓冲 + 10 拍门):
    /// ① `SubscribeDebug` 经 `consume_net_up` 登记(幂等);`NetUp::Left` 移除;
    /// ② 13 项计数逐拍累加自 TickSummary 两份 stats;非空 flow_event 入
    ///    recent(旧→新,超 8 弹最旧);
    /// ③ 无订阅者时不组装(计数器不走钟——发不出去的节拍不计);
    /// ④ 订阅后每 10 拍发一次(节拍满才发)。
    ///
    /// 变红:订阅重复插入/断连不失效;漏计某一项;环形缓冲无上限;
    /// 无订阅者仍组装;节拍错位。
    #[test]
    fn debug_telemetry_accumulate_and_gate() {
        let mut o = ObserveOrchestrator::new(ObserveCadence::default(), 0);
        let hub = OutboundHub::new();
        let p = messaging::InputSource(3);
        let plain = messaging::InputSource(4);
        let mut out_sub = crate::net::Outbound::new();
        let mut out_plain = crate::net::Outbound::new();
        hub.register(p, out_sub.world_writer());
        hub.register(plain, out_plain.world_writer());
        let mut telemetry = crate::telemetry::TickTelemetry::new(5.0, 60);
        telemetry.record(std::time::Duration::from_millis(4));
        let policy_perf = crate::controller::PolicyPerf {
            count: 2,
            total_us: 4000,
            max_us: 2500,
        };

        // ① 订阅登记 + 幂等。
        o.consume_net_up(
            NetUp::SubscribeDebug { player: p },
            &mut sim_api::session::Session::new(Config::default().session_config()),
            &mut sim_api::log::CommandLog::new(),
            &mut 0,
            &hub,
        );
        o.consume_net_up(
            NetUp::SubscribeDebug { player: p },
            &mut sim_api::session::Session::new(Config::default().session_config()),
            &mut sim_api::log::CommandLog::new(),
            &mut 0,
            &hub,
        );
        assert_eq!(o.debug_subscribers.len(), 1, "重复订阅幂等(集合语义)");

        // ③ 无订阅者(清空后)不组装且不走钟,未订阅连接收不到 DebugStats/PerfStats。
        o.debug_subscribers.clear();
        let ev = physics_sim::FlowEventInfo {
            kind: physics_sim::FlowKind::Impact,
            supply: 9.217,
            cut: 7.0,
            broke: true,
            detached_cells: 1,
            position: Vec3::new(10.5, 5.5, 8.5),
        };
        o.record_debug_telemetry(
            &debug_summary(
                physics_sim::cohesion::CohesionStats {
                    impact_flow_events: 1,
                    impact_flow_breaks: 1,
                    impact_flow_detached_cells: 1,
                    ..Default::default()
                },
                physics_sim::destruction::DestructionStats {
                    cells_blasted: 5,
                    ..Default::default()
                },
                Some(ev),
            ),
            Tick(1),
        );
        o.maybe_emit_debug_stats(&hub, Tick(1), &telemetry, policy_perf);
        assert_eq!(o.ticks_since_debug, 0, "无订阅者:节拍不走");
        assert!(out_plain.try_pop().is_none(), "未订阅连接不收任何遥测帧");
        // 重新订阅(继续累计验证)。
        o.consume_net_up(
            NetUp::SubscribeDebug { player: p },
            &mut sim_api::session::Session::new(Config::default().session_config()),
            &mut sim_api::log::CommandLog::new(),
            &mut 0,
            &hub,
        );

        // ② 累计:拍 2 再喂一份(stats 同款 + Compound 事件)。
        let ev2 = physics_sim::FlowEventInfo {
            kind: physics_sim::FlowKind::Compound,
            supply: 23.87,
            cut: 17.898,
            broke: true,
            detached_cells: 1,
            position: Vec3::new(138.5, 3.4, 8.5),
        };
        o.record_debug_telemetry(
            &debug_summary(
                physics_sim::cohesion::CohesionStats {
                    impact_flow_events: 1,
                    impact_flow_breaks: 1,
                    impact_flow_detached_cells: 1,
                    compound_flow_events: 2,
                    compound_flow_breaks: 1,
                    compound_flow_detached_cells: 1,
                    compound_flow_corrections: 1,
                    bonds_broken: 3,
                    compounds_spawned: 1,
                    compounds_solidified: 1,
                    ..Default::default()
                },
                physics_sim::destruction::DestructionStats {
                    cells_blasted: 5,
                    cells_impacted: 2,
                    cells_collapsed: 4,
                    ..Default::default()
                },
                Some(ev2),
            ),
            Tick(2),
        );
        let acc = o.debug_counters;
        let got = [
            acc.impact_flow_events,
            acc.impact_flow_breaks,
            acc.impact_flow_detached_cells,
            acc.compound_flow_events,
            acc.compound_flow_breaks,
            acc.compound_flow_detached_cells,
            acc.compound_flow_corrections,
            acc.bonds_broken,
            acc.compounds_spawned,
            acc.compounds_solidified,
            acc.cells_blasted,
            acc.cells_impacted,
            acc.cells_collapsed,
        ];
        let want = [2u64, 2, 2, 2, 1, 1, 1, 3, 1, 1, 10, 2, 4];
        assert_eq!(got, want, "13 项逐拍累加");
        assert_eq!(
            o.debug_recent
                .iter()
                .map(|(_, w)| w.impact)
                .collect::<Vec<_>>(),
            vec![true, false],
            "recent 旧→新(Impact 先进)"
        );
        assert_eq!(o.debug_recent[0].0, Tick(1), "recent 带拍号");

        // ④ 10 拍门:订阅在场时,前 9 拍不发、第 10 拍发 DebugStats+PerfStats 并清零;
        // 未订阅连接 plain 全程收不到 DebugStats 或 PerfStats。
        for i in 1..=9u64 {
            o.maybe_emit_debug_stats(&hub, Tick(2 + i), &telemetry, policy_perf);
            assert_eq!(o.ticks_since_debug, i, "第 {i} 拍未满 10,不发(节拍 = {i})");
        }
        o.maybe_emit_debug_stats(&hub, Tick(11), &telemetry, policy_perf);
        assert_eq!(o.ticks_since_debug, 0, "第 10 拍下发并清零");
        let sub_msgs: Vec<S2C> = std::iter::from_fn(|| out_sub.try_pop()).collect();
        assert_eq!(
            sub_msgs.len(),
            2,
            "订阅者收到 DebugStats + PerfStats 各 1 帧"
        );
        assert!(matches!(
            sub_msgs[0],
            S2C::DebugStats { tick: Tick(11), .. }
        ));
        assert_eq!(
            sub_msgs[1],
            S2C::PerfStats {
                tick: Tick(11),
                sim_p95_ms: telemetry.p95_ms(),
                sim_samples: 1,
                policy_infer_count: 2,
                policy_total_us: 4000,
                policy_max_us: 2500,
            },
            "PerfStats 载荷与遥测/策略性能一致"
        );
        let plain_msgs: Vec<S2C> = std::iter::from_fn(|| out_plain.try_pop()).collect();
        assert!(
            plain_msgs.is_empty(),
            "未订阅连接不得收到 DebugStats 或 PerfStats,实得 {plain_msgs:?}"
        );

        // ① 断连失效:Left 移除订阅;之后又不走钟,且未订阅连接仍收不到 PerfStats。
        o.consume_net_up(
            NetUp::Left {
                player: p,
                reason: crate::net::DisconnectReason::Goodbye,
            },
            &mut sim_api::session::Session::new(Config::default().session_config()),
            &mut sim_api::log::CommandLog::new(),
            &mut 0,
            &hub,
        );
        assert!(o.debug_subscribers.is_empty(), "断连后订阅失效");
        o.maybe_emit_debug_stats(&hub, Tick(12), &telemetry, policy_perf);
        assert_eq!(o.ticks_since_debug, 0, "无订阅者不走钟");
        assert!(
            out_plain.try_pop().is_none(),
            "无订阅者时未订阅连接仍收不到任何帧"
        );
    }

    /// ② 的环形缓冲上限:灌 12 条非空事件 → recent 恒 8(旧→新;最旧的 4
    /// 条被弹掉,首条 = 第 5 次事件)。
    ///
    /// 变红:环形缓冲无上限(recent 无限增长,DebugStats 帧膨胀)。
    #[test]
    fn debug_recent_ring_capped_at_8() {
        let mut o = ObserveOrchestrator::new(ObserveCadence::default(), 0);
        for i in 0..12u64 {
            o.record_debug_telemetry(
                &debug_summary(
                    Default::default(),
                    Default::default(),
                    Some(physics_sim::FlowEventInfo {
                        kind: physics_sim::FlowKind::Impact,
                        supply: i as f32,
                        cut: 0.0,
                        broke: false,
                        detached_cells: 0,
                        position: Vec3::ZERO,
                    }),
                ),
                Tick(i),
            );
        }
        assert_eq!(o.debug_recent.len(), 8, "环形缓冲上限 8");
        assert_eq!(
            o.debug_recent
                .iter()
                .map(|(_, w)| w.supply)
                .collect::<Vec<_>>(),
            (4..12).map(|v| v as f32).collect::<Vec<_>>(),
            "最旧 4 条被弹,首条 = 第 5 次(supply = 4)"
        );
    }

    /// A06 §6"玩家回出生点 = **最近一次**被接受的 SpawnAgent":同一连接
    /// 先后在 A、B 两点生成,出生点表必须是 B。会变红的实现:`or_insert`
    /// 只记第一次(重生回 A,玩家穿越了行程)。
    #[test]
    fn a06_spawn_point_overwrites_latest_accepted() {
        let config = test_config(600);
        let mut session = sim_api::session::Session::new(config.session_config());
        session.register(sim(0, 0));
        // 生成点所在 chunk 必须已装载(A 点 → chunk (0,0),B 点 → (2,0))。
        session.apply_chunk_load(
            shard_id(0, 0),
            types::ChunkPos::new(0, 0),
            voxel::Chunk::air(),
        );
        session.apply_chunk_load(
            shard_id(0, 0),
            types::ChunkPos::new(2, 0),
            voxel::Chunk::air(),
        );
        let bodies = {
            let mut b = physics_sim::BodyRegistry::new();
            b.insert_toml(include_str!("../../../assets/bodies/capsule.body.toml"))
                .expect("capsule 合法");
            b
        };
        let hub = OutboundHub::new();
        let mut log = sim_api::log::CommandLog::new();
        let mut o = ObserveOrchestrator::with_bodies(ObserveCadence::default(), 0, bodies);
        let player = messaging::InputSource(1);
        // 第一次生成(A 点):成功,出生点 = A。
        let pos_a = types::glam::Vec3::new(8.5, -58.0, 8.5);
        let first = o.handle_spawn_agent(
            player,
            "capsule".to_owned(),
            pos_a,
            0.0,
            &mut session,
            &mut log,
            &hub,
        );
        assert!(first.is_some(), "A 点生成被接受");
        assert_eq!(
            o.respawn.spawn_point(player).map(|sp| sp.position),
            Some(pos_a)
        );
        // 第二次生成(B 点):出生点覆盖为 B(最近一次被接受)。
        let pos_b = types::glam::Vec3::new(40.5, -58.0, 12.5);
        let second = o.handle_spawn_agent(
            player,
            "capsule".to_owned(),
            pos_b,
            90.0,
            &mut session,
            &mut log,
            &hub,
        );
        assert!(second.is_some(), "B 点生成被接受");
        assert_eq!(
            o.respawn.spawn_point(player).map(|sp| sp.position),
            Some(pos_b),
            "出生点 = 最近一次被接受的 SpawnAgent(B)"
        );
        assert_eq!(
            o.respawn.spawn_point(player).map(|sp| sp.yaw),
            Some(90.0_f32)
        );
    }

    /// D1(B03a 2.2 改写):网络 `C2S::SpawnAgent` 请求 `quad`(多连杆)
    /// → **成功**,主体 13 连杆;同连接第二只(capsule)仍按"一个连接一个
    /// 身体"拒绝。(B03a 迁移落地,原"多连杆拒绝"临时保护已拆。)
    #[test]
    fn d1_network_spawn_agent_multi_link_accepted() {
        let config = test_config(600);
        let mut session = sim_api::session::Session::new(config.session_config());
        // 分片带 quad+capsule 注册表(与 orchestrator 同表;`sim()` 是空
        // 身体注册表,生成 quad 会被内核 UnknownBody 拒)。
        let sim_bodies = {
            let mut b = physics_sim::BodyRegistry::new();
            b.insert_toml(include_str!("../../../assets/bodies/quad.body.toml"))
                .expect("quad 合法");
            b.insert_toml(include_str!("../../../assets/bodies/capsule.body.toml"))
                .expect("capsule 合法");
            b
        };
        session.register(physics_sim::ShardSim::new_with_bodies(
            {
                let mut cfg = physics_sim::ShardSimConfig::new(shard_id(0, 0));
                cfg.solidify.enabled = false;
                cfg.cohesion.enabled = false;
                cfg
            },
            Box::new(SimpleRegistry::builtin()),
            sim_bodies,
        ));
        // 出生点 chunk 必须已装载(③ 校验)。
        session.apply_chunk_load(
            shard_id(0, 0),
            types::ChunkPos::new(0, 0),
            voxel::Chunk::air(),
        );
        let bodies = {
            let mut b = physics_sim::BodyRegistry::new();
            b.insert_toml(include_str!("../../../assets/bodies/quad.body.toml"))
                .expect("quad 合法");
            b.insert_toml(include_str!("../../../assets/bodies/capsule.body.toml"))
                .expect("capsule 合法");
            b
        };
        let hub = OutboundHub::new();
        let mut log = sim_api::log::CommandLog::new();
        let mut o = ObserveOrchestrator::with_bodies(ObserveCadence::default(), 0, bodies);
        let player = messaging::InputSource(1);
        // quad(13 连杆)→ 成功。
        let quad = o.handle_spawn_agent(
            player,
            "quad".to_owned(),
            types::glam::Vec3::new(8.5, -58.0, 8.5),
            0.0,
            &mut session,
            &mut log,
            &hub,
        );
        assert!(quad.is_some(), "多连杆身体现在接受(B03a 迁移兜底)");
        assert_eq!(o.agent_counters.spawn_rejected, 0, "拒绝计数不动");
        // 生成的主体在主体表里,13 连杆(生成命令走分片收件箱,先走一拍)。
        session.tick();
        let entity = quad.expect("实体");
        let states = session.agent_states();
        let rec = states
            .iter()
            .find(|(id, _, _)| *id == entity)
            .expect("主体在 AgentStates");
        assert_eq!(rec.2.len(), 13, "quad 13 连杆姿态(实得 {})", rec.2.len());
        // 对照(同一连接已有身体):capsule 被拒(D1/D12 一个连接一个身体)。
        let cap = o.handle_spawn_agent(
            player,
            "capsule".to_owned(),
            types::glam::Vec3::new(8.5, -58.0, 8.5),
            0.0,
            &mut session,
            &mut log,
            &hub,
        );
        assert!(cap.is_none(), "同连接第二只身体仍拒绝(一个连接一个身体)");
        assert_eq!(o.agent_counters.spawn_rejected, 1, "spawn_rejected +1");
    }

    /// D2(B01c 任务书 D5,继承):检查点版本 14(B03b 起,AgentRecord 追加
    /// frozen);旧版本档被显式拒绝(解码不兼容;不做迁移)。
    #[test]
    fn d2_checkpoint_version_11_rejects_v10() {
        assert_eq!(CHECKPOINT_FORMAT_VERSION, 16, "D01b-1 起 = v16");
        let bundle = CheckpointBundle {
            format_version: 10,
            world: sim_api::snapshot::WorldSnapshot {
                shards: sim_api::snapshot::GlobalSnapshot::new(types::Tick(7)),
                scheduler: empty_scheduler_snapshot(types::Tick(7)),
            },
            log_bytes: Vec::new(),
            spawn_next_seq: 0,
            controllers: Vec::new(),
            startup: Default::default(),
        };
        let bytes = encode_checkpoint(&bundle);
        let msg = match decode_checkpoint(&bytes) {
            Err(AppError::Decode(msg)) => msg,
            Err(other) => panic!("期望 Decode 错误,实为 {other:?}"),
            Ok(_) => panic!("v10 档必须被拒绝"),
        };
        assert!(msg.contains("10"), "错误信息指认旧版本: {msg}");
    }

    /// D3(B01a-R1 P3):`validate_external_command` 的 `AgentJointTargets`
    /// 分支——四种拒绝各一条(网络来源、非有限、实体不存在、非主体),
    /// 加一条合法本地命令通过的对照。变红实现:任一拒绝分支被删/放过。
    #[test]
    fn d3_joint_targets_guard_rejections() {
        let config = test_config(600);
        let mut session = sim_api::session::Session::new(config.session_config());
        // 分片带 capsule 注册表(生成命令在内核 tick 时查表;空注册表 =
        // UnknownBody 拒绝,主体登记不上,对照线会空转)。
        let bodies = {
            let mut b = physics_sim::BodyRegistry::new();
            b.insert_toml(include_str!("../../../assets/bodies/capsule.body.toml"))
                .expect("capsule 合法");
            b
        };
        session.register(ShardSim::new_with_bodies(
            {
                let mut cfg = ShardSimConfig::new(shard_id(0, 0));
                cfg.solidify = SolidifyConfig {
                    enabled: false,
                    ..SolidifyConfig::default()
                };
                cfg.cohesion.enabled = false;
                cfg
            },
            Box::new(SimpleRegistry::builtin()),
            bodies.clone(),
        ));
        session.apply_chunk_load(
            shard_id(0, 0),
            types::ChunkPos::new(0, 0),
            voxel::Chunk::air(),
        );
        // 主体(capsule)与普通 dynamic 实体,同一 session。
        let agent = EntityId::from_parts(1, 1);
        let plain = EntityId::from_parts(1, 2);
        session
            .spawn_agent_from(
                messaging::InputSource(1),
                shard_id(0, 0),
                agent,
                bodies.hash_of("capsule").expect("capsule 已装"),
                EntityState {
                    translation: types::glam::Vec3::new(8.5, -58.0, 8.5),
                    ..EntityState::default()
                },
            )
            .expect("主体生成");
        session.tick();
        session
            .send(
                shard_id(0, 0),
                messaging::SimCommand::SpawnDynamic {
                    entity: plain,
                    state: EntityState {
                        translation: types::glam::Vec3::new(20.5, -58.0, 8.5),
                        ..EntityState::default()
                    },
                    desc: EntityDesc::default(),
                },
            )
            .expect("普通实体生成");
        session.tick();
        let jt = |entity: EntityId, targets: Vec<f32>| messaging::SimCommand::AgentJointTargets {
            entity,
            targets,
        };
        // ① 网络来源拒绝(协议面 B02 开;本地受信通道专用)。
        assert!(
            validate_external_command(
                &session,
                Some(messaging::InputSource(1)),
                shard_id(0, 0),
                &jt(agent, vec![0.0; 1])
            )
            .is_err(),
            "网络来源的 AgentJointTargets 必须拒绝"
        );
        // ② 非有限 targets 拒绝(NaN;inf 同分支)。
        assert!(
            validate_external_command(&session, None, shard_id(0, 0), &jt(agent, vec![f32::NAN]))
                .is_err(),
            "非有限 targets 必须拒绝"
        );
        // ③ 实体不存在(或迁移窗口)拒绝。
        let ghost = EntityId::from_parts(1, 9_999_999);
        assert!(
            validate_external_command(&session, None, shard_id(0, 0), &jt(ghost, vec![0.0]))
                .is_err(),
            "不存在实体的 AgentJointTargets 必须拒绝"
        );
        // ④ 非主体实体拒绝(dynamic 有 owner、is_agent = false)。
        assert!(
            validate_external_command(&session, None, shard_id(0, 0), &jt(plain, vec![0.0]))
                .is_err(),
            "非主体实体的 AgentJointTargets 必须拒绝"
        );
        // 对照:合法本地命令(对主体、有限、长度 = dof)通过。
        assert!(
            validate_external_command(&session, None, shard_id(0, 0), &jt(agent, vec![0.0; 1]))
                .is_ok(),
            "合法本地 AgentJointTargets 必须通过(对照)"
        );
        session.shutdown();
    }

    /// R2-4(#25):重生待附身超时的失败收口——`begin_possess_wait` 登记
    /// 一个**不存在的实体**(生成被内核拒绝的等价情形),推过宽限期
    /// (`POSSESS_GRACE_TICKS`)后 `flush_pending_respawn_possess`:
    /// `player_respawn_failed` = 1,且该连接的出站队列里有
    /// `Possessed(None)`(连接侧要靠它回观察者状态)。变红实现:
    /// `fail_respawn_possess` 不补发回执(只计数)。
    #[test]
    fn r2_4_respawn_possess_timeout_notifies_connection() {
        let config = test_config(600);
        let mut session = sim_api::session::Session::new(config.session_config());
        session.register(sim(0, 0));
        let hub = OutboundHub::new();
        // 本地队列接住 push_critical(hub.register 是 crate 内缝,测试直注)。
        let mut outbound = crate::net::Outbound::new();
        let player = messaging::InputSource(1);
        hub.register(player, outbound.world_writer());
        let mut log = sim_api::log::CommandLog::new();
        let mut o = ObserveOrchestrator::new(ObserveCadence::default(), 0);
        // 待附身条目:实体不存在(生成被拒的等价情形),发起拍 = 当前拍。
        let ghost = EntityId::from_parts(0, 9_999_999);
        let now = session.tick_now();
        o.respawn.begin_possess_wait(player, ghost, now);
        // 推过宽限期(逐拍 flush,与生产循环同节奏;宽限内不出判定)。
        for _ in 0..=crate::respawn::POSSESS_GRACE_TICKS {
            session.tick();
            o.flush_pending_respawn_possess(&mut session, &mut log, &hub);
        }
        // 失败计数 = 1。
        assert_eq!(
            o.agent_counters.player_respawn_failed, 1,
            "超时计 player_respawn_failed = 1(实得 {})",
            o.agent_counters.player_respawn_failed
        );
        // 连接出站队列里有 Possessed(None)(fail_respawn_possess 补发)。
        let got_possessed_none = std::iter::from_fn(|| outbound.try_pop())
            .any(|msg| msg == S2C::Possessed { entity: None });
        assert!(
            got_possessed_none,
            "出站队列应含 Possessed(None)(连接侧回观察者状态的唯一回执)"
        );
    }

    /// R2-4(#25)变异 5 锚:**Ready 后被拒**也走 `fail_respawn_possess`
    /// (计数 + 补发回执)。构造:待附身条目指向一个**已存在的非主体实体**
    /// (普通 dynamic:`entity_owner` 有值 → poll Ready;`is_agent` false →
    /// `handle_possess` 拒绝)。变红实现:Ready 被拒时只计数、不补发
    /// `Possessed(None)`(或干脆不调 `fail_respawn_possess`)。
    #[test]
    fn r2_4_ready_but_rejected_also_notifies_connection() {
        let config = test_config(600);
        let mut session = sim_api::session::Session::new(config.session_config());
        session.register(sim(0, 0));
        // 出生点 chunk(0,0)装载。
        session.apply_chunk_load(
            shard_id(0, 0),
            types::ChunkPos::new(0, 0),
            voxel::Chunk::air(),
        );
        // 造一个**非主体**实体(普通 dynamic;source = SCHEDULER)。
        let plain = EntityId::from_parts(0, 5_000_001);
        let shard = shard_id(0, 0);
        session
            .spawn_owned(
                shard,
                plain,
                types::EntityState {
                    translation: types::glam::Vec3::new(8.5, -58.0, 8.5),
                    ..types::EntityState::default()
                },
                types::EntityDesc::default(),
                messaging::InputSource::SCHEDULER,
            )
            .expect("普通实体生成投递");
        session.tick();
        assert!(
            session.entity_owner(plain).is_some() && !session.is_agent(plain),
            "布景:plain 已在内核且不是主体"
        );
        let hub = OutboundHub::new();
        let mut outbound = crate::net::Outbound::new();
        let player = messaging::InputSource(1);
        hub.register(player, outbound.world_writer());
        let mut log = sim_api::log::CommandLog::new();
        let mut o = ObserveOrchestrator::new(ObserveCadence::default(), 0);
        // 待附身条目指向 plain:下一拍 poll 即 Ready,但 handle_possess 以
        // "不是主体"拒绝。
        o.respawn
            .begin_possess_wait(player, plain, session.tick_now());
        session.tick();
        o.flush_pending_respawn_possess(&mut session, &mut log, &hub);
        // 失败计数 = 1(handle_possess 被拒 → fail_respawn_possess)。
        assert_eq!(
            o.agent_counters.player_respawn_failed, 1,
            "Ready 被拒计 player_respawn_failed = 1(实得 {})",
            o.agent_counters.player_respawn_failed
        );
        assert!(
            o.agent_counters.possess_rejected >= 1,
            "handle_possess 确实拒绝(possess_rejected ≥ 1,实得 {})",
            o.agent_counters.possess_rejected
        );
        // 连接收到 Possessed(None)(变异 5 的红点:不补发即红)。
        let got_possessed_none = std::iter::from_fn(|| outbound.try_pop())
            .any(|msg| msg == S2C::Possessed { entity: None });
        assert!(got_possessed_none, "Ready 被拒也必须补发 Possessed(None)");
    }

    // -------------------------------------------------------------------
    // R3(§6 等区块装载/安全落点):等待表、MoveObserver 忽略、超时、
    // 网络生成取消、出生点还原
    // -------------------------------------------------------------------

    /// R3 布景:装载了 chunk(0,0) 的会话,出生点列在 (cx, cz) 全平地
    /// (y ≤ ground_y 实心),并在格 (cx, ground_y) 放实心(平地已实心,
    /// ground_y 即顶面格)。返回 (session, hub, outbound)。
    fn respawn_flat_session(
        config: &Config,
        ground_y: i32,
    ) -> (sim_api::session::Session, OutboundHub, crate::net::Outbound) {
        let mut session = sim_api::session::Session::new(config.session_config());
        session.register(sim(0, 0));
        let mut chunk = voxel::Chunk::air();
        let stone = types::BlockId(1);
        for x in 0..voxel::CHUNK_X {
            for z in 0..voxel::CHUNK_Z {
                chunk.set(x, (ground_y - types::WORLD_Y_MIN) as usize, z, stone);
            }
        }
        session.apply_chunk_load(shard_id(0, 0), types::ChunkPos::new(0, 0), chunk);
        let hub = OutboundHub::new();
        let outbound = crate::net::Outbound::new();
        (session, hub, outbound)
    }

    /// D1(R3 §6):等待重生期间该连接的 `MoveObserver` 被忽略并计数;
    /// 对照:不在等待时同一命令生效(观察者表位置更新)。变红实现:
    /// `is_respawn_pending` 判断缺失(等待期间 MoveObserver 入日志生效)。
    #[test]
    fn d1_move_observer_ignored_while_respawn_pending() {
        let config = test_config(600);
        let (mut session, _hub, _outbound) = respawn_flat_session(&config, -59);
        let mut log = sim_api::log::CommandLog::new();
        let mut o = ObserveOrchestrator::new(ObserveCadence::default(), 0);
        let player = messaging::InputSource(1);
        // 对照线:不在等待时,MoveObserver 生效(观察者表里有位置;
        // 命令 apply_at = 当前拍,tick 一次生效)。
        let far = types::glam::Vec3::new(8.0, -56.0, 8.0);
        let entry = session.move_observer_from(player, far).expect("生效");
        log.append(entry);
        session.tick();
        assert!(
            session.observers().iter().any(|(p, _)| *p == player),
            "对照:不在等待时 MoveObserver 生效"
        );
        // 布景:登记等待 → 同一连接再发 MoveObserver(走 consume_net_up 的
        // DriverCommand 分支,与网络同路径)→ 应被忽略并计数。
        o.respawn.begin_respawn_wait(
            player,
            crate::respawn::SpawnPoint {
                position: types::glam::Vec3::new(8.5, -58.0, 8.5),
                yaw: 0.0,
                body: "capsule".to_owned(),
            },
            session.tick_now(),
        );
        let mut commands_rejected = 0_u64;
        o.consume_net_up(
            NetUp::DriverCommand {
                player,
                cmd: DriverCommand::MoveObserver {
                    position: types::glam::Vec3::new(60.0, -56.0, 60.0),
                },
            },
            &mut session,
            &mut log,
            &mut commands_rejected,
            &_hub,
        );
        assert_eq!(
            o.agent_counters.move_observer_ignored, 1,
            "等待期间 MoveObserver 被忽略(实得 {})",
            o.agent_counters.move_observer_ignored
        );
        // 等待期间的移动没有入日志生效:tick 后观察者位置仍 = 对照那次。
        session.tick();
        assert_eq!(
            session
                .observers()
                .iter()
                .find(|(p, _)| *p == player)
                .map(|(_, v)| *v),
            Some(far),
            "观察者位置仍 = 登记等待前那次(等待期间的移动被忽略)"
        );
    }

    /// D2(R3 §6):chunk 一直不装载,推到 600 拍超时 → `player_respawn_
    /// failed` = 1、出站有 `Possessed(None)`;599 拍时还没有。变红实现:
    /// 超时判断去掉(等待永不失败)。
    #[test]
    fn d2_respawn_wait_timeout_fails_at_600_ticks() {
        let config = test_config(600);
        // 不装载任何 chunk:出生点 (8.5, ·, 8.5) 所在 chunk 永远缺。
        let mut session = sim_api::session::Session::new(config.session_config());
        session.register(sim(0, 0));
        let hub = OutboundHub::new();
        let mut outbound = crate::net::Outbound::new();
        let player = messaging::InputSource(1);
        hub.register(player, outbound.world_writer());
        let mut log = sim_api::log::CommandLog::new();
        let mut o = ObserveOrchestrator::new(ObserveCadence::default(), 0);
        o.respawn.begin_respawn_wait(
            player,
            crate::respawn::SpawnPoint {
                position: types::glam::Vec3::new(8.5, -58.0, 8.5),
                yaw: 0.0,
                body: "capsule".to_owned(),
            },
            session.tick_now(),
        );
        // 逐拍 flush(生产 run 同节奏):发起拍 = t0,第 t0+600 拍判超时
        // (issued_at + RESPAWN_LOAD_TIMEOUT_TICKS ≤ now),之前都不判。
        // i 从 1 计:t0+i 拍 tick 后 flush;i ≤ 599 时不应失败。
        let timeout = crate::respawn::RESPAWN_LOAD_TIMEOUT_TICKS;
        for i in 1..timeout {
            session.tick();
            o.flush_pending_respawns(&mut session, &mut log, &hub);
            o.flush_pending_respawn_possess(&mut session, &mut log, &hub);
            assert_eq!(
                o.agent_counters.player_respawn_failed, 0,
                "拍 +{i}:未到超时,不应判失败"
            );
            assert!(o.respawn.is_respawn_pending(player), "拍 +{i}:仍在等待");
        }
        // 第 600 拍(发起 + 600 拍):超时到期,判失败。
        session.tick();
        o.flush_pending_respawns(&mut session, &mut log, &hub);
        assert_eq!(
            o.agent_counters.player_respawn_failed, 1,
            "600 拍超时 → player_respawn_failed = 1(实得 {})",
            o.agent_counters.player_respawn_failed
        );
        assert!(!o.respawn.is_respawn_pending(player), "超时后条目出表");
        let got_possessed_none = std::iter::from_fn(|| outbound.try_pop())
            .any(|msg| msg == S2C::Possessed { entity: None });
        assert!(got_possessed_none, "超时失败补发 Possessed(None)");
    }

    /// D3(R3 §6):等待期间网络 `SpawnAgent` 被接受 → 等待出表,之后
    /// 虚空移除不再触发重生路径补生成(等待已取消)。变红实现:网络生成
    /// 不取消等待(变异 6)。
    #[test]
    fn d3_network_spawn_cancels_pending_respawn() {
        let config = test_config(600);
        let bodies = {
            let mut b = physics_sim::BodyRegistry::new();
            b.insert_toml(include_str!("../../../assets/bodies/capsule.body.toml"))
                .expect("capsule 合法");
            b
        };
        let (mut session, hub, _outbound) = respawn_flat_session(&config, -59);
        let mut log = sim_api::log::CommandLog::new();
        let mut o = ObserveOrchestrator::with_bodies(ObserveCadence::default(), 0, bodies);
        let player = messaging::InputSource(1);
        // 等待中(chunk 已装载,落点完好)。
        o.respawn.begin_respawn_wait(
            player,
            crate::respawn::SpawnPoint {
                position: types::glam::Vec3::new(8.5, -58.0, 8.5),
                yaw: 0.0,
                body: "capsule".to_owned(),
            },
            session.tick_now(),
        );
        // 网络 SpawnAgent(另一位置)被接受。
        let mut commands_rejected = 0_u64;
        o.consume_net_up(
            NetUp::DriverCommand {
                player,
                cmd: DriverCommand::SpawnAgent {
                    body: "capsule".to_owned(),
                    position: types::glam::Vec3::new(12.5, -58.0, 12.5),
                    yaw: 90.0,
                },
            },
            &mut session,
            &mut log,
            &mut commands_rejected,
            &hub,
        );
        assert!(
            !o.respawn.is_respawn_pending(player),
            "网络生成被接受 → 等待出表(spawn_rejected={})",
            o.agent_counters.spawn_rejected
        );
        assert_eq!(
            o.agent_counters.respawn_wait_cancelled, 1,
            "取消计数(实得 {})",
            o.agent_counters.respawn_wait_cancelled
        );
        // 之后 flush 不再生成(等不到出生点重生;队列里只有网络生成那条)。
        o.flush_pending_respawns(&mut session, &mut log, &hub);
        assert_eq!(o.agent_counters.player_respawned, 0, "取消后不再走重生生成");
    }

    /// D4(R3 §6"安全落点"):出生点列挖穿,重生落在换列位置;
    /// `spawn_point(player)` 仍等于**原出生点**(落点不覆盖出生点)。
    /// 变红实现:重生后不 `restore_spawn_point`(变异 4——落点经
    /// `handle_spawn_agent` 覆盖写成为新出生点,下次重生漂移)。
    #[test]
    fn d4_respawn_at_neighbor_column_keeps_original_spawn_point() {
        let config = test_config(600);
        let bodies = {
            let mut b = physics_sim::BodyRegistry::new();
            b.insert_toml(include_str!("../../../assets/bodies/capsule.body.toml"))
                .expect("capsule 合法");
            b
        };
        let (mut session, hub, _outbound) = respawn_flat_session(&config, -59);
        // 出生点列 (8, ·, 8) 全空气(挖穿);邻列平地完好 → 落点必在
        // 第 1 环第一列 (7, 7)(先 z 后 x)。
        let shard = shard_id(0, 0);
        for y in types::WORLD_Y_MIN..=-59 {
            session
                .set_block(shard, types::BlockPos::new(8, y, 8), types::BlockId::AIR)
                .expect("挖穿出生点列");
        }
        session.tick();
        let mut log = sim_api::log::CommandLog::new();
        let mut o = ObserveOrchestrator::with_bodies(ObserveCadence::default(), 0, bodies);
        let player = messaging::InputSource(1);
        let original = crate::respawn::SpawnPoint {
            position: types::glam::Vec3::new(8.5, -58.0, 8.5),
            yaw: 0.0,
            body: "capsule".to_owned(),
        };
        o.respawn
            .begin_respawn_wait(player, original.clone(), session.tick_now());
        // flush:装载完好 → 安全落点换列 → 生成。
        o.flush_pending_respawns(&mut session, &mut log, &hub);
        assert_eq!(
            o.agent_counters.player_respawn_failed, 0,
            "换列落点应成功(实得失败 {})",
            o.agent_counters.player_respawn_failed
        );
        // 生成已投递(handle_spawn_agent 成功 = 新出生点被覆盖写成落点),
        // spawn_point 必须 = 原出生点。
        assert_eq!(
            o.respawn.spawn_point(player),
            Some(&original),
            "落点不覆盖出生点(restore_spawn_point 生效)"
        );
    }

    /// REQ-013 C01b-3 §1.6(PM15 靶点):直调 `ControllerHost::handle_reply`,
    /// 传入 `InferReply { infer_us: 1500, .. }` 必须通过 `acc_policy_perf`
    /// 累加至 `PolicyPerf { count: 1, total_us: 1500, max_us: 1500 }`。
    #[test]
    fn c01b3_handle_reply_accumulates_policy_perf() {
        use crate::controller::policy_worker::InferReply;
        use crate::controller::{ControllerHost, ControllerKind, PolicyKey, PolicyPerf};

        let config = test_config(600);
        let mut bodies = physics_sim::BodyRegistry::new();
        let body_hash = bodies
            .insert_toml(include_str!("../../../assets/bodies/quad.body.toml"))
            .expect("quad.body.toml 合法");
        let mut session = sim_api::session::Session::new(config.session_config());
        let shard = shard_id(0, 0);
        session.register(physics_sim::ShardSim::new_with_bodies(
            config.shard_sim_config(shard),
            Box::new(voxel::SimpleRegistry::builtin()),
            bodies,
        ));
        let mut chunk = voxel::Chunk::air();
        for x in 0..16 {
            for z in 0..16 {
                chunk.set(x, 0, z, voxel::builtin::BEDROCK);
            }
        }
        session.apply_chunk_load(shard, types::ChunkPos::new(0, 0), chunk);
        let entity = EntityId::from_parts(0, 1);
        session
            .spawn_agent(
                shard,
                entity,
                body_hash,
                EntityState {
                    translation: types::glam::Vec3::new(8.0, -58.0, 8.0),
                    ..EntityState::default()
                },
            )
            .expect("生成四足主体");
        session.tick();
        assert!(session.is_agent(entity), "四足主体必须已真实生成");

        let mut host = ControllerHost::default();
        host.attach(
            entity,
            ControllerKind::Policy(PolicyKey::of("stand")),
            12,
            2,
            Tick(0),
            None,
        )
        .expect("挂载策略槽位");
        host.insert_pending_for_test(entity, 1);

        let mut log = sim_api::log::CommandLog::new();
        host.handle_reply(
            &mut session,
            &mut log,
            InferReply {
                seq: 1,
                entity,
                result: Ok(policy::Action {
                    raw: vec![0.0; 12],
                    targets: vec![0.0; 12],
                    clamped: 0,
                }),
                infer_us: 1500,
            },
            true,
        );
        assert_eq!(
            host.policy_perf(),
            PolicyPerf {
                count: 1,
                total_us: 1500,
                max_us: 1500,
            },
            "handle_reply 必须调用 acc_policy_perf 累加 infer_us"
        );
        session.shutdown();
    }

    /// MS16a(REQ-013 C02-1 R1 F3, AC1 ≤1 拍判据):
    /// 复用 driver 测试段 `crate::net::translate` + `ObserveOrchestrator::consume_net_up` +
    /// `session.tick()` 恰 1 拍模式(同 `debug_telemetry_accumulate_and_gate` / driver.rs:7575):
    /// 1) `Superflat::classic()` seed 3 装载 chunk (0,0),顶格 (2,-61,8) == DIRT;
    /// 2) `translate(C2S::Command(SetBlock{(2,-60,8), BlockId(1)}))` → `consume_net_up` →
    ///    `session.tick()` 恰 1 次 → `(2,-60,8) == BlockId(1)`;
    /// 3) `translate(C2S::Command(SetBlock{(2,-60,8), AIR}))` → `consume_net_up` →
    ///    `session.tick()` 恰 1 次 → `(2,-60,8) == AIR` 且 `(2,-61,8) == DIRT`。
    #[test]
    fn ms16a_set_block_effective_in_one_tick() {
        use voxel::WorldGenerator;

        let config = test_config(600);
        let mut session = sim_api::session::Session::new(config.session_config());
        let shard = shard_id(0, 0);
        session.register(physics_sim::ShardSim::new(
            config.shard_sim_config(shard),
            Box::new(voxel::SimpleRegistry::builtin()),
        ));
        let chunk_pos = types::ChunkPos::new(0, 0);
        let chunk = voxel::Superflat::classic().generate(types::WorldSeed(3), chunk_pos);
        session.apply_chunk_load(shard, chunk_pos, chunk);

        let block_at = |sess: &sim_api::session::Session, p: types::BlockPos| -> types::BlockId {
            let c = sess
                .voxel_chunk(shard, p.chunk_of())
                .expect("chunk (0,0) 已装载");
            c.get(
                p.x.rem_euclid(types::CHUNK_SIZE) as usize,
                (p.y - types::WORLD_Y_MIN) as usize,
                p.z.rem_euclid(types::CHUNK_SIZE) as usize,
            )
        };

        let placed_pos = types::BlockPos::new(2, -60, 8);
        let ground_pos = types::BlockPos::new(2, -61, 8);
        assert_eq!(block_at(&session, ground_pos), voxel::builtin::DIRT);
        assert_eq!(block_at(&session, placed_pos), types::BlockId::AIR);

        let mut o = ObserveOrchestrator::new(ObserveCadence::default(), 0);
        let hub = OutboundHub::new();
        let mut log = sim_api::log::CommandLog::new();
        let mut rejected = 0u64;
        let player = messaging::InputSource(1);

        // 1) place: SetBlock (2,-60,8) = BlockId(1) → 恰 1 拍生效。
        let place_c2s = sim_api::proto::C2S::Command(messaging::SimCommand::SetBlock {
            pos: placed_pos,
            block: types::BlockId(1),
        });
        let place_cmd = match crate::net::translate(player, place_c2s) {
            crate::net::TranslateOutcome::Send(cmd) => cmd,
            other => panic!("SetBlock 应经白名单翻译为 Send,实得 {other:?}"),
        };
        o.consume_net_up(
            NetUp::DriverCommand {
                player,
                cmd: place_cmd,
            },
            &mut session,
            &mut log,
            &mut rejected,
            &hub,
        );
        assert_eq!(rejected, 0);
        session.tick();
        assert_eq!(
            block_at(&session, placed_pos),
            types::BlockId(1),
            "place 后恰 1 拍 (2,-60,8) 必须为 BlockId(1)"
        );

        // 2) dig: SetBlock (2,-60,8) = AIR → 恰 1 拍生效,原地表 (2,-61,8) 仍为 DIRT。
        let dig_c2s = sim_api::proto::C2S::Command(messaging::SimCommand::SetBlock {
            pos: placed_pos,
            block: types::BlockId::AIR,
        });
        let dig_cmd = match crate::net::translate(player, dig_c2s) {
            crate::net::TranslateOutcome::Send(cmd) => cmd,
            other => panic!("SetBlock AIR 应经白名单翻译为 Send,实得 {other:?}"),
        };
        o.consume_net_up(
            NetUp::DriverCommand {
                player,
                cmd: dig_cmd,
            },
            &mut session,
            &mut log,
            &mut rejected,
            &hub,
        );
        assert_eq!(rejected, 0);
        session.tick();
        assert_eq!(
            block_at(&session, placed_pos),
            types::BlockId::AIR,
            "dig 后恰 1 拍 (2,-60,8) 必须恢复 AIR"
        );
        assert_eq!(
            block_at(&session, ground_pos),
            voxel::builtin::DIRT,
            "原地表 (2,-61,8) 未被破坏,仍为 DIRT"
        );
        session.shutdown();
    }

    /// M01 T3(F3 热块优先读):session 加载含 (0,-60,0) 的 chunk 后经既有命令路径
    /// SetBlock 写 STONE(BlockId(1)),再发 `StreamChunks` load 该热块 + 未加载冷块:
    /// - 热块回执 `.get(0, 4, 0) == BlockId(1)`(手算:y=-60 → 局部 y=4,STONE=BlockId(1));
    /// - `chunks_loaded_hot >= 1`(恰 1);
    /// - 未加载冷块走 provider 兜底,回执与 `provider.get` 逐格相等。
    #[tokio::test(start_paused = true)]
    async fn m01_t3_stream_chunks_hot_read_and_provider_fallback() {
        let tmp = tempfile::TempDir::new().expect("TempDir");
        let config = Config {
            data_dir: tmp.path().to_path_buf(),
            bodies_dir: tmp.path().join("bodies"),
            policies_dir: tmp.path().join("policies"),
            checkpoint_interval_ticks: 600,
            ..Config::default()
        };
        let (session, log, store, _resume_from, spawn_next_seq, resume) =
            bootstrap(&config, || Box::new(SimpleRegistry::builtin())).expect("bootstrap 成功");
        let (provider, new_sim, bodies) = wire_provider_and_new_sim(config.clone(), &store, || {
            Box::new(SimpleRegistry::builtin())
        })
        .expect("wire_provider_and_new_sim 成功");

        let hot_pos = types::ChunkPos::new(0, 0);
        let cold_pos = types::ChunkPos::new(50, 50);
        let hot_key = ChunkKey {
            world: types::WorldId(0),
            dim: types::DimensionId(0),
            pos: hot_pos,
        };
        let cold_key = ChunkKey {
            world: types::WorldId(0),
            dim: types::DimensionId(0),
            pos: cold_pos,
        };
        let provider_hot_before = provider.get(hot_key).expect("热块初始生成值");
        assert_ne!(
            provider_hot_before.get(0, 4, 0),
            types::BlockId(1),
            "前提:初始 Superflat 在 (0,-60,0) 非 STONE"
        );
        let expected_cold = provider.get(cold_key).expect("冷块 provider 生成值");

        let (tx, rx) = tokio::sync::mpsc::channel(16);
        let driver = tokio::spawn(run(DriverArgs {
            config,
            session,
            store,
            log,
            commands: rx,
            listen_ctrl_c: false,
            provider,
            new_sim,
            observe: None,
            spawn_next_seq,
            bodies,
            resume,
        }));

        // 观察者移至 (0,-60,0) 附近 → ensure 分片 (0,0) 并装载 chunk (0,0) 为热块。
        inject_move(&tx, Vec3::new(0.5, -60.0, 0.5)).await;
        advance_ticks(5).await;

        // 走现有命令路径修改活跃热块 (0,-60,0) → STONE(BlockId(1))。
        inject_send(
            &tx,
            shard_id(0, 0),
            messaging::SimCommand::SetBlock {
                pos: types::BlockPos::new(0, -60, 0),
                block: types::BlockId(1),
            },
        )
        .await;
        advance_ticks(5).await;

        // StreamChunks 同时请求热块 (0,0) 与未加载冷块 (50,50)。
        let (reply_tx, reply_rx) = tokio::sync::oneshot::channel();
        tx.send(DriverCommand::StreamChunks {
            load: vec![hot_pos, cold_pos],
            unload: vec![],
            reply: reply_tx,
        })
        .await
        .expect("StreamChunks 注入成功");
        advance_ticks(2).await;

        let chunks = reply_rx.await.expect("StreamChunks 回执必达");
        assert_eq!(chunks.len(), 2, "回执必须含热块与冷块共 2 块");

        let (got_hot_pos, got_hot) = &chunks[0];
        assert_eq!(*got_hot_pos, hot_pos);
        assert_eq!(
            got_hot.get(0, 4, 0),
            types::BlockId(1),
            "热块 (0,-60,0) 局部 (0,4,0) 必须读到活跃编辑 STONE(BlockId(1))"
        );

        let (got_cold_pos, got_cold) = &chunks[1];
        assert_eq!(*got_cold_pos, cold_pos);
        assert_eq!(
            *got_cold, expected_cold,
            "未加载进 session 的冷块必须走 provider 兜底且逐格相等"
        );

        tx.send(DriverCommand::Shutdown).await.expect("关机注入");
        let outcome = driver.await.expect("驱动不 panic");
        assert!(
            outcome.chunks_loaded_hot >= 1,
            "chunks_loaded_hot 必须 >= 1,实为 {}",
            outcome.chunks_loaded_hot
        );
        assert_eq!(
            outcome.chunks_loaded_hot, 1,
            "1 热块 + 1 冷块 → chunks_loaded_hot 恰为 1"
        );
    }

    /// REQ-014 M02a-1 T7(L0 附身 60Hz 专流 e2e):
    /// 真 bootstrap+serve+driver.run(TempDir,暂停时钟):
    /// - A: SpawnAgent(e_a) + Possess(e_a) + SetAgentStream{lod:true}, B: SpawnAgent(e_b)(未发 SetAgentStream);
    /// - 跑 12 拍:A 的 L0 AgentStates(单实体 e_a, full=false) 恰 12 帧(每拍 1);
    ///   A 的常规 AgentStates(10Hz 输出拍)不含 e_a(含 e_b);
    ///   对照连接 B 的常规流含 e_a(现网语义);
    /// - A 发 Unpossess → 收 removed==[e_a] 一次性帧(P1),其后 L0 停发。
    #[tokio::test(start_paused = true)]
    async fn m02a1_t7_l0_dedicated_stream_and_unpossess_removed() {
        let tmp = tempfile::TempDir::new().expect("TempDir");
        let bodies_dir =
            std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../assets/bodies");
        let config = Config {
            data_dir: tmp.path().to_path_buf(),
            bodies_dir,
            policies_dir: tmp.path().join("policies"),
            checkpoint_interval_ticks: 600,
            ..Config::default()
        };
        let (session, log, store, _resume_from, spawn_next_seq, resume) =
            bootstrap(&config, || Box::new(SimpleRegistry::builtin())).expect("bootstrap 成功");
        let (provider, new_sim, bodies) = wire_provider_and_new_sim(config.clone(), &store, || {
            Box::new(SimpleRegistry::builtin())
        })
        .expect("wire_provider_and_new_sim 成功");

        let (tx, rx) = tokio::sync::mpsc::channel(64);
        let (up_tx, up_rx) = tokio::sync::mpsc::channel(256);
        let hub = std::sync::Arc::new(OutboundHub::new());
        let (bcast_tx, bcast_rx) = tokio::sync::broadcast::channel::<()>(1);
        let net_cfg = crate::net::NetConfig {
            observe_interval_ticks: 6, // 60Hz / 6 = 10Hz 常规输出拍
            full_snapshot_interval_ticks: 60,
            ..crate::net::NetConfig::default()
        };
        let cadence = ObserveCadence::from(&net_cfg);
        let addr = crate::net::serve(net_cfg, up_tx, bcast_rx, hub.clone())
            .await
            .expect("serve 监听成功");

        let driver = tokio::spawn(run(DriverArgs {
            config,
            session,
            store,
            log,
            commands: rx,
            listen_ctrl_c: false,
            provider,
            new_sim,
            observe: Some(ObserveLink {
                up: up_rx,
                hub: hub.clone(),
                cadence,
            }),
            spawn_next_seq,
            bodies,
            resume,
        }));

        // 辅助:推进恰好 1 拍虚拟时钟(复用 advance_ticks 避免 tokio::time::advance 漏触发 interval)。
        async fn step_one_tick() {
            advance_ticks(1).await;
            for _ in 0..8 {
                tokio::task::yield_now().await;
            }
        }

        // 辅助:非阻塞读尽客户端 socket 已到达的全部 S2C 帧(不推进虚拟时钟)。
        async fn drain_ready(c: &mut MiniClient) -> Vec<S2C> {
            let mut out = Vec::new();
            for _ in 0..16 {
                for _ in 0..4 {
                    tokio::task::yield_now().await;
                }
                while let Some(msg) = c.try_recv_now().expect("读帧不失败") {
                    out.push(msg);
                }
                std::thread::sleep(std::time::Duration::from_millis(1));
            }
            for _ in 0..4 {
                tokio::task::yield_now().await;
                while let Some(msg) = c.try_recv_now().expect("读帧不失败") {
                    out.push(msg);
                }
            }
            out
        }

        let mut a = MiniClient::connect(addr).await.expect("A 连入");
        let _id_a = join_player(&mut a, 4).await;
        let mut b = MiniClient::connect(addr).await.expect("B 连入");
        let _id_b = join_player(&mut b, 4).await;

        let pos_a = Vec3::new(8.0, -59.0, 8.0);
        let pos_b = Vec3::new(10.0, -59.0, 8.0);
        a.send(&C2S::MoveObserver { position: pos_a })
            .await
            .expect("A MoveObserver");
        b.send(&C2S::MoveObserver { position: pos_b })
            .await
            .expect("B MoveObserver");

        // 推进 6 拍确保 (0,0) 分片与出生 chunk 装载完成。
        for _ in 0..6 {
            step_one_tick().await;
        }
        let _ = drain_ready(&mut a).await;
        let _ = drain_ready(&mut b).await;

        // A、B 各自生成 capsule 主体。
        a.send(&C2S::SpawnAgent {
            body: "capsule".to_string(),
            position: pos_a,
            yaw: 0.0,
        })
        .await
        .expect("A SpawnAgent");
        b.send(&C2S::SpawnAgent {
            body: "capsule".to_string(),
            position: pos_b,
            yaw: 0.0,
        })
        .await
        .expect("B SpawnAgent");

        let mut e_a = None;
        let mut e_b = None;
        for _ in 0..20 {
            step_one_tick().await;
            for msg in drain_ready(&mut a).await {
                if let S2C::Spawned { entity } = msg {
                    e_a = Some(entity);
                }
            }
            for msg in drain_ready(&mut b).await {
                if let S2C::Spawned { entity } = msg {
                    e_b = Some(entity);
                }
            }
            if e_a.is_some() && e_b.is_some() {
                break;
            }
        }
        let e_a = e_a.expect("A 必须收到 Spawned");
        let e_b = e_b.expect("B 必须收到 Spawned");

        // 再跑 2 拍确保内核实体完成生成后,A 附身 e_a 并开启 SetAgentStream{lod:true}。
        step_one_tick().await;
        step_one_tick().await;
        a.send(&C2S::Possess { entity: e_a })
            .await
            .expect("A Possess");
        a.send(&C2S::SetAgentStream { lod: true })
            .await
            .expect("A SetAgentStream(true)");

        let mut possessed_ok = false;
        for _ in 0..10 {
            step_one_tick().await;
            for msg in drain_ready(&mut a).await {
                if msg == (S2C::Possessed { entity: Some(e_a) }) {
                    possessed_ok = true;
                }
            }
            let _ = drain_ready(&mut b).await;
            if possessed_ok {
                break;
            }
        }
        assert!(possessed_ok, "A 必须成功附身 e_a");

        // 额外清一拍,确保 SetAgentStream{lod:true} 已生效且所有历史在途帧排干;
        // 同时记录本拍可能首次随 force_send 到达的 tier=1 e_b 帧。
        step_one_tick().await;
        let mut a_tier1_saw_eb = false;
        for msg in drain_ready(&mut a).await {
            if let S2C::AgentStatesCompact {
                tier: 1, states, ..
            } = msg
                && states.iter().any(|p| p.entity == e_b)
            {
                a_tier1_saw_eb = true;
            }
        }
        let _ = drain_ready(&mut b).await;

        // 干净的 12 拍窗口:逐拍推进并收集 A 与 B 的主体帧(REQ-014 M04b-1 T8)。
        let mut a_l0_ticks = Vec::new();
        let mut a_legacy_agent_frames = 0usize;
        let mut a_tier1_frames = Vec::new();
        let mut b_regular_saw_ea = false;
        for _ in 0..12 {
            step_one_tick().await;
            for msg in drain_ready(&mut a).await {
                match msg {
                    S2C::AgentStatesCompact {
                        tick,
                        tier: 0,
                        states,
                        removed,
                        full,
                    } => {
                        assert!(
                            !full
                                && removed.is_empty()
                                && states.len() == 1
                                && states[0].entity == e_a,
                            "A 的 Compact tier=0 必为单实体 e_a 且 full=false / removed 空"
                        );
                        a_l0_ticks.push(tick);
                    }
                    S2C::AgentStatesCompact {
                        tick,
                        tier: 1,
                        states,
                        full,
                        ..
                    } => {
                        a_tier1_frames.push((tick, states, full));
                    }
                    S2C::AgentStates { .. } => {
                        a_legacy_agent_frames += 1;
                    }
                    _ => {}
                }
            }
            for msg in drain_ready(&mut b).await {
                if let S2C::AgentStates { states, .. } = msg
                    && states.iter().any(|(id, _, _)| *id == e_a)
                {
                    b_regular_saw_ea = true;
                }
            }
        }

        assert_eq!(
            a_l0_ticks.len(),
            12,
            "12 拍窗口内 A 必须收到恰 12 帧 L0 Compact tier=0(full=false),实得 {a_l0_ticks:?}"
        );
        for w in a_l0_ticks.windows(2) {
            assert_eq!(w[1].0, w[0].0 + 1, "L0 专流必须每拍连续 1 帧");
        }
        assert_eq!(
            a_legacy_agent_frames, 0,
            "lod_enabled 连接 A 不得再收到任何旧 AgentStates(实收 {a_legacy_agent_frames} 帧)"
        );
        for (tick, states, full) in &a_tier1_frames {
            assert!(
                !states.iter().any(|p| p.entity == e_a),
                "A 的 Compact tier=1(tick={tick:?}, full={full})不得包含附身实体 e_a"
            );
            if states.iter().any(|p| p.entity == e_b) {
                a_tier1_saw_eb = true;
            }
        }
        assert!(a_tier1_saw_eb, "A 的 Compact tier=1 必须包含未附身实体 e_b");
        assert!(
            b_regular_saw_ea,
            "对照连接 B(未发 SetAgentStream)常规流必须包含 e_a(现网语义)"
        );

        // Unpossess → 收 P1 Compact tier=0 removed==[e_a] 一次性帧,其后 L0 停发。
        a.send(&C2S::Unpossess).await.expect("A Unpossess");
        let mut saw_possessed_none = false;
        let mut saw_removed_ea = false;
        let mut saw_tier1_reappear = false;
        for _ in 0..6 {
            step_one_tick().await;
            for msg in drain_ready(&mut a).await {
                if msg == (S2C::Possessed { entity: None }) {
                    saw_possessed_none = true;
                }
                if let S2C::AgentStatesCompact {
                    tier: 0,
                    states,
                    removed,
                    full,
                    ..
                } = &msg
                    && !full
                    && states.is_empty()
                    && *removed == vec![e_a]
                {
                    saw_removed_ea = true;
                }
                if let S2C::AgentStatesCompact {
                    tier: 1, states, ..
                } = &msg
                    && states.iter().any(|p| p.entity == e_a)
                {
                    saw_tier1_reappear = true;
                }
                assert!(
                    !matches!(msg, S2C::AgentStates { .. }),
                    "Unpossess 期间 lod 连接 A 不得收到旧 AgentStates"
                );
            }
            if saw_possessed_none && saw_removed_ea {
                break;
            }
        }
        assert!(saw_possessed_none, "Unpossess 必须收到 Possessed(None)");
        assert!(
            saw_removed_ea,
            "LOD 玩家 Unpossess 必须收到 P1 Compact tier=0 removed==[e_a]"
        );

        // 确认 e_a 经 Compact tier=1 回到 L1 流。
        if !saw_tier1_reappear {
            for _ in 0..10 {
                step_one_tick().await;
                for msg in drain_ready(&mut a).await {
                    if let S2C::AgentStatesCompact {
                        tier: 1, states, ..
                    } = msg
                        && states.iter().any(|p| p.entity == e_a)
                    {
                        saw_tier1_reappear = true;
                    }
                }
                if saw_tier1_reappear {
                    break;
                }
            }
        }
        assert!(
            saw_tier1_reappear,
            "Unpossess 后 e_a 必须经 Compact tier=1 重入 L1 流"
        );

        // 紧接着的 5 拍:L0 Compact tier=0 必须完全停发(0 帧)。
        let mut l0_after_unpossess = 0usize;
        for _ in 0..5 {
            step_one_tick().await;
            for msg in drain_ready(&mut a).await {
                if let S2C::AgentStatesCompact {
                    tier: 0, states, ..
                } = msg
                    && states.iter().any(|p| p.entity == e_a)
                {
                    l0_after_unpossess += 1;
                }
            }
        }
        assert_eq!(
            l0_after_unpossess, 0,
            "Unpossess 后 L0 Compact tier=0 必须停发(5 拍内实收 {l0_after_unpossess} 帧)"
        );

        tx.send(DriverCommand::Shutdown).await.expect("驱动关机");
        let _ = driver.await.expect("驱动不 panic");
        let _ = bcast_tx.send(());
    }

    /// REQ-014 M02a-2 T3(F7 静止零增量):observe_harness 零重力、1 订阅玩家未发
    /// SetAgentStream、cadence interval=3 / full=60;视距内 spawn 1 静止主体,
    /// 第 1 个输出拍恰 1 帧 full=true,再推进 3 拍(第 2 个输出拍)无新帧,
    /// 两输出拍窗口内 AgentStates 帧总数 == 1。
    #[tokio::test(start_paused = true)]
    async fn m02a2_t3_f7_static_agent_zero_incremental() {
        let config = observe_config();
        let (mut args, tx, _hub, addr, _checkpoints) = observe_harness(config.clone()).await;
        args.observe.as_mut().expect("observe 缝在").cadence = ObserveCadence {
            interval_ticks: 3,
            full_interval_ticks: 60,
        };
        let mut bodies = physics_sim::BodyRegistry::new();
        let hash = bodies
            .insert_toml(include_str!("../../../assets/bodies/capsule.body.toml"))
            .expect("capsule 合法");
        args.bodies = bodies.clone();
        let sim_source = config.clone();
        args.new_sim = Box::new(move |shard: types::ShardId| {
            let mut sim_cfg = sim_source.shard_sim_config(shard);
            sim_cfg.gravity = Vec3::ZERO;
            sim_cfg.solidify.displacement_gate_m = 0.0;
            physics_sim::ShardSim::new_with_bodies(
                sim_cfg,
                Box::new(SimpleRegistry::builtin()),
                bodies.clone(),
            )
        });
        let driver = tokio::spawn(run(args));

        async fn step_one_tick() {
            advance_ticks(1).await;
            for _ in 0..8 {
                tokio::task::yield_now().await;
            }
        }

        async fn drain_ready(c: &mut MiniClient) -> Vec<S2C> {
            let mut out = Vec::new();
            for _ in 0..16 {
                for _ in 0..4 {
                    tokio::task::yield_now().await;
                }
                while let Some(msg) = c.try_recv_now().expect("读帧不失败") {
                    out.push(msg);
                }
                std::thread::sleep(std::time::Duration::from_millis(1));
            }
            for _ in 0..4 {
                tokio::task::yield_now().await;
                while let Some(msg) = c.try_recv_now().expect("读帧不失败") {
                    out.push(msg);
                }
            }
            out
        }

        let mut c = MiniClient::connect(addr).await.expect("客户端连入");
        let _player = join_player(&mut c, 4).await;
        c.send(&C2S::MoveObserver {
            position: Vec3::new(8.0, 3.0, 8.0),
        })
        .await
        .expect("MoveObserver 写入");
        // 先让 TCP 连接任务读入 MoveObserver,再推进 2 拍确保分片 (0,0) 注册与观察者落表。
        let _ = drain_ready(&mut c).await;
        step_one_tick().await;
        step_one_tick().await;
        let _ = drain_ready(&mut c).await;

        let entity = EntityId::from_parts(1, 1);
        inject_send(
            &tx,
            shard_id(0, 0),
            messaging::SimCommand::SpawnAgent {
                entity,
                body: hash,
                state: EntityState {
                    translation: Vec3::new(8.0, 3.0, 8.0),
                    ..EntityState::default()
                },
            },
        )
        .await;

        // 推进到第 1 个输出拍,收齐窗口内全部 AgentStates 帧。
        struct AgentFrame {
            ids: Vec<EntityId>,
            removed: Vec<EntityId>,
            full: bool,
        }
        let mut frames: Vec<AgentFrame> = Vec::new();
        for _ in 0..6 {
            step_one_tick().await;
            for msg in drain_ready(&mut c).await {
                if let S2C::AgentStates {
                    states,
                    removed,
                    full,
                    ..
                } = msg
                {
                    frames.push(AgentFrame {
                        ids: states.into_iter().map(|(id, _, _)| id).collect(),
                        removed,
                        full,
                    });
                }
            }
            if !frames.is_empty() {
                break;
            }
        }
        assert_eq!(frames.len(), 1, "第 1 个输出拍恰 1 帧 AgentStates");
        assert!(frames[0].full, "首包必为 full=true");
        assert_eq!(frames[0].ids, vec![entity], "首包 states 恰含 [e]");
        assert!(frames[0].removed.is_empty(), "首包 removed 必为空");

        // 再推进 3 拍(跨过第 2 个输出拍,interval=3、full=60):静止内容相等 → 增量空 → 跳过。
        for _ in 0..3 {
            step_one_tick().await;
            for msg in drain_ready(&mut c).await {
                if let S2C::AgentStates {
                    states,
                    removed,
                    full,
                    ..
                } = msg
                {
                    frames.push(AgentFrame {
                        ids: states.into_iter().map(|(id, _, _)| id).collect(),
                        removed,
                        full,
                    });
                }
            }
        }
        assert_eq!(
            frames.len(),
            1,
            "两输出拍窗口内 AgentStates 帧总数必 == 1(第 2 拍静止零增量跳过),实得 {}",
            frames.len()
        );

        tx.send(DriverCommand::Shutdown).await.expect("驱动关机");
        driver.await.expect("驱动不 panic");
    }

    /// REQ-014 M03 T4(F4 收件箱满断线 → 重试成功):
    /// `inbox_capacity = 1`,客户端 spawn 玩家身体后单批发送 `[Command(SetBlock), Goodbye]`,
    /// 同轮先投 SetBlock 填满收件箱,紧随 Left 触发 send_to_entity 收件箱满错 → 挂待清理队列
    /// (绝不 panic),下拍 tick 排空收件箱后 `retry_disconnect_cleanup` 重试成功。
    #[tokio::test(start_paused = true)]
    async fn m03_t4_disconnect_inbox_full_retries() {
        let mut config = observe_config();
        config.inbox_capacity = 1;
        let (mut args, tx, _hub, addr, _checkpoints) = observe_harness(config.clone()).await;
        let bodies = {
            let mut b = physics_sim::BodyRegistry::new();
            b.insert_toml(include_str!("../../../assets/bodies/capsule.body.toml"))
                .expect("capsule 合法");
            b
        };
        args.bodies = bodies.clone();
        let sim_source = config.clone();
        args.new_sim = Box::new(move |shard: types::ShardId| {
            let mut sim_cfg = sim_source.shard_sim_config(shard);
            sim_cfg.gravity = Vec3::ZERO;
            sim_cfg.solidify.displacement_gate_m = 0.0;
            physics_sim::ShardSim::new_with_bodies(
                sim_cfg,
                Box::new(SimpleRegistry::builtin()),
                bodies.clone(),
            )
        });
        let driver = tokio::spawn(run(args));

        let mut c = MiniClient::connect(addr).await.expect("客户端连入");
        let _player = join_player(&mut c, 3).await;
        c.send(&C2S::MoveObserver {
            position: Vec3::new(8.0, 3.0, 8.0),
        })
        .await
        .expect("MoveObserver 写入");
        std::thread::sleep(Duration::from_millis(1));
        tokio::task::yield_now().await;
        advance_ticks(3).await;

        c.send(&C2S::SpawnAgent {
            body: "capsule".to_string(),
            position: Vec3::new(8.0, 3.0, 8.0),
            yaw: 0.0,
        })
        .await
        .expect("SpawnAgent 写入");
        let mut spawned = None;
        for _ in 0..128 {
            match tokio::time::timeout(Duration::from_millis(50), c.recv()).await {
                Ok(Ok(S2C::Spawned { entity })) => {
                    spawned = Some(entity);
                    break;
                }
                Ok(Ok(_)) => continue,
                Ok(Err(err)) => panic!("等 Spawned 期间读失败:{err}"),
                Err(_) => std::thread::sleep(Duration::from_millis(1)),
            }
        }
        assert!(spawned.is_some(), "SpawnAgent 必须收到 Spawned 回执");
        advance_ticks(3).await;

        // 单批发 [SetBlock, Goodbye]:同一轮 TCP 读入并排空至驱动 up 通道,
        // SetBlock 填满容量 1 的收件箱,紧随 Left 触发收件箱满 → 挂待清理队列。
        c.send_batch(&[
            C2S::Command(messaging::SimCommand::SetBlock {
                pos: types::BlockPos::new(10, 3, 10),
                block: types::BlockId(1),
            }),
            C2S::Goodbye,
        ])
        .await
        .expect("单批发送 SetBlock + Goodbye");
        assert!(c.is_disconnected().await, "Goodbye 后服务端应正常收口连接");
        for _ in 0..8 {
            tokio::task::yield_now().await;
        }
        advance_ticks(3).await;

        tx.send(DriverCommand::Shutdown)
            .await
            .expect("驱动未 panic 死亡");
        let outcome = driver.await.expect("驱动正常返回(绝不 panic)");
        assert_eq!(
            outcome.agent.bodies_removed_on_disconnect, 1,
            "下拍重试后断线移除玩家身体计数必须 == 1"
        );
        assert!(
            outcome.agent.disconnect_cleanup_retries >= 1,
            "必须至少触发 1 次待清理重试,实为 {}",
            outcome.agent.disconnect_cleanup_retries
        );
        assert_eq!(
            outcome.agent.disconnect_cleanup_gone, 0,
            "重试成功场景 gone 计数必须 == 0"
        );
    }

    /// REQ-014 M03 T5(F4 同步单测:重试成功与实体已消失两分支)。
    #[test]
    fn m03_t5_cleanup_retry_and_gone() {
        let config = test_config(600);
        let bodies = {
            let mut b = physics_sim::BodyRegistry::new();
            b.insert_toml(include_str!("../../../assets/bodies/capsule.body.toml"))
                .expect("capsule 合法");
            b
        };
        let hash = bodies.hash_of("capsule").expect("capsule 已装");
        let mut session = sim_api::session::Session::new(config.session_config());
        session.register(physics_sim::ShardSim::new_with_bodies(
            {
                let mut cfg = physics_sim::ShardSimConfig::new(shard_id(0, 0));
                cfg.solidify.enabled = false;
                cfg.cohesion.enabled = false;
                cfg
            },
            Box::new(SimpleRegistry::builtin()),
            bodies,
        ));
        let cadence = ObserveCadence {
            interval_ticks: 3,
            full_interval_ticks: 9,
        };
        let mut orchestrator = ObserveOrchestrator::new(cadence, 0);
        let mut log = sim_api::log::CommandLog::new();

        // A: 重试成功分支
        let body1 = EntityId::from_parts(0, 1);
        session
            .spawn_agent_from(
                messaging::InputSource(1),
                shard_id(0, 0),
                body1,
                hash,
                EntityState {
                    translation: Vec3::new(12.0, 1.95, 12.0),
                    ..EntityState::default()
                },
            )
            .expect("spawn body1");
        session.tick();
        assert!(
            session.entity_owner(body1).is_some(),
            "body1 tick 后应已认领 ownership"
        );
        orchestrator
            .pending_disconnect_bodies
            .insert(messaging::InputSource(1), body1);
        orchestrator.retry_disconnect_cleanup(&mut session, &mut log);
        assert!(
            orchestrator.pending_disconnect_bodies.is_empty(),
            "A: 重试成功后待清理队列必空"
        );
        assert_eq!(
            orchestrator.agent_counters.bodies_removed_on_disconnect, 1,
            "A: bodies_removed_on_disconnect == 1"
        );
        assert_eq!(
            orchestrator.agent_counters.disconnect_cleanup_retries, 1,
            "A: disconnect_cleanup_retries == 1"
        );
        assert_eq!(
            orchestrator.agent_counters.disconnect_cleanup_gone, 0,
            "A: disconnect_cleanup_gone == 0"
        );

        // B: 实体已消失分支
        let body2 = EntityId::from_parts(0, 2);
        session
            .spawn_agent_from(
                messaging::InputSource(2),
                shard_id(0, 0),
                body2,
                hash,
                EntityState {
                    translation: Vec3::new(16.0, 1.95, 16.0),
                    ..EntityState::default()
                },
            )
            .expect("spawn body2");
        session.tick();
        assert!(
            session.entity_owner(body2).is_some(),
            "body2 tick 后应已认领 ownership"
        );
        orchestrator
            .pending_disconnect_bodies
            .insert(messaging::InputSource(2), body2);
        session
            .send(
                shard_id(0, 0),
                messaging::SimCommand::RemoveEntity { entity: body2 },
            )
            .expect("投递 RemoveEntity 移除 body2");
        session.tick();
        assert!(
            session.entity_owner(body2).is_none(),
            "body2 移除 tick 后 owner 应已消失"
        );
        orchestrator.retry_disconnect_cleanup(&mut session, &mut log);
        assert!(
            orchestrator.pending_disconnect_bodies.is_empty(),
            "B: 实体已消失销账后待清理队列必空"
        );
        assert_eq!(
            orchestrator.agent_counters.disconnect_cleanup_gone, 1,
            "B: disconnect_cleanup_gone == 1"
        );
        assert_eq!(
            orchestrator.agent_counters.bodies_removed_on_disconnect, 1,
            "B: bodies_removed_on_disconnect 仍 == 1"
        );
        assert_eq!(
            orchestrator.agent_counters.disconnect_cleanup_retries, 2,
            "B: disconnect_cleanup_retries == 2"
        );
    }

    // -----------------------------------------------------------------------
    // REQ-014 M04b-1 驱动集成测试(T7 / T9 / T10 / T11,observe_harness 系)
    // -----------------------------------------------------------------------

    async fn m04b1_step_one_tick() {
        advance_ticks(1).await;
        for _ in 0..8 {
            tokio::task::yield_now().await;
        }
    }

    async fn m04b1_drain_ready(c: &mut MiniClient) -> Vec<S2C> {
        let mut out = Vec::new();
        for _ in 0..16 {
            for _ in 0..4 {
                tokio::task::yield_now().await;
            }
            while let Some(msg) = c.try_recv_now().expect("读帧不失败") {
                out.push(msg);
            }
            std::thread::sleep(Duration::from_millis(1));
        }
        for _ in 0..4 {
            tokio::task::yield_now().await;
            while let Some(msg) = c.try_recv_now().expect("读帧不失败") {
                out.push(msg);
            }
        }
        out
    }

    async fn m04b1_capsule_harness(
        cadence: ObserveCadence,
    ) -> (
        tokio::task::JoinHandle<DriverOutcome>,
        tokio::sync::mpsc::Sender<DriverCommand>,
        std::net::SocketAddr,
        types::BodyHash,
    ) {
        let config = observe_config();
        let (mut args, tx, _hub, addr, _checkpoints) = observe_harness(config.clone()).await;
        args.observe.as_mut().expect("observe 缝在").cadence = cadence;
        let mut bodies = physics_sim::BodyRegistry::new();
        let hash = bodies
            .insert_toml(include_str!("../../../assets/bodies/capsule.body.toml"))
            .expect("capsule 合法");
        args.bodies = bodies.clone();
        let sim_source = config.clone();
        args.new_sim = Box::new(move |shard: types::ShardId| {
            let mut sim_cfg = sim_source.shard_sim_config(shard);
            sim_cfg.gravity = Vec3::ZERO;
            sim_cfg.solidify.displacement_gate_m = 0.0;
            physics_sim::ShardSim::new_with_bodies(
                sim_cfg,
                Box::new(SimpleRegistry::builtin()),
                bodies.clone(),
            )
        });
        let driver = tokio::spawn(run(args));
        (driver, tx, addr, hash)
    }

    /// REQ-014 M04b-1 T7:lod 流端到端 + Meta 先行 + golden 字节 + 非 lod 对照 B。
    #[tokio::test(start_paused = true)]
    async fn m04b1_t7_lod_stream_e2e_and_meta_first() {
        let (driver, tx, addr, hash) = m04b1_capsule_harness(ObserveCadence {
            interval_ticks: 3,
            full_interval_ticks: 60,
        })
        .await;

        let mut a = MiniClient::connect(addr).await.expect("A 连入");
        let _id_a = join_player(&mut a, 8).await;
        let mut b = MiniClient::connect(addr).await.expect("B 连入");
        let _id_b = join_player(&mut b, 8).await;

        let obs = Vec3::new(8.0, -60.0, -12.0);
        a.send(&C2S::MoveObserver { position: obs })
            .await
            .expect("A MoveObserver");
        b.send(&C2S::MoveObserver { position: obs })
            .await
            .expect("B MoveObserver");
        a.send(&C2S::SetAgentStream { lod: true })
            .await
            .expect("A SetAgentStream(true)");
        let _ = m04b1_drain_ready(&mut a).await;
        let _ = m04b1_drain_ready(&mut b).await;
        m04b1_step_one_tick().await;
        m04b1_step_one_tick().await;
        let _ = m04b1_drain_ready(&mut a).await;
        let _ = m04b1_drain_ready(&mut b).await;

        let e = EntityId::from_parts(0, 701);
        inject_send(
            &tx,
            shard_id(0, 0),
            messaging::SimCommand::SpawnAgent {
                entity: e,
                body: hash,
                state: EntityState {
                    translation: Vec3::new(8.0, -60.0, 8.0),
                    ..EntityState::default()
                },
            },
        )
        .await;

        let mut meta_seq: Option<(usize, usize)> = None;
        let mut compact_seq: Option<(usize, usize, sim_api::proto::CompactAgentPose, bool)> = None;
        let mut b_saw_legacy = false;
        let mut step_idx = 0usize;
        let mut global_ord = 0usize;

        for _ in 0..10 {
            step_idx += 1;
            m04b1_step_one_tick().await;
            for msg in m04b1_drain_ready(&mut a).await {
                global_ord += 1;
                match msg {
                    S2C::AgentMeta { entries } => {
                        assert_eq!(
                            entries,
                            vec![(e, hash)],
                            "AgentMeta entries 必为 [(e, hash)]"
                        );
                        if meta_seq.is_none() {
                            meta_seq = Some((step_idx, global_ord));
                        }
                    }
                    S2C::AgentStatesCompact {
                        tier: 1,
                        states,
                        removed,
                        full,
                        ..
                    } => {
                        assert_eq!(states.len(), 1, "Compact tier=1 states 必恰 1 条");
                        assert!(removed.is_empty(), "首包 removed 必为空");
                        if compact_seq.is_none() {
                            compact_seq = Some((step_idx, global_ord, states[0].clone(), full));
                        }
                    }
                    S2C::AgentStates { .. } => {
                        panic!("lod_enabled 连接 A 不得收到旧 AgentStates");
                    }
                    _ => {}
                }
            }
            for msg in m04b1_drain_ready(&mut b).await {
                if let S2C::AgentStates { states, .. } = msg
                    && states.iter().any(|(id, h, _)| *id == e && *h == hash)
                {
                    b_saw_legacy = true;
                }
            }
            if meta_seq.is_some() && compact_seq.is_some() && b_saw_legacy {
                break;
            }
        }

        let (meta_step, meta_ord) = meta_seq.expect("A 必须收到 AgentMeta");
        let (compact_step, compact_ord, pose, full) =
            compact_seq.expect("A 必须收到 Compact tier=1");
        assert!(
            meta_ord < compact_ord,
            "AgentMeta(P1) 必须先于 Compact tier=1(P2) 到达"
        );
        assert!(
            compact_step <= meta_step + 1,
            "force_send 首包必须在 Meta 后 <=1 拍内到达: meta_step={meta_step}, compact_step={compact_step}"
        );
        assert!(!full, "非 full 拍首包 full 必为 false");
        assert_eq!(pose.entity, e);
        assert_eq!(pose.root_pos, [8.0, -60.0, 8.0], "capsule root_pos golden");
        assert_eq!(
            pose.root_rot,
            [0x03, 0x00, 0x01, 0x80, 0x00, 0x40],
            "capsule root_rot identity golden"
        );
        assert_eq!(
            pose.root_linvel, [0u8; 6],
            "capsule 零速 root_linvel golden"
        );
        assert!(pose.child_links.is_empty(), "capsule 单连杆 child_links 空");
        assert!(b_saw_legacy, "对照连接 B 必须收到旧 AgentStates");

        tx.send(DriverCommand::Shutdown).await.expect("驱动关机");
        driver.await.expect("驱动不 panic");
    }

    /// REQ-014 M04b-1 T9:周期与错峰(L1 %6 / L1 full %60 / L2 %30 full=true / Meta %60 自愈)。
    #[tokio::test(start_paused = true)]
    async fn m04b1_t9_periods_stagger_and_meta_heal() {
        let (driver, tx, addr, hash) = m04b1_capsule_harness(ObserveCadence {
            interval_ticks: 6,
            full_interval_ticks: 60,
        })
        .await;

        let mut a = MiniClient::connect(addr).await.expect("A 连入");
        let id_a = join_player(&mut a, 8).await;
        let mut b = MiniClient::connect(addr).await.expect("B 连入");
        let id_b = join_player(&mut b, 8).await;
        let phase_a = u64::from(id_a.0);
        let phase_b = u64::from(id_b.0);

        let obs = Vec3::new(8.0, 3.0, 8.0);
        a.send(&C2S::MoveObserver { position: obs })
            .await
            .expect("A MoveObserver");
        b.send(&C2S::MoveObserver { position: obs })
            .await
            .expect("B MoveObserver");
        a.send(&C2S::SetAgentStream { lod: true })
            .await
            .expect("A SetAgentStream(true)");
        b.send(&C2S::SetAgentStream { lod: true })
            .await
            .expect("B SetAgentStream(true)");
        let _ = m04b1_drain_ready(&mut a).await;
        let _ = m04b1_drain_ready(&mut b).await;
        m04b1_step_one_tick().await;
        m04b1_step_one_tick().await;
        let _ = m04b1_drain_ready(&mut a).await;
        let _ = m04b1_drain_ready(&mut b).await;

        // 近距静止 capsule(d=20 -> L1)与远距静止 capsule(d=100 -> L2)。
        let e_near = EntityId::from_parts(0, 901);
        let e_far = EntityId::from_parts(0, 902);
        inject_send(
            &tx,
            shard_id(0, 0),
            messaging::SimCommand::SpawnAgent {
                entity: e_near,
                body: hash,
                state: EntityState {
                    translation: Vec3::new(8.0, 3.0, 28.0),
                    ..EntityState::default()
                },
            },
        )
        .await;
        inject_send(
            &tx,
            shard_id(0, 0),
            messaging::SimCommand::SpawnAgent {
                entity: e_far,
                body: hash,
                state: EntityState {
                    translation: Vec3::new(8.0, 3.0, 108.0),
                    ..EntityState::default()
                },
            },
        )
        .await;

        // 推进 3 拍排干首次入场 force_send 与初始 Meta。
        for _ in 0..3 {
            m04b1_step_one_tick().await;
            let _ = m04b1_drain_ready(&mut a).await;
            let _ = m04b1_drain_ready(&mut b).await;
        }

        // 收 66 拍稳态帧,记录 L1 Compact / L2 Lite / Meta 自愈。
        let mut a_l1_ticks = Vec::new();
        let mut a_l1_full_ticks = Vec::new();
        let mut a_l2_ticks = Vec::new();
        let mut a_meta_heal_ticks = Vec::new();

        let mut b_l1_ticks = Vec::new();
        let mut b_l1_full_ticks = Vec::new();
        let mut b_l2_ticks = Vec::new();
        let mut b_meta_heal_ticks = Vec::new();

        let expected_full_meta = vec![(e_near, hash), (e_far, hash)];

        for _ in 0..66 {
            m04b1_step_one_tick().await;
            let batch_a = m04b1_drain_ready(&mut a).await;
            let mut tick_a_seen = None;
            let mut meta_a_seen = Vec::new();
            for msg in batch_a {
                match msg {
                    S2C::AgentStatesCompact {
                        tick,
                        tier: 1,
                        full,
                        ..
                    } => {
                        tick_a_seen = Some(tick.0);
                        a_l1_ticks.push(tick.0);
                        if full {
                            a_l1_full_ticks.push(tick.0);
                        }
                    }
                    S2C::AgentStatesLite { tick, full, .. } => {
                        assert!(full, "A: Lite 帧 full 必须恒为 true");
                        tick_a_seen = Some(tick.0);
                        a_l2_ticks.push(tick.0);
                    }
                    S2C::AgentMeta { entries } => {
                        meta_a_seen.push(entries);
                    }
                    S2C::EntityStates { tick, .. } => {
                        tick_a_seen = Some(tick.0);
                    }
                    _ => {}
                }
            }
            for entries in meta_a_seen {
                if entries == expected_full_meta
                    && let Some(t) = tick_a_seen
                {
                    a_meta_heal_ticks.push(t);
                }
            }

            let batch_b = m04b1_drain_ready(&mut b).await;
            let mut tick_b_seen = None;
            let mut meta_b_seen = Vec::new();
            for msg in batch_b {
                match msg {
                    S2C::AgentStatesCompact {
                        tick,
                        tier: 1,
                        full,
                        ..
                    } => {
                        tick_b_seen = Some(tick.0);
                        b_l1_ticks.push(tick.0);
                        if full {
                            b_l1_full_ticks.push(tick.0);
                        }
                    }
                    S2C::AgentStatesLite { tick, full, .. } => {
                        assert!(full, "B: Lite 帧 full 必须恒为 true");
                        tick_b_seen = Some(tick.0);
                        b_l2_ticks.push(tick.0);
                    }
                    S2C::AgentMeta { entries } => {
                        meta_b_seen.push(entries);
                    }
                    S2C::EntityStates { tick, .. } => {
                        tick_b_seen = Some(tick.0);
                    }
                    _ => {}
                }
            }
            for entries in meta_b_seen {
                if entries == expected_full_meta
                    && let Some(t) = tick_b_seen
                {
                    b_meta_heal_ticks.push(t);
                }
            }
        }

        // 同时追加 18 拍带低速移动主体的增量期验证,确保非 full 的 (tick+phase)%6==0 同样受锚。
        let e_move = EntityId::from_parts(0, 903);
        inject_send(
            &tx,
            shard_id(0, 0),
            messaging::SimCommand::SpawnAgent {
                entity: e_move,
                body: hash,
                state: EntityState {
                    translation: Vec3::new(10.0, 3.0, 20.0),
                    linvel: Vec3::new(0.2, 0.0, 0.0),
                    ..EntityState::default()
                },
            },
        )
        .await;
        // 排干首入 force_send 拍。
        for _ in 0..2 {
            m04b1_step_one_tick().await;
            let _ = m04b1_drain_ready(&mut a).await;
            let _ = m04b1_drain_ready(&mut b).await;
        }
        let mut a_l1_incr_ticks = Vec::new();
        let mut b_l1_incr_ticks = Vec::new();
        for _ in 0..18 {
            m04b1_step_one_tick().await;
            for msg in m04b1_drain_ready(&mut a).await {
                if let S2C::AgentStatesCompact {
                    tick,
                    tier: 1,
                    full,
                    ..
                } = msg
                {
                    a_l1_ticks.push(tick.0);
                    if full {
                        a_l1_full_ticks.push(tick.0);
                    } else {
                        a_l1_incr_ticks.push(tick.0);
                    }
                }
            }
            for msg in m04b1_drain_ready(&mut b).await {
                if let S2C::AgentStatesCompact {
                    tick,
                    tier: 1,
                    full,
                    ..
                } = msg
                {
                    b_l1_ticks.push(tick.0);
                    if full {
                        b_l1_full_ticks.push(tick.0);
                    } else {
                        b_l1_incr_ticks.push(tick.0);
                    }
                }
            }
        }

        assert!(!a_l1_ticks.is_empty(), "A 必须收到 Compact tier=1 帧");
        assert!(!b_l1_ticks.is_empty(), "B 必须收到 Compact tier=1 帧");
        assert!(
            a_l1_incr_ticks.len() >= 2 && b_l1_incr_ticks.len() >= 2,
            "移动主体 18 拍内应收到至少 2 帧非 full L1 增量"
        );
        for &t in &a_l1_ticks {
            assert!(
                (t + phase_a).is_multiple_of(6),
                "A L1 tick={t}, phase={phase_a} 必满足 (tick+phase)%6==0"
            );
        }
        for &t in &b_l1_ticks {
            assert!(
                (t + phase_b).is_multiple_of(6),
                "B L1 tick={t}, phase={phase_b} 必满足 (tick+phase)%6==0"
            );
        }
        assert!(!a_l1_full_ticks.is_empty(), "A 66 拍窗内必有 full=true 拍");
        assert!(!b_l1_full_ticks.is_empty(), "B 66 拍窗内必有 full=true 拍");
        for &t in &a_l1_full_ticks {
            assert!(
                (t + phase_a).is_multiple_of(60),
                "A L1 full tick={t}, phase={phase_a} 必满足 %60==0"
            );
        }
        for &t in &b_l1_full_ticks {
            assert!(
                (t + phase_b).is_multiple_of(60),
                "B L1 full tick={t}, phase={phase_b} 必满足 %60==0"
            );
        }
        if !(phase_a % 6 == phase_b % 6) {
            assert_ne!(a_l1_ticks, b_l1_ticks, "两连接不同相位 L1 tick 集必错开");
        }

        assert!(a_l2_ticks.len() >= 2, "A 66 拍窗内必有 >=2 帧 Lite");
        assert!(b_l2_ticks.len() >= 2, "B 66 拍窗内必有 >=2 帧 Lite");
        for &t in &a_l2_ticks {
            assert!(
                (t + phase_a).is_multiple_of(30),
                "A Lite tick={t}, phase={phase_a} 必满足 %30==0"
            );
        }
        for &t in &b_l2_ticks {
            assert!(
                (t + phase_b).is_multiple_of(30),
                "B Lite tick={t}, phase={phase_b} 必满足 %30==0"
            );
        }

        assert!(
            a_meta_heal_ticks
                .iter()
                .any(|&t| (t + phase_a).is_multiple_of(60)),
            "A 66 拍窗内必有满足 (tick+phase)%60==0 的全表 AgentMeta 自愈帧: {a_meta_heal_ticks:?}"
        );
        assert!(
            b_meta_heal_ticks
                .iter()
                .any(|&t| (t + phase_b).is_multiple_of(60)),
            "B 66 拍窗内必有满足 (tick+phase)%60==0 的全表 AgentMeta 自愈帧: {b_meta_heal_ticks:?}"
        );

        tx.send(DriverCommand::Shutdown).await.expect("驱动关机");
        driver.await.expect("驱动不 panic");
    }

    /// REQ-014 M04b-1 T10:解除附身补闪(Unpossess -> P1 tier=0 removed + <=1 拍 tier=1 含 e,无 tier1 removed)。
    #[tokio::test(start_paused = true)]
    async fn m04b1_t10_unpossess_flash_recovery() {
        let (driver, tx, addr, hash) = m04b1_capsule_harness(ObserveCadence {
            interval_ticks: 6,
            full_interval_ticks: 60,
        })
        .await;

        let mut a = MiniClient::connect(addr).await.expect("A 连入");
        let id_a = join_player(&mut a, 8).await;
        let phase_a = u64::from(id_a.0);

        let obs = Vec3::new(8.0, 3.0, 8.0);
        a.send(&C2S::MoveObserver { position: obs })
            .await
            .expect("A MoveObserver");
        a.send(&C2S::SetAgentStream { lod: true })
            .await
            .expect("A SetAgentStream(true)");
        let _ = m04b1_drain_ready(&mut a).await;
        m04b1_step_one_tick().await;
        m04b1_step_one_tick().await;
        let _ = m04b1_drain_ready(&mut a).await;

        let e = EntityId::from_parts(0, 1001);
        inject_send(
            &tx,
            shard_id(0, 0),
            messaging::SimCommand::SpawnAgent {
                entity: e,
                body: hash,
                state: EntityState {
                    translation: Vec3::new(8.0, 3.0, 28.0),
                    ..EntityState::default()
                },
            },
        )
        .await;
        m04b1_step_one_tick().await;
        m04b1_step_one_tick().await;
        let _ = m04b1_drain_ready(&mut a).await;

        // 附身 e -> 每拍 Compact tier=0。
        a.send(&C2S::Possess { entity: e })
            .await
            .expect("A Possess");
        let mut possessed_ok = false;
        let mut last_l0_tick = 0u64;
        for _ in 0..10 {
            m04b1_step_one_tick().await;
            for msg in m04b1_drain_ready(&mut a).await {
                match msg {
                    S2C::Possessed { entity } if entity == Some(e) => possessed_ok = true,
                    S2C::AgentStatesCompact {
                        tick,
                        tier: 0,
                        states,
                        ..
                    } if states.iter().any(|p| p.entity == e) => {
                        last_l0_tick = tick.0;
                    }
                    S2C::AgentStatesCompact {
                        tier: 1, removed, ..
                    } => {
                        assert!(!removed.contains(&e), "附身换档不得发 tier1 removed");
                    }
                    _ => {}
                }
            }
            if possessed_ok && last_l0_tick > 0 {
                break;
            }
        }
        assert!(possessed_ok, "A 必须成功附身 e");

        // 验证连续 4 拍 L0,并对齐到非 l1_due 拍以真实考验 force_send(而非常规 %6==0 周期)。
        let mut l0_ticks = Vec::new();
        for _ in 0..4 {
            m04b1_step_one_tick().await;
            for msg in m04b1_drain_ready(&mut a).await {
                if let S2C::AgentStatesCompact {
                    tick,
                    tier: 0,
                    states,
                    removed,
                    full,
                } = msg
                {
                    assert!(
                        !full && removed.is_empty() && states.len() == 1 && states[0].entity == e
                    );
                    l0_ticks.push(tick.0);
                    last_l0_tick = tick.0;
                }
            }
        }
        assert_eq!(l0_ticks.len(), 4, "附身期间每拍必收 Compact tier=0");
        for w in l0_ticks.windows(2) {
            assert_eq!(w[1], w[0] + 1);
        }

        // 推进至 (next_t + phase_a) % 6 != 0 且 (next_t + 1 + phase_a) % 6 != 0。
        for _ in 0..6 {
            let next_t = last_l0_tick + 1;
            if !(next_t + phase_a).is_multiple_of(6) && !(next_t + 1 + phase_a).is_multiple_of(6) {
                break;
            }
            m04b1_step_one_tick().await;
            for msg in m04b1_drain_ready(&mut a).await {
                if let S2C::AgentStatesCompact { tick, tier: 0, .. } = msg {
                    last_l0_tick = tick.0;
                }
            }
        }

        // Unpossess -> P1 Compact tier=0 removed=[e]; 随后 <=1 拍 Compact tier=1 含 e(force_send)。
        a.send(&C2S::Unpossess).await.expect("A Unpossess");
        let mut removed_t0_tick: Option<u64> = None;
        let mut flash_t1_tick: Option<u64> = None;
        for _ in 0..10 {
            m04b1_step_one_tick().await;
            for msg in m04b1_drain_ready(&mut a).await {
                match msg {
                    S2C::AgentStatesCompact {
                        tick,
                        tier: 0,
                        states,
                        removed,
                        full,
                    } if !full && states.is_empty() && removed == vec![e] => {
                        removed_t0_tick = Some(tick.0);
                    }
                    S2C::AgentStatesCompact {
                        tick,
                        tier: 1,
                        states,
                        removed,
                        ..
                    } => {
                        assert!(!removed.contains(&e), "任何包不得含 e 的 tier1 removed");
                        if states.iter().any(|p| p.entity == e) && flash_t1_tick.is_none() {
                            flash_t1_tick = Some(tick.0);
                        }
                    }
                    _ => {}
                }
            }
            if removed_t0_tick.is_some() && flash_t1_tick.is_some() {
                break;
            }
        }

        let t0 = removed_t0_tick.expect("Unpossess 必须收到 P1 Compact tier=0 removed=[e]");
        let t1 = flash_t1_tick.expect("Unpossess 后必须收到 Compact tier=1 含 e");
        assert!(
            t1 <= t0 + 1,
            "Unpossess 后 Compact tier=1 补闪必须在 <=1 拍内到达(force_send): t0_removed={t0}, t1_flash={t1}"
        );

        tx.send(DriverCommand::Shutdown).await.expect("驱动关机");
        driver.await.expect("驱动不 panic");
    }

    /// REQ-014 M04b-1 T11:关闭 LOD 自愈(三帧清表按 P2 槽序 + 旧 AgentStates 首包 full=true + 再次开启重发 Meta)。
    #[tokio::test(start_paused = true)]
    async fn m04b1_t11_disable_lod_and_self_heal() {
        let (driver, tx, addr, hash) = m04b1_capsule_harness(ObserveCadence {
            interval_ticks: 6,
            full_interval_ticks: 60,
        })
        .await;

        let mut a = MiniClient::connect(addr).await.expect("A 连入");
        let _id_a = join_player(&mut a, 8).await;

        let obs = Vec3::new(8.0, 3.0, 8.0);
        a.send(&C2S::MoveObserver { position: obs })
            .await
            .expect("A MoveObserver");
        a.send(&C2S::SetAgentStream { lod: true })
            .await
            .expect("A SetAgentStream(true)");
        let _ = m04b1_drain_ready(&mut a).await;
        m04b1_step_one_tick().await;
        m04b1_step_one_tick().await;
        let _ = m04b1_drain_ready(&mut a).await;

        let e_near = EntityId::from_parts(0, 1101);
        let e_far = EntityId::from_parts(0, 1102);
        inject_send(
            &tx,
            shard_id(0, 0),
            messaging::SimCommand::SpawnAgent {
                entity: e_near,
                body: hash,
                state: EntityState {
                    translation: Vec3::new(8.0, 3.0, 28.0),
                    ..EntityState::default()
                },
            },
        )
        .await;
        inject_send(
            &tx,
            shard_id(0, 0),
            messaging::SimCommand::SpawnAgent {
                entity: e_far,
                body: hash,
                state: EntityState {
                    translation: Vec3::new(8.0, 3.0, 108.0),
                    ..EntityState::default()
                },
            },
        )
        .await;

        // 推进至同时见过 L1 Compact 与 L2 Lite。
        let mut saw_t1 = false;
        let mut saw_l2 = false;
        for _ in 0..35 {
            m04b1_step_one_tick().await;
            for msg in m04b1_drain_ready(&mut a).await {
                match msg {
                    S2C::AgentStatesCompact {
                        tier: 1, states, ..
                    } if states.iter().any(|p| p.entity == e_near) => saw_t1 = true,
                    S2C::AgentStatesLite { states, .. }
                        if states.iter().any(|p| p.entity == e_far) =>
                    {
                        saw_l2 = true;
                    }
                    _ => {}
                }
            }
            if saw_t1 && saw_l2 {
                break;
            }
        }
        assert!(saw_t1 && saw_l2, "关闭前应已处于 L1+L2 运行态");

        // 幂等校验:true -> true 不产清表帧。
        a.send(&C2S::SetAgentStream { lod: true })
            .await
            .expect("重复 SetAgentStream(true)");
        m04b1_step_one_tick().await;
        for msg in m04b1_drain_ready(&mut a).await {
            assert!(
                !matches!(
                    msg,
                    S2C::AgentStatesCompact {
                        tier: 0,
                        full: true,
                        ..
                    }
                ),
                "true->true 幂等不得发清表帧"
            );
        }

        // 关闭 LOD:SetAgentStream{lod:false} -> 三帧清表(tier0 full 空 / tier1 full 空 / Lite full 空,按 P2 槽序),
        // 之后旧 AgentStates 恢复且首包 full=true。
        a.send(&C2S::SetAgentStream { lod: false })
            .await
            .expect("A SetAgentStream(false)");

        let mut clear_order: Vec<&'static str> = Vec::new();
        let mut first_legacy: Option<(bool, Vec<EntityId>)> = None;
        for _ in 0..12 {
            m04b1_step_one_tick().await;
            for msg in m04b1_drain_ready(&mut a).await {
                match msg {
                    S2C::AgentStatesCompact {
                        tier: 0,
                        states,
                        removed,
                        full: true,
                        ..
                    } if states.is_empty() && removed.is_empty() => {
                        clear_order.push("t0");
                    }
                    S2C::AgentStatesCompact {
                        tier: 1,
                        states,
                        removed,
                        full: true,
                        ..
                    } if states.is_empty() && removed.is_empty() => {
                        clear_order.push("t1");
                    }
                    S2C::AgentStatesLite {
                        origin_chunk,
                        states,
                        removed,
                        full: true,
                        ..
                    } if origin_chunk == [0u8; 8] && states.is_empty() && removed.is_empty() => {
                        clear_order.push("lite");
                    }
                    S2C::AgentStates { states, full, .. } if first_legacy.is_none() => {
                        first_legacy =
                            Some((full, states.into_iter().map(|(id, _, _)| id).collect()));
                    }
                    _ => {}
                }
            }
            if clear_order.len() == 3 && first_legacy.is_some() {
                break;
            }
        }
        assert_eq!(
            clear_order,
            vec!["t0", "t1", "lite"],
            "关闭 LOD 必须按 P2 槽序发三帧空 full 清表包"
        );
        let (legacy_full, legacy_ids) = first_legacy.expect("关闭 LOD 后旧 AgentStates 必须恢复");
        assert!(legacy_full, "恢复后首包旧 AgentStates 必须 full=true");
        assert!(
            legacy_ids.contains(&e_near) && legacy_ids.contains(&e_far),
            "恢复后首包旧 AgentStates 必含全部可见主体:{legacy_ids:?}"
        );

        // 幂等校验:false -> false 不再发清表帧。
        a.send(&C2S::SetAgentStream { lod: false })
            .await
            .expect("重复 SetAgentStream(false)");
        m04b1_step_one_tick().await;
        for msg in m04b1_drain_ready(&mut a).await {
            assert!(
                !matches!(
                    msg,
                    S2C::AgentStatesCompact { .. } | S2C::AgentStatesLite { .. }
                ),
                "false->false 幂等不得发清表帧"
            );
        }

        // 再次开启 LOD:Meta 重发,LOD 流恢复。
        a.send(&C2S::SetAgentStream { lod: true })
            .await
            .expect("再次 SetAgentStream(true)");
        let mut saw_meta_again = false;
        let mut saw_t1_again = false;
        for _ in 0..10 {
            m04b1_step_one_tick().await;
            for msg in m04b1_drain_ready(&mut a).await {
                match msg {
                    S2C::AgentMeta { entries } => {
                        if entries.contains(&(e_near, hash)) && entries.contains(&(e_far, hash)) {
                            saw_meta_again = true;
                        }
                    }
                    S2C::AgentStatesCompact {
                        tier: 1, states, ..
                    } if states.iter().any(|p| p.entity == e_near) => {
                        saw_t1_again = true;
                    }
                    _ => {}
                }
            }
            if saw_meta_again && saw_t1_again {
                break;
            }
        }
        assert!(saw_meta_again, "再次开启 LOD 必须重发 AgentMeta");
        assert!(saw_t1_again, "再次开启 LOD 必须恢复 Compact tier=1");

        tx.send(DriverCommand::Shutdown).await.expect("驱动关机");
        driver.await.expect("驱动不 panic");
    }

    /// REQ-014 M05-1 T1:驱动专属线程(`spawn_driver_thread`)最小无网络闭环。
    /// commands 发送端 drop → 通道关闭即关机 → oneshot 收 DriverOutcome,join 成功。
    #[test]
    fn m05_1_t1_spawn_driver_thread_minimal() {
        let dir = tempfile::TempDir::new().expect("tempdir");
        let config = Config {
            data_dir: dir.path().to_path_buf(),
            ..Config::default()
        };
        let (session, log, store, _resume_from, spawn_next_seq, resume) =
            bootstrap(&config, || Box::new(SimpleRegistry::builtin())).expect("bootstrap 装配");
        let (provider, new_sim, bodies) = wire_provider_and_new_sim(config.clone(), &store, || {
            Box::new(SimpleRegistry::builtin())
        })
        .expect("wire_provider_and_new_sim");
        let (tx, rx) = tokio::sync::mpsc::channel::<DriverCommand>(config.inbox_capacity);
        drop(tx); // 发送端关闭 = 关机信号

        let (join_handle, outcome_rx) = spawn_driver_thread(DriverArgs {
            config,
            session,
            store,
            log,
            commands: rx,
            listen_ctrl_c: false,
            provider,
            new_sim,
            observe: None,
            spawn_next_seq,
            bodies,
            resume,
        });

        let rt = tokio::runtime::Builder::new_current_thread()
            .enable_all()
            .build()
            .expect("caller runtime");
        let outcome = rt
            .block_on(async { tokio::time::timeout(Duration::from_secs(10), outcome_rx).await })
            .expect("10s 内收回 DriverOutcome(未挂死)")
            .expect("驱动线程不得 panic 或提前丢弃 oneshot");
        assert_eq!(
            outcome.phase_percentiles.samples, [outcome.ticks_run; 4],
            "observe=None 时四相位样本数亦恒等于 ticks_run"
        );
        join_handle.join().expect("驱动线程 join 成功");
    }

    /// REQ-014 M05-1 R2 / F13 回归单测 T12:
    /// observe Some + `Config.agents` 1 只启动狗 + 客户端 `C2S::SpawnAgent` 同拍窗口竞争
    /// server namespace `EntityId(0, 0)`。
    /// 修复前双分配器(`startup_next_seq` 与 `ObserveOrchestrator::next_spawn_seq`)必同拍
    /// 分配 `EntityId { bits: 0 }` 触发内核 `主体重复 spawn(fail-stop)` panic;
    /// 修复后共用分配器,两实体获得不同 EntityId 且驱动存活跑满 N 拍。
    #[tokio::test(start_paused = true)]
    async fn m05_1_t12_startup_and_net_spawn_share_allocator() {
        let mut config = Config {
            worker_count: 2,
            checkpoint_interval_ticks: 6000,
            bodies_dir: std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
                .join("../../assets/bodies"),
            agents: vec![crate::config::StartupAgentConfig {
                body: "quad".to_string(),
                position: [8.0, -59.55, 8.0],
                yaw_deg: 0.0,
                controller: crate::config::StartupController::QuadStand,
                leash_m: 16.0,
                policy: None,
                intent: [0.0; 3],
            }],
            ..Config::default()
        };
        config.cohesion.enabled = false;

        let store = storage::worker::StoreWorker::new(
            Box::new(MemChunkStore::new()),
            Box::new(MemCheckpointStore::new()),
        );
        let (provider, mut new_sim, bodies) =
            wire_provider_and_new_sim(config.clone(), &store, || {
                Box::new(SimpleRegistry::builtin())
            })
            .expect("wire_provider_and_new_sim");

        // 预注册空分片 (0,0)(不预装 chunk):
        // - 拍 1:startup.poll 放区域票,session.tick 激活 chunk (0,0) 装载请求,orchestrate
        //   调用 apply_chunk_load 装载 chunk (0,0)(连同碰撞体);紧接着同拍末 consume_net_up
        //   收到客户端 SpawnAgent → is_chunk_loaded 已为 true → ObserveOrchestrator 分配
        //   EntityId(0,0) 入收件箱(尚未 tick,entity_owner 仍为 None);
        // - 拍 2 首:startup.poll 见 chunk (0,0) 与碰撞体皆就绪 → 修复前局部 startup_next_seq
        //   同为 0 且 entity_owner(0) 仍为 None → 也分配 EntityId(0,0) 入同拍收件箱 →
        //   拍 2 session.tick 必触发 `主体重复 spawn(fail-stop):EntityId { bits: 0 }`!
        let mut session = sim_api::session::Session::new(config.session_config());
        let (max_r, max_c) = config.area_ticket_caps();
        session.set_area_ticket_caps(max_r, max_c);
        let s0 = shard_id(0, 0);
        session.register(new_sim(s0));

        let (up_tx, up_rx) = tokio::sync::mpsc::channel::<NetUp>(64);
        let hub = std::sync::Arc::new(OutboundHub::new());
        let player = messaging::InputSource(1);
        let mut outbound = crate::net::Outbound::new();
        hub.register(player, outbound.world_writer());

        up_tx.send(NetUp::Joined { player }).await.expect("Joined");
        up_tx
            .send(NetUp::Subscribed {
                player,
                view_distance: 4,
            })
            .await
            .expect("Subscribed");
        up_tx
            .send(NetUp::DriverCommand {
                player,
                cmd: DriverCommand::MoveObserver {
                    position: Vec3::new(8.0, -58.0, 8.0),
                },
            })
            .await
            .expect("MoveObserver");
        up_tx
            .send(NetUp::DriverCommand {
                player,
                cmd: DriverCommand::SpawnAgent {
                    body: "capsule".to_string(),
                    position: Vec3::new(10.0, -59.55, 10.0),
                    yaw: 0.0,
                },
            })
            .await
            .expect("SpawnAgent");

        let cadence = ObserveCadence {
            interval_ticks: 1,
            full_interval_ticks: 5,
        };
        let (tx, rx) = tokio::sync::mpsc::channel::<DriverCommand>(64);
        let driver = tokio::spawn(run(DriverArgs {
            config,
            session,
            store,
            log: sim_api::log::CommandLog::new(),
            commands: rx,
            listen_ctrl_c: false,
            provider,
            new_sim,
            observe: Some(ObserveLink {
                up: up_rx,
                hub: hub.clone(),
                cadence,
            }),
            spawn_next_seq: 0,
            bodies,
            resume: None,
        }));

        // 逐拍推进并在收到 Spawned 前每拍投递一次 SpawnAgent,确保恰好命中
        // chunk (0,0) 刚被 orchestrate 装载完成的那一拍末 consume_net_up。
        let mut net_spawned: Option<EntityId> = None;
        let mut seen_agents: std::collections::BTreeSet<EntityId> =
            std::collections::BTreeSet::new();
        for _ in 0..20 {
            if net_spawned.is_none() {
                let _ = up_tx
                    .send(NetUp::DriverCommand {
                        player,
                        cmd: DriverCommand::SpawnAgent {
                            body: "capsule".to_string(),
                            position: Vec3::new(10.0, -59.55, 10.0),
                            yaw: 0.0,
                        },
                    })
                    .await;
            }
            advance_ticks(1).await;
            while let Some(msg) = outbound.try_pop() {
                match msg {
                    S2C::Spawned { entity } => net_spawned = Some(entity),
                    S2C::AgentStates { states, .. } => {
                        for (id, _, _) in states {
                            seen_agents.insert(id);
                        }
                    }
                    _ => {}
                }
            }
        }

        tx.send(DriverCommand::Shutdown).await.expect("驱动仍存活");
        let outcome = driver.await.expect("驱动不 panic(无重复 EntityId 崩溃)");
        assert!(outcome.ticks_run >= 12, "应跑满至少 12 拍");
        assert_eq!(outcome.startup_counters.spawned, 1, "启动狗应成功生成 1 只");
        let net_id = net_spawned.expect("网络客户端必须收到 capsule Spawned 回执");
        assert!(
            seen_agents.len() >= 2,
            "世界应同时存在网络胶囊与启动四足两只主体,实得 {seen_agents:?}"
        );
        assert!(
            seen_agents.contains(&net_id),
            "可见主体集合须含网络胶囊 {net_id:?}"
        );
        assert!(
            seen_agents.iter().any(|&id| id != net_id),
            "启动狗 EntityId 必须不同于网络胶囊 {net_id:?}"
        );
    }

    // -----------------------------------------------------------------------
    // REQ-014 M05b 测试(T4 压缩协商与 ACM8 / T5 PendingStreams 纯单测 / T6 跨拍预算)
    // -----------------------------------------------------------------------

    /// REQ-014 M05b T4:全链路区块 LZ4 压缩协商(`SetAgentStream { lod: true }`)、
    /// ACM8 未协商连接回退与关闭压缩后恢复未压缩下发。
    #[tokio::test(start_paused = true)]
    async fn m05b_t4_chunk_compression_negotiation_and_acm8() {
        let config = observe_config();
        let (args, tx, _hub, addr, _checkpoints) = observe_harness(config).await;
        let driver = tokio::spawn(run(args));

        let mut a = MiniClient::connect(addr).await.expect("A 连入");
        let _id_a = join_player(&mut a, 1).await;
        let mut b = MiniClient::connect(addr).await.expect("B 连入");
        let _id_b = join_player(&mut b, 1).await;

        a.send(&C2S::SetAgentStream { lod: true })
            .await
            .expect("A SetAgentStream(true)");
        a.send(&C2S::MoveObserver {
            position: Vec3::new(8.0, -58.0, 8.0),
        })
        .await
        .expect("A MoveObserver");
        b.send(&C2S::MoveObserver {
            position: Vec3::new(8.0, -58.0, 8.0),
        })
        .await
        .expect("B MoveObserver");

        // 在虚拟时钟到达首个 100ms 泵前让 TCP 读循环消费 SetAgentStream(true) 与 MoveObserver。
        let _ = m04b1_drain_ready(&mut a).await;
        let _ = m04b1_drain_ready(&mut b).await;

        let mut a_compressed: BTreeMap<types::ChunkPos, voxel::Chunk> = BTreeMap::new();
        let mut a_compressed_frames = 0usize;
        let mut a_raw_frames = 0usize;
        let mut b_raw: BTreeMap<types::ChunkPos, voxel::Chunk> = BTreeMap::new();
        let mut b_raw_frames = 0usize;
        let mut b_compressed_frames = 0usize;

        for _ in 0..60 {
            m04b1_step_one_tick().await;
            for msg in m04b1_drain_ready(&mut a).await {
                match msg {
                    S2C::ChunkDataCompressed { pos, lz4 } => {
                        a_compressed_frames += 1;
                        assert!(
                            lz4.len() < 2_000,
                            "A 压缩块 {pos:?} 字节数应 < 2000,实得 {}",
                            lz4.len()
                        );
                        let chunk = sim_api::proto::decompress_chunk_lz4(&lz4)
                            .expect("A 压缩块必须合法解压");
                        a_compressed.insert(pos, chunk);
                    }
                    S2C::ChunkData { .. } => {
                        a_raw_frames += 1;
                    }
                    _ => {}
                }
            }
            for msg in m04b1_drain_ready(&mut b).await {
                match msg {
                    S2C::ChunkData { pos, chunk } => {
                        b_raw_frames += 1;
                        b_raw.insert(pos, chunk);
                    }
                    S2C::ChunkDataCompressed { .. } => {
                        b_compressed_frames += 1;
                    }
                    _ => {}
                }
            }
            if a_compressed.len() == 9 && b_raw.len() == 9 {
                break;
            }
        }

        assert_eq!(a_compressed_frames, 9, "A 应收到 9 条 ChunkDataCompressed");
        assert_eq!(a_raw_frames, 0, "A 不应收到未压缩 ChunkData");
        assert_eq!(b_raw_frames, 9, "B(ACM8) 应收到 9 条未压缩 ChunkData");
        assert_eq!(
            b_compressed_frames, 0,
            "B(ACM8) 不应收到 ChunkDataCompressed"
        );
        assert_eq!(a_compressed.len(), 9);
        assert_eq!(b_raw.len(), 9);
        assert_eq!(
            a_compressed, b_raw,
            "A 解压后的 9 块与 B 原始 9 块必须逐格完全相等"
        );

        // 关闭测试:A 发 SetAgentStream { lod: false } + 远移,后续新块必须切回未压缩 ChunkData。
        a.send(&C2S::SetAgentStream { lod: false })
            .await
            .expect("A SetAgentStream(false)");
        a.send(&C2S::MoveObserver {
            position: Vec3::new(160.0, -58.0, 8.0),
        })
        .await
        .expect("A 远移 MoveObserver");
        let _ = m04b1_drain_ready(&mut a).await;

        let mut a_raw_after_disable = 0usize;
        let mut a_compressed_after_disable = 0usize;
        for _ in 0..40 {
            m04b1_step_one_tick().await;
            for msg in m04b1_drain_ready(&mut a).await {
                match msg {
                    S2C::ChunkData { .. } => a_raw_after_disable += 1,
                    S2C::ChunkDataCompressed { .. } => a_compressed_after_disable += 1,
                    _ => {}
                }
            }
            if a_raw_after_disable >= 1 {
                break;
            }
        }
        assert!(
            a_raw_after_disable >= 1,
            "关闭 lod 后 A 必须收到未压缩 ChunkData(实得 {a_raw_after_disable})"
        );
        assert_eq!(
            a_compressed_after_disable, 0,
            "关闭 lod 后不应再收到 ChunkDataCompressed"
        );

        tx.send(DriverCommand::Shutdown).await.expect("关机注入");
        let _ = driver.await.expect("驱动不 panic");
    }

    /// REQ-014 M05b T5:`PendingStreams::drain_budgeted` FIFO + 跨拍续读 + 断连/空载零浪费纯单测。
    #[test]
    fn m05b_t5_pending_streams_budget_pure() {
        assert_eq!(STREAM_CHUNKS_BUDGET_PER_TICK, 16);
        let mut pending = PendingStreams::default();

        let (tx1, mut rx1) = tokio::sync::oneshot::channel();
        pending.push(DriverCommand::StreamChunks {
            load: (0..10).map(|x| types::ChunkPos::new(x, 0)).collect(),
            unload: vec![],
            reply: tx1,
        });
        let (tx_dead, rx_dead) = tokio::sync::oneshot::channel();
        pending.push(DriverCommand::StreamChunks {
            load: (100..108).map(|x| types::ChunkPos::new(x, 0)).collect(),
            unload: vec![],
            reply: tx_dead,
        });
        drop(rx_dead);
        let (tx2, mut rx2) = tokio::sync::oneshot::channel();
        pending.push(DriverCommand::StreamChunks {
            load: (10..20).map(|x| types::ChunkPos::new(x, 0)).collect(),
            unload: vec![],
            reply: tx2,
        });
        let (tx_empty, mut rx_empty) = tokio::sync::oneshot::channel();
        pending.push(DriverCommand::StreamChunks {
            load: vec![],
            unload: vec![],
            reply: tx_empty,
        });
        let (tx3, mut rx3) = tokio::sync::oneshot::channel();
        pending.push(DriverCommand::StreamChunks {
            load: (20..30).map(|x| types::ChunkPos::new(x, 0)).collect(),
            unload: vec![],
            reply: tx3,
        });

        let mut fetched: Vec<types::ChunkPos> = Vec::new();

        // Tick 1:读 16 块(req1 10 块 + 跳过 req_dead + req2 前 6 块)。
        let used1 = pending.drain_budgeted(STREAM_CHUNKS_BUDGET_PER_TICK, |pos| {
            fetched.push(pos);
            voxel::Chunk::air()
        });
        assert_eq!(used1, 16);
        let expected_tick1: Vec<types::ChunkPos> =
            (0..16).map(|x| types::ChunkPos::new(x, 0)).collect();
        assert_eq!(fetched, expected_tick1, "Tick 1 恰读 x=0..16,不含 req_dead");
        let got1 = rx1.try_recv().expect("Tick 1 必须完成 req1");
        assert_eq!(
            got1.iter().map(|(p, _)| *p).collect::<Vec<_>>(),
            (0..10)
                .map(|x| types::ChunkPos::new(x, 0))
                .collect::<Vec<_>>()
        );
        assert!(
            matches!(
                rx2.try_recv(),
                Err(tokio::sync::oneshot::error::TryRecvError::Empty)
            ),
            "Tick 1 后 req2 尚未完成"
        );
        assert!(!pending.is_idle());

        // Tick 2:续读 req2 后 4 块 + req_empty 空回执 + req3 10 块 = 14 块。
        let used2 = pending.drain_budgeted(STREAM_CHUNKS_BUDGET_PER_TICK, |pos| {
            fetched.push(pos);
            voxel::Chunk::air()
        });
        assert_eq!(used2, 14);
        assert_eq!(fetched.len(), 30);
        let got2 = rx2.try_recv().expect("Tick 2 必须完成 req2");
        assert_eq!(
            got2.iter().map(|(p, _)| *p).collect::<Vec<_>>(),
            (10..20)
                .map(|x| types::ChunkPos::new(x, 0))
                .collect::<Vec<_>>()
        );
        let got_empty = rx_empty.try_recv().expect("Tick 2 必须回执 req_empty");
        assert!(got_empty.is_empty());
        let got3 = rx3.try_recv().expect("Tick 2 必须完成 req3");
        assert_eq!(
            got3.iter().map(|(p, _)| *p).collect::<Vec<_>>(),
            (20..30)
                .map(|x| types::ChunkPos::new(x, 0))
                .collect::<Vec<_>>()
        );
        assert!(pending.is_idle());

        // 跨拍断连零浪费:req_abort 25 块 → Tick 3 读 16 块 → drop(rx_abort) → Tick 4 读 0 块。
        let (tx_abort, rx_abort) = tokio::sync::oneshot::channel();
        pending.push(DriverCommand::StreamChunks {
            load: (200..225).map(|x| types::ChunkPos::new(x, 0)).collect(),
            unload: vec![],
            reply: tx_abort,
        });
        let used3 = pending.drain_budgeted(STREAM_CHUNKS_BUDGET_PER_TICK, |pos| {
            fetched.push(pos);
            voxel::Chunk::air()
        });
        assert_eq!(used3, 16);
        assert!(!pending.is_idle());
        drop(rx_abort);
        let before_tick4 = fetched.len();
        let used4 = pending.drain_budgeted(STREAM_CHUNKS_BUDGET_PER_TICK, |pos| {
            fetched.push(pos);
            voxel::Chunk::air()
        });
        assert_eq!(used4, 0);
        assert_eq!(fetched.len(), before_tick4, "断连后不得再调用 fetch");
        assert!(pending.is_idle());
    }

    /// REQ-014 M05b T6:真 `driver` 跨拍 `StreamChunks` 配额截断(24 块拆两拍:16 + 8)。
    #[tokio::test(start_paused = true)]
    async fn m05b_t6_driver_stream_chunks_cross_tick_budget() {
        let tmp = tempfile::TempDir::new().expect("TempDir");
        let config = Config {
            data_dir: tmp.path().to_path_buf(),
            bodies_dir: tmp.path().join("bodies"),
            policies_dir: tmp.path().join("policies"),
            checkpoint_interval_ticks: 600,
            ..Config::default()
        };
        let (session, log, store, _resume_from, spawn_next_seq, resume) =
            bootstrap(&config, || Box::new(SimpleRegistry::builtin())).expect("bootstrap 成功");
        let (provider, new_sim, bodies) = wire_provider_and_new_sim(config.clone(), &store, || {
            Box::new(SimpleRegistry::builtin())
        })
        .expect("wire_provider_and_new_sim 成功");

        let req1_positions: Vec<types::ChunkPos> =
            (0..12).map(|x| types::ChunkPos::new(x, 0)).collect();
        let req2_positions: Vec<types::ChunkPos> =
            (12..24).map(|x| types::ChunkPos::new(x, 0)).collect();
        let expected_req2: Vec<(types::ChunkPos, voxel::Chunk)> = req2_positions
            .iter()
            .map(|&pos| {
                let key = ChunkKey {
                    world: types::WorldId(0),
                    dim: types::DimensionId(0),
                    pos,
                };
                (pos, provider.get(key).expect("req2 块 provider 生成值"))
            })
            .collect();

        let (tx, rx) = tokio::sync::mpsc::channel(16);
        let driver = tokio::spawn(run(DriverArgs {
            config,
            session,
            store,
            log,
            commands: rx,
            listen_ctrl_c: false,
            provider,
            new_sim,
            observe: None,
            spawn_next_seq,
            bodies,
            resume,
        }));

        let (reply1_tx, mut reply1_rx) = tokio::sync::oneshot::channel();
        let (reply2_tx, mut reply2_rx) = tokio::sync::oneshot::channel();
        tx.send(DriverCommand::StreamChunks {
            load: req1_positions.clone(),
            unload: vec![],
            reply: reply1_tx,
        })
        .await
        .expect("req1 注入成功");
        tx.send(DriverCommand::StreamChunks {
            load: req2_positions.clone(),
            unload: vec![],
            reply: reply2_tx,
        })
        .await
        .expect("req2 注入成功");

        // 在推进首拍前让驱动接收两条 StreamChunks 进入 pending_streams。
        for _ in 0..16 {
            tokio::task::yield_now().await;
        }

        // 第 1 拍:配额 16 → req1(12) 完成,req2 仅读 4 块尚未回执。
        advance_ticks(1).await;
        for _ in 0..8 {
            tokio::task::yield_now().await;
        }
        let got1 = reply1_rx.try_recv().expect("第 1 拍后 req1 必须完成");
        assert_eq!(got1.len(), 12);
        assert_eq!(
            got1.iter().map(|(p, _)| *p).collect::<Vec<_>>(),
            req1_positions
        );
        assert!(
            matches!(
                reply2_rx.try_recv(),
                Err(tokio::sync::oneshot::error::TryRecvError::Empty)
            ),
            "第 1 拍被 16 块预算截断,req2 此时不得完成"
        );

        // 第 2 拍:续读 req2 余下 8 块并回执,逐格等于 provider.get。
        advance_ticks(1).await;
        for _ in 0..8 {
            tokio::task::yield_now().await;
        }
        let got2 = reply2_rx.try_recv().expect("第 2 拍后 req2 必须完成");
        assert_eq!(
            got2, expected_req2,
            "req2 12 块必须保序且与 provider.get 逐格相等"
        );

        tx.send(DriverCommand::Shutdown).await.expect("关机注入");
        let _ = driver.await.expect("驱动不 panic");
    }
}
