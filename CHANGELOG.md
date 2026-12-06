# Changelog

Newest first. Each release groups its entries under **Added**, **Breaking changes** and
**Fixed and improved** — scan the second one before upgrading, since it lists what an existing
setup or a written prompt would have to change.

## Unreleased

### Fixed and improved

- **后台飞行期间控制权互斥。** 后台飞行在自己的线程里跑，不持 `GAME_LOCK`，锁本身挡不住外部命令
  跟 reflex 抢同一条船。现在 job 运行期间注册表只放行只读工具（observe / compute / journal）和
  `fly_poll`，油门、姿态、分级、节点、场景切换、存档、MechJeb 一律拒绝并说明正在飞哪个 job，
  被拒的调用根本不会到达游戏。job 结束或异常退出（含 `SystemExit`）都会释放控制权。
- **新增 `fly_abort`，飞行中也能叫停。** 之前飞行期间所有控制命令都被拦，却没有「停下来」的通道，出事
  只能关游戏。`fly_abort()`（可带 `job_id`，默认当前那一个）写反射层的停止文件，reflex 在下一个 tick
  收尾、按 `exit_throttle` 处理油门并暂停游戏，job 以 `stopped_by.kind="cancel"` 结束，报告照旧可取。
  停止文件由后台包装器在起飞前与结束后各清一次，残留不会误停下一飞。
- **`fly_descent` 目标超距的报错给出可达横移距离。** 超出 `max_divert_m` 时不再只说「太远」，而是
  按同一个 Δv 模型算出「本阶段大约还能横移 X m」；Δv 不可读或连减速都不够时给对应的提示。
- **下降制导不再以 ~1 g 缓降烧油。** 交接瞬间没对准时 `brake` 相位一进来就粘住，然后整段用「刚好能在
  门限上方停住的最低油门」往下浮，2026-12-06 的真机三发就是这样烧光 1.9 t 燃料。现在余量充足时该相位
  输出 0 油门并退回 `coast`（粘滞不再不可逆），`brake_used` 只在真的出油后置位。
- **大气里靠保持下沉率而不是关机滑行。** 小型飞船关机尾朝下自由落体在 Kerbin 大气里压不住姿态（真机探头：
  3 s 内机头 83°→58°，0.45/0.7 g 也不行）。`coast` 只在动压低于 250 Pa 时熄火，其余情况用「把动压钉在
  250 Pa 的最大下沉率」的推力保持姿态可控，仍然比 1 g 缓降省得多（真机 1.01 t vs 1.9 t）。
- **末段悬停不再自锁。** `hover` 一旦置位就没有出口（接触判定要求它为空），贴地 2–3 m 横漂烧油 100 s。
  现在悬停最多持续 4 s，之后照常落地。
- **`vessel_box` 不再被离谱的部件包围盒带偏。** kRPC 会给某些部件返回假盒（`liquidEngine2.v2` 报
  lo.x = −20.11），全船盒因此把最低点算到 −20 m，制导以为离地 20 m 就判触地、在 22 m 平飞悬停。
  超过中位尺寸 5 倍的盒改用该部件位置代替。
- **定点横移在 `brake` 相位就开始飞。** 之前刹车段只做反速度制动，横移全靠末段（末段最多走 ~290 m），
  1 km 目标必然差几百米。现在刹车段的推力轴以反速度方向为基准、按剩余权限与倾角上限偏转，目标超出
  该预算且空气稀薄时升级为满权限的高度优先刹车（真机 hop-24 在这种升级下会发散，所以大气内不升级）。
- **横移的时间基准改成距离，不再取刹车当下的时间。** 横向 ZEM/ZEV 的 T 原先取「停止预测 + 剩余滑行」，
  而停止预测随刹车软硬变化：油门一松 T 变长、横向需求变小、油门又更松。仿真里 1 km 目标的横向需求
  在 1 s 内从 11 掉到 5 m/s²，落地差 495 m（2 km 差 1613 m）。现在 T = 2·√(距离/横向权限)，只随距离收敛。
- **垂直通道跟着横移的时钟走，并给横移配资。** 有目标时下沉率被钳在「让横移恰好按时完成」的速度上
  （`min(空气允许的最大下沉率, 剩余高度/T)`）；当横向需求超过当前油门给得起的侧向权限时抬油门，把
  垂直与横向合成一条向量一起吃预算（抬到满权限就没有倾角余量了，所以只在 `hypot` 真正超预算时才抬）。
  离线（含大气与姿态动力学）：1 km 从差 495 m 到 0.0 m，2 km 从 1613 m 到 0.0 m；真空 200 m / 1 km /
  2 km 也是 0.0 m，油耗 501 / 680 / 801 kg。**真机尚未复飞验证。**
- **离线仿真补上大气与姿态动力学。** `descent_sim` 的 `Lander` 新增 `hull_cd_a_m2`、`aero_arm_m`、
  `inertia_kg_m2`、`control_torque_nm`（默认 0＝旧的运动学行为），`metrics()` 给出 `dynamic_pressure`，
  压心在质心之后时产生气动力矩。之前仿真没有大气，`dynamic_pressure` 恒为 `None`，大气分支从未被
  离线跑到，hop-24 那类发散不可能被测试发现。现在把控制门限调高就能复现同一类失稳。
- **`game_launch` 参数顺序修正。** kRPC 0.8.0 的 `SpaceCenter.launch_vessel` 是 `(craft_directory, name,
  launch_site, crew, recover, flag_url)`，旧代码把 `recover_site` 当成第 3 个参数，真机会报
  `argument 3 must be a <class 'list'>`。

## 2.11.0 — 2026-12-06

Two things borrowed from the guidance work in other kRPC projects: a landing target for `fly_descent`
and a real thrust line for engines that cannot throttle to zero. Python-only release — the bridge keeps
2.3.0, nothing to rebuild. Both features are offline-verified only — no real flight yet.

### Added

- **定点着陆（P1）。** `fly_descent` 新增 `target_lat_deg` / `target_lon_deg`（成对给）与
  `max_divert_m`（默认 50 km）：刹车段与末段不再只消横向漂移，而是用最小能量 ZEM/ZEV 反馈
  （a = 6·ZEM/T² − 2·ZEV/T，T 二分到推力预算内）把横向推力指向落点；报告新增 `target_note`、
  `target_tgo_s`，触地记录新增 `target_offset_m`（触地时离目标的地表距离）。不给目标时行为与
  以前逐项一致（回归测试锁定推力消耗与降落剖面）。交接时会先算可达性：横向距离超过
  `max_divert_m`、或所需 Δv（减速 + 横移加减速 + 横移期重力损失）超过当前级 Δv 就直接拒绝，
  不会飞出去才发现没油。旋转坐标系失效（科氏力/离心）忽略不计，靠 reserve 吸收，已写进
  docstring。
- **推力下限（P3）。** 遥测新增 `min_thrust`（从部件 cfg 的 `minThrust` 读，kRPC 没有这个
  属性；固体助推按 `throttle_locked` 计全额推力）；下降制导不再假设推力与油门成正比：二分
  改在加速度空间 [a_min, a_max] 内解，再用 `throttle_for` 反解回油门，末段两处 `thr = a/a_max`
  同样改走这条线。最小推力高于本地重力的组合会在起飞前拒绝（悬不住），占推力带 15 % 以上
  时报告里给 `throttle_note` 提示。`min_thrust` 为 0 时公式退化成原来的线性律。

### Known limits

- 定点着陆没做路径地形外推：沿 divert 弧线做常数推力采样在两种 regime（高空交接/贴地交接）
  都会假阳，所以地形保护仍交给刹车段原有的地形扫描 + 触地记录里的落脚高度。
- `min_thrust` 只从 cfg 解析，`.craft` 里改写过的引擎或第三方 mod 引擎可能读不到（读不到按 0）。

## 2.10.1 — 2026-12-05

Real-flight fixes for the 2.10.0 background-fly acceptance missions. Python-only release — the
bridge keeps 2.3.0, nothing to rebuild.

### Fixed and improved

- **fly_descent 尊重调用方传入的 max_real_s。** 2.10.0 起后台飞行有墙钟上限，但 fly_descent 内部
  把它硬编码为 max(600, 1.5×max_game_s) 并静默覆盖调用方传值（真机实测传 580 实跑 948 s）；现在
  传入值优先生效，报告新增 max_real_s_applied 字段回显实际上限。
- **fuel watch 补上「引擎全干且级 Δv 未知」的伞兜底分支。** kRPC 引擎烧干后 stage_dv 是 NaN
  （离线仿真里是 0.0），且 a_max=0 时制导永不进入 height-first 刹车——chutes=true 的兜底在真机
  上一发都没有触发，飞船以 188 m/s 拍海（任务 20261205-014236-2）。现在 watch 遇 stage_dv 未知
  + 引擎全干 + 还在下落时直接部署伞，不再依赖 height-first 信号；真机验证（20261205-015742-3）
  以 -12 m/s 拍水、39 部件全船完整。下降报告新增 fuel_watch 诊断快照，便于事后判读 watch 为何
  触发/未触发。

### Known limits

- RealChute 部署规则的兼容性仍未真机实测。

## 2.10.0 — 2026-12-04

Background flight jobs plus a realistic offline descent simulation. Python-only release — the
bridge keeps 2.3.0, nothing to rebuild.

### Added

- **fly_until / fly_burn / fly_descent 支持 `background=true`，新工具 `fly_poll` 轮询取结果。**
  长程飞行不再需要一次 RPC 等到落地：带 `background=true` 时立即返回 job_id 并开始飞行，之后用
  `fly_poll` 取完整报告（含中途状态）。同一时间只允许一个飞行 job：新启动会清掉上一次已结束但
  未取走的报告，而飞行中的 job 会拒绝新启动——这是刻意设计，防止两艘船的 reflex 同时跑。
  MCP 客户端 60 s 超时不再截断长飞行。飞行期间的外部控制命令现由注册表拦下。
- **离线仿真补齐 Kerbin 指数大气与分级伞阻力。** descent_sim 的 Lander 新增大气密度与伞阻力
  模型，伞降闭环用例改在真实大气下验证，2.9.1/2.9.2 的 Known limits「无大气模型」不再成立；
  RealChute 部署规则的兼容性仍以真机实测为准。

## 2.9.2 — 2026-12-04

Review fixes for the descent stall guard and the chute-assist edge cases (2026-12-05 review).

### Fixed and improved

- **失速守卫的触地时间改按飞船最低点计。** 原先用质心的 `surface_altitude` 估算剩余触地时间，
  高质心着陆器底部已贴近地面时守卫仍按质心计时，中止偏晚；现在走 `height()`（质心 + 实测最低点
  偏移），并加了大型着陆器（bottom = −80 m）的回归测试。
- **伞具确认等待不再越过剩余触地时间。** 确认轮询原带 0.5 s 下限，预计触地不足 0.5 s 时等待会
  超过坠落时间；现在触地预算 ≤0.5 s 直接跳过等待——已确认开伞就计辅助，没开立刻走失败路径。
- **kRPC 报「无伞」时提示可能被 mod 挡住。** 伞列表为空时 note 写明 RealChute 这类替换
  ModuleParachute 的 mod 对 kRPC 不可见、无法遥控展开，不再只说「没有伞」。
- **`chutes=True` 语义写清是辅助尝试。** 参数文档明确：零推力时没有末段发动机缓冲（纯伞阻）、
  没确认开伞仍会拒绝，不保证安全着陆。

### Added

- **零推力 / TWR<1 / 多伞 / 不同重力预算的伞降闭环仿真用例。** 真零推力与 TWR 0.6 均能以伞阻
  软着陆（触地 ≈ 终端速度）；弱伞预算（终端 ~25 m/s）如实报告硬着陆——覆盖此前全部用例都是
  60 kN 推力、伞只在「引擎还有劲」时验证的缺口。仿真器 Lander 新增 `chute_count`。

### Known limits

- 离线仿真无大气模型，「不同大气压力」用重力 + drag 预算组合等价表示；RealChute 兼容性仍需
  装有该 mod 的真机实测。

## 2.9.1 — 2026-12-04

Review fixes for the chute-assist path and the stall guard (2026-12-04 review).

### Fixed and improved

- **失速预算不再超过剩余触地时间。** 远离地面时中止预算仍是「触地时间的一半」（20 s 下限只在
  半个坠落已超过 20 s 时生效，因此预算永远不会大于坠落）；近地面改看「近期无进展」：误差
  连续 75%×剩余触地时间无改善才中止——还在收敛的缓慢转向不受影响，真正卡死的船会在撞地前
  被中止并提示「立刻全油门逆攻」。
- **降落伞部署前查 `safe_state`，部署后确认真的开了。** 只有 `safe_state == SAFE` 且
  `state ∈ {STOWED, ARMED}` 的伞才会收到 deploy 指令（UNSAFE/NONE——比如无大气——不再被
  计入）；`chute_assisted` 只在至少一顶伞确认进入 semi_deployed/deployed 后才置位，确认轮询
  不超过剩余触地时间的 30%。确认失败时拒绝照旧抛出，note 注明「接受了指令但没有一顶打开」。
- **chutes=true 时禁用 flameout 联锁。** 伞降接手后引擎烧干是预期终点，联锁在开伞后一拍就把 reflex
  停掉，伞降永远飞不到触地；真机验收（探月4号落水 12 m/s，39 部件完好）即踩中此坑。
- **KSPAssembly 元数据同步到 2.3.0**（2.8.1 升版本时漏了这个属性）。

### Known limits

- 伞降的闭环仿真仍是**无大气天体 + 线性阻力模型**：它验证控制算法拿到额外阻力后的行为，
  不代表原版 KSP 降落伞的部署规则与减速效果（Mun 无大气，真实伞降只在 Kerbin/Duna 等有大气
  的天体成立）。实机伞降验收仍待做。

## 2.9.0 — 2026-12-04

Parachute-assisted landings plus quality-of-life fixes exposed by the descent work.

### Added

- `fly_descent` gained **`chutes: bool = False`**: when the pre-check finds the engines cannot make
  the landing (no thrust, thrust below surface gravity, sink beyond the kinematic braking floor, or
  the current stage's remaining Δv short of the brake), the parachutes are deployed instead of
  refusing and the descent law keeps flying — drag brakes, the engines only cushion the terminal
  phase. The result carries `chute_assisted` and `chute_note`. Without the flag the refusals raise
  as before.
- `fly_descent` gained **`debug: bool = False`**: the per-tick diagnostic log (t, phase, pointing
  error, gate, throttle) is only recorded when asked for; normal flights no longer carry up to 600
  rows of ballast in the result.

### Fixed and improved

- `leg_parts()` caches its part sweep on the vessel for 5 s (invalidated when the part count
  changes; `max_age_s=0` forces a fresh sweep), and `deploy_legs()` accepts a caller-supplied
  `parts` snapshot — a re-enumeration that outlasts the ~2.2 s leg animation used to read a settled
  state and mis-toggle the gear on the next tick.

## 2.8.1 — 2026-12-03

Review fixes for the stall guard shipped in 2.7.0, plus the bridge bookkeeping that release
wrongly skipped. **The bridge version is now 2.3.0: re-run `astra bridge install` after
updating** — the AutostageLimit fix below has been in the C# sources since 2.7.0, but only a
rebuild puts the new DLL into GameData (updating Python code alone does not).

### Fixed and improved

- **descent 失速检测读错了垂直速度字段。** 2.7.0 的守卫用了嵌套遥测键
  `velocity.vertical_mps`，而反射循环传入的是 `read_extended()` 的扁平结构（键名
  `vertical_speed`）——vs 恒为 None，「爬升不计时」从未生效，上升段也在累计失速时间。
  现在读 `m["vertical_speed"]`，并补了爬升/下坠两向的回归测试。
- **SAS 降级失败不再无限重置失速计时。** 以前 SAS 切换失败会每 8 s 重置宽限窗，240 s 中止
  永远到不了；现在总失速计时独立累计，只在误差真正收敛时减半。SAS 只尝试一次；动压高于
  20 kPa 时直接跳过 SAS（一个力矩轮拗不过 MN·m 级气动扭矩，不装它能救）。
- **失速中止改为按触地时间动态截止。** 固定 240 s 对低空高速制动毫无意义：现在中止预算取
  「预计触地时间的一半」，下限 20 s、上限 240 s（读不到下沉速度时保守取 60 s），中止报错
  带预算、触地估计和失败原因（SAS 试过没成 / 动压太高没试 / 切换本身失败）。
- **Bridge 版本追认。** 2.7.0 实际改了两个 C# 文件（AutostageLimit 保存/清零/恢复），但当时
  AssemblyInfo 仍标 2.2.0 且发版说明写「bridge 未变」——已按发布清单规则升到 2.3.0，
  本节开头注明需重跑 `astra bridge install`。

## 2.8.0 — 2026-12-03

No new tools. The C# bridge was rebuilt against MechJeb2 dev-2.16.0.0-2174 and verified
compatible (31 sources compile unchanged, deployed hash-checked; MJ's autostage/landing splits
moved nothing we reference) — the bridge version stays 2.2.0, an existing install needs nothing
rebuilt. One hand-off guard from the same flight programme as 2.7.0.

> 更正（2.8.1）：这段的「bridge 版本不变」只对这次发版成立——2.7.0 已经改了 C# 源码但版本号
> 没动，详见 2.8.1 的追认条目。

### Added

- **`fly_descent` 交接前核对当前级余量。** 用当前级相 Δv（杀掉现有速度 + 制动期间的重力损失）
  对比级剩余 Δv：不够就拒绝启动并提示「先分级或改伞降」——这正是 mission 20261203-223623 上
  级 3 在 coast 中烧干、只能手动两次分级救场的缺口。余量够制动但偏薄（<1.25×）时照飞，
  在结果的 `stage_dv_warning` 里提示末段悬停可能烧干。遥测里没有级 Δv 的调用方不受影响
  （不猜，不拒）。

### Breaking changes

- 以前能从「当前级燃料不足」的状态启动 `fly_descent` 的脚本，现在会收到带建议的报错。
  这是行为变更，报错信息里已给出替代方案。

## 2.7.0 — 2026-12-03

No new tools. Five flight-proven safety fixes from the descent acceptance programme; every one
of them was validated on a live craft (and the failures that motivated them cost nine vessels
before the root causes were pinned).

> 更正（2.8.1）：本段原文写「no bridge change」——实际本次改了两个 C# 文件
> （NodeExecutor/Shared 的 AutostageLimit 逻辑），当时漏升了版本号；从 2.7.0 起升级的用户
> 都应重跑一次 `astra bridge install`，详见 2.8.1。

### Added

- **`fly_until` 超时收尾现在会解释没触发的判据。** 返回结果的 `stopped_by.criterion_hints` 对每个
  未满足的判据给四类结论之一：`diverged`（指标发散，比如把 apoapsis 设到无穷）、`away`（越飞越远）、
  `stalled`（几乎没动）、`slow`（按观测速度还得远超剩余时间）。这是改计划的建议，不是延长超时的理由。
- **descent 的逐拍调试输出。** `fly_descent` 返回结果的 `debug` 字段每拍记录
  `[t, phase, err_deg, gate, throttle, brake_ready]`（读不到姿态时 `err` 为 None，不是 0）。
- **descent 失速诊断。** brake 相位中船在下降而姿态误差长时间不收敛时，先降级到原生 SAS 反推
  （8 s），两个控制器都拧不动才带诊断报错中止（240 s）——不再无声地变成无动力自由落体
  （真机观测：误差钉在 ~176° 整段下降）。船还在爬升时不计时：尾朝前翻转要打赢气动，
  一个力矩轮赢不了，只有下落之后翻转才变得气动稳定。

### Fixed and improved

- **`autostage=true` 的 `mj_execute_node` 真正会分级了。** MechJeb 把自动分级上限存进存档：
  以前某个飞行把上限设到 3 之后，执行器接手时认这个旧值，`stages_fired` 恒 0。现在认领分级器时
  自动清零并在释放时还原。
- **`autostage=true` 时 flameout 联锁默认放宽。** 分级接力本来就会经历引擎烧干，watch 不再被
  flameout 在 1 秒内掊死。
- **descent 的 coast 不再「预测来得及、实际飞不了」。** 以前 coast 只看「全推力预测能停住」，
  不管船还没转到位、油门被指向门控扣着——预测用的推力根本没在烧。现在 coast 要求制动已就绪
  （姿态已在指令 ±10° 内）；真实喷过制动之后 brake 阶段粘滞，不再回 coast 抖动。
- **impact 联锁可刹停时不再拒飞。** 触地时间/速度触发联锁时先算净减速余量：引擎余量
  ≥ 1.3× 需求就降级为事件 `impact_brakeable` 继续飞；不可刹停才停，并在 detail 里给行动建议
  （「立刻全油门逆攻」）。
- **descent 启动时拒绝无望的下坠。** `vs²/(2h)` 超出引擎净减速就 fail fast，报错给出
  「先逆攻杀速或从更高交接」，不再跑完 53 秒才以坠毁收场。
- **腿部署后镜像回写 gear action group。** `EventToggle` 只动腿不动开关：以前放完腿
  `control.gear` 还是 False，任何读 action group 的东西（MJ、遥测）都以为腿没收着。现在
  全放下 → True，全收起且是本次拨的 → False。

### 真机 / 测试

- 729 条离线测试通过（新增：判据 verdict 四类、impact 三分支、未对准不 coast、hopeless sink
  拒启、gear 镜像回写）。
- 真机验收：点火 → 10 km → 级 3 烧干 → 手动分级接力（2× 径向引擎）→ `fly_descent`
  （`legs_alt_m=150`）→ 直立落在四条腿上，39 部件完好，0.03 m/s。
- 复盘文档：`missions/20261203-223623-descent-legs-alt-m/RETRO.md`。

## 2.6.3 — 2026-11-30

No new tools, no bridge change. Three edges in the leg reader and one in `astra step`.

### Fixed and improved

- **读不到腿状态时不再把它当成“没有这条腿”。** `leg_parts` 以前用“能否读到 `stateString`”判断
  是不是腿，于是读失败的腿直接被丢出列表：四条腿的船可能被报成三条，甚至 `legs: 0` 加一句
  “没有起落架”。现在能不能算腿看模块是否在场，状态另算；读不出的腿列在 `gears.unknown` 里，
  而且**一次也不 Toggle**——看不见的腿不敢盲拨，一次就是整组。
- **动画在跑就先等它跑完，再决定要不要拨。** 以前四条都在 `Deploying...` 时“已放下的腿”为空、
  “收起的腿”也为空，于是既不等待也不拨，直接返回一个 `down: 0` 的报告；``一条在动 + 一条收起`` 时
  更糟——会对着一组正在展开的腿再拨一次，等于当场发退回。现在的顺序是：先等动画稳定 → 重读全部
  状态 → 确实有腿收起才拨一次 → 再等到全部落下（超时则原样报出，不再动）。
- **`step` 遇到倍率中途飙高立即停，而不是事后报一个超量。** 以前粗倍率只在切片开始前拒一次；
  中途从 1x 跳到 1000x 时轮询间隔被压到 0.02 s，那 0.02 s 本身就能推进 20 游戏秒，结束时报
  `overshoot_s` 对已经烧过头的轨道修正没有意义。现在两处插刀：轮询中一旦发现 `倍率 × 最短轮询`
  超过切片容差就立刻抛错，以及一片结束时溢出超过 `max(切片 25%, 0.5 s)` 也报错（报错时游戏已被
  暂停，提示你先重新读数再决定）。
- **`mj_land` 的 `gears` 结构统一，并当作不兼容变更。** 以前同时给 `deployed`（2.6.0 是布尔，
  2.6.1 变成数量）和 `down`（数量），两个字段语义重叠。现在只保留 `down`（物理上已展开的条数）、
  `legs`（腿数）、`toggled`（这次是否真的拨了）、`stowed`、`unknown`、`note`；`deployed` 已删除。
  旧版客户端把 `deployed` 当布尔用的会拿到 None（未请求时）或数量，注意这个差异。

### 真机 / 测试

新增六条测试：三条腿读不出时报 `unknown` 且不拨、全组在动画中时绝不拨、一条动一条收起时先等再拨一次、
倍率中途升到 1000x 时停切片并保持暂停、只缺一个倍率属性仍可用、无腿船报 `legs: 0` 而不是假
“已全部展开”。

## 2.6.2 — 2026-11-30

No new tools, no bridge change. Two safety holes in `astra step` closed, and one sentence in the
CHANGELOG that did not describe the code.

### Fixed and improved

- **读不到时间倍率就不再“当作 1 倍”。** 以前 `_warp` 的 `except` 分支返回 1，而轮询间隔是按
  `剩余时间 / 倍率` 算的——倍率读不到时保护正好在最需要它的时侯失效，50 ms 一觉能推进几十秒。
  现在两个属性都读不到就拒执行（带一句怎么自行降速的提示），只缺一个就用另一个，因为对应的
  加速关着时两个都是 0/1。
- **每片回报里加了 `overshoot_s`。** 轮询粒度决定了一片总会多走一点（加速下尤其），以前只在
  `game_s` 里隐形体现；现在单列一个字段，超过 0.05 秒时那行末尾打 `+X.Xs over`，让你看清
  “我说跑 5 秒、实际跑了 5.3 秒”。
- **CHANGELOG 里“本来在跑的游戏不会被暂停”这句是错的，已划掉。** `pause` 为真时结尾一律暂停：
  这一拍就是决策边界，拿着一张还在作废的读数无法决策。不想被打断用 `--no-pause`。

### 真机 / 测试

新加三条测试：两个倍率属性都读不到时拒执行且把暂停放回去、只缺一个时仍能用另一个、
`overshoot_s` 与 `game_s` 对得上。

## 2.6.1 — 2026-11-30

No new tools, no bridge change. This one undoes a wrong fix in 2.6.0 and adds one small helper.

### Fixed and improved

- **起落架那段写错了两处，这里的 2.6.0 条目已修正。** 实测结论：MechJeb 自己会放腿（它的面板上
  「展开着陆架」勾着时），`Control.gear` 是**起落架动作组的开关**，四条腿全是 `Deployed` 时它照样读
  `False`——所以 2.6.0 里“MJ 不放腿”的结论是误读，而在交权前把 `control.gear` 推上去更糟：作用在
  已经展开的腿上等于发退回指令。
- **`mj_land` 的 `deploy_gears` 改成读每条腿自己的状态再动。** 新增 `src/astra/legs.py`：腿的真实
  状态取自 `ModuleWheelDeployment` 的 `stateString`（`Deployed` / `Retracted` / `Deploying...`），
  回复里的 `gears` 现在是 `{requested, leg, down, toggled, stowed}`。全部已展开时**一次也不拨**。
- **四条腿只拨一次。** 它们同属一个动作组，逐条拨“未展开的腿”会先把全组展开、再把全组收回（实测）。
- **动画要等完。** `Deploying...` 期间暂停会让动画回滚，所以 `deploy_legs(v, tick=k.tick)` 在模拟
  持续运行下轮询到状态稳定（`KSP.tick(seconds)` 是本轮新加的小助手）。真机双向验证：展开 → 2.4 s
  → 收起，再拨 → 4.4 s → 展开。

## 2.6.0 — 2026-11-30

No new tools and no bridge change: 77 tools in 9 groups, the C# is untouched at 2.2.0. What changed is
the behaviour of two things that were quietly lying.

### Breaking changes

- **`astra step` 的秒数是游戏时间，不是墙上时钟。** 以前 `time.sleep(seconds)` 让“10 秒”在 4 倍加速
  下实际推进 40 秒游戏时间，而这本来就是为了不把轨道烧过头才存在的命令。现在按 UT 增量计量，加速
  下自动缩短轮询间隔；加速倍数粗到一片根本切不细时（一轮询就能跳过片长的四分之一）**直接拒绝**而
  不是静默超过，提示先降速或要更长的片。返回体因此多了 `slept_s`、`game_s`、`warp`、`ut`，行里也
  带 `+5.0s game/0.3s wall` 与 `warp 4x`。依赖 `step` 耗时行为或 `time.sleep` 语义的脚本需要看一眼。
- **`ASTRA_PAUSE_STYLE=none` 下 `astra step` 会拒绝运行。** 以前它照样执行、照样打一行很正常的读数，
  而游戏其实一动没动（既解不开暂停，也暂停不回去）。现在报错并说明改 `silent` 或 `menu`。

### Fixed and improved

- **`mj_land` 的 `deploy_gears` 现在真的放起落架。** ~~参数一直是传给 MechJeb 的，但实测一趟动力下降
  全程 `control.gear == False`，4 条腿一直收着落地。~~ **本条结论是错的，见 2.6.1**：`control.gear`
  是动作组开关，腿展开时它也是 `False`；MechJeb 自己会放腿。2.6.0 里“ASTRA 把开关推上去”的做法在
  已展开的腿上等于发退回，2.6.1 改为读每条腿的 `stateString` 并在需要时才拨。
- **`--repeat` 不再被误读成“每片一次决策”。** help 写成 `a batch, with no decision between slices`；
  `--repeat 0`、负数现在被拒，不再被 `max(1, …)` 悄悄改成一次。
- **一片里时钟不动就报错。** 以前遇到游戏没真正推进（暂停策略、加载、主线程卡住），`step` 会等满
  秒数后打一行看不出异常的数据；现在墙上 3 秒没有 UT 增量就抛 `the sim stopped advancing`。
- **`step` 只把暂停放回它自己放开过的那次。** 对着一个本来在跑的游戏调用 `step`，不会再替你按下
  暂停，与 `pause_between_commands` 的语义一致。 ~~**这句写错了**：`pause` 为真时结尾一律暂停，
  与代码和测试一致，见 2.6.2。~~

## 2.5.0 — 2026-11-30

No tool changes: 77 tools in 9 groups before and after, and the bridge is untouched at 2.2.0 — the
C# did not change, so an existing install keeps its dll and needs nothing rebuilt.

### Added

- **`astra step` 把手动飞行切成决策点。** 以前手动飞一段只能靠一个一次性脚本，`sleep` 固定的秒数
  再打印轨道；更糟的用法是交给一个“烧到条件满足为止”的执行器、中途不看轨道。实测后者把一个
  68 km 的椭圆烧成了逃逸轨道（`periapsis >= 78000` 在连续 prograde 加速时永远不会触发，远点先
  到无穷大）。现在 `astra step [秒数]` 让游戏只跑一片（默认 10 秒）就立刻暂停，打印一行——高度、
  地面高度、速度、垂直速度、远/近点、偏心率、级数、质量、油门、状态。读数随回复一起返回，下一
  片烧多久由这一行决定，不用再发一次读数请求。`--repeat` 每片一行，`--no-pause` 用于已经确认安全
  的一段，`--json` 给脚本读。指标取自 `telemetry` 自己的 `probe()`，两个入口的数字口径一致。

### Fixed and improved

- **发布清单把“MJ 重编后能不能用”从冒烟测试升成了验收飞行。** `mj_status` 加一次 `mj_plan` 空跑
  只能证明桥接加载得起来；步骤 4 现在要求把三件飞控工具各飞一次，并写清两个读起来像故障的正常
  行为——`mj_ascent` 的圆化稳定停在 96 × 64.6 km 附近、它在等自己的节点时 `throttle` 读 0.00——
  再加上 ~~`mj_land` 即便传了 `deploy_gears=true` 也不放腿（要用 `control.gear = true` 自己放）~~
  ——**这句是误读，2026-11-30 实测更正：MechJeb 自己会放腿，`control.gear` 只是动作组开关，
  腿展开时也读 `False`。**
  同时写明着陆器推重比下限 1.5：一台按整船重量配的发动机只有 0.7，实测以 200 m/s 砸地。

## 2.4.1 — 2026-11-29

No tool changes: 77 tools in 9 groups. This is the install path and the test gate catching up with
what the docs already promised.

### Fixed and improved

- **The installer now installs `pytest`.** `install.ps1` pulled `.[media]` while `pytest` sat in
  `dev` next to `ruff`, so a clean machine that followed the download instructions got an
  environment where the README's "`pytest` works right after install" was false —
  `python -m pytest` answered `No module named pytest`. There is a new `test` extra
  (`pytest>=8.0`) and both the installer and the source-install snippet in both READMEs use
  `.[media,test]`, so a user gets the self-check without `ruff` and the rest of the dev tooling.
  The CI job already installed `.[dev,media]`, which is why it stayed green through the gap.

- **Release step 7 tests the package, with the package's own venv.** It ran
  `<repo>/.venv/Scripts/python.exe -m pytest -q` inside the extracted directory — and that venv is
  an editable install pointing at the checkout's `src/`, so the smoke test imported the working tree
  and never touched the packaged source. It now runs `install.ps1 -SkipBridge` in the extracted copy
  and then that copy's `.venv`, which also exercises the installer itself. The expected numbers are
  written down as the package's own (682 collected / 677 passed / 6 skipped on 2.4.0), not as "step 4
  minus skips": the package excludes `scripts/showcase`, so `tests/test_showcase_captions.py`
  skips its 16 tests wholesale.

- **The contract test guards the README tool count.** 2.3.0 added three tools, the READMEs kept
  saying 74, and `tests/test_docs_contract.py` covered `knowledge/` and `docs/TOOLS.md` but never
  the READMEs. It now checks every sentence that states the count, in both languages, against
  `len(registry.load_all())`. Matching is anchored (`77 个 MCP 工具`, `MCP · 77 tools`, …) because a
  bare substring test is vacuous here: `377 Kerbin days` and the `3776AB` badge already contain
  "77", so it would pass with 74 in the text.

## 2.4.0 — 2026-11-29

No tool changes: 77 tools in 9 groups before and after, and the bridge is untouched at 2.2.0 (no dll
to rebuild, no game restart). This release is about the two things a green test run could not tell you
last time: the descent was blind between its terrain samples, and the tests themselves never ran where
they would have caught a kRPC upgrade.

### Added

- **`.github/workflows/tests.yml` — the offline suites run on a Windows runner now.** Python 3.11 and
  3.13, `ruff`, then both suites (692 tests). Two extra steps fail the job when a suite *skips*
instead of running: the kRPC contract (`tests/test_krpc_contract.py`, 8 tests, which pins the shapes
  `stage_at`, `ap.engaged`, `next_closest_approach` and `Part.tag` have to keep) and the bridge's
  transport layer (`csharp/KspAutomationBridge/Tests/`, 114 tests, compiled with the in-box .NET
  Framework `csc.exe`). The 2.2.0 client broke against kRPC 0.8.0 while 532 tests were green, and
  both of the failures were of the kind those two suites exist to catch.

- **The ground-track sweep under a landing refines itself, and stops.** Even samples miss a ridge
  narrower than the gap between them, and the gap grows with the stopping distance: 20 m at 30 m/s but
  ~740 m at 300 m/s. Measured with a 120 m ridge at 300 m/s, the old even sweep saw 5 m of it (a 96%
  miss). Height differences alone could not be the trigger either — a ridge thin enough to hide between
  two samples produces no difference at all — so every gap gets a mandatory midpoint, and then only
  the half-gaps that drop or that already sit high above the low ground are bisected
  (`REFINE_STEP_M`, `REFINE_ROUNDS`, capped at `REFINE_MAX_EXTRA` samples, since each sample is a kRPC
  call made once a second). What still hides — a ridge a quarter-gap wide, in the worst spot — is
  documented in `tests/test_descent_track.py` and covered by the terminal phase, which flies the last
  metres on its own altitude reading.

- **`docs/SECURITY.md` states the two boundaries it used to leave to inference**: there is no
  operating-system sandbox (the token file has no ACL, anything running as your user is inside the
  boundary), and the game's save files are not protected objects (`persistent.sfs` is overwritten by
  `game_load`, by switching vessels and by leaving the flight scene).

### Fixed and improved

- **The `media` extra now names `numpy`.** `scripts/showcase/make_video.py` imports both
  `imageio_ffmpeg` and `numpy`, but the extra only declared the first, so `pip install -e ".[media]"`
  on a clean machine produced an `ImportError` the moment anything imported the file. The caption
  tests that load it now skip with the reason when a dependency is absent instead of interrupting
  collection, which is what a dev-only environment gets.

- **The pause path no longer tries the bridge when the bridge is down.** The ordering guard compared
  bound methods with `is` (`attempt is self._pause_via_bridge`), and every attribute access builds a
  new bound method, so the check was always false: with the bridge unreachable, every pause still
  POSTed to it and waited out the connection (milliseconds for a closed port, 10 s for a hung one)
  before falling back to kRPC. The attempts are now explicit `(method, condition)` pairs, with a
  regression test (`tests/test_ksp_pause.py::test_a_bridge_that_is_down_is_never_asked`).

- **The README says what this is, not just what it needs.** A prerequisites list can read as a
  shopping list for a portable tool; this one is a flight system bolted to KSP 1.12.5, kRPC 0.8.0`,
  MechJeb2 and the local .NET Framework compiler, and the README now says so where the prerequisites
  are, in both languages.

## 2.3.1 — 2026-11-29

No tool changes: 77 tools in 9 groups before and after. This release is about the repository being
releasable — one command to package it, one command to test it, and docs that fail the build when
they drift from the registry. The bridge is unchanged.

### Added

- **`scripts/package_release.ps1` — the release archive is built by a script now.** The 2.3.0 zip
  was assembled by hand, and it showed: it carried `docs/history`, the storyboard assets and the
  Promo material. The script packs an explicit whitelist, prints what it left out and why, and
  writes the `.sha256` next to the archive. Result: 156 files, 0.71 MB zipped, against 2.53 MB
  before.

- **`docs/RELEASE_CHECKLIST.md`** — version and bridge-version decisions, bilingual sync, the tool
  reference, both test suites, the package, and a smoke test that runs the extracted copy rather
  than the working tree. The last step is the one that was always skipped.

- **`docs/SECURITY.md`** — what listens, on which interface, with which guard: the bridge's token,
  its fail-closed behaviour when the token cannot be written, the loopback-only bind, the DNS
  rebinding check on the `Host` header, and the client's refusal to talk to a non-local bridge. It
  also lists what is deliberately *not* protected, so the boundary is a decision rather than an
  omission.

- **`tests/test_docs_contract.py`** — `knowledge/` may not call a tool that does not exist, and
  `docs/TOOLS.md` must match the registry. Both are cheap and both would have caught the drift
  below.

### Fixed and improved

- **Three oversized modules split, with the tool surface unchanged.** `tools/compute.py` (110 KB) is
  now a facade over `tools/slide_rule/` (bodies, basic, vehicle, planning, node_search, transfer,
  terrain); `craft/catalog.py` keeps the catalog API and delegates to `cfgparse`, `curves`,
  `enginemode` and `partinfo`; the bridge's `MechJebRoutes.cs` (67 KB) became `partial` files under
  `MechJebOps.*.cs`. `docs/TOOLS.md` regenerates unchanged, and the bridge contract tests pass
  against the split sources.

- **The README undercounted the tools:** it said 74 in six places, while the registry has 77 —
  2.3.0 added three and no one updated the number. Corrected in both languages, and the contract
  test keeps it correct.

- **One `pytest -q` now runs both suites.** Broken bridge tests sat outside `testpaths` and needed a
  second command nobody typed: 569 tests on the default path, 683 with the bridge contract suite,
  which compiles the plugin sources with `csc` and drives the real HTTP endpoints. The extracted
  release runs the same 683.

- **Six unreferenced images deleted from `docs/media` (978 KB).** `banner_zh.jpg`, `loop.png`,
  `loop_zh.png`, `video.jpg`, `video_zh.jpg` and `mun_flag_2.jpg` were written by
  `scripts/showcase/readme_art.py` and rendered nowhere — the current README uses one banner. The
  source images they were derived from stay, so they can be regenerated. Remaining assets: 844 KB.

- **README banners use absolute URLs**, so the images render where the README is mirrored outside
  `github.com` instead of resolving against a path that does not exist there.

- **The showcase caption test skips, instead of erroring, when `scripts/showcase` is absent.** That
  directory is not in the release archive, so the in-package smoke run hit a collection error on a
  file that could not have anything to check.

## 2.3.0 — 2026-11-28

Fixes and new tools, all of them from flying the thing rather than from reading it. The
bridge is unchanged since 2.2.0: this release is Python only, and an install that already runs the
2.2.0 bridge needs nothing rebuilt.

### Added

- **`mj_maneuver` — MechJeb plans the maneuver and flies it, in one call.** The README has always
  said MechJeb does ascent and planning, but no tool joined its planner to its executor, so every
  maneuver in practice went `compute_maneuver` -> `node_create` -> `fly_burn`: ASTRA's own
  arithmetic placing a node it then flew by hand. `mj_maneuver(operation, params, watch, ...)` closes
  that, and reports the three halves that matter — the planned node, the burn that ran
  (`node_changed`, `node_consumed`), and `orbit_check`, the orbit that came out against the one the
  node predicted. A node more than 30 min out comes back with `far_node`: MechJeb orients before it
  warps, so the watch would otherwise expire with the burn never flown.

- **`ASTRA_STOP_FILE` cancels a running reflex** (default `.cache/STOP`): a tool call that holds the
  service for minutes cannot be reached by another client, and kRPC's single connection is not
  thread-safe, so a file the loop checks each tick is the only way to stop one from outside. The run
  ends with `stopped_by.kind == "cancel"`.

- **`ASTRA_PAUSE_STYLE` says which pause you get** (`silent` default, `menu`, `none`). A silent pause
  is invisible in the game and ESC does nothing in it, so an AI that paused and died left a game
  that looked frozen; a menu pause covers the view. Both are now named choices, and `set_paused`
  falls back to the other path when one fails — kRPC's `paused=False` is `PauseMenu.Close()`, which
  throws a NullReferenceException when no menu is open.

- **`node_set`** edits one component of a node in place: a long coast plus one apsis in the wrong
  place no longer means deleting and retyping the whole plan.

- **`verify_orbit`** checks the orbit against the numbers you asked for (`ok`, per-check delta and
  tolerance), so "did the burn do what I wanted" is a field in the reply.

### Fixed and improved

- **`compute_maneuver` and `compute_hohmann` are documented as estimates.** They were quietly doing
  two jobs while the second one was missing; they now say what they are — the number to hold against
  MechJeb's answer, which is the thing worth reading before a burn. `fly_burn` stays for the case
  where the exact node matters, because `mj_execute_node` re-solves the node it is given.

- **kRPC 0.8.0 compat, five places, after 532 tests passed on a live-ascent crash.** The single
  test suite was green while three tools died in flight, because the fakes implemented the API kRPC
  had deleted: `Parts.in_stage`, `AutoPilot.engage`, `Orbit.distance_at_closest_approach`, and
  `Part.tag` (which 0.8.0 put behind a ModRequirement, so `vessel_parts` returned an error for
  every one of 34 parts). The shims live in `astra.ksp` and route on which API exists;
  `tests/test_krpc_contract.py` asserts against the generated `krpc.ksp.spacecenter` module so the
  next upgrade fails in CI rather than at ignition, and the fakes now only know the 0.8.0 shape.

- **The reflex loop runs at 50 Hz near the ground and in high dynamic pressure:** 20 Hz cannot see
  the last metre of a landing, and a fixed 50 Hz everywhere buys jitter, not precision. The period
  follows the situation (`TICK_FAST_S` within 500 m of the surface, or above 20 kPa), with
  hysteresis so it does not oscillate. A taker-off is not "near the ground": an early version
  spent the first 38 s of an ascent at 50 Hz because altitude alone said so.

- **`hohmann_to_body` solves an eccentric parking orbit instead of refusing it:** the old model
  assumed the burn lands half an orbit later, which is false when the parking orbit is eccentric.
  It now solves for the real swept angle and the arrival point, and the synodic period uses mean
  motion (the instantaneous rate gave 71,888 s where the truth was 113,857 s).

- **A node that KSP moves or deletes during a coast is noticed:** `fly_burn` re-reads the node at
  ignition, aims at the node that is there now (reporting `node_moved`), gives up with a named
  `node_set(ut=...)` fix when the window has already closed, and returns `not burned` if the node is
  gone. A node 3,793 s past its start used to burn anyway.

- **MechJeb's own numbers are read back:** `mj_ascent` reports `apoapsis_check` (80 km requested and
  546 km produced, once, with nothing in the reply to show it), `settings_check` (the settings
  MechJeb says it is running against the ones sent), `stays_armed`, and `mj_status` reports
  `still_flying` — MechJeb commands the vessel until it reaches its target orbit, and a burn flown
  under it is not yours.

## 2.2.0 — 2026-11-28

### Added

- **A plan id ties a burn to the computation that chose it:** `compute_maneuver` and
  `compute_node_search` return a `plan` id, and `node_create`/`fly_burn` take it as `plan=`. The node
  is compared against the plan **at ignition** — a node edited during a long coast, or a digit typed
  by hand, refuses to burn instead of quietly going somewhere else. Tolerances are 0.05 m/s and 1 s,
  and recomputing the same plan yields the same id. Calls without `plan=` behave as before. `node_create`
  validates before adding the node, so a refused call leaves nothing behind.

- **`compute_descent` can fill itself in:** `from_telemetry=True` reads altitude, vertical and
  horizontal speed, mass and thrust off the live vessel instead of making the caller copy five
  numbers that go stale. Explicit arguments still win, and the result echoes every input with
  `inputs.sources` saying which came from where. A telemetry pass that cannot supply all five
  refuses to compute rather than guessing a mass.

- **`astra tools --json`:** prints the catalog as JSON — name, group, summary and every parameter
  with its type, required flag, default and description — for pasting a tool surface into another
  model. `-n/--name` shows one tool.

- **`node_create_args` on compute results:** `compute_maneuver` and `compute_node_search` also return
  the four numbers `node_create` takes, in that exact shape, so they pass through without being
  retyped. The plan id catches a wrong burn at ignition; not copying four floats by hand is what
  keeps it from going wrong in the first place.

### Breaking changes

- **`hohmann_to_body` refuses an eccentric parking orbit:** above e=0.05 the tool now raises instead
  of answering, because the model assumes a near-circular orbit. The burn it used to recommend for
  a 100 km × 11,406 km orbit came out at +2.6 m/s and went nowhere, and nothing in the result said
  the answer was meaningless. The hint points at `compute_node_search` with an `encounter_body`
  objective, which does solve that case. Between e=0.01 and e=0.05 the answer still comes back with
  an `eccentricity` note.

### Fixed and improved

- **`cut`/`off`/`zero` are understood as throttle specs:** `fly_until(throttle="cut")` died with
  `cannot read throttle spec 'cut'` in two logged missions; they now mean 0, the same as the number.

- **The approach law shuts down when its metric disappears:** a null or NaN metric used to return
  full throttle, which is burning blind with nothing to aim at. It now cuts the throttle and says
  so in `done()`. An infinite metric (apoapsis while still escaping) still burns, since that is the
  side the capture is approaching from.

## 2.1.0 — 2026-11-28

### Added

- **Landing gear is now checked before flight:** `design_check` reports the tip-over angle (the leg
  foot ring against the centre-of-mass height, measured on the stowed leg boxes), an engine bell that
  ends below the feet, and a hatch that opens onto a tank top or onto a heat shield. Those are the
  three ways the flown Mun landers went over after a landing the guidance had already made gentle.
  Checked on `tests/fixtures/parts_subset.json` by `test_design_check_lander_geometry`.

### Breaking changes

- **kRPC 0.8.0 (protocol v2):** the mod, the Python client and the pinned dependency move to 0.8.0
  together. Protocol v2 gives each client a single connection, so `rpc_port`/`stream_port` collapse
  into one `port` and `ASTRA_KRPC_STREAM_PORT` is gone; `krpc.current_game_scene` became
  `krpc.game_scene` (same `str(...).split(".")[-1]` mapping). Streams are unchanged in use:
  `add_stream(getattr, obj, name)` and reference-frame method streams (`v.position, ref`) both work.
  kRPC dropped `Vessel.switch_to`; vessel switching already went through the bridge, so nothing
  else moved. Verified in flight on 探月2号 with `game_status`, `telemetry` and live streams.

### Fixed and improved

- **README default language is Chinese:** `README.md` is now the Chinese text and the English one
  moved to `README.en.md`, so the GitHub front page opens in Chinese. The two files link to each
  other, and `pyproject.toml` points the package metadata at `README.en.md`.

- **Three showcase GIFs removed:** `mun_landing.gif`, `duna_landing.gif` and `launch.gif` (9.3 MB)
  sat in `docs/media/` with nothing referencing them; the footage lives in the video.

- **README rewrite:** the README adds a hero banner, a loop diagram, a video thumbnail, and a
  call-by-call excerpt of the Duna landing log. Every figure was re-checked against the flight logs.
  Two corrections: Duna took 377
  Kerbin days from launch to touchdown (329 was the planned transfer), and only the 0.86 and
  0.03 m/s Mun landings used the new predictor guidance. `scripts/showcase/readme_art.py` renders
  the artwork.

- **English showcase video (YouTube):** `make_video.py --lang en` builds the English cut from the
  same footage. It uses the narration in `storyboard.en.json` and adds English cards, HUD,
  thumbnail and chapters. Subtitles are timed word by word. The Chinese cut is unchanged, and
  `docs/video/YOUTUBE.md` has the upload notes.

## v2.0.0: the AI is the crew (2026-09-30)

A ground-up rewrite. The previous design had the AI write fixed mission programs. ASTRA 2 turns the
running game into tools, and the AI flies every mission itself as astronaut and mission control:
observe, compute, decide, act, verify. The repository contains no mission scripts.

### Flown in the game

Logs, journals and transcripts are in `docs/missions/`.

### New

### Fixed during live flights

### Requirements

KSP 1.12.5, kRPC 0.8.0, MechJeb2, ModuleManager, Harmony, Python 3.11+. Optional extra:
`media` (imageio-ffmpeg for recording).
- **Kerbin orbit and return:** the crew designed *ASTRA Orbiter 2* from the live part catalog,
  diagnosed a loss of control (nothing gimbaled), redesigned it, reached 80.3 × 79.6 km, and
  splashed down at 3.9 m/s.
- **Autonomous crew:** `astra mission` flew the same goal unattended with only the ASTRA tools and
  recovered Valentina.
- **Mun landing and return:** MechJeb ascent and trans-Mun injection, `fly_descent` landing, EVA,
  flag "ASTRA Mun Base", return and splashdown.
- **Duna (Mars) landing:** a Lambert window, two mid-course corrections, a 713 m/s capture with
  auto-staging, aerobraking, three parachutes and a powered touchdown at 1.22 m/s. EVA by jetpack hop,
  flag "ASTRA Duna Base".
- **74 MCP tools in 9 groups:** observe, compute, design, game, control, fly, autopilot, crew,
  journal. Tool reference: `docs/TOOLS.md`.
- **Stop-the-world deliberation:** the game pauses whenever a tool returns. Game time advances only
  inside reflexes (`fly_until`, `fly_burn`, `fly_warp`, `fly_descent`, MechJeb watches, crew
  actions), which run until the AI's triggers fire or a safety interlock trips.
- **Rocket design from the live part catalog:** part trees with real attach nodes, a staging and
  stage simulator, `.craft` output, and design checks for steering authority and power.
- **`fly_descent` powered landing:** a numerically integrated suicide-burn predictor with
  centrifugal relief, terrain look-ahead with peak memory, and height-first braking when retrograde
  thrust cannot hold the gate. The terminal phase hands over on speed and drift, hovers to cancel
  drift, and SAS settles the lander after touchdown. An offline closed-loop simulator and adversarial
  scenarios cover it.
- **MechJeb autopilot tools:** ascent, node executor, landing, rendezvous, docking, planner, status
  and abort. Every setting is explicit and watched with interlocks.
- **Crew tools:** EVA, walk-to (fixed steering), EVA jetpack hop (`crew_hop`,
  `crew_eva(hop_clear_m)`), flags verified through the bridge, and boarding. Where the pack cannot
  lift a kerbal off the ground (Duna gives about 0.94 g), a hop glides out from the hatch instead.
- **Filming:** `astra record` and `astra mission --record`. The bridge renders the cameras
  off-screen with asynchronous readback into ffmpeg (H.264) and records only while game time runs. It
  marks every tool call except the read-only instruments and logs telemetry per frame, and a camera director frames each phase. The
  showcase video builder is `scripts/showcase/`.
- **KspAutomationBridge 2.1.0:**
  - scene and save control from the main menu, and a full part database with geometry
  - EVA walking, hops, flags and boarding; MechJeb; the CAPCOM panel
  - pause without the ESC menu, screenshots, and the video recorder
- **Autonomous crew:** an agent crew with only the ASTRA tools, `--resume` and `--record`.
- **Knowledge:** the crew doctrine, 11 physics playbooks, and a lessons file that the crew searches
  and extends in flight.
- Attitude read from the surface frame, `Resources.density` called statically, the thrust-axis
  sign, late burns refused after `max_late_s`, and the throttle settled before pausing.
- The impact interlock is chute-aware, and `game_restore` returns to the checkpoint's scene.
- A broken part bounding box (the Mk1 pod reports ±6×10¹⁷ m) made the descent hover at 13 km.
  Vessel boxes are now built from sane per-part boxes.
- The overheat interlock compared skin temperature against the internal limit.
- kRPC's vessel list omits EVA kerbals and flags, so EVA and flag checks now use the bridge.
- Rails warp is allowed on the ground. Checkpoints and restores let physics settle around vessel
  switches and loads.
