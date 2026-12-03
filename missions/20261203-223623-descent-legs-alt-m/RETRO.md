# ASTRA 返航验收复盘与修复清单（2026-12-03）

任务：mission 20261203-223623-descent-legs-alt-m · **success**
船：探月3着陆器号（44 部件 → 分级后 39 部件）
代码：QUNIXNG/astra-ksp main = 771160c4，CI 全绿

## 一、飞行实录

| 阶段 | 结果 |
|---|---|
| 点火（control_stage 4→3，3× Size2LFB.v2） | 750 kN，正常 |
| fly_until 爬升到 10 km（attitude=keep, throttle=1） | trigger 正常收尾，alt 10012 m，vs 634 m/s |
| fly_descent 交接（touchdown 6 / terminal 150 / reserve 0.05 / drift 3 / legs_alt_m 150） | 交接后 throttle keep=1 继续烧，**级 3 在 coast 期间烧干** |
| 手动分级 3→2 | 丢级 3 空罐+5 分离器，44→39 部件 |
| 手动分级 2→1 | 点亮 2× smallRadialEngine.v2，180.8 kN / 10.3 t |
| fly_descent 重入（同参数） | coast→brake（带姿态门控）→terminal→LANDED |
| 验收 | **直立、腿 4/4 deployed、0.03 m/s、39 部件完好**，camera_look 截图确认 |

落点：海岸草地。瞬时触地速度因 MCP 60 s 超时未抓到，从 HTTP /state 轮询 `situation=LANDED` 判定成功。

## 二、修复清单（全部已推送、CI 绿、真机验证）

| # | Commit | 修复 | 验证方式 |
|---|---|---|---|
| 1 | 0870ee97 | fly_until 超时收尾带 `criterion_hints`（diverged/away/stalled/slow 四类 verdict，TriggerWatch） | 单测 2 个 + 真机爬升段正常解释判据 |
| 2 | cc84ac26 | NodeExecutor 认领分级器时重置存档持久化的 AutostageLimit（SaveAndZero/RestoreAutostageLimit） | 真机 staging 状态「停止自动分级3」→「0」 |
| 3 | cc84ac26 | mj_execute_node 在 autostage=true 时默认关 flameout 联锁 | 真机 watch 不再被 1.1 s 掐死 |
| 4 | 9dd1af4f | descent coast 前置 `brake_ready`/`brake_used` 门控（未对准不许 coast、喷过刹车不回 coast） | descent 仿真 off=0/60/90 全软着陆 |
| 5 | 9dd1af4f | impact 联锁可刹停时降级为事件 `impact_brakeable`（BRAKEABLE_FACTOR=1.3），不可刹停时 detail 给行动建议 | 单测 3 分支 |
| 6 | 9dd1af4f | descent start() 拒绝 hopeless sink（needed vs²/2h > avail (1-reserve)a_max − g 即 fail fast） | 单测 + 真机 |
| 7 | 771160c4 | legs.py `_mirror_gear`：EventToggle 部署/收起后同步 `control.gear`（旧测试契约同步改） | 单测 9 个 |

## 三、钉死结论（后续任务必读）

1. **MJ dev build（2.16 dev #2160）节点姿态环坏**：对准误差收敛停滞 ~25-30°，1° 点火门限永不满足，LEAD 永不进 BURN。同一船同一目标 kRPC 18 s 从 22° 收到 11°——勿再用 `mj_execute_node`。
2. **kRPC ap / SAS 在高速气动下翻不动船**：气动扭矩 ~3.7 MN·m ≫ 力矩轮+万向节 ~164 kN·m。上升段 nose-first 稳定，下落段 nose-first 也稳定（标枪效应），hs>300 时别指望翻转。备选：伞降（2× Mk12-R 全开 2500 m，伞本身会拉正姿态）。
3. **级 3 满油只有 ~841 m/s**：爬到 10 km 就近烧干。fly_until 交接后 `exit_throttle=keep` 会继续烧——descent coast 前先确认阶段燃料，必要时先手动分级。
4. **验收口径**：触地速度软 ≠ 成功。必须核对直立姿态、腿 stateString（`control.gear` 只是 action group）、部件数、相机截图。
5. **环境坑**：本机 kRPC `vertical_speed` 恒 0（用桥接 /state 或 velocity 自算）；桥接 /revert 有次数限制（409 后须手动）；改 serve 代码必须重启进程（杀旧进程 PiDeck 自动拉起）；杀 serve 会把游戏留在暂停态，记得 POST /pause 解除。

## 四、代价与教训

- 共损 9 艘船：4 艘 MJ LEAD 卡死坠机、2 艘 descent 不刹车、1 艘腿未放侧翻、2 艘诊断实验。revert 次数有限，桥接资格用尽后只能手动。
- 最大的方法论教训：**同一失败模式连续出现两次就停手查根因**（姿态失效被误判过 kRPC 连接、SAS 抢舵、电池，最后靠第二客户端探针逐秒抓数据才钉死气动根因）；**验收不看「速度软」要看姿态/腿/部件数**（−1.12 m/s 触地照样侧翻）。
