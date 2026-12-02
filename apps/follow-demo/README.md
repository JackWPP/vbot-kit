# 跟随 demo（UWB 主人标签）

用途：把"安全帽上的主人标签"变成可运行的跟随会话。读取 `status` / `uwb` /
`uwb_ranging`，由 `vbotkit.follow.FollowSupervisor` 决定开或停，只在需要时调用
`follow.set`。

绕行是同一条会话上的另一层（`vbotkit.detour.FollowDetourSession`）：官方跟随被 T0
停在障碍前、侧面又有空时，给出一个机体坐标绕行点，用 `NAV_TO_POINT`（`goal_frame=local`）
交给官方导航，到位后再交回 `FOLLOWING`。不写 `/vel_cmd`，也不关 T0。

## 风险与级别

- 真机模式是 **L3**：需要用户对本次操作明确授权、现场监护、平整开阔场地、可触及电源键。
- 本 demo 自己不写速度。失联时先 `DEGRADED`，超过监督器的 `stop_after_s`（默认 3s）才停止跟随。
  绕行过程中一旦离开 `FOLLOWING`（标签掉线、姿态不对），立刻 `target_state=0`，不把绕行点走完。
- 官方跟随没有 deadman。`--heartbeat-timeout` 大于 0 时，本进程每拍刷新心跳，超时就下发停止。
  这是留给以后手持端的钩子；进程被掐断时，狗上的官方跟随不会因此停下。
- `stop` 是软件停止序列，**不是急停**。
- `pre_check=true` 只做准备，不会进入跟随（2026-12-02 实机结论）。本 demo 真正开启时发
  `pre_check=false`。

## 运行

```bash
# 离线状态机：降级 / 停止（不连设备，输出标注 SIMULATION）
python3 apps/follow-demo/follow_demo.py --simulate

# 离线绕行仿真：前方料箱应绕开，左右都堵 / 丢标签 / 心跳丢失应停下
python3 apps/follow-demo/follow_demo.py --simulate-detour

# 真机（先确认设备 IP 与应用版本；互动前先读状态）
python3 apps/follow-demo/follow_demo.py --host vbot@192.168.126.2 --allow-motion

# 只观察、不开启跟随（不传 --allow-motion 会被拒绝，这是故意的）
python3 apps/follow-demo/follow_demo.py --host vbot@192.168.126.2
```

参数：`--mode FOLLOWING|ACCOMPANY`、`--max-distance`、`--hard-stop-distance`、
`--interval`、`--duration`、`--heartbeat-timeout`。

对应测试：

```bash
cd packages/vbotkit
PYTHONPATH=src python3 -m unittest tests.test_detour tests.test_follow_supervisor tests.test_demo_apps -v
```

## 这层在真机上做什么、不做什么

会做：沿用原来的跟随监督（站立、标签在线、距离和置信度）。命令仍然是 `follow.set`。

不会做：当前真机循环**不采样雷达**。没有机体点云时，绕行层不会改道，行为与只开跟随相同。
`/lidar_points` 的字段和坐标系还没在这台狗上核对，所以没有新增设备能力。

仿真里的圆会绕开料箱，只证明决策和测试替身一致。`NAV_TO_POINT` 在 2026-12-02 的实机上
是"受理后动一下就停"，不能把仿真图看成狗已经会绕。

## 停止

`Ctrl+C`：若正在跟随或绕行，会尝试下发 `target_state=0` 再退出。终端关闭不等于设备已停，
必须现场确认姿态与标签状态。

## 验证状态

- 离线：`tests/test_follow_supervisor.py` 覆盖原状态机；`tests/test_detour.py` 覆盖
  "挡住要绕、两侧都堵则让给 T0、丢标签则停、心跳超时则停、不写速度"。
  记录见 [docs/verification/2026-12-02-detour-offline.md](../../docs/verification/2026-12-02-detour-offline.md)。
- 实机跟随：2026-12-02 用 SDK 手工确认过 `FOLLOWING` 会走到标签附近。**本 demo 的 live 路径当天没跑。**
- 实机仍待现场：头盔/口袋 UWB、边建图边跟随、`NAV_TO_POINT` 到任意点、真实障碍绕行、
  雷达坐标系与 UWB 角度符号。
