# 跟随绕行的离线验证（2026-12-02）

范围：`vbotkit.detour` 与 `apps/follow-demo --simulate-detour`。本次**没有连接机器狗**。
合成轨迹不是传感器读数，也不能当成"实机已经会绕开障碍"。

## 1. 这次做了什么

官方 `FollowMode.FOLLOWING` 把人的方向交给本体。T0 在指令路径被挡住时会停，而且没有
公开的避障开关。绕行层叠在 `FollowSupervisor` 上面：

1. 已经在跟随，位姿在约 1 秒内几乎不动，去标签的线段被已知障碍挡住，侧面有足够空隙。
2. 选一个机体坐标绕行点（+x 前、+y 左）。调用方用 `follow.set` 下发
   `mode=NAV_TO_POINT`、`goal_frame=local`、`pre_check=false`。
3. 仿真里的圆走到该点附近后，交回 `FOLLOWING`。
4. 标签掉线、姿态不对、急停，或启用了手持心跳却超时：下发 `target_state=0`，不把绕行点走完。
5. 左右都近、或者这帧没有点云：不编造空隙，把"停住"留给 T0。

决策对象里 `writes_velocity` 和 `bypasses_t0` 固定为 false。仿真里的 `drive_toward`
只是测试替身：前瞻碰到障碍就把整步速度记为 0，不会自己改道，也不能部署到狗上。

MiniCPM-RobotTrack 只写在 `FUTURE_WORK` 里，状态是 `not_integrated`。没有依赖，也没有下载。

## 2. 怎么复现

```bash
cd packages/vbotkit
PYTHONPATH=src python3 -m unittest tests.test_detour tests.test_follow_supervisor tests.test_demo_apps -v

# 或者直接看仿真图（R 机器人，T 标签，# 障碍，+ 走过）
python3 apps/follow-demo/follow_demo.py --simulate-detour
```

两条命令都不需要 `VBOT_HOST`。`--simulate-detour` 即使带了 `--host` 也不会去连。
真机入口没变：不带 `--allow-motion` 仍退出码 10。

通过时期望：

| 剧本 | 期望 |
| --- | --- |
| `pallet_no_detour` | 只有 FOLLOWING，停在料箱前，离标签大约 2 m |
| `pallet_detour` | 至少一次 NAV_TO_POINT，然后回到 FOLLOWING，最终离标签小于 0.75 m，且圆没有进障碍 |
| `corridor_t0` | 左右墙都在，不下发绕行，也穿不过去 |
| `tag_loss` | 掉线后 `target_state=0`，不发绕行 |
| `heartbeat_loss` | 心跳超时后停止，不越过料箱 |

## 3. 这次不能说明的事

- 实机绕行。`NAV_TO_POINT` 在同日实机记录里是"服务受理，动几下就停"。仿真里的圆会走到
  绕行点，只说明决策和测试替身一致，不说明狗会走。
- `/lidar_points` 没有接进设备能力。点云字段和坐标系要在目标狗上核对后才能采样。
  真机跟随循环目前不带点，因此**不会**在狗上自动绕行。
- UWB `angle` 的正负号没有实机标定。本模块把正值当成机体左侧，只用于挑选左右；
  下发的 `yaw` 固定为 0，避免把没核对过的符号写进导航航向。
- `goal_frame=local` 的 x/y 在这里按 ROS 机体坐标解释（+x 前、+y 左）。服务文档只说
  默认是 local，轴向要在目标狗上核对后才能把绕行点当成真实的左/右。
- 头盔/口袋标签、边建图边跟随、`NAV_TO_POINT` 到任意目标点，仍然要单独的现场会话。
- 官方跟随没有 deadman。`--heartbeat-timeout` 只在这个进程还活着、而且调用方刷新心跳时
  才能发停止。SSH 突然断开时，狗上的官方跟随不会因为本进程消失而停。
