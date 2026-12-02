# 跟随 demo（UWB 主人标签）

用途：把"安全帽上的主人标签"变成可运行的跟随会话：读取 `status/uwb/uwb_ranging`，
由 `vbotkit.follow.FollowSupervisor` 状态机决策，只在需要时调用 `follow.set`。

## 风险与级别

- 真机模式是 **L3**：需要用户对本次操作明确授权、现场监护、平整开阔场地、可触及电源键。
- 本 demo 自己不写速度；失联时先 `DEGRADED`，超过 `--stop-after`（默认 3s）才停止跟随。
- `stop` 是软件停止序列，**不是急停**。

## 运行

```bash
# 离线验证状态机（不连设备，输出明确标注 SIMULATION）
python3 apps/follow-demo/follow_demo.py --simulate

# 真机（先确认设备 IP 与应用版本；互动前先读状态）
python3 apps/follow-demo/follow_demo.py --host vbot@192.168.126.2 --allow-motion

# 只观察、不开启跟随（不传 --allow-motion 会被拒绝，这是故意的）
python3 apps/follow-demo/follow_demo.py --host vbot@192.168.126.2
```

参数：`--mode FOLLOWING|ACCOMPANY`、`--max-distance`、`--hard-stop-distance`、`--interval`、`--duration`。

## 停止

`Ctrl+C`：若正在跟随会尝试下发 `target_state=0` 再退出。终端关闭不等于设备已停，
必须现场确认姿态与标签状态。

## 验证状态

- 离线：状态机 10 个用例（`packages/vbotkit/tests/test_follow_supervisor.py`）全绿。
- 实机：**未验证**。
