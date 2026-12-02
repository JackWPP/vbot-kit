# 建图/定位 demo（SLAM 会话 + 取证）

用途：把"建图 → 保存 → 加载 → 确认定位"串成可复现流程。脚本**不移动机器人**：
建图期间由现场操作者用 App/遥控带机器人走完场地，脚本只负责 SLAM 模式与状态取证。

## 风险与级别

- `status`/`watch` 只读（L1）：可以随时跑。
- `start`/`save`/`load` 切换共用 SLAM 会话（L2）：需要 `--allow-write`；建图时现场必须有人看护机器人。
- 地图名只允许字母/数字/下划线/连字符，长度 1..64。
- 受理 ≠ 保存完成：`save` 后要等 `map_status=READY` 且 `current_map_name` 匹配。

## 流程

```bash
export VBOT_HOST='vbot@192.168.126.2'

# 0) 只读确认当前状态
python3 apps/mapping-demo/mapping_demo.py --host "$VBOT_HOST" status

# 1) 开始建图（现场用 App 领航/遥控带机器人走场地；避开台阶与人群）
python3 apps/mapping-demo/mapping_demo.py --host "$VBOT_HOST" --allow-write start

# 2) 结束建图并保存（名字自己定，之后巡检点位表要用同一个名字）
python3 apps/mapping-demo/mapping_demo.py --host "$VBOT_HOST" --allow-write save --map-name factory_a

# 3) 加载地图并定位（必要时 --reloc）
python3 apps/mapping-demo/mapping_demo.py --host "$VBOT_HOST" --allow-write load --map-name factory_a --reloc

# 4) 等定位就绪（30s 窗口，退出码 124 = 窗口内未就绪，不代表故障）
python3 apps/mapping-demo/mapping_demo.py --host "$VBOT_HOST" watch --seconds 30
```

退出码：`0` 成功；`2` 缺参数；`10` 未授权 L2；`12` 地图名非法；`124` `watch` 超时未定位。

## 验证状态

- 离线：参数校验/授权门测试在 `packages/vbotkit/tests/test_demo_apps.py`。
- 实机：**未验证**（SLAM 模式切换、地图保存与定位质量都需要现场确认）。
