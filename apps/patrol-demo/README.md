# 巡检 demo（点位表 + 拍照 + 报告）

用途：读取自建点位表，逐点 `nav.go_to`，可选拍照，输出 JSON 报告。

## 前置

1. 设备已建图并命名（`slam save --map-name factory_a`）；
2. 已加载该地图并处于 `LOCALIZATION` 且 `loc_status=TRACKING`（脚本会检查 `localization_ready`）；
3. 点位坐标来自实机建图/定位后的实测，不能猜；`route.example.json` 只是格式示例。

## 风险与级别

- 真机模式是 **L3**：显式 `--allow-motion` + 现场监护 + 急停可达。
- 报告只写 `commanded`/`failed`，因为导航接口没有"到达"终态；到达需现场或后续状态确认。

## 运行

```bash
python3 apps/patrol-demo/patrol_demo.py --check-route apps/patrol-demo/route.example.json
python3 apps/patrol-demo/patrol_demo.py --host vbot@192.168.126.2 \
  --route apps/patrol-demo/route.example.json --allow-motion --output reports/2026-12-01
```

退出码：`0` 全部受理；`8` 有点位失败；`10` 未授权；`11` 前置条件不满足；`12` 路线无效。

## 验证状态

- 离线：`packages/vbotkit/tests/test_patrol.py` 12 个用例全绿。
- 实机：**未验证**。
