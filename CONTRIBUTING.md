# Contributing

Thanks for helping make VBOT robots easier to program. 欢迎参与 vbotkit。

## 贡献前

1. 读 [AGENTS.md](AGENTS.md)——工作区的安全、证据与执行位置约定对人和 Agent 同样适用。
2. 默认离线：新增测试必须**不连接真实设备**。需要设备的验证写在 `docs/verification/`，并注明
   目标设备、应用版本、执行位置和证据级别。
3. 不提交隐私数据：实机照片、音频、地图、日志、设备 IP/序列号、SSH 私钥、密码、token。
   本地跑出来的 `photos/`、`*.h265` 已被 `.gitignore` 忽略。
4. 不猜接口：路由、字段、枚举、QoS、完成条件必须来自 `release/V1.6.0` 的 Schema/文档，
   并在目标设备上按需核对。

## 开发流程

```bash
# L0：离线开发与测试（默认）
cd packages/vbotkit
PYTHONPATH=src python3 -m unittest discover -s tests

cd ../../vbot-quickstart
python3 -m unittest discover -s tests
```

改动范围建议：

| 改动 | 需要同步 |
| --- | --- |
| 新增/修改能力 | `capabilities.py`、`device/agent.py`、`device/*`、SDK 命名空间、CLI、测试、`docs/reference` |
| 修改协议帧 | `protocol.py`、`docs/architecture/protocol.md`、`PROTOCOL_VERSION`、双端测试 |
| 修改 App 对应关系 | `parity.py`、`docs/research/app-parity.md` |
| 新增应用 | `apps/<name>/`，自带 README（用途/风险/依赖/运行停止/离线测试/实机状态） |

提交信息建议使用 `feat: / fix: / docs: / test:` 前缀，并说明证据级别（离线 / 实机只读 /
实机写入 / 现场确认）。

## 报告问题

优先给最小复现：命令、退出码、错误阶段（`ssh` / `device_env` / `service_call` …）、
完整应用版本，以及脱敏后的输出。不要在公开 issue 里贴 SN、密码、私钥、原始隐私日志。

## License

提交即表示同意以 [Apache-2.0](LICENSE) 授权。
