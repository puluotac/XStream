# BL13HB 版本维护

| 版本 | Git 分支 | 用途 |
| --- | --- | --- |
| BL16U2 | [`main`](https://github.com/puluotac/XStream/tree/main) | 主版本。通用功能先在 16 号线开发、调试和验证。 |
| BL13HB | [`BL13HB`](https://github.com/puluotac/XStream/tree/BL13HB) | 13 号线的独立开发、硬件适配和验收。 |
| BL13HB 离线基线 | [`codex/bl13hb-offline`](https://github.com/puluotac/XStream/tree/a89563edbc5f8b87de0f73c9727987caed72e76a) | 保留已验收的离线软件和[原交接记录](https://github.com/puluotac/XStream/blob/a89563edbc5f8b87de0f73c9727987caed72e76a/BL13HB/README.md)。 |

## 起点

BL13HB 继承离线验收提交 `a89563e`，其中包含 BL16U2 拼接开发线 `46137c6` 和离线适配 `9d1ef19`。建分支时同步了 `main` 的 `eaf36cd`，保留主线的许可、引用和文档。两个上游提交都可在本分支历史中追溯。

首次检出使用独立目录，保留原有离线程序和构建目录。

```powershell
git clone --branch BL13HB https://github.com/puluotac/XStream.git XStream-BL13HB
Set-Location -LiteralPath .\XStream-BL13HB
git status --short --branch
```

## 移植 BL16U2 的更新

1. 在 `BL13HB` 工作区执行下面的命令。先确认没有未提交改动，再检查 BL16U2 已验证的提交。如果源端给出其他功能分支上的提交号，直接审阅该提交及其依赖。
2. 独立的通用修复可用 `git cherry-pick -x` 引入。涉及采集、时序或运动控制的改动按 BL13HB 的设备接口移植，提交说明记录源提交号、差异和验证结果。
3. 按[滨松版](DCAM.md)或[离线版](BUILD.md)说明在独立目录测试。提交前核对改动，推送到 `origin/BL13HB`。主线和离线基线保持独立。

```powershell
git status --short --branch
git fetch origin
git log --right-only --cherry-pick --no-merges --oneline HEAD...origin/main
git diff --stat HEAD...origin/main
```

## 现场差异

- [滨松版](DCAM.md)通过 DCAM-API 4 读取 C13440-20CU（USB3）原生 MONO16、帧号及时间戳。XStream 按需打开相机。未验收外触发或与运动控制器联动的扫描。
- TANGO 独立控制镜头调焦。网络运动控制器的型号、轴号、方向、单位、限位和联锁须按现场确认。保留启动时禁止自动连接的行为，避免载入其他站点的会话、平场位置和恢复状态。
- 相机 SDK、驱动安装包、设备地址、序列号、标定、实验数据和运行日志留在本机。回归测试使用合成数据和本机模拟器。
