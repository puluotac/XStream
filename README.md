# XStream · BL13HB

这里是 **BL13HB** 的开发分支。**BL16U2** 仍是[主版本（`main`）](https://github.com/puluotac/XStream/tree/main)。通用功能先在 BL16U2 开发和验证，再按需移植到 BL13HB。两站分别维护相机、电机与现场标定。

## 当前可用范围

本分支从[已验收的离线版](BL13HB/from-BL13HB/G02-04.md)起步，保留 CUDA 重建、去环、拼接和中断恢复模拟。新增 `XStream_BL13HB_DCAM.exe` 连接滨松相机，`XStream_BL13HB_OFFLINE.exe` 继续用于无硬件环境。

- **相机**　BL13HB 使用滨松 ORCA-Flash4.0 V3（C13440-20CU，USB 3.0）。点击 **Open Live** 连接并预览，支持 Snap、ROI、曝光、Timing 和 2D 采集。见[滨松版使用与实机验证](BL13HB/DCAM.md)。
- **调焦**　镜头由独立 USB 连接的 TANGO 控制，使用 SwitchBoard。调焦与样品台的网络运动控制分开。
- **运动**　现场控制器和轴映射待核实。当前构建仅允许本机运动模拟测试。

## 开发与验证

- [BL13HB 版本维护和移植流程](BL13HB/README.md) · [离线构建和测试](BL13HB/BUILD.md)
- [单次 CT 去环](docs/single_ct_ring_removal.md) · [拼接](docs/mosaic_ct.md) · [中断恢复](docs/mosaic_resume.md) · [验证记录](docs/mosaic_validation.md)
- [BL16U2 操作手册](docs/MANUAL.md)和[工程说明](docs/ENGINEERING_NOTES.md)供上游实现参考。两站硬件参数须分别验证。

原项目的许可、第三方说明和引用信息见 [LICENSE](LICENSE)、[NOTICE](NOTICE) 和 [CITATION.cff](CITATION.cff)。
