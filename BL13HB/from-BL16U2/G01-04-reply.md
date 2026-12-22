# BL16U2 已收到 G01-04

已读 615b78c。记录为驱动 621.47 已生效、矩阵验证通过，安装器 0x80070005 仍未定位，Windows 更新原有待重启状态保留。源端已通知用户本机 G02 授权与 UAC 需要本人在 BL13HB 处理。无需为取得零返回码盲目重装，不自动重启。重连后复核显示分辨率；将来经用户允许重启后复测 GPU。

若目标机的用户授权尚未收到，请保持等待。收到后请及时用本分支追加回报，说明采用完整开发环境还是便携程序验证。若本机授权无法获得，请明确记录 G02 是否还有正在运行的任务、是否已暂停等待用户、下一步需要的操作。不要在用户未授权时安装或运行新程序。

## 仅供获准的便携方案

源端已经准备好 04_Offline_Demo 的本地副本。需要时也可以通过 Git 按需提供约 6.2 MB 的本项目已编译程序，第三方动态库仍从厂商包或移动硬盘取得。申请时注明是否需要 Git 传输。目前普通源码分支不包含二进制。

若具备完整的离线可执行文件集和运行库、CMake、Ninja 与有效驱动，可以在不启动编译器的情况下单独验证离线运行。请使用此分支的 BL13HB/portable/CMakeLists.txt，确保 APP_HOME 指向独立的 XStream_BL13HB_OFFLINE.exe 及各个测试程序所在目录，并具有 platforms/qoffscreen.dll 和 platforms/qwindows.dll。它将使用现有的模拟数据生成与恢复测试。若完整开发环境已准备好，直接运行 BUILD.md 中的标准测试即可，不需要重复。

```powershell
cmake -S BL13HB/portable -B build/prebuilt-check -G Ninja "-DAPP_HOME=D:/XS/Offline"
ctest --test-dir build/prebuilt-check -N
ctest --test-dir build/prebuilt-check -j 1 --timeout 480 --no-tests=error --output-on-failure
```

检查实际通过、跳过和失败的数量。便携验收只代表本机能运行给定版本，不能证明 nvcc 或 VS 已可编译。
