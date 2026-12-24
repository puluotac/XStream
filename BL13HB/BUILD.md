# BL13HB 离线构建与验收

本页适用于未指定 `DCAM_SDK_ROOT` 的离线构建。连接滨松相机请使用[滨松版构建说明](DCAM.md)。版本起点与移植流程见[版本维护](README.md)。请使用独立的源码和构建目录，保留已验收的离线桌面版。不要复制 BL16U2 的可执行目录、会话、Timing 或恢复记录。

采集和重建记录中的 `SOFTWARE_VERSION` 包含 `BL13HB-offline` 和配置时的 Git 提交号。切换提交后重新运行 CMake 配置。存在未提交的已跟踪文件改动时，版本号带 `-dirty`。缺少 Git 或提交历史时显示 `unknown`。

- 本分支默认自动连接已核验的 BL13HB ARIES；真实 PVCAM 链接，修正了无 PVCAM 编译时的 exposureMilliseconds 作用域。Kohzu 控制器只接受指定协议测试进程的本机回环模拟器。界面仍能看到旧相机和电机控件，不能用它采集。
- 滨松 ORCA-Flash4.0 V3 已完成独立 DCAM 枚举，离线构建不依赖 DCAM。相机接入 XStream 和运动控制器适配需分别验证，详见[现场差异](README.md#现场差异)。
- 源端 Windows 10 x64 上实测通过 15 项 CTest，包括步进和飞扫模拟、掉光恢复、CUDA 重建、去环与三维拼接。目标机须单独验收。CUDA 13.2.1、VS 2022 v143、CMake 4.2.1、Qt 6.10.1 MSVC x64、Ninja 1.12.1、OpenCV 4.12 为本轮基线。BL13HB RTX 5000 Ada 对应 SM 8.9。
- 硬盘目录 `BL13HB_Offline_Kit` 大文件不上传 Git。先核对包内摘要。按需要用 02_MSVC/VS2022 中的微软官方布局进行离线安装，参数 `--noWeb`，选择 C++ 工具、x64 MSVC 和 Windows SDK 22621。若本机已有兼容环境先复用。使用 01_Tools 中的 CUDA 本地安装程序，保留已验收的驱动，选择开发工具和 cuFFT。遵循本机软件安装、授权和重启流程。03_Camera_reference 本轮不安装。
- 将 01_Tools 中的 Qt、OpenCV、CMake 与 Ninja 压缩包解到同一短路径。Git 可用已有安装。不要套用 BL16U2 的 E 盘预设。下面示例假设依赖解到 D:\XS\tools，在新的 VS 2022 x64 Developer PowerShell、独立源码根目录执行。逐行检查错误，调整路径。使用全新构建目录，避免读取其他站点缓存。

```powershell
$t = 'D:\XS\tools'
$qt = "$t\Qt\6.10.1\msvc2022_64"
$cv = "$t\OpenCV\build"
$cuda = "$env:ProgramFiles\NVIDIA GPU Computing Toolkit\CUDA\v13.2"
$env:CUDA_PATH = $cuda
$env:PATH = "$t\CMake\bin;$t\Ninja;$qt\bin;$cv\x64\vc16\bin;$cuda\bin;$cuda\bin\x64;$env:PATH"
$env:QT_PLUGIN_PATH = "$qt\plugins"
$env:QT_QPA_PLATFORM = 'offscreen'
$env:QT_QPA_FONTDIR = "$env:WINDIR\Fonts"
Get-Command cl.exe, cmake.exe, ninja.exe, nvcc.exe
nvcc --version
cmake -S . -B build/bl13hb -G Ninja -DCMAKE_BUILD_TYPE=Release "-DCMAKE_PREFIX_PATH=$qt" "-DOpenCV_DIR=$cv" "-DCUDAToolkit_ROOT=$cuda" "-DCMAKE_CUDA_ARCHITECTURES=89" "-DCMAKE_CXX_FLAGS=/utf-8 /EHsc" "-DCMAKE_CUDA_FLAGS=-Xcompiler=/utf-8 -Xcompiler=/EHsc"
cmake --build build/bl13hb --parallel 6
ctest --test-dir build/bl13hb -N
ctest --test-dir build/bl13hb --no-tests=error --output-on-failure --timeout 480 -j 1
```

配置应出现 `BL13HB OFFLINE ONLY`。仅本机 MSVC 中文依赖解析异常时，可在新构建目录中给 cmake 加上 `"-DCT_MSVC_INCLUDE_PREFIX:STRING=注意: 包含文件: "`。测试在独立目录创建合成数据。检查总数、失败与跳过，缺少 offscreen 或 GPU 会跳过部分测试。手动看离线界面时将当前进程的 QT_QPA_PLATFORM 改为 windows，打开 `XStream_BL13HB_OFFLINE.exe`。不能据此判断真实相机、电机或现场角度已验收。不要将带离线限制的代码用于正式采集。
