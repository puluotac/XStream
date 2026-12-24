# BL13HB · 滨松 ORCA-Flash4.0 V3

## 七轴台 S7

软件启动后会自动连接 ARIES 1，并检查身份、七轴位置和速度表 0 / 系统参数。全部七轴检查通过后，界面自动开放移动操作，左侧状态显示 **Motion enabled · 7/7 checked**。连接或检查不完整时保持锁定，可点击 **Connect S7** 重试。**Lock motion** 会停止本软件发送新的运动命令，不是机械锁或急停。速度表 0 参数只读沿用电机存储值。

| 轴 | 通道 | 轴号 | 每步 | EPICS 软限位 | 表 0 起速 / 运行速度（step/s） | 加速 / 减速（s） |
| --- | --- | ---: | ---: | ---: | ---: | ---: |
| X90 | CH11-2 | 22 | 0.5 μm | ±5000 μm | 800 / 4000 | 0.10 / 0.10 |
| X0 | CH11-1 | 21 | 0.5 μm | ±5000 μm | 800 / 4000 | 0.10 / 0.10 |
| R | CH5_1 | 9 | 0.0025° | ±361° | 800 / 4000 | 0.50 / 0.50 |
| U | CH4_1 | 7 | 0.0008°/step | ±1° (±1250 step) | 476 / 952 | 0.10 / 0.10 |
| V | CH4_2 | 8 | 0.0007°/step | ±0.9996° (±1428 step, inside EPICS ±1°) | 597 / 1194 | 0.10 / 0.10 |
| Z | CH10_1 | 19 | 0.1 μm | ±25000 μm | 1600 / 8000 | 0.10 / 0.10 |
| Y | CH10_2 | 20 | 5 μm | ±150000 μm | 40 / 200 | 0.10 / 0.10 |

**Speed** 显示 ARIES 速度表 0。运动前重新核对速度表和 SYS 参数，程序不改写表。**Motion** 返回位置页。

**U、V 的 EPICS 设定。** 按你提供的 BL13HB / 13 线界面，U 为 0.0008°/step，V 为 0.0007°/step。本版直接使用这两个值，不用其他站点的 MRES。RDP 的原始计数与这两个比例换算出的角度显示。这是你提供的 13 线 EPICS 分辨率设定，按截图中四位小数直接使用，不采用其他站的推算值。U 的 ±1° 对应 ±1250 step。V 的 ±1°换算不是整数，V 界面把可下发范围收在 ±1428 step，即约 ±0.9996°，避免取整后越界。控制器原始速度表 0 仍是本次核对的独立读数，本版只调用、不写表。每次移动前再次核对速度表。RTB0 速度和 EPICS 界面速度并不完全一致，本版保留 RTB0 值，不用它反推 MRES。

**R 坐标。** 你已在实验棚确认当前转台实物位置就是 0°，控制器回读为 0 step。以该位置作为已确认机械零位，不依赖 At Home 标志。应用与 EPICS 软限位按 −361° 到 +361°，其中 ±360°扫描位置位于限位内。你已确认 13 线转台可连续旋转。正负方向先沿用当前 Pos 坐标约定，采集角度、投影顺序与重建角度保持一致。

R 的正负方向可以沿用当前 Pos 坐标，不必先认定物理上的顺时针或逆时针。但采集时命令角度、投影顺序和重建角度必须一致，最终须通过单次成像核验重建方向。

**X0、X90 的软件限位。** 按 EPICS 中 ±5000 μm 限位，分别按 0.5 μm/step 换算为 ±10000 step。普通绝对移动、相对移动、CT 和拼接移动发送前检查当前位置及目标，越界即拒绝。它只约束此版本 XStream 发出的命令，不写入 ARIES，也不限制其他 EPICS 控制端。计数和零点失准仍可能导致坐标判断与实物位置不同。连接时默认只读，启用运动前确认接线、现位置和行程。软件 Stop 依赖通信，不代替现场急停。
## 现场操作

使用 **XStream BL13HB**（`XStream_BL13HB_DCAM.exe`）。窗口标题显示 Hamamatsu 和 S7 / ARIES。桌面正常启动时不主动连接设备。

1. 确认 C13440-20CU 已通电并通过 USB3 接入，关闭其他正在占用相机的采集程序。
2. 点击 **Open Live**，首次连接通常需要几秒钟。左上角显示实际曝光、图像大小和位深，中央显示实时投影及直方图。**Close Live** 停止取图并释放相机。
3. 初始全幅 2048 × 2048，曝光 10 ms。输入曝光后按回车或移开焦点，等状态栏显示相机读回值。曝光按相机的行时间取整。全幅建议在 1 ms 到 10 s 内设置，实际范围以相机当前模式提供的上下限为准。
4. 输入 ROI 的 X、Y、宽、高并按 **Apply ROI**。起点与尺寸向下对齐到 4 像素，尺寸至少 4 像素且不越过传感器边界。**Reset Full** 返回全幅。
5. 选好 **Save Dir**、文件名前缀和序号，点击 **Snap**。Live 中保存最近一次显示的原始帧，关闭 Live 后则进行单次曝光。两种方式都保存 16 位单通道 TIFF。默认保存在当前用户图片目录下的 `XStream/BL13HB`。显示用的缩放、亮度和对比度不会写入原图。不同实验请换保存目录或前缀，避免 Snap 同名覆盖。
6. 连拍时先在 **Timing** 页点击 **Calibrate Timing**。校准成功后进入 **2D**，选择空的保存目录，设定帧数和抽帧步长再点 **Start**。步长 2 表示从每两张原始帧中保留一张。曝光或 ROI 改动后请检查 Timing 状态。校准缓存将相机类型、读出、触发、曝光和 ROI 分开记录。
7. 请核对 `scan_manifest.json` 的完成状态、帧数、时间戳和丢帧统计。相机显示的暗场可能因自动拉伸呈颗粒状。确认光路、样品与成像质量需在现场用已知目标另行验收。

## 全幅 16 位 CT 的行时序

- **CT16** 保持 2048 × 2048、1×1、MONO16 和 Normal Area。全幅使用标准扫描，普通模式从中央两行同时向上、下逐行曝光。行间隔由相机回读。全幅最早、最晚两组行的起始时间相差约 1023 个行间隔。该值是按行时序估算的时间差，和 USB 传输间隔、DCAM 报告的读出时长、单行曝光时间分别记录。
- **本机 USB3** 在全幅 10 ms、不限速约 40 fps 时出现过跳号。CT16 全幅曝光短于 33.334 ms 时使用内部主脉冲，周期取 33334 µs 和 DCAM 最小触发间隔向上取整加 100 µs 两者中的较大值。实测 10 ms 时约 30 fps，24 ms 时约 29.22 fps。曝光达到 33.334 ms 后采用标准扫描内部自由运行，曝光本身限制帧率，35 ms 时实测约 28.57 fps。模式切换处的帧率可能不连续，应以 Timing 实测为准。
- **裁剪 ROI** 维持旧策略，曝光达到 3 ms 使用低噪声慢扫，低于 3 ms 使用标准扫描配内部主脉冲。更换 ROI、曝光、扫描速度、接口或相机后须核对 Timing，并按当前设置重新采集平场与暗场。CT16 仅适用于已验证的 USB3 路径。
- **Timing** 显示实际曝光、帧周期、帧率以及按当前 ROI 估算的行间时间差。悬停 Readout 可看行间隔和主脉冲周期。时间戳由相机生成，设备属性没有确定其对应的物理事件。设备帧号用于检查丢帧，设备时间戳用于计算间隔。若实测脉冲帧间隔偏离设定超过 100 µs，校准或连续采集会报错，即使帧号仍连续。
- **Fly Check** 用实际曝光加最早与最晚行之间的时间差作为整幅的保守运动窗口，再按允许的 Edge Blur px 限制规划转速。全幅 10 ms、180°、1080 张、1 px 时，预计步长 2、约 2.5°/s，匀速段约 72 s。行间角度差估计为转速乘行间时间差。该模型只限制运动量，不校正已有投影，也不验证相机和转台的绝对同步。
- 公开资料见[原厂手册 v1.9](https://www.hamamatsu.com/content/dam/hamamatsu-photonics/sites/static/sys/en/manual/C13440-20CU_IM_En.pdf) 第 11-1、11-7 和 14-1 节及[技术资料](https://www.hamamatsu.com/content/dam/hamamatsu-photonics/sites/documents/99_SALES_LIBRARY/sys/SCAS0134E_C13440-20CU_tec.pdf) 第 5、13 页。

## 采集约定

- 全幅预览更新上限约 10 fps。2D 按设备帧号依次读取，再按步长保留。缓存溢出、帧号不连续、时间戳倒退或写入失败会报告错误。
- 清单中 `DEVICE_TIMESTAMP_US` 是相机给出的秒和微秒合并的值。兼容字段 `BOF_TIMESTAMP_NS` 是该值乘 1000，不能据字段名假定曝光起点或纳秒精度。`EOF_TIMESTAMP_NS` 为 0 表示缺失。`TIMESTAMP_MS` 是主机准备复制图像时的系统时钟。请使用 `TIMING_CALIBRATION.ACTUAL_EXPOSURE_MS` 查看曝光回读值，使用 `ORCA_READOUT` 查看行间隔、读出时间、最小触发间隔和实际主脉冲周期。
- 短序列使用至少 128 帧的内存池，长序列最多 7000 帧。全幅单帧 8 MiB，请为长序列留足内存和本地磁盘空间。可通过 Save Path 选择数据盘。
- 界面和采集管线复用原有 Qt 消息类型，若干内部类型名仍带 Pvcam 前缀。滨松版编译并链接 DCAM 后端，无需 PVCAM。Kohzu 可手动连接，默认只读。Step、Fly 和 Mosaic 的真实运动流程、同步外触发和光路未验收。

## 构建和手动测试

使用[离线版构建说明](BUILD.md)中的 x64 开发环境和依赖变量。另行安装滨松 USB3 驱动和 DCAM-API，按许可将 SDK4 解压到本机，变量应指向含 `inc/dcamapi4.h`、`inc/dcamprop.h` 和 `lib/win64/dcamapi.lib` 的目录。SDK、设备配置、图像与日志都留在现场。

```powershell
$dcam = 'D:\SDK\dcamsdk4'  # 改为本地路径
cmake -S . -B build/dcam -G Ninja -DCMAKE_BUILD_TYPE=Release "-DDCAM_SDK_ROOT=$dcam" "-DCMAKE_PREFIX_PATH=$qt" "-DOpenCV_DIR=$cv" "-DCUDAToolkit_ROOT=$cuda" "-DCMAKE_CUDA_ARCHITECTURES=89" "-DCMAKE_CXX_FLAGS=/utf-8 /EHsc" "-DCMAKE_CUDA_FLAGS=-Xcompiler=/utf-8 -Xcompiler=/EHsc"
cmake --build build/dcam --parallel 6
ctest --test-dir build/dcam --no-tests=error --output-on-failure --timeout 480 -j 1
```

常规 CTest 使用模拟数据。以下两项显式测试会占用一台真实 C13440-20CU，请逐项运行。界面测试需要一个尚不存在的本地目录，并写入相机图像和运行记录。

```powershell
cmake --build build/dcam --target ct_dcam_camera_test
$env:QT_FORCE_STDERR_LOGGING = '1'
& .\build\dcam\ct_dcam_camera_test.exe --use-connected-orca
$run = Join-Path $env:TEMP ('ORCA-' + [guid]::NewGuid().ToString())
Start-Process -FilePath (Resolve-Path .\build\dcam\XStream_BL13HB_DCAM.exe) -ArgumentList ('--dcam-ui-test "' + $run + '"') -Wait -WindowStyle Hidden
Get-Content (Join-Path $run 'ui-result.txt') -TotalCount 1
```

将 `--dcam-ui-test` 换为 `--dcam-ui-test-1080` 可以实测 1080 张全幅、步长 1 的静态 2D 写盘，至少需要 8.5 GiB 输出空间。两项界面测试均只查看 Fly 规划，永不启动电机。

正常桌面运行时使用 Windows Qt 平台，勿沿用自动化测试的 offscreen 环境。部署时只带应用程序、Qt 平台插件、OpenCV、CUDA 运行库和相关许可证。DCAM 运行库由本机驱动安装程序提供。

## S5 五轴台与左下角电机组切换

左下角 ARIES 电机区提供 **S7** / **S5** 两个按钮，点击切换轴组，运动、位置、软限位、速度表查看和停止操作沿用同一套控件。软件启动自动连接 ARIES 1，并检查两组共十二个轴的位置、table 0 和 SYS 参数。全部检查通过后，当前选中组显示 Motion enabled。切换轴组不会发送电机运动命令，任一轴运动中不允许切换。CT 扫描功能仍使用 S7 轴。

| 轴 | 通道 | ARIES 轴号 | EPICS 分辨率 | 软限位 | ARIES RTB0 起步/运行速度 | 加减速 |
| --- | --- | ---: | ---: | ---: | ---: | ---: |
| S5_V | CH3_1 | 5 | 0.0006°/step（caget） | ±5° | 1333 / 3333 step/s | 0.50 / 0.50 s |
| S5_U | CH2_2 | 4 | 0.000706°/step（caget） | ±5° | 1133 / 2833 step/s | 0.50 / 0.50 s |
| S5_Y | CH3_2 | 6 | 5 μm/step | ±150000 μm | 100 / 600 step/s | 1.00 / 1.00 s |
| S5_Z | CH9-1 | 17 | 0.10 μm/step | ±25000 μm | 1600 / 5000 step/s | 0.50 / 0.50 s |
| S5_R | CH9_2 | 18 | 0.00008°/step（caget） | ±361° | 25000 / 125000 step/s | 0.50 / 0.50 s |

S5 的 table 0 和 SYS 参数于本次接入前只读核对。运动时保持电机内存储值，不重写 table 0。S5 轴 6 当前回读 231 pulse（1155 μm），轴 5 为 -517 pulse（-0.31020°），轴 17 为 107400 pulse（10740 μm）。S5 轴 4 和 18 当前回读为 0。S5_R 的 caget MRES 为 0.00008°/step（12500 step/°），EPICS 面板会四舍五入显示为 0.0001°/step。旧软件换算 10000 step/° 时，输入 10°对应 100000 step，按精确 MRES 只走 8°。新版按 12500 step/°换算。位置和状态记录见 S5 五轴只读核对 TXT。
## 光栅尺联动

关闭 Live，设置曝光、ROI、Save Dir 和 Snap 编号，点击相机下方的 **光栅联动**。打开桌面 **光栅尺联动 XStream**，可选原位单拍，或核对行程后开始步进。每个位置稳定后新曝光一张，文件与位置记录确认保存后才走下一步。每轮建独立目录，不经 GitHub。原独立程序请勿同时控轴。取消联动不会制动正在执行的移动。详见光栅尺控制程序包内的《XStream 联动说明》。
