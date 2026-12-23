# BL13HB · 滨松 ORCA-Flash4.0 V3

## 现场操作

使用 **XStream BL13HB 滨松版**（`XStream_BL13HB_DCAM.exe`）。窗口顶部显示 Hamamatsu 和 Motors offline。离线版仍可单独使用。启动时软件不会主动连接相机或电机。

1. 确认 C13440-20CU 已通电并通过 USB3 接入，关闭其他正在占用相机的采集程序。
2. 点击 **Open Live**，首次连接通常需要几秒钟。左上角显示实际曝光、图像大小和位深，中央显示实时投影及直方图。**Close Live** 停止取图并释放相机。
3. 初始全幅 2048 × 2048，曝光 10 ms。输入曝光后按回车或移开焦点，等状态栏显示相机读回值。曝光按相机的行时间取整。建议在 1 ms 到 10 s 内设置，实际范围以相机当前模式提供的上下限为准。
4. 输入 ROI 的 X、Y、宽、高并按 **Apply ROI**。起点与尺寸向下对齐到 4 像素，尺寸至少 4 像素且不越过传感器边界。**Reset Full** 返回全幅。
5. 选好 **Save Dir**、文件名前缀和序号，点击 **Snap**。Live 中保存最近一次显示的原始帧，关闭 Live 后则进行单次曝光。两种方式都保存 16 位单通道 TIFF。默认保存在当前用户图片目录下的 `XStream/BL13HB`。显示用的缩放、亮度和对比度不会写入原图。
6. 连拍时先在 **Timing** 页点击 **Calibrate Timing**。校准成功后进入 **2D**，选择空的保存目录，设定帧数和抽帧步长再点 **Start**。步长 2 表示从每两张原始帧中保留一张。曝光或 ROI 改动后请检查 Timing 状态。校准缓存将相机类型、读出、触发、曝光和 ROI 分开记录。
7. 请核对 `scan_manifest.json` 的完成状态、帧数、时间戳和丢帧统计。相机显示的暗场可能因自动拉伸呈颗粒状。确认光路、样品与成像质量需在现场用已知目标另行验收。

## 采集约定

- 全幅 10 ms 测试中，高速读出约 40 fps，单独使用厂商接口且不复制图像时仍观察到帧号跳变。默认使用慢速读出，实测约 30 fps。低于 3 ms 的曝光使用标准读出和相机内部 33.334 ms 周期的主脉冲。两种模式均无需外部触发线。
- 预览只更新最新帧，全幅显示上限约 10 fps。2D 按相机帧号从环形缓存顺序读出，再执行指定的抽帧步长。缓存溢出、帧号不连续、时间戳倒退或写入失败会报告错误。保留现有采集记录的兼容字段。DCAM 只提供单个设备时间戳，换算为纳秒存入 `BOF_TIMESTAMP_NS`，未提供的 `EOF_TIMESTAMP_NS` 为 0，不应据此计算曝光时间。
- 短序列使用至少 128 帧的内存池，长序列最多 7000 帧。全幅单帧 8 MiB，请为长序列留足内存和本地磁盘空间。可通过 Save Path 选择数据盘。
- 界面和采集管线复用原有 Qt 消息类型，若干内部类型名仍带 Pvcam 前缀。滨松版编译并链接 DCAM 后端，无需 PVCAM。Kohzu 现场连接保持关闭。Step、Fly 和 Mosaic 的真实运动流程、同步外触发和光路未验收。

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

正常桌面运行时使用 Windows Qt 平台，勿沿用自动化测试的 offscreen 环境。部署时只带应用程序、Qt 平台插件、OpenCV、CUDA 运行库和相关许可证。DCAM 运行库由本机驱动安装程序提供。
