# 大视场局部 CT 拼接（Mosaic）

## BL16U2 当前流程

1. 在左侧 Mosaic 填写 X0、X90、Z 的起点、带符号步距、位置数以及标定像素尺寸。位置数包括起点。两张预览使用同一组 Z 高度。
2. 预览分别在起始角和起始角加 90° 拍摄。每个方向先拍一张平场，拍到样品投影后在空闲的右侧图窗逐步显示 X0/Z、X90/Z 拼图和已拍数量。完成后输出 R0、R90 的拼图和诊断记录。正常结束时返回设定起点。
3. 正式采集选择步进或飞扫，启动时冻结本组 CT 重建参数。每块写盘并校验完毕即进入现有重建队列，后续采集可与单块重建并行。各块独立估算 COR，采用 OfflineFBP、两侧各外扩 256 像素、Taper 为 0，写出未拉伸的 float32 TIFF。
4. 全部单块重建完成后，在右侧 Mosaic Recon 选择正式采集的 `mosaic_manifest.json`，填写拼接 R，点击 `Start Mosaic Recon`。输出位于清单旁的 `MosaicRecon_R数值`。已有输出、重启或需要补算时，使用「检查并继续重建、配准和拼接」。
5. 正式采集的步进和飞扫均启用原始图像掉光检查。掉光、中断或需要返工时，选择左侧「检查并续采 / 指定整套补拍」。详见[断点恢复与掉光检查](mosaic_resume.md)。

预览只在 16 位平场中至少 99% 的像素灰度不超过 1024 时按接近无光中断。饱和点不触发中断，平场零值处保留对应样品像素的原灰度。原始 TIFF 不变。缺文件、尺寸或格式错误仍会中断。若拍平场时中断，Y 不会自动回位，重新预览前需确认样品位置。正式 CT 的掉光检查独立执行。

单块重建写完后，后台开始匹配已完成的邻块。后续采集和单块重建照常进行。开始正式拼接时，程序复用半径、切片和重建记录均匹配的观察结果，补算剩余邻接关系，再对全网格统一求解。改 Alpha 或去环参数后，程序检查 COR 等几何参数，并在每对邻块的多个高度抽查已有配准。抽查失败会重新配准。

### 切片坐标与网格

切片列向右、行向下递增，层号跟随探测器行号。实时和离线 FBP 均按探测器横向单位矢量反投影。相对探测器中心的横坐标为 `x cos(θ) + y sin(θ) + COR`。旧离线内核用了射线方向，修正后对应旧切片顺时针旋转 90°。原始投影和层序无需旋转。

| 电机正向 | 特征在图像内的移动 | 该块在拼接体中的原点 |
| --- | --- | --- |
| X0，R=0° | 向右 | 向左，列号减小 |
| X90，R=90° | 向右 | 向上，行号减小 |
| Z | 向上 | 向更大的层号移动 |

`src/core/common/SliceGeometry.h` 集中维护方向常量。程序用 `ACTUAL_CONTROLLER_UM` 减 `ORIGIN_CONTROLLER_UM`，按 `(-ΔX0, -ΔX90, +ΔZ) / PIXEL_UM` 计算位置。旧清单中的方向、旋转角、预先保存的体素坐标不会覆盖实测位置。小数位移保留到融合时插值。

`IX/IY/IZ` 是从零开始的网格下标。空间编号按 `1 + IX + nx × (IY + ny × IZ)` 计算。2×2×2 的采集顺序为 1、2、4、3、7、8、6、5。正式拼接依据机械位置放置，文件列表、蛇形先后和显示位置分别处理。X0 为正步距、X90 为负步距时，第一高度的图像上排为 2、1，下排为 4、3。

### 正式拼接的微调

1. 以网格下标查找 X0、X90、Z 的相邻块，按实测机械位置预测有效圆和高度的交叠。单高度任务沿用 XY 平移和绕图心的小角度旋转。多高度任务在共同高度上取最多五组样本，归一化互相关同时搜索 XY 和 Z 位移。
2. 每对块在可信圆内部匹配多个窗口，剔除空白、搜索边界、多峰歧义以及缺少空间一致性的结果。全局求解同时处理所有邻接约束，固定每组最靠前的空间下标。Huber 损失降低大残差点的权重，闭环使相邻位置和旋转共同收敛。
3. 多高度任务以含 Z 平移的模型为基础，逐组留出高度，比较刚体、相似变换和一组所有块共用的几何校正。共用校正描述随局部层号和离轴距离变化的微小尺度差及 Z 弯曲。它只在图连通、跨高度样本充分、变换幅度受限且留出层改善时应用。界面根据当前体数据重新估计坐标。同一采集的 Alpha 或 R 对照，可在命令行指定已验收的拼接记录，将变换锁定。
4. 匹配不足时，已经匹配的其他邻居可间接约束位置。独立的连通组各自使用机械锚点，孤立块按机械位置摆放。结果记录应用的模型、各边置信度与残差、Z 补偿和变换。若记录包含 `GEOMETRY_CORRECTION`，先用共用校正修正局部坐标，再应用该块的 `LOCAL_TO_OUTPUT_XYZ`。

### 覆盖与接缝

- 右侧默认 R 为 1600 px，可手动修改。程序以三线性插值采样，在有效圆与轴向边界羽化，归一化权重后写出原灰度范围的 float32 TIFF。读图、融合和按层存图可以同时进行。程序按可用内存限制队列和切片缓存，大画布按行分块。可用时使用 CUDA 处理融合，也可回退 CPU。重建记录包含各阶段耗时、等待、缓存和实际使用的计算路径。
- 规则矩形网格的交界中心需满足 `R > hypot(Δ列, Δ行) / 2`。边界点的权重为零。两轴等步距 1456 µm、像素 0.65 µm 时，每步 2240 px，中心阈值为 1583.92 px。R=1540 时有菱形缺口。输入 R=1600，宽度 3200 时有效半径为 1599.5 px。
- Z 向名义重叠层数为 `探测器高度 − |Z 步距| / 像素尺寸`。2700 行、0.65 µm 和 1230.5 µm 对应约 807 层。左侧会显示名义覆盖。拼接后以校正的位置估算 XY 邻边、四块交界处及 Z 交叠，并写入 `COVERAGE`。
- 原始扫描仍可重建。旧离线切片缺少新坐标标记，须重新重建后拼接。保留旧结果，不要手动改标记。详见[重建记录](reconstruction_record.md)及[验证记录](mosaic_validation.md)。

### 命令行验证

```powershell
cmake --preset vs2022-release
cmake --build --preset build-release
ctest --preset test-release --output-on-failure
ct_mosaic --self-test NEW_TEST_DIRECTORY
ct_mosaic --stitch mosaic_manifest.json NEW_OUTPUT Recon
ct_mosaic --check-slices NEW_OUTPUT 32
```

`--stitch` 的最后一个可选参数为 JSON 对象，接受 `RECONSTRUCTION_RADIUS_PX` 和 `RECONSTRUCTION_FEATHER_PX`。用 `REGISTRATION_FROM` 指定同一采集的已完成配准记录路径，可以复用该记录的坐标。诊断可指定 `REGISTRATION_ONLY`，或用 `OUTPUT_FIRST_SLICE` 和 `OUTPUT_SLICE_COUNT` 仅导出指定切片。测试可指定 `CT_UI_SMOKE` 截图目录和 `CT_MOSAIC_STITCH_TEST` 清单路径，`CT_MOSAIC_TEST_RADIUS` 可覆盖界面测试半径。

离线性能对照可用 `PREPARE_PAIRS` 模拟队列侧的提前匹配。配准报告中的 `CACHED_PAIRS` 和 `MATCHED_NOW` 分别记录复用和现场计算的邻接数。可用 `FUSION_BACKEND` 指定 `cpu` 或 `cuda` 做同输入对照。读盘并发、切片缓存、画布内存和 TIFF 写入并发均可在命令行覆盖。界面由软件按资源情况选择。

大切片有足够内存时可同时写入两张 TIFF，文件仍按层号依次发布。停止和写盘失败时，已经发布的切片会保留，重建 JSON 标记为未完成。采集或常规重建忙碌时，界面使用 CPU 融合并限制读写并发。配准仍使用完整 NCC 搜索和全局拟合。

命令行在首次和后续 `--stitch` 时都传入 `{"RESUME":true}`，可跨进程复用相邻块匹配并补齐同一输出目录的缺层。输入、配准结果或输出几何变化时，命令行会拒绝在旧结果上续做。界面会自动选择新版本目录。

`tests/mosaic_scale.py` 可在离线环境生成 8×10×1 合成数据，验证 80 块的全局位置、142 个邻接关系和整卷输出。该脚本使用小尺寸图块验证算法，满幅吞吐需要用实际探测器尺寸的切片测量。

<details>
<summary>2026 年 11 月的设计与测试记录，供追溯历史版本</summary>

以下保留早期界面、命令和算法的记录。当前操作以本文上半部分为准。


本实现采用 X0/X90 局部步进 CT、Z 分高度、独立重建后拼体数据。
不包含 Y 扩展投影/正弦图拼接，也不是直接复制 Tomosaic 源码。
目前软件和合成数据验收可重复；没有有光组织数据的质量验收结论。

## 采集与重建分离（2026-11-17）

左侧 Mosaic 只负责采集。Preview acquisition positions 预览各块物理偏移和按当前位置计算的目标，不发送运动命令。
Start 不要求重建坐标标定，不读取右侧 Alpha 或重建方法。完成后不自动重建、不创建 Recon 目录。
空间预检仅计算原始投影、平场和参考图及 10% 余量，不再要求预留全部浮点重建体积。

右侧新增与 CT Recon 并列的 Mosaic 页，独立保存相位、滤波、计算、轴映射、配准和输出设置。
这些设置在会话中保存为 MOSAIC_RECONSTRUCTION，不与普通 CT 参数互相覆盖。
重建配置和拼接映射在入队时一起冻结；之后修改两页参数都不改变已有任务。

新采集总清单 VERSION=2、ACQUISITION_ONLY=true，只保存采集几何、物理目标、实际读回位置等扫描事实。
不写重建方法、轴映射或 VOXEL_ORIGIN。离线处理根据实际位置减初始位置，再用右侧映射换算体素位置。
映射设置记录在局部重建任务与最终 reconstruction.json 的 PROCESSING 中，不回写扫描清单。
复用配准要求数据指纹、坐标映射和重建方法一致，Alpha 可以不同。

## 数据与操作

左侧在 2D 后增加 Mosaic。曝光、相机 ROI、起始角度、每个 tile 的投影数、采集保存根目录沿用公共控件。
Mosaic 中输入的是样品**毫米尺寸，不是 tile 数量**：对于书页式竖直安装的 10×8×1 mm 脑片，
默认 X0=10、X90=1、Z=8；若竖直方向是 10 mm，应自行交换 X0/Z。
像素尺寸必须采用实际标定值；默认 0.65 µm，不把名义物镜倍率当成标定。

1. 将样品中心对准初始旋转中心，确认样品全角度转动、平场 Y 移出以及各定位轴行程安全。
2. 采集不需要坐标标定。离线处理前，在右侧 Mosaic 页标定 X0/X90/Z 到当前重建算法切片坐标的方向、旋转角和符号，再勾选 `Axis mapping calibrated`。
   FBP 与 Gridrec 的输出坐标约定可能不同，换算法不能直接复用标定。标定角表示正 X0 电机运动
   在切片 XY 中的方向；规划器对局部物体坐标自动取反。Z sign 同样是正电机方向对应图像方向。
3. 设置 overlap、有效圆直径比例、定位后的 settle 时间，以及每组平场数量和 Y 移出距离。
   规划器使用有效圆内的矩形核心覆盖样品，薄板厚度较小时可减少 X90 位置数。
4. Mosaic 固定使用 Flat 校正。每个 tile 使用自己的平场组，不拍暗场、不需要暗场文件，也不受右侧 Flat-Dark 残留选择影响。
5. Save Path 必须为新目录。界面显示容量估计；本机可查询到余量时会阻止明显空间不足的任务。
6. Start 仅启动采集。每个 tile 定位后必须独立确认 STR=Idle 且 RDP 到位，随后调用现有步进流程。
   全过程保留脉冲计数位置、目标位置和网格索引；RDP 不是独立编码器测量。
7. 所有 tile 保存完整投影、平场和参考图后，采集结束。之后在右侧 Mosaic 页打开总清单，
   点击 `Reconstruct tiles and stitch`，才进入浮点重建队列，全部成功后自动拼接。
   完成时电机停留在最后一个 tile，不自动回初始位置。

```
样品根目录/
  mosaic_manifest.json         # 采集规划、tile 实际位置和完成情况
  Tile_0001/
    scan_manifest.json
    Tomo_0000001.tif ...
    Flat_0000001.tif ...
    alignment180.tif
    Recon/
      reconstruction.json     # 请求参数 SETTINGS、实际参数 ACTUAL_PARAMETERS、结果 RESULT
      Slice_0000.tiff ...      # 沿用已有局部重建命名
  Tile_0002/ ...
  MosaicRecon/
    reconstruction.json       # 位移、NCC、残差、增益、偏置、输出几何
    Slice_0000001.tif ...      # 最终 float32 拼接体，从 1 开始
```

重新试 Alpha：打开同一 `mosaic_manifest.json`，修改右侧 Mosaic 页相位恢复参数，设置新的 tile 重建子目录名
和新的最终输出目录名，点击 `Reconstruct tiles and stitch`。
存在成功的 `MosaicRecon/reconstruction.json` 时默认复用它的配准坐标；也可指定同一数据集的其他成功结果。
复用会校验源清单指纹，保持位移坐标原值，只重新估计灰度关系。禁止覆盖已有输出。
扫描 JSON 不会因重复重建被改写。队列仍为内存队列，重启后不恢复顺序。

## 算法及边界

- 使用实际脉冲计数和轴标定提供初值，按有效圆掩膜排除无效区域。
- 降采样三维数据：重叠区均值投影的相位相关初值，加有界三维 NCC 搜索。
- 原分辨率重叠小块继续三维 NCC/Pearson 亚体素细化；不把降采样亚像素精度冒充原分辨率精度。
- 同时连接全部 X0/X90/Z 邻接边，做锚定的加权全局平移优化，检查闭环残差；默认超过 1 体素拒绝融合。
- 全局拟合增益/偏置，圆形有效区 feather 融合，按 Z 单层流式写 TIFF。
- 修改 Alpha 后可冻结几何，避免不同参数重建发生配准漂移。
- 低纹理、空白或不一致重叠会报错停止；当前不做非刚性配准、旋转/尺度自校正或自动删除坏边。
- 当前细配准使用重叠中心小块。若真实组织在该处无有效结构，需要增加多候选小块选择，不能降低阈值蒙混通过。
- 预览总体限制 2 GiB，输出单层工作集限制 4 GiB；并非把整个最终体积装进内存。
  TIFF 写出队列限制为一块，重建线程等待写盘，避免磁盘较慢时不断积压 float 体数据。
- 重叠不能消除局部 CT 截断、金属吸收/光子不足、相位恢复边界造成的伪影。
  合成数据通过不代表这些组织成像问题已经解决。

## 可重复测试

使用 VS 开发环境和 CMake preset 构建。preset 为本机中文 MSVC 明确设置 UTF-8 的 `CT_MSVC_INCLUDE_PREFIX`，使 Ninja 的头文件依赖解析稳定。
仅安装其他语言 MSVC 的机器应覆盖为对应语言前缀，或清除此覆盖重新检测。C++/CUDA 主机异常展开使用 `/EHsc`。
旧构建树使用过损坏的中文 showIncludes 前缀时，首次必须 clean 全量构建；否则可能混合旧结构体布局。

```
cmake --preset vs2022-release
cmake --build --preset build-release --target ct_workstation_app ct_mosaic ct_workstation_tests ct_mosaic_motion_tests
ctest --test-dir build/vs2022-release --output-on-failure -C Release
ct_mosaic --self-test 新测试目录
ct_mosaic --make-projections 新合成投影目录
ct_mosaic --stitch mosaic_manifest.json 新输出目录 Recon [先前配准结果.json]
ct_mosaic --check-slices 输出目录 32
```

`CT_UI_SMOKE` 指向截图目录时，软件不自动连接电机，不保存会话参数；正常启动界面后关闭。
同时设置 `CT_MOSAIC_QUEUE_TEST` 为合成投影目录，会读取其中 `test_config.json`，运行实际 GUI 队列及自动拼接。
可用 `CT_MOSAIC_TEST_TILE_RECON`、`CT_MOSAIC_TEST_OUTPUT`、`CT_MOSAIC_TEST_REGISTRATION` 测试再次重建。
这些入口不启动相机采集、不发送真实电机命令。

当前自动测试覆盖：规划范围/有效圆、三维亚体素位移、噪声、低纹理拒绝、闭环冲突、粗到细配准、
2×2×2 体融合、灰度恢复、缺失切片、参数混用、冻结坐标和中途取消。
本机 TCP Kohzu 模拟器覆盖实际 RDP 校验、未知 STR 拒绝、605/803 重试、WTB 失败阻止 APS、Stop 后恢复。

有光时仍需逐级验收：先 2×1，再含 X90/Z 邻居的小网格，最后目标尺寸。
核验单结构无双影、结构宽度保持、接缝灰度/亮暗边、残差、Alpha 冻结坐标；
并实测定位、Y 平场复位、Stop 和异常重启恢复。不要直接用大脑片全任务替代首轮标定。


## 2026-11-20: Mosaic step/fly acquisition

Formal scan mode selects Step CT or Fly CT. Both retain the X0/X90/Z snake and alternating R direction.
The shared Y flat move is signed. Step has flats per group and an intermediate interval (0 means start/end only);
Fly has flats at each end (e.g. 3 means 3 before and 3 after each tile). A flat count of 0 disables flats.
Mode-specific controls are hidden when not applicable, and settings persist in last_session.json.
Fly reuses the ordinary Fly page's allowed-blur setting and current exposure/ROI timing calibration;
invalid timing, R lead travel/speed, or Y flat travel blocks the formal task before positioning.

For N projections, the logical files always represent begin + (i-1)*180/N, i=1..N.
Forward continuous acquisition saves Tomo_0000001..N then alignment180; reverse saves alignment180 first,
then Tomo_N..0000001. Both retain N+1 frames with the original integer raw-frame stride.
Lead and sweep targets mirror with direction. Endpoint validation uses a signed device-frame offset
between the 0-degree logical projection and the 180-degree reference. Metadata angles follow file indices.
Reverse flat groups are remapped to logical file order while preserving their actual flat file indices.
A tile is accepted only after its planned projections, reference and all flat groups exist.

Formal Mosaic now queues each completely saved and verified tile into the existing reconstruction queue.
Queue execution starts as soon as a verified tile is available, concurrently with acquisition of subsequent
tiles. Reconstruction remains serial (one active worker); projection coverage preview still defers the queue.
Reconstruction settings are frozen from CT Recon at formal acquisition start, with per-tile actual geometry,
input paths, automatic COR and 32-bit TIFF output under Tile_XXXX/Recon. Preview stitching is separate.
Hardware-free tests do not establish actual reverse-motion angle accuracy or image quality; those require
an illuminated forward/reverse comparison with the current sample and exposure.


## Projection previews

During coverage preview, completed frames automatically update the right image view when it is free.
The view switches from X0/Z to X90/Z when the second phase has specimen frames. Full-resolution
R0_overview.tif, R90_overview.tif and preview_stitch.json are saved in a fresh PreviewStitch timestamp subdirectory.
At each R0/R90 phase start, X0/X90/Z are positioned at the configured
starts, then Y moves from its frozen original position by Shared Y flat move. One flat is captured with
the same exposure/ROI, saved to R0/Flat_0000001.tif or R90/Flat_0000001.tif, and recorded under FLATS.
Verified Y return precedes every first specimen frame. The same Z rows are used for both phases.
The right stitcher applies projection / matching phase flat * mean(flat), before registration and fusion.
Missing, incomplete, wrong-sized or non-uint16 flats fail explicitly. Preview stops for low light only if
at least 99% of the flat pixels are at or below 1024. Zero denominators retain the original projection
pixel. Clipped flat pixels are accepted. This check does not change formal CT beam monitoring.
No dark subtraction or additional gain fitting is used. Original projection/flat TIFFs remain unchanged.
 Position/direction uncertainty is shown explicitly. Existing low-texture data may remain
at mechanical placements. Standard CT Recon remains separate, and formal Mosaic queues verified tile reconstructions and starts them while subsequent tiles are acquired.
Normal coverage preview returns X0/X90/Z/R to the frozen UI start values and verifies Idle plus target position.
Stop/error does not start or continue automatic return.

</details>
