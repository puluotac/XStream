# Mosaic 软件验收记录

## 2026-12-16 八块实拍的跨高度配准

用 11 月 19 日两次各为 2×1×2 的大豆步进采集，按控制器实测位置编成一个 2×2×2 验证清单。每块使用 1080 张投影重建全部 2700 层，均输出 float32。相位恢复关闭，投影每侧外扩 256 px，Taper 为 0。八份扫描清单和两份原始 Mosaic 清单的校验值保持一致。

12 对邻块均通过匹配，其中有 4 对跨 Z 高度。自动选择的共用几何校正模型在 1217 个留出匹配点上的残差中位数为 0.58 体素，P90 为 1.26 体素。以下是独立窗口抽查的三维距离中位数。

| Z 接缝 | 窗口数量 | 按电机位置（体素） | 三维配准（体素） |
| --- | ---: | ---: | ---: |
| 1/5 | 47 | 4.50 | 0.59 |
| 2/6 | 51 | 4.13 | 0.50 |
| 3/7 | 38 | 4.43 | 0.44 |
| 4/8 | 53 | 3.86 | 0.60 |

本组 X0 和 X90 名义步距均为 2240 px，规则网格的中心半径阈值为 1583.92 px。配准后的四块交界覆盖估算取较大的 1592.20 px，最小 Z 重叠约 795 层。在两张各自只由一个高度组覆盖的抽查切片上，中心 256×256 窗口的零值数如下。四种半径共用配准和灰度显示窗口。

| 输入 R（px） | 第一高度 | 第二高度 |
| --- | ---: | ---: |
| 1540 | 8477 | 8346 |
| 1584 | 10 | 6 |
| 1592 | 0 | 0 |
| 1600 | 0 | 0 |

R=1592 仍触发跨整个高度的覆盖警告。R=1600 实际使用 1599.5 px，覆盖估算余量约 7.30 px。

- 全高输出为 5471×5470×4600，0.65 µm/体素，TIFF 共占 512.83 GiB。逐张读回确认序号连续、尺寸一致、灰度有限，且每层都有非零数据。对第 65–4536 层逐层检查四块交界中心的 32×32 像素，全部有效。完整 XZ 和 YZ 剖面各保存一张预览 PNG 和一张 float32 TIFF。
- 全高任务用串行读取的验收程序运行，配准约 194 秒，融合与写盘约 108 分钟，拼接进程的峰值工作集约 2.4 GiB。发布版并行读取结果与成品在同一物理高度的 64 张切片逐体素一致，首尾各三张 TIFF 的 SHA-256 也一致。
- 全高剖面里的数条竖纹可在单块重建中复现。抽取 XZ 和 YZ 各两个竖纹窗口，每个窗口都有且只有一块提供信号。按成品坐标独立从原单块采样，与成品的最大绝对灰度差小于 2×10⁻⁷。
- 同一短层对照中，四路并行读取把 64 层融合从约 105 秒降到约 83 秒。两次导出共同的 57 个物理层逐体素一致。不同的初始层号来自两个程序版本对输出 Z 边界的取整。
- 八块另外按 Alpha=10 重建短层，使用同一次采集已确认的配准记录。变换矩阵逐元素一致，灰度随相位恢复参数变化。
- 两组 80 块合成数据均采用 8×1×10 布局，各有 142 对邻接关系，包括 72 对 Z 邻居，全部匹配。均匀纹理组的最大位置误差为 0.86 体素。薄样本组的横向和 Z 重叠各约 30%，另加块间亮度差与噪声，最大位置误差为 0.39 体素。实拍验证采用大豆，合成数据用于检验大网格的匹配和求解。
- 独立界面回归从右侧 Mosaic Recon 成功拼出历史飞扫四块的 32 个 float32 切片，尺寸为 5453×5454。Release 的 8 项 CTest 全部通过，包含停止时保留已写切片以及保留 TIFF 写入失败原因的验证。

以上实拍结果来自两次历史步进采集和一次历史飞扫采集。脑片及 80 块实拍的成像验收需要线站机时。

## 2026-12-16 多层刚体配准

正式界面从 11 月 20 日的 2×2×1 飞扫大豆切片重新估计变换。输入沿用 12 月 14 日的四块 OfflineFBP 浮点结果，机械方向、每端外扩 256 px、Taper 关闭、R=1600 和羽化 399.875 px 均不变。未用旧实验变换作为输入。第 1237、1243、1256、1262 层参与拟合，全部 32 层使用同一组位置。

核查另取 1234、1239、1246、1250、1253、1259、1265 层，以独立脚本得到的 487 个 NCC 匹配点计算相邻块在大画布上的距离。下表均为像素，历史列采用 11 月 25 日的刚体变换。

| 接缝 | 匹配数 | 机械中位数 | 历史中位数 | 正式版中位数 | 正式版 P90 |
| --- | ---: | ---: | ---: | ---: | ---: |
| 上 2/1 | 133 | 13.18 | 0.59 | 0.64 | 1.19 |
| 下 4/3 | 133 | 13.22 | 0.67 | 0.42 | 1.06 |
| 左 2/4 | 97 | 10.43 | 1.31 | 1.00 | 3.72 |
| 右 1/3 | 124 | 13.78 | 0.82 | 0.88 | 1.76 |

- 下方两块的相对转角为 0.354°。正式输出 5453×5454×32 float32。32 层中心 256×256 区域均无零值孔洞。配准后中心覆盖阈值为 1588.08 px。界面默认值调整至 1600 px，实际使用 1599.5 px。
- 界面启动至离线拼接退出共约 47.9 秒，其中配准约 4.1 秒，融合与写出约 42.7 秒，不含单块重建。第 1250 层按记录矩阵独立重算，与软件输出最大绝对差为 3.58×10⁻⁷。与此前基于新切片的独立拟合图在下方接缝区域的相关系数为 0.99989。
- 测试副本的清单顺序从 1、2、4、3 调整为 4、3、1、2，四个变换矩阵完全一致。32 层浮点最大绝对差为 1.20×10⁻⁷ 以内。
- 两次历史步进的诊断副本合并成 2×2×2，12 对邻块均有匹配。输出 5458×5455×37 float32，各边拟合残差中位数为 0.60–2.23 px。仅细化平面内位置，跨高度的 Z 偏差仍需单独处理。
- Release 的七组 CTest 和十组离线界面模拟通过，新增测试覆盖已知平移和转角、乱序、独立层重采样、匹配时取消、空白与断开分组。未操作相机和电机，未验证全高长时任务或脑组织成像质量。

## 2026-12-14 BL16U2 坐标与离线实测

本次采用历史大豆投影，未操作相机和电机。正式拼接只使用控制器位置、像素尺寸与源码中的方向常量。图像匹配仅用于事后独立核查与二维投影预览。

- 固定坐标版本为 `BL16U2_X0_X90_DETECTOR_ROW_V1`。离线 FBP 采用探测器横向单位矢量，与实时 FBP 同向。旧版离线输出顺时针旋转 90° 后，与新版由相同投影重建的 36 层 3200×3200 浮点数据逐像素一致。单纯转置、上下或左右翻转均不匹配。
- 使用相同一套 CUDA 回归验证普通 16 位、实时 FBP、32 位单块、13.25° 起始角、R 交替、2×2×1 与 2×2×2 蛇形、负步距和中心覆盖警告。另有步进、飞扫、预览与异常分支的界面模拟。
- 11 月 20 日飞扫为 2×2×1。四块各用全部 1080 个投影角度及 4 张平场，使用全幅 0°/180° 参考图估算 COR，重建零起算第 1234–1265 行。相位恢复关闭，每侧外扩 256 px，Taper 关闭。输出 32 层 5440×5440 float32。X0 增加 1456 µm，X90 减少 1456 µm，输出上排 2、1，下排 4、3。
- 该飞扫四条接缝各抽查五层，实测方向在正向、反向、交换两轴的四种候选中全部胜出。实际横向或纵向位移约 2245–2247 px，同时有约 8–11 px 的正交偏移。机械步距对应 2240 px，未将本样品偏移写入软件。
- 打乱测试清单中的条目顺序，从 1、2、4、3 改为 4、1、3、2，四块输出原点保持不变。32 层浮点最大绝对差为 1.79×10⁻⁷。
- 两轴各走 2240 px 时，规则网格四块中心阈值为 1583.919 px。中心 256×256 区域连续 32 层均测得 R=1540 时缺 7812 个像素，R=1583 时缺 4 个像素，R=1584 和 R=1600 时均无缺口。R=1600 的有效半径为 1599.5 px。增加警告后从界面重跑 R=1540 和 R=1600，各 32 张 TIFF 的 SHA-256 与增加警告前一致。
- 11 月 19 日的两次 2×1×2 步进分别位于不同 X90 位置。每块读取全部 1080 个角度，首高度取第 2175–2210 行，第二高度取第 282–317 行。诊断副本按裁行差修正局部 Z 原点，保留原始读数。两次独立采集离线合并成 2×2×2，八条平面接缝各抽五层核对方向。四条高度接缝的图像匹配还可见约 2–5 层的残余偏移。
- 另用 11 月 20 日实拍投影预览复测 R0、R90，各四条重叠边均通过。最大闭环残差约 0.077 px，仅表示二维预览的位置自洽程度。

本轮验收范围为坐标方向、短层重建、机械拼接和结果记录。尚未验证全高长时任务、轴倾斜补偿、亚体素无缝拼接和脑组织成像质量。下方按原样保留此前版本的测试记录，当前操作见 [Mosaic](mosaic_ct.md)。

## 2026-11-16 起的历史记录

## 2026-11-17 单一重建记录

- 新 CT/Mosaic 局部重建只写 reconstruction.json，含 SETTINGS、ACTUAL_PARAMETERS 和 RESULT。
- 三组 CTest 通过，覆盖请求/实际 COR 分离、失败与取消记录、损坏 JSON 拒绝覆盖。
- GUI 合成投影完整重建与拼接通过：build/single_record_pipeline/Tile_*/ReconSync，最终 MosaicSync。
- Alpha=20 重复重建与冻结配准通过：各 ReconAlpha20 目录只有一个 JSON，最终输出32层64×76 float32。
- 集成测试暴露 Windows 队列读文件与后台原子替换冲突，已将队列读取纳入同一同步保护后复测通过。
- 原路径 ct_workstation_app.exe 已构建部署，完整链路测试使用原路径程序；无真实硬件操作。
- 历史原始数据及旧重建文件本轮未迁移、未删除。

## 2026-11-17 采集与重建分离

- 左侧仅保留采集设置和无运动的位置预览；右侧 CT Recon / Mosaic 两页，重建设置独立保存。
- 新清单不含重建映射或体素坐标；离线读取实际控制器位置进行映射。未标定可规划采集，离线拼接仍要求确认标定。
- 三组 CTest 全部通过，新增映射变化不改变物理规划、实际位置换算、缺少实际位置拒绝、独立参数序列化检查。
- GUI 测试启动与退出成功，截图位于 build/mosaic_separation_ui。
- 两套各 180 张 64×32 合成投影，经 VERSION=2 采集清单完成右侧入队、GPU FBP 和自动拼接，输出 32 层 64×76 float32 TIFF。
- 入队后故意修改普通 CT Alpha、Mosaic Alpha 和方向映射，已入队任务仍采用原快照，左侧位置不变。
- Alpha=20、30 重建成功，复用几何位置逐值一致，扫描清单 SHA256 不变；切片类型、尺寸和灰度有效性检查通过。
- 运行结果位于 build/mosaic_separation_pipeline；这是合成数据，不是实际相机采集。
- 原 ct_workstation_app.exe 仍被用户正在运行的进程占用，原路径链接受阻；同一批 Release 对象已链接为
  ct_workstation_mosaic_preview.exe，以上 GUI 与队列验证使用此程序。待正常关闭原程序后重新链接原文件名。
- 本轮未操作真实电机或相机，真实完整采集、停止恢复、覆盖质量仍需现场验收。
- 后续按用户明确授权强制关闭原程序，已成功重新链接并部署原路径 ct_workstation_app.exe。
  使用原路径程序完成 CT_UI_SMOKE，正常启动、生成左右 Mosaic 页面截图并正常退出，未连接硬件。
  部署日志 build/mosaic-final-deploy.log，截图 build/mosaic_final_deploy_ui/mosaic_reconstruction_ui.png。

基线先上传至 GitHub `puluotac/XStream` 的 `baseline/20261116-before-mosaic`。
本地基线 48569d9，远程基线 70ad16e，tree 相同；远程使用 GitHub API 创建，提交元数据不同。
开发分支为 `feature/mosaic-local-ct`。

## 已验证

- MSVC Release 全量构建完成，后续增量构建完成。修复了中文 showIncludes 前缀损坏导致的 Ninja 漏头文件依赖；
  `ninja -t deps` 已能列出 MainWindow.h、AppConfig.h、Mosaic.h。
- CTest 三组通过：原有 core、mosaic 数值/磁盘测试、Kohzu 本机 TCP 模拟器。
- GUI 在禁用自动硬件连接的测试模式下启动、显示 Mosaic、正常退出。
- 实际 GUI 队列处理两套各 180 张 64×32 合成投影，自动 COR、Flat-Dark、GPU FBP、float TIFF、自动拼接成功。
  输出 32 层、64×76；恢复位移 (0,-12,0) 体素，NCC 约 0.999984。
- 同一原始投影修改相位恢复 Alpha=10 和 30，新的 tile 目录/最终目录重复重建成功；冻结位置逐值相同。
  合成参数为 18.54 keV、传播距离 0.001 m、像素 1 µm，仅用于软件回归，并非实验参数推荐。
- 最终 float TIFF 类型、尺寸、有限值、非恒定灰度通过；允许并保留负值，未套 uint16 窗口。
- FBP/Gridrec 各自的16位、32位短测成功，输出 TIFF 位深与配置一致。
- 合成 2×2×2 有12条邻接边；增益偏置恢复、闭环一致性、无噪声灰度 RMSE 约 1.0e-7。
- 实际规划器的负坐标、非整数位移、薄板裁剪和内部覆盖测试通过。
- 空白重叠、缺失切片、混合 Alpha/几何/预处理、不一致闭环被拒绝；取消融合留下 COMPLETED=false。
- Kohzu 模拟器检验 605/803 有界重试、失败 WTB 不发 APS、RDP 错位/未知 STR 不放行、Stop 后恢复。

本机结果在 `build/mosaic_final_queue`、`build/mosaic_queue_validation2`、
`build/mosaic_float_smoke`，截图 `build/mosaic_ui.png`；这些生成文件不提交进源码。
可用 `tools/ct_mosaic.cpp` 中测试入口重新生成，不依赖这些本机目录。

## 尚未验收

本轮没有向真实电机发运动指令，也没有启动真实相机采集。
尚未用有光组织数据验证真实坐标标定、局部 CT 截断质量、接缝双影/结构宽度、真实 Alpha 成像质量。
尚未执行 10×8×1 mm 全数据体量的长时间硬件采集、全尺寸拼接吞吐和硬件强关恢复测试。
后续按现场要求，Mosaic 已改为只使用 Flat 校正，不采集或要求暗场；上文 Flat-Dark 为初版测试记录。
这些限制不能用合成测试结果替代，首次有光应按 `mosaic_ct.md` 从 2×1 开始验收。

## 只用平场的回归

移除 Mosaic 暗场控件、配置和复制逻辑后，Release 全量构建及三组 CTest 通过。
`build/mosaic_flat_only_validation` 中没有暗场文件；将测试 UI 参数故意设为 Flat-Dark，
Mosaic 队列仍将两个 tile 固定为 Flat，完成 GPU 重建和拼接，GUI 正常退出。
输出验证为 32 层、64×76、float32、有限且非恒定灰度。


## 2026-11-19 formal acquisition callback regression

Fixed formal positioning verification dispatch (previously routed into the obsolete empty automatic plan and reported false completion). Removed obsolete UI acquisition state/functions; retained offline planning/stitching utilities. Formal manifests now use CT_STREAM_MOSAIC, relative tile directories, acquisition origin and actual controller positions. Reverse projections map to the same ascending-angle filenames as forward scans.

Validated Release build; localhost Kohzu protocol test; Windows GUI state-machine test with substituted hardware, 2x2x2 tiles and 8 synthetic TIFFs per tile, actual commandFinished verification callback, reverse layer traversal and alternating R direction. Reverse angle/file correspondence checked for 1/4/8/1080 projections. Negative tests reject missing frame and zero-tile completion. Test entry requires both CT_UI_SMOKE and CT_MOSAIC_ACQUISITION_TEST; CT_MOSAIC_TEST_FAILURE selects missing_frame or empty_completion. UI smoke does not persist sessions or recovery markers.

Artifacts: build/mosaic_regression_20261119_145746, build/mosaic_regression_missing_frame_145826, build/mosaic_regression_empty_completion_145828. No physical motion or beam acquisition was used for these tests. Real 8-tile acquisition and reconstruction quality remain to be verified. Periodic Kohzu communication outages are a separate unresolved issue.


## 2026-11-20 dual-mode Mosaic regression

- Release app compiled and replaced at build/vs2022-release/ct_workstation_app.exe; no production process was running.
- CTest: ct_workstation_tests, ct_mosaic_motion_tests, ct_mosaic_fly_tests all passed (3/3).
- New Fly test uses the production ContinuousFrameRouter and CtTiffWriter with synthetic 16-bit TIFFs:
  both directions, 1/8/32/1080 projections, reference endpoint, exact image content/filename association,
  signed device-frame offsets, mirrored lead/sweep, config roundtrip, logical reverse flat groups,
  duplicated/skipped/out-of-range stream indices and premature completion.
- GUI regression: 2x2x2 snake in Step and Fly selections, 8 projections/tile, Step gap=3/count=2,
  Fly endpoint count=3; production per-tile completion checks and production continuous metadata handler.
  missing_flat, missing_frame and empty_completion fail safely.
- Results: build/mosaic_dual_mode_20261120_052001; final UI checks build/mosaic_dual_final_step and
  build/mosaic_dual_final_fly, including formal_controls.png.
- Synthetic Mosaic camera/position responses bypass physical acquisition; this is not hardware or beam acceptance.
  Next physical check: two neighboring tiles with alternating forward/reverse Fly at the intended ROI/exposure,
  compare angle/COR metadata, saved counts, structures and reconstructed seams against Step.


## 2026-11-20 projection preview replacement

Right Mosaic UI now exposes projection coverage stitching only. Removed legacy GUI volume reconstruction,
auto-fusion queue integration and MOSAIC_RECONSTRUCTION session fields. Left formal Step/Fly retained.
Preview captures now record pixel size/grid indices and restore frozen UI X0/X90/Z/R starts after normal completion;
position verification failure or Stop cannot continue the return sequence or report success.
A background stitcher coalesces acquisition snapshots, estimates direction from overlap, uses phase correlation
plus structure-normalized NCC, robust global translation optimization and feather blending. Low-confidence
matches retain mechanical positions and show review warnings. Raw tile TIFFs are never modified.
Full-resolution uint16 overview TIFFs are written in bounded row bands to fresh PreviewStitch timestamp directories.
Display is capped at 2048 pixels per side. Source cache is bounded at 256 MiB; classic TIFF export rejects >4 GiB.

Validation: all 5 CTests passed; synthetic 2x2 direction/drift accuracy <0.5 pixel, blank/partial/missing inputs,
cancellation and TIFF export tested. GUI Step/Fly regressions and return success/failure simulations passed.
Real saved preview F:/20261120_ZNX/222 [preview folder] tested from a copied manifest under build/projection_preview_real_input;
both R0/R90 register 4 edges, max loop residuals <0.10 / <0.07 pixels. These residuals measure internal consistency,
not absolute physical accuracy. UI screenshots: build/projection_preview_gui_final. Illumination seams remain by design.
No new hardware acquisition or physical return was performed. Existing software closed normally while idle/Live only;
UI values preserved, including Z step -1137.5 um. Production binary rebuilt at original path.


## 2026-11-20 preview illumination correction

Supersedes the preceding statement that illumination seams remain by design. Added robust overlap-derived
shared detector illumination and tile exposure balancing, after geometry refinement and before normalized
feather blending. Fits require a connected registered graph and held-out improvement; gain is bounded to
0.25..4. Source tiles and acquisition manifests remain untouched. This is preview radiometry, not a flat-field
measurement or a quantitative CT correction. Very dark corners and non-polynomial illumination can leave
residual bands; the correction does not claim perfect seam removal.

All five CTests passed. Added synthetic shading/exposure regression: scene relative MAE 3.55%, positional
errors <0.5 pixel, unshaded and blank fallbacks retained. Real saved R0/R90 2x2 inputs were reprocessed:
held-out median absolute log mismatch 0.3532 -> 0.0778 / 0.3586 -> 0.0820, before gain clipping.
Geometry remains independent of illumination fitting. GUI smoke passed with screenshots under
build/preview_shading_gui. Central dark cross visually substantially reduced; residual illumination remains.
SHA256 checks of all eight source TIFFs plus manifest before/after matched. Evidence/output path recorded in
build/preview_shading_real/validation.json. No new physical acquisition used. Running production app was
idle/Live only, closed normally for deployment.


## 2026-11-20 measured preview flats replace estimated illumination

Removed the previous overlap-derived log illumination model and its gain correction. Preview manifest v2
freezes Y start/flat displacement/exposure/ROI and records one measured flat per R0/R90 phase. Both phase
starts reset X0/X90/Z to the configured origins; verify Y-out, capture/save flat, verify Y-back, then capture
specimen snake. Failed capture/return or Stop cannot continue to specimen capture. Flat motion uses the
existing verified Kohzu movement path. Source files remain raw.

New numerical regression uses different known R0/R90 illumination fields: corrected relative mean absolute
errors 0.0000221 / 0.0000208; displayed float mosaic and exported uint16 agree within 2 counts. Uniform flat,
missing flat, incorrect dimensions, zero/saturation, partial data, geometry and cancellation are checked.
GUI simulated acquisition tests passed for 2x2 per direction (8 projections + exactly 2 flats), negative Y
move, both initial positions, final returns, flat capture failure, Y-return failure, Stop during Y-out,
zero displacement and travel-limit rejection. Trace and manifests: build/preview_flat_tests.
These tests substitute camera/motor responses: no new hardware movement or illuminated flat experiment
was performed. Actual dark-cross removal must be checked after acquiring the two real flats.

Final validation: all 5 CTests passed; GUI flat manifest import/export smoke passed (build/preview_flat_gui_final). Production executable rebuilt at original path and reopened. No production process was running during replacement.


## 2026-11-20 formal Mosaic automatic reconstruction queue

Each tile is queued using the ordinary CT enqueue function only after writer completion, scan-manifest
validation and required-file checks. A job creation failure stops the group explicitly and keeps saved
projections. Queue execution remains blocked by mosaicRunning_; normal final completion explicitly releases
it. Each output is Tile_XXXX/Recon/reconstruction.json. No new queue format or volume stitching is introduced.
Fixed per-tile AppConfig::defaults reset: formal start now freezes configFromUi once, preserving Alpha,
energy, distance, reconstruction and preprocessing settings across the group. Actual tile geometry/paths,
automatic COR, flat correction and float32 TIFF override acquisition-dependent fields as before.

GUI state-machine regressions: build/mosaic_queue_20261120_065902. Step/Fly 2x2x1 and 2x2x2 passed,
including snake queue order, independent paths, frozen Alpha=37/15.1keV/0.12m despite subsequent UI edits,
COR/float output, no execution during acquisition and scheduler release on completion. Missing projection,
missing flat, empty completion and occupied Recon directory reject safely with no incomplete job queued.
These tests substitute hardware responses and stop the scheduler before GPU execution; they do not claim
four real CTs have been captured or reconstructed. Existing five CTests passed.


## 2026-11-20 concurrent formal acquisition and serial reconstruction

Supersedes the earlier group-completion queue gate. startNextQueuedReconstruction now defers only for
projection coverage preview, allowing formal Mosaic to launch a verified tile's reconstruction immediately.
Existing controller busy/active-job guards still serialize reconstruction. Tile acquisition retains its
frozen snapshot and does not check reconstruction busy; reconstruction UI busy updates touch only the
right-side buttons. The running user application is deliberately left untouched during this change.

Independent build: build/vs2022-release/ct_workstation_preview_stage.exe. Synthetic concurrency regression
uses delayed worker completion through the production finishQueuedReconstruction path, including failure
of the first reconstruction. It checks serial start/finish order, reconstruction starts before acquisition
ends, later tiles continue during reconstruction, frozen settings, final queue drain and invalid tile rejection.
Evidence: build/mosaic_parallel_20261120_071420. Hardware acquisition and real GPU reconstruction bandwidth
under simultaneous load are not validated by the synthetic worker.
