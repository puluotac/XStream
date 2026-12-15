# 单一重建记录（2026-12-14）

新重建输出目录只生成 `reconstruction.json`，不再生成 `recon_params.json` 或 `recon_result.json`。
扫描目录的 `scan_manifest.json` 不变，不会因重建而修改。

普通 CT / Mosaic 局部重建采用 `TYPE=CT_STREAM_RECON_JOB, VERSION=2`：

- `SETTINGS`：入队时的请求参数，自动 COR 等计算不会回写这一部分。
- `ACTUAL_PARAMETERS`：实际使用的完整 AppConfig，包含扫描几何、实际 COR、写出格式等。
- `RESULT`：完成状态、时间、错误信息，以及队列运行时的错误阶段、COR 结果、日志摘要。
- 顶层 `STATUS`、路径和时间：供队列和界面快速读取；STATUS 可为 queued/running/done/failed/cancelled。
- 成功重建的 `SLICE_COORDINATE_SYSTEM` 记录切片坐标版本。当前版本为 `BL16U2_X0_X90_DETECTOR_ROW_V1`。轴方向常量保存在源码中。

Import Job 读取 queued 状态的 reconstruction.json。当前只支持 RealTimeFBP 和 OfflineFBP。包含已移除算法的任务需用现有算法重新创建。
普通离线 Start Recon 与 Queue Current Recon 使用相同任务流程，均要求新的空输出目录。
右侧手动 Save Dir 可指定任意盘符、任意目录，不要求位于投影目录内；更换 Watch Dir 不改写 Save Dir。
手动 Save Dir 为空时提示填写，不自动补 Recon。仅左侧采集后的自动 CT 重建固定使用样品目录下的 Recon。
后台写盘和界面队列读取使用同步保护，更新采用读取、合并与 QSaveFile 原子替换。
损坏的已有记录不能被静默覆盖；写入失败必须报告。

Mosaic 拼接读取各块的 STATUS、SLICE_COORDINATE_SYSTEM 和 ACTUAL_PARAMETERS。各块须为同一坐标版本的 OfflineFBP 浮点 TIFF，角度、几何、预处理和相位设置须一致。不同块可有自己的 COR 和平场组。
最终记录采用 CT_STREAM_MOSAIC_RECON 类型。PROCESSING 包含请求半径、实际半径、插值方法及羽化宽度。二维网格的 COVERAGE 记录配准后四块交界中心抽查结果。

- REGISTRATION_MODE 区分 global-rigid-xy、partial-rigid-xy 和 fixed-mechanical-positions。REGISTRATION 记录机械锚点、采样层号、边的匹配数量、NCC 中位数及拟合残差。残差以像素为单位，只统计拟合使用的点。匹配不足时请检查 REGISTRATION_WARNING 和各边的 REASON。
- TILES 按目录名列出网格索引、机械位置 MECHANICAL_POSITION_PX、中心平移 CORRECTION_XY_PX 和转角 ROTATION_DEG。角度以画面顺时针为正。OUTPUT_ORIGIN_PX 是修正后图心减去半宽（使用 (W−1)/2）得到的参考原点，已扣除大画布起点。存在转角时，局部像素 (x,y) 的实际位置由 LOCAL_TO_OUTPUT_XY 乘以列向量 (x,y,1) 得到。Z 坐标仍取机械位置。

保留历史输出。旧离线切片方向与新坐标不同，缺少相应坐标版本时须从原始投影重新重建。手工补版本号会误标图像方向。

验证包括记录合并、请求/实际 COR 分离、失败/取消、损坏记录拒绝，及真实 GUI 队列的合成投影
→ GPU FBP → 单一重建记录 → Mosaic 拼接。合成测试不能代替实际组织成像质量验收。
