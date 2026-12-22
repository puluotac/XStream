# BL13HB 离线移植分支

**BL13HB 的 Codex 请先读 [协作入口](BL13HB/README.md) 和 [驱动任务 G01](BL13HB/from-BL16U2/G01.md)。** 本分支只做离线验证。下方为 BL16U2 原项目说明，现场配置不适用于 BL13HB。

# CT Stream Workstation

Windows C++/Qt6/CUDA workstation for BL16U2-style parallel-beam CT acquisition,
hardware control, preview, and reconstruction.

## Stack

- Visual Studio 2022 / MSVC x64
- CMake
- Qt6 Widgets
- OpenCV
- CUDA + cuFFT
- PVCAM SDK for Kinetix camera integration
- Kohzu ARIES/LYNX motor control over TCP/IP

## Configure

```powershell
cmake --preset vs2022-release
cmake --build --preset build-release --config Release
ctest --test-dir build/vs2022-release --output-on-failure -C Release
```

## Current Scope

- Folder-based projection input for reconstruction.
- Real-time FBP path with CPU full volume + GPU slab processing.
- Offline FBP with a temporary projection store on disk and GPU reconstruction in Z chunks.
- Flat/dark correction, optional Paganin phase retrieval, edge extension and FFT-based COR.
- Optional [single-scan ring removal](docs/single_ct_ring_removal.md) for step and fly OfflineFBP jobs, with flat-group-aware correction and a per-run record.
- Kinetix/PVCAM capture and live preview controls.
- Kohzu ARIES motor UI for sample and detector axes.
- Concurrent TIFF output with a configurable writer count. Ordinary CT defaults to 16-bit output.
- [BL16U2 Mosaic](docs/mosaic_ct.md) step/fly acquisition and float32 OfflineFBP stitching. Registration uses measured motor positions, with rigid XY refinement for a single height and volumetric refinement across Z overlaps.

OfflineFBP now uses the same detector axes as real-time FBP. The new offline
slice orientation is the old orientation rotated 90 degrees clockwise.
Reconstruct older Mosaic tiles from the original projections before combining
them with new tiles. See [validation results](docs/mosaic_validation.md).

Large CT datasets, build products, deployed DLLs, and reconstruction outputs are
intentionally excluded from Git. See `docs/agent_notes.md` for current engineering
state and handoff notes.
