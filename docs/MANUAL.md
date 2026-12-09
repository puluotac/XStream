# XStream implementation and operation manual

This manual collects the implementation, configuration and operating details that are
summarised or referenced only briefly in the accompanying article. It is intended for
users and developers who build, deploy, operate or extend XStream at a beamline.

## 1. Scope

XStream is an integrated acquisition–reconstruction system for parallel-beam CT at the
SSRF BL16U2 fast-imaging beamline. It controls a large-format sCMOS camera and a
multi-axis rotation stage, stores projections with a pipelined writer, reconstructs on a
local GPU while acquisition is running, and records configuration and provenance for
every scan. This document covers the software stack, the configuration reference, the
hardware interface, the acquisition-timing plan, the data path, reconstruction options
and troubleshooting. The scientific description and the experimental results are given in
the article.

## 2. Requirements and build

- Operating system: Windows 10 (64-bit).
- Language and toolchain: C++17 with the Microsoft Visual C++ (MSVC) x64 toolchain;
  CMake for configuration and build; Git for version control.
- Dependencies: Qt 6 (widgets; the interface is constructed entirely in code, without
  `.ui` files or QML), OpenCV 4.12 (image handling), CUDA toolkit and cuFFT (GPU
  reconstruction), the PVCAM SDK for the camera, and the vendor libraries for the motor
  controllers.
- Build: configure with CMake using the provided presets, then build the `app` target
  (GUI), the headless reconstruction tool and the unit tests. Compilers from different
  vendors differ in standard implementations and ABIs; MSVC x64 is the supported
  configuration, and an incompatible compiler may build code that misbehaves at runtime.

## 3. Configuration reference

Configuration is a JSON document; the GUI can save and reload the complete document, and
the headless reconstruction tool consumes the same format. The top-level blocks are:

| Block | Purpose | Representative fields |
|---|---|---|
| `CAMERA` | camera and ROI settings | `EXPOSURE_VALUE`, `EXPOSURE_UNIT`, `ROI_X`, `ROI_Y`, `ROI_WIDTH`, `ROI_HEIGHT`, `SNAP_PREFIX`, `SNAP_PADDING` |
| `CT_ACQUISITION` | scan mode and file layout | `MODE_INDEX`, `PROJECTION_NUM`, `BEGINNING_ANGLE_DEG`, `RAW_FRAME_STRIDE`, `FLAT_NUM`, `FLAT_GAP`, `STEP_FLAT_NUM`, `SAVE_PATH`, `TIFF_THREADS` |
| `CT_FLY` | continuous-rotation constraints | `ALLOWED_BLUR_PX` |
| `GEOMETRY` | reconstruction geometry | `TOTAL_ANGLES`, `COR_AUTO`, `COR_SHIFT`, `ANGLE_OFFSET_DEG`, `VOL_W`, `VOL_H` |
| `PREPROCESS` | flat-field and filtering options | `METHOD` (linear/log), `AIR_VALUE`, `TAPER_WIDTH`, `FILTER_TYPE`, `FLAT_NUM`, `FLAT_GAP`, `FLAT_GROUPS` |
| `STRIPE` | stripe/ring-artifact correction | `ENABLE`, `METHOD`, `LEVEL`, `WAVELET_NAME`, `SIGMA`, `PAD`, `CHUNK` |
| `PHASE` | single-distance phase retrieval | `ENABLE`, `ENERGY_KEV`, `DISTANCE_M`, `PIXEL_SIZE_UM`, `ALPHA_RATIO` |
| `COMPUTE` | GPU job layout | `BATCH_SIZE`, `Z_CHUNK_SIZE`, `GPU_INDEX`, `Z_BLOCK_SPLIT` |
| `IO` | input/output conventions | `WATCH_DIR`, `SAVE_DIR`, `RECON_METHOD`, `CORRECTION_MODE`, `TOMO_PREFIX`, `FLAT_PREFIX`, `DARK_PREFIX`, `INPUT_PADDING`, `FILE_PATTERN_0`, `FILE_PATTERN_180`, `SAVE_DEPTH`, `SAVE_FMT` |
| `KOHZU` / `MOTOR` | motion controller and per-axis parameters | host/port, absolute targets, speed tables, pulse constants |
| `VIS` | preview and interface options | `ENABLE_LIVE`, `LIVE_SLICE_INDEX` |

Notes:
- File numbering starts from the number embedded in `FILE_PATTERN_0`; `INPUT_PADDING`
  gives the zero-padded width. Flat and dark prefixes are matched in the same folder.
- `CORRECTION_MODE` selects none / flat only / flat + dark. When no dark frames are
  present, flat-only correction is used.
- Flat groups allow start / interval / end flat fields to be associated with projection
  ranges for scans in which flats are collected between projections.

## 4. Hardware and interfaces

### 4.1 Camera

A Teledyne Photometrics Kinetix back-illuminated sCMOS camera: 3200 × 3200 pixels,
6.5 µm pixel size, 16-bit dynamic range, rolling shutter, up to about 83 frames per
second in full frame. The camera is connected through PCIe and accessed through the
PVCAM SDK; exposure is given as a value plus a unit (microseconds to seconds) and is
normalised by the software to the driver's exposure resolution to avoid sequence
timeouts. Full-frame and region-of-interest readout are supported, and the camera can
run in single-frame, live-preview and free-running modes.

### 4.2 Motion system

A Kohzu precision stepper-motor stack: the ARIES main controller accepts host commands
over a TCP/IP text protocol and cascades LYNX slave controllers over the Motionnet bus;
each axis is driven through a TITAN driver. Motion commands are absolute or relative
moves specifying a target pulse count and a speed table; each axis carries an editable
pulse constant (pulses per degree or per micrometre) that is stored in the scan
manifest. Speed tables define start speed, top speed, acceleration time, deceleration
time and acceleration pattern; the software caches configured parameters and skips
redundant writes. The controller reports idle / ready / operating / end states, which
the software uses to detect completion.

| Axis | Model | Range | Resolution | Max speed |
|---|---|---|---|---|
| X90 | XA04A-R102 | ±5 mm | 0.5 µm/pulse | 2000 µm/s |
| X0 | XA04A-R102 | ±5 mm | 0.5 µm/pulse | 2000 µm/s |
| R | RA10A-W01 | ±800° slip ring | 0.00005°/pulse | 15 °/s |
| U | SA10A-RM | −5° to +4° | 0.00084°/pulse | 0.8 °/s |
| V | SA10A-RB | −5° to +4° | 0.00067°/pulse | 0.8 °/s |
| Z | ZA16A-32F | ±25 mm | 0.1 µm/pulse | 800 µm/s |
| Y | XA16F-L21 | −100 to +50 mm | 5.0 µm/pulse | 2000 µm/s |
| Det_OT2_Z | ZA16A-32F01 | ±25 mm | 0.1 µm/pulse | 500 µm/s |
| Det_OT2_Y | XA16F-L2301 | ±152 mm | 5.0 µm/pulse | 500 µm/s |

Stacking order: X90 / X0 / R / U / V / Z / Y (each lower axis carries the axes above);
the camera axes are stacked as camera–Det_OT2_Z–Det_OT2_Y. The sample-stage axes move
the sample to the rotation centre without changing it (X0, X90), rotate it (R), level it
(U, V), adjust its height (Z) and move the whole stack out of the beam for flats (Y).

## 5. Acquisition modes and timing plan

Three modes are supported: step-and-shoot CT, continuous-rotation (fly) CT and 2D
time-series capture. In step-and-shoot mode the stage stops for every projection; in fly
mode the stage rotates continuously and the camera free-runs, so the timing plan must be
constructed in software.

Timing plan (symbols as in the article):
- frame period: `T_frame = max(τ_exp, τ_readout) + ε`;
- blur angle: `β = arctan(b / r)`;
- maximum angular velocity: `ω_max = β (180/π) / τ_exp`;
- angular step: `Δθ = θ_total / N`;
- minimum and actual stride: `s_min = Δθ / (ω_max T_raw)`, `s = ceil(s_min)`;
- projection interval, velocity and scan time: `T_proj = T_raw s`, `ω = Δθ / T_proj`,
  `T_scan = N T_proj`;
- acceleration distance and lead angle:
  `θ_acc = ½ (ω_start + ω) t_acc`,
  `θ_lead = min(90°, max(3°, θ_acc + 3°))`;
- first valid projection delay: `t_keep = t_acc + max(0, θ_lead − θ_acc) / ω`.

Unless the exposure exceeds the readout time, the frame period is constant and equal to
the readout time plus the inter-frame gap; longer exposures increase the period. Before a
scan the software runs an on-line timing calibration: several warm-up frames are
acquired, consecutive sample frames are timestamped, and the period statistics are
computed (fitted baseline period `T_raw`, mean, median, min/max, standard deviation,
maximum period deviation, drift, maximum fit residual and dropped-frame rate). The
linear-fit slope represents slow camera drift and the residual/jitter represents readout
noise. The calibration result is cached for the session and reused while the exposure and
ROI combination and the frame rate remain valid. Plan validation checks the velocity
against the speed-table limit, the stride validity and the lead-angle clamp; acquisition
is refused if a check fails.

## 6. Data path and memory

The data path is "one copy, then zero copy". A driver ring buffer absorbs camera bursts;
the single real pixel copy moves a frame from the driver buffer into a reusable frame
pool, because the driver buffer must be returned for cyclic reuse. From that point on,
frames move between the pool, the bounded queues, the writer and the reconstruction
threads by pointer-ownership transfer (shared-lease semantics), with no further pixel
copies. The frame pool has a fixed capacity, so memory occupancy is decoupled from the
number of acquired frames; the writer runs in parallel with acquisition (16 threads by
default) and frames are recycled only after the last consumer releases them.

## 7. Reconstruction

Two analytic methods are available: filtered backprojection (FBP, spatial-domain
backprojection) and Fourier-domain regridding (Gridrec). Both share the preprocessing
chain: flat/dark correction, log or linear conversion, optional half-sine taper on the
projection edges, ramp filtering and optional stripe removal (Fourier–wavelet method).
Five filter windows are provided: Ram-Lak, Shepp-Logan, cosine, Hamming and Hann.
Frequency-domain filtering and Gridrec use batched real-to-complex FFTs with
power-of-two padding; Gridrec additionally performs a 2D inverse FFT and deapodization.
Reconstruction proceeds in slabs along the volume axis, which decouples GPU memory use
from the full volume size. Frames are stored angle–height–width and transposed on the
device into the height–angle–width reconstruction layout.

The rotation centre is estimated coarsely from the 0°/180° reference images and refined
with an FFT sub-pixel method; a fixed manual shift can also be supplied. Reconstructed
slices are written as uncompressed 16-bit TIFF images (8- and 32-bit output are also
supported); the grayscale window is calibrated once from a fixed percentile of the
central slab and reused for the whole dataset, so slice contrast stays consistent across
layers. Phase retrieval, where enabled, is folded into the slice read-in stage.

## 8. Provenance, queue and recovery

Three layers of structured records are produced:
- `scan_manifest.json`, stored with the projection data at the end of a scan: acquisition
  parameters, acquisition-planning parameters, measured timing statistics and per-stage
  time breakdown, flat groupings, motor constants, version numbers, completion flags and
  timestamps;
- `recon_params.json`, written with the reconstruction output: the full reconstruction
  configuration used for that dataset;
- queue-task state and result records: task status, initial/automatic/final
  centre-of-rotation values, failing stage, error code and timing.

Reconstruction tasks are queued and can be reordered, removed or imported. After an
abnormal termination, unfinished tasks are recognised and re-enqueued by the recovery
routine instead of being lost; reconstruction first validates the scan-completion flag
and then back-fills the reconstruction parameters from the manifest.

## 9. Troubleshooting

- **Dropped frames or period jitter**: check the calibration statistics; a non-zero
  dropped-frame rate usually indicates USB/PCIe bandwidth contention or an exposure
  shorter than the driver resolution. Re-run the timing calibration.
- **Exposure sequence timeouts**: the exposure value must be a multiple of the driver's
  exposure resolution; the software normalises it, but values far below the readout time
  may still be rejected.
- **Centre-of-rotation drift**: re-acquire the 0°/180° reference pair; the automatic FFT
  estimator is sensitive to a misaligned or partially illuminated reference image.
- **Low writer throughput or queue back-pressure**: increase writer threads, check disk
  throughput, or reduce the frame pool capacity so that memory does not grow.
- **Reconstruction memory errors**: reduce the slab size (`Z_CHUNK_SIZE`) or the batch
  size; the volume never needs to reside in GPU memory at once.
- **Ring or stripe artifacts**: enable the stripe-removal block and tune its level; a
  Rivers-style ring correction and denoising stage are planned for a future release.

## 10. License and citation

The source code is released under the licence included in the repository. If you use
XStream in published work, please cite the accompanying article.

## 11. Field reference

This section gives the field-level definitions that the article refers to but does not
enumerate.

### 11.1 Timing-calibration statistics

| Statistic | Definition |
|---|---|
| `T_raw` | baseline period from the linear fit of the frame-period sequence; the raw frame period used by the timing plan |
| mean / median | arithmetic mean and median of the measured frame periods |
| minimum / maximum | extreme measured periods; a single outlier usually indicates a dropped frame |
| standard deviation | spread of the period samples, i.e. readout jitter |
| maximum period deviation | largest absolute deviation from the fitted period |
| drift | slope of the linear fit; slow variation of the camera clock over the calibration window |
| maximum fit residual | largest residual of the linear fit; a large value signals an unstable period |
| dropped-frame rate | fraction of frames missing relative to the expected count |

### 11.2 Scan manifest (`scan_manifest.json`)

| Group | Fields |
|---|---|
| acquisition | exposure value and unit, ROI (x, y, width, height), camera gain and speed, scan mode, projection count, start/end angle, raw-frame stride, flat settings, save path |
| plan | allowed blur, maximum angular velocity, angular step, stride, projection period, lead angle, first-valid-projection delay, total scan time |
| timing | calibration statistics above plus per-stage start/end timestamps and durations |
| flats | flat groups (start index, interval, count, end index) |
| motors | per-axis pulse constants and the speed table in use |
| provenance | software version, completion flags, timestamps |

Reconstruction bootstraps from this file: it validates the scan-completion flag, then
back-fills the reconstruction parameters from the manifest.

### 11.3 Queue-task state and result

| Field | Meaning |
|---|---|
| task id | queue identifier, also used as the output folder name |
| status | queued / running / done / failed, restored after an abnormal exit |
| COR initial / auto / final | user value, automatic estimate and refined value actually used |
| failing stage | first stage that raised an error |
| error code / message | diagnostic identifier and text |
| timing | per-stage durations for the task |

### 11.4 Motion commands and status frames

Commands are absolute moves, relative moves (axis, target pulse count, speed table),
single-axis stop and all-axis stop. Status frames are parsed into four states: idle,
ready, operating and end; an axis has finished its motion when the state reaches end.
The command grammar and the status-frame layout are documented in the controller
protocol section of this manual; the software only relies on the four states and on the
target pulse count for completion detection.

### 11.5 Speed tables

Each speed table defines start speed, top speed, acceleration time, deceleration time and
acceleration pattern. Reference values for every axis are listed in the table in
Section 4.2.

