# Changelog

## 2026-12-11 — revised JSR manuscript citation

- Updated `README.md` and `CITATION.cff` to the revised paper title, *XStream (X-ray Extreme
  Stream): An Integrated System for Automated CT and 2D Time-Series Acquisition with Local GPU
  Reconstruction at the SSRF BL16U2 Fast-Imaging Beamline* (Journal of Synchrotron Radiation,
  manuscript vl5069), following the terminology revision from "workstation" to "system".
- `docs/MANUAL.md` documents the build/configuration reference and the timing plan cited by the
  paper; the README links to it under Documentation.

## 2026-10-15 — open-source release preparation

- Added `LICENSE` (Apache-2.0), `NOTICE` (third-party components and their licenses) and
  `CITATION.cff`.
- Rewrote `README.md`: feature overview (acquisition modes, deterministic continuous-rotation
  timing, data path, reconstruction, provenance), requirements, build/run instructions,
  repository layout, configuration and citation guidance.
- Replaced the internal `docs/agent_notes.md` with a sanitised `docs/ENGINEERING_NOTES.md`
  (camera and build pitfalls retained; internal paths and hosts removed).
- Motor-controller default host changed from the beamline address to a loopback placeholder;
  the BL16U2 address is documented in the README instead.

## 2026-06-23

- Imported the CT Stream workstation source tree for Git-based version control.
- Current application includes Qt/CUDA real-time FBP, offline FBP, offline Gridrec, Kinetix/PVCAM camera controls, and Kohzu ARIES motor controls.
- Offline FBP/Gridrec production path saves concurrent 16-bit TIFF slices. RAW Volume output was removed from the product UI/config path.
- Added `IO.TIFF_THREADS` and the right-side `TIFF Threads` UI control for configurable TIFF writer concurrency.
- Offline FBP/Gridrec convert reconstructed float32 chunks to uint16 on GPU before device-to-host transfer.
- Fixed offline TIFF writer shutdown so repeated `finish()` calls do not cause a completion-time crash.
- Verified after clean Release rebuild: `ctest --output-on-failure -C Release`, offline FBP smoke, and offline Gridrec smoke passed with `--tiff-threads 4`.
- Fixed Kinetix live/capture preview initialization: the first camera frame now rebuilds the preview histogram/window from real image data, logs frame metadata, and UI preview signals are throttled to avoid full-frame event backlog.
- Fixed Kinetix PVCAM sequence timeout by normalizing `PARAM_EXP_RES` to millisecond exposure units before `pl_exp_setup_seq`; added exposure mode/status diagnostics for future readout timeouts.
- Added a Kinetix exposure unit selector (`us/ms/s`) next to the exposure value and logs PVCAM setup/first-frame timing for Live startup diagnosis.
- Added Kinetix hot-open camera sessions: the app warms the PVCAM camera on startup, keeps the camera open between Live/Capture runs, and releases it on shutdown or camera error.
- Simplified Kinetix UI for production setup: explicit `X/Y/Width/Height` ROI, `Apply ROI`, `Reset Full`, one-button Live toggle, and single-frame TIFF `Snap`.
