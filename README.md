# Project Sunspot (GEN 2)

**Real-time indoor volleyball match intelligence powered by modern computer vision, edge AI compute, and calibrated camera hardware.**

Project Sunspot is transitioning from its first-generation proof of concept (**GEN 1**) into **GEN 2**—a complete redesign aimed at extracting accurate, actionable match analytics live during indoor volleyball games using modern vision models, automated labeling workflows, and dedicated edge processing hardware.

---

## GEN 2 Objectives

The target system combines computer vision software, edge processing, and camera hardware to extract key match information in real time and for post-game review:

- **3D Ball Location & Trajectory** — Continuous, court-referenced 3D tracking through serves, sets, spikes, blocks, and digs.
- **Player Localization** — Real-time court-plane tracking and spatial positioning of players across both teams.
- **Live Point & Score Tracking** — Automated rally segmentation and score state estimation.
- **Serving Team Identification** — Detecting serve events and tracking which team holds serve.
- **Scored-Point Ground Heatmap** — Court-zone landing distribution percentages overlaid as a 2D/3D spatial heatmap.
- **Live & Post-Game 3D Representation** — Interactive 3D reconstruction of the court, ball trajectories, and player positions for tactical review.

---

## Candidate Hardware & Sensing Topologies

GEN 2 will evaluate two primary system architectures during the upcoming literature review and trade study:

1. **Multi-Camera Distributed Edge Array**
   - Multiple synchronized, mounted Raspberry Pi / edge-accelerator camera units positioned around the court.
   - Enables geometric multi-view epipolar triangulation, occlusion resilience, and higher 3D accuracy across the full 18 × 9 m playing area.
2. **Single-Camera High-Resolution Edge Pipeline**
   - A single high-frame-rate/high-resolution camera paired with modern vision foundation models and strong geometric/physical priors (court-keypoint homography, ground-plane player contact, parabolic ball-flight constraints).
   - Minimizes hardware cost, cabling, and calibration setup while trading off occlusion robustness and depth precision.

Both approaches leverage newer, faster object detection/pose/action models, automated data-labeling pipelines, and modern edge inference hardware—building upon advances since GEN 1.

---

## GEN 1 Foundation (Archived)

All previous work (389 commits, Nov 2024 – Dec 2025) has been archived intact inside [`GEN 1/`](GEN%201/) as a historical baseline and technical reference:

- **Technical Summary Report**: [`GEN 1/report/GEN1_Summary_Report.pdf`](GEN%201/report/GEN1_Summary_Report.pdf) ([source `.tex`](GEN%201/report/GEN1_Summary_Report.tex))
- **Demo Video**: [`GEN 1/Python_demo.mp4`](GEN%201/Python_demo.mp4)
- **Legacy README**: [`GEN 1/README.md`](GEN%201/README.md)

**What GEN 1 proved:**
- Embedded Raspberry Pi camera appliances with headless Wi-Fi AP control, focus assist, and `ffmpeg` recording (`Sunspot_V1.0` → `Sunspot_Lite` → `Sunspot_V2.0`).
- Custom YOLOv8 volleyball ball detection (**95.2% mAP@50** with `models_ball4.pt`) and 7-class action detection (**99.0% mAP@50** with `modeln_volleyballactions1.pt`), plus the hybrid **IVIS v1** detector. *(Note: the original GEN 1 training datasets remain stored externally on a home workstation.)*
- Real-time monocular 3D ball localization inside a calibrated 1 × 1 × 1 m cube (`solvePnP` + apparent-radius depth) streamed to an interactive Three.js web dashboard.
- Containerized ROS 2 Humble node architecture on Raspberry Pi 5 (~20 FPS @ 640×640).

---

## Repository Structure

```text
Sunspot/
├── README.md                  # GEN 2 project overview & roadmap (this file)
├── docs/
│   └── literature_review/     # GEN 2 literature review workspace (next phase)
└── GEN 1/                     # Archived Generation 1 codebase, models, & report
    ├── report/
    │   ├── GEN1_Summary_Report.tex
    │   └── GEN1_Summary_Report.pdf
    ├── CameraCalibration+Extras/
    ├── ComputerVisionResearch/
    ├── ExtriniscIntrinsicResearch/
    ├── ProjectVersion1/
    ├── Sunspot_Lite/
    ├── Sunspot_V1.0/
    ├── Sunspot_V2.0/
    ├── Python_demo.mp4
    └── README.md
```

---

## Roadmap

- [x] **Phase 0 — GEN 1 Archival & Retrospective**: Audit repository, archive legacy work in `GEN 1/`, compile LaTeX summary report, and redefine project objectives.
- [ ] **Phase 1 — Literature Review & Architecture Trade Study** *(Next)*: Survey state-of-the-art sports ball/player tracking, monocular vs. multi-camera 3D reconstruction, rally/action/serve recognition, auto-labeling pipelines, and edge AI accelerators.
- [ ] **Phase 2 — Auto-Labeling & Dataset v3**: Build an automated labeling pipeline extending the GEN 1 workstation dataset to full-court match footage.
- [ ] **Phase 3 — Edge Hardware Prototyping & Calibration**: Implement automated court registration, synchronized capture, and real-time inference benchmarking.
- [ ] **Phase 4 — Match Analytics & 3D Replay**: Integrate scoring state machine, serve detection, landing heatmaps, and live/post-game 3D court viewer.
