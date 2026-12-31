# Project SUNSPOT GEN 2 (Topology A+) — Systems Engineering Package

This directory expands the Topology A+ ("Pro Replay Studio") solution branch identified in the Phase 1 literature review ([`../literature_review/GEN2_Literature_Review.tex`](../literature_review/GEN2_Literature_Review.tex)) into a build-ready engineering specification, development and test manual, and stakeholder funding presentation.

## Directory Structure

```text
GEN2/systems_engineering/
├── README.md                                        # This overview and build guide
├── doc_a_technical_architecture/                    # Deliverable A (LaTeX -> PDF)
│   ├── Makefile
│   ├── references.bib                               # Copied from GEN2/literature_review/
│   ├── SUNSPOT_GEN2_Technical_Architecture.tex
│   ├── SUNSPOT_GEN2_Technical_Architecture.pdf
│   └── sections/                                    # 10 modular technical chapters
├── doc_b_development_and_test_plan/                 # Deliverable B (LaTeX -> PDF)
│   ├── Makefile
│   ├── references.bib                               # Copied from GEN2/literature_review/
│   ├── SUNSPOT_GEN2_Development_and_Test_Plan.tex
│   ├── SUNSPOT_GEN2_Development_and_Test_Plan.pdf
│   └── sections/                                    # 9 modular SE, ICD, WBS & test chapters
└── presentation/                                    # Deliverable C (HTML/CSS/JS pitch deck)
    └── index.html                                   # Self-contained QUT funding presentation
```

## Deliverable Summaries

- **Deliverable A — Technical Architecture and Product Specification (`SUNSPOT_GEN2_Technical_Architecture.pdf`):** Full specification of the finished Topology A+ product: 2 to 4 Hybrid Wireless/PoE Smart Camera Pods with split edge perception (`RF-DETR-Nano`, `WASB`/`TOTNet`, `RTMPose-s`), Central Portable Edge Hub (`Jetson Orin Nano Super` / `Orin NX`), dual hardware synchronization (RF `XTR` pulse and IEEE 1588 `linuxptp`), 60 Hz live WebGPU match intelligence with points-per-player scoring and 1-tap referee override, the `.sunspot` specialised court save bundle, and the layered dual-mode at-home RTX workstation replay studio (Pass 1 `Faster VoxelPose` + `SMPL` tactical twin, Pass 2 `4C4D` / `Instant4D` + `HumanGS` dynamic Gaussian Splatting compressed to `SPZ`/`SOG`).
- **Deliverable B — Systems Engineering Development, Integration and Test Plan (`SUNSPOT_GEN2_Development_and_Test_Plan.pdf`):** Operational engineering handbook designed for 1 to 2 developers working with agentic AI tools under an incremental, budget-gated build (Phase 0 at `$0` hardware spend through Phase 4 RTX studio). Contains master flowcharts, dependency DAG, 1-person linear and 2-person parallel swimlanes, field-level Interface Control Definitions (`ICD-01` through `ICD-06`), granular Work Packages (`WP-0.1` through `WP-4.6`), V-model HIL integration ladder, 18 executable verification test procedures (`TC-01` through `TC-18`), and a requirements verification matrix.
- **Deliverable C — QUT Stakeholder and Funding Presentation (`presentation/index.html`):** Self-contained 14-slide interactive HTML presentation pitching SUNSPOT for funding across Queensland University of Technology (QUT) grant, accelerator, industry partner, and seed avenues, with AUD/USD milestone funding tranches, interactive architecture and physics comparisons, keyboard/touch navigation, slide overview mode (`O`), and clean `@media print` PDF export.

## Build and View Instructions

### LaTeX Deliverables (A and B)

Requires `latexmk`, `pdflatex`, and `biber` (TeX Live).

```bash
cd GEN2/systems_engineering/doc_a_technical_architecture && make
cd GEN2/systems_engineering/doc_b_development_and_test_plan && make
```

To remove auxiliary build artifacts:

```bash
make clean
```

### Interactive Presentation (C)

Open `GEN2/systems_engineering/presentation/index.html` directly in any modern browser, or serve locally:

```bash
python3 -m http.server 8080 --directory GEN2/systems_engineering/presentation
```

Controls: Arrow keys or `Space` to navigate, `O` for slide overview, `F` for fullscreen, `P` or browser Print (`Ctrl+P` / `Cmd+P`) to export a 16:9 PDF deck.

## Currency Convention

All bills of materials and funding tables report Australian dollars (`A$`) alongside US dollar (`US$`) equivalents at the reference conversion rate `1 USD = 1.54 AUD`.

## Traceability

- Baseline archive: [`../../GEN1/report/GEN1_Summary_Report.tex`](../../GEN1/report/GEN1_Summary_Report.tex)
- Literature synthesis: [`../literature_review/GEN2_Literature_Review.tex`](../literature_review/GEN2_Literature_Review.tex)
