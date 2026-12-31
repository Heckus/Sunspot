#!/usr/bin/env bash
set -euo pipefail
SCRIPT="/home/hecke/.gemini/config/plugins/scientific-literature/skills/literature_search_arxiv/scripts/search_arxiv.py"
OUT="/home/hecke/0Github/Sunspot/GEN2/literature_review/data/arxiv_raw"

fetch() {
  local name="$1"; local q="$2"; local n="${3:-5}"
  echo "[LANDMARK] $name"
  uv run "$SCRIPT" --query "$q" --max_results "$n" --sort_by relevance --sort_order descending > "$OUT/${name}.json" 2>/dev/null || true
  sleep 3.2
}

fetch "l01_yolov9_rtdetr_dfine" 'ti:"Programmable Gradient Information" OR ti:"DETRs Beat YOLOs" OR ti:"D-FINE: Redefine"' 6
fetch "l02_grounding_dino_dinov2" 'ti:"Grounding DINO: Marrying" OR ti:"DINOv2: Learning Robust" OR ti:"Florence-2: Advancing"' 6
fetch "l03_tracknet_wasb" 'ti:"TrackNetV3" OR ti:"TrackNetV2" OR ti:"TrackNet: A Deep Learning Network for Tracking High-speed" OR ti:"WASB" OR ti:"Widely Applicable Strong Baseline for Sports"' 8
fetch "l04_ocsort_strongsort" 'ti:"Observation-Centric SORT" OR ti:"StrongSORT: Make DeepSORT" OR ti:"BoT-SORT: Robust" OR ti:"ByteTrack: Multi-Object"' 8
fetch "l05_rtmpose_vitpose_dwpose" 'ti:"RTMPose: Real-Time" OR ti:"ViTPose: Simple Vision" OR ti:"DWPose" OR ti:"VoxelPose: Towards"' 8
fetch "l06_soccernet_jersey" 'ti:"SoccerNet-v2" OR ti:"SoccerNet-Tracking" OR ti:"SoccerNet-v3" OR ti:"Scene Text Recognition with Permuted"' 8
fetch "l07_gs_dynamic_landmarks" 'ti:"4D Gaussian Splatting for Real-Time Dynamic" OR ti:"Dynamic 3D Gaussians: Tracking" OR ti:"Deformable 3D Gaussians for High-Fidelity"' 6
fetch "l08_sam_yolo_world_megasam" 'ti:"Segment Anything" AND au:Kirillov OR ti:"MegaSaM" OR ti:"SAM 2: Segment Anything in Images"' 6
fetch "l09_sports_volleyball_3d" 'abs:"volleyball" AND (abs:"3D" OR abs:"player tracking" OR abs:"ball detection" OR abs:"serve")' 15
fetch "l10_compression_roi_split" 'abs:"region of interest" AND abs:"video" AND (abs:"object detection" OR abs:"edge") AND cat:cs.CV' 15
echo "[DONE] Landmarks fetched."
