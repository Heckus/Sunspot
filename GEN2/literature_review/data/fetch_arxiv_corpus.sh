#!/usr/bin/env bash
set -euo pipefail

SCRIPT="/home/hecke/.gemini/config/plugins/scientific-literature/skills/literature_search_arxiv/scripts/search_arxiv.py"
OUT_DIR="/home/hecke/0Github/Sunspot/GEN2/literature_review/data/arxiv_raw"
mkdir -p "$OUT_DIR"

run_query() {
  local name="$1"
  local query="$2"
  local max_res="${3:-25}"
  local sort_by="${4:-relevance}"
  local out_file="${OUT_DIR}/${name}.json"

  if [[ -s "$out_file" ]] && grep -q '"status": "success"' "$out_file"; then
    echo "[SKIP] $name (already fetched)"
    return 0
  fi

  echo "[FETCH] $name (max=$max_res, sort=$sort_by) ..."
  if uv run "$SCRIPT" --query "$query" --max_results "$max_res" --sort_by "$sort_by" --sort_order descending > "$out_file" 2>/dev/null; then
    local cnt
    cnt=$(python3 -c "import json,sys; d=json.load(open('$out_file')); print(d.get('results_count',0))" 2>/dev/null || echo "0")
    echo "  -> $cnt papers"
  else
    echo "  -> ERROR fetching $name" >&2
  fi
  sleep 3.5
}

# Pillar A: Sec 2 — Object Detection, Small/Fast Ball Tracking & Auto-Labeling
run_query "a1_ball_tracking_sports" 'abs:"ball tracking" AND (abs:volleyball OR abs:tennis OR abs:badminton OR abs:sports)' 30 relevance
run_query "a2_tracknet_family" 'ti:TrackNet OR ti:MonoTrack OR ti:WASB OR ti:TOTNet OR ti:BlurBall' 25 submittedDate
run_query "a3_realtime_detectors" '(ti:YOLOv9 OR ti:YOLOv10 OR ti:YOLO11 OR ti:YOLOv12 OR ti:"RT-DETR" OR ti:"D-FINE" OR ti:DEIM) AND cat:cs.CV' 30 relevance
run_query "a4_foundation_vision" '(ti:"Segment Anything" OR ti:"SAM 2" OR ti:"Grounding DINO" OR ti:"YOLO-World" OR ti:DINOv2 OR ti:"Florence-2") AND cat:cs.CV' 25 relevance
run_query "a5_autolabeling_detection" '(abs:"auto-labeling" OR abs:"pseudo-labeling") AND abs:"object detection" AND cat:cs.CV' 25 submittedDate

# Pillar B: Sec 3 — Sports MOT, Pose, Re-ID, Jersey OCR & Action/Rally Analytics
run_query "b1_sports_mot" '(ti:ByteTrack OR ti:"BoT-SORT" OR ti:"OC-SORT" OR ti:StrongSORT OR ti:BoostTrack OR ti:SportsMOT) AND cat:cs.CV' 25 relevance
run_query "b2_volleyball_analytics" 'abs:volleyball AND (abs:"action recognition" OR abs:"group activity" OR abs:tracking OR abs:rally)' 30 relevance
run_query "b3_soccernet_sports_video" '(abs:SoccerNet OR abs:"sports video") AND (abs:"action spotting" OR abs:"player tracking" OR abs:"jersey number")' 30 submittedDate
run_query "b4_pose_estimation" '(ti:RTMPose OR ti:ViTPose OR ti:DWPose OR ti:VoxelPose OR ti:"3D human pose") AND (abs:"multi-view" OR abs:"real-time") AND cat:cs.CV' 25 relevance
run_query "b5_jersey_ocr" 'abs:"jersey number" AND (abs:recognition OR abs:sports OR abs:OCR)' 20 relevance

# Pillar C: Sec 4 — Camera Calibration, Court Registration & 3D Reconstruction
run_query "c1_sports_calibration" 'abs:"camera calibration" AND (abs:sports OR abs:court OR abs:field OR abs:homography) AND cat:cs.CV' 30 relevance
run_query "c2_3d_ball_trajectory" 'abs:"3D ball" AND (abs:trajectory OR abs:triangulation OR abs:monocular OR abs:reconstruction)' 25 relevance
run_query "c3_ball_aerodynamics" '(abs:parabolic OR abs:aerodynamic OR abs:Magnus) AND abs:ball AND abs:3D' 20 relevance
run_query "c4_3d_foundation" '(ti:DUSt3R OR ti:MASt3R OR ti:VGGT OR ti:MegaSaM) AND cat:cs.CV' 20 relevance

# Pillar D: Sec 5 — Multi-Camera Sync, Rolling/Global Shutter & Event Cameras
run_query "d1_multicam_sync" 'abs:"multi-camera" AND abs:synchronization AND (abs:tracking OR abs:sports OR abs:calibration OR abs:epipolar)' 25 relevance
run_query "d2_event_camera_sports" 'abs:"event camera" AND (abs:ball OR abs:"high-speed" OR abs:sports OR abs:"object tracking")' 25 relevance
run_query "d3_rolling_shutter" 'abs:"rolling shutter" AND (abs:correction OR abs:calibration OR abs:"high-speed") AND cat:cs.CV' 20 relevance
run_query "d4_ptp_camera_sync" '(abs:"IEEE 1588" OR abs:"Precision Time Protocol") AND (abs:camera OR abs:sensor OR abs:synchronization)' 20 relevance

# Pillar E: Sec 6 — Edge AI Hardware, Quantization, Compilers & Split Inference
run_query "e1_edge_accelerators" '(abs:"Jetson Orin" OR abs:Hailo OR abs:"edge AI" OR abs:"edge accelerator") AND abs:"object detection" AND abs:"real-time"' 25 submittedDate
run_query "e2_edge_runtimes" '(abs:TensorRT OR abs:OpenVINO OR abs:"ONNX Runtime" OR abs:TVM) AND abs:edge AND abs:inference' 25 relevance
run_query "e3_quantization_edge" '(abs:"post-training quantization" OR abs:"quantization-aware" OR abs:pruning OR abs:distillation) AND abs:"object detection" AND abs:edge' 25 submittedDate
run_query "e4_split_inference" '(abs:"split inference" OR abs:"edge-cloud") AND abs:"video analytics" AND abs:latency' 25 relevance

# Pillar F: Sec 7 — Data Rates, Zero-Copy Pipelines, Low-Latency Streaming & Middleware
run_query "f1_ros2_zenoh_dds" '(abs:"ROS 2" OR abs:ROS2) AND (abs:Zenoh OR abs:CycloneDDS OR abs:Iceoryx OR abs:"zero-copy" OR abs:latency)' 25 relevance
run_query "f2_webrtc_lowlatency" '(abs:WebRTC OR abs:"low-latency video" OR abs:"multi-camera streaming") AND (abs:"real-time" OR abs:bandwidth OR abs:edge)' 25 relevance
run_query "f3_roi_neural_compression" '(abs:"neural video compression" OR abs:ROI) AND abs:"video streaming" AND abs:"object detection"' 25 relevance

# Pillar G: Sec 8 — Live 3D Rendering, 3DGS/4DGS, Avatars & Visual Sports Analytics
run_query "g1_gaussian_splatting_dynamic" '(ti:"Gaussian Splatting" OR abs:"3D Gaussian Splatting") AND (abs:dynamic OR abs:"real-time" OR abs:sports OR abs:human)' 30 submittedDate
run_query "g2_free_viewpoint_sports" 'abs:"free-viewpoint" AND (abs:sports OR abs:volleyball OR abs:basketball OR abs:soccer)' 25 relevance
run_query "g3_smpl_realtime_avatar" '(abs:SMPL OR abs:"3D avatar") AND abs:"real-time" AND (abs:monocular OR abs:"multi-view")' 25 relevance
run_query "g4_sports_visual_analytics" 'abs:"visual analytics" AND abs:sports AND (abs:trajectory OR abs:heatmap OR abs:3D)' 25 relevance

# Landmark Supplemental Queries (recent 2023-2026 breakthroughs & canonical works)
run_query "s1_rf_detr_yolov8_compare" '(ti:"RF-DETR" OR ti:YOLOv8 OR ti:YOLOv7 OR ti:YOLOX OR ti:"YOLOv11" OR ti:"YOLO26") AND cat:cs.CV' 20 relevance
run_query "s2_3dgs_original_4dgs" 'ti:"3D Gaussian Splatting for Real-Time" OR ti:"4D Gaussian Splatting" OR ti:"Deformable 3D Gaussians" OR ti:"Dynamic 3D Gaussians"' 15 relevance
run_query "s3_court_pnlcalib" 'ti:PnLCalib OR ti:"TVCalib" OR ti:"No Bells, Just Whistles" OR ti:"Sports Field Registration"' 15 relevance
run_query "s4_deep_oc_sort_parseq" 'ti:"Deep OC-SORT" OR ti:"Scene Text Recognition with Permuted Autoregressive" OR ti:"PARSeq" OR ti:"StrongSORT"' 15 relevance
run_query "s5_event_track_volleyball" 'abs:"volleyball" AND (abs:"3D" OR abs:"ball" OR abs:"camera" OR abs:"heatmap")' 20 relevance

echo "[DONE] All arXiv queries completed."
ls -la "$OUT_DIR" | wc -l
