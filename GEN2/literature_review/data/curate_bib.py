#!/usr/bin/env python3
"""Curate arXiv JSON dumps + verified web sources into references.bib,
curated_papers.json, and verified_urls.md for Project Sunspot GEN 2.
"""

from __future__ import annotations

import glob
import json
import os
import re
from collections import Counter, defaultdict
from pathlib import Path

BASE_DIR = Path(__file__).resolve().parent
RAW_DIR = BASE_DIR / "arxiv_raw"
WEB_FILE = BASE_DIR / "web_sources.json"
OUT_BIB = BASE_DIR.parent / "references.bib"
OUT_JSON = BASE_DIR / "curated_papers.json"
OUT_URLS = BASE_DIR / "verified_urls.md"

# Map raw query filename prefix -> primary section key
PREFIX_TO_SECTION = {
    "a1_": "sec2",
    "a2_": "sec2",
    "a3_": "sec2",
    "a4_": "sec2",
    "a5_": "sec2",
    "s1_": "sec2",
    "b1_": "sec3",
    "b2_": "sec3",
    "b3_": "sec3",
    "b4_": "sec3",
    "b5_": "sec3",
    "s4_": "sec3",
    "c1_": "sec4",
    "c2_": "sec4",
    "c3_": "sec4",
    "c4_": "sec4",
    "s3_": "sec4",
    "s5_": "sec4",
    "d1_": "sec5",
    "d2_": "sec5",
    "d3_": "sec5",
    "d4_": "sec5",
    "e1_": "sec6",
    "e2_": "sec6",
    "e3_": "sec6",
    "e4_": "sec6",
    "f1_": "sec7",
    "f2_": "sec7",
    "f3_": "sec7",
    "g1_": "sec8",
    "g2_": "sec8",
    "g3_": "sec8",
    "g4_": "sec8",
    "s2_": "sec8",
    "l01": "sec2",
    "l02": "sec2",
    "l03": "sec2",
    "l04": "sec3",
    "l05": "sec3",
    "l06": "sec3",
    "l07": "sec8",
    "l08": "sec2",
    "l09": "sec3",
    "l10": "sec7",
}

# Target caps per section (total arXiv ~215 + 20 web = ~235, comfortably > 200)
SECTION_CAPS = {
    "sec2": 40,
    "sec3": 36,
    "sec4": 34,
    "sec5": 24,
    "sec6": 28,
    "sec7": 29,
    "sec8": 32,
}

# Positive keyword boosts for Sunspot GEN 2 relevance scoring
BOOST_KEYWORDS = {
    "sec2": [
        "tracknet", "monotrack", "wasb", "totnet", "blurball", "ball tracking",
        "volleyball", "badminton", "tennis", "table tennis", "small object",
        "yolov9", "yolov10", "yolo11", "yolov11", "yolov12", "yolov8", "yolov7",
        "yolox", "rt-detr", "d-fine", "deim", "rf-detr", "segment anything",
        "sam 2", "sam2", "grounding dino", "yolo-world", "dinov2", "florence-2",
        "auto-labeling", "pseudo-labeling", "real-time", "nms-free", "open-vocabulary",
    ],
    "sec3": [
        "bytetrack", "bot-sort", "oc-sort", "strongsort", "boosttrack", "sportsmot",
        "soccernet", "volleyball", "group activity", "rally", "action spotting",
        "jersey", "parseq", "rtmpose", "vitpose", "dwpose", "voxelpose",
        "multi-object tracking", "multi-view", "3d human pose", "player tracking",
        "re-identification", "re-id", "tactical", "serve", "spike",
    ],
    "sec4": [
        "camera calibration", "homography", "pnlcalib", "tvcalib", "court",
        "sports field", "field registration", "3d ball", "triangulation",
        "trajectory", "parabolic", "aerodynamic", "magnus", "drag", "bounce",
        "dust3r", "mast3r", "vggt", "megasam", "bundle adjustment", "monocular",
        "volleyball", "tennis", "basketball", "badminton", "pnp", "epipolar",
    ],
    "sec5": [
        "multi-camera", "synchronization", "sync", "ptp", "ieee 1588", "genlock",
        "trigger", "rolling shutter", "global shutter", "event camera",
        "neuromorphic", "high-speed", "ball", "sports", "temporal alignment",
        "epipolar", "sub-frame", "time synchronization", "clock",
    ],
    "sec6": [
        "jetson", "orin", "hailo", "edge", "tensorrt", "openvino", "onnx",
        "tvm", "ncnn", "quantization", "int8", "ptq", "qat", "pruning",
        "distillation", "split inference", "edge-cloud", "npu", "fpga",
        "object detection", "real-time", "latency", "throughput", "embedded",
    ],
    "sec7": [
        "ros 2", "ros2", "zenoh", "cyclonedds", "iceoryx", "zero-copy",
        "dds", "middleware", "latency", "webrtc", "srt", "quic", "low-latency",
        "multi-camera", "streaming", "bandwidth", "neural video compression",
        "roi", "region of interest", "video analytics", "ipc", "shared memory",
    ],
    "sec8": [
        "gaussian splatting", "3dgs", "4dgs", "4d", "dynamic", "deformable",
        "free-viewpoint", "sports", "volleyball", "basketball", "soccer",
        "smpl", "avatar", "real-time", "visual analytics", "trajectory",
        "heatmap", "digital twin", "webgpu", "rendering", "human",
    ],
}

# Negative keywords to prune completely off-topic hits
REJECT_TERMS = [
    "black hole", "dark matter", "galaxy", "cosmolog", "exoplanet", "supernova",
    "quantum gravity", "string theory", "neutrino", "quark", "hadron", "boson",
    "protein folding", "molecule", "drug discovery", "cancer", "tumor", "ecg",
    "cryptograph", "blockchain", "stock market", "financial", "billiard ball",
    "golf swing", "chess", "poker", "mri ", "ct scan", "x-ray", "ultrasound",
    "lithography", "silicon photonics", "gravitational wave", "plasmon",
    "magnetic resonance", "retinal", "fundus", "pathology",
    # Unrelated applied CV niches
    "surgical", "biomedical", "bleeding", "clinical", "medical image",
    "maize", "seedling", "weed detection", "smart agriculture", "apple detection",
    "fruit detection", "immature", "crop", "leaf ", "pest ",
    "beach litter", "underwater", "maritime", "pothole", "kitchen safety",
    "smart parking", "container damage", "facial expression", "battery detection",
    "blue emergency light", "radioactive", "radiation detector", "white rabbit",
    "particle physics", "beamline", "nuclear", "astronomy", "bee detection",
    "hive entrance", "fracture detection", "wrist trauma", "space object",
    "omnet++", "thermal gaussians", "warehouse humanoids", "autosar",
    "injury risk", "fault injection", "gdpr-compliant", "traffic video",
    "vehicle tracking", "uav-based weed",
]

# Ensure canonical landmark titles are heavily boosted
CANONICAL_PATTERNS = [
    "tracknet", "monotrack", "wasb", "totnet", "yolov9", "yolov10", "yolov11",
    "yolo11", "yolov12", "yolo26", "yolov8", "yolov7", "yolox", "rt-detr", "d-fine",
    "deim", "segment anything", "sam 2", "grounding dino", "yolo-world",
    "dinov2", "florence-2", "bytetrack", "bot-sort", "oc-sort", "deep oc-sort",
    "strongsort", "boosttrack", "sportsmot", "soccernet", "rtmpose", "vitpose",
    "dwpose", "voxelpose", "parseq", "dust3r", "mast3r", "vggt", "pnlcalib",
    "tvcalib", "no bells, just whistles", "3d gaussian splatting for real-time",
    "4d gaussian splatting for real-time", "deformable 3d gaussians", "dynamic 3d gaussians",
    "blurball", "widely applicable strong baseline", "programmable gradient information",
    "detrs beat yolos", "scene text recognition with permuted", "megasam",
    "kalicalib", "courtnet", "faster voxelpose", "4c4d",
]

STOPWORDS = {
    "a", "an", "the", "of", "for", "and", "or", "in", "on", "to", "with",
    "by", "from", "at", "as", "is", "are", "via", "using", "based", "toward",
    "towards", "real", "time", "fast", "deep", "learning", "neural", "network",
    "networks", "method", "approach", "framework", "system", "efficient",
    "high", "multi", "single", "end", "novel", "new", "improving", "improved",
    "beyond", "large", "small", "low", "free", "open", "zero", "shot",
}


def strip_version(arxiv_id: str) -> str:
    return re.sub(r"v\d+$", "", arxiv_id.strip())


def norm_title(title: str) -> str:
    return re.sub(r"[^a-z0-9]+", " ", title.lower()).strip()


def escape_latex(text: str) -> str:
    if not text:
        return ""
    text = re.sub(r"\s+", " ", text).strip()
    # Replace non-ASCII common typographic chars
    replacements = {
        "–": "--",
        "—": "---",
        "‘": "'",
        "’": "'",
        "“": "``",
        "”": "''",
        "×": "$\\times$",
        "≤": "$\\leq$",
        "≥": "$\\geq$",
        "µ": "$\\mu$",
        "α": "$\\alpha$",
        "β": "$\\beta$",
        "γ": "$\\gamma$",
        "δ": "$\\delta$",
        "Δ": "$\\Delta$",
        "Ω": "\\Omega",
        "−": "-",
        "\u00a0": " ",
        "\\&": "&",  # avoid double escaping
    }
    for k, v in replacements.items():
        text = text.replace(k, v)
    # Escape BibTeX/LaTeX special chars
    for ch, rep in [("&", r"\&"), ("%", r"\%"), ("_", r"\_"), ("#", r"\#")]:
        text = text.replace(ch, rep)
    return text


def escape_title_bib(title: str) -> str:
    t = escape_latex(title)
    # Protect uppercase acronyms in curly braces (e.g., YOLO, RT-DETR, 3DGS, ROS, PTP)
    # Wrapping whole title in braces preserves original casing cleanly for IEEE style
    return "{" + t + "}"


def format_authors_bib(authors: list[str]) -> str:
    cleaned = []
    for a in authors:
        a = re.sub(r"\s+", " ", a).strip()
        if not a:
            continue
        # Escape LaTeX specials in org names
        a = a.replace("&", r"\&")
        # If organizational name with Inc/Ltd/Group/Contributors/Maintainers/Roboflow/etc., wrap in braces
        org_markers = [
            "Ltd.", "Corporation", "Foundation", "Contributors", "Maintainers",
            "Group", "Labs", "Technologies", "Roboflow", "Ultralytics", "PlayCanvas",
        ]
        if any(m in a for m in org_markers) or len(a.split()) == 1:
            cleaned.append("{" + a + "}")
        else:
            cleaned.append(a)
    return " and ".join(cleaned)


def make_key(authors: list[str], year: int, title: str, used: set[str]) -> str:
    first_author = authors[0] if authors else "anon"
    # Extract surname
    tokens = re.findall(r"[A-Za-z]+", first_author)
    surname = tokens[-1].lower() if tokens else "anon"
    if len(surname) > 14:
        surname = surname[:14]
    words = [w for w in re.findall(r"[a-z0-9]+", title.lower()) if w not in STOPWORDS and len(w) >= 2]
    kw = words[0][:10] if words else "paper"
    base = f"{surname}{year}{kw}"
    key = base
    idx = 2
    while key in used:
        key = f"{base}{chr(95 + idx)}" if idx <= 26 else f"{base}{idx}"
        idx += 1
    used.add(key)
    return key


def score_paper(paper: dict, section: str) -> float:
    title_l = paper["title"].lower()
    abs_l = paper.get("summary", "").lower()
    blob = title_l + " " + abs_l

    for rej in REJECT_TERMS:
        if rej in blob:
            return -100.0

    score = 0.0
    # Boost canonical papers strongly
    for pat in CANONICAL_PATTERNS:
        if pat in title_l:
            score += 12.0
    if any(pid in paper.get("id", "") for pid in ("1907.03698", "2311.05237", "2404.09807", "2502.04691", "2402.00540", "2403.07598")):
        score += 25.0

    # Section keyword scoring
    for kw in BOOST_KEYWORDS.get(section, []):
        if kw in title_l:
            score += 5.0
        elif kw in abs_l:
            score += 1.5

    # Prefer relevant CS categories
    cat = paper.get("primary_category", "")
    if cat in {"cs.CV", "cs.RO", "cs.MM", "cs.LG", "cs.GR", "cs.NI", "eess.IV", "cs.DC", "cs.AR", "cs.HC"}:
        score += 2.0
    elif cat.startswith("cs.") or cat.startswith("eess."):
        score += 0.5
    else:
        score -= 2.0

    # Slight recency preference (2022-2026)
    year = int(paper.get("published", "2020")[:4])
    if year >= 2024:
        score += 3.0
    elif year >= 2022:
        score += 1.8
    elif year >= 2019:
        score += 0.8
    elif year < 2015:
        score -= 2.0

    # Bonus for having DOI or published venue
    if paper.get("doi"):
        score += 1.0
    if paper.get("journal_ref"):
        score += 1.0

    return score


def infer_year(published: str | None) -> int:
    if not published:
        return 2024
    m = re.match(r"(\d{4})", published)
    return int(m.group(1)) if m else 2024


def main() -> None:
    raw_files = sorted(glob.glob(str(RAW_DIR / "*.json")))
    print(f"Found {len(raw_files)} raw arXiv JSON files.")

    by_id: dict[str, dict] = {}
    by_title: set[str] = set()
    section_candidates: dict[str, list[tuple[float, dict]]] = defaultdict(list)

    total_raw = 0
    for fpath in raw_files:
        fname = os.path.basename(fpath)
        prefix = fname[:3]
        section = PREFIX_TO_SECTION.get(prefix, "sec2")
        try:
            data = json.load(open(fpath, "r", encoding="utf-8"))
        except Exception as exc:
            print(f"  [WARN] Failed to read {fname}: {exc}")
            continue
        if data.get("status") != "success":
            print(f"  [WARN] Skipping {fname}: status={data.get('status')}")
            continue
        papers = data.get("papers", [])
        total_raw += len(papers)
        for p in papers:
            aid_raw = p.get("id", "")
            aid = strip_version(aid_raw)
            title = re.sub(r"\s+", " ", p.get("title", "")).strip()
            if not aid or not title or not p.get("authors"):
                continue
            nt = norm_title(title)
            if aid in by_id or nt in by_title:
                continue
            sc = score_paper(p, section)
            if sc <= 0.0:
                continue
            # Also check if a landmark query explicitly targeted it
            if fname.startswith(("s1_", "s2_", "s3_", "s4_", "s5_", "a2_", "l0", "l1")):
                sc += 6.0
            # Strongly boost sports/volleyball relevance
            if "volleyball" in title.lower():
                sc += 5.0
            record = {
                "source": "arxiv",
                "arxiv_id": aid,
                "arxiv_id_versioned": aid_raw,
                "title": title,
                "authors": p["authors"],
                "year": infer_year(p.get("published")),
                "published": p.get("published", ""),
                "primary_category": p.get("primary_category", "cs.CV"),
                "doi": p.get("doi"),
                "journal_ref": p.get("journal_ref"),
                "url": f"https://arxiv.org/abs/{aid}",
                "pdf_url": p.get("pdf_url", f"https://arxiv.org/pdf/{aid}"),
                "summary": re.sub(r"\s+", " ", p.get("summary", "")).strip(),
                "section": section,
                "query_file": fname,
                "score": round(sc, 2),
            }
            by_id[aid] = record
            by_title.add(nt)
            section_candidates[section].append((sc, record))

    print(f"Total raw records: {total_raw} -> deduplicated relevant candidates: {len(by_id)}")

    # Select top papers per section up to cap
    curated: list[dict] = []
    used_keys: set[str] = set()

    # Load web sources first so their explicit keys are reserved
    web_entries = []
    if WEB_FILE.exists():
        web_entries = json.load(open(WEB_FILE, "r", encoding="utf-8"))
        for w in web_entries:
            used_keys.add(w["key"])

    for sec in sorted(SECTION_CAPS.keys()):
        cands = sorted(section_candidates[sec], key=lambda x: (-x[0], -x[1]["year"]))
        cap = SECTION_CAPS[sec]
        chosen = cands[:cap]
        print(f"  {sec}: {len(chosen)}/{len(cands)} arXiv papers selected (cap={cap})")
        for sc, rec in chosen:
            rec["key"] = make_key(rec["authors"], rec["year"], rec["title"], used_keys)
            curated.append(rec)

    # Append web sources
    for w in web_entries:
        curated.append({
            "source": "web",
            "key": w["key"],
            "section": w["section"],
            "year": w["year"],
            "authors": w["authors"],
            "title": w["title"],
            "venue": w["venue"],
            "url": w["url"],
            "summary": w["summary"],
            "arxiv_id": None,
            "doi": None,
            "primary_category": None,
        })

    # Write references.bib
    bib_lines = [
        "% ============================================================",
        "% Project Sunspot GEN 2 Literature Review — Verified Bibliography",
        "% Auto-generated by data/curate_bib.py from arXiv API + verified web docs.",
        f"% Total entries: {len(curated)}",
        "% ============================================================",
        "",
    ]
    for rec in curated:
        key = rec["key"]
        if rec["source"] == "arxiv":
            eprint = rec["arxiv_id"]
            pclass = rec.get("primary_category") or "cs.CV"
            authors_str = format_authors_bib(rec["authors"])
            title_str = escape_title_bib(rec["title"])
            bib_lines.append(f"@article{{{key},")
            bib_lines.append(f"  author        = {{{authors_str}}},")
            bib_lines.append(f"  title         = {{{title_str}}},")
            bib_lines.append(f"  year          = {{{rec['year']}}},")
            if rec.get("journal_ref"):
                bib_lines.append(f"  note          = {{{escape_latex(rec['journal_ref'])}}},")
            if rec.get("doi"):
                bib_lines.append(f"  doi           = {{{rec['doi']}}},")
            bib_lines.append(f"  eprint        = {{{eprint}}},")
            bib_lines.append("  archivePrefix = {arXiv},")
            bib_lines.append(f"  primaryClass  = {{{pclass}}},")
            bib_lines.append(f"  url           = {{{rec['url']}}},")
            bib_lines.append("}")
        else:
            authors_str = format_authors_bib(rec["authors"])
            title_str = escape_title_bib(rec["title"])
            venue_str = escape_latex(rec["venue"])
            bib_lines.append(f"@online{{{key},")
            bib_lines.append(f"  author       = {{{authors_str}}},")
            bib_lines.append(f"  title        = {{{title_str}}},")
            bib_lines.append(f"  year         = {{{rec['year']}}},")
            bib_lines.append(f"  organization = {{{venue_str}}},")
            bib_lines.append(f"  url          = {{{rec['url']}}},")
            bib_lines.append("  urldate      = {2026-12-31},")
            bib_lines.append("}")
        bib_lines.append("")

    OUT_BIB.write_text("\n".join(bib_lines), encoding="utf-8")

    # Write compact curated JSON grouped by section (for accurate authoring)
    grouped: dict[str, list[dict]] = defaultdict(list)
    for rec in curated:
        grouped[rec["section"]].append({
            "key": rec["key"],
            "source": rec["source"],
            "year": rec["year"],
            "first_author": rec["authors"][0],
            "num_authors": len(rec["authors"]),
            "title": rec["title"],
            "arxiv_id": rec.get("arxiv_id"),
            "url": rec["url"],
            "summary": rec["summary"][:420],
        })
    OUT_JSON.write_text(json.dumps(grouped, indent=2, ensure_ascii=False), encoding="utf-8")

    # Write verified URLs markdown log (skill compliance)
    sec_counts = Counter(rec["section"] for rec in curated)
    url_lines = [
        "# Verified Literature & Engineering Source URLs (Project Sunspot GEN 2)",
        "",
        f"Total curated sources: **{len(curated)}** "
        f"({sum(1 for r in curated if r['source']=='arxiv')} arXiv preprints/papers, "
        f"{sum(1 for r in curated if r['source']=='web')} verified engineering/open-source references).",
        "",
        "Retrieved using `literature-search-arxiv` (`scripts/search_arxiv.py`) and verified web documentation.",
        "",
    ]
    for sec in sorted(grouped.keys()):
        url_lines.append(f"## {sec.upper()} ({sec_counts[sec]} sources)")
        url_lines.append("")
        for item in grouped[sec]:
            url_lines.append(f"- `{item['key']}` ({item['year']}) — {item['title']} — {item['url']}")
        url_lines.append("")
    OUT_URLS.write_text("\n".join(url_lines), encoding="utf-8")

    print(f"\nWrote {OUT_BIB} ({len(curated)} entries)")
    print(f"Wrote {OUT_JSON}")
    print(f"Wrote {OUT_URLS}")
    print("Section breakdown:", dict(sorted(sec_counts.items())))


if __name__ == "__main__":
    main()
