#!/usr/bin/env python3
"""Audit compiled GEN2_Literature_Review artifacts for citation integrity,
zero undefined refs/citations, and >= 200 unique inline citations.
"""

from __future__ import annotations

import json
import re
import sys
from collections import Counter
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
BIB_FILE = ROOT / "references.bib"
CURATED_FILE = ROOT / "data" / "curated_papers.json"
LOG_FILE = ROOT / "GEN2_Literature_Review.log"
BLG_FILE = ROOT / "GEN2_Literature_Review.blg"
BCF_FILE = ROOT / "GEN2_Literature_Review.bcf"
PDF_FILE = ROOT / "GEN2_Literature_Review.pdf"


def main() -> int:
    ok = True
    print("=== Project Sunspot GEN 2 Literature Review Audit ===")

    if not PDF_FILE.exists() or PDF_FILE.stat().st_size < 10_000:
        print(f"[FAIL] PDF missing or too small: {PDF_FILE}")
        return 1
    print(f"[OK] PDF exists: {PDF_FILE.stat().st_size / 1024:.1f} KB")

    # Parse BibTeX keys
    bib_keys = set(re.findall(r"@\w+\{([^,\s]+),", BIB_FILE.read_text(encoding="utf-8")))
    print(f"[INFO] BibTeX entries in references.bib: {len(bib_keys)}")

    # Parse curated JSON
    curated = json.load(open(CURATED_FILE, "r", encoding="utf-8"))
    key_to_sec = {}
    for sec, items in curated.items():
        for it in items:
            key_to_sec[it["key"]] = sec

    # Check inline cited keys from .tex files (excluding comments)
    cited_keys = set()
    cite_re = re.compile(r"\\(?:cite|parencite|textcite|autocite|footcite|citet|citep)\*?(?:\[[^\]]*\])*\{([^}]+)\}")
    tex_files = [ROOT / "GEN2_Literature_Review.tex"] + sorted((ROOT / "sections").glob("*.tex"))
    nocite_found = False
    for tf in tex_files:
        text = tf.read_text(encoding="utf-8")
        # Strip LaTeX comments
        lines = [re.sub(r"(?<!\\)%.*$", "", ln) for ln in text.splitlines()]
        clean = "\n".join(lines)
        if "\\nocite" in clean:
            nocite_found = True
        for m in cite_re.finditer(clean):
            for k in m.group(1).split(","):
                k = k.strip()
                if k:
                    cited_keys.add(k)

    print(f"[INFO] Unique inline-cited keys in .tex: {len(cited_keys)}")
    if nocite_found:
        print("[FAIL] \\nocite detected! All citations must be inline.")
        ok = False

    if len(cited_keys) < 200:
        print(f"[FAIL] Fewer than 200 unique inline citations ({len(cited_keys)})!")
        ok = False
    else:
        print(f"[OK] Citation target met: {len(cited_keys)} >= 200")

    missing_in_bib = sorted(cited_keys - bib_keys)
    unused_in_bib = sorted(bib_keys - cited_keys)
    if missing_in_bib:
        print(f"[FAIL] Cited keys missing from references.bib ({len(missing_in_bib)}): {missing_in_bib[:15]}")
        ok = False
    if unused_in_bib:
        print(f"[WARN] Unused keys in references.bib ({len(unused_in_bib)}): {unused_in_bib[:15]}")

    unverified = sorted(cited_keys - set(key_to_sec.keys()))
    if unverified:
        print(f"[FAIL] Cited keys missing from curated_papers.json ({len(unverified)}): {unverified[:15]}")
        ok = False

    sec_counts = Counter(key_to_sec[k] for k in cited_keys if k in key_to_sec)
    print("[INFO] Cited keys by primary section:", dict(sorted(sec_counts.items())))

    # Check .log for undefined citations/references and overfull boxes
    if LOG_FILE.exists():
        log_txt = LOG_FILE.read_text(encoding="utf-8", errors="replace")
        undef_cites = re.findall(r"Citation '([^']+)' on page \d+ undefined", log_txt)
        undef_refs = re.findall(r"Reference '([^']+)' on page \d+ undefined", log_txt)
        overfull = re.findall(r"Overfull \\hbox \(([0-9.]+)pt too wide\)", log_txt)
        severe_overfull = [float(x) for x in overfull if float(x) > 10.0]
        if undef_cites:
            print(f"[FAIL] Undefined citations in log: {sorted(set(undef_cites))}")
            ok = False
        else:
            print("[OK] Zero undefined citations in LaTeX log")
        if undef_refs:
            print(f"[FAIL] Undefined references in log: {sorted(set(undef_refs))}")
            ok = False
        else:
            print("[OK] Zero undefined cross-references in LaTeX log")
        print(f"[INFO] Overfull hboxes > 10pt: {len(severe_overfull)} (total overfull: {len(overfull)})")

    if BLG_FILE.exists():
        blg_txt = BLG_FILE.read_text(encoding="utf-8", errors="replace")
        biber_errs = [ln for ln in blg_txt.splitlines() if "ERROR" in ln]
        biber_warns = [ln for ln in blg_txt.splitlines() if "WARN" in ln]
        if biber_errs:
            print(f"[FAIL] Biber errors ({len(biber_errs)}):")
            for e in biber_errs[:10]:
                print("  ", e)
            ok = False
        else:
            print("[OK] Zero Biber errors")
        print(f"[INFO] Biber warnings: {len(biber_warns)}")
        for w in biber_warns[:8]:
            print("  ", w)

    # Check PDF page count
    if PDF_FILE.exists():
        import subprocess
        out = subprocess.run(["pdfinfo", str(PDF_FILE)], capture_output=True, text=True)
        for ln in out.stdout.splitlines():
            if ln.startswith("Pages:"):
                print(f"[INFO] PDF {ln}")

    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
