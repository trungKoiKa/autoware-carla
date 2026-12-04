#!/usr/bin/env bash
# Chuyển báo cáo .md -> .pdf (cùng tên, cùng thư mục) để PDF luôn đồng bộ với md.
# Dùng: ./reports/md2pdf.sh reports/Report_Week4_HoangTrungAnh.md
# Cần: google-chrome; python-markdown (tự cài vào ~/.cache/md2pdf-venv lần đầu).
set -euo pipefail
MD="$(realpath "$1")"
PDF="${MD%.md}.pdf"
VENV="$HOME/.cache/md2pdf-venv"
[ -x "$VENV/bin/python" ] || { python3 -m venv "$VENV" && "$VENV/bin/pip" install -q markdown; }
TMP="$(mktemp -d)"; trap 'rm -rf "$TMP"' EXIT

"$VENV/bin/python" - "$MD" "$TMP/report.html" <<'PY'
import sys, re, html, markdown
src = open(sys.argv[1], encoding="utf-8").read()
m = re.search(r"^# (.+)$", src, re.M)
title = m.group(1).strip() if m else "Báo cáo"
body = markdown.markdown(src, extensions=["tables", "fenced_code", "sane_lists"])
# '---' ngay trước một tiêu đề cấp 1 (PHẦN ...) -> sang trang mới
body = re.sub(r"<hr\s*/?>\s*(?=<h1)", '<div class="pagebreak"></div>', body)
css = """
@page { size: A4; margin: 16mm 14mm; }
body { font-family: "Noto Sans", "DejaVu Sans", Arial, sans-serif; font-size: 10pt; line-height: 1.45; color: #1f2328; }
h1 { font-size: 18pt; margin: 0 0 8px; } h2 { font-size: 14pt; margin: 18px 0 6px; }
h3 { font-size: 11.5pt; margin: 14px 0 6px; }
h1, h2, h3 { page-break-after: avoid; }
table { border-collapse: collapse; width: 100%; margin: 8px 0; font-size: 8.8pt; }
th, td { border: 1px solid #d0d7de; padding: 4px 6px; vertical-align: top; text-align: left; }
th { background: #f6f8fa; } tr { page-break-inside: avoid; }
code { font-family: "DejaVu Sans Mono", monospace; font-size: 85%; background: #eff1f3; padding: 1px 4px; border-radius: 3px; }
pre { background: #f6f8fa; padding: 8px 10px; border-radius: 4px; white-space: pre-wrap; }
pre code { background: none; padding: 0; }
hr { border: 0; border-top: 1px solid #d0d7de; margin: 14px 0; }
.pagebreak { page-break-before: always; }
"""
open(sys.argv[2], "w", encoding="utf-8").write(
    f'<!DOCTYPE html><html lang="vi"><head><meta charset="utf-8"><title>{html.escape(title)}</title>'
    f"<style>{css}</style></head><body>{body}</body></html>")
PY

google-chrome --headless=new --disable-gpu --no-pdf-header-footer \
  --print-to-pdf="$PDF" "file://$TMP/report.html" 2>/dev/null
echo "Đã tạo: $PDF"
