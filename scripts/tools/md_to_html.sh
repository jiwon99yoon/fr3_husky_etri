#!/usr/bin/env bash
# docs md -> 수식(KaTeX)이 보이는 단일 html. md가 원본이고 html은 다시 만들면 된다.
#   scripts/tools/md_to_html.sh docs/dual_fr3_joint_dynamics.md            # -> docs/dual_fr3_joint_dynamics.html
#   scripts/tools/md_to_html.sh docs/foo.md /tmp/foo.html
# 필요: pandoc (3.x). 볼 때 KaTeX·글꼴을 CDN에서 받으므로 인터넷이 필요하다(없으면 수식이 TeX 원문으로 보인다).
set -euo pipefail

src=${1:?usage: md_to_html.sh <in.md> [out.html]}
out=${2:-${src%.md}.html}
title=$(grep -m1 '^# ' "$src" | sed 's/^# //')
header=$(mktemp --suffix=.html)
trap 'rm -f "$header"' EXIT

cat >"$header" <<'EOF'
<meta name="viewport" content="width=device-width, initial-scale=1">
<link rel="stylesheet" href="https://fonts.googleapis.com/css2?family=IBM+Plex+Mono:wght@400;500&family=IBM+Plex+Sans+KR:wght@400;500;600;700&display=swap">
<style>
:root {
  --bg: #f3f5f6; --surface: #ffffff; --surface-2: #eaeef1;
  --ink: #14191d; --ink-2: #4a535b; --ink-3: #78818a;
  --line: #dde2e6; --line-2: #c3cbd2; --accent: #2a78d6;
  --font-body: "IBM Plex Sans KR", "Apple SD Gothic Neo", "Noto Sans KR", "Malgun Gothic", system-ui, sans-serif;
  --font-mono: "IBM Plex Mono", ui-monospace, "SFMono-Regular", Menlo, Consolas, monospace;
}
@media (prefers-color-scheme: dark) {
  :root:not([data-theme="light"]) {
    --bg: #111416; --surface: #1b1e21; --surface-2: #23282c; --ink: #eceff1; --ink-2: #b3bac1; --ink-3: #868e96;
    --line: #2c3136; --line-2: #3d444a; --accent: #3987e5; color-scheme: dark;
  }
}
:root[data-theme="dark"] {
  --bg: #111416; --surface: #1b1e21; --surface-2: #23282c; --ink: #eceff1; --ink-2: #b3bac1; --ink-3: #868e96;
  --line: #2c3136; --line-2: #3d444a; --accent: #3987e5; color-scheme: dark;
}
* { box-sizing: border-box; }
html { -webkit-text-size-adjust: 100%; }
body {
  margin: 0; background: var(--bg); color: var(--ink);
  font: 16px/1.7 var(--font-body); word-break: keep-all; overflow-wrap: break-word;
}
main { max-width: 920px; margin: 0 auto; padding: 40px 16px 80px; }
h1 { font-size: 1.75rem; line-height: 1.3; margin: 0 0 0.6em; font-weight: 700; }
h2 {
  font-size: 1.3rem; margin: 2.2em 0 0.6em; padding-top: 1em; border-top: 1px solid var(--line-2); font-weight: 600;
}
h3 { font-size: 1.1rem; margin: 1.6em 0 0.4em; font-weight: 600; }
p, ul, ol { margin: 0.6em 0; }
li { margin: 0.2em 0; }
strong { font-weight: 600; }
hr { border: 0; border-top: 1px solid var(--line); margin: 2em 0; }
a { color: var(--accent); }
code {
  font-family: var(--font-mono); font-size: 0.86em; background: var(--surface-2);
  padding: 0.1em 0.35em; border-radius: 4px; overflow-wrap: anywhere;
}
img { max-width: 100%; height: auto; }
pre { background: var(--surface); border: 1px solid var(--line); border-radius: 6px; padding: 12px 14px; overflow-x: auto; }
pre code { background: none; padding: 0; }
/* 표: 좁은 화면에서는 표만 가로로 스크롤 */
table {
  display: block; width: fit-content; max-width: 100%; overflow-x: auto; border-collapse: collapse; margin: 1em 0;
  background: var(--surface); border: 1px solid var(--line); border-radius: 6px; font-size: 0.93em;
}
th, td { padding: 7px 12px; border-bottom: 1px solid var(--line); text-align: left; vertical-align: top; }
th { background: var(--surface-2); font-weight: 600; white-space: nowrap; }
tbody tr:last-child td { border-bottom: 0; }
td { font-variant-numeric: tabular-nums; }
td:first-child { min-width: 5.5em; }
/* 수식 */
.katex { font-size: 1.08em; }
span.math.display {
  display: block; margin: 0.9em 0; padding: 12px 16px; background: var(--surface);
  border: 1px solid var(--line); border-left: 3px solid var(--accent); border-radius: 6px;
  overflow-x: auto; overflow-y: hidden;
}
span.math.display .katex-display { margin: 0; }
.src-note { color: var(--ink-3); font-size: 0.85em; margin-bottom: 2em; }
</style>
EOF

pandoc "$src" -f gfm-strikeout -t html5 -s \
  --katex=https://cdn.jsdelivr.net/npm/katex@0.16.9/dist/ \
  -M document-css=false --metadata pagetitle="$title" -H "$header" -o "$out"

# 본문을 <main>으로 감싸고, 원본 md 위치를 적는다.
python3 - "$out" "$(basename "$src")" <<'PY'
import re, sys
path, src = sys.argv[1], sys.argv[2]
html = open(path, encoding="utf-8").read()
html = re.sub(r"<body>\s*", f'<body>\n<main>\n<p class="src-note">원본: {src} (이 html은 scripts/tools/md_to_html.sh로 만든 것)</p>\n', html, count=1)
html = html.replace("</body>", "</main>\n</body>", 1)
html = html.replace('<html xmlns="http://www.w3.org/1999/xhtml" lang="" xml:lang="">', '<html lang="ko">', 1)
open(path, "w", encoding="utf-8").write(html)
PY
echo "$out"
