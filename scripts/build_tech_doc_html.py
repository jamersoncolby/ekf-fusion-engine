#!/usr/bin/env python3
"""Build docs/technical_document.html from TECHNICALDOCUMENT.md.

The output is ONE self-contained HTML file (works offline):
  - Markdown converted with python-markdown (tables, fenced code, table of contents)
  - Diagrams from docs/media/diagrams/*.svg (pre-rendered from docs/diagrams/*.mmd by
    scripts/render_diagrams.sh) inlined next to the sections they illustrate
  - Images embedded as base64; repo-relative links rewritten for the docs/ folder

Usage (from the repo root, on the Mac):
  scripts/render_diagrams.sh            # only after editing a .mmd file
  python3 scripts/build_tech_doc_html.py

Needs: python3 with the `markdown` package (`pip install markdown`).
"""
import base64
import datetime
import html
import pathlib
import re

import markdown

ROOT = pathlib.Path(__file__).resolve().parent.parent
MD_PATH = ROOT / "TECHNICALDOCUMENT.md"
SVG_DIR = ROOT / "docs" / "media" / "diagrams"
OUT_PATH = ROOT / "docs" / "technical_document.html"

# Where each diagram goes: (heading text prefix, diagram file stem, caption).
# The figure is inserted directly below the matching heading.
PLACEMENTS = [
    ("2. System overview", "01_context",
     "System context: where the data, code, tools and later phases live."),
    ("4.1 Reference frames", "03_frames_time",
     "Time representation through the pipeline, and the two reference frames."),
    ("5.1 Public API", "04_api_classes",
     "ekf_core public interface: the estimator, its measurement types, Status codes, helpers and PoseHistory."),
    ("5.4 Guard order", "09_event_timeline",
     "Event timing rules: IMU before vision on equal timestamps; late data is rejected without "
     "touching the state."),
    ("6.1 Why an", "05_eskf_concept",
     "Error-state Kalman filter concept: nominal state integrated from the IMU, error state "
     "estimated and injected back."),
    ("6.2 Process model", "06_predict_flow", "Predict(): guards, propagation, covariance, commit."),
    ("6.3 Measurement model", "07_update_flow",
     "UpdateVision(): guards, innovation, LDLT gain, injection, Joseph update."),
    ("7.2 Internal pipeline", "08_replay_pipeline",
     "ekf_cli logical flow from arguments to summary."),
    ("8. Data interfaces", "10_data_interfaces",
     "Data interfaces end to end: EuRoC files, app structs, filter inputs, outputs."),
    ("9.1 Targets", "11_cmake_targets", "CMake targets and how they link."),
    ("10.1 Dockerfile stages", "12_docker_devcontainer",
     "Docker stages and the Dev Container's bind mounts."),
    ("11. Continuous integration", "13_ci_jobs", "CI jobs triggered on every push."),
    ("17. Status and next steps", "14_phase1_status", "Phase 1 completion and what comes next."),
]
# The ```mermaid block inside the Markdown is replaced by this pre-rendered diagram.
MERMAID_BLOCK_DIAGRAM = ("02_components",
                         "Component flow: inputs, the apps layer, the core, and outputs.")

FONT_STYLE_RE = re.compile(r"<style>(?:(?!</style>).)*@font-face(?:(?!</style>).)*</style>", re.S)


LIST_RE = re.compile(r"^( *)([-*+]|\d+\.) ")


def normalize_markdown(text: str) -> str:
    """Bridge GitHub-flavoured Markdown habits to python-markdown's stricter rules:
    a blank line before tables and lists, and 4-space (not 2-space) nested list indents."""
    out, in_code, prev = [], False, ""
    for line in text.split("\n"):
        if line.startswith("```"):
            in_code = not in_code
            out.append(line)
            prev = line
            continue
        if not in_code:
            m = LIST_RE.match(line)
            if m:
                line = " " * (len(m.group(1)) * 2) + line[len(m.group(1)):]
            prev_is_block = (prev.strip() == "" or prev.lstrip().startswith("|")
                             or LIST_RE.match(prev) or prev.startswith(" "))
            if line.startswith("|") and not prev.lstrip().startswith("|") and prev.strip():
                out.append("")
            elif m and not prev_is_block and not m.group(1):
                out.append("")
        out.append(line)
        prev = line
    return "\n".join(out)


def load_svg(stem: str, shared_fonts: list) -> str:
    svg = (SVG_DIR / f"{stem}.svg").read_text(encoding="utf-8")
    svg = re.sub(r"<\?xml[^>]*\?>", "", svg)
    # Every mermaid SVG embeds the same ~170 KB font; keep one copy for the whole page.
    fonts = FONT_STYLE_RE.findall(svg)
    if fonts and not shared_fonts:
        shared_fonts.append(fonts[0])
    return FONT_STYLE_RE.sub("", svg)


def figure(stem: str, caption: str, number: int, shared_fonts: list) -> str:
    return (f'<figure class="diagram" id="fig-{stem}">'
            f'<div class="diagram-body">{load_svg(stem, shared_fonts)}</div>'
            f"<figcaption><strong>Figure {number}.</strong> {html.escape(caption)}"
            f' <span class="src">source: docs/diagrams/{stem}.mmd</span></figcaption></figure>')


def rewrite_links(body: str) -> str:
    """Links in the Markdown are relative to the repo root; the HTML lives in docs/."""
    def fix(match):
        attr, url = match.group(1), match.group(2)
        if url.startswith(("#", "http://", "https://", "mailto:", "data:")):
            return match.group(0)
        if url.startswith("docs/"):
            url = url[len("docs/"):]
        else:
            url = "../" + url
        return f'{attr}="{url}"'
    return re.sub(r'(href|src)="([^"]+)"', fix, body)


def embed_images(body: str) -> str:
    def embed(match):
        rel = match.group(1)
        path = ROOT / rel
        if not path.exists():
            return match.group(0)
        data = base64.b64encode(path.read_bytes()).decode("ascii")
        mime = "image/png" if path.suffix.lower() == ".png" else "image/svg+xml"
        return f'src="data:{mime};base64,{data}"'
    return re.sub(r'src="(docs/[^"]+\.(?:png|svg))"', embed, body)


def main() -> None:
    text = MD_PATH.read_text(encoding="utf-8")
    text = re.sub(r"```mermaid\n.*?```", "@@MERMAID_BLOCK@@", text, count=1, flags=re.S)
    text = normalize_markdown(text)

    md = markdown.Markdown(extensions=["tables", "fenced_code", "toc", "sane_lists"],
                          extension_configs={"toc": {"toc_depth": "2-3"}})
    body = md.convert(text)
    body = embed_images(body)
    body = rewrite_links(body)

    shared_fonts: list = []
    fig_no = 0
    # Insert figures in document order so they are numbered top to bottom.
    inserts = []
    for prefix, stem, caption in PLACEMENTS:
        m = re.search(r"(<h[2-4][^>]*>)" + re.escape(html.escape(prefix, quote=False)) +
                      r".*?</h[2-4]>", body)
        if not m:
            raise SystemExit(f"Heading not found for diagram {stem}: {prefix!r}")
        inserts.append((m.end(), stem, caption))
    block_pos = body.find("@@MERMAID_BLOCK@@")
    inserts.append((block_pos, "@@BLOCK@@", MERMAID_BLOCK_DIAGRAM[1]))
    inserts.sort()

    pieces, last = [], 0
    for pos, stem, caption in inserts:
        pieces.append(body[last:pos])
        fig_no += 1
        if stem == "@@BLOCK@@":
            pieces.append(figure(MERMAID_BLOCK_DIAGRAM[0], caption, fig_no, shared_fonts))
            last = pos + len("@@MERMAID_BLOCK@@")
        else:
            pieces.append(figure(stem, caption, fig_no, shared_fonts))
            last = pos
    pieces.append(body[last:])
    body = "".join(pieces)
    body = re.sub(r"<p>\s*(<figure)", r"\1", body)
    body = re.sub(r"(</figure>)\s*</p>", r"\1", body)

    generated = datetime.datetime.now().strftime("%Y-%m-%d %H:%M")
    page = TEMPLATE.format(toc=md.toc, body=body, fonts="".join(shared_fonts), generated=generated,
                           figures=fig_no)
    OUT_PATH.write_text(page, encoding="utf-8")
    print(f"Wrote {OUT_PATH.relative_to(ROOT)} ({len(page) / 1024:.0f} KB, {fig_no} figures)")


TEMPLATE = """<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>ekf-fusion-engine: Technical Document</title>
{fonts}
<style>
  :root {{
    --ink: #1f2933; --muted: #52606d; --line: #e4e7eb; --bg: #ffffff; --panel: #f7f9fb;
    --accent: #1d4ed8; --code-bg: #f3f4f6;
  }}
  * {{ box-sizing: border-box; }}
  body {{ margin: 0; color: var(--ink); background: var(--bg);
         font: 16px/1.6 -apple-system, BlinkMacSystemFont, "Segoe UI", Roboto, Helvetica, Arial,
         sans-serif; }}
  .layout {{ display: grid; grid-template-columns: 300px minmax(0, 1fr); min-height: 100vh; }}
  nav {{ position: sticky; top: 0; height: 100vh; overflow-y: auto; padding: 24px 20px;
        background: var(--panel); border-right: 1px solid var(--line); font-size: 14px; }}
  nav .brand {{ font-weight: 700; font-size: 15px; margin-bottom: 4px; }}
  nav .meta {{ color: var(--muted); font-size: 12px; margin-bottom: 16px; }}
  nav ul {{ list-style: none; padding-left: 0; margin: 0; }}
  nav ul ul {{ padding-left: 14px; }}
  nav li {{ margin: 2px 0; }}
  nav a {{ color: var(--ink); text-decoration: none; display: block; padding: 2px 6px;
          border-radius: 4px; }}
  nav a:hover {{ background: #e8eef9; color: var(--accent); }}
  main {{ padding: 40px 56px 96px; max-width: 1180px; }}
  h1 {{ font-size: 32px; margin: 0 0 8px; }}
  h2 {{ font-size: 24px; margin-top: 56px; padding-top: 12px; border-top: 1px solid var(--line); }}
  h3 {{ font-size: 19px; margin-top: 32px; }}
  h4 {{ font-size: 16px; margin-top: 24px; }}
  a {{ color: var(--accent); }}
  code {{ font: 13.5px/1.5 ui-monospace, SFMono-Regular, Menlo, Consolas, monospace;
         background: var(--code-bg); padding: 1px 5px; border-radius: 4px; }}
  pre {{ background: #0f172a; color: #e2e8f0; padding: 14px 18px; border-radius: 8px;
        overflow-x: auto; }}
  pre code {{ background: none; color: inherit; padding: 0; }}
  table {{ border-collapse: collapse; width: 100%; margin: 16px 0; font-size: 14px;
          display: block; overflow-x: auto; }}
  th, td {{ border: 1px solid var(--line); padding: 7px 10px; text-align: left;
           vertical-align: top; }}
  th {{ background: var(--panel); }}
  tr:nth-child(even) td {{ background: #fbfcfd; }}
  img {{ max-width: 100%; border: 1px solid var(--line); border-radius: 8px; }}
  figure.diagram {{ margin: 20px 0 28px; padding: 16px; border: 1px solid var(--line);
                   border-radius: 10px; background: #fff; }}
  .diagram-body {{ overflow-x: auto; text-align: center; }}
  .diagram-body svg {{ max-width: 100%; height: auto; }}
  figcaption {{ margin-top: 10px; font-size: 14px; color: var(--muted); }}
  figcaption .src {{ display: block; font-size: 12px; opacity: .8; }}
  figure.diagram {{ cursor: zoom-in; }}
  figure.diagram.zoomed {{ position: fixed; inset: 16px; z-index: 50; margin: 0; overflow: auto;
                          cursor: zoom-out; box-shadow: 0 10px 40px rgba(0,0,0,.35); }}
  figure.diagram.zoomed .diagram-body svg {{ max-width: none !important; width: auto;
                                             min-width: 100%; height: auto; }}
  hr {{ display: none; }}  /* h2 already draws a divider */
  .banner {{ background: #eef4ff; border: 1px solid #c7d7fe; border-radius: 8px;
            padding: 10px 14px; font-size: 14px; color: #1e3a8a; margin: 12px 0 24px; }}
  @media (max-width: 900px) {{
    .layout {{ grid-template-columns: 1fr; }}
    nav {{ position: static; height: auto; }}
    main {{ padding: 24px 18px; }}
  }}
  @media print {{
    nav {{ display: none; }} .layout {{ display: block; }}
    h2 {{ break-before: page; }} figure.diagram {{ break-inside: avoid; }}
  }}
</style>
</head>
<body>
<div class="layout">
  <nav>
    <div class="brand">ekf-fusion-engine</div>
    <div class="meta">Technical Document · {figures} figures<br>generated {generated}</div>
    {toc}
  </nav>
  <main>
    <div class="banner">Generated from <code>TECHNICALDOCUMENT.md</code> by
      <code>scripts/build_tech_doc_html.py</code>. Edit the Markdown or
      <code>docs/diagrams/*.mmd</code>, then rebuild. Don't edit this HTML by hand. Click any diagram to enlarge it.</div>
    {body}
  </main>
</div>
<script>
  // Click a diagram to view it full-screen; click again (or press Esc) to close.
  document.querySelectorAll('figure.diagram').forEach(function (f) {{
    f.addEventListener('click', function () {{ f.classList.toggle('zoomed'); }});
  }});
  document.addEventListener('keydown', function (e) {{
    if (e.key === 'Escape') document.querySelectorAll('figure.zoomed')
      .forEach(function (f) {{ f.classList.remove('zoomed'); }});
  }});
</script>
</body>
</html>
"""

if __name__ == "__main__":
    main()
