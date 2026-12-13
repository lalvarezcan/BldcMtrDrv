#!/usr/bin/env python3
"""
Reusable Architecture Diagram Renderer & Obstacle-Avoiding Curved Edge Router.

Renders Mermaid (.mmd) files in Docs/Arch/ into:
  - Interactive HTML viewers (pan/zoom, semantic connector legend, hover/click path tracer)
  - High-DPI PNG images (with header and connector symbology legend)

Uses local Tools/ArchRender/mermaid.min.js and Tools/ArchRender/edge_router.js
inside headless Microsoft Edge / Chromium — zero network calls required.
"""

import argparse
import html
import json
import re
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

TOOL_DIR = Path(__file__).resolve().parent
REPO_ROOT = TOOL_DIR.parent.parent
DOCS_DIR = REPO_ROOT / "Docs" / "Arch"
MERMAID_JS = TOOL_DIR / "mermaid.min.js"
ROUTER_JS = TOOL_DIR / "edge_router.js"

DIAGRAMS = [
    {
        "stem": "static_architecture",
        "title": "Static Architecture — BldcMtrDrv (Sensorless 6-PWM/3-PWM + Q15 + Studio SIL)",
        "subtitle": "Below-RTE Complex Driver (CplxDrv/BldcMtrDrv), DIL, Host SIL Studio, Pluggable GateDrv, BSPs & Multi-MCU Ports",
        "mmd": DOCS_DIR / "static_architecture.mmd",
        "theme": "default",
    },
    {
        "stem": "dynamic_architecture",
        "title": "Dynamic Architecture — BldcMtrDrv (Sensorless 6-PWM/3-PWM + Q15 + SIL)",
        "subtitle": "Full TLE9563 init, States 0..5 + FAULT, IPD/Align, 3-pin FWD/REV sequence check & resync, capped 300 us blanking, Q15 countdown, coast-stop (40 ms ZC), & stall <2%",
        "mmd": DOCS_DIR / "dynamic_architecture.mmd",
        "theme": "default",
    },
    {
        "stem": "portability_map",
        "title": "Portability & Migration Map — BldcMtrDrv (Color-Coded Hardware Coupling)",
        "subtitle": "Exact folders and files to copy as-is (Green), tune (Amber), swap for SBC (Blue), rewrite for target MCU/PCB (Red), or keep for host SIL Studio/CI (Slate)",
        "mmd": DOCS_DIR / "portability_map.mmd",
        "theme": "default",
    },
]


def find_browser() -> Path:
    """Locate a headless Chromium-based browser (Edge or Chrome)."""
    candidates = [
        Path(r"C:\Program Files (x86)\Microsoft\Edge\Application\msedge.exe"),
        Path(r"C:\Program Files\Microsoft\Edge\Application\msedge.exe"),
        Path(r"C:\Program Files\Google\Chrome\Application\chrome.exe"),
        Path(r"C:\Program Files (x86)\Google\Chrome\Application\chrome.exe"),
    ]
    for p in candidates:
        if p.exists():
            return p
    for name in ("msedge", "chromium", "chromium-browser", "google-chrome"):
        found = shutil.which(name)
        if found:
            return Path(found)
    raise RuntimeError("No headless Chromium/Edge browser found on this system.")


def file_url(path: Path) -> str:
    return path.resolve().as_uri()


def render_svg_via_browser(
    browser: Path,
    tmp_dir: Path,
    stem: str,
    mmd_code: str,
    theme: str,
    enable_router: bool,
    router_opts: dict,
):
    """Render Mermaid code to SVG and apply obstacle-avoiding curved edge routing."""
    render_html = tmp_dir / f"_render_{stem}.html"
    mmd_json = json.dumps(mmd_code)
    opts_json = json.dumps(router_opts)
    mermaid_uri = file_url(MERMAID_JS)
    router_uri = file_url(ROUTER_JS)

    page = f"""<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="UTF-8">
<style>
  body {{ margin: 0; padding: 0; background: #ffffff; font-family: "Segoe UI", Arial, sans-serif; }}
  #container {{ display: inline-block; }}
</style>
<script src="{mermaid_uri}"></script>
<script src="{router_uri}"></script>
</head>
<body>
<div id="container"></div>
<pre id="meta"></pre>
<script>
(async () => {{
  try {{
    mermaid.initialize({{
      startOnLoad: false,
      theme: {json.dumps(theme)},
      securityLevel: "loose",
      flowchart: {{
        useMaxWidth: false,
        htmlLabels: true,
        curve: "basis",
        nodeSpacing: 40,
        rankSpacing: 74,
        padding: 20
      }},
      sequence: {{
        useMaxWidth: false,
        actorMargin: 55,
        boxMargin: 12,
        boxTextMargin: 8,
        noteMargin: 12,
        messageMargin: 38,
        mirrorActors: true,
        wrap: true,
        width: 235
      }},
      themeVariables: {{
        fontFamily: "Segoe UI, Roboto, Arial, sans-serif",
        fontSize: "14px"
      }}
    }});
    const code = {mmd_json};
    const {{ svg }} = await mermaid.render("diag_" + {json.dumps(stem)}, code);
    const container = document.getElementById("container");
    container.innerHTML = svg;
    const svgEl = container.querySelector("svg");

    let routeReport = {{ skipped: true, reason: "disabled" }};
    if ({json.dumps(enable_router)} && window.BldcArchRouter) {{
      routeReport = window.BldcArchRouter.routeFlowchartSvg(svgEl, {opts_json});
    }}

    const rect = svgEl.getBoundingClientRect();
    const vb = svgEl.getAttribute("viewBox");
    let w = Math.ceil(rect.width);
    let h = Math.ceil(rect.height);
    if (vb) {{
      const parts = vb.trim().split(/\\s+/).map(Number);
      if (parts.length === 4 && parts[2] > 0 && parts[3] > 0) {{
        w = Math.ceil(Math.max(w, parts[2]));
        h = Math.ceil(Math.max(h, parts[3]));
      }}
    }}
    document.getElementById("meta").textContent = JSON.stringify({{
      ok: true, width: w, height: h, viewBox: vb, route: routeReport
    }});
  }} catch (err) {{
    document.getElementById("meta").textContent = JSON.stringify({{
      ok: false, error: String(err && err.stack ? err.stack : err)
    }});
  }}
}})();
</script>
</body>
</html>
"""
    render_html.write_text(page, encoding="utf-8")

    user_data = tmp_dir / f"_profile_{stem}"
    user_data.mkdir(parents=True, exist_ok=True)

    cmd = [
        str(browser),
        "--headless=new",
        "--no-sandbox",
        "--disable-gpu",
        "--disable-extensions",
        "--no-first-run",
        "--no-default-browser-check",
        f"--user-data-dir={user_data}",
        "--virtual-time-budget=12000",
        "--dump-dom",
        file_url(render_html),
    ]
    res = subprocess.run(cmd, capture_output=True, text=True, encoding="utf-8", errors="replace", timeout=60)
    if res.returncode != 0:
        raise RuntimeError(f"Browser dump-dom failed ({res.returncode}): {res.stderr}")

    dom = res.stdout
    meta_match = re.search(r'<pre id="meta">(.*?)</pre>', dom, re.DOTALL)
    if not meta_match:
        raise RuntimeError(f"Could not find meta tag in DOM for {stem}. DOM={dom[:400]!r} Stderr={res.stderr[:400]!r}")

    meta = json.loads(html.unescape(meta_match.group(1)))
    if not meta.get("ok"):
        raise RuntimeError(f"Mermaid render error for {stem}: {meta.get('error')}")

    svg_match = re.search(r'<div id="container">\s*(<svg.*?</svg>)\s*</div>', dom, re.DOTALL)
    if not svg_match:
        raise RuntimeError(f"Could not extract SVG for {stem}")

    return svg_match.group(1), int(meta["width"]), int(meta["height"]), meta.get("route", {})


def write_interactive_html(out_path: Path, title: str, subtitle: str, svg_markup: str, mmd_code: str, stem: str):
    escaped_mmd = html.escape(mmd_code)
    doc = f"""<!DOCTYPE html>
<html lang="en">
<head>
  <meta charset="UTF-8">
  <meta name="viewport" content="width=device-width, initial-scale=1.0">
  <title>{html.escape(title)}</title>
  <style>
    :root {{
      --bg: #f8fafc;
      --surface: #ffffff;
      --border: #e2e8f0;
      --text: #0f172a;
      --muted: #475569;
      --accent: #0284c7;
      --accent-hover: #0369a1;
    }}
    * {{ box-sizing: border-box; }}
    html, body {{
      margin: 0;
      padding: 0;
      height: 100%;
      background: var(--bg);
      color: var(--text);
      font-family: "Segoe UI", system-ui, -apple-system, sans-serif;
      display: flex;
      flex-direction: column;
      overflow: hidden;
    }}
    header {{
      background: var(--surface);
      border-bottom: 1px solid var(--border);
      padding: 12px 20px;
      display: flex;
      align-items: center;
      justify-content: space-between;
      gap: 16px;
      flex-wrap: wrap;
      z-index: 10;
    }}
    .title-group h1 {{
      margin: 0;
      font-size: 18px;
      font-weight: 700;
      letter-spacing: -0.01em;
    }}
    .title-group p {{
      margin: 2px 0 0;
      font-size: 12.5px;
      color: var(--muted);
    }}
    .toolbar {{
      display: flex;
      align-items: center;
      gap: 8px;
      flex-wrap: wrap;
    }}
    button {{
      appearance: none;
      border: 1px solid var(--border);
      background: var(--surface);
      color: var(--text);
      padding: 6px 11px;
      border-radius: 6px;
      font-size: 12.5px;
      font-weight: 600;
      cursor: pointer;
      transition: background 0.15s, border-color 0.15s;
    }}
    button:hover {{
      background: #f1f5f9;
      border-color: #cbd5e1;
    }}
    button.primary {{
      background: var(--accent);
      border-color: var(--accent);
      color: #ffffff;
    }}
    button.primary:hover {{
      background: var(--accent-hover);
    }}
    .zoom-badge {{
      font-size: 12px;
      font-weight: 600;
      color: var(--muted);
      min-width: 46px;
      text-align: center;
    }}
    #viewport {{
      flex: 1;
      position: relative;
      overflow: hidden;
      cursor: grab;
      background-image: radial-gradient(#cbd5e1 1px, transparent 1px);
      background-size: 22px 22px;
      background-color: #f8fafc;
    }}
    #viewport.dragging {{ cursor: grabbing; }}
    #stage {{
      position: absolute;
      top: 0;
      left: 0;
      transform-origin: 0 0;
      background: #ffffff;
      border: 1px solid var(--border);
      border-radius: 10px;
      box-shadow: 0 8px 28px rgba(15, 23, 42, 0.08);
      padding: 24px;
    }}
    #stage svg {{
      display: block;
      max-width: none !important;
    }}
    .legend-bar {{
      background: #f8fafc;
      border-bottom: 1px solid var(--border);
      padding: 7px 20px;
      display: flex;
      align-items: center;
      gap: 8px;
      flex-wrap: wrap;
      font-size: 11.5px;
      z-index: 9;
    }}
    .legend-title {{
      font-weight: 700;
      color: var(--muted);
      text-transform: uppercase;
      letter-spacing: 0.04em;
      margin-right: 4px;
    }}
    .legend-item {{
      display: inline-flex;
      align-items: center;
      gap: 6px;
      padding: 3px 9px;
      border-radius: 999px;
      border: 1px solid var(--border);
      background: #ffffff;
      color: var(--text);
      font-weight: 600;
      cursor: pointer;
      transition: background 0.15s, border-color 0.15s, transform 0.1s;
    }}
    .legend-item:hover {{
      background: #f1f5f9;
      border-color: #94a3b8;
    }}
    .legend-item.active {{
      background: #0f172a;
      border-color: #0f172a;
      color: #ffffff;
    }}
    .legend-swatch {{
      width: 24px;
      height: 0;
      display: inline-block;
      border-top: 2.5px solid #334155;
    }}
    .legend-hint {{
      margin-left: auto;
      color: var(--muted);
      font-size: 11px;
    }}
    #stage svg .flowchart-link {{
      stroke-linejoin: round;
      stroke-linecap: round;
      transition: opacity 0.14s ease, stroke-width 0.14s ease, filter 0.14s ease;
    }}
    #stage svg .edge-hit-target {{
      fill: none;
      stroke: transparent;
      stroke-width: 16px;
      cursor: pointer;
      pointer-events: stroke;
    }}
    #stage svg.trace-active .flowchart-link {{
      opacity: 0.11 !important;
    }}
    #stage svg.trace-active .edgeLabel {{
      opacity: 0.15 !important;
      transition: opacity 0.14s ease;
    }}
    #stage svg.trace-active .node {{
      opacity: 0.42;
      transition: opacity 0.14s ease, filter 0.14s ease;
    }}
    #stage svg .flowchart-link.is-hl {{
      opacity: 1 !important;
      stroke-width: 4.8px !important;
      filter: drop-shadow(0 0 5px rgba(14, 165, 233, 0.85));
    }}
    #stage svg .edgeLabel.is-hl {{
      opacity: 1 !important;
      font-weight: 700;
    }}
    #stage svg .node.is-hl {{
      opacity: 1 !important;
      filter: drop-shadow(0 0 8px rgba(2, 132, 199, 0.65));
    }}
    #stage svg .node {{
      cursor: pointer;
    }}
    #traceToast {{
      display: none;
      position: fixed;
      left: 16px;
      bottom: 16px;
      background: rgba(15, 23, 42, 0.94);
      color: #f8fafc;
      padding: 8px 14px;
      border-radius: 999px;
      font-size: 12.5px;
      font-weight: 600;
      box-shadow: 0 10px 26px rgba(15, 23, 42, 0.28);
      z-index: 25;
      align-items: center;
      gap: 10px;
      max-width: calc(100vw - 32px);
    }}
    #traceToast.show {{ display: inline-flex; }}
    .trace-dot {{
      width: 10px;
      height: 10px;
      border-radius: 50%;
      flex-shrink: 0;
    }}
    .trace-pin {{
      font-size: 10.5px;
      background: #0284c7;
      color: #ffffff;
      padding: 2px 7px;
      border-radius: 999px;
      text-transform: uppercase;
      letter-spacing: 0.04em;
    }}
    #sourceDrawer {{
      display: none;
      position: fixed;
      right: 16px;
      bottom: 16px;
      width: min(640px, calc(100vw - 32px));
      max-height: 60vh;
      background: #0f172a;
      color: #e2e8f0;
      border-radius: 10px;
      box-shadow: 0 16px 40px rgba(0, 0, 0, 0.35);
      z-index: 30;
      flex-direction: column;
      overflow: hidden;
    }}
    #sourceDrawer.open {{ display: flex; }}
    .drawer-head {{
      display: flex;
      justify-content: space-between;
      align-items: center;
      padding: 10px 14px;
      background: #1e293b;
      font-size: 12.5px;
      font-weight: 600;
    }}
    .drawer-head button {{
      background: #334155;
      border-color: #475569;
      color: #f8fafc;
      padding: 4px 9px;
      font-size: 11.5px;
    }}
    #sourceCode {{
      margin: 0;
      padding: 14px;
      overflow: auto;
      font-family: Consolas, "Cascadia Code", monospace;
      font-size: 12px;
      line-height: 1.45;
      white-space: pre;
    }}
  </style>
</head>
<body>
  <header>
    <div class="title-group">
      <h1>{html.escape(title)}</h1>
      <p>{html.escape(subtitle)}</p>
    </div>
    <div class="toolbar">
      <button id="btnZoomOut" title="Zoom out">−</button>
      <span class="zoom-badge" id="zoomLabel">100%</span>
      <button id="btnZoomIn" title="Zoom in">+</button>
      <button id="btnFit" title="Fit to screen">Fit</button>
      <button id="btnReset" title="Actual size 100%">100%</button>
      <button id="btnSource">View Mermaid (.mmd)</button>
      <button id="btnDownloadSvg" class="primary">Download SVG</button>
    </div>
  </header>

  <div class="legend-bar" id="legendBar">
    <span class="legend-title">Connectors:</span>
    <button class="legend-item" data-cat="call"><span class="legend-swatch" style="border-top:2.5px solid #059669"></span>Runtime / Core Call</button>
    <button class="legend-item" data-cat="hal"><span class="legend-swatch" style="border-top:2.5px solid #7c3aed"></span>HAL Contract</button>
    <button class="legend-item" data-cat="cfg"><span class="legend-swatch" style="border-top:2.5px dashed #d97706"></span>Compile-Time Config</button>
    <button class="legend-item" data-cat="impl"><span class="legend-swatch" style="border-top:2.5px dashed #2563eb"></span>Implements / BSP Init</button>
    <button class="legend-item" data-cat="bsp"><span class="legend-swatch" style="border-top:2.5px solid #ca8a04"></span>Board Wiring</button>
    <button class="legend-item" data-cat="mcu"><span class="legend-swatch" style="border-top:2.5px solid #e11d48"></span>MCU Registers</button>
    <button class="legend-item" data-cat="hw"><span class="legend-swatch" style="border-top:3.5px solid #0f172a"></span>Physical HW Bus</button>
    <span class="legend-hint">Hover any curve or module to trace · Click to pin · Esc to clear</span>
  </div>

  <main id="viewport">
    <div id="stage">
      {svg_markup}
    </div>
  </main>

  <div id="traceToast">
    <span class="trace-dot" id="traceDot"></span>
    <span id="traceText"></span>
    <span class="trace-pin" id="tracePin" style="display:none">Pinned · Click canvas or Esc</span>
  </div>

  <aside id="sourceDrawer">
    <div class="drawer-head">
      <span>Mermaid Source — {html.escape(stem)}.mmd</span>
      <div style="display:flex;gap:6px;">
        <button id="btnCopy">Copy</button>
        <button id="btnCloseDrawer">Close</button>
      </div>
    </div>
    <pre id="sourceCode">{escaped_mmd}</pre>
  </aside>

  <script>
    const viewport = document.getElementById("viewport");
    const stage = document.getElementById("stage");
    const zoomLabel = document.getElementById("zoomLabel");
    let scale = 1, tx = 24, ty = 24, dragging = false, startX = 0, startY = 0;

    function applyTransform() {{
      stage.style.transform = `translate(${{tx}}px, ${{ty}}px) scale(${{scale}})`;
      zoomLabel.textContent = `${{Math.round(scale * 100)}}%`;
    }}

    function fitToScreen() {{
      const vw = viewport.clientWidth - 48;
      const vh = viewport.clientHeight - 48;
      const sw = stage.offsetWidth;
      const sh = stage.offsetHeight;
      if (sw > 0 && sh > 0) {{
        scale = Math.min(vw / sw, vh / sh, 1.0);
        scale = Math.max(scale, 0.15);
        tx = Math.max(24, (viewport.clientWidth - sw * scale) / 2);
        ty = Math.max(24, (viewport.clientHeight - sh * scale) / 2);
        applyTransform();
      }}
    }}

    function zoomAt(factor, cx, cy) {{
      const newScale = Math.min(Math.max(scale * factor, 0.15), 4.0);
      const ratio = newScale / scale;
      tx = cx - (cx - tx) * ratio;
      ty = cy - (cy - ty) * ratio;
      scale = newScale;
      applyTransform();
    }}

    document.getElementById("btnZoomIn").onclick = () => zoomAt(1.2, viewport.clientWidth / 2, viewport.clientHeight / 2);
    document.getElementById("btnZoomOut").onclick = () => zoomAt(1 / 1.2, viewport.clientWidth / 2, viewport.clientHeight / 2);
    document.getElementById("btnFit").onclick = fitToScreen;
    document.getElementById("btnReset").onclick = () => {{ scale = 1; tx = 24; ty = 24; applyTransform(); }};

    viewport.addEventListener("wheel", (e) => {{
      e.preventDefault();
      const rect = viewport.getBoundingClientRect();
      zoomAt(e.deltaY < 0 ? 1.12 : 1 / 1.12, e.clientX - rect.left, e.clientY - rect.top);
    }}, {{ passive: false }});

    viewport.addEventListener("mousedown", (e) => {{
      dragging = true;
      viewport.classList.add("dragging");
      startX = e.clientX - tx;
      startY = e.clientY - ty;
    }});
    window.addEventListener("mousemove", (e) => {{
      if (!dragging) return;
      tx = e.clientX - startX;
      ty = e.clientY - startY;
      applyTransform();
    }});
    window.addEventListener("mouseup", () => {{
      dragging = false;
      viewport.classList.remove("dragging");
    }});

    const drawer = document.getElementById("sourceDrawer");
    document.getElementById("btnSource").onclick = () => drawer.classList.toggle("open");
    document.getElementById("btnCloseDrawer").onclick = () => drawer.classList.remove("open");
    document.getElementById("btnCopy").onclick = async () => {{
      await navigator.clipboard.writeText(document.getElementById("sourceCode").textContent);
      const btn = document.getElementById("btnCopy");
      btn.textContent = "Copied!";
      setTimeout(() => btn.textContent = "Copy", 1500);
    }};

    document.getElementById("btnDownloadSvg").onclick = () => {{
      const svgEl = stage.querySelector("svg");
      const blob = new Blob([svgEl.outerHTML], {{ type: "image/svg+xml;charset=utf-8" }});
      const a = document.createElement("a");
      a.href = URL.createObjectURL(blob);
      a.download = "{html.escape(stem)}.svg";
      a.click();
      URL.revokeObjectURL(a.href);
    }};

    window.addEventListener("load", fitToScreen);
    window.addEventListener("resize", fitToScreen);

    /* =====================================================================
     * Interactive Connector & Module Path Tracer (Hover + Click-to-Pin)
     * ===================================================================== */
    (function initInteractiveTracing() {{
      const svg = stage.querySelector("svg");
      const legendBar = document.getElementById("legendBar");
      const toast = document.getElementById("traceToast");
      const traceDot = document.getElementById("traceDot");
      const traceText = document.getElementById("traceText");
      const tracePin = document.getElementById("tracePin");
      if (!svg) return;

      const edgePaths = Array.from(svg.querySelectorAll("path.flowchart-link"));
      if (edgePaths.length === 0) {{
        if (legendBar) legendBar.style.display = "none";
        return;
      }}

      const edgeLabels = Array.from(svg.querySelectorAll("g.edgeLabel"));
      const nodes = Array.from(svg.querySelectorAll("g.node"));
      const SVG_NS = "http://www.w3.org/2000/svg";

      const CAT_BY_COLOR = {{
        "rgb(5, 150, 105)":  {{ key: "call", name: "Runtime / Core Call", color: "#059669" }},
        "rgb(124, 58, 237)": {{ key: "hal",  name: "HAL Contract",        color: "#7c3aed" }},
        "rgb(217, 119, 6)":  {{ key: "cfg",  name: "Compile-Time Config", color: "#d97706" }},
        "rgb(37, 99, 235)":  {{ key: "impl", name: "Implements / BSP",    color: "#2563eb" }},
        "rgb(202, 138, 4)":  {{ key: "bsp",  name: "Board Wiring",        color: "#ca8a04" }},
        "rgb(225, 29, 72)":  {{ key: "mcu",  name: "MCU Registers",       color: "#e11d48" }},
        "rgb(15, 23, 42)":   {{ key: "hw",   name: "Physical HW Bus",     color: "#0f172a" }},
        "rgb(2, 132, 199)":  {{ key: "impl", name: "SIL Harness",         color: "#0284c7" }}
      }};

      const nodeMap = new Map();
      nodes.forEach((n) => {{
        const m = (n.id || "").match(/flowchart-([A-Za-z0-9_]+)-/);
        if (m) {{
          const titleEl = n.querySelector("b") || n.querySelector(".nodeLabel");
          const label = titleEl ? titleEl.textContent.trim().slice(0, 48) : m[1];
          nodeMap.set(m[1], {{ el: n, id: m[1], label }});
        }}
      }});
      const entityIds = new Set(nodeMap.keys());
      const svgPrefix = svg.id ? svg.id + "-" : "";
      svg.querySelectorAll("g.cluster").forEach((c) => {{
        const rawCid = c.id || "";
        if (rawCid) {{
          const cid = svgPrefix && rawCid.startsWith(svgPrefix) ? rawCid.slice(svgPrefix.length) : rawCid;
          entityIds.add(cid);
        }}
      }});
      const sortedIds = Array.from(entityIds).sort((a, b) => b.length - a.length);

      const edges = edgePaths.map((p, idx) => {{
        const stroke = getComputedStyle(p).stroke;
        const cat = CAT_BY_COLOR[stroke] || {{ key: "call", name: "Dependency", color: stroke || "#334155" }};
        let srcId = null, dstId = null;
        const rawId = p.getAttribute("data-id") || p.id || "";
        const lIdx = rawId.indexOf("L_");
        if (lIdx >= 0) {{
          const body = rawId.slice(lIdx + 2).replace(/_\\d+$/, "");
          for (const k1 of sortedIds) {{
            if (body.startsWith(k1 + "_")) {{
              const rest = body.slice(k1.length + 1);
              if (entityIds.has(rest)) {{ srcId = k1; dstId = rest; break; }}
            }}
          }}
        }}
        const lblEl = edgeLabels[idx] || null;
        const lblTxt = lblEl ? lblEl.textContent.trim() : "";

        const hit = document.createElementNS(SVG_NS, "path");
        hit.setAttribute("d", p.getAttribute("d") || "");
        hit.setAttribute("class", "edge-hit-target");
        p.parentNode.appendChild(hit);

        return {{ idx, path: p, hit, lblEl, lblTxt, cat, srcId, dstId }};
      }});

      let pinned = null;

      function clearHighlight() {{
        svg.classList.remove("trace-active");
        edges.forEach((e) => {{
          e.path.classList.remove("is-hl");
          if (e.lblEl) e.lblEl.classList.remove("is-hl");
        }});
        nodes.forEach((n) => n.classList.remove("is-hl"));
        if (legendBar) legendBar.querySelectorAll(".legend-item").forEach((b) => b.classList.remove("active"));
        toast.classList.remove("show");
      }}

      function applyEdgeHighlight(edge, isPinned) {{
        clearHighlight();
        svg.classList.add("trace-active");
        edge.path.classList.add("is-hl");
        edge.path.parentNode.appendChild(edge.path);
        edge.hit.parentNode.appendChild(edge.hit);
        if (edge.lblEl) edge.lblEl.classList.add("is-hl");
        const src = edge.srcId && nodeMap.get(edge.srcId);
        const dst = edge.dstId && nodeMap.get(edge.dstId);
        if (src) src.el.classList.add("is-hl");
        if (dst) dst.el.classList.add("is-hl");
        traceDot.style.background = edge.cat.color;
        const sName = src ? src.label : (edge.srcId || "Source");
        const dName = dst ? dst.label : (edge.dstId || "Target");
        traceText.textContent = `${{sName}}  →  ${{dName}}  ·  ${{edge.cat.name}}${{edge.lblTxt ? " (" + edge.lblTxt + ")" : ""}}`;
        tracePin.style.display = isPinned ? "" : "none";
        toast.classList.add("show");
      }}

      function applyNodeHighlight(nodeInfo, isPinned) {{
        clearHighlight();
        svg.classList.add("trace-active");
        nodeInfo.el.classList.add("is-hl");
        let cnt = 0;
        edges.forEach((e) => {{
          if (e.srcId === nodeInfo.id || e.dstId === nodeInfo.id) {{
            e.path.classList.add("is-hl");
            e.path.parentNode.appendChild(e.path);
            e.hit.parentNode.appendChild(e.hit);
            if (e.lblEl) e.lblEl.classList.add("is-hl");
            const otherId = e.srcId === nodeInfo.id ? e.dstId : e.srcId;
            const other = otherId && nodeMap.get(otherId);
            if (other) other.el.classList.add("is-hl");
            cnt++;
          }}
        }});
        traceDot.style.background = "#0284c7";
        traceText.textContent = `${{nodeInfo.label}}  ·  ${{cnt}} connected links highlighted`;
        tracePin.style.display = isPinned ? "" : "none";
        toast.classList.add("show");
      }}

      function applyCatHighlight(catKey, btnEl, isPinned) {{
        clearHighlight();
        svg.classList.add("trace-active");
        if (btnEl) btnEl.classList.add("active");
        let cnt = 0, color = "#0284c7", name = catKey;
        edges.forEach((e) => {{
          if (e.cat.key === catKey) {{
            e.path.classList.add("is-hl");
            e.path.parentNode.appendChild(e.path);
            e.hit.parentNode.appendChild(e.hit);
            if (e.lblEl) e.lblEl.classList.add("is-hl");
            const src = e.srcId && nodeMap.get(e.srcId);
            const dst = e.dstId && nodeMap.get(e.dstId);
            if (src) src.el.classList.add("is-hl");
            if (dst) dst.el.classList.add("is-hl");
            color = e.cat.color;
            name = e.cat.name;
            cnt++;
          }}
        }});
        traceDot.style.background = color;
        traceText.textContent = `${{name}}  ·  ${{cnt}} connectors highlighted`;
        tracePin.style.display = isPinned ? "" : "none";
        toast.classList.add("show");
      }}

      edges.forEach((edge) => {{
        const onEnter = () => {{ if (!pinned) applyEdgeHighlight(edge, false); }};
        const onLeave = () => {{ if (!pinned) clearHighlight(); }};
        const onClick = (ev) => {{
          ev.stopPropagation();
          if (pinned && pinned.type === "edge" && pinned.ref === edge) {{
            pinned = null; clearHighlight();
          }} else {{
            pinned = {{ type: "edge", ref: edge }};
            applyEdgeHighlight(edge, true);
          }}
        }};
        edge.hit.addEventListener("mouseenter", onEnter);
        edge.hit.addEventListener("mouseleave", onLeave);
        edge.hit.addEventListener("click", onClick);
        if (edge.lblEl) {{
          edge.lblEl.style.cursor = "pointer";
          edge.lblEl.addEventListener("mouseenter", onEnter);
          edge.lblEl.addEventListener("mouseleave", onLeave);
          edge.lblEl.addEventListener("click", onClick);
        }}
      }});

      nodeMap.forEach((info) => {{
        info.el.addEventListener("mouseenter", () => {{ if (!pinned) applyNodeHighlight(info, false); }});
        info.el.addEventListener("mouseleave", () => {{ if (!pinned) clearHighlight(); }});
        info.el.addEventListener("click", (ev) => {{
          ev.stopPropagation();
          if (pinned && pinned.type === "node" && pinned.ref === info) {{
            pinned = null; clearHighlight();
          }} else {{
            pinned = {{ type: "node", ref: info }};
            applyNodeHighlight(info, true);
          }}
        }});
      }});

      if (legendBar) {{
        legendBar.querySelectorAll(".legend-item").forEach((btn) => {{
          const catKey = btn.dataset.cat;
          btn.addEventListener("mouseenter", () => {{ if (!pinned) applyCatHighlight(catKey, btn, false); }});
          btn.addEventListener("mouseleave", () => {{ if (!pinned) clearHighlight(); }});
          btn.addEventListener("click", (ev) => {{
            ev.stopPropagation();
            if (pinned && pinned.type === "cat" && pinned.ref === catKey) {{
              pinned = null; clearHighlight();
            }} else {{
              pinned = {{ type: "cat", ref: catKey }};
              applyCatHighlight(catKey, btn, true);
            }}
          }});
        }});
      }}

      viewport.addEventListener("click", () => {{ if (pinned) {{ pinned = null; clearHighlight(); }} }});
      window.addEventListener("keydown", (ev) => {{ if (ev.key === "Escape" && pinned) {{ pinned = null; clearHighlight(); }} }});
    }})();
  </script>
</body>
</html>
"""
    out_path.write_text(doc, encoding="utf-8")


def render_png_via_browser(
    browser: Path,
    tmp_dir: Path,
    stem: str,
    title: str,
    subtitle: str,
    svg_markup: str,
    svg_w: int,
    svg_h: int,
    out_png: Path,
):
    """Render clean high-DPI PNG of the SVG with header and connector symbology legend."""
    pad_x = 32
    pad_y = 28
    show_legend = stem != "dynamic_architecture"
    header_h = 112 if show_legend else 74
    win_w = max(svg_w + pad_x * 2, 1100)
    win_h = svg_h + header_h + pad_y * 2 + 16

    scale = 2
    if win_w * 2 > 12000 or win_h * 2 > 12000:
        scale = 1

    legend_html = (
        """
  <div class="leg">
    <span class="lt">CONNECTOR SYMBOLOGY:</span>
    <span><i style="border-top:2.8px solid #059669"></i>Runtime / Core Call</span>
    <span><i style="border-top:2.6px solid #7c3aed"></i>HAL Contract</span>
    <span><i style="border-top:2.6px dashed #d97706"></i>Compile-Time Config</span>
    <span><i style="border-top:2.6px dashed #2563eb"></i>Implements / BSP Init</span>
    <span><i style="border-top:2.6px solid #ca8a04"></i>Board Wiring</span>
    <span><i style="border-top:2.6px solid #e11d48"></i>MCU Registers</span>
    <span><i style="border-top:3.8px solid #0f172a"></i>Physical HW Bus</span>
  </div>"""
        if show_legend
        else ""
    )

    shot_html = tmp_dir / f"_shot_{stem}.html"
    shot_doc = f"""<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="UTF-8">
<style>
  html, body {{
    margin: 0;
    padding: 0;
    width: {win_w}px;
    height: {win_h}px;
    background: #ffffff;
    font-family: "Segoe UI", Arial, sans-serif;
    overflow: hidden;
  }}
  .hdr {{
    padding: 16px {pad_x}px 10px {pad_x}px;
    border-bottom: 1px solid #e2e8f0;
    background: #f8fafc;
  }}
  .hdr h1 {{
    margin: 0;
    font-size: 22px;
    font-weight: 700;
    color: #0f172a;
  }}
  .hdr p {{
    margin: 4px 0 0;
    font-size: 13px;
    color: #475569;
  }}
  .leg {{
    padding: 8px {pad_x}px;
    background: #ffffff;
    border-bottom: 2px solid #e2e8f0;
    display: flex;
    align-items: center;
    gap: 18px;
    flex-wrap: wrap;
    font-size: 12.5px;
    font-weight: 600;
    color: #1e293b;
  }}
  .leg .lt {{
    color: #64748b;
    font-weight: 700;
    letter-spacing: 0.04em;
  }}
  .leg span {{
    display: inline-flex;
    align-items: center;
    gap: 7px;
  }}
  .leg i {{
    display: inline-block;
    width: 28px;
    height: 0;
  }}
  .wrap {{
    padding: {pad_y}px {pad_x}px;
    display: flex;
    justify-content: center;
    align-items: flex-start;
  }}
  .wrap svg {{
    display: block;
    max-width: none !important;
  }}
  .wrap svg .flowchart-link {{
    stroke-linejoin: round;
    stroke-linecap: round;
  }}
</style>
</head>
<body>
  <div class="hdr">
    <h1>{html.escape(title)}</h1>
    <p>{html.escape(subtitle)}</p>
  </div>{legend_html}
  <div class="wrap">
    {svg_markup}
  </div>
</body>
</html>
"""
    shot_html.write_text(shot_doc, encoding="utf-8")

    user_data = tmp_dir / f"_shot_profile_{stem}"
    user_data.mkdir(parents=True, exist_ok=True)

    cmd = [
        str(browser),
        "--headless=new",
        "--no-sandbox",
        "--disable-gpu",
        "--disable-extensions",
        "--no-first-run",
        "--no-default-browser-check",
        "--hide-scrollbars",
        f"--user-data-dir={user_data}",
        f"--window-size={win_w},{win_h}",
        f"--force-device-scale-factor={scale}",
        f"--screenshot={out_png}",
        file_url(shot_html),
    ]
    res = subprocess.run(cmd, capture_output=True, text=True, encoding="utf-8", errors="replace", timeout=60)
    if res.returncode != 0 or not out_png.exists():
        raise RuntimeError(f"Browser screenshot failed ({res.returncode}): {res.stderr}")
    return win_w * scale, win_h * scale


def write_live_interactive_html(out_path: Path, title: str, subtitle: str, mmd_code: str, stem: str, router_opts: dict):
    """Write a self-contained offline HTML viewer that renders the .mmd live using
    local Tools/ArchRender/mermaid.min.js + edge_router.js (zero headless browser needed)."""
    escaped_mmd = html.escape(mmd_code)
    mmd_json = json.dumps(mmd_code)
    opts_json = json.dumps(router_opts)
    # Reuse the exact interactive template, replacing the static SVG with a live Mermaid bootstrap
    placeholder = '<div id="liveRenderStatus" style="padding:24px;color:#475569;font-size:13px;">Rendering diagram...</div>'
    write_interactive_html(out_path, title, subtitle, placeholder, mmd_code, stem)
    doc = out_path.read_text(encoding="utf-8")
    scripts_head = (
        '  <script src="../../Tools/ArchRender/mermaid.min.js"></script>\n'
        '  <script src="../../Tools/ArchRender/edge_router.js"></script>\n'
        '</head>'
    )
    doc = doc.replace("</head>", scripts_head, 1)
    # Wrap initInteractiveTracing so it runs right after live Mermaid render + edge_router.js
    doc = doc.replace(
        "(function initInteractiveTracing() {",
        "function initInteractiveTracing() {",
        1,
    )
    live_boot = f"""    }}
    (async function renderLiveDiagram() {{
      try {{
        mermaid.initialize({{
          startOnLoad: false,
          theme: "default",
          securityLevel: "loose",
          flowchart: {{ useMaxWidth: false, htmlLabels: true, curve: "basis", nodeSpacing: 40, rankSpacing: 74, padding: 20 }},
          sequence: {{ useMaxWidth: false, actorMargin: 55, boxMargin: 12, boxTextMargin: 8, noteMargin: 12, messageMargin: 38, mirrorActors: true, wrap: true, width: 235 }},
          themeVariables: {{ fontFamily: "Segoe UI, Roboto, Arial, sans-serif", fontSize: "14px" }}
        }});
        const {{ svg }} = await mermaid.render("diag_" + {json.dumps(stem)}, {mmd_json});
        stage.innerHTML = svg;
        const svgEl = stage.querySelector("svg");
        if (svgEl && window.BldcArchRouter) {{
          window.BldcArchRouter.routeFlowchartSvg(svgEl, {opts_json});
        }}
        initInteractiveTracing();
        fitToScreen();
      }} catch (err) {{
        stage.innerHTML = '<pre style="color:#dc2626;padding:16px;">Mermaid render error: ' + String(err) + '</pre>';
      }}
    }})();"""
    doc = doc.replace("    })();\n  </script>", live_boot + "\n  </script>", 1)
    out_path.write_text(doc, encoding="utf-8")


def main():
    parser = argparse.ArgumentParser(
        description="Render Docs/Arch Mermaid diagrams with obstacle-avoiding curved edge routing."
    )
    parser.add_argument("--only", help="Render only the diagram with this stem (e.g. static_architecture)")
    parser.add_argument("--no-route", action="store_true", help="Disable obstacle-avoiding curve router")
    parser.add_argument("--no-png", action="store_true", help="Skip PNG export (write HTML only)")
    parser.add_argument("--live-html", action="store_true", help="Write live client-side Mermaid+Router HTML (no headless browser required)")
    parser.add_argument("--margin", type=float, default=14.0, help="Obstacle clearance margin in px (default: 14)")
    parser.add_argument("--curve-radius", type=float, default=42.0, help="Max Bezier corner radius in px (default: 42)")
    args = parser.parse_args()

    selected = [d for d in DIAGRAMS if not args.only or d["stem"] == args.only]
    if not selected:
        print(f"No diagram matching --only={args.only!r}", file=sys.stderr)
        return 1

    router_opts = {
        "margin": args.margin,
        "curveRadius": args.curve_radius,
    }

    if args.live_html:
        for d in selected:
            stem = d["stem"]
            mmd_code = d["mmd"].read_text(encoding="utf-8")
            out_html = DOCS_DIR / f"{stem}.html"
            write_live_interactive_html(out_html, d["title"], d["subtitle"], mmd_code, stem, router_opts)
            print(f"[{stem}] Live HTML written: {out_html.relative_to(REPO_ROOT)} ({out_html.stat().st_size:,} bytes)")
        return 0

    browser = find_browser()

    with tempfile.TemporaryDirectory(prefix="bldc_arch_render_", ignore_cleanup_errors=True) as tmp:
        tmp_dir = Path(tmp)
        for d in selected:
            stem = d["stem"]
            mmd_code = d["mmd"].read_text(encoding="utf-8")
            print(f"[{stem}] Rendering...")
            svg_markup, w, h, route = render_svg_via_browser(
                browser, tmp_dir, stem, mmd_code, d["theme"], not args.no_route, router_opts
            )
            if route.get("skipped"):
                print(f"  SVG: {w}x{h} px (router skipped: {route.get('reason')})")
            else:
                print(
                    f"  SVG: {w}x{h} px | Routed {route.get('routed', 0)} edges "
                    f"(direct S-curves: {route.get('directCurves', 0)}, "
                    f"A* corridor curves: {route.get('astarCurves', 0)}, "
                    f"fallback: {route.get('fallbackKept', 0)}) | "
                    f"Box collisions: {route.get('collisions', 0)} | "
                    f"Edge crossings: {route.get('edgeCrossings', 0)}"
                )
                if route.get("collidedEdges"):
                    print(f"  WARNING collided edges: {', '.join(route['collidedEdges'])}")

            out_html = DOCS_DIR / f"{stem}.html"
            write_interactive_html(out_html, d["title"], d["subtitle"], svg_markup, mmd_code, stem)
            print(f"  HTML: {out_html.relative_to(REPO_ROOT)} ({out_html.stat().st_size:,} bytes)")

            if not args.no_png:
                out_png = DOCS_DIR / f"{stem}.png"
                pw, ph = render_png_via_browser(
                    browser, tmp_dir, stem, d["title"], d["subtitle"], svg_markup, w, h, out_png
                )
                print(f"  PNG:  {out_png.relative_to(REPO_ROOT)} ({pw}x{ph} px, {out_png.stat().st_size:,} bytes)")

    return 0


if __name__ == "__main__":
    sys.exit(main())
