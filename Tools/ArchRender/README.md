# ArchRender — Offline Mermaid Renderer & Obstacle-Avoiding Curved Edge Router

Self-contained toolset for rendering all architecture diagrams in `Docs/Arch/` into interactive `.html` viewers and high-DPI `.png` exports with **smooth, obstacle-avoiding curved connectors**.

## Files

| File | Purpose |
|------|---------|
| `route_svg.py` | **Pure-Python** zero-browser obstacle-avoiding & crossing-minimizing curved edge router (angular bearing port sorting, multi-lane crossing-aware cubic Bezier S-curves, crossing-penalized visibility-channel A* river routing, iterative same-face port untangling, and collision/crossing audit). Updates `.html` or `.svg` in-place in < 1 s. |
| `route_svg.cmd` | Windows convenience wrapper (`Tools\ArchRender\route_svg.cmd`). |
| `edge_router.js` | Browser-side equivalent injected automatically during full Mermaid `.mmd` renders. |
| `render_arch.py` | Offline Python CLI orchestrator using local `mermaid.min.js` + headless Edge/Chromium. |
| `render_arch.cmd` | Windows convenience wrapper (`Tools\ArchRender\render_arch.cmd`). |
| `mermaid.min.js` | Local Mermaid v11 bundle for zero-network offline rendering. |

## Usage

Re-route curves and eliminate port crossings on existing `.html`/`.svg` diagrams (pure Python, no browser required, < 1 s):

```powershell
Tools\ArchRender\route_svg.cmd
```

Render all diagrams from `.mmd` source (`static_architecture`, `dynamic_architecture`, `portability_map`):

```powershell
Tools\ArchRender\render_arch.cmd
```

Render a single diagram (fast iteration):

```powershell
Tools\ArchRender\render_arch.cmd --only static_architecture
```

Available options:
- `--only <stem>` — Render a single diagram (`static_architecture`, `dynamic_architecture`, or `portability_map`).
- `--margin <px>` — Minimum clearance around unrelated node rectangles (default: `12`).
- `--curve-radius <px>` — Maximum Bezier corner radius for A* corridor curves (default: `42`).
- `--no-route` — Disable obstacle-avoiding curve router (raw Mermaid output).
- `--live-html` — Generate lightweight offline HTML viewers that render `.mmd` + `edge_router.js` directly in the browser (no headless Edge/Chromium required).
- `--no-png` — Generate interactive `.html` only.
