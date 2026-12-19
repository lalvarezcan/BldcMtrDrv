/**
 * @file    Tools/SimServer/web/schematic.js
 * @brief   High-DPI 60 FPS animated BLDC driver circuit & motor renderer,
 *          modeled faithfully on the geometry and visual grammar of
 *          bldc_driver_en.py (BLDCDriverEnglish).
 */

(function () {
  "use strict";

  const STEPS = [
    [0, 1, 2],
    [0, 2, 1],
    [1, 2, 0],
    [1, 0, 2],
    [2, 0, 1],
    [2, 1, 0],
  ];
  const PHASES = ["a", "b", "c"];
  const EJE_FASE = [0, (2 * Math.PI) / 3, (4 * Math.PI) / 3];

  /* World-space coordinates directly derived from BLDCDriverEnglish,
   * expanded horizontally for generous breathing room between stages. */
  const G = {
    X_MIN: -8.25,
    X_MAX: 2.05,
    Y_MIN: -4.05,
    Y_MAX: 3.35,

    XB: -7.80,
    Y_TOP: 2.85,
    Y_BOT: 0.1,
    X_LEG: [-4.00, -3.10, -2.20],
    Y_HS: 2.2,
    Y_LS: 0.75,
    Y_PH: [1.75, 1.48, 1.21],
    SQ: 0.65,
    X_TERM: -0.78,
    X_TAP: [-1.50, -1.30, -1.10],
    SM: 0.62,
    R_CAR: 1.36,
    R_YUG: 1.04,
    R_ROT: 0.48,
    SBC_C: [-6.35, 1.5],
    SBC_L: 1.7,
    MCU_C: [-6.45, -2.25],
    MCU_L: 1.35,
    X_V: [-7.00, -6.73, -6.46, -6.19],
    Y_CMP: [-1.15, -2.15, -3.15],
    Y_PIN: [-1.75, -2.25, -2.75],
    X_VN: -3.44,
    Y_DIV: [-1.55, -2.45, -3.35],
    X_BUS: 0.36,
    Y_FLAG: [-1.75, -2.0, -2.25, -2.5, -2.75],
  };

  const MC_X = G.X_TERM + 0.35 + G.R_CAR * G.SM;
  const MC_Y = G.Y_PH[1];

  class BldcSchematicRenderer {
    constructor(canvas) {
      this.canvas = canvas;
      this.ctx = canvas.getContext("2d");
      this.w = 1;
      this.h = 1;
      this.baseScale = 1;
      this.baseOx = 0;
      this.baseOy = 0;
      this.scale = 1;
      this.ox = 0;
      this.oy = 0;

      /* Interactive mouse-wheel zoom & drag pan state */
      this.zoom = 1.0;
      this.panX = 0.0;
      this.panY = 0.0;
      this.dragging = false;
      this.dragStartX = 0;
      this.dragStartY = 0;
      this.dragOrigPanX = 0;
      this.dragOrigPanY = 0;
      this.dpr = 1.0;

      /* Offscreen cached static layer (rails, passive RC/dividers, IC packages, motor iron) */
      this.staticCanvas = document.createElement("canvas");
      this.staticCtx = this.staticCanvas.getContext("2d");
      this._staticKey = "";

      this.bindInteractions();
    }

    bindInteractions() {
      this.canvas.style.cursor = "grab";

      this.canvas.addEventListener(
        "wheel",
        (e) => {
          e.preventDefault();
          const rect = this.canvas.getBoundingClientRect();
          const mx = e.clientX - rect.left;
          const my = e.clientY - rect.top;

          const factor = e.deltaY < 0 ? 1.14 : 1 / 1.14;
          const nextZoom = Math.max(0.75, Math.min(4.5, this.zoom * factor));
          if (Math.abs(nextZoom - this.zoom) < 1e-4) return;

          /* Keep the world point under the mouse cursor fixed during zoom */
          const wx = (mx - this.ox) / this.scale;
          const wy = (this.oy - my) / this.scale;

          this.zoom = nextZoom;
          const newScale = this.baseScale * this.zoom;
          const newOx = mx - wx * newScale;
          const newOy = my + wy * newScale;

          this.panX = newOx - this.baseOx;
          this.panY = newOy - this.baseOy;

          if (Math.abs(this.zoom - 1.0) < 0.03 && e.deltaY > 0) {
            this.resetView();
          }
        },
        { passive: false }
      );

      this.canvas.addEventListener("mousedown", (e) => {
        if (e.button !== 0) return;
        this.dragging = true;
        this.dragStartX = e.clientX;
        this.dragStartY = e.clientY;
        this.dragOrigPanX = this.panX;
        this.dragOrigPanY = this.panY;
        this.canvas.style.cursor = "grabbing";
      });

      window.addEventListener("mousemove", (e) => {
        if (!this.dragging) return;
        this.panX = this.dragOrigPanX + (e.clientX - this.dragStartX);
        this.panY = this.dragOrigPanY + (e.clientY - this.dragStartY);
      });

      window.addEventListener("mouseup", () => {
        if (!this.dragging) return;
        this.dragging = false;
        this.canvas.style.cursor = "grab";
      });

      this.canvas.addEventListener("dblclick", () => {
        this.resetView();
      });
    }

    resetView() {
      this.zoom = 1.0;
      this.panX = 0.0;
      this.panY = 0.0;
    }

    resizeIfNeeded() {
      const dpr = Math.min(window.devicePixelRatio || 1, 1.5);
      const rect = this.canvas.getBoundingClientRect();
      const cw = Math.max(1, Math.round(rect.width * dpr));
      const ch = Math.max(1, Math.round(rect.height * dpr));
      if (this.canvas.width !== cw || this.canvas.height !== ch) {
        this.canvas.width = cw;
        this.canvas.height = ch;
      }
      this.dpr = dpr;
      this.w = rect.width;
      this.h = rect.height;
      this.ctx.setTransform(dpr, 0, 0, dpr, 0, 0);

      const worldW = G.X_MAX - G.X_MIN;
      const worldH = G.Y_MAX - G.Y_MIN;
      const pad = 10;
      const sx = (this.w - pad * 2) / worldW;
      const sy = (this.h - pad * 2) / worldH;
      this.baseScale = Math.max(10, Math.min(sx, sy));
      const drawnW = worldW * this.baseScale;
      const drawnH = worldH * this.baseScale;
      this.baseOx = (this.w - drawnW) * 0.5 - G.X_MIN * this.baseScale;
      this.baseOy = (this.h - drawnH) * 0.5 + G.Y_MAX * this.baseScale;

      this.scale = this.baseScale * this.zoom;
      this.ox = this.baseOx + this.panX;
      this.oy = this.baseOy + this.panY;
    }

    /* World (Manim y-up) -> Canvas pixel (y-down) */
    px(x) {
      return this.ox + x * this.scale;
    }
    py(y) {
      return this.oy - y * this.scale;
    }
    ps(len) {
      return len * this.scale;
    }
    lw(w) {
      return Math.max(0.8, (w / 72) * this.scale);
    }

    /* Primitive drawing helpers */
    line(x0, y0, x1, y1, color, width = 2.2) {
      const c = this.ctx;
      c.beginPath();
      c.moveTo(this.px(x0), this.py(y0));
      c.lineTo(this.px(x1), this.py(y1));
      c.strokeStyle = color;
      c.lineWidth = this.lw(width);
      c.lineCap = "round";
      c.stroke();
    }

    polyline(pts, color, width = 2.2) {
      if (pts.length < 2) return;
      const c = this.ctx;
      c.beginPath();
      c.moveTo(this.px(pts[0][0]), this.py(pts[0][1]));
      for (let i = 1; i < pts.length; i++) {
        c.lineTo(this.px(pts[i][0]), this.py(pts[i][1]));
      }
      c.strokeStyle = color;
      c.lineWidth = this.lw(width);
      c.lineJoin = "round";
      c.lineCap = "round";
      c.stroke();
    }

    dot(x, y, r, color) {
      const c = this.ctx;
      c.beginPath();
      c.arc(this.px(x), this.py(y), this.ps(r), 0, Math.PI * 2);
      c.fillStyle = color;
      c.fill();
    }

    text(str, x, y, sizePt, color, opts = {}) {
      const c = this.ctx;
      const pxSize = Math.max(7.5, (sizePt / 72) * this.scale * 0.78);
      const italic = opts.italic ? "italic " : "";
      const bold = opts.bold ? "700 " : "500 ";
      const family = opts.mono
        ? 'Consolas, "JetBrains Mono", monospace'
        : opts.math
        ? 'Cambria, Georgia, "Times New Roman", serif'
        : 'Inter, "Segoe UI", sans-serif';
      c.save();
      c.translate(this.px(x), this.py(y));
      if (opts.rot) c.rotate(-opts.rot);
      c.font = `${italic}${bold}${pxSize.toFixed(1)}px ${family}`;
      c.fillStyle = color;
      c.textAlign = opts.align || "center";
      c.textBaseline = opts.baseline || "middle";
      c.fillText(str, 0, 0);
      c.restore();
    }

    /* Horizontal cable with semicircular wire-jump bridges */
    cableH(x0, x1, y, crossings, color, width = 2.2, r = 0.07) {
      const lo = Math.min(x0, x1);
      const hi = Math.max(x0, x1);
      const cs = crossings.filter((xc) => xc > lo && xc < hi).sort((a, b) => a - b);
      const c = this.ctx;
      c.beginPath();
      let x = lo;
      c.moveTo(this.px(x), this.py(y));
      for (const xc of cs) {
        c.lineTo(this.px(xc - r), this.py(y));
        c.arc(this.px(xc), this.py(y), this.ps(r), Math.PI, 0, false);
        x = xc + r;
      }
      c.lineTo(this.px(hi), this.py(y));
      c.strokeStyle = color;
      c.lineWidth = this.lw(width);
      c.lineCap = "round";
      c.stroke();
    }

    /* Vertical cable with semicircular wire-jump bridges */
    cableV(x, y0, y1, crossings, color, width = 2.0, r = 0.065) {
      const lo = Math.min(y0, y1);
      const hi = Math.max(y0, y1);
      const cs = crossings.filter((yc) => yc > lo && yc < hi).sort((a, b) => b - a);
      const c = this.ctx;
      c.beginPath();
      let y = hi;
      c.moveTo(this.px(x), this.py(y));
      for (const yc of cs) {
        c.lineTo(this.px(x), this.py(yc + r));
        c.arc(this.px(x), this.py(yc), this.ps(r), -Math.PI / 2, Math.PI / 2, false);
        y = yc - r;
      }
      c.lineTo(this.px(x), this.py(lo));
      c.strokeStyle = color;
      c.lineWidth = this.lw(width);
      c.lineCap = "round";
      c.stroke();
    }

    resistor(ax, ay, bx, by, color, n = 6, amp = 0.055, w = 2.0) {
      const dx = bx - ax;
      const dy = by - ay;
      const len = Math.hypot(dx, dy);
      if (len < 1e-6) return;
      const ux = dx / len;
      const uy = dy / len;
      const qx = -uy;
      const qy = ux;
      const pts = [[ax, ay], [ax + 0.12 * dx, ay + 0.12 * dy]];
      for (let j = 0; j < n; j++) {
        const s = 0.12 + (0.76 * (j + 0.5)) / n;
        const sign = j % 2 === 0 ? amp : -amp;
        pts.push([ax + s * dx + sign * qx, ay + s * dy + sign * qy]);
      }
      pts.push([ax + 0.88 * dx, ay + 0.88 * dy], [bx, by]);
      this.polyline(pts, color, w);
    }

    capV(x, y0, y1, color, w = 0.2) {
      const ym = (y0 + y1) * 0.5;
      this.line(x, y0, x, ym + 0.035, color, 1.9);
      this.line(x - w * 0.5, ym + 0.035, x + w * 0.5, ym + 0.035, color, 2.7);
      this.line(x - w * 0.5, ym - 0.035, x + w * 0.5, ym - 0.035, color, 2.7);
      this.line(x, ym - 0.035, x, y1, color, 1.9);
    }

    ground(x, y, color, s = 0.16) {
      for (let i = 0; i < 3; i++) {
        const yy = y - 0.045 * i;
        const hw = (s * (1 - 0.3 * i)) * 0.5;
        this.line(x - hw, yy, x + hw, yy, color, 1.9);
      }
    }

    netFlag(ptX, ptY, label, dir, theme, base = false) {
      const c = this.ctx;
      const w = 0.44;
      const h = 0.21;
      const d = dir >= 0 ? 1 : -1;
      const tipX = base ? ptX + d * (w + 0.07) : ptX;
      const baseX = tipX - d * (w + 0.07);
      const pts = [
        [baseX, ptY + h * 0.5],
        [tipX - d * 0.08, ptY + h * 0.5],
        [tipX, ptY],
        [tipX - d * 0.08, ptY - h * 0.5],
        [baseX, ptY - h * 0.5],
      ];
      c.beginPath();
      c.moveTo(this.px(pts[0][0]), this.py(pts[0][1]));
      for (let i = 1; i < pts.length; i++) c.lineTo(this.px(pts[i][0]), this.py(pts[i][1]));
      c.closePath();
      c.fillStyle = theme.flagFill;
      c.fill();
      c.strokeStyle = theme.cAdc;
      c.lineWidth = this.lw(1.4);
      c.stroke();

      const tx = (baseX + tipX - d * 0.07) * 0.5;
      this.text(label, tx, ptY, 15, theme.cAdc, { math: true, italic: true });
    }

    /* Draw a single MOSFET with channel, gate, body diode, and highlight mode */
    drawMosfet(cx, cy, label, isTop, mode, activeCol, theme) {
      const c = this.ctx;
      const s = G.SQ;
      const x = (u) => cx + u * s;
      const y = (v) => cy + v * s;

      /* Rounded container box */
      const bx = this.px(x(-0.425));
      const by = this.py(y(0.475));
      const bw = this.ps(0.95 * s);
      const bh = this.ps(0.95 * s);
      const br = this.ps(0.08 * s);

      c.beginPath();
      c.roundRect(bx, by, bw, bh, br);
      if (mode === "on") {
        c.fillStyle = this.hexAlpha(activeCol, 0.22);
        c.fill();
        c.strokeStyle = activeCol;
        c.lineWidth = this.lw(2.4);
      } else if (mode === "diode") {
        c.fillStyle = this.hexAlpha(activeCol, 0.09);
        c.fill();
        c.strokeStyle = activeCol;
        c.lineWidth = this.lw(1.6);
      } else {
        c.strokeStyle = theme.faint;
        c.lineWidth = this.lw(1.3);
      }
      c.stroke();

      const chanCol = mode === "on" ? activeCol : theme.wire;
      const diodeCol = mode === "diode" ? activeCol : theme.wire;
      const lblCol = mode === "on" || mode === "diode" ? activeCol : theme.wire;

      /* Drain / source leads */
      this.line(x(0), y(0.45), x(0), y(0.2), theme.wire, 2.2);
      this.line(x(0), y(-0.2), x(0), y(-0.45), theme.wire, 2.2);

      /* 3-segment channel */
      for (const [a, b] of [[0.2, 0.09], [0.06, -0.06], [-0.09, -0.2]]) {
        this.line(x(0), y(a), x(0), y(b), chanCol, 4.4);
      }

      /* Gate plate & lead */
      this.line(x(-0.13), y(0.17), x(-0.13), y(-0.17), theme.wire, 2.2);
      this.line(x(-0.13), y(0), x(-0.36), y(0), theme.wire, 2.2);

      /* Body diode */
      const xd = 0.3;
      this.line(x(0), y(0.32), x(xd), y(0.32), diodeCol, 1.9);
      this.line(x(xd), y(0.32), x(xd), y(0.08), diodeCol, 1.9);
      this.line(x(xd - 0.09), y(0.08), x(xd + 0.09), y(0.08), diodeCol, 2.1);
      c.beginPath();
      c.moveTo(this.px(x(xd)), this.py(y(0.08)));
      c.lineTo(this.px(x(xd - 0.09)), this.py(y(-0.08)));
      c.lineTo(this.px(x(xd + 0.09)), this.py(y(-0.08)));
      c.closePath();
      c.fillStyle = diodeCol;
      c.fill();
      this.line(x(xd), y(-0.08), x(xd), y(-0.32), diodeCol, 1.9);
      this.line(x(xd), y(-0.32), x(0), y(-0.32), diodeCol, 1.9);

      /* Label (A+, A-, ...) */
      this.text(label, x(0.3), y(isTop ? 0.68 : -0.68), 22, lblCol, { math: true, bold: mode !== "off" });
    }

    /* Draw QFN SBC package */
    drawSbc(theme) {
      const c = this.ctx;
      const [cx, cy] = G.SBC_C;
      const L = G.SBC_L;
      const h = L * 0.5;
      const ch = 0.1;
      const n = 12;
      const paso = (L - 0.44) / (n - 1);

      /* Pads */
      c.fillStyle = theme.chipPin;
      for (let i = 0; i < n; i++) {
        const s = -h + 0.22 + i * paso;
        c.fillRect(this.px(cx + s - 0.03), this.py(cy + h + 0.05), this.ps(0.06), this.ps(0.1));
        c.fillRect(this.px(cx + s - 0.03), this.py(cy - h + 0.05), this.ps(0.06), this.ps(0.1));
        c.fillRect(this.px(cx + h - 0.05), this.py(cy + s + 0.03), this.ps(0.1), this.ps(0.06));
        c.fillRect(this.px(cx - h - 0.05), this.py(cy + s + 0.03), this.ps(0.1), this.ps(0.06));
      }

      /* Chamfered QFN body */
      const poly = [
        [-h + ch, h], [h - ch, h], [h, h - ch], [h, -h + ch],
        [h - ch, -h], [-h + ch, -h], [-h, -h + ch], [-h, h - ch],
      ];
      c.beginPath();
      c.moveTo(this.px(cx + poly[0][0]), this.py(cy + poly[0][1]));
      for (let i = 1; i < poly.length; i++) {
        c.lineTo(this.px(cx + poly[i][0]), this.py(cy + poly[i][1]));
      }
      c.closePath();
      c.fillStyle = theme.chipBody;
      c.fill();
      c.strokeStyle = theme.chipBorder;
      c.lineWidth = this.lw(1.6);
      c.stroke();

      /* Pin-1 dot */
      this.dot(cx - h + 0.25, cy - h + 0.25, 0.075, "#5a6678");
      this.text("TLE9563", cx, cy + 0.14, 24, theme.chipText, { bold: true });
      this.text("SBC · GateDrv", cx, cy - 0.18, 15, theme.chipSub);
    }

    /* Draw LQFP MCU package (static body + pins) */
    drawMcuStatic(theme) {
      const c = this.ctx;
      const [cx, cy] = G.MCU_C;
      const L = G.MCU_L;
      const h = L * 0.5;
      const n = 20;
      const lp = 0.12;
      const paso = (L - 0.16) / (n - 1);

      c.fillStyle = theme.chipPin;
      for (let i = 0; i < n; i++) {
        const s = -h + 0.08 + i * paso;
        c.fillRect(this.px(cx + s - 0.013), this.py(cy + h + lp), this.ps(0.026), this.ps(lp));
        c.fillRect(this.px(cx + s - 0.013), this.py(cy - h), this.ps(0.026), this.ps(lp));
        c.fillRect(this.px(cx + h), this.py(cy + s + 0.013), this.ps(lp), this.ps(0.026));
        c.fillRect(this.px(cx - h - lp), this.py(cy + s + 0.013), this.ps(lp), this.ps(0.026));
      }

      c.fillStyle = theme.chipBody;
      c.strokeStyle = theme.chipBorder;
      c.lineWidth = this.lw(1.6);
      c.fillRect(this.px(cx - h), this.py(cy + h), this.ps(L), this.ps(L));
      c.strokeRect(this.px(cx - h), this.py(cy + h), this.ps(L), this.ps(L));

      /* Mold dimples */
      this.dot(cx - h + 0.24, cy + h - 0.24, 0.095, "rgba(0,0,0,0.28)");
      this.dot(cx + h - 0.22, cy - h + 0.22, 0.08, "rgba(0,0,0,0.28)");

      this.text("STM32G4 / RA4M1", cx, cy + 0.12, 15, theme.chipText, { bold: true });
      this.text("BldcMtrDrv MCU", cx, cy - 0.15, 14, theme.chipSub);
    }

    drawMcuStatus(st, sec, theme) {
      const [cx, cy] = G.MCU_C;
      const h = G.MCU_L * 0.5;
      const col = st && st.stageEn ? theme.stepColors[sec] : theme.noteGray;
      const lbl = st && st.stageEn ? `sector = ${sec}` : (st ? st.stateName : "STANDSTILL");
      this.text(lbl, cx, cy - h - 0.34, 19, col, { mono: true, bold: true });
    }

    /* Draw comparator triangle (pointing left; + bottom, - top) */
    drawComparator(xDer, yMas, active, flashCol, flashAlpha, theme) {
      const c = this.ctx;
      const pts = [
        [xDer, yMas - 0.19],
        [xDer, yMas + 0.35],
        [xDer - 0.44, yMas + 0.08],
      ];

      if (flashAlpha > 0.01) {
        c.save();
        c.beginPath();
        c.arc(this.px(xDer - 0.18), this.py(yMas + 0.08), this.ps(0.28 + (1 - flashAlpha) * 0.18), 0, Math.PI * 2);
        c.strokeStyle = this.hexAlpha(flashCol, flashAlpha * 0.85);
        c.lineWidth = this.lw(3.0);
        c.stroke();
        c.restore();
      }

      c.beginPath();
      c.moveTo(this.px(pts[0][0]), this.py(pts[0][1]));
      c.lineTo(this.px(pts[1][0]), this.py(pts[1][1]));
      c.lineTo(this.px(pts[2][0]), this.py(pts[2][1]));
      c.closePath();
      c.fillStyle = active ? this.hexAlpha(theme.customBlue, 0.14) : theme.compFill;
      c.fill();
      c.strokeStyle = active ? theme.customBlue : theme.wire;
      c.lineWidth = this.lw(2.1);
      c.stroke();

      this.text("−", xDer - 0.09, yMas, 13, theme.wire, { bold: true });
      this.text("+", xDer - 0.09, yMas + 0.17, 13, theme.wire, { bold: true });
    }

    /* Draw static BLDC motor iron structure (terminal block, housing, yoke, 6 stator teeth) */
    drawMotorStatic(polePairs, theme) {
      const c = this.ctx;
      const k = G.SM;

      /* Terminal block */
      const xb = G.X_TERM;
      const ys = G.Y_PH;
      const tbH = ys[0] - ys[2] + 0.3;
      c.beginPath();
      c.roundRect(this.px(xb), this.py(ys[1] + tbH * 0.5), this.ps(0.25), this.ps(tbH), this.ps(0.04));
      c.fillStyle = theme.iron;
      c.fill();
      c.strokeStyle = theme.noteGray;
      c.lineWidth = this.lw(1.5);
      c.stroke();
      for (const y of ys) this.dot(xb + 0.06, y, 0.036, theme.wire);
      this.line(xb + 0.25, ys[1], MC_X - G.R_CAR * k, ys[1], theme.noteGray, 3.0);

      /* Housing */
      c.beginPath();
      c.arc(this.px(MC_X), this.py(MC_Y), this.ps(G.R_CAR * k), 0, Math.PI * 2);
      c.fillStyle = theme.housing;
      c.fill();
      c.strokeStyle = theme.noteGray;
      c.lineWidth = this.lw(2.0);
      c.stroke();

      /* Laminated iron stator yoke annulus */
      c.beginPath();
      c.arc(this.px(MC_X), this.py(MC_Y), this.ps((G.R_CAR - 0.1) * k), 0, Math.PI * 2);
      c.arc(this.px(MC_X), this.py(MC_Y), this.ps(G.R_YUG * k), 0, Math.PI * 2, true);
      c.fillStyle = theme.iron;
      c.fill();
      c.strokeStyle = theme.noteGray;
      c.lineWidth = this.lw(1.3);
      c.stroke();

      /* 6 Stator iron teeth */
      const tooth = [
        [0.58, -0.22], [0.66, -0.22], [0.66, -0.085],
        [G.R_YUG + 0.02, -0.085], [G.R_YUG + 0.02, 0.085],
        [0.66, 0.085], [0.66, 0.22], [0.58, 0.22],
      ];
      for (let j = 0; j < 6; j++) {
        const ang = (j * Math.PI) / 3;
        c.save();
        c.translate(this.px(MC_X), this.py(MC_Y));
        c.rotate(-ang);
        c.beginPath();
        c.moveTo(this.ps(tooth[0][0] * k), -this.ps(tooth[0][1] * k));
        for (let i = 1; i < tooth.length; i++) {
          c.lineTo(this.ps(tooth[i][0] * k), -this.ps(tooth[i][1] * k));
        }
        c.closePath();
        c.fillStyle = theme.iron;
        c.fill();
        c.strokeStyle = theme.noteGray;
        c.lineWidth = this.lw(1.1);
        c.stroke();
        c.restore();
      }

      const yCap = MC_Y - G.R_CAR * k - 0.17;
      this.text(`Maxon EC-i 40 (${polePairs} pole pairs)`, MC_X, yCap, 15, theme.noteGray, { bold: true });
    }

    /* Draw dynamic BLDC Motor elements (6 energized copper coils + rotating 14-pole rotor + field vector) */
    drawMotorDynamic(st, sec, theme, anim) {
      const c = this.ctx;
      const k = G.SM;
      const stageEn = st ? st.stageEn : 0;
      const [hPh, lPh] = STEPS[sec];
      const activeCol = theme.stepColors[sec];

      /* 6 Stator copper coils (a, b, c, a, b, c) */
      const coilOrder = [0, 1, 2, 0, 1, 2];
      for (let j = 0; j < 6; j++) {
        const ang = (j * Math.PI) / 3;
        const p = coilOrder[j];
        const energized = stageEn && (p === hPh || p === lPh);

        c.save();
        c.translate(this.px(MC_X), this.py(MC_Y));
        c.rotate(-ang);

        const cw = this.ps(0.3 * k);
        const ch = this.ps(0.4 * k);
        const cxLocal = this.ps(0.84 * k);
        c.beginPath();
        c.roundRect(cxLocal - cw * 0.5, -ch * 0.5, cw, ch, this.ps(0.04 * k));
        c.fillStyle = energized ? activeCol : theme.copper;
        c.fill();
        c.strokeStyle = energized ? activeCol : theme.copperStroke;
        c.lineWidth = this.lw(energized ? 1.8 : 1.1);
        c.stroke();

        c.strokeStyle = energized ? "rgba(255,255,255,0.45)" : theme.copperStroke;
        c.lineWidth = this.lw(0.75);
        for (let t = -2; t <= 2; t++) {
          const tx = cxLocal + this.ps(t * 0.055 * k);
          c.beginPath();
          c.moveTo(tx, -ch * 0.46);
          c.lineTo(tx, ch * 0.46);
          c.stroke();
        }
        c.restore();

        this.text(
          PHASES[p],
          MC_X + 1.18 * k * Math.cos(ang),
          MC_Y + 1.18 * k * Math.sin(ang),
          14,
          energized ? activeCol : theme.noteGray,
          { math: true, bold: energized }
        );
      }

      /* Rotating Permanent-Magnet Rotor (7 pole pairs = 14 poles for Maxon EC-i 40) */
      const polePairs = st ? st.polePairs || 7 : 7;
      const numPoles = polePairs * 2;
      const rRot = this.ps(G.R_ROT * k);
      const rCx = this.px(MC_X);
      const rCy = this.py(MC_Y);
      const rotRad = (anim.visualRotorDeg * Math.PI) / 180;
      const sectorAng = (Math.PI * 2) / numPoles;

      c.save();
      c.translate(rCx, rCy);
      c.rotate(-rotRad);
      for (let j = 0; j < numPoles; j++) {
        const a0 = j * sectorAng;
        const a1 = a0 + sectorAng;
        c.beginPath();
        c.moveTo(0, 0);
        c.arc(0, 0, rRot, a0, a1);
        c.closePath();
        c.fillStyle = j % 2 === 0 ? theme.rotorN : theme.rotorS;
        c.fill();
      }
      c.beginPath();
      c.arc(0, 0, rRot, 0, Math.PI * 2);
      c.strokeStyle = theme.wire;
      c.lineWidth = this.lw(1.6);
      c.stroke();

      c.beginPath();
      c.arc(0, 0, rRot * 0.36, 0, Math.PI * 2);
      c.fillStyle = theme.chipBody;
      c.fill();
      c.strokeStyle = theme.chipPin;
      c.lineWidth = this.lw(1.2);
      c.stroke();

      c.beginPath();
      c.arc(rRot * 0.68, 0, Math.max(2.2, rRot * 0.095), 0, Math.PI * 2);
      c.fillStyle = "#ffffff";
      c.fill();
      c.restore();

      if (stageEn) {
        const vx = Math.cos(EJE_FASE[hPh]) - Math.cos(EJE_FASE[lPh]);
        const vy = Math.sin(EJE_FASE[hPh]) - Math.sin(EJE_FASE[lPh]);
        const vlen = Math.hypot(vx, vy) || 1;
        const dx = (vx / vlen) * 0.44 * k;
        const dy = (vy / vlen) * 0.44 * k;
        this.drawArrow(MC_X, MC_Y, MC_X + dx, MC_Y + dy, "#ffffff", 4.6, 0.11);
        this.drawArrow(MC_X, MC_Y, MC_X + dx, MC_Y + dy, activeCol, 2.6, 0.095);
      }

      const yCap = MC_Y - G.R_CAR * k - 0.17;
      const thE = anim && typeof anim.visElecDeg === "number" ? anim.visElecDeg : (st ? st.thetaE : 0);
      this.text(`θe = ${thE.toFixed(0)}°  ·  θm = θe / ${polePairs}`, MC_X, yCap - 0.21, 13.5, theme.noteGray, { mono: true });
    }

    drawArrow(x0, y0, x1, y1, color, width = 3.2, tip = 0.13) {
      const c = this.ctx;
      const p0x = this.px(x0), p0y = this.py(y0);
      const p1x = this.px(x1), p1y = this.py(y1);
      const ang = Math.atan2(p1y - p0y, p1x - p0x);
      const tipPx = this.ps(tip);

      c.beginPath();
      c.moveTo(p0x, p0y);
      c.lineTo(p1x - Math.cos(ang) * tipPx * 0.65, p1y - Math.sin(ang) * tipPx * 0.65);
      c.strokeStyle = color;
      c.lineWidth = this.lw(width);
      c.lineCap = "round";
      c.stroke();

      c.beginPath();
      c.moveTo(p1x, p1y);
      c.lineTo(p1x - tipPx * Math.cos(ang - 0.42), p1y - tipPx * Math.sin(ang - 0.42));
      c.lineTo(p1x - tipPx * Math.cos(ang + 0.42), p1y - tipPx * Math.sin(ang + 0.42));
      c.closePath();
      c.fillStyle = color;
      c.fill();
    }

    /* Animated current flow loop + moving particles (exact path geometry from bldc_driver_en.py) */
    drawCurrentLoop(pts, color, phaseOffset, count, reverseDir) {
      const c = this.ctx;
      /* Soft glowing path highlight */
      c.save();
      c.beginPath();
      c.moveTo(this.px(pts[0][0]), this.py(pts[0][1]));
      for (let i = 1; i < pts.length; i++) {
        c.lineTo(this.px(pts[i][0]), this.py(pts[i][1]));
      }
      c.strokeStyle = this.hexAlpha(color, 0.26);
      c.lineWidth = this.lw(7.8);
      c.lineJoin = "round";
      c.lineCap = "round";
      c.stroke();
      c.restore();

      /* Compute cumulative segment lengths */
      const segs = [];
      let total = 0;
      for (let i = 0; i < pts.length - 1; i++) {
        const d = Math.hypot(pts[i + 1][0] - pts[i][0], pts[i + 1][1] - pts[i][1]);
        segs.push(d);
        total += d;
      }
      if (total < 1e-6) return;

      /* Place animated particles evenly along the loop */
      for (let j = 0; j < count; j++) {
        let u = (j / count + (reverseDir ? 1 - phaseOffset : phaseOffset)) % 1.0;
        let dist = u * total;
        let px = pts[0][0], py = pts[0][1];
        for (let i = 0; i < segs.length; i++) {
          if (dist <= segs[i] || i === segs.length - 1) {
            const t = segs[i] > 1e-6 ? dist / segs[i] : 0;
            px = pts[i][0] + (pts[i + 1][0] - pts[i][0]) * t;
            py = pts[i][1] + (pts[i + 1][1] - pts[i][1]) * t;
            break;
          }
          dist -= segs[i];
        }
        this.dot(px, py, 0.052, color);
      }
    }

    hexAlpha(hex, alpha) {
      if (!hex || hex[0] !== "#") return hex;
      const r = parseInt(hex.slice(1, 3), 16);
      const g = parseInt(hex.slice(3, 5), 16);
      const b = parseInt(hex.slice(5, 7), 16);
      return `rgba(${r},${g},${b},${alpha})`;
    }

    /* Render static schematic elements once into offscreen cache */
    ensureStaticLayer(vbusStr, polePairs, theme) {
      const key = `${this.canvas.width}x${this.canvas.height}|${this.zoom.toFixed(4)}|${this.panX.toFixed(1)}|${this.panY.toFixed(1)}|${theme.bg}|${vbusStr}|${polePairs}`;
      if (this._staticKey === key) return;
      this._staticKey = key;

      this.staticCanvas.width = this.canvas.width;
      this.staticCanvas.height = this.canvas.height;
      const savedCtx = this.ctx;
      const c = this.staticCtx;
      this.ctx = c;
      c.setTransform(this.dpr, 0, 0, this.dpr, 0, 0);
      c.clearRect(0, 0, this.w, this.h);

      /* Static Power Rails & Battery */
      const XB = G.XB, YT = G.Y_TOP, YB = G.Y_BOT;
      this.line(XB, 1.6, XB, YT, theme.wire, 2.4);
      this.line(XB, YT, G.X_LEG[2], YT, theme.wire, 2.4);
      this.line(XB, YB, XB, 1.42, theme.wire, 2.4);
      this.line(XB, YB, XB, YB - 0.12, theme.wire, 2.4);
      this.dot(XB, YB, 0.04, theme.wire);
      this.ground(XB, YB - 0.12, theme.wire);

      this.line(XB - 0.22, 1.6, XB + 0.22, 1.6, theme.wire, 2.8);
      this.line(XB - 0.11, 1.42, XB + 0.11, 1.42, theme.wire, 5.4);
      this.text(vbusStr, XB + 0.22, YT + 0.24, 17, theme.wire, { math: true, bold: true });
      this.text("+", XB + 0.3, 1.74, 17, theme.wire, { bold: true });

      const topSbc = G.SBC_C[1] + G.SBC_L * 0.5;
      this.line(G.SBC_C[0], YT, G.SBC_C[0], topSbc, theme.wire, 2.1);
      this.dot(G.SBC_C[0], YT, 0.045, theme.wire);
      this.text("Vs", G.SBC_C[0] + 0.2, 2.6, 15, theme.noteGray, { math: true, italic: true });

      const xv = -4.85;
      this.dot(xv, YT, 0.04, theme.wire);
      this.resistor(xv, YT, xv, 2.55, theme.wire, 4, 0.048, 1.9);
      this.resistor(xv, 2.55, xv, 2.25, theme.wire, 4, 0.048, 1.9);
      this.ground(xv, 2.25, theme.wire, 0.14);
      this.dot(xv, 2.55, 0.035, theme.wire);
      this.line(xv, 2.55, xv - 0.13, 2.55, theme.wire, 1.9);
      this.netFlag(xv - 0.13, 2.55, "Vbat", -1, theme, true);

      const xs0 = -5.52, xs1 = -5.92;
      this.line(G.X_LEG[2], YB, xs0, YB, theme.wire, 2.4);
      this.cableH(XB, xs1, YB, G.X_V, theme.wire, 2.4, 0.065);
      this.dot(xs0, YB, 0.04, theme.wire);
      this.dot(xs1, YB, 0.04, theme.wire);

      /* Static Logic Labels & Gate Drive Bus Slash/Caption */
      const logicNames = ["5 V", "SPI", "6×PWM", "CSO"];
      for (let i = 0; i < 4; i++) {
        this.text(logicNames[i], G.X_V[i] + 0.11, -0.45, 13.5, theme.noteGray, { rot: Math.PI / 2 });
      }
      const xSbcR = G.SBC_C[0] + G.SBC_L * 0.5;
      const xGateEnd = G.X_LEG[0] - 0.42;
      const xGateMid = (xSbcR + xGateEnd) * 0.5;
      this.text("6 gate drives", xGateMid, 1.28, 13, theme.noteGray);

      /* Static Inverter Vertical Leg Rails & Phase Labels */
      const hLead = 0.45 * G.SQ;
      for (let p = 0; p < 3; p++) {
        const xl = G.X_LEG[p];
        this.line(xl, YT, xl, G.Y_HS + hLead, theme.wire, 2.4);
        this.line(xl, G.Y_HS - hLead, xl, G.Y_LS + hLead, theme.wire, 2.4);
        this.line(xl, G.Y_LS - hLead, xl, YB, theme.wire, 2.4);
        if (p < 2) {
          this.dot(xl, YT, 0.04, theme.wire);
          this.dot(xl, YB, 0.04, theme.wire);
        }
        this.dot(xl, G.Y_PH[p], 0.045, theme.wire);
        this.text(PHASES[p], xl + 0.13, G.Y_PH[p] + 0.12, 16, theme.wire, { math: true, italic: true });
      }

      /* NTC Thermistor on heatsink */
      const yNtc = -0.45;
      this.text("5 V", -3.67, yNtc, 12, theme.noteGray);
      this.resistor(-3.53, yNtc, -3.17, yNtc, theme.wire, 5, 0.045, 1.8);
      this.line(-3.17, yNtc, -3.01, yNtc, theme.wire, 1.8);
      c.fillStyle = theme.compFill;
      c.strokeStyle = theme.wire;
      c.lineWidth = this.lw(1.9);
      c.fillRect(this.px(-3.01), this.py(yNtc + 0.07), this.ps(0.36), this.ps(0.14));
      c.strokeRect(this.px(-3.01), this.py(yNtc + 0.07), this.ps(0.36), this.ps(0.14));
      this.line(-3.05, yNtc - 0.13, -2.61, yNtc + 0.12, theme.wire, 1.5);
      this.line(-2.61, yNtc + 0.12, -2.69, yNtc + 0.12, theme.wire, 1.5);
      this.line(-2.65, yNtc, -2.50, yNtc, theme.wire, 1.8);
      this.line(-2.50, yNtc, -2.50, yNtc - 0.15, theme.wire, 1.8);
      this.ground(-2.50, yNtc - 0.15, theme.wire, 0.13);
      this.text("NTC", -2.83, yNtc + 0.23, 13, theme.cDemag, { bold: true });
      this.text("−t°", -2.83, yNtc - 0.23, 11, theme.noteGray);
      this.dot(-3.12, yNtc, 0.032, theme.wire);
      this.polyline([[-3.12, yNtc], [-3.12, -0.78], [-3.03, -0.78]], theme.wire, 1.7);
      this.netFlag(-3.03, -0.78, "Tntc", 1, theme, true);

      /* Virtual Neutral V_n (with Cn filter cap) & Phase Dividers */
      const xVnIn = -0.78;
      const xn = -0.24;
      const xCn = 0.08;
      const ysVn = [-0.3, -0.55, -0.8];
      for (let p = 0; p < 3; p++) {
        const xt = G.X_TAP[p];
        const y = ysVn[p];
        const cruces = G.X_TAP.filter((_, q) => q > p);
        this.cableH(xt, xVnIn, y, cruces, theme.wire, 1.8, 0.055);
        this.dot(xt, y, 0.033, theme.wire);
        this.resistor(xVnIn, y, xn, y, theme.wire, 6, 0.045, 1.8);
        if (p > 0) {
          this.dot(xn, y, 0.033, theme.wire);
        }
      }
      const yn = ysVn[2];
      const yBus = -3.82;
      this.line(xn, ysVn[0], xn, yn, theme.wire, 1.9);
      this.resistor(xn, yn, xn, yn - 0.42, theme.wire, 5, 0.045, 1.8);
      this.ground(xn, yn - 0.42, theme.wire, 0.14);
      this.line(xn, yn, G.X_BUS, yn, theme.wire, 1.9);
      this.dot(xCn, yn, 0.035, theme.wire);
      this.capV(xCn, yn, yn - 0.42, theme.wire, 0.19);
      this.ground(xCn, yn - 0.42, theme.wire, 0.14);
      this.line(G.X_BUS, yn, G.X_BUS, yBus, theme.wire, 1.9);
      this.line(G.X_BUS, yBus, G.X_VN, yBus, theme.wire, 1.9);
      this.cableV(G.X_VN, yBus, G.Y_CMP[0] + 0.17, G.Y_CMP, theme.wire, 1.9, 0.06);
      this.text("3×10kΩ", (xVnIn + xn) * 0.5, ysVn[0] + 0.16, 12, theme.wire, { mono: true, bold: true });
      this.text("3.3kΩ", xn - 0.30, yn - 0.20, 11, theme.wire, { mono: true });
      this.text("470nF", xCn, yn + 0.16, 11.5, theme.customBlue, { mono: true, bold: true });
      this.text("Vn / BEMF_REF (virtual neutral)", (G.X_VN + G.X_BUS) * 0.5, -3.66, 12, theme.noteGray, { math: true });

      /* 3 Phase-Voltage Dividers -> ADC */
      const xDivIn = 0.62;
      const xDivOut = 1.18;
      const xDivNode = 1.24;
      const xDivFlag = 1.40;
      for (let p = 0; p < 3; p++) {
        const xt = G.X_TAP[p];
        const y = G.Y_DIV[p];
        const cruces = [...G.X_TAP.filter((_, q) => q > p), G.X_BUS];
        this.cableH(xt, xDivIn, y, cruces, theme.wire, 1.8, 0.055);
        this.resistor(xDivIn, y, xDivOut, y, theme.wire, 6, 0.045, 1.8);
        this.resistor(xDivNode, y, xDivNode, y - 0.36, theme.wire, 5, 0.045, 1.8);
        this.line(xDivOut, y, xDivFlag, y, theme.wire, 1.8);
        this.ground(xDivNode, y - 0.36, theme.wire, 0.14);
        this.dot(xDivNode, y, 0.033, theme.wire);
        this.netFlag(xDivFlag, y, "V" + PHASES[p], 1, theme, true);
        if (p === 0) {
          this.text("Rd1", (xDivIn + xDivOut) * 0.5, y + 0.16, 12, theme.wire, { math: true, italic: true });
          this.text("Rd2", xDivNode + 0.25, y - 0.2, 12, theme.wire, { math: true, italic: true });
        }
      }

      /* Static Passive Comparator Networks (RC dividers, pull-ups, grounds, labels) */
      const xRserIn = -1.96;
      const xRdiv = -2.62;
      const xCfilt = -3.14;
      const xCmpR = -3.50;
      const xPull = -4.12;
      const xCout = -4.72;
      for (let p = 0; p < 3; p++) {
        const y0 = G.Y_CMP[p];
        const yo = y0 + 0.08;
        const xt = G.X_TAP[p];
        this.line(xt, y0, xt, G.Y_DIV[p], theme.wire, 1.9);
        this.resistor(xRserIn, y0, xRdiv, y0, theme.wire, 6, 0.048, 1.9);
        this.resistor(xRdiv, y0, xRdiv, y0 - 0.38, theme.wire, 5, 0.045, 1.9);
        this.line(xRdiv, y0, xCfilt, y0, theme.wire, 1.9);
        this.capV(xCfilt, y0, y0 - 0.38, theme.wire, 0.19);
        this.line(xCfilt, y0, xCmpR, y0, theme.wire, 1.9);
        this.line(xCmpR, y0 + 0.17, G.X_VN, y0 + 0.17, theme.wire, 1.7);
        if (p > 0) {
          this.dot(G.X_VN, y0 + 0.17, 0.032, theme.wire);
        }
        this.resistor(xPull, yo, xPull, yo + 0.36, theme.wire, 5, 0.045, 1.8);
        this.text("5 V", xPull, yo + 0.45, 11.5, theme.noteGray);
        this.capV(xCout, yo, yo - 0.38, theme.wire, 0.19);
        this.ground(xRdiv, y0 - 0.38, theme.wire, 0.14);
        this.ground(xCfilt, y0 - 0.38, theme.wire, 0.14);
        this.ground(xCout, yo - 0.38, theme.wire, 0.14);
        this.dot(xRdiv, y0, 0.033, theme.wire);
        this.dot(xCfilt, y0, 0.033, theme.wire);

        if (p === 0) {
          this.text("10kΩ", (xRserIn + xRdiv) * 0.5, y0 + 0.15, 11, theme.wire, { mono: true });
          this.text("10kΩ", xRdiv + 0.31, y0 - 0.21, 10.5, theme.wire, { mono: true });
          this.text("68nF", (xCfilt + xRdiv) * 0.5, y0 - 0.21, 10.5, theme.customBlue, { mono: true, bold: true });
          this.text("LM339", xCmpR - 0.18, y0 + 0.43, 10.5, theme.noteGray, { mono: true, bold: true });
          this.text("10kΩ", xPull + 0.28, yo + 0.23, 10.5, theme.wire, { mono: true });
          this.text("1kΩ", (xPull + xCout) * 0.5, yo + 0.15, 10.5, theme.wire, { mono: true });
          this.text("1nF", xCout + 0.24, yo - 0.21, 10.5, theme.noteGray, { mono: true });
        }
      }

      /* MCU ADC Net Flags */
      const xMcuL = G.MCU_C[0] - G.MCU_L * 0.5 - 0.12;
      const adcNames = ["Va", "Vb", "Vc", "Vbat", "Tntc"];
      for (let i = 0; i < adcNames.length; i++) {
        const y = G.Y_FLAG[i];
        this.line(xMcuL - 0.06, y, xMcuL, y, theme.cAdc, 1.7);
        this.netFlag(xMcuL - 0.06, y, adcNames[i], 1, theme, false);
      }
      this.text("ADC", xMcuL - 0.34, G.Y_FLAG[0] + 0.26, 13, theme.cAdc, { bold: true });

      /* Static IC Packages & Motor Iron Structure */
      this.drawSbc(theme);
      this.drawMcuStatic(theme);
      this.drawMotorStatic(polePairs, theme);

      this.ctx = savedCtx;
    }

    render(st, theme, anim) {
      this.resizeIfNeeded();
      const c = this.ctx;
      c.fillStyle = theme.bg;
      c.fillRect(0, 0, this.w, this.h);

      /* Use anti-aliased visual sector & PWM state when provided by 60 FPS animator */
      const sec = anim && typeof anim.visSector === "number" ? anim.visSector : (st ? st.sector % 6 : 0);
      const stageEn = st ? st.stageEn : 0;
      const pwmState = anim && typeof anim.visPwmState === "number" ? anim.visPwmState : (st ? st.pwmState : 0);
      const [hPh, lPh, fPh] = STEPS[sec];
      const activeCol = theme.stepColors[sec];
      const hsOn = stageEn && pwmState === 1;
      const fwOn = stageEn && (pwmState === 2 || pwmState === 3);
      const iAbs = st ? Math.abs(st.iDc) : 0;

      /* ── 1. Current Loop Highlight (behind wires) ───────────────────── */
      if (stageEn && (hsOn || fwOn)) {
        const xh = G.X_LEG[hPh], xl = G.X_LEG[lPh];
        const yh = G.Y_PH[hPh], yl = G.Y_PH[lPh];
        const xt = G.X_TERM + 0.06;
        if (hsOn) {
          const ptsOn = [
            [G.XB, 1.6], [G.XB, G.Y_TOP], [xh, G.Y_TOP], [xh, yh], [xt, yh],
            [xt, yl], [xl, yl], [xl, G.Y_BOT], [G.XB, G.Y_BOT], [G.XB, 1.42],
          ];
          this.drawCurrentLoop(ptsOn, activeCol, anim.particlePhase, 18, st.iDc < 0);
        } else if (iAbs > 0.05 || (st && st.activeDuty > 1.0)) {
          const ptsFw = [
            [xh, G.Y_BOT], [xh, yh], [xt, yh], [xt, yl], [xl, yl], [xl, G.Y_BOT], [xh, G.Y_BOT],
          ];
          this.drawCurrentLoop(ptsFw, theme.cFw, anim.particlePhase, 10, st ? st.iDc < 0 : false);
        }
      }

      /* ── 2. Horizontal Phase Branches (drawn before terminal block) ─── */
      for (let p = 0; p < 3; p++) {
        const y = G.Y_PH[p];
        const cruces = [
          ...G.X_LEG.filter((x) => x > G.X_LEG[p]),
          ...G.X_TAP.filter((_, q) => q < p),
        ];
        const isFlt = stageEn && p === fPh;
        this.cableH(G.X_LEG[p], G.X_TERM, y, cruces, isFlt ? theme.wireDim : theme.wire, 2.4, 0.055);
      }

      /* ── 3. Blit Cached Static Schematic Layer (GPU-Composited) ─────── */
      const vbusStr = st ? `Vbat (${st.vbus.toFixed(1)}V)` : "Vbat";
      const polePairs = st ? st.polePairs || 7 : 7;
      this.ensureStaticLayer(vbusStr, polePairs, theme);
      c.drawImage(this.staticCanvas, 0, 0, this.w, this.h);

      /* ── 4. Dynamic Shunt, Logic Bus, Gate Drives & 6 MOSFETs ───────── */
      const YB = G.Y_BOT;
      const xs0 = -5.52, xs1 = -5.92;
      const shuntCol = hsOn ? activeCol : theme.wire;
      const botSbc = G.SBC_C[1] - G.SBC_L * 0.5;
      this.resistor(xs0, YB, xs1, YB, shuntCol, 6, 0.068, hsOn ? 3.4 : 2.4);
      this.line(xs0, YB, xs0, botSbc, shuntCol, 1.7);
      this.line(xs1, YB, xs1, botSbc, shuntCol, 1.7);
      this.text("Rsh 10mΩ", (xs0 + xs1) * 0.5, YB - 0.22, 13.5, shuntCol, { math: true, italic: true });

      const yTopLogic = botSbc;
      const yBotLogic = G.MCU_C[1] + G.MCU_L * 0.5 + 0.12;
      const logicDirs = [-1, 0, 1, -1];
      for (let i = 0; i < 4; i++) {
        const x = G.X_V[i];
        let lcol = theme.wire;
        let lw = 1.9;
        if (i === 1 && anim.spiFlash > 0.05) {
          lcol = theme.customBlue;
          lw = 2.6;
        } else if (i === 2 && stageEn) {
          lcol = activeCol;
          lw = 2.4;
        } else if (i === 3 && hsOn && iAbs > 0.15) {
          lcol = activeCol;
          lw = 2.5;
        }
        this.line(x, yTopLogic, x, yBotLogic, lcol, lw);
        if (logicDirs[i] !== 0) {
          this.drawTinyTri(x, -0.95, logicDirs[i] > 0 ? 0 : Math.PI, lcol);
        } else {
          this.drawTinyTri(x, -0.82, 0, lcol);
          this.drawTinyTri(x, -1.08, Math.PI, lcol);
        }
      }

      const xSbcR = G.SBC_C[0] + G.SBC_L * 0.5;
      const xGateEnd = G.X_LEG[0] - 0.42;
      const xGateMid = (xSbcR + xGateEnd) * 0.5;
      this.drawArrow(xSbcR, 1.5, xGateEnd, 1.5, stageEn ? activeCol : theme.wire, 3.8, 0.14);
      this.line(xGateMid - 0.05, 1.42, xGateMid + 0.05, 1.58, theme.wire, 1.9);

      for (let p = 0; p < 3; p++) {
        const xl = G.X_LEG[p];
        let hsMode = "off";
        let lsMode = "off";
        if (stageEn) {
          if (p === hPh) {
            hsMode = pwmState === 1 ? "on" : "off";
            lsMode = pwmState === 3 ? "on" : pwmState === 2 ? "diode" : "off";
          } else if (p === lPh) {
            lsMode = "on";
          }
        }
        const P = PHASES[p].toUpperCase();
        this.drawMosfet(xl, G.Y_HS, P + "⁺", true, hsMode, activeCol, theme);
        this.drawMosfet(xl, G.Y_LS, P + "⁻", false, lsMode, activeCol, theme);
      }

      /* ── 5. Dynamic BEMF Tap Highlights & Active Comparators ────────── */
      const xMcuR = G.MCU_C[0] + G.MCU_L * 0.5 + 0.12;
      const xRserIn = -1.96;
      const xCmpR = -3.50;
      const xCmpL = xCmpR - 0.44;
      const xPull = -4.12;
      const xCout = -4.72;
      const xDog = -5.22;
      const visComp = anim && anim.visComp ? anim.visComp : (st ? st.comp : [0, 0, 0]);
      for (let p = 0; p < 3; p++) {
        const y0 = G.Y_CMP[p];
        const yo = y0 + 0.08;
        const xt = G.X_TAP[p];
        const isFlt = stageEn && p === fPh;
        const tapCol = isFlt ? activeCol : theme.wire;
        const tapW = isFlt ? 2.9 : 2.0;

        this.line(xt, G.Y_PH[p], xt, y0, tapCol, tapW);
        this.line(xt, y0, xRserIn, y0, tapCol, tapW);
        this.dot(xt, G.Y_PH[p], 0.04, tapCol);
        this.dot(xt, y0, 0.034, tapCol);

        const compHigh = visComp[p] === 1;
        const outCol = compHigh ? theme.customBlue : theme.wire;
        const outW = compHigh ? 2.6 : 2.0;

        this.drawComparator(xCmpR, y0, compHigh, activeCol, isFlt ? anim.zcFlash : 0, theme);
        this.line(xCmpL, yo, xPull, yo, outCol, outW);
        this.resistor(xPull, yo, xCout, yo, outCol, 6, 0.046, outW);

        const yp = G.Y_PIN[p];
        this.polyline([[xCout, yo], [xDog, yo], [xDog, yp], [xMcuR, yp]], outCol, outW);
        this.dot(xPull, yo, 0.033, outCol);
        this.dot(xCout, yo, 0.033, outCol);

        this.text("z" + PHASES[p], (xCout + xDog) * 0.5, yo + 0.14, 16, compHigh ? theme.customBlue : theme.noteGray, {
          math: true,
          italic: true,
          bold: compHigh,
        });
      }

      /* ── 6. Dynamic MCU Sector Caption & Rotating BLDC Motor ────────── */
      this.drawMcuStatus(st, sec, theme);
      this.drawMotorDynamic(st, sec, theme, anim);

      /* Subtle zoom pill when zoomed in/out */
      if (Math.abs(this.zoom - 1.0) > 0.02 || Math.abs(this.panX) > 2 || Math.abs(this.panY) > 2) {
        const label = `${this.zoom.toFixed(1)}× · dbl-click reset`;
        c.save();
        c.font = '600 10.5px Consolas, monospace';
        const tw = c.measureText(label).width + 14;
        const bx = this.w - tw - 10;
        const by = this.h - 28;
        c.beginPath();
        c.roundRect(bx, by, tw, 20, 5);
        c.fillStyle = theme.tooltipBg;
        c.fill();
        c.fillStyle = theme.tooltipText;
        c.textAlign = "center";
        c.textBaseline = "middle";
        c.fillText(label, bx + tw * 0.5, by + 10);
        c.restore();
      }
    }

    drawTinyTri(x, y, rotRad, color) {
      const c = this.ctx;
      const r = this.ps(0.055);
      c.save();
      c.translate(this.px(x), this.py(y));
      c.rotate(rotRad);
      c.beginPath();
      c.moveTo(0, -r);
      c.lineTo(-r * 0.85, r * 0.8);
      c.lineTo(r * 0.85, r * 0.8);
      c.closePath();
      c.fillStyle = color;
      c.fill();
      c.restore();
    }
  }

  window.BldcSchematicRenderer = BldcSchematicRenderer;
})();
