/**
 * @file    Tools/SimServer/web/charts.js
 * @brief   Hardware GPU-accelerated (WebGL2 Instanced Anti-Aliased Shaders) +
 *          Web-Worker-fed 60 FPS bench-oscilloscope renderer.
 *
 *          All heavy numerical work (16 kHz PWM voltage synthesis & 3-phase
 *          switched RL + body-diode ODE integration) runs concurrently inside
 *          sim_worker.js on a background CPU thread. This renderer uploads the
 *          resulting pre-decimated polylines directly to the GPU via a single
 *          instanced WebGL2 draw call and composites cached typography + live
 *          cursor tooltips on a lightweight transparent 2D overlay canvas.
 */

(function () {
  "use strict";

  function formatTimebase(spanMs) {
    const perDivMs = spanMs / 10.0;
    if (perDivMs >= 1.0) return `${perDivMs.toFixed(2)} ms/div`;
    const perDivUs = perDivMs * 1000.0;
    if (perDivUs >= 1.0) return `${perDivUs >= 100 ? perDivUs.toFixed(0) : perDivUs.toFixed(1)} µs/div`;
    const perDivNs = perDivUs * 1000.0;
    return `${perDivNs >= 100 ? perDivNs.toFixed(0) : perDivNs.toFixed(1)} ns/div`;
  }

  /* Memoized CSS hex / rgba() -> normalized [r, g, b, a] float tuple */
  const COLOR_CACHE = new Map();
  function parseRgba(str) {
    let hit = COLOR_CACHE.get(str);
    if (hit) return hit;
    let out = [1, 1, 1, 1];
    if (typeof str === "string") {
      if (str[0] === "#") {
        const hex = str.length === 4
          ? str[1] + str[1] + str[2] + str[2] + str[3] + str[3]
          : str.slice(1, 7);
        const v = parseInt(hex, 16) || 0;
        out = [((v >> 16) & 255) / 255, ((v >> 8) & 255) / 255, (v & 255) / 255, 1.0];
      } else if (str.startsWith("rgba") || str.startsWith("rgb")) {
        const m = str.match(/[\d.]+/g);
        if (m && m.length >= 3) {
          out = [
            Number(m[0]) / 255,
            Number(m[1]) / 255,
            Number(m[2]) / 255,
            m.length >= 4 ? Number(m[3]) : 1.0,
          ];
        }
      }
    }
    COLOR_CACHE.set(str, out);
    return out;
  }

  /* WebGL2 GLSL 300 es Shaders */
  const VS_FILL = `#version 300 es
    uniform vec2 u_res;
    layout(location = 0) in vec2 a_pos;
    layout(location = 1) in vec4 a_col;
    out vec4 v_col;
    void main() {
      vec2 clip = vec2((a_pos.x / u_res.x) * 2.0 - 1.0, 1.0 - (a_pos.y / u_res.y) * 2.0);
      gl_Position = vec4(clip, 0.0, 1.0);
      v_col = a_col;
    }
  `;

  const FS_FILL = `#version 300 es
    precision highp float;
    in vec4 v_col;
    out vec4 outColor;
    void main() {
      outColor = v_col;
    }
  `;

  /* Instanced anti-aliased line segment shader (bypasses D3D11 1px gl.lineWidth limit) */
  const VS_LINE = `#version 300 es
    uniform vec2 u_res;
    layout(location = 0) in vec4 i_seg;
    layout(location = 1) in vec3 i_meta;
    layout(location = 2) in vec4 i_col;
    out vec4 v_col;
    out vec2 v_clip;
    out float v_py;
    out float v_edge;
    out float v_halfW;
    void main() {
      float endIdx = float(gl_VertexID >> 1);
      float side   = float((gl_VertexID & 1) * 2 - 1);
      vec2 p0 = i_seg.xy;
      vec2 p1 = i_seg.zw;
      vec2 d  = p1 - p0;
      float len = length(d);
      vec2 dir = (len > 1e-4) ? (d / len) : vec2(1.0, 0.0);
      vec2 nrm = vec2(-dir.y, dir.x);
      float halfW = max(0.45, i_meta.x * 0.5);
      float ext = halfW + 0.80;
      vec2 pos = mix(p0 - dir * 0.32, p1 + dir * 0.32, endIdx) + nrm * (side * ext);
      gl_Position = vec4((pos.x / u_res.x) * 2.0 - 1.0, 1.0 - (pos.y / u_res.y) * 2.0, 0.0, 1.0);
      v_col = i_col;
      v_clip = i_meta.yz;
      v_py = pos.y;
      v_edge = side * ext;
      v_halfW = halfW;
    }
  `;

  const FS_LINE = `#version 300 es
    precision highp float;
    in vec4 v_col;
    in vec2 v_clip;
    in float v_py;
    in float v_edge;
    in float v_halfW;
    out vec4 outColor;
    void main() {
      if (v_py < v_clip.x || v_py > v_clip.y) discard;
      float aa = 1.0 - smoothstep(v_halfW - 0.55, v_halfW + 0.70, abs(v_edge));
      outColor = vec4(v_col.rgb, v_col.a * aa);
    }
  `;

  function compileProgram(gl, vsSrc, fsSrc) {
    const compile = (type, src) => {
      const sh = gl.createShader(type);
      gl.shaderSource(sh, src);
      gl.compileShader(sh);
      if (!gl.getShaderParameter(sh, gl.COMPILE_STATUS)) {
        gl.deleteShader(sh);
        return null;
      }
      return sh;
    };
    const vs = compile(gl.VERTEX_SHADER, vsSrc);
    const fs = compile(gl.FRAGMENT_SHADER, fsSrc);
    if (!vs || !fs) return null;
    const prog = gl.createProgram();
    gl.attachShader(prog, vs);
    gl.attachShader(prog, fs);
    gl.linkProgram(prog);
    gl.deleteShader(vs);
    gl.deleteShader(fs);
    if (!gl.getProgramParameter(prog, gl.LINK_STATUS)) {
      gl.deleteProgram(prog);
      return null;
    }
    return prog;
  }

  /* Growable Float32Array staging buffer for zero-GC GPU uploads */
  class FloatStagingBuffer {
    constructor(initialFloats) {
      this.data = new Float32Array(initialFloats);
      this.len = 0;
    }
    reset() {
      this.len = 0;
    }
    ensure(extra) {
      if (this.len + extra <= this.data.length) return;
      let cap = this.data.length * 2;
      while (cap < this.len + extra) cap *= 2;
      const next = new Float32Array(cap);
      next.set(this.data.subarray(0, this.len));
      this.data = next;
    }
    pushSeg(x0, y0, x1, y1, widthPx, clipTop, clipBot, col, alphaMul = 1.0) {
      const dx = x1 - x0;
      const dy = y1 - y0;
      if (dx * dx + dy * dy < 1e-6) return;
      this.ensure(11);
      const d = this.data;
      let p = this.len;
      d[p++] = x0; d[p++] = y0; d[p++] = x1; d[p++] = y1;
      d[p++] = widthPx; d[p++] = clipTop; d[p++] = clipBot;
      d[p++] = col[0]; d[p++] = col[1]; d[p++] = col[2]; d[p++] = col[3] * alphaMul;
      this.len = p;
    }
    pushDashedH(x0, x1, y, dashPx, gapPx, widthPx, clipTop, clipBot, col) {
      const step = dashPx + gapPx;
      for (let x = x0; x < x1; x += step) {
        this.pushSeg(x, y, Math.min(x1, x + dashPx), y, widthPx, clipTop, clipBot, col);
      }
    }
    pushDashedV(x, y0, y1, dashPx, gapPx, widthPx, clipTop, clipBot, col) {
      const lo = Math.min(y0, y1);
      const hi = Math.max(y0, y1);
      const step = dashPx + gapPx;
      for (let y = lo; y < hi; y += step) {
        this.pushSeg(x, y, x, Math.min(hi, y + dashPx), widthPx, clipTop, clipBot, col);
      }
    }
    pushQuad(x0, y0, x1, y1, col) {
      this.ensure(36);
      const d = this.data;
      let p = this.len;
      const r = col[0], g = col[1], b = col[2], a = col[3];
      d[p++] = x0; d[p++] = y0; d[p++] = r; d[p++] = g; d[p++] = b; d[p++] = a;
      d[p++] = x1; d[p++] = y0; d[p++] = r; d[p++] = g; d[p++] = b; d[p++] = a;
      d[p++] = x1; d[p++] = y1; d[p++] = r; d[p++] = g; d[p++] = b; d[p++] = a;
      d[p++] = x0; d[p++] = y0; d[p++] = r; d[p++] = g; d[p++] = b; d[p++] = a;
      d[p++] = x1; d[p++] = y1; d[p++] = r; d[p++] = g; d[p++] = b; d[p++] = a;
      d[p++] = x0; d[p++] = y1; d[p++] = r; d[p++] = g; d[p++] = b; d[p++] = a;
      this.len = p;
    }
    pushDisc(cx, cy, radius, col) {
      const segs = 10;
      this.ensure(segs * 18);
      const d = this.data;
      let p = this.len;
      const r = col[0], g = col[1], b = col[2], a = col[3];
      for (let i = 0; i < segs; i++) {
        const a0 = (i / segs) * Math.PI * 2;
        const a1 = ((i + 1) / segs) * Math.PI * 2;
        d[p++] = cx; d[p++] = cy; d[p++] = r; d[p++] = g; d[p++] = b; d[p++] = a;
        d[p++] = cx + Math.cos(a0) * radius; d[p++] = cy + Math.sin(a0) * radius;
        d[p++] = r; d[p++] = g; d[p++] = b; d[p++] = a;
        d[p++] = cx + Math.cos(a1) * radius; d[p++] = cy + Math.sin(a1) * radius;
        d[p++] = r; d[p++] = g; d[p++] = b; d[p++] = a;
      }
      this.len = p;
    }
  }

  class BldcChartsRenderer {
    constructor(canvas, onZoomChange, glCanvas) {
      this.canvas = canvas;
      this.ctx = canvas.getContext("2d");
      this.glCanvas = glCanvas || null;
      this.onZoomChange = onZoomChange || null;
      this.w = 1;
      this.h = 1;
      this.dpr = 1;
      this.padL = 56;
      this.padR = 54;
      this.hoverX = -1;
      this.hoverY = -1;
      this.iPhaseMaxEma = 3.5;
      this.iDcMaxEma = 3.5;

      /* Latest Worker-synthesized oscilloscope frame */
      this.scopeData = null;
      this.scopeDirty = true;
      this._lastGpuTheme = null;
      this._lastGpuDemag = null;
      this._lastGpuW = 0;
      this._lastGpuH = 0;

      /* Cached static typography layer (channel titles & fixed voltage ticks) */
      this.staticLabelCanvas = document.createElement("canvas");
      this.staticLabelCtx = this.staticLabelCanvas.getContext("2d");
      this._staticLabelKey = "";

      /* Horizontal viewport [zoomStart, zoomEnd] in [0, 1] (up to 5000x zoom) */
      this.zoomStart = 0.0;
      this.zoomEnd = 1.0;
      this.minSpan = 1 / 5000;
      this.dragging = false;
      this.dragStartX = 0;
      this.dragOrigStart = 0;
      this.dragOrigEnd = 1;

      this.activeTrigLock = null;
      this.pwmPhasePanMs = 0.0;
      this.dragOrigPhasePanMs = 0.0;
      this.dragLockedSpanMs = 0.0;
      this.lastSpanMs = 1.0;
      this.lastBaseSpanMs = 1.0;
      this.lastPwmPeriodMs = 0.0625;

      /* Initialize WebGL2 Hardware GPU Pipeline */
      this.gl = null;
      this.gpuActive = false;
      this.gpuRendererName = "Canvas2D";
      this.lineStaging = new FloatStagingBuffer(11 * 12000);
      this.fillStaging = new FloatStagingBuffer(6 * 2048);
      this.initWebGL();

      this.bindInteractions();
    }

    initWebGL() {
      if (!this.glCanvas) return;
      let gl = null;
      try {
        gl = this.glCanvas.getContext("webgl2", {
          alpha: false,
          antialias: true,
          depth: false,
          stencil: false,
          preserveDrawingBuffer: true,
          powerPreference: "high-performance",
        });
      } catch (_) {
        gl = null;
      }
      if (!gl) return;

      const progFill = compileProgram(gl, VS_FILL, FS_FILL);
      const progLine = compileProgram(gl, VS_LINE, FS_LINE);
      if (!progFill || !progLine) return;

      this.gl = gl;
      this.progFill = progFill;
      this.progLine = progLine;
      this.uFillRes = gl.getUniformLocation(progFill, "u_res");
      this.uLineRes = gl.getUniformLocation(progLine, "u_res");

      /* VAO + VBO for filled triangles */
      this.vaoFill = gl.createVertexArray();
      this.vboFill = gl.createBuffer();
      gl.bindVertexArray(this.vaoFill);
      gl.bindBuffer(gl.ARRAY_BUFFER, this.vboFill);
      gl.enableVertexAttribArray(0);
      gl.vertexAttribPointer(0, 2, gl.FLOAT, false, 24, 0);
      gl.enableVertexAttribArray(1);
      gl.vertexAttribPointer(1, 4, gl.FLOAT, false, 24, 8);

      /* VAO + Instanced VBO for smooth anti-aliased line segments */
      this.vaoLine = gl.createVertexArray();
      this.vboLine = gl.createBuffer();
      gl.bindVertexArray(this.vaoLine);
      gl.bindBuffer(gl.ARRAY_BUFFER, this.vboLine);
      const stride = 44; /* 11 floats * 4 bytes */
      gl.enableVertexAttribArray(0);
      gl.vertexAttribPointer(0, 4, gl.FLOAT, false, stride, 0);
      gl.vertexAttribDivisor(0, 1);
      gl.enableVertexAttribArray(1);
      gl.vertexAttribPointer(1, 3, gl.FLOAT, false, stride, 16);
      gl.vertexAttribDivisor(1, 1);
      gl.enableVertexAttribArray(2);
      gl.vertexAttribPointer(2, 4, gl.FLOAT, false, stride, 28);
      gl.vertexAttribDivisor(2, 1);

      gl.bindVertexArray(null);
      gl.enable(gl.BLEND);
      gl.blendFunc(gl.SRC_ALPHA, gl.ONE_MINUS_SRC_ALPHA);

      this.vboFillCap = 0;
      this.vboLineCap = 0;
      this.gpuActive = true;
      this.gpuRendererName = "WebGL2";
      try {
        const dbg = gl.getExtension("WEBGL_debug_renderer_info");
        if (dbg) {
          const r = gl.getParameter(dbg.UNMASKED_RENDERER_WEBGL);
          if (r) this.gpuRendererName = String(r);
        }
      } catch (_) {}
    }

    /* Ingest pre-computed oscilloscope arrays from sim_worker.js */
    ingestWorkerScope(scope) {
      if (!scope) return;
      this.scopeData = scope;
      this.activeTrigLock = scope.activeTrigLock || null;
      if (!scope.empty) {
        this.lastSpanMs = scope.spanMs;
        this.lastPwmPeriodMs = scope.tPwmMs;
        const targetIph = Math.max(2.5, Math.ceil(scope.peakIph * 1.25));
        const targetIdc = Math.max(2.5, Math.ceil(scope.peakIdc * 1.25));
        this.iPhaseMaxEma += (targetIph - this.iPhaseMaxEma) * 0.16;
        this.iDcMaxEma += (targetIdc - this.iDcMaxEma) * 0.16;
      }
      this.scopeDirty = true;
    }

    getViewMetrics() {
      const rect = this.canvas.getBoundingClientRect();
      const w = rect.width || this.w || 680;
      return {
        plotX: this.padL,
        plotW: Math.max(80, w - this.padL - this.padR),
        pwmPhasePanMs: this.pwmPhasePanMs,
      };
    }

    getZoomFactor() {
      return 1.0 / Math.max(this.minSpan, this.zoomEnd - this.zoomStart);
    }

    setZoomWindow(zs, ze) {
      let s = Math.max(0.0, Math.min(1.0 - this.minSpan, zs));
      let e = Math.max(s + this.minSpan, Math.min(1.0, ze));
      if (e - s > 0.995) {
        s = 0.0;
        e = 1.0;
      }
      this.zoomStart = s;
      this.zoomEnd = e;
      this.scopeDirty = true;
      if (this.onZoomChange) this.onZoomChange(this.zoomStart, this.zoomEnd);
    }

    resetZoom() {
      this.pwmPhasePanMs = 0.0;
      this.activeTrigLock = null;
      this.setZoomWindow(0.0, 1.0);
    }

    snapZoomToDurationMs(targetSpanMs, st, alignToEdge) {
      if (!st || !(st.tBase1 > st.tBase0)) return;
      this.pwmPhasePanMs = 0.0;
      const baseSpan = st.tBase1 - st.tBase0;
      let fracSpan = Math.max(this.minSpan, Math.min(1.0, targetSpanMs / baseSpan));
      if (!alignToEdge) {
        /* Keep PWM preset strictly inside Sector 1 plateau (avoid 60/120 deg boundaries) */
        fracSpan = Math.min(fracSpan, 0.125);
      }
      const pwmPeriodMs = 1000.0 / (st.pwmFreq || 16000.0);

      let centerT = st.tBase0 + baseSpan * 0.25;
      if (alignToEdge) {
        const d = Math.max(0.1, Math.min(0.9, (st.activeDuty || 40) / 100.0));
        const cycIdx = Math.floor(centerT / pwmPeriodMs);
        centerT = (cycIdx + d) * pwmPeriodMs + 0.00014;
        if (centerT < st.tBase0 + targetSpanMs * 0.6 || centerT > st.tBase1 - targetSpanMs * 0.6) {
          centerT = st.tBase0 + baseSpan * 0.5;
        }
      }
      const centerFrac = (centerT - st.tBase0) / baseSpan;
      let zs = centerFrac - fracSpan * 0.5;
      let ze = centerFrac + fracSpan * 0.5;
      if (zs < 0) { ze -= zs; zs = 0; }
      if (ze > 1) { zs -= ze - 1; ze = 1; }
      this.setZoomWindow(zs, ze);
    }

    bindInteractions() {
      this.canvas.addEventListener(
        "wheel",
        (e) => {
          e.preventDefault();
          const rect = this.canvas.getBoundingClientRect();
          const mx = e.clientX - rect.left;
          const plotW = Math.max(80, rect.width - this.padL - this.padR);
          const cursorFrac = Math.max(0, Math.min(1, (mx - this.padL) / plotW));

          const curSpan = this.zoomEnd - this.zoomStart;
          const anchor = this.zoomStart + cursorFrac * curSpan;

          const factor = e.deltaY < 0 ? 1 / 1.28 : 1.28;
          let nextSpan = Math.max(this.minSpan, Math.min(1.0, curSpan * factor));
          if (nextSpan > 0.97 && e.deltaY > 0) nextSpan = 1.0;

          let ns = anchor - cursorFrac * nextSpan;
          let ne = ns + nextSpan;
          if (ns < 0) { ne -= ns; ns = 0; }
          if (ne > 1) { ns -= ne - 1; ne = 1; }
          this.setZoomWindow(ns, ne);
        },
        { passive: false }
      );

      this.canvas.addEventListener("mousedown", (e) => {
        if (e.button !== 0 || this.getZoomFactor() <= 1.02) return;
        this.dragging = true;
        this.dragStartX = e.clientX;
        this.dragOrigStart = this.zoomStart;
        this.dragOrigEnd = this.zoomEnd;
        this.dragOrigPhasePanMs = this.pwmPhasePanMs;
        this.dragLockedSpanMs = this.lastSpanMs;
        this.canvas.style.cursor = "grabbing";
      });

      window.addEventListener("mousemove", (e) => {
        const rect = this.canvas.getBoundingClientRect();
        if (this.dragging) {
          const plotW = Math.max(80, rect.width - this.padL - this.padR);
          const span = this.dragOrigEnd - this.dragOrigStart;
          const dxFrac = -((e.clientX - this.dragStartX) / plotW);
          if (this.activeTrigLock && this.dragLockedSpanMs > 0 && this.lastBaseSpanMs > 0) {
            const rawPhase = this.dragOrigPhasePanMs + dxFrac * this.dragLockedSpanMs;
            const tPwm = this.lastPwmPeriodMs;
            const cycShift = Math.trunc(rawPhase / tPwm);
            this.pwmPhasePanMs = rawPhase - cycShift * tPwm;
            const deltaFrac = (cycShift * tPwm) / this.lastBaseSpanMs;
            let ns = this.dragOrigStart + deltaFrac;
            let ne = this.dragOrigEnd + deltaFrac;
            if (ns < 0) { ne -= ns; ns = 0; }
            if (ne > 1) { ns -= ne - 1; ne = 1; }
            this.setZoomWindow(ns, ne);
            return;
          }
          const deltaFrac = dxFrac * span;
          let ns = this.dragOrigStart + deltaFrac;
          let ne = this.dragOrigEnd + deltaFrac;
          if (ns < 0) { ne -= ns; ns = 0; }
          if (ne > 1) { ns -= ne - 1; ne = 1; }
          this.setZoomWindow(ns, ne);
          return;
        }
        const mx = e.clientX - rect.left;
        const my = e.clientY - rect.top;
        if (mx >= 0 && mx <= rect.width && my >= 0 && my <= rect.height) {
          this.hoverX = mx;
          this.hoverY = my;
          this.canvas.style.cursor = this.getZoomFactor() > 1.02 ? "grab" : "crosshair";
        }
      });

      window.addEventListener("mouseup", () => {
        if (!this.dragging) return;
        this.dragging = false;
        this.canvas.style.cursor = this.getZoomFactor() > 1.02 ? "grab" : "crosshair";
      });

      this.canvas.addEventListener("mouseleave", () => {
        this.hoverX = -1;
        this.hoverY = -1;
      });

      this.canvas.addEventListener("dblclick", () => {
        this.resetZoom();
      });
    }

    resizeIfNeeded() {
      const dpr = Math.min(window.devicePixelRatio || 1, 1.5);
      const rect = this.canvas.getBoundingClientRect();
      const cw = Math.max(1, Math.round(rect.width * dpr));
      const ch = Math.max(1, Math.round(rect.height * dpr));
      if (this.canvas.width !== cw || this.canvas.height !== ch) {
        this.canvas.width = cw;
        this.canvas.height = ch;
        this.scopeDirty = true;
      }
      if (this.glCanvas && (this.glCanvas.width !== cw || this.glCanvas.height !== ch)) {
        this.glCanvas.width = cw;
        this.glCanvas.height = ch;
        this.scopeDirty = true;
      }
      this.dpr = dpr;
      this.w = rect.width;
      this.h = rect.height;
      this.ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    }

    computeLanes() {
      const padT = 10;
      const padB = 24;
      const availH = Math.max(200, this.h - padT - padB);
      const weights = [1.22, 1.22, 1.22, 0.56, 0.80, 1.18, 1.10];
      const gap = 8;
      const totalW = weights.reduce((a, b) => a + b, 0);
      const usableH = availH - gap * (weights.length - 1);
      const lanes = [];
      let curY = padT;
      for (let i = 0; i < weights.length; i++) {
        const lh = (weights[i] / totalW) * usableH;
        lanes.push({ y: curY, h: lh });
        curY += lh + gap;
      }
      return lanes;
    }

    /* Cache static channel names & fixed right-axis ticks onto an offscreen canvas */
    ensureStaticLabels(lanes, plotX, plotW, vbus, theme) {
      const key = `${this.canvas.width}x${this.canvas.height}|${theme.bg}|${vbus.toFixed(0)}`;
      if (this._staticLabelKey === key) return;
      this._staticLabelKey = key;

      this.staticLabelCanvas.width = this.canvas.width;
      this.staticLabelCanvas.height = this.canvas.height;
      const c = this.staticLabelCtx;
      c.setTransform(this.dpr, 0, 0, this.dpr, 0, 0);
      c.clearRect(0, 0, this.w, this.h);

      const phNames = ["a", "b", "c"];
      const yMinV = -0.36, yMaxV = 1.82;
      for (let p = 0; p < 3; p++) {
        const lane = lanes[p];
        const mapY = (val) => lane.y + lane.h - ((val - yMinV) / (yMaxV - yMinV)) * lane.h;
        c.font = 'italic 700 13px Cambria, Georgia, serif';
        c.fillStyle = theme.wire;
        c.textAlign = "right";
        c.textBaseline = "middle";
        c.fillText("v" + phNames[p], plotX - 12, mapY(0.5));

        c.font = 'italic 700 11.5px Cambria, Georgia, serif';
        c.fillStyle = theme.customBlue;
        c.fillText("z" + phNames[p], plotX - 12, mapY(1.54));

        c.font = '600 9.5px Consolas, monospace';
        c.fillStyle = theme.noteGray;
        c.textAlign = "left";
        c.fillText(`${vbus.toFixed(0)}V`, plotX + plotW + 5, mapY(1.0));
        if (p === 0) c.fillText("Vn", plotX + plotW + 5, mapY(0.5));
        c.fillText("0V", plotX + plotW + 5, mapY(0));
      }

      /* XOR labels */
      {
        const lane = lanes[3];
        const mapY = (v) => lane.y + lane.h - ((v + 0.18) / 1.38) * lane.h;
        c.font = '700 11.5px Inter, "Segoe UI", sans-serif';
        c.fillStyle = theme.wire;
        c.textAlign = "right";
        c.textBaseline = "middle";
        c.fillText("XOR", plotX - 10, lane.y + lane.h * 0.5);
        c.font = '600 9px Consolas, monospace';
        c.fillStyle = theme.noteGray;
        c.textAlign = "left";
        c.fillText("1", plotX + plotW + 6, mapY(1));
        c.fillText("0", plotX + plotW + 6, mapY(0));
      }

      /* Sector labels */
      {
        const lane = lanes[4];
        const mapY = (k) => lane.y + lane.h - ((k + 0.45) / 6.0) * lane.h;
        c.font = '700 11px Inter, "Segoe UI", sans-serif';
        c.fillStyle = theme.wire;
        c.textAlign = "right";
        c.textBaseline = "middle";
        c.fillText("Sector", plotX - 16, lane.y + lane.h * 0.5);
        c.font = '600 9px Consolas, monospace';
        c.fillStyle = theme.noteGray;
        c.textAlign = "right";
        for (let k = 0; k < 6; k += 2) c.fillText(String(k), plotX - 4, mapY(k));
        c.textAlign = "left";
        c.fillText("5", plotX + plotW + 6, mapY(5));
        c.fillText("0", plotX + plotW + 6, mapY(0));
      }

      /* Phase currents static titles */
      {
        const lane = lanes[5];
        c.font = 'italic 700 12px Cambria, Georgia, serif';
        c.fillStyle = theme.wire;
        c.textAlign = "right";
        c.textBaseline = "middle";
        c.fillText("i a,b,c", plotX - 10, lane.y + lane.h * 0.34);
        const tags = ["ia", "ib", "ic"];
        c.font = '700 9.5px Consolas, monospace';
        for (let p = 0; p < 3; p++) {
          c.fillStyle = theme.phaseColors[p];
          c.fillText(tags[p], plotX - 10 - (2 - p) * 14, lane.y + lane.h * 0.68);
        }
      }

      /* DC-link static title */
      {
        const lane = lanes[6];
        c.font = 'italic 700 12.5px Cambria, Georgia, serif';
        c.fillStyle = theme.wire;
        c.textAlign = "right";
        c.textBaseline = "middle";
        c.fillText("i dc", plotX - 12, lane.y + lane.h * 0.38);
      }
    }

    /* Append an interleaved [x0, val0, x1, val1, ...] polyline to GPU line staging */
    pushMappedPolyline(poly, mapY, widthPx, clipTop, clipBot, col) {
      const m = poly ? poly.length : 0;
      if (m < 4) return;
      const ls = this.lineStaging;
      let px = poly[0];
      let py = mapY(poly[1]);
      for (let i = 2; i < m; i += 2) {
        const nx = poly[i];
        const ny = mapY(poly[i + 1]);
        ls.pushSeg(px, py, nx, ny, widthPx, clipTop, clipBot, col);
        px = nx;
        py = ny;
      }
    }

    /* Render all grids, shaded zones, and 8 high-speed channels on the GPU via WebGL2 */
    renderGpuWaveforms(st, sc, lanes, plotX, plotW, topY, botY, isTrig, degStart, degEnd, vbus, theme, ctrl) {
      const gl = this.gl;
      const ls = this.lineStaging;
      const fs = this.fillStaging;
      ls.reset();
      fs.reset();

      const bgCol = parseRgba(theme.bg);
      const colGrid = parseRgba(theme.grid);
      const colGridMaj = parseRgba(theme.gridMajor);
      const colZcGuide = parseRgba(theme.zcGuide);
      const colVn = parseRgba(theme.vnLine);
      const colTrace = parseRgba(theme.cTrace);
      const colDemag = parseRgba(theme.cDemag);
      const colBlue = parseRgba(theme.customBlue);
      const colXor = parseRgba(theme.xorTrace);
      const colOc = parseRgba(theme.ocLine);
      const stepCols = theme.stepColors.map(parseRgba);
      const phCols = theme.phaseColors.map(parseRgba);

      const fullTop = 0.0;
      const fullBot = this.h;
      const spanMs = sc ? sc.spanMs : 1.0;

      /* 1. Vertical graticules */
      const useTimeGrat = !isTrig || spanMs < 0.35;
      if (!useTimeGrat && degEnd > degStart + 0.1) {
        const span = degEnd - degStart;
        const mapX = (deg) => plotX + ((deg - degStart) / span) * plotW;
        const secStep = span > 1000 ? 120 : 60;
        const firstSec = Math.ceil(degStart / secStep) * secStep;
        for (let d = firstSec; d < degEnd; d += secStep) {
          const x = mapX(d);
          if (x > plotX + 1 && x < plotX + plotW - 1) {
            ls.pushDashedV(x, topY, botY, 4, 4, 1.0, fullTop, fullBot, colGridMaj);
          }
        }
        if (span <= 740) {
          const xorBotY = lanes[3].y + lanes[3].h;
          const firstZc = Math.ceil((degStart - 30) / 60) * 60 + 30;
          for (let d = firstZc; d < degEnd; d += 60) {
            const x = mapX(d);
            if (x > plotX + 1 && x < plotX + plotW - 1) {
              ls.pushDashedV(x, topY, xorBotY, 2, 3, 1.0, fullTop, fullBot, colZcGuide);
            }
          }
        }
      } else {
        for (let k = 1; k < 10; k++) {
          const x = plotX + (k / 10) * plotW;
          ls.pushDashedV(x, topY, botY, 2, 4, 1.0, fullTop, fullBot, colGrid);
        }
      }

      /* 2. Lane L-frames */
      for (let i = 0; i < lanes.length; i++) {
        const ln = lanes[i];
        ls.pushSeg(plotX, ln.y, plotX, ln.y + ln.h, 1.0, fullTop, fullBot, colGridMaj);
        ls.pushSeg(plotX, ln.y + ln.h, plotX + plotW, ln.y + ln.h, 1.0, fullTop, fullBot, colGridMaj);
      }

      /* 3. Horizontal reference lines + waveforms when scope data is present */
      const yMinV = -0.36, yMaxV = 1.82;
      const invVbus = 1.0 / vbus;
      const vPolys = sc && !sc.empty ? [sc.polyVa, sc.polyVb, sc.polyVc] : null;
      const vRaw = sc && !sc.empty ? [sc.vA, sc.vB, sc.vC] : null;

      for (let p = 0; p < 3; p++) {
        const ln = lanes[p];
        const cTop = ln.y;
        const cBot = ln.y + ln.h;
        const mapY = (val) => ln.y + ln.h - ((val - yMinV) / (yMaxV - yMinV)) * ln.h;

        ls.pushSeg(plotX, mapY(0), plotX + plotW, mapY(0), 0.85, fullTop, fullBot, colGrid);
        ls.pushSeg(plotX, mapY(1.0), plotX + plotW, mapY(1.0), 0.85, fullTop, fullBot, colGrid);
        ls.pushDashedH(plotX, plotX + plotW, mapY(0.5), 4, 4, 1.0, fullTop, fullBot, colVn);

        if (vPolys && sc.vN >= 2) {
          this.pushMappedPolyline(vPolys[p], (v) => mapY(v * invVbus), 1.3, cTop, cBot, colTrace);

          if (ctrl.showDemag) {
            const bit = 1 << p;
            const xs = sc.vXs;
            const va = vRaw[p];
            const dm = sc.dm;
            let prevActive = false;
            let px = 0, py = 0;
            for (let i = 0; i < sc.vN; i++) {
              if ((dm[i] & bit) !== 0) {
                const sy = mapY(va[i] * invVbus);
                if (prevActive) ls.pushSeg(px, py, xs[i], sy, 2.6, cTop, cBot, colDemag);
                px = xs[i]; py = sy;
                prevActive = true;
              } else {
                prevActive = false;
              }
            }
          }

          /* Comparator digital trace za/zb/zc */
          const cBit = 1 << p;
          const xs = sc.vXs;
          const cmp = sc.cmp;
          let prevHi = (cmp[0] & cBit) !== 0 ? 1 : 0;
          let runX = xs[0];
          for (let i = 1; i < sc.vN; i++) {
            const hi = (cmp[i] & cBit) !== 0 ? 1 : 0;
            if (hi !== prevHi) {
              const yPrev = mapY(1.34 + 0.4 * prevHi);
              const yNext = mapY(1.34 + 0.4 * hi);
              ls.pushSeg(runX, yPrev, xs[i], yPrev, 2.0, cTop, cBot, colBlue);
              ls.pushSeg(xs[i], yPrev, xs[i], yNext, 2.0, cTop, cBot, colBlue);
              runX = xs[i];
              prevHi = hi;
            }
          }
          const yEnd = mapY(1.34 + 0.4 * prevHi);
          ls.pushSeg(runX, yEnd, xs[sc.vN - 1], yEnd, 2.0, cTop, cBot, colBlue);
        }
      }

      /* 4. XOR lane (shaded fill quads + step trace + ZC dots) */
      if (sc && !sc.empty && sc.vN >= 2) {
        const ln = lanes[3];
        const cTop = ln.y, cBot = ln.y + ln.h;
        const mapY = (v) => ln.y + ln.h - ((v + 0.18) / 1.38) * ln.h;
        const y0 = mapY(0), y1 = mapY(1), yMid = mapY(0.5);
        const xs = sc.vXs;
        const xr = sc.xr;
        let prev = xr[0];
        let runX = xs[0];
        for (let i = 1; i < sc.vN; i++) {
          if (xr[i] !== prev) {
            if (prev === 1) fs.pushQuad(runX, y1, xs[i], y0, colZcGuide);
            const yP = prev ? y1 : y0;
            const yN = xr[i] ? y1 : y0;
            ls.pushSeg(runX, yP, xs[i], yP, 2.0, cTop, cBot, colXor);
            ls.pushSeg(xs[i], yP, xs[i], yN, 2.0, cTop, cBot, colXor);
            fs.pushDisc(xs[i], yMid, 2.9, stepCols[sc.secArr[i] % 6]);
            runX = xs[i];
            prev = xr[i];
          }
        }
        if (prev === 1) fs.pushQuad(runX, y1, xs[sc.vN - 1], y0, colZcGuide);
        const yLast = prev ? y1 : y0;
        ls.pushSeg(runX, yLast, xs[sc.vN - 1], yLast, 2.0, cTop, cBot, colXor);
      }

      /* 5. Sector lane */
      if (sc && !sc.empty && sc.vN >= 2) {
        const ln = lanes[4];
        const cTop = ln.y, cBot = ln.y + ln.h;
        const mapY = (k) => ln.y + ln.h - ((k + 0.45) / 6.0) * ln.h;
        const xs = sc.vXs;
        const secArr = sc.secArr;
        let runStart = 0;
        let curSec = secArr[0] % 6;
        for (let i = 1; i <= sc.vN; i++) {
          const nextSec = i < sc.vN ? secArr[i] % 6 : -1;
          if (nextSec !== curSec) {
            const xA = xs[runStart];
            const xB = xs[Math.min(i, sc.vN - 1)];
            const yA = mapY(curSec);
            ls.pushSeg(xA, yA, xB, yA, 2.6, cTop, cBot, stepCols[curSec]);
            if (nextSec >= 0) {
              const yB = mapY(nextSec);
              if (Math.abs(nextSec - curSec) > 1) {
                ls.pushDashedV(xB, yA, yB, 3, 3, 2.2, cTop, cBot, stepCols[nextSec]);
              } else {
                ls.pushSeg(xB, yA, xB, yB, 2.4, cTop, cBot, stepCols[nextSec]);
              }
            }
            runStart = i;
            curSec = nextSec;
          }
        }
      }

      /* 6. Phase currents lane (i_a, i_b, i_c) */
      {
        const ln = lanes[5];
        const cTop = ln.y, cBot = ln.y + ln.h;
        const iMax = this.iPhaseMaxEma;
        const mapY = (val) => ln.y + ln.h * 0.5 - (val / iMax) * (ln.h * 0.44);
        ls.pushSeg(plotX, mapY(0), plotX + plotW, mapY(0), 1.0, fullTop, fullBot, colGridMaj);
        if (sc && !sc.empty && sc.cN >= 2) {
          this.pushMappedPolyline(sc.polyIa, mapY, 1.3, cTop, cBot, phCols[0]);
          this.pushMappedPolyline(sc.polyIb, mapY, 1.3, cTop, cBot, phCols[1]);
          this.pushMappedPolyline(sc.polyIc, mapY, 1.3, cTop, cBot, phCols[2]);
        }
      }

      /* 7. DC-link shunt current lane (i_dc) */
      {
        const ln = lanes[6];
        const cTop = ln.y, cBot = ln.y + ln.h;
        const iMax = this.iDcMaxEma;
        const yMin = -0.25 * iMax;
        const yMax = iMax * 1.12;
        const mapY = (val) => ln.y + ln.h - ((val - yMin) / (yMax - yMin)) * ln.h;
        ls.pushSeg(plotX, mapY(0), plotX + plotW, mapY(0), 0.9, fullTop, fullBot, colGridMaj);

        const ocThresh = st ? st.ocThresh : 15.0;
        if (ocThresh <= yMax * 1.15) {
          const yOc = mapY(ocThresh);
          if (yOc >= cTop && yOc <= cBot) {
            ls.pushDashedH(plotX, plotX + plotW, yOc, 4, 4, 1.1, cTop, cBot, colOc);
          }
        }

        if (sc && !sc.empty && sc.cN >= 2) {
          this.pushMappedPolyline(sc.polyIdc, mapY, 1.25, cTop, cBot, colTrace);
        }
      }

      /* Execute WebGL2 GPU Passes */
      gl.viewport(0, 0, this.glCanvas.width, this.glCanvas.height);
      gl.clearColor(bgCol[0], bgCol[1], bgCol[2], 1.0);
      gl.clear(gl.COLOR_BUFFER_BIT);

      if (fs.len >= 18) {
        gl.useProgram(this.progFill);
        gl.uniform2f(this.uFillRes, this.w, this.h);
        gl.bindVertexArray(this.vaoFill);
        gl.bindBuffer(gl.ARRAY_BUFFER, this.vboFill);
        const bytes = fs.len * 4;
        if (bytes > this.vboFillCap) {
          this.vboFillCap = Math.max(bytes, 32768);
          gl.bufferData(gl.ARRAY_BUFFER, this.vboFillCap, gl.DYNAMIC_DRAW);
        }
        gl.bufferSubData(gl.ARRAY_BUFFER, 0, fs.data.subarray(0, fs.len));
        gl.drawArrays(gl.TRIANGLES, 0, (fs.len / 6) | 0);
      }

      const instCount = (ls.len / 11) | 0;
      if (instCount > 0) {
        gl.useProgram(this.progLine);
        gl.uniform2f(this.uLineRes, this.w, this.h);
        gl.bindVertexArray(this.vaoLine);
        gl.bindBuffer(gl.ARRAY_BUFFER, this.vboLine);
        const bytes = ls.len * 4;
        if (bytes > this.vboLineCap) {
          this.vboLineCap = Math.max(bytes, 262144);
          gl.bufferData(gl.ARRAY_BUFFER, this.vboLineCap, gl.DYNAMIC_DRAW);
        }
        gl.bufferSubData(gl.ARRAY_BUFFER, 0, ls.data.subarray(0, ls.len));
        gl.drawArraysInstanced(gl.TRIANGLE_STRIP, 0, 4, instCount);
      }

      gl.bindVertexArray(null);
    }

    /* Fallback 2D polyline drawer if WebGL2 is unavailable */
    strokePoly2D(c, poly, mapY, color, lw) {
      if (!poly || poly.length < 4) return;
      c.beginPath();
      c.moveTo(poly[0], mapY(poly[1]));
      for (let i = 2; i < poly.length; i += 2) c.lineTo(poly[i], mapY(poly[i + 1]));
      c.strokeStyle = color;
      c.lineWidth = lw;
      c.stroke();
    }

    render2DFallback(c, st, sc, lanes, plotX, plotW, topY, botY, vbus, theme, ctrl) {
      c.fillStyle = theme.bg;
      c.fillRect(0, 0, this.w, this.h);
      for (let i = 0; i < lanes.length; i++) {
        const ln = lanes[i];
        c.strokeStyle = theme.gridMajor;
        c.lineWidth = 1;
        c.beginPath();
        c.moveTo(plotX, ln.y);
        c.lineTo(plotX, ln.y + ln.h);
        c.lineTo(plotX + plotW, ln.y + ln.h);
        c.stroke();
      }
      if (!sc || sc.empty) return;
      const invVbus = 1.0 / vbus;
      const vPolys = [sc.polyVa, sc.polyVb, sc.polyVc];
      for (let p = 0; p < 3; p++) {
        const ln = lanes[p];
        const mapY = (val) => ln.y + ln.h - ((val + 0.36) / 2.18) * ln.h;
        this.strokePoly2D(c, vPolys[p], (v) => mapY(v * invVbus), theme.cTrace, 1.25);
      }
      const lnI = lanes[5];
      const mapI = (v) => lnI.y + lnI.h * 0.5 - (v / this.iPhaseMaxEma) * (lnI.h * 0.44);
      this.strokePoly2D(c, sc.polyIa, mapI, theme.phaseColors[0], 1.25);
      this.strokePoly2D(c, sc.polyIb, mapI, theme.phaseColors[1], 1.25);
      this.strokePoly2D(c, sc.polyIc, mapI, theme.phaseColors[2], 1.25);
      const lnDc = lanes[6];
      const iMax = this.iDcMaxEma;
      const mapDc = (v) => lnDc.y + lnDc.h - ((v + 0.25 * iMax) / (1.37 * iMax)) * lnDc.h;
      this.strokePoly2D(c, sc.polyIdc, mapDc, theme.cTrace, 1.2);
    }

    render(st, theme, ctrl) {
      this.resizeIfNeeded();
      if (st && st.tBase1 > st.tBase0) this.lastBaseSpanMs = st.tBase1 - st.tBase0;

      const c = this.ctx;
      const plotX = this.padL;
      const plotW = Math.max(80, this.w - this.padL - this.padR);
      const lanes = this.computeLanes();
      const topY = lanes[0].y;
      const botY = lanes[lanes.length - 1].y + lanes[lanes.length - 1].h;

      const sc = this.scopeData;
      const isTrig = st ? st.triggered === 1 : true;
      const degStart = st && typeof st.degStart === "number" ? st.degStart : 0;
      const degEnd = st && typeof st.degEnd === "number" ? st.degEnd : 360;
      const t0Ms = sc ? sc.t0Ms : st && typeof st.tView0 === "number" ? st.tView0 : 0;
      const t1Ms = sc ? sc.t1Ms : st && typeof st.tView1 === "number" ? st.tView1 : 1;
      const vbus = Math.max(10, st ? st.vbus : 18.0);

      if (this.gpuActive) {
        const needGpu =
          this.scopeDirty ||
          this._lastGpuTheme !== theme.bg ||
          this._lastGpuDemag !== ctrl.showDemag ||
          this._lastGpuW !== this.canvas.width ||
          this._lastGpuH !== this.canvas.height;
        if (needGpu) {
          this.renderGpuWaveforms(st, sc, lanes, plotX, plotW, topY, botY, isTrig, degStart, degEnd, vbus, theme, ctrl);
          this.scopeDirty = false;
          this._lastGpuTheme = theme.bg;
          this._lastGpuDemag = ctrl.showDemag;
          this._lastGpuW = this.canvas.width;
          this._lastGpuH = this.canvas.height;
        }
        c.clearRect(0, 0, this.w, this.h);
      } else {
        this.render2DFallback(c, st, sc, lanes, plotX, plotW, topY, botY, vbus, theme, ctrl);
      }

      /* Blit cached static typography layer */
      this.ensureStaticLabels(lanes, plotX, plotW, vbus, theme);
      c.drawImage(this.staticLabelCanvas, 0, 0, this.w, this.h);

      /* Dynamic current-scale & sample-rate labels (only 6 text calls) */
      {
        const lnI = lanes[5];
        const iMax = this.iPhaseMaxEma;
        const mapY = (val) => lnI.y + lnI.h * 0.5 - (val / iMax) * (lnI.h * 0.44);
        c.font = '600 9.5px Consolas, monospace';
        c.fillStyle = theme.noteGray;
        c.textAlign = "left";
        c.textBaseline = "middle";
        c.fillText(`+${iMax.toFixed(1)}A`, plotX + plotW + 5, mapY(iMax));
        c.fillText("0A", plotX + plotW + 5, mapY(0));
        c.fillText(`-${iMax.toFixed(1)}A`, plotX + plotW + 5, mapY(-iMax));
      }
      {
        const lnDc = lanes[6];
        const iMax = this.iDcMaxEma;
        const yMin = -0.25 * iMax, yMax = iMax * 1.12;
        const mapY = (val) => lnDc.y + lnDc.h - ((val - yMin) / (yMax - yMin)) * lnDc.h;
        const dtS = sc && sc.dtS ? sc.dtS : 250e-9;
        const rateMhz = 1.0 / (dtS * 1e6);
        const rateLbl =
          rateMhz >= 1000
            ? `${(rateMhz / 1000).toFixed(1)}GS/s`
            : rateMhz >= 10
            ? `${rateMhz.toFixed(0)}MS/s`
            : `${rateMhz.toFixed(1)}MS/s`;
        c.font = '600 8.5px Consolas, monospace';
        c.fillStyle = theme.noteGray;
        c.textAlign = "right";
        c.textBaseline = "middle";
        c.fillText(rateLbl, plotX - 8, lnDc.y + lnDc.h * 0.72);

        c.font = '600 9.5px Consolas, monospace';
        c.textAlign = "left";
        c.fillText(`${iMax.toFixed(1)}A`, plotX + plotW + 5, mapY(iMax));
        c.fillText("0A", plotX + plotW + 5, mapY(0));
      }

      this.drawBottomAxis(c, plotX, plotW, botY, isTrig, degStart, degEnd, t0Ms, t1Ms, theme);

      if (
        !this.dragging &&
        sc &&
        !sc.empty &&
        sc.vN > 1 &&
        this.hoverX >= plotX &&
        this.hoverX <= plotX + plotW &&
        this.hoverY >= topY &&
        this.hoverY <= botY
      ) {
        this.drawCrosshairAndTooltip(c, sc, plotX, plotW, topY, botY, isTrig, degStart, degEnd, theme);
      }
    }

    pickDegreeStep(spanDeg) {
      if (spanDeg <= 2) return 0.5;
      if (spanDeg <= 8) return 1;
      if (spanDeg <= 25) return 5;
      if (spanDeg <= 70) return 15;
      if (spanDeg <= 160) return 30;
      if (spanDeg <= 450) return 60;
      if (spanDeg <= 850) return 120;
      return 180;
    }

    drawBottomAxis(c, x0, w, botY, isTrig, degStart, degEnd, t0Ms, t1Ms, theme) {
      c.font = '600 10px Consolas, monospace';
      c.fillStyle = theme.noteGray;
      c.textAlign = "center";
      c.textBaseline = "top";

      const spanMs = Math.max(1e-6, t1Ms - t0Ms);
      if (!isTrig || spanMs < 0.35) {
        if (spanMs < 0.015) {
          const spanNs = spanMs * 1e6;
          for (let k = 0; k <= 4; k++) {
            const ns = (k / 5) * spanNs;
            c.fillText(`${ns.toFixed(0)}`, x0 + (k / 5) * w, botY + 5);
          }
          c.textAlign = "right";
          c.fillStyle = theme.wire;
          c.fillText(`${spanNs.toFixed(0)} ns`, x0 + w + 46, botY + 5);
        } else if (spanMs < 1.5) {
          const spanUs = spanMs * 1e3;
          const dec = spanUs < 30 ? 1 : 0;
          for (let k = 0; k <= 4; k++) {
            const us = (k / 5) * spanUs;
            c.fillText(`${us.toFixed(dec)}`, x0 + (k / 5) * w, botY + 5);
          }
          c.textAlign = "right";
          c.fillStyle = theme.wire;
          c.fillText(`${spanUs.toFixed(dec)} µs`, x0 + w + 46, botY + 5);
        } else {
          for (let k = 0; k <= 5; k++) {
            const t = t0Ms + (k / 6) * spanMs;
            c.fillText(`${t.toFixed(1)}`, x0 + (k / 6) * w, botY + 5);
          }
          c.textAlign = "right";
          c.fillStyle = theme.wire;
          c.fillText(`${t1Ms.toFixed(1)} ms`, x0 + w + 48, botY + 5);
        }
        return;
      }

      const span = degEnd - degStart;
      const step = this.pickDegreeStep(span);
      const firstTick = Math.ceil(degStart / step) * step;
      for (let d = firstTick; d <= degEnd + 0.01; d += step) {
        const tx = x0 + ((d - degStart) / span) * w;
        if (tx < x0 - 4 || tx > x0 + w + 4) continue;
        c.textAlign = tx > x0 + w - 18 ? "right" : tx < x0 + 12 ? "left" : "center";
        c.fillText(step < 1 ? `${d.toFixed(1)}°` : `${Math.round(d)}°`, Math.min(tx, x0 + w), botY + 5);
      }
      c.font = 'italic 700 13px Cambria, Georgia, serif';
      c.fillStyle = theme.wire;
      c.textAlign = "left";
      c.fillText("θe", x0 + w + 10, botY + 3);
    }

    drawCrosshairAndTooltip(c, sc, x0, w, topY, botY, isTrig, degStart, degEnd, theme) {
      if (sc.vXs.length < 2 || sc.cN < 2) return;

      let lo = 0, hi = sc.vXs.length - 1;
      while (lo < hi) {
        const mid = (lo + hi) >> 1;
        if (sc.vXs[mid] < this.hoverX) lo = mid + 1;
        else hi = mid;
      }
      const vIdx = lo;
      const cIdx = Math.max(0, Math.min(sc.cN - 1, Math.round(((this.hoverX - x0) / w) * (sc.cN - 1))));
      const cx = this.hoverX;

      c.save();
      c.strokeStyle = theme.crosshair;
      c.lineWidth = 1.1;
      c.setLineDash([4, 3]);
      c.beginPath();
      c.moveTo(cx, topY);
      c.lineTo(cx, botY);
      c.stroke();
      c.restore();

      const spanMs = sc.t1Ms - sc.t0Ms;
      const dtUs = (sc.hoverT[cIdx] - sc.t0Ms) * 1000.0;
      const degPos = degStart + ((cx - x0) / w) * (degEnd - degStart);
      const timeLabel =
        spanMs < 0.015
          ? `Δt ${(dtUs * 1000).toFixed(0)} ns`
          : spanMs < 1.5
          ? `Δt ${dtUs.toFixed(2)} µs`
          : isTrig
          ? `θe ${degPos.toFixed(1)}°`
          : `t ${sc.hoverT[cIdx].toFixed(3)} ms`;

      const cb = sc.cmp[vIdx];
      const lines = [
        `${timeLabel}  ·  Sec ${sc.secArr[vIdx]}  ·  XOR=${sc.xr[vIdx]}`,
        `V: a=${sc.vA[vIdx].toFixed(2)}V  b=${sc.vB[vIdx].toFixed(2)}V  c=${sc.vC[vIdx].toFixed(2)}V`,
        `Z: [${cb & 1}, ${(cb >> 1) & 1}, ${(cb >> 2) & 1}]  (${(sc.nSamples || sc.cN).toLocaleString()} I-pts)`,
        `I: a=${sc.hoverIa[cIdx].toFixed(2)}A  b=${sc.hoverIb[cIdx].toFixed(2)}A  c=${sc.hoverIc[cIdx].toFixed(2)}A`,
        `Idc (shunt): ${sc.hoverIdc[cIdx].toFixed(2)}A`,
      ];

      c.font = '600 10.5px Consolas, monospace';
      const lineH = 14;
      let boxW = 0;
      for (const l of lines) boxW = Math.max(boxW, c.measureText(l).width);
      boxW += 16;
      const boxH = lines.length * lineH + 10;

      let bx = cx + 10;
      if (bx + boxW > x0 + w) bx = cx - boxW - 10;
      const by = Math.max(topY + 4, Math.min(botY - boxH - 4, this.hoverY - boxH * 0.5));

      c.beginPath();
      c.roundRect(bx, by, boxW, boxH, 6);
      c.fillStyle = theme.tooltipBg;
      c.fill();

      c.fillStyle = theme.tooltipText;
      c.textAlign = "left";
      c.textBaseline = "top";
      for (let i = 0; i < lines.length; i++) {
        c.fillText(lines[i], bx + 8, by + 6 + i * lineH);
      }
    }
  }

  window.BldcChartsRenderer = BldcChartsRenderer;
  window.BldcFormatTimebase = formatTimebase;
})();
