/**
 * @file    Tools/SimServer/web/sim_worker.js
 * @brief   Dedicated background Web Worker for concurrent SIL frame streaming,
 *          zero-copy IEEE-754 binary packet decoding (/api/frame), 16 kHz PWM
 *          voltage edge synthesis, and 3-phase switched RL + body-diode ODE
 *          integration. Keeps 100% of numerical physics & DSO decimation off
 *          the main UI / WebGL2 render thread for locked 60 FPS performance.
 */

/* eslint-env worker */
"use strict";

const STATE_NAMES = [
  "STANDSTILL",
  "IPD_SENSE",
  "ALIGN",
  "OPEN_LOOP",
  "RUNNING",
  "STALL",
  "FAULT",
];

const STEPS = [
  [0, 1, 2],
  [0, 2, 1],
  [1, 2, 0],
  [1, 0, 2],
  [2, 0, 1],
  [2, 1, 0],
];

const K = {
  T: 0, TH: 1, VBUS: 2, DUTY: 3,
  E: 4, IPH: 7, IDC: 10,
  EN: 11, SEC: 12, DM: 13, COMP: 14, XOR: 15,
};

const FET = {
  TD_ON: 13.1e-9,
  T_R: 4.5e-9,
  TD_OFF: 19.8e-9,
  T_F: 3.8e-9,
  COSS: 900e-12,
  QRR: 391e-9,
  TRR: 107e-9,
  LSIG: 1.5e-9,
  ZETA: 0.12,
};

const C_LEG = 2 * FET.COSS;
const Z0 = Math.sqrt(FET.LSIG / C_LEG);
const W0 = 1.0 / Math.sqrt(FET.LSIG * C_LEG);
const WD = W0 * Math.sqrt(1 - FET.ZETA * FET.ZETA);
const T_PEAK_RING = (Math.PI * 0.5) / WD;
const RING_NORM = Math.exp(-FET.ZETA * W0 * T_PEAK_RING);

const MAX_OVERVIEW_SAMPLES = 24000;
const MAX_ZOOM_SAMPLES = 45000;
const MAX_COLS = 4096;

/* Pre-allocated worker-local scratch buffers (zero GC churn in hot ODE loop) */
const cT = new Float64Array(MAX_COLS);
const cX = new Float32Array(MAX_COLS);
const cIa = new Float32Array(MAX_COLS);
const cIb = new Float32Array(MAX_COLS);
const cIc = new Float32Array(MAX_COLS);
const cIdc = new Float32Array(MAX_COLS);
const colA = new Float32Array(4 * MAX_COLS * 4);
const colMinI = new Int32Array(4 * MAX_COLS);
const colMaxI = new Int32Array(4 * MAX_COLS);
const _br = { k0: null, k1: null, f: 0, idx: 0 };

function ringWave(tauSec) {
  if (tauSec <= 0 || tauSec > 180e-9) return 0;
  return (Math.exp(-FET.ZETA * W0 * tauSec) * Math.sin(WD * tauSec)) / RING_NORM;
}

function mosfetVsd(iA) {
  return 0.68 + 0.1 * Math.log10(Math.max(Math.abs(iA), 0.01));
}

function mosfetDvOn(iA) {
  const ia = Math.min(50.0, Math.max(0.45, Math.abs(iA)));
  const irr = (2 * FET.QRR * (ia / 50.0)) / FET.TRR;
  return Z0 * irr;
}

function mosfetDvOff(iA) {
  const ia = Math.max(0.45, Math.abs(iA));
  return (FET.LSIG * ia) / FET.T_F;
}

function mosfetIrrPeak(iA) {
  const ia = Math.min(50.0, Math.max(0.25, Math.abs(iA)));
  return Math.min(4.0, (0.55 * FET.QRR * (ia / 50.0)) / FET.TRR);
}

function sampleKnot(knots, tMs, hint) {
  const n = knots.length;
  if (n === 0) return null;
  if (n === 1 || tMs <= knots[0][K.T]) {
    _br.k0 = knots[0]; _br.k1 = knots[0]; _br.f = 0; _br.idx = 0;
    return _br;
  }
  if (tMs >= knots[n - 1][K.T]) {
    _br.k0 = knots[n - 1]; _br.k1 = knots[n - 1]; _br.f = 0; _br.idx = n - 1;
    return _br;
  }

  let i = hint;
  if (i < 0 || i >= n - 1 || knots[i][K.T] > tMs) {
    let lo = 0, hi = n - 2;
    while (lo <= hi) {
      const mid = (lo + hi) >> 1;
      if (knots[mid][K.T] <= tMs && tMs <= knots[mid + 1][K.T]) {
        i = mid;
        break;
      }
      if (knots[mid][K.T] < tMs) lo = mid + 1;
      else hi = mid - 1;
    }
    if (i < 0 || i >= n - 1) i = Math.max(0, Math.min(n - 2, lo));
  } else {
    while (i < n - 2 && knots[i + 1][K.T] < tMs) i++;
  }

  const k0 = knots[i];
  const k1 = knots[i + 1];
  const dt = k1[K.T] - k0[K.T];
  _br.k0 = k0;
  _br.k1 = k1;
  _br.f = dt > 1e-9 ? Math.max(0, Math.min(1, (tMs - k0[K.T]) / dt)) : 0;
  _br.idx = i;
  return _br;
}

function evalVoltagesAtTime(tMs, st, knots, hint, showPwm, out) {
  const br = sampleKnot(knots, tMs, hint);
  const k0 = br.k0;
  const k1 = br.k1;
  const fi = k0[K.SEC] === k1[K.SEC] ? br.f : 0;

  const stageEn = k0[K.EN] === 1;
  const sec = (k0[K.SEC] | 0) % 6;
  const vbus = k0[K.VBUS] + (k1[K.VBUS] - k0[K.VBUS]) * fi;
  const duty = Math.max(0, Math.min(1, k0[K.DUTY] + (k1[K.DUTY] - k0[K.DUTY]) * fi));
  const iAvg = k0[K.IDC] + (k1[K.IDC] - k0[K.IDC]) * fi;
  const e0 = (k0[K.E] + (k1[K.E] - k0[K.E]) * fi) * 0.5;
  const e1 = (k0[K.E + 1] + (k1[K.E + 1] - k0[K.E + 1]) * fi) * 0.5;
  const e2 = (k0[K.E + 2] + (k1[K.E + 2] - k0[K.E + 2]) * fi) * 0.5;
  const dmMask = k0[K.DM] | 0;

  const fPwm = st.pwmFreq || 16000.0;
  const tPwmS = 1.0 / fPwm;
  const tDeadS = (st.deadTimeNs || 250) * 1e-9;
  const rds = st.rdsOn || 0.0027;
  const rsh = st.rShunt || 0.01;

  const tSec = tMs * 1e-3;
  const tauS = ((tSec % tPwmS) + tPwmS) % tPwmS;
  const tOnS = duty * tPwmS;

  const [hPh, lPh, fPh] = STEPS[sec];
  const vsd = mosfetVsd(iAvg);
  const vHighFlat = vbus - iAvg * rds;
  const vLowFlat = -iAvg * rds;
  const vLsOn = iAvg * (rds + rsh);
  const vLsFw = iAvg * rds;

  let vH = vHighFlat;
  let isHsOn = true;

  if (!stageEn) {
    isHsOn = false;
  } else if (!showPwm || duty >= 0.995) {
    vH = vHighFlat;
    isHsOn = true;
  } else if (duty <= 0.005) {
    vH = vLowFlat;
    isHsOn = false;
  } else {
    const t1Fall0 = FET.TD_OFF;
    const t1Fall1 = t1Fall0 + FET.T_F;
    const t1Rise0 = tDeadS + FET.TD_ON;
    const t1Rise1 = t1Rise0 + FET.T_R;
    const t2Fall0 = tOnS + FET.TD_OFF;
    const t2Fall1 = t2Fall0 + FET.T_F;
    const t2Rise0 = tOnS + tDeadS + FET.TD_ON;
    const t2Rise1 = t2Rise0 + FET.T_R;

    if (tauS < t1Fall0) {
      vH = vLowFlat; isHsOn = false;
    } else if (tauS < t1Fall1) {
      vH = vLowFlat + (-vsd - vLowFlat) * ((tauS - t1Fall0) / FET.T_F); isHsOn = false;
    } else if (tauS < t1Rise0) {
      vH = -vsd; isHsOn = false;
    } else if (tauS < t1Rise1) {
      vH = -vsd + (vHighFlat - -vsd) * ((tauS - t1Rise0) / FET.T_R); isHsOn = true;
    } else if (tauS < t2Fall0) {
      vH = vHighFlat + mosfetDvOn(iAvg) * ringWave(tauS - t1Rise1); isHsOn = true;
    } else if (tauS < t2Fall1) {
      vH = vHighFlat + (-vsd - vHighFlat) * ((tauS - t2Fall0) / FET.T_F); isHsOn = false;
    } else if (tauS < t2Rise0) {
      vH = -vsd - mosfetDvOff(iAvg) * ringWave(tauS - t2Fall1); isHsOn = false;
    } else if (tauS < t2Rise1) {
      vH = -vsd + (vLowFlat - -vsd) * ((tauS - t2Rise0) / FET.T_R); isHsOn = false;
    } else {
      vH = vLowFlat; isHsOn = false;
    }
  }

  const vL = isHsOn ? vLsOn : vLsFw;
  const eArr = [e0, e1, e2];
  let vF = 0.5 * vbus + eArr[fPh];
  if (stageEn) {
    if ((dmMask & (1 << fPh)) !== 0) {
      vF = (dmMask & 8) !== 0 ? vbus + vsd : -vsd;
    } else {
      const vn = 0.5 * (vH + vL - eArr[hPh] - eArr[lPh]);
      vF = Math.max(-vsd, Math.min(vbus + vsd, eArr[fPh] + vn));
    }
  }

  if (!stageEn) {
    for (let p = 0; p < 3; p++) {
      out.v[p] = Math.max(-vsd, Math.min(vbus + vsd, 0.5 * vbus + eArr[p]));
    }
  } else {
    out.v[hPh] = vH;
    out.v[lPh] = vL;
    out.v[fPh] = vF;
  }
  out.sec = sec;
  out.dmMask = dmMask;
  out.compBits = k0[K.COMP] | 0;
  out.xor = k0[K.XOR] | 0;
  return br.idx;
}

function buildVoltageTimeGrid(t0Ms, t1Ms, st, knots, showPwm) {
  const spanUs = (t1Ms - t0Ms) * 1000.0;
  const ts = [];
  if (spanUs <= 6.0) {
    const N = 840;
    for (let i = 0; i < N; i++) ts.push(t0Ms + (i / (N - 1)) * (t1Ms - t0Ms));
    return ts;
  }

  ts.push(t0Ms, t1Ms);
  const stride = Math.max(1, Math.floor(knots.length / 260));
  for (let i = 0; i < knots.length; i++) {
    const t = knots[i][K.T];
    if (t <= t0Ms || t >= t1Ms) continue;
    const isEdge = i > 0 && (knots[i][K.SEC] !== knots[i - 1][K.SEC] || knots[i][K.DM] !== knots[i - 1][K.DM]);
    if (isEdge) {
      ts.push(Math.max(t0Ms, t - 0.0002), t, Math.min(t1Ms, t + 0.0002));
    } else if (i % stride === 0) {
      ts.push(t);
    }
  }

  if (!showPwm) {
    ts.sort((a, b) => a - b);
    return ts;
  }

  const fPwm = st.pwmFreq || 16000.0;
  const tPwmMs = 1000.0 / fPwm;
  const tDeadMs = (st.deadTimeNs || 250) * 1e-6;
  const tdOnMs = FET.TD_ON * 1e3;
  const trMs = FET.T_R * 1e3;
  const tdOffMs = FET.TD_OFF * 1e3;
  const tfMs = FET.T_F * 1e3;
  const ringHalfMs = (Math.PI / WD) * 1e3;

  const firstCyc = Math.floor(t0Ms / tPwmMs);
  const lastCyc = Math.ceil(t1Ms / tPwmMs);
  const numCyc = lastCyc - firstCyc;
  const detailedRinging = spanUs <= 260.0;

  let hint = 0;
  const pushIfIn = (t) => { if (t > t0Ms && t < t1Ms) ts.push(t); };

  for (let c = firstCyc; c <= lastCyc; c++) {
    const base = c * tPwmMs;
    const br = sampleKnot(knots, Math.max(t0Ms, Math.min(t1Ms, base)), hint);
    hint = br.idx;
    if (!br.k0 || br.k0[K.EN] !== 1) continue;
    const d = br.k0[K.DUTY];
    if (d <= 0.005 || d >= 0.995) continue;

    const tOnMs = d * tPwmMs;
    const t1Rise0 = base + tDeadMs + tdOnMs;
    const t1Rise1 = t1Rise0 + trMs;
    const t2Fall0 = base + tOnMs + tdOffMs;
    const t2Fall1 = t2Fall0 + tfMs;
    const t2Rise0 = base + tOnMs + tDeadMs + tdOnMs;
    const t2Rise1 = t2Rise0 + trMs;

    if (detailedRinging) {
      pushIfIn(base + tdOffMs);
      pushIfIn(base + tdOffMs + tfMs);
      pushIfIn(t1Rise0);
      pushIfIn(t1Rise1);
      for (let r = 0.5; r <= 7.5; r += 0.5) pushIfIn(t1Rise1 + r * ringHalfMs);
      pushIfIn(t1Rise1 + 0.00022);
      pushIfIn((t1Rise1 + t2Fall0) * 0.5);
      pushIfIn(t2Fall0);
      pushIfIn(t2Fall1);
      for (let r = 0.5; r <= 7.5; r += 0.5) pushIfIn(t2Fall1 + r * ringHalfMs);
      pushIfIn(t2Rise0);
      pushIfIn(t2Rise1);
      pushIfIn((t2Rise1 + base + tPwmMs) * 0.5);
    } else if (numCyc <= 280) {
      pushIfIn(base + tdOffMs + tfMs);
      pushIfIn(t1Rise0);
      pushIfIn(t1Rise1);
      pushIfIn(t1Rise1 + ringHalfMs * 0.5);
      pushIfIn(t1Rise1 + 0.00025);
      pushIfIn(t2Fall0);
      pushIfIn(t2Fall1);
      pushIfIn(t2Fall1 + ringHalfMs * 0.5);
      pushIfIn(t2Rise0);
      pushIfIn(t2Rise1);
      pushIfIn(base + tPwmMs - 0.00001);
    } else if (numCyc <= 1600) {
      pushIfIn(t1Rise0);
      pushIfIn(t1Rise1);
      pushIfIn(t2Fall0);
      pushIfIn(t2Fall1);
    }
  }

  ts.sort((a, b) => a - b);
  const clean = [ts[0]];
  for (let i = 1; i < ts.length; i++) {
    if (ts[i] - clean[clean.length - 1] > 1e-8) clean.push(ts[i]);
  }
  return clean;
}

/* Pre-bucket dense voltage signal into compact interleaved [x, val, x, val, ...] Float32Array */
function buildDensePolyline(xArr, yArr, n, plotX, plotW, spanMs, tPwmMs) {
  if (n < 2) return new Float32Array(0);
  const pxPerPwm = plotW / Math.max(1e-6, spanMs / tPwmMs);
  const denseMode = pxPerPwm < 5.0 || n > 2400;
  if (!denseMode) {
    const out = new Float32Array(n * 2);
    for (let i = 0; i < n; i++) {
      out[i * 2] = xArr[i];
      out[i * 2 + 1] = yArr[i];
    }
    return out;
  }

  const cols = Math.max(240, Math.round(plotW * (pxPerPwm < 5.0 ? 1 : 2)));
  const invW = cols / Math.max(1, plotW);
  const tmp = new Float32Array(cols * 8);
  let ptr = 0;
  let curCol = -1;
  let colX = 0, vFirst = 0, vMin = 0, vMax = 0, vLast = 0;
  let minOrder = 0, maxOrder = 0;

  const flush = () => {
    if (curCol < 0) return;
    tmp[ptr++] = colX; tmp[ptr++] = vFirst;
    if (vMax - vMin > 1e-6) {
      if (minOrder <= maxOrder) {
        tmp[ptr++] = colX; tmp[ptr++] = vMin;
        tmp[ptr++] = colX; tmp[ptr++] = vMax;
      } else {
        tmp[ptr++] = colX; tmp[ptr++] = vMax;
        tmp[ptr++] = colX; tmp[ptr++] = vMin;
      }
      tmp[ptr++] = colX; tmp[ptr++] = vLast;
    }
  };

  for (let i = 0; i < n; i++) {
    let col = Math.floor((xArr[i] - plotX) * invW);
    if (col < 0) col = 0;
    else if (col >= cols) col = cols - 1;
    const v = yArr[i];
    if (col !== curCol) {
      flush();
      curCol = col;
      colX = plotX + ((col + 0.5) / cols) * plotW;
      vFirst = vMin = vMax = vLast = v;
      minOrder = maxOrder = i;
    } else {
      if (v < vMin) { vMin = v; minOrder = i; }
      if (v > vMax) { vMax = v; maxOrder = i; }
      vLast = v;
    }
  }
  flush();
  return tmp.slice(0, ptr);
}

function simulateSwitchedCurrents(t0Ms, t1Ms, plotX, plotW, st, knots, showPwm) {
  const spanMs = Math.max(1e-6, t1Ms - t0Ms);
  const spanS = spanMs * 1e-3;

  let dtS;
  if (spanS <= 20e-6) {
    dtS = Math.max(0.5e-9, spanS / 2000);
  } else if (spanS <= 400e-6) {
    dtS = Math.max(10e-9, spanS / MAX_ZOOM_SAMPLES);
  } else {
    dtS = Math.max(250e-9, spanS / MAX_OVERVIEW_SAMPLES);
  }

  const fPwm = st.pwmFreq || 16000.0;
  const tPwmS = 1.0 / fPwm;
  const tDeadS = (st.deadTimeNs || 250) * 1e-9;
  const rPh = (st.rPp || 0.367) * 0.5;
  const lPh = (st.lPp || 0.00018) * 0.5;
  const invL = 1.0 / lPh;
  const inv2L = 0.5 / lPh;
  const r2 = 2.0 * rPh;
  const rOverL = rPh * invL;
  const rds = st.rdsOn || 0.0027;
  const rsh = st.rShunt || 0.01;
  const tDeadOn = tDeadS + FET.TD_ON;
  const tRiseEnd = tDeadOn + FET.T_R;
  const tdOff = FET.TD_OFF;
  const tf = FET.T_F;
  const E_SCALE = 0.5;

  const kN = knots.length;
  const kLast = kN - 1;
  const kLast2 = Math.max(0, kN - 2);

  const preMs = Math.min(0.18, Math.max(0.0, t0Ms - knots[0][K.T]));
  const tStartMs = t0Ms - preMs;

  let kIdx = 0;
  if (kN > 1 && tStartMs > knots[0][K.T]) {
    if (tStartMs >= knots[kLast][K.T]) {
      kIdx = kLast2;
    } else {
      let lo = 0, hi = kLast2;
      while (lo <= hi) {
        const mid = (lo + hi) >> 1;
        if (knots[mid][K.T] <= tStartMs && tStartMs <= knots[mid + 1][K.T]) {
          kIdx = mid;
          break;
        }
        if (knots[mid][K.T] < tStartMs) lo = mid + 1;
        else hi = mid - 1;
      }
      if (kIdx < 0) kIdx = 0;
      if (kIdx > kLast2) kIdx = kLast2;
    }
  }

  let i0 = knots[kIdx][K.IPH];
  let i1 = knots[kIdx][K.IPH + 1];
  let i2 = knots[kIdx][K.IPH + 2];

  const nPre = preMs > 1e-6 ? Math.min(400, Math.ceil(preMs / 0.0005)) : 0;
  const preDtMs = nPre > 0 ? preMs / nPre : 0;
  const preDtS = preDtMs * 1e-3;

  const nSteps = Math.max(2, Math.ceil(spanS / dtS) + 1);
  const realDtMs = spanMs / (nSteps - 1);
  const realDtS = realDtMs * 1e-3;
  const invSpanW = plotW / spanMs;

  const pxPerPwmCyc = plotW / Math.max(1e-6, spanS * fPwm);
  const colDensity = pxPerPwmCyc < 5.0 ? 1 : 2;
  const colsTarget = Math.max(200, Math.min(MAX_COLS, Math.round(plotW * colDensity)));
  const cols = Math.min(nSteps, colsTarget);
  const colScale = cols / nSteps;

  const A = colA;
  const MI = colMinI;
  const XI = colMaxI;
  const S1 = MAX_COLS, S2 = 2 * MAX_COLS, S3 = 3 * MAX_COLS;

  let peakIph = 2.0;
  let peakIdc = 2.0;
  let curCol = -1;
  const totalIter = nPre + nSteps;

  let cachedK = -1;
  let sec = 0, hPh = 0, lPhIdx = 1, stageEn = false;
  let vsd0 = 0.7, vsd1 = 0.7, vsd2 = 0.7;
  let tOnS = 0.0, tFallStart = 0.0, tLsOn = 0.0, pwmMode = 0;
  let kT0 = 0.0, kInvDt = 0.0, sameSec = false;
  let vb0 = 0, vbD = 0, e00 = 0, e0D = 0, e10 = 0, e1D = 0, e20 = 0, e2D = 0;

  for (let iter = 0; iter < totalIter; iter++) {
    const isCapture = iter >= nPre;
    const capIdx = iter - nPre;
    const tMs = isCapture ? t0Ms + capIdx * realDtMs : tStartMs + iter * preDtMs;
    const hDtS = isCapture ? (capIdx === 0 ? 0.0 : realDtS) : preDtS;

    while (kIdx < kLast2 && knots[kIdx + 1][K.T] <= tMs) kIdx++;
    if (kIdx !== cachedK) {
      cachedK = kIdx;
      const k0 = knots[kIdx];
      const k1 = kIdx < kLast ? knots[kIdx + 1] : k0;
      const kDt = k1[K.T] - k0[K.T];
      sameSec = k0[K.SEC] === k1[K.SEC] && kDt > 1e-9;
      kT0 = k0[K.T];
      kInvDt = sameSec ? 1.0 / kDt : 0.0;
      stageEn = k0[K.EN] === 1;
      sec = (k0[K.SEC] | 0) % 6;
      const stp = STEPS[sec];
      hPh = stp[0];
      lPhIdx = stp[1];
      vb0 = k0[K.VBUS]; vbD = k1[K.VBUS] - vb0;
      e00 = k0[K.E] * E_SCALE;     e0D = k1[K.E] * E_SCALE - e00;
      e10 = k0[K.E + 1] * E_SCALE; e1D = k1[K.E + 1] * E_SCALE - e10;
      e20 = k0[K.E + 2] * E_SCALE; e2D = k1[K.E + 2] * E_SCALE - e20;
      let duty = k0[K.DUTY];
      if (duty < 0.0) duty = 0.0;
      else if (duty > 1.0) duty = 1.0;
      pwmMode = !showPwm || duty >= 0.995 ? 1 : duty <= 0.005 ? 2 : 0;
      tOnS = duty * tPwmS;
      tFallStart = tOnS + tdOff;
      tLsOn = tOnS + tDeadOn;
      vsd0 = mosfetVsd(i0);
      vsd1 = mosfetVsd(i1);
      vsd2 = mosfetVsd(i2);
    }

    let fi = 0.0;
    if (sameSec) {
      fi = (tMs - kT0) * kInvDt;
      if (fi < 0.0) fi = 0.0;
      else if (fi > 1.0) fi = 1.0;
    }

    let iShunt = 0.0;

    if (!stageEn) {
      if (hDtS > 0.0) {
        const dec = 1.0 - rOverL * hDtS;
        i0 *= dec; i1 *= dec; i2 *= dec;
      }
    } else {
      const vbus = vb0 + vbD * fi;
      const e0 = e00 + e0D * fi;
      const e1 = e10 + e1D * fi;
      const e2 = e20 + e2D * fi;

      let hGate = 1;
      let hsTurnOnDt = -1.0;
      let hsTurnOffDt = -1.0;

      if (pwmMode === 1) {
        hGate = 1;
      } else if (pwmMode === 2) {
        hGate = 2;
      } else {
        const tSec = tMs * 1e-3;
        const tauS = tSec - Math.floor(tSec * fPwm) * tPwmS;
        if (tauS < tDeadOn) {
          hGate = 0;
        } else if (tauS < tFallStart) {
          hGate = 1;
          hsTurnOnDt = tauS - tRiseEnd;
        } else if (tauS < tLsOn) {
          hGate = 0;
          hsTurnOffDt = tauS - (tFallStart + tf);
        } else {
          hGate = 2;
        }
      }

      let g0 = 0, g1 = 0, g2 = 0;
      if (hPh === 0) g0 = hGate; else if (hPh === 1) g1 = hGate; else g2 = hGate;
      if (lPhIdx === 0) g0 = 2; else if (lPhIdx === 1) g1 = 2; else g2 = 2;

      const lsR = rds + (hGate === 1 ? rsh : 0.0);

      let v0 = 0.0, v1 = 0.0, v2 = 0.0;
      let c0 = 0, c1 = 0, c2 = 0;
      let nCond = 0;

      if (g0 === 1) { v0 = vbus - i0 * rds; c0 = 1; nCond++; iShunt += i0; }
      else if (g0 === 2) { v0 = -i0 * lsR; c0 = 1; nCond++; }
      else if (i0 > 1e-4) { v0 = -vsd0; c0 = 1; nCond++; }
      else if (i0 < -1e-4) { v0 = vbus + vsd0; c0 = 1; nCond++; iShunt += i0; }

      if (g1 === 1) { v1 = vbus - i1 * rds; c1 = 1; nCond++; iShunt += i1; }
      else if (g1 === 2) { v1 = -i1 * lsR; c1 = 1; nCond++; }
      else if (i1 > 1e-4) { v1 = -vsd1; c1 = 1; nCond++; }
      else if (i1 < -1e-4) { v1 = vbus + vsd1; c1 = 1; nCond++; iShunt += i1; }

      if (g2 === 1) { v2 = vbus - i2 * rds; c2 = 1; nCond++; iShunt += i2; }
      else if (g2 === 2) { v2 = -i2 * lsR; c2 = 1; nCond++; }
      else if (i2 > 1e-4) { v2 = -vsd2; c2 = 1; nCond++; }
      else if (i2 < -1e-4) { v2 = vbus + vsd2; c2 = 1; nCond++; iShunt += i2; }

      const iH = hPh === 0 ? i0 : hPh === 1 ? i1 : i2;

      if (hDtS > 0.0) {
        if (nCond === 3) {
          const vn = (v0 + v1 + v2 - e0 - e1 - e2) * (1.0 / 3.0);
          const kStep = hDtS * invL;
          let n0 = i0 + kStep * (v0 - vn - rPh * i0 - e0);
          let n1 = i1 + kStep * (v1 - vn - rPh * i1 - e1);
          let n2 = i2 + kStep * (v2 - vn - rPh * i2 - e2);

          if (g0 === 0 && ((i0 > 0.0 && n0 <= 0.0) || (i0 < 0.0 && n0 >= 0.0))) {
            n0 = 0.0;
            const d = (n1 - n2) * 0.5; n1 = d; n2 = -d;
          } else if (g1 === 0 && ((i1 > 0.0 && n1 <= 0.0) || (i1 < 0.0 && n1 >= 0.0))) {
            n1 = 0.0;
            const d = (n2 - n0) * 0.5; n2 = d; n0 = -d;
          } else if (g2 === 0 && ((i2 > 0.0 && n2 <= 0.0) || (i2 < 0.0 && n2 >= 0.0))) {
            n2 = 0.0;
            const d = (n0 - n1) * 0.5; n0 = d; n1 = -d;
          }
          i0 = n0; i1 = n1; i2 = n2;
        } else if (nCond === 2) {
          const k2 = hDtS * inv2L;
          if (c0 && c1) {
            const ia = i0 + (v0 - v1 - r2 * i0 - (e0 - e1)) * k2;
            i0 = ia; i1 = -ia; i2 = 0.0;
          } else if (c0 && c2) {
            const ia = i0 + (v0 - v2 - r2 * i0 - (e0 - e2)) * k2;
            i0 = ia; i2 = -ia; i1 = 0.0;
          } else {
            const ib = i1 + (v1 - v2 - r2 * i1 - (e1 - e2)) * k2;
            i1 = ib; i2 = -ib; i0 = 0.0;
          }
        } else {
          i0 = 0.0; i1 = 0.0; i2 = 0.0;
        }
      }

      if (isCapture && showPwm) {
        const onWin = realDtS > 220e-9 ? realDtS * 1.05 : 220e-9;
        if (hsTurnOnDt >= -FET.T_R && hsTurnOnDt < onWin) {
          const dtR = hsTurnOnDt > 0.0 ? hsTurnOnDt : 0.0;
          const irr = mosfetIrrPeak(iH);
          const env = realDtS > 220e-9 ? 0.85 : Math.exp(-dtR / 38e-9) + 0.35 * ringWave(dtR);
          iShunt += irr * env;
        } else if (hsTurnOffDt >= 0.0 && hsTurnOffDt < 140e-9) {
          let iRing = Math.abs(iH) * 0.14;
          if (iRing > 1.2) iRing = 1.2;
          iShunt -= iRing * ringWave(hsTurnOffDt);
        }
      }
    }

    if (isCapture) {
      const col = cols === nSteps ? capIdx : (capIdx * colScale) | 0;
      if (col !== curCol) {
        curCol = col;
        let b = col << 2;
        A[b] = i0; A[b + 1] = i0; A[b + 2] = i0; A[b + 3] = i0;
        MI[col] = capIdx; XI[col] = capIdx;
        b = (S1 + col) << 2;
        A[b] = i1; A[b + 1] = i1; A[b + 2] = i1; A[b + 3] = i1;
        MI[S1 + col] = capIdx; XI[S1 + col] = capIdx;
        b = (S2 + col) << 2;
        A[b] = i2; A[b + 1] = i2; A[b + 2] = i2; A[b + 3] = i2;
        MI[S2 + col] = capIdx; XI[S2 + col] = capIdx;
        b = (S3 + col) << 2;
        A[b] = iShunt; A[b + 1] = iShunt; A[b + 2] = iShunt; A[b + 3] = iShunt;
        MI[S3 + col] = capIdx; XI[S3 + col] = capIdx;
      } else {
        let b = col << 2;
        if (i0 < A[b + 1]) { A[b + 1] = i0; MI[col] = capIdx; }
        if (i0 > A[b + 2]) { A[b + 2] = i0; XI[col] = capIdx; }
        A[b + 3] = i0;
        b = (S1 + col) << 2;
        if (i1 < A[b + 1]) { A[b + 1] = i1; MI[S1 + col] = capIdx; }
        if (i1 > A[b + 2]) { A[b + 2] = i1; XI[S1 + col] = capIdx; }
        A[b + 3] = i1;
        b = (S2 + col) << 2;
        if (i2 < A[b + 1]) { A[b + 1] = i2; MI[S2 + col] = capIdx; }
        if (i2 > A[b + 2]) { A[b + 2] = i2; XI[S2 + col] = capIdx; }
        A[b + 3] = i2;
        b = (S3 + col) << 2;
        if (iShunt < A[b + 1]) { A[b + 1] = iShunt; MI[S3 + col] = capIdx; }
        if (iShunt > A[b + 2]) { A[b + 2] = iShunt; XI[S3 + col] = capIdx; }
        A[b + 3] = iShunt;
      }
      cT[col] = tMs;
      cX[col] = plotX + (tMs - t0Ms) * invSpanW;
      cIa[col] = i0;
      cIb[col] = i1;
      cIc[col] = i2;
      cIdc[col] = iShunt;

      const a0 = i0 < 0 ? -i0 : i0;
      const a1 = i1 < 0 ? -i1 : i1;
      const a2 = i2 < 0 ? -i2 : i2;
      const mPh = a0 > a1 ? (a0 > a2 ? a0 : a2) : (a1 > a2 ? a1 : a2);
      if (mPh > peakIph) peakIph = mPh;
      const aS = iShunt < 0 ? -iShunt : iShunt;
      if (aS > peakIdc) peakIdc = aS;
    }
  }

  const nCols = curCol + 1;
  return { n: nCols, nSamples: nSteps, dtS: realDtS, peakIph, peakIdc };
}

function buildColumnPolyline(sig, n) {
  if (n < 2) return new Float32Array(0);
  const tmp = new Float32Array(n * 8);
  const off = sig * MAX_COLS;
  let ptr = 0;
  for (let col = 0; col < n; col++) {
    const slot = off + col;
    const b = slot << 2;
    const x = cX[col];
    tmp[ptr++] = x;
    tmp[ptr++] = colA[b];
    if (colA[b + 2] - colA[b + 1] > 1e-6) {
      if (colMinI[slot] <= colMaxI[slot]) {
        tmp[ptr++] = x; tmp[ptr++] = colA[b + 1];
        tmp[ptr++] = x; tmp[ptr++] = colA[b + 2];
      } else {
        tmp[ptr++] = x; tmp[ptr++] = colA[b + 2];
        tmp[ptr++] = x; tmp[ptr++] = colA[b + 1];
      }
      tmp[ptr++] = x; tmp[ptr++] = colA[b + 3];
    }
  }
  return tmp.slice(0, ptr);
}

/* Decode binary Float64Array packet from C backend */
function decodeBinaryState(buf) {
  if (!buf || buf.byteLength < 56 * 8) return null;
  const f = new Float64Array(buf);
  if (f[0] !== 20261205.0) return null;

  const stCode = f[2] | 0;
  const outN = Math.max(0, Math.min(1600, f[54] | 0));
  const knots = new Array(outN);
  for (let i = 0; i < outN; i++) {
    const base = 56 + i * 16;
    knots[i] = f.subarray(base, base + 16);
  }

  return {
    simMs: f[1],
    state: stCode,
    stateName: STATE_NAMES[stCode] || "UNKNOWN",
    faults: f[3] >>> 0,
    stageEn: f[4] | 0,
    sector: f[5] | 0,
    dir: f[6] | 0,
    targetDuty: f[7],
    appliedDuty: f[8],
    activeDuty: f[9],
    softRamp: f[10] | 0,
    vbus: f[11],
    loadNm: f[12],
    torqueNm: f[13],
    rpm: f[14],
    fwRpm: f[15] | 0,
    thetaE: f[16],
    thetaM: f[17],
    polePairs: f[18] | 0,
    compLag: f[19],
    phaseAdv: f[20],
    bemfValid: f[21] | 0,
    pwmState: f[22] | 0,
    zcPulse: f[23] | 0,
    spiActive: f[24] | 0,
    hb: [f[25] | 0, f[26] | 0, f[27] | 0],
    comp: [f[28] | 0, f[29] | 0, f[30] | 0],
    xor: f[31] | 0,
    iPh: [f[32], f[33], f[34]],
    iDc: f[35],
    bemf: [f[36], f[37], f[38]],
    ocThresh: f[39],
    pwmFreq: f[40],
    deadTimeNs: f[41] | 0,
    lPp: f[42],
    rPp: f[43],
    rdsOn: f[44],
    rShunt: f[45],
    triggered: f[46] | 0,
    trigCycles: f[47] | 0,
    degStart: f[48],
    degEnd: f[49],
    tBase0: f[50],
    tBase1: f[51],
    tView0: f[52],
    tView1: f[53],
    bemfSample: f[55] | 0,
    knots,
  };
}

/* Synthesize complete oscilloscope payload off-thread */
function synthesizeScopePayload(st, knots, viewCfg, showPwm) {
  const plotX = viewCfg.plotX || 56;
  const plotW = Math.max(80, viewCfg.plotW || 600);
  const pwmPhasePanMs = viewCfg.pwmPhasePanMs || 0.0;

  let t0Ms = typeof st.tView0 === "number" ? st.tView0 : 0;
  let t1Ms = typeof st.tView1 === "number" ? st.tView1 : 1;
  const spanMs = Math.max(1e-6, t1Ms - t0Ms);
  const isTrig = st.triggered === 1;
  const tPwmMs = 1000.0 / (st.pwmFreq || 16000.0);

  let activeTrigLock = null;
  if (isTrig && showPwm && knots.length > 1 && spanMs <= 1.20) {
    const kMinT = knots[0][K.T];
    const kMaxT = knots[knots.length - 1][K.T];
    const midT = 0.5 * (t0Ms + t1Ms);
    const brMid = sampleKnot(knots, midT, 0);
    const stageEnMid = brMid && brMid.k0 && brMid.k0[K.EN] === 1;
    const dutyMid = brMid && brMid.k0 ? Math.max(0.0, Math.min(1.0, brMid.k0[K.DUTY])) : 0.0;

    if (stageEnMid && dutyMid > 0.005 && dutyMid < 0.995) {
      let lockedT0;
      if (spanMs <= 0.015) {
        const cyc = Math.round(midT / tPwmMs - dutyMid);
        const tEdge = (cyc + dutyMid) * tPwmMs;
        lockedT0 = tEdge - spanMs * 0.34 + pwmPhasePanMs;
        activeTrigLock = "EDGE TRIG";
      } else {
        const cyc = Math.round(t0Ms / tPwmMs);
        lockedT0 = cyc * tPwmMs + pwmPhasePanMs;
        activeTrigLock = "PWM TRIG";
      }
      if (lockedT0 < kMinT) {
        lockedT0 += Math.ceil((kMinT - lockedT0) / tPwmMs) * tPwmMs;
      }
      if (lockedT0 + spanMs > kMaxT) {
        lockedT0 -= Math.ceil((lockedT0 + spanMs - kMaxT) / tPwmMs) * tPwmMs;
      }
      if (lockedT0 >= kMinT && lockedT0 + spanMs <= kMaxT) {
        t0Ms = lockedT0;
        t1Ms = lockedT0 + spanMs;
      }
    }
  }

  if (knots.length === 0) {
    return { scope: { empty: true, t0Ms, t1Ms, spanMs, activeTrigLock }, transfers: [] };
  }

  const vTsArr = buildVoltageTimeGrid(t0Ms, t1Ms, st, knots, showPwm);
  const vN = vTsArr.length;
  const vXs = new Float32Array(vN);
  const vA = new Float32Array(vN);
  const vB = new Float32Array(vN);
  const vC = new Float32Array(vN);
  const dm = new Uint8Array(vN);
  const cmp = new Uint8Array(vN);
  const xr = new Uint8Array(vN);
  const secArr = new Uint8Array(vN);
  const scratch = { v: [0, 0, 0], sec: 0, dmMask: 0, compBits: 0, xor: 0 };
  const invSpan = 1.0 / spanMs;
  let vHint = 0;

  for (let i = 0; i < vN; i++) {
    const t = vTsArr[i];
    vXs[i] = plotX + (t - t0Ms) * invSpan * plotW;
    vHint = evalVoltagesAtTime(t, st, knots, vHint, showPwm, scratch);
    vA[i] = scratch.v[0];
    vB[i] = scratch.v[1];
    vC[i] = scratch.v[2];
    dm[i] = scratch.dmMask;
    cmp[i] = scratch.compBits;
    xr[i] = scratch.xor;
    secArr[i] = scratch.sec;
  }

  const polyVa = buildDensePolyline(vXs, vA, vN, plotX, plotW, spanMs, tPwmMs);
  const polyVb = buildDensePolyline(vXs, vB, vN, plotX, plotW, spanMs, tPwmMs);
  const polyVc = buildDensePolyline(vXs, vC, vN, plotX, plotW, spanMs, tPwmMs);

  const cSim = simulateSwitchedCurrents(t0Ms, t1Ms, plotX, plotW, st, knots, showPwm);
  const cN = cSim.n;
  const polyIa = buildColumnPolyline(0, cN);
  const polyIb = buildColumnPolyline(1, cN);
  const polyIc = buildColumnPolyline(2, cN);
  const polyIdc = buildColumnPolyline(3, cN);

  const hoverT = cT.slice(0, cN);
  const hoverIa = cIa.slice(0, cN);
  const hoverIb = cIb.slice(0, cN);
  const hoverIc = cIc.slice(0, cN);
  const hoverIdc = cIdc.slice(0, cN);

  const scope = {
    empty: false,
    t0Ms,
    t1Ms,
    spanMs,
    tPwmMs,
    activeTrigLock,
    plotX,
    plotW,
    vN,
    vXs,
    vA,
    vB,
    vC,
    dm,
    cmp,
    xr,
    secArr,
    polyVa,
    polyVb,
    polyVc,
    cN,
    nSamples: cSim.nSamples,
    dtS: cSim.dtS,
    peakIph: cSim.peakIph,
    peakIdc: cSim.peakIdc,
    polyIa,
    polyIb,
    polyIc,
    polyIdc,
    hoverT,
    hoverIa,
    hoverIb,
    hoverIc,
    hoverIdc,
  };

  const transfers = [
    vXs.buffer, vA.buffer, vB.buffer, vC.buffer,
    dm.buffer, cmp.buffer, xr.buffer, secArr.buffer,
    polyVa.buffer, polyVb.buffer, polyVc.buffer,
    polyIa.buffer, polyIb.buffer, polyIc.buffer, polyIdc.buffer,
    hoverT.buffer, hoverIa.buffer, hoverIb.buffer, hoverIc.buffer, hoverIdc.buffer,
  ];

  return { scope, transfers };
}

/* Worker state & non-overlapping 60 Hz polling loop */
let ctrlState = {
  duty: 0.0,
  vbus: 18.0,
  load: 0.0,
  compLag: 15.0,
  phaseAdv: 15.0,
  dir: 0,
  softRamp: 1,
  bemfSample: 0,
  pwmFreq: 16000,
  timeScale: 1.0,
  paused: false,
  scopeMode: "triggered",
  cycles: 1,
  windowMs: 6.0,
  zoomStart: 0.0,
  zoomEnd: 1.0,
  showPwm: true,
  interactive: true,
};

let viewState = {
  plotX: 56,
  plotW: 600,
  pwmPhasePanMs: 0.0,
  hidden: false,
};

let timerId = null;
let inFlight = false;
let pendingImmediate = false;
let lastKnownState = null;

function scheduleNext(delayMs) {
  if (timerId !== null) {
    clearTimeout(timerId);
    timerId = null;
  }
  if (viewState.hidden) return;
  timerId = setTimeout(pollOnce, delayMs);
}

async function pollOnce() {
  timerId = null;
  if (viewState.hidden) return;
  if (inFlight) {
    pendingImmediate = true;
    return;
  }
  inFlight = true;
  pendingImmediate = false;
  const tStart = performance.now();

  const body = JSON.stringify({
    duty: ctrlState.duty,
    vbus: ctrlState.vbus,
    load: ctrlState.load,
    compLag: ctrlState.compLag,
    phaseAdv: ctrlState.phaseAdv,
    dir: ctrlState.dir,
    softRamp: ctrlState.softRamp,
    bemfSample: ctrlState.bemfSample,
    pwmFreq: ctrlState.pwmFreq,
    paused: ctrlState.paused ? 1 : 0,
    timeScale: ctrlState.timeScale,
    triggered: ctrlState.scopeMode === "triggered" ? 1 : 0,
    cycles: ctrlState.cycles,
    windowMs: ctrlState.windowMs,
    zoomStart: ctrlState.zoomStart,
    zoomEnd: ctrlState.zoomEnd,
  });

  try {
    const resp = await fetch("/api/frame", {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body,
    });
    if (resp.ok) {
      const buf = await resp.arrayBuffer();
      const st = decodeBinaryState(buf);
      if (st) {
        const knots = st.knots;
        st.knots = null; /* strip raw subarray views before structured clone */
        lastKnownState = st;
        const { scope, transfers } = synthesizeScopePayload(st, knots, viewState, ctrlState.showPwm);
        self.postMessage({ type: "frame", st, scope }, transfers);
      }
    }
  } catch (_) {
    /* Transient network hiccup ignored until next cycle */
  } finally {
    inFlight = false;
  }

  if (viewState.hidden) return;
  if (pendingImmediate) {
    scheduleNext(2);
    return;
  }

  const isIdle =
    lastKnownState &&
    (ctrlState.paused ||
      (lastKnownState.state === 0 && Math.abs(lastKnownState.rpm) < 1.0 && ctrlState.duty < 1.5)) &&
    !ctrlState.interactive;

  const targetPeriodMs = isIdle ? 220 : 16;
  const elapsed = performance.now() - tStart;
  scheduleNext(Math.max(2, targetPeriodMs - elapsed));
}

self.onmessage = async (ev) => {
  const msg = ev.data;
  if (!msg) return;

  if (msg.type === "ctrl") {
    if (msg.ctrl) Object.assign(ctrlState, msg.ctrl);
    if (msg.view) Object.assign(viewState, msg.view);
    if (viewState.hidden) {
      if (timerId !== null) {
        clearTimeout(timerId);
        timerId = null;
      }
      return;
    }
    if (msg.immediate) {
      if (inFlight) pendingImmediate = true;
      else scheduleNext(0);
    } else if (timerId === null && !inFlight) {
      scheduleNext(0);
    }
  } else if (msg.type === "reset") {
    try {
      await fetch("/api/reset", { method: "POST" });
    } catch (_) {}
    scheduleNext(0);
  } else if (msg.type === "clearFault") {
    try {
      await fetch("/api/clear-fault", { method: "POST" });
    } catch (_) {}
    scheduleNext(0);
  }
};

scheduleNext(0);
