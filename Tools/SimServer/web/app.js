/**
 * @file    Tools/SimServer/web/app.js
 * @brief   Concurrent 60 FPS UI orchestrator connecting the background SIL
 *          Web Worker (sim_worker.js), WebGL2 GPU oscilloscope renderer
 *          (charts.js), static-cached schematic renderer (schematic.js), and
 *          anti-aliased per-phase sigma-delta MOSFET PWM synthesizer.
 */

(function () {
  "use strict";

  const STEPS = [
    [0, 1, 2], // Sector 0: A+, B-, C floating
    [0, 2, 1], // Sector 1: A+, C-, B floating
    [1, 2, 0], // Sector 2: B+, C-, A floating
    [1, 0, 2], // Sector 3: B+, A-, C floating
    [2, 0, 1], // Sector 4: C+, A-, B floating
    [2, 1, 0], // Sector 5: C+, B-, A floating
  ];
  const PHASE_NAMES = ["A", "B", "C"];

  const THEMES = {
    light: {
      bg: "#ffffff",
      panelBg: "#ffffff",
      wire: "#171c26",
      wireDim: "rgba(23, 28, 38, 0.22)",
      faint: "#d0d9e8",
      grid: "#edf1f8",
      gridMajor: "#d7e0ee",
      noteGray: "#5a6376",
      customBlue: "#0b57d0",
      zcGuide: "rgba(11, 87, 208, 0.24)",
      vnLine: "#9aa5b8",
      cDemag: "#b3261e",
      cPwm: "#96a2b6",
      cTrace: "#36455c",
      envSubtle: "rgba(23, 28, 38, 0.28)",
      cAdc: "#444b5a",
      cFw: "#8b96a8",
      rotorN: "#d93025",
      rotorS: "#5f6b7c",
      copper: "#c98b4e",
      copperStroke: "#5d4037",
      iron: "#e3e8f0",
      housing: "#f6f8fd",
      chipBody: "#2d3340",
      chipBorder: "#1b202b",
      chipPin: "#b7c0cf",
      chipText: "#f4f7fd",
      chipSub: "#cbd4e4",
      compFill: "#ffffff",
      flagFill: "#f4f7fd",
      stepColors: ["#0b57d0", "#e37400", "#007b83", "#c5226f", "#6750a4", "#137333"],
      phaseColors: ["#d93025", "#188038", "#1a73e8"],
      idcColor: "#171c26",
      idcInst: "rgba(11, 87, 208, 0.28)",
      ocLine: "rgba(179, 38, 30, 0.55)",
      xorTrace: "#171c26",
      envTrace: "#171c26",
      crosshair: "rgba(23, 28, 38, 0.42)",
      tooltipBg: "rgba(23, 28, 38, 0.94)",
      tooltipText: "#f4f7fd",
    },
    dark: {
      bg: "#141416",
      panelBg: "#141416",
      wire: "#e4e4e7",
      wireDim: "rgba(228, 228, 231, 0.20)",
      faint: "#323238",
      grid: "#1f1f23",
      gridMajor: "#2c2c31",
      noteGray: "#94949e",
      customBlue: "#a8c7fa",
      zcGuide: "rgba(168, 199, 250, 0.22)",
      vnLine: "#666670",
      cDemag: "#f28b82",
      cPwm: "#565660",
      cTrace: "#b8d0f8",
      envSubtle: "rgba(237, 237, 239, 0.28)",
      cAdc: "#9e9ea8",
      cFw: "#6c6c76",
      rotorN: "#f28b82",
      rotorS: "#52525b",
      copper: "#d29356",
      copperStroke: "#704824",
      iron: "#242428",
      housing: "#19191c",
      chipBody: "#1e1e22",
      chipBorder: "#3f3f46",
      chipPin: "#9e9ea8",
      chipText: "#f4f4f5",
      chipSub: "#a1a1aa",
      compFill: "#1a1a1e",
      flagFill: "#1c1c20",
      stepColors: ["#8ab4f8", "#fcad70", "#78d9ec", "#ff8bcb", "#cfb8ff", "#7ee8a9"],
      phaseColors: ["#f28b82", "#7ee8a9", "#8ab4f8"],
      idcColor: "#f4f4f5",
      idcInst: "rgba(168, 199, 250, 0.34)",
      ocLine: "rgba(242, 139, 130, 0.58)",
      xorTrace: "#ededef",
      envTrace: "#f4f4f5",
      crosshair: "rgba(237, 237, 239, 0.45)",
      tooltipBg: "rgba(10, 10, 12, 0.96)",
      tooltipText: "#f4f4f5",
    },
  };

  /* Application control & runtime state */
  const ctrl = {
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
    showDemag: true,
    theme: "dark",
  };

  let latestState = null;
  let lastFrameTs = performance.now();
  let fpsEma = 60.0;
  let hudTick = 0;

  /* 60 FPS anti-aliased visual animation & per-phase sigma-delta PWM state */
  const anim = {
    particlePhase: 0.0,
    visualRotorDeg: 30.0 / 7.0,
    visElecDeg: 30.0,
    visSector: 0,
    visPwmState: 0,
    visComp: [0, 0, 0],
    hsAcc: [0.68, 0.68, 0.68],
    slowPwmPhase: 0.0,
    zcFlash: 0.0,
    spiFlash: 0.0,
  };

  /* DOM references */
  const el = {
    hudStatePill: document.getElementById("hudStatePill"),
    hudState: document.getElementById("hudState"),
    hudRpm: document.getElementById("hudRpm"),
    hudSector: document.getElementById("hudSector"),
    hudIdc: document.getElementById("hudIdc"),
    hudVbus: document.getElementById("hudVbus"),
    hudTorque: document.getElementById("hudTorque"),
    hudAccelTag: document.getElementById("hudAccelTag"),
    hudFps: document.getElementById("hudFps"),
    sectorChip: document.getElementById("sectorChip"),
    sectorDetail: document.getElementById("sectorDetail"),
    pwmDutyLbl: document.getElementById("pwmDutyLbl"),
    pwmHs: document.getElementById("pwmHs"),
    pwmDt: document.getElementById("pwmDt"),
    pwmLs: document.getElementById("pwmLs"),
    faultBanner: document.getElementById("faultBanner"),
    faultText: document.getElementById("faultText"),
    btnClearFault: document.getElementById("btnClearFault"),
    btnPlayPause: document.getElementById("btnPlayPause"),
    iconPause: document.getElementById("iconPause"),
    iconPlay: document.getElementById("iconPlay"),
    btnReset: document.getElementById("btnReset"),
    btnTheme: document.getElementById("btnTheme"),
    iconSun: document.getElementById("iconSun"),
    iconMoon: document.getElementById("iconMoon"),
    dutySlider: document.getElementById("dutySlider"),
    dutyReadout: document.getElementById("dutyReadout"),
    appliedDutySub: document.getElementById("appliedDutySub"),
    vbusSlider: document.getElementById("vbusSlider"),
    vbusReadout: document.getElementById("vbusReadout"),
    loadSlider: document.getElementById("loadSlider"),
    loadReadout: document.getElementById("loadReadout"),
    advSlider: document.getElementById("advSlider"),
    advReadout: document.getElementById("advReadout"),
    chkSoftRamp: document.getElementById("chkSoftRamp"),
    chkPwmOverlay: document.getElementById("chkPwmOverlay"),
    chkDemag: document.getElementById("chkDemag"),
    scopeBadge: document.getElementById("scopeBadge"),
    scopeTimebase: document.getElementById("scopeTimebase"),
    cyclesGroup: document.getElementById("cyclesGroup"),
    windowGroup: document.getElementById("windowGroup"),
    btnZoomPwm: document.getElementById("btnZoomPwm"),
    btnZoomEdge: document.getElementById("btnZoomEdge"),
    btnScopeZoomReset: document.getElementById("btnScopeZoomReset"),
    btnBemfPwmSample: document.getElementById("btnBemfPwmSample"),
    schematicCanvas: document.getElementById("schematicCanvas"),
    chartsGlCanvas: document.getElementById("chartsGlCanvas"),
    chartsCanvas: document.getElementById("chartsCanvas"),
  };

  let uiActiveUntil = performance.now() + 1200;
  let needRedraw = true;
  let worker = null;

  function syncWorkerCtrl(immediate) {
    if (!worker) return;
    worker.postMessage({
      type: "ctrl",
      immediate: Boolean(immediate),
      ctrl: {
        duty: ctrl.duty,
        vbus: ctrl.vbus,
        load: ctrl.load,
        compLag: ctrl.compLag,
        phaseAdv: ctrl.phaseAdv,
        dir: ctrl.dir,
        softRamp: ctrl.softRamp,
        bemfSample: ctrl.bemfSample,
        pwmFreq: ctrl.pwmFreq,
        timeScale: ctrl.timeScale,
        paused: ctrl.paused,
        scopeMode: ctrl.scopeMode,
        cycles: ctrl.cycles,
        windowMs: ctrl.windowMs,
        zoomStart: ctrl.zoomStart,
        zoomEnd: ctrl.zoomEnd,
        showPwm: ctrl.showPwm,
        interactive: performance.now() < uiActiveUntil,
      },
      view: Object.assign(charts.getViewMetrics(), { hidden: document.hidden }),
    });
  }

  function wakeUi(ms = 650, immediateWorker = false) {
    const wasIdle = performance.now() >= uiActiveUntil;
    uiActiveUntil = Math.max(uiActiveUntil, performance.now() + ms);
    needRedraw = true;
    if (immediateWorker || wasIdle) {
      syncWorkerCtrl(immediateWorker);
    }
  }

  /* Initialize renderers */
  const schematic = new window.BldcSchematicRenderer(el.schematicCanvas);
  const charts = new window.BldcChartsRenderer(
    el.chartsCanvas,
    (zs, ze) => {
      ctrl.zoomStart = zs;
      ctrl.zoomEnd = ze;
      const zf = 1.0 / Math.max(0.0002, ze - zs);
      if (zf > 1.03) {
        el.btnScopeZoomReset.textContent = zf >= 100 ? `${Math.round(zf)}× ↺` : `${zf.toFixed(1)}× ↺`;
        el.btnScopeZoomReset.classList.remove("hidden");
      } else {
        el.btnScopeZoomReset.classList.add("hidden");
      }
      if (el.scopeTimebase && latestState && latestState.tBase1 > latestState.tBase0) {
        const span = Math.max(1e-6, (latestState.tBase1 - latestState.tBase0) * (ze - zs));
        el.scopeTimebase.textContent = window.BldcFormatTimebase(span);
      }
      wakeUi(800, true);
    },
    el.chartsGlCanvas
  );

  if (el.hudAccelTag) {
    el.hudAccelTag.textContent = charts.gpuActive ? "GPU" : "FPS";
    if (el.hudAccelTag.parentElement) {
      el.hudAccelTag.parentElement.title = charts.gpuActive
        ? `Hardware GPU WebGL2 (${charts.gpuRendererName}) + Concurrent Worker + C Physics Thread`
        : "Canvas2D + Concurrent Worker + C Physics Thread";
    }
  }

  /* Spawn concurrent background simulation & waveform synthesizer Worker */
  worker = new Worker("sim_worker.js");
  worker.onmessage = (ev) => {
    const msg = ev.data;
    if (!msg || msg.type !== "frame") return;
    latestState = msg.st;
    if (latestState.zcPulse) anim.zcFlash = 1.0;
    if (latestState.spiActive) anim.spiFlash = 1.0;
    charts.ingestWorkerScope(msg.scope);
    needRedraw = true;
  };

  el.btnScopeZoomReset.addEventListener("click", (ev) => {
    ev.stopPropagation();
    charts.resetZoom();
  });

  el.btnZoomPwm.addEventListener("click", (ev) => {
    ev.stopPropagation();
    const fPwm = (latestState && latestState.pwmFreq) || ctrl.pwmFreq || 16000.0;
    charts.snapZoomToDurationMs(3000.0 / fPwm, latestState, false);
  });

  el.btnZoomEdge.addEventListener("click", (ev) => {
    ev.stopPropagation();
    charts.snapZoomToDurationMs(0.001, latestState, true);
  });

  /* Theme Handling */
  const metaThemeColor = document.querySelector('meta[name="theme-color"]');
  function applyTheme(name) {
    ctrl.theme = name === "light" ? "light" : "dark";
    document.documentElement.setAttribute("data-theme", ctrl.theme);
    if (metaThemeColor) {
      metaThemeColor.setAttribute("content", ctrl.theme === "light" ? "#eff3fa" : "#111113");
    }
    try {
      localStorage.setItem("bldcmtrdrv_theme", ctrl.theme);
    } catch (_) {}
    el.iconSun.style.display = ctrl.theme === "dark" ? "" : "none";
    el.iconMoon.style.display = ctrl.theme === "light" ? "" : "none";
    needRedraw = true;
  }

  try {
    const saved = localStorage.getItem("bldcmtrdrv_theme");
    if (saved === "light" || saved === "dark") {
      applyTheme(saved);
    } else {
      applyTheme("dark");
    }
  } catch (_) {
    applyTheme("dark");
  }

  el.btnTheme.addEventListener("click", () => {
    applyTheme(ctrl.theme === "dark" ? "light" : "dark");
    wakeUi(600, false);
  });

  /* Material 3 Expressive active-fill helper for range sliders */
  function syncSliderFill(slider) {
    if (!slider) return;
    const min = parseFloat(slider.min) || 0;
    const max = parseFloat(slider.max) || 100;
    const val = parseFloat(slider.value) || 0;
    const pct = max > min ? Math.max(0, Math.min(100, ((val - min) / (max - min)) * 100)) : 0;
    slider.style.setProperty("--fill", pct.toFixed(2) + "%");
  }

  /* Duty Cycle & Slider Bindings */
  const dutyPresetBtns = Array.from(document.querySelectorAll("#dutyPresets .chip-btn"));
  function setDutyUi(val, notify = true) {
    ctrl.duty = Math.max(0, Math.min(100, Number(val) || 0));
    el.dutySlider.value = ctrl.duty.toFixed(1);
    el.dutyReadout.textContent = ctrl.duty.toFixed(1) + "%";
    syncSliderFill(el.dutySlider);
    dutyPresetBtns.forEach((btn) => {
      const target = parseFloat(btn.dataset.duty);
      btn.classList.toggle("is-active", Math.abs(ctrl.duty - target) < 0.05);
    });
    if (notify) wakeUi(900, true);
  }

  el.dutySlider.addEventListener("input", (ev) => {
    setDutyUi(ev.target.value, true);
  });

  dutyPresetBtns.forEach((btn) => {
    btn.addEventListener("click", () => {
      setDutyUi(parseFloat(btn.dataset.duty), true);
    });
  });

  el.vbusSlider.addEventListener("input", (ev) => {
    ctrl.vbus = parseFloat(ev.target.value);
    el.vbusReadout.textContent = ctrl.vbus.toFixed(1) + " V";
    syncSliderFill(el.vbusSlider);
    wakeUi(800, true);
  });

  el.loadSlider.addEventListener("input", (ev) => {
    ctrl.load = parseFloat(ev.target.value);
    el.loadReadout.textContent = ctrl.load.toFixed(2) + " N·m";
    syncSliderFill(el.loadSlider);
    wakeUi(800, true);
  });

  el.advSlider.addEventListener("input", (ev) => {
    const deg = parseFloat(ev.target.value);
    ctrl.compLag = deg;
    ctrl.phaseAdv = deg;
    el.advReadout.textContent = deg.toFixed(1) + "°e";
    syncSliderFill(el.advSlider);
    wakeUi(800, true);
  });

  setDutyUi(0, false);
  syncSliderFill(el.vbusSlider);
  syncSliderFill(el.loadSlider);
  syncSliderFill(el.advSlider);

  el.chkSoftRamp.addEventListener("change", (ev) => {
    ctrl.softRamp = ev.target.checked ? 1 : 0;
    wakeUi(600, true);
  });

  el.chkPwmOverlay.addEventListener("change", (ev) => {
    ctrl.showPwm = ev.target.checked;
    wakeUi(600, true);
  });

  el.chkDemag.addEventListener("change", (ev) => {
    ctrl.showDemag = ev.target.checked;
    wakeUi(600, false);
  });

  function bindSegGroup(groupId, onSelect) {
    const group = document.getElementById(groupId);
    if (!group) return;
    group.querySelectorAll(".seg-btn").forEach((btn) => {
      btn.addEventListener("click", () => {
        group.querySelectorAll(".seg-btn").forEach((b) => b.classList.remove("active"));
        btn.classList.add("active");
        onSelect(btn);
      });
    });
  }

  bindSegGroup("timeScaleGroup", (btn) => {
    ctrl.timeScale = parseFloat(btn.dataset.scale);
    wakeUi(800, true);
  });

  bindSegGroup("dirGroup", (btn) => {
    ctrl.dir = parseInt(btn.dataset.dir, 10);
    wakeUi(900, true);
  });

  bindSegGroup("pwmFreqGroup", (btn) => {
    ctrl.pwmFreq = parseInt(btn.dataset.pwmfreq, 10) || 16000;
    if (el.btnBemfPwmSample) {
      el.btnBemfPwmSample.textContent = `${Math.round(ctrl.pwmFreq / 1000)}kHz`;
    }
    wakeUi(800, true);
  });

  bindSegGroup("bemfSampleGroup", (btn) => {
    ctrl.bemfSample = parseInt(btn.dataset.sample, 10) ? 1 : 0;
    wakeUi(800, true);
  });

  bindSegGroup("scopeModeGroup", (btn) => {
    ctrl.scopeMode = btn.dataset.mode;
    const isTrig = ctrl.scopeMode === "triggered";
    el.cyclesGroup.classList.toggle("hidden", !isTrig);
    el.windowGroup.classList.toggle("hidden", isTrig);
    charts.resetZoom();
    wakeUi(800, true);
  });

  bindSegGroup("cyclesGroup", (btn) => {
    ctrl.cycles = parseInt(btn.dataset.cycles, 10) || 1;
    charts.resetZoom();
    wakeUi(800, true);
  });

  bindSegGroup("windowGroup", (btn) => {
    ctrl.windowMs = parseFloat(btn.dataset.win);
    charts.resetZoom();
    wakeUi(800, true);
  });

  /* Transport Controls */
  el.btnPlayPause.addEventListener("click", () => {
    ctrl.paused = !ctrl.paused;
    el.iconPause.style.display = ctrl.paused ? "none" : "";
    el.iconPlay.style.display = ctrl.paused ? "" : "none";
    el.btnPlayPause.classList.toggle("paused", ctrl.paused);
    wakeUi(800, true);
  });

  el.btnReset.addEventListener("click", () => {
    setDutyUi(0, false);
    ctrl.vbus = 18.0;
    el.vbusSlider.value = "18.0";
    el.vbusReadout.textContent = "18.0 V";
    syncSliderFill(el.vbusSlider);
    ctrl.load = 0.0;
    el.loadSlider.value = "0";
    el.loadReadout.textContent = "0.00 N·m";
    syncSliderFill(el.loadSlider);
    ctrl.compLag = 15.0;
    ctrl.phaseAdv = 15.0;
    el.advSlider.value = "15";
    el.advReadout.textContent = "15.0°e";
    syncSliderFill(el.advSlider);
    anim.hsAcc = [0.68, 0.68, 0.68];
    syncWorkerCtrl(false);
    worker.postMessage({ type: "reset" });
    wakeUi(900, false);
  });

  el.btnClearFault.addEventListener("click", () => {
    setDutyUi(0, false);
    syncWorkerCtrl(false);
    worker.postMessage({ type: "clearFault" });
    wakeUi(900, false);
  });

  /* Resizable Panel Splitter */
  (function initSplitter() {
    const splitter = document.getElementById("splitter");
    const workspace = document.getElementById("workspace");
    const paneLeft = document.getElementById("paneLeft");
    let dragging = false;

    splitter.addEventListener("mousedown", (e) => {
      dragging = true;
      splitter.classList.add("dragging");
      e.preventDefault();
    });

    window.addEventListener("mousemove", (e) => {
      if (!dragging) return;
      const rect = workspace.getBoundingClientRect();
      const pct = ((e.clientX - rect.left) / rect.width) * 100;
      const clamped = Math.max(32, Math.min(68, pct));
      paneLeft.style.flex = `0 0 ${clamped.toFixed(2)}%`;
      wakeUi(600, true);
    });

    window.addEventListener("mouseup", () => {
      if (!dragging) return;
      dragging = false;
      splitter.classList.remove("dragging");
      syncWorkerCtrl(true);
    });
  })();

  function decodeFaults(mask) {
    const names = [];
    if (mask & (1 << 0)) names.push("OVERCURRENT (>15A)");
    if (mask & (1 << 1)) names.push("ROTOR STALL");
    if (mask & (1 << 2)) names.push("IPD INCONCLUSIVE");
    if (mask & (1 << 3)) names.push("GATEDRV INIT");
    if (mask & (1 << 4)) names.push("GATEDRV HW / VDS OV");
    if (mask & (1 << 5)) names.push("VBUS OVERVOLTAGE (>26V)");
    if (mask & (1 << 6)) names.push("VBUS UNDERVOLTAGE (<12V)");
    if (mask & (1 << 7)) names.push("OVERTEMP WARN");
    if (mask & (1 << 8)) names.push("START TIMEOUT");
    return names.join(" · ");
  }

  /* Update HTML HUD & Badges */
  function updateHud(st, themeObj) {
    if (!st) return;

    const k = anim.visSector % 6;
    const [h, l, f] = STEPS[k];
    const col = themeObj.stepColors[k];

    el.hudState.textContent = st.stateName;
    el.hudStatePill.classList.remove("is-running", "is-starting", "is-fault");
    if (st.state === 4) {
      el.hudStatePill.classList.add("is-running");
    } else if (st.state === 1 || st.state === 2 || st.state === 3) {
      el.hudStatePill.classList.add("is-starting");
    } else if (st.state === 5 || st.state === 6) {
      el.hudStatePill.classList.add("is-fault");
    }

    el.hudRpm.innerHTML = `${Math.round(st.rpm)} <small>RPM</small>`;
    el.hudSector.textContent = st.stageEn ? String(k) : "—";
    el.hudSector.style.color = st.stageEn ? col : "";
    el.hudIdc.innerHTML = `${st.iDc.toFixed(2)} <small>A</small>`;
    el.hudVbus.innerHTML = `${st.vbus.toFixed(1)} <small>V</small>`;
    el.hudTorque.innerHTML = `${st.torqueNm.toFixed(3)} <small>N·m</small>`;
    el.hudFps.textContent = String(Math.round(fpsEma));

    const zcTag = st.bemfSample ? "16 kHz PWM" : "EXT IRQ";
    el.appliedDutySub.textContent = `Applied: ${st.activeDuty.toFixed(1)}% · FW Est: ${st.fwRpm} RPM · ZC: ${zcTag}`;

    /* Sector Banner (synchronized with visual schematic commutation) */
    el.sectorChip.textContent = st.stageEn ? `Sector ${k}` : st.stateName;
    el.sectorChip.style.background = st.stageEn ? col : themeObj.noteGray;
    el.sectorDetail.textContent = st.stageEn
      ? `${PHASE_NAMES[h]}⁺ → ${PHASE_NAMES[l]}⁻,  ${PHASE_NAMES[f]} floating`
      : "Power stage disabled (Hi-Z)";

    /* PWM Stage Pill (synchronized with anti-aliased MOSFET switching) */
    el.pwmDutyLbl.textContent = `PWM D = ${st.activeDuty.toFixed(1)}%`;
    const ps = anim.visPwmState;
    el.pwmHs.classList.toggle("active", st.stageEn && ps === 1);
    el.pwmDt.classList.toggle("active", st.stageEn && ps === 2);
    el.pwmLs.classList.toggle("active", st.stageEn && ps === 3);
    el.pwmHs.style.background = st.stageEn && ps === 1 ? col : "";
    el.pwmDt.style.background = st.stageEn && ps === 2 ? themeObj.cDemag : "";
    el.pwmLs.style.background = st.stageEn && ps === 3 ? themeObj.cFw : "";

    /* Fault / Stall Banner */
    const isFault = st.state === 6;
    const isStall = st.state === 5;
    el.btnClearFault.classList.toggle("hidden", !isFault);
    if (isFault || isStall) {
      el.faultBanner.classList.remove("hidden");
      const msg = decodeFaults(st.faults);
      el.faultText.textContent = isStall
        ? `STALL (${msg || "NO ZC"}) — Drop duty < 2% to recover`
        : `FAULT: ${msg || "HARDWARE FAULT"}`;
    } else {
      el.faultBanner.classList.add("hidden");
    }

    const isTrig = st.triggered === 1;
    const cyc = st.trigCycles || ctrl.cycles || 1;
    const pwmLock = charts.activeTrigLock;
    el.scopeBadge.textContent = pwmLock ? pwmLock : isTrig ? `${cyc * 360}°e` : "ROLL";
    el.scopeBadge.classList.toggle("is-trig", isTrig && !pwmLock);
    el.scopeBadge.classList.toggle("is-pwm-lock", Boolean(pwmLock));
    if (el.scopeTimebase && typeof st.tView0 === "number" && typeof st.tView1 === "number") {
      el.scopeTimebase.textContent = window.BldcFormatTimebase(Math.max(1e-6, st.tView1 - st.tView0));
    }
  }

  /* Compute 60 FPS anti-aliased visual sector, rotor angle, comparators & per-phase MOSFET PWM */
  function stepVisualAnimation(st, dtSec) {
    anim.zcFlash = Math.max(0, anim.zcFlash - dtSec * 3.8);
    anim.spiFlash = Math.max(0, anim.spiFlash - dtSec * 3.0);
    if (!st) return;

    const polePairs = st.polePairs || 7;
    const absRpm = Math.abs(st.rpm);
    const dirSign = st.rpm >= 0 ? 1.0 : -1.0;

    if (!st.stageEn) {
      anim.visSector = st.sector % 6;
      anim.visPwmState = 0;
      anim.visComp = st.comp || [0, 0, 0];
      if (!ctrl.paused) {
        if (absRpm < 15.0) {
          anim.visualRotorDeg = st.thetaM;
          anim.visElecDeg = st.thetaE;
        } else {
          /* Smoothly coast rotor down proportionally to decaying RPM when stopped */
          const coastSecHz = Math.min(46.0, (absRpm / 7500.0) * 43.5 * (ctrl.timeScale >= 0.5 ? 1.0 : 0.42));
          const dElec = dirSign * coastSecHz * 60.0 * dtSec;
          anim.visElecDeg = (((anim.visElecDeg + dElec) % 360.0) + 360.0) % 360.0;
          anim.visualRotorDeg = (((anim.visualRotorDeg + dElec / polePairs) % 360.0) + 360.0) % 360.0;
        }
      }
      return;
    }

    if (ctrl.paused) {
      return;
    }

    const iFlow = Math.abs(st.iDc);
    const speedFactor = 0.25 + Math.min(4.2, iFlow * 0.42);
    anim.particlePhase = (anim.particlePhase + dtSec * speedFactor) % 1.0;

    const realSecHz = (absRpm / 60.0) * polePairs * 6.0 * ctrl.timeScale;

    /* In slow-motion (<= 0.02x) or startup states where realSecHz <= 15 Hz,
     * 60 FPS resolves every real hardware step directly. In 1x / 0.1x running,
     * scale visual rotation strictly linearly with |RPM| across 0..8000 RPM
     * (0..46 sectors/s, always < 60 FPS and < 25% of 14-pole Nyquist so it
     * never aliases backwards and responds immediately to duty & load torque!). */
    if ((ctrl.timeScale <= 0.02 && realSecHz <= 15.0) || (st.state !== 4 && realSecHz <= 12.0)) {
      anim.visSector = st.sector % 6;
      anim.visualRotorDeg = st.thetaM;
      anim.visElecDeg = st.thetaE;
      anim.visComp = st.comp || [0, 0, 0];
    } else {
      let visSecHz;
      if (ctrl.timeScale <= 0.02) {
        visSecHz = Math.min(24.0, realSecHz);
      } else {
        const scaleMul = ctrl.timeScale >= 0.5 ? 1.0 : 0.42;
        visSecHz = Math.min(realSecHz, Math.min(46.0, (absRpm / 7500.0) * 43.5 * scaleMul));
      }
      const dElec = dirSign * visSecHz * 60.0 * dtSec;
      anim.visElecDeg = (((anim.visElecDeg + dElec) % 360.0) + 360.0) % 360.0;
      anim.visualRotorDeg = (((anim.visualRotorDeg + dElec / polePairs) % 360.0) + 360.0) % 360.0;
      anim.visSector = Math.floor(anim.visElecDeg / 60.0) % 6;

      /* Quadrature 3-phase BEMF comparator states corresponding to visElecDeg */
      const rad = (anim.visElecDeg * Math.PI) / 180.0;
      const pol = dirSign >= 0 ? 1.0 : -1.0;
      anim.visComp = [
        pol * Math.sin(rad) >= 0 ? 1 : 0,
        pol * Math.sin(rad - (2 * Math.PI) / 3) >= 0 ? 1 : 0,
        pol * Math.sin(rad - (4 * Math.PI) / 3) >= 0 ? 1 : 0,
      ];
    }

    /* Per-phase sigma-delta / carrier MOSFET PWM synthesis:
     * Guarantees exact duty ratio D:(1-D) between HS ON and LS ON on EVERY
     * motor phase (A, B, C) independently, even at ultra-low duties (1%..20%),
     * completely eliminating stroboscopic lock onto LS-only or HS-only! */
    const d = Math.max(0.0, Math.min(1.0, (st.activeDuty || 0.0) / 100.0));
    if (d <= 0.005) {
      anim.visPwmState = 3;
    } else if (d >= 0.995) {
      anim.visPwmState = 1;
    } else if (ctrl.timeScale <= 0.02) {
      /* Slow-motion: smooth multi-frame PWM cycle with explicit red DEAD TIME intervals */
      const fVis = ctrl.timeScale <= 0.0015 ? 1.5 : ctrl.timeScale <= 0.006 ? 2.4 : 3.8;
      const prevP = anim.slowPwmPhase;
      anim.slowPwmPhase = (prevP + dtSec * fVis) % 1.0;
      const dtVis = 0.055;
      const dEff = Math.max(dtVis + 0.035, Math.min(1.0 - dtVis - 0.02, d));
      if (anim.slowPwmPhase < dtVis) {
        anim.visPwmState = 2;
      } else if (anim.slowPwmPhase < dEff) {
        anim.visPwmState = 1;
      } else if (anim.slowPwmPhase < dEff + dtVis) {
        anim.visPwmState = 2;
      } else {
        anim.visPwmState = 3;
      }
    } else {
      const hPh = STEPS[anim.visSector][0];
      anim.hsAcc[hPh] += d;
      if (anim.hsAcc[hPh] >= 1.0) {
        anim.hsAcc[hPh] -= 1.0;
        anim.visPwmState = 1;
      } else {
        anim.visPwmState = 3;
      }
    }
  }

  ["pointerdown", "pointermove", "wheel", "input", "click", "keydown"].forEach((ev) => {
    window.addEventListener(ev, () => wakeUi(550, false), { passive: true });
  });

  window.addEventListener(
    "resize",
    () => {
      wakeUi(700, true);
    },
    { passive: true }
  );

  document.addEventListener("visibilitychange", () => {
    syncWorkerCtrl(!document.hidden);
    if (!document.hidden) wakeUi(800, true);
  });

  let lastIdleRenderTs = 0;

  /* True 60 FPS Render Loop (GPU WebGL2 + Cached 2D Layers; 0-1% CPU when idle/hidden) */
  function frame(now) {
    if (document.hidden) {
      lastFrameTs = now;
      requestAnimationFrame(frame);
      return;
    }

    const isIdle =
      latestState &&
      (ctrl.paused ||
        (latestState.state === 0 && Math.abs(latestState.rpm) < 1.0 && ctrl.duty < 1.5));
    const userInteractive = now < uiActiveUntil;

    if (isIdle && !userInteractive && !needRedraw && now - lastIdleRenderTs < 250) {
      requestAnimationFrame(frame);
      return;
    }

    const dtMs = Math.max(1, now - lastFrameTs);
    lastFrameTs = now;
    lastIdleRenderTs = now;
    needRedraw = false;

    if (!isIdle || userInteractive) {
      const instFps = 1000 / dtMs;
      fpsEma = fpsEma * 0.88 + Math.min(60, instFps) * 0.12;
    }

    const dtSec = Math.min(0.05, dtMs * 0.001);
    stepVisualAnimation(latestState, dtSec);

    const themeObj = THEMES[ctrl.theme];
    schematic.render(latestState, themeObj, anim);
    charts.render(latestState, themeObj, ctrl);
    updateHud(latestState, themeObj);

    requestAnimationFrame(frame);
  }

  syncWorkerCtrl(true);
  requestAnimationFrame(frame);
})();
