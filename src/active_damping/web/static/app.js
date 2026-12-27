(() => {
  const CORNERS = ["FL", "FR", "RL", "RR"];
  const CORNER_COLORS = { FL: "#38bdf8", FR: "#22c55e", RL: "#f472b6", RR: "#facc15" };

  let meta = null;
  let latestSnap = null;
  let simSeries = [];
  let faultState = {};
  let ggTrail = [];
  let minClick = 0;
  let maxClick = 24;
  let usableMin = 4;
  let usableMax = 20;
  let isPaused = false;
  let currentView = "studio";
  let lastAlertsSig = "";

  const $ = (id) => document.getElementById(id);
  const setText = (id, txt) => {
    const el = $(id);
    if (el) el.textContent = txt;
  };

  async function api(path, method = "GET", body = null) {
    const opts = { method, headers: {} };
    if (body !== null) {
      opts.headers["Content-Type"] = "application/json";
      opts.body = JSON.stringify(body);
    }
    const res = await fetch(path, opts);
    if (!res.ok) throw new Error(`HTTP ${res.status}`);
    return res.json();
  }

  function fmtSigned(n, digits = 2) {
    const v = Number(n || 0);
    return `${v >= 0 ? "+" : ""}${v.toFixed(digits)}`;
  }

  // ---- View Mode Switcher (Driver UI vs Sim Studio) ----

  function setViewMode(view, persist = true) {
    currentView = view === "driver" ? "driver" : "studio";
    const isDriver = currentView === "driver";
    document.body.classList.toggle("driver-view", isDriver);
    document.querySelectorAll("#view-switch [data-view]").forEach((b) => {
      b.classList.toggle("active", b.dataset.view === currentView);
    });
    setText(
      "telemetry-card-title",
      isDriver ? "Session Telemetry & Alert Log" : "Simulation Results & Live Telemetry"
    );
    if (persist) {
      try { localStorage.setItem("ad_view_mode", currentView); } catch (_e) {}
    }
    renderCharts();
  }

  // ---- Render Live Snapshot ----

  function renderSnapshot(snap) {
    latestSnap = snap;
    minClick = snap.min_click;
    maxClick = snap.max_click;
    usableMin = snap.usable_min_click != null ? snap.usable_min_click : minClick;
    usableMax = snap.usable_max_click != null ? snap.usable_max_click : maxClick;
    isPaused = !snap.sim_running;

    setText("phys-range-lbl", `Physical ${minClick}–${maxClick}`);
    setText("bound-min-val", String(usableMin));
    setText("bound-max-val", String(usableMax));
    setText("sim-clock", `t = ${snap.sim_time_sec.toFixed(1)}s`);
    setText("pause-btn", isPaused ? "Resume" : "Pause");

    // Failsafe pill
    const fs = $("failsafe-badge");
    if (fs) {
      fs.textContent = snap.failsafe_mode;
      fs.className = "pill " + (
        snap.failsafe_mode === "NORMAL" ? "pill-normal" :
        snap.failsafe_mode === "DEGRADED_NO_GPS" ? "pill-warn" :
        snap.failsafe_mode === "SHUTTING_DOWN" ? "pill-shutdown" : "pill-crit"
      );
    }

    // Power pill
    const pwr = snap.power;
    const pwrEl = $("power-badge");
    if (pwrEl) {
      if (pwr.ignition_on) {
        pwrEl.textContent = `IGN ON · ${(pwr.battery_mv / 1000).toFixed(1)}V`;
        pwrEl.className = "pill pill-neutral";
      } else {
        const rem = pwr.shutdown_remaining_sec != null ? `${pwr.shutdown_remaining_sec.toFixed(1)}s` : "0.0s";
        pwrEl.textContent = `IGN OFF · SHUTDOWN ${rem}`;
        pwrEl.className = "pill pill-shutdown";
      }
    }

    // Preset & Adaptive buttons
    document.querySelectorAll("#preset-buttons .seg-btn").forEach((btn) => {
      btn.classList.toggle("active", btn.dataset.preset === snap.active_preset);
    });
    const adapBtn = $("adaptive-toggle");
    if (adapBtn) {
      if (snap.adaptive_requested && !snap.adaptive_effective) {
        adapBtn.textContent = "ADAPTIVE: FAILSAFE OFF";
        adapBtn.className = "toggle-btn";
      } else {
        adapBtn.textContent = `ADAPTIVE: ${snap.adaptive_requested ? "ON" : "OFF"}`;
        adapBtn.className = `toggle-btn ${snap.adaptive_requested ? "active" : ""}`;
      }
    }

    // Scenario select sync
    const sel = $("scenario-select");
    if (sel && sel.value !== snap.scenario && Array.from(sel.options).some((o) => o.value === snap.scenario)) {
      sel.value = snap.scenario;
    }

    // 4 Corners
    const span = Math.max(1, maxClick - minClick);
    const lowLockPct = Math.max(0, Math.min(100, ((usableMin - minClick) / span) * 100));
    const highLockPct = Math.max(0, Math.min(100, ((maxClick - usableMax) / span) * 100));
    const activeCodes = new Set((snap.active_alerts || []).map((a) => a.code));

    for (const c of CORNERS) {
      const st = snap.corners[c];
      setText(`act-${c}`, String(st.actual_click));
      setText(`maxlbl-${c}`, `/${maxClick}`);
      const trimSign = st.trim >= 0 ? "+" : "";
      setText(`pipe-${c}`, `raw ${st.raw_target.toFixed(1)} · env ${st.envelope.toFixed(1)} · cmd ${st.cmd_click}`);
      setText(`base-${c}`, `base ${st.base_click} (${trimSign}${st.trim}) · lim ${usableMin}–${usableMax}`);

      const actPct = Math.max(0, Math.min(100, ((st.actual_click - minClick) / span) * 100));
      const cmdPct = Math.max(0, Math.min(100, ((st.cmd_click - minClick) / span) * 100));
      const barAct = $(`bar-act-${c}`);
      const barCmd = $(`bar-cmd-${c}`);
      const lockLow = $(`lock-low-${c}`);
      const lockHigh = $(`lock-high-${c}`);
      if (barAct) barAct.style.height = `${actPct}%`;
      if (barCmd) barCmd.style.bottom = `${cmdPct}%`;
      if (lockLow) lockLow.style.height = `${lowLockPct}%`;
      if (lockHigh) lockHigh.style.height = `${highLockPct}%`;

      const stateEl = $(`state-${c}`);
      if (stateEl) {
        const axleKey = (c === "FL" || c === "FR") ? "front" : "rear";
        const axleOnline = snap.axles && snap.axles[axleKey] && snap.axles[axleKey].online;
        const hasFault = (
          activeCodes.has(`ACTUATOR_FAULT_${c}`) ||
          activeCodes.has(`ACTUATOR_LAG_${c}`) ||
          activeCodes.has(`ACTUATOR_OVER_LIMIT_${c}`)
        );
        if (!axleOnline) {
          stateEl.textContent = "OFFLINE";
          stateEl.className = "corner-state fault";
        } else if (hasFault) {
          stateEl.textContent = "FAULT";
          stateEl.className = "corner-state fault";
        } else if (st.moving) {
          stateEl.textContent = "MOVING";
          stateEl.className = "corner-state moving";
        } else {
          stateEl.textContent = "SETTLED";
          stateEl.className = "corner-state";
        }
      }
    }

    // Axles
    renderAxle("front", snap.axles.front);
    renderAxle("rear", snap.axles.rear);

    // Dynamics
    setText("speed-val", snap.gps.speed_kph.toFixed(1));
    setText("gps-fix-badge", snap.gps.has_fix ? `GPS FIX · ${snap.gps.satellites} SAT` : "GPS NO FIX");
    setText("gx-val", `${fmtSigned(snap.imu.gx)} G`);
    setText("gx-filt-val", `filt ${fmtSigned(snap.imu_filtered_gx)} G`);
    setText("gy-val", `${fmtSigned(snap.imu.gy)} G`);
    setText("gy-filt-val", `filt ${fmtSigned(snap.imu_filtered_gy)} G`);

    ggTrail.push({ gx: snap.imu_filtered_gx, gy: snap.imu_filtered_gy });
    if (ggTrail.length > 45) ggTrail.shift();
    drawGGCircle(snap.imu.gx, snap.imu.gy, snap.imu_filtered_gx, snap.imu_filtered_gy);

    // Alerts banner
    renderAlerts(snap.active_alerts || []);
  }

  function renderAxle(name, ax) {
    const dot = $(`${name}-dot`);
    if (!dot) return;
    if (!ax.online) {
      dot.className = "status-dot dot-err";
      setText(`${name}-status-text`, "OFFLINE");
      setText(`${name}-metrics`, `Last boot 0x${(ax.boot_id || 0).toString(16)}`);
      return;
    }
    const faults = (ax.health && ax.health.fault_names) || [];
    dot.className = "status-dot " + (faults.length > 0 ? "dot-warn" : "dot-ok");
    setText(`${name}-status-text`, ax.configured ? `ONLINE · 0x${ax.boot_id.toString(16)}` : "SYNCING...");
    const h = ax.health || {};
    setText(
      `${name}-metrics`,
      `RTT ${ax.rtt_ms.toFixed(1)}ms · ${h.wifi_rssi_dbm}dBm · ${h.mcu_temp_c}°C · drops ${h.rx_packet_drops}`
    );
  }

  function renderAlerts(alerts) {
    const container = $("alert-banner-container");
    if (!container) return;
    const sig = alerts.map((a) => `${a.id}:${a.acknowledged}:${a.message}`).join("|");
    if (sig === lastAlertsSig) return;  // Prevent 16 Hz DOM destruction while user taps buttons!
    lastAlertsSig = sig;

    if (!alerts.length) {
      container.classList.add("hidden");
      container.innerHTML = "";
      return;
    }
    container.classList.remove("hidden");
    container.innerHTML = "";
    for (const a of alerts) {
      const item = document.createElement("div");
      item.className = `alert-item alert-${a.severity}`;

      const left = document.createElement("div");
      const strong = document.createElement("strong");
      strong.textContent = `[${a.severity}] ${a.code} `;
      const comp = document.createElement("span");
      comp.className = "muted";
      comp.textContent = `(${a.component}) — `;
      const msg = document.createElement("span");
      msg.textContent = a.message;
      left.append(strong, comp, msg);

      const actions = document.createElement("div");
      actions.className = "mode-controls";
      if (a.code.startsWith("NEEDS_CALIBRATION_")) {
        const calBtn = document.createElement("button");
        calBtn.type = "button";
        calBtn.className = "ghost-btn small-btn";
        calBtn.textContent = "Mark Calibrated";
        const axle = a.code.endsWith("FRONT") ? "front" : "rear";
        calBtn.addEventListener("click", () => api(`/api/axles/${axle}/calibrated`, "POST").catch(() => {}));
        actions.appendChild(calBtn);
      }
      if (a.code.startsWith("ACTUATOR_LAG_")) {
        const rstBtn = document.createElement("button");
        rstBtn.type = "button";
        rstBtn.className = "ghost-btn small-btn";
        rstBtn.textContent = "Reset Latched Fault";
        rstBtn.addEventListener("click", () => api("/api/faults/reset", "POST").catch(() => {}));
        actions.appendChild(rstBtn);
      }
      const isDismissible = (
        a.code === "UNCLEAN_RPI_SHUTDOWN" ||
        a.code === "RACEBOX_CALIBRATION_CHECK" ||
        a.code.startsWith("RPI_CRASH_FALLBACK_RECOVERED_")
      );
      const ackBtn = document.createElement("button");
      ackBtn.type = "button";
      ackBtn.className = "ghost-btn small-btn";
      ackBtn.textContent = isDismissible ? "Dismiss" : (a.acknowledged ? "Acked" : "Ack");
      ackBtn.addEventListener("click", () => api("/api/alerts/ack", "POST", { alert_id: a.id }).catch(() => {}));
      actions.appendChild(ackBtn);

      item.append(left, actions);
      container.appendChild(item);
    }
  }

  // ---- Canvas Drawing: G-G Circle ----

  function drawGGCircle(rawGx, rawGy, filtGx, filtGy) {
    const canvas = $("gg-canvas");
    if (!canvas) return;
    const ctx = canvas.getContext("2d");
    const w = canvas.width;
    const h = canvas.height;
    const cx = w / 2;
    const cy = h / 2;
    const maxG = 1.5;
    const r = (Math.min(w, h) / 2) - 18;

    ctx.clearRect(0, 0, w, h);

    ctx.strokeStyle = "#263248";
    ctx.lineWidth = 1;
    for (const g of [0.5, 1.0, 1.5]) {
      ctx.beginPath();
      ctx.arc(cx, cy, (g / maxG) * r, 0, Math.PI * 2);
      ctx.stroke();
    }

    ctx.beginPath();
    ctx.moveTo(cx - r, cy); ctx.lineTo(cx + r, cy);
    ctx.moveTo(cx, cy - r); ctx.lineTo(cx, cy + r);
    ctx.stroke();

    ctx.fillStyle = "#8b9bb4";
    ctx.font = "10px monospace";
    ctx.textAlign = "center";
    ctx.fillText("ACCEL", cx, 12);
    ctx.fillText("BRAKE", cx, h - 5);
    ctx.fillText("R", 10, cy + 3);
    ctx.fillText("L", w - 10, cy + 3);

    for (let i = 0; i < ggTrail.length; i++) {
      const pt = ggTrail[i];
      const px = cx + (Math.max(-maxG, Math.min(maxG, pt.gy)) / maxG) * r;
      const py = cy - (Math.max(-maxG, Math.min(maxG, pt.gx)) / maxG) * r;
      const alpha = (i + 1) / ggTrail.length;
      ctx.fillStyle = `rgba(56, 189, 248, ${alpha * 0.45})`;
      ctx.beginPath();
      ctx.arc(px, py, 2.5, 0, Math.PI * 2);
      ctx.fill();
    }

    const rx = cx + (Math.max(-maxG, Math.min(maxG, rawGy)) / maxG) * r;
    const ry = cy - (Math.max(-maxG, Math.min(maxG, rawGx)) / maxG) * r;
    ctx.strokeStyle = "#f472b6";
    ctx.lineWidth = 1.5;
    ctx.beginPath();
    ctx.arc(rx, ry, 5, 0, Math.PI * 2);
    ctx.stroke();

    const fx = cx + (Math.max(-maxG, Math.min(maxG, filtGy)) / maxG) * r;
    const fy = cy - (Math.max(-maxG, Math.min(maxG, filtGx)) / maxG) * r;
    ctx.fillStyle = "#38bdf8";
    ctx.beginPath();
    ctx.arc(fx, fy, 6, 0, Math.PI * 2);
    ctx.fill();
  }

  // ---- Canvas Drawing: Time-Series Charts ----

  function drawLine(ctx, series, key, xFn, yFn, color, width = 2, dashed = false) {
    if (series.length < 2) return;
    ctx.save();
    ctx.strokeStyle = color;
    ctx.lineWidth = width;
    if (dashed) ctx.setLineDash([4, 3]);
    ctx.beginPath();
    for (let i = 0; i < series.length; i++) {
      const x = xFn(i);
      const y = yFn(series[i][key]);
      if (i === 0) ctx.moveTo(x, y);
      else ctx.lineTo(x, y);
    }
    ctx.stroke();
    ctx.restore();
  }

  function renderCharts() {
    const modeEl = $("chart-mode-select");
    const c1 = $("damping-chart");
    const c2 = $("dynamics-chart");
    if (!modeEl || !c1 || !c2) return;

    const mode = modeEl.value;
    const data = simSeries.slice(-240);

    const ctx1 = c1.getContext("2d");
    const w1 = c1.width, h1 = c1.height;
    const padL = 36, padR = 12, padT = 10, padB = 20;
    ctx1.clearRect(0, 0, w1, h1);

    ctx1.strokeStyle = "#1f2a3d";
    ctx1.fillStyle = "#8b9bb4";
    ctx1.font = "11px monospace";
    const span = Math.max(1, maxClick - minClick);
    for (let v = minClick; v <= maxClick; v += Math.max(1, Math.round(span / 4))) {
      const y = padT + (1 - (v - minClick) / span) * (h1 - padT - padB);
      ctx1.beginPath(); ctx1.moveTo(padL, y); ctx1.lineTo(w1 - padR, y); ctx1.stroke();
      ctx1.fillText(String(v), 6, y + 4);
    }

    const drawLimitLine = (clickVal, label) => {
      const y = padT + (1 - (clickVal - minClick) / span) * (h1 - padT - padB);
      ctx1.save();
      ctx1.strokeStyle = "rgba(239, 68, 68, 0.7)";
      ctx1.lineWidth = 1.2;
      ctx1.setLineDash([5, 4]);
      ctx1.beginPath(); ctx1.moveTo(padL, y); ctx1.lineTo(w1 - padR, y); ctx1.stroke();
      ctx1.fillStyle = "#fca5a5";
      ctx1.font = "10px monospace";
      ctx1.fillText(`${label} ${clickVal}`, w1 - padR - 46, y - 4);
      ctx1.restore();
    };
    if (usableMin > minClick) drawLimitLine(usableMin, "MIN");
    if (usableMax < maxClick) drawLimitLine(usableMax, "MAX");

    if (data.length >= 2) {
      const xFn = (i) => padL + (i / (data.length - 1)) * (w1 - padL - padR);
      const yFn = (val) => padT + (1 - (Math.max(minClick, Math.min(maxClick, val)) - minClick) / span) * (h1 - padT - padB);

      if (mode === "all") {
        setText("damping-chart-title", `All 4 Corners Actual Clicks (${minClick}–${maxClick})`);
        $("damping-legend").innerHTML = CORNERS.map((c) => `<i style="background:${CORNER_COLORS[c]}"></i>${c}`).join("");
        for (const c of CORNERS) {
          drawLine(ctx1, data, `${c}_act`, xFn, yFn, CORNER_COLORS[c], 2.2);
        }
      } else {
        setText("damping-chart-title", `${mode} 5-Stage Pipeline: Raw Float vs Envelope vs Cmd vs Actual`);
        $("damping-legend").innerHTML = `
          <i style="background:#94a3b8"></i>Raw
          <i style="background:#f59e0b"></i>Env
          <i style="background:#38bdf8"></i>Cmd
          <i style="background:#22c55e"></i>Actual
        `;
        drawLine(ctx1, data, `${mode}_raw`, xFn, yFn, "#94a3b8", 1.3, true);
        drawLine(ctx1, data, `${mode}_env`, xFn, yFn, "#f59e0b", 1.8);
        drawLine(ctx1, data, `${mode}_cmd`, xFn, yFn, "#38bdf8", 2.0);
        drawLine(ctx1, data, `${mode}_act`, xFn, yFn, "#22c55e", 2.4);
      }
    }

    const ctx2 = c2.getContext("2d");
    const w2 = c2.width, h2 = c2.height;
    ctx2.clearRect(0, 0, w2, h2);
    ctx2.strokeStyle = "#1f2a3d";
    ctx2.fillStyle = "#8b9bb4";
    ctx2.font = "11px monospace";
    for (const g of [-1.5, -0.75, 0, 0.75, 1.5]) {
      const y = padT + (1 - (g + 1.5) / 3.0) * (h2 - padT - padB);
      ctx2.beginPath(); ctx2.moveTo(padL, y); ctx2.lineTo(w2 - padR, y); ctx2.stroke();
      ctx2.fillText(`${g.toFixed(1)}`, 2, y + 4);
    }

    if (data.length >= 2) {
      const xFn = (i) => padL + (i / (data.length - 1)) * (w2 - padL - padR);
      const yGFn = (val) => padT + (1 - (Math.max(-1.5, Math.min(1.5, val)) + 1.5) / 3.0) * (h2 - padT - padB);
      const ySpdFn = (val) => padT + (1 - Math.max(0, Math.min(240, val)) / 240.0) * (h2 - padT - padB);
      drawLine(ctx2, data, "gx_f", xFn, yGFn, "#38bdf8", 2.0);
      drawLine(ctx2, data, "gy_f", xFn, yGFn, "#f472b6", 2.0);
      drawLine(ctx2, data, "speed", xFn, ySpdFn, "#facc15", 1.5, true);
    }
  }

  // ---- Poll Simulation Results ----

  async function pollSimResults() {
    try {
      const data = await api("/api/sim/results");
      simSeries = data.series || [];
      faultState = data.faults || {};
      renderCharts();
      renderSummary(data.summary);
      syncFaultButtons();
    } catch (_err) {}
  }

  function renderSummary(s) {
    if (!s) return;
    setText("kpi-dur", `${s.duration_sec.toFixed(1)} s`);
    setText("kpi-brake", `${s.peak_braking_g.toFixed(2)} G`);
    setText("kpi-lat", `${s.peak_lateral_g.toFixed(2)} G`);
    setText("kpi-speed", `${s.max_speed_kph.toFixed(0)} km/h`);
    setText("kpi-lag", `${s.mean_tracking_error_clicks.toFixed(2)} / ${s.max_tracking_error_clicks}`);
    setText("kpi-chatter", `${s.total_command_changes}`);
    setText("kpi-rtt", `${s.avg_front_rtt_ms.toFixed(1)} / ${s.avg_rear_rtt_ms.toFixed(1)} ms`);
    setText("kpi-faults", `${s.faults_triggered} / ${s.faults_recovered}`);

    const list = $("timeline-list");
    if (!list) return;
    const events = (s.events || []).slice().reverse();
    if (!events.length) {
      list.innerHTML = `<div class="muted">No events recorded yet.</div>`;
      return;
    }
    list.innerHTML = events.slice(0, 30).map((e) => `
      <div class="timeline-row">
        <span class="muted">t=${e.sim_time_sec.toFixed(1)}s</span>
        <strong>${e.event_type}</strong>
        <span>[${e.code}]</span>
        <span class="muted">${e.message}</span>
      </div>
    `).join("");
  }

  function syncFaultButtons() {
    document.querySelectorAll(".fault-btn").forEach((btn) => {
      if (btn.dataset.oneshot) return;
      const key = btn.dataset.fault;
      let active = false;
      if (btn.dataset.invert) {
        active = faultState[key] === false;
      } else if (btn.dataset.rate) {
        active = Number(faultState[key] || 0) > 0;
      } else {
        active = Boolean(faultState[key]);
      }
      btn.classList.toggle("active", active);
    });
  }

  // ---- Wire Up Controls ----

  function bindUI() {
    // Delegated click handler on #view-switch so DRIVER UI / SIM STUDIO always responds
    const viewSwitch = $("view-switch");
    if (viewSwitch) {
      viewSwitch.addEventListener("click", (e) => {
        const btn = e.target.closest("[data-view]");
        if (btn) setViewMode(btn.dataset.view, true);
      });
    }

    document.querySelectorAll("#preset-buttons .seg-btn").forEach((btn) => {
      btn.addEventListener("click", () => api("/api/preset", "POST", { preset: btn.dataset.preset }));
    });

    $("adaptive-toggle").addEventListener("click", () => {
      const next = !(latestSnap && latestSnap.adaptive_requested);
      api("/api/adaptive", "POST", { enabled: next });
    });

    $("reset-trims-btn").addEventListener("click", () => api("/api/trims/reset", "POST"));

    document.querySelectorAll(".stepper-btn").forEach((btn) => {
      btn.addEventListener("click", async () => {
        const delta = Number(btn.dataset.delta);
        let nextMin = usableMin;
        let nextMax = usableMax;
        if (btn.dataset.bound === "min") {
          nextMin = Math.max(minClick, Math.min(usableMax - 1, usableMin + delta));
        } else {
          nextMax = Math.max(usableMin + 1, Math.min(maxClick, usableMax + delta));
        }
        if (nextMin === usableMin && nextMax === usableMax) return;
        await api("/api/bounds", "POST", { usable_min_click: nextMin, usable_max_click: nextMax });
      });
    });

    $("reset-bounds-btn").addEventListener("click", () => api("/api/bounds/reset", "POST"));

    document.querySelectorAll(".step-btn").forEach((btn) => {
      btn.addEventListener("click", () => {
        api("/api/corner", "POST", { corner: btn.dataset.corner, delta: Number(btn.dataset.delta) });
      });
    });

    $("scenario-select").addEventListener("change", (e) => {
      ggTrail = [];
      api("/api/sim/scenario", "POST", { scenario: e.target.value, reset_recorder: true }).then(pollSimResults);
    });

    $("pause-btn").addEventListener("click", () => {
      api("/api/sim/pause", "POST", { paused: !isPaused });
    });

    $("reset-sim-btn").addEventListener("click", () => {
      ggTrail = [];
      api("/api/sim/reset", "POST").then(pollSimResults);
    });

    const pushManual = () => {
      const gx = Number($("slider-gx").value);
      const gy = Number($("slider-gy").value);
      const speed = Number($("slider-speed").value);
      setText("manual-gx-lbl", `${fmtSigned(gx)} G`);
      setText("manual-gy-lbl", `${fmtSigned(gy)} G`);
      setText("manual-speed-lbl", `${speed} km/h`);
      api("/api/sim/manual", "POST", { gx, gy, speed_kph: speed });
    };
    ["slider-gx", "slider-gy", "slider-speed"].forEach((id) => {
      $(id).addEventListener("input", pushManual);
    });

    document.querySelectorAll("[data-quick]").forEach((btn) => {
      btn.addEventListener("click", () => {
        const map = {
          brake06: [-0.60, 0, 80],
          brake068: [-0.68, 0, 80],
          brake10: [-1.00, 0, 100],
          left08: [0, 0.80, 90],
          zero: [0, 0, 60],
        };
        const [gx, gy, spd] = map[btn.dataset.quick];
        $("slider-gx").value = gx;
        $("slider-gy").value = gy;
        $("slider-speed").value = spd;
        pushManual();
      });
    });

    document.querySelectorAll(".fault-btn").forEach((btn) => {
      btn.addEventListener("click", async () => {
        const action = btn.dataset.fault;
        let value = true;
        if (action === "ignition_off") {
          value = 4.0;
        } else if (btn.dataset.oneshot) {
          value = true;
        } else if (btn.dataset.invert) {
          value = faultState[action] === false;
        } else if (btn.dataset.rate) {
          value = Number(faultState[action] || 0) > 0 ? 0.0 : Number(btn.dataset.rate);
        } else {
          value = !Boolean(faultState[action]);
        }
        const res = await api("/api/sim/fault", "POST", { action, value });
        faultState = res.faults || faultState;
        syncFaultButtons();
      });
    });

    $("clear-faults-btn").addEventListener("click", async () => {
      const res = await api("/api/sim/fault", "POST", { action: "clear_all", value: true });
      faultState = res.faults || {};
      syncFaultButtons();
    });

    $("ack-all-btn").addEventListener("click", () => api("/api/alerts/ack", "POST", {}));
    $("chart-mode-select").addEventListener("change", renderCharts);
  }

  // ---- WebSocket Connection with Auto-Reconnect ----

  function connectWS() {
    const proto = location.protocol === "https:" ? "wss:" : "ws:";
    const ws = new WebSocket(`${proto}//${location.host}/ws/telemetry`);
    const dot = $("ws-dot");

    ws.onopen = () => {
      if (dot) dot.className = "brand-dot dot-ok";
    };
    ws.onmessage = (ev) => {
      const snap = JSON.parse(ev.data);
      renderSnapshot(snap);
    };
    ws.onclose = () => {
      if (dot) dot.className = "brand-dot dot-err";
      setTimeout(connectWS, 1000);
    };
    ws.onerror = () => ws.close();
  }

  async function init() {
    bindUI();
    let savedView = null;
    try { savedView = localStorage.getItem("ad_view_mode"); } catch (_e) {}
    if (savedView === "driver" || savedView === "studio") {
      setViewMode(savedView, false);
    }

    meta = await api("/api/meta");
    const susp = meta.suspension_profile;
    setText("profile-label", `${susp.display_name} · ${meta.mode.toUpperCase()} MODE`);
    faultState = meta.faults || {};
    if (meta.mode === "hardware") {
      setViewMode("driver", false);
      const vs = $("view-switch");
      if (vs) vs.classList.add("hidden");
    }

    const sel = $("scenario-select");
    if (sel) {
      sel.innerHTML = Object.entries(meta.scenarios)
        .map(([k, label]) => `<option value="${k}">${label}</option>`)
        .join("");
    }

    syncFaultButtons();
    connectWS();
    await pollSimResults();
    setInterval(pollSimResults, 400);
  }

  init();
})();
