"use strict";

(() => {
  const $ = id => document.getElementById(id);
  const icon = id => '<svg class="icon" aria-hidden="true"><use href="#ico-' + id + '"/></svg>';
  const stepLabels = {fine:"精调", normal:"细调", coarse:"粗调", fast:"快速"};
  const sizes = {fine:[5, 1, 2], normal:[10, 2, 5], coarse:[30, 5, 10], fast:[50, 10, 20]};
  const views = {head:"头部", wrist:"左腕", external:"外部"};
  const keys = new Map();
  const motions = [];

  let step = "normal";
  const initialView = "head";
  let state = null;
  let pending = null;
  let online = false;
  let locked = false;
  let version = 0;
  let uiReady = false;
  // A page never crosses between the two protocols, even after a service restart.
  let mode = null;
  let session = null;
  let foreground = !document.hidden && document.hasFocus();
  let sampledAt = -Infinity;

  let syncing = false;
  let lastInput = -Infinity;
  let suspended = false;
  let disableSent = false;
  let blurPaused = false;
  let frameEpoch = 0;
  let pausedAtSeq = null;
  let confirmedDisable = null;
  let leaseEnd = 0;
  let inspected = null;
  let stopOutstanding = false;
  let localFailure = "";
  const axisGroups = {
    arm:["x","y","z","roll","pitch","yaw"],
    hand:["grip","thumb","tip","base","middle"]
  };
  const actionNames = new Map();
  const live = () => mode === "live";
  const focused = () => foreground && !document.hidden && document.hasFocus();
  const liveViews = ["head", "wrist"];
  const feeds = {};
  const curve = {
    catalog:null, selected:[], window:10, pending:false, catalogPending:false, nextCatalogAt:0,
    epoch:0, frame:0, data:null, error:"", catalogError:"", initialized:false, userCleared:false
  };
  const curveColors = ["#8ce7cb","#ffc281","#7db7ff","#ff8fa3","#c7a4ff","#ffe680","#62d7e6","#f59bd0"];
  const ageLimit = 250;
  const staleAfter = 600;
  const heartbeat = 250;
  const cameraTTL = 500;
  const request = (path, opts = {}) => fetch(path, {
    mode:"same-origin", credentials:"same-origin", redirect:"error", cache:"no-store", ...opts
  });


  function button(parent, id, action, label, key, html, cls = "key") {
    const el = document.createElement("button");
    el.id = id;
    el.type = "button";
    el.className = cls;
    el.dataset.action = action;
    el.setAttribute("aria-label", label);
    el.innerHTML = html;
    if (key) {
      el.setAttribute("aria-keyshortcuts", key);
      el.title = label + "  ·  " + key;
      bind(key, el);
    }
    $(parent).append(el);
    return el;
  }
  function bind(key, el) {
    const code = key.length === 1 ? (/[0-9]/.test(key) ? "Digit" : "Key") + key : key;
    keys.set(code, el);
  }
  function motion(parent, action, label, key, html, cls) {
    const el = button(parent, action.replace("+", "-plus").replace(/-$/, "-minus"), action, label, key, html, cls);
    el.disabled = true;
    actionNames.set(action, label);
    el.dataset.group = Object.keys(axisGroups).find(name => axisGroups[name].includes(action.slice(0,-1)));
    el.addEventListener("pointerenter", () => { inspected = el; if (live()) showDetails(); });
    el.addEventListener("pointerleave", () => { inspected = null; $("key-info").hidden = true; });
    motions.push(el);
  }
  bind("P", $("toggle-control"));
  bind("R", $("reset"));
  bind("Space", $("stop"));
  bind("Escape", $("stop"));
  for (const [i, key] of Object.keys(stepLabels).entries()) {
    const num = String(i+1);
    button("step-keys", "step-" + key, "step-" + key, "切换为" + stepLabels[key] + "步进", num,
      '<kbd>' + num + '</kbd>' + stepLabels[key], "step");
  }
  const moves = [
    ["z+", "上升", "Q", "↑"], ["x+", "前进", "W", "↗"], ["z-", "下降", "E", "↓"],
    ["y+", "向左", "A", "←"], ["x-", "后退", "S", "↙"], ["y-", "向右", "D", "→"]
  ];
  const turns = [
    ["roll+", "滚转", "U"], ["pitch+", "俯仰", "I"], ["yaw+", "偏航", "O"],
    ["roll-", "滚转", "J"], ["pitch-", "俯仰", "K"], ["yaw-", "偏航", "L"]
  ];
  for (const [action, text, key, symbol] of moves) {
    motion("move-keys", action, "左臂末端" + text, key,
      '<kbd>' + key + '</kbd><span><b>' + symbol + '</b>' + text + '</span>');
  }
  for (const [action, text, key] of turns) {
    const pos = action.endsWith("+");
    motion("turn-keys", action, "左臂末端" + text + (pos ? "正向" : "负向"), key,
      '<kbd>' + key + '</kbd><span>' + text + '<b>' + (pos ? "+" : "−") + '</b></span>');
  }
  for (const [action, label, key, img] of [["grip-", "张开", "Z", "spread"], ["grip+", "握合", "X", "pinch"]]) {
    motion("grip-keys", action, "三指联动" + label, key,
      icon(img) + '<span>' + label + '</span><kbd>' + key + '</kbd>', "key linked");
  }
  const fingers = [
    ["thumb", "拇指", "T", "Y", "l41"], ["tip", "食指末端", "F", "G", "l32"],
    ["base", "食指根部", "V", "B", "l31"], ["middle", "中指", "N", "M", "l11"]
  ];
  for (const [id, label, less, more, link] of fingers) {
    const row = document.createElement("div");
    row.id = "row-" + id;
    row.className = "finger-row";
    row.innerHTML = '<div class="channel"><span>' + label + '</span><output id="value-' + id +
      '">—</output></div><div class="track"><i id="bar-' + id + '"></i></div>';
    row.querySelector(".channel").title = `URDF g3_${link}j · 左手 left_g3_${link}j`;
    $("finger-keys").append(row);
    for (const [sign, key] of [["-", less], ["+", more]]) {
      motion(row.id, id + sign, label + (sign === "+" ? "增加闭合度" : "减小闭合度"), key,
        '<b>' + (sign === "+" ? "+" : "−") + '</b><kbd>' + key + '</kbd>', "key small");
    }
  }
  const names = ["前向", "左向", "上向", "滚转", "俯仰", "偏航"];
  const axes = ["X","Y","Z","Rx","Ry","Rz"];
  for (let i of [0,3,1,4,2,5]) {
    const cell = document.createElement("div");
    cell.className = "metric";
    cell.innerHTML = '<span>' + axes[i] + '</span><output id="axis-' + i + '" aria-label="' + names[i] + '">—</output>';
    $("axes").append(cell);
  }

  const canvases = {};
  for (const [view, label] of Object.entries(views)) {
    const id = "view-" + view;
    const camera = button("views", id, id, "放大" + label + "模拟视角", null,
      '<canvas aria-hidden="true"></canvas><span class="frame-status">等待画面</span><span class="view-label">' + icon("camera") + label +
      '视角</span><span class="expand">' + icon("expand") + '</span><span class="brackets" aria-hidden="true"></span>', "camera");
    canvases[view] = camera.querySelector("canvas");
    feeds[view] = {pending:false, bitmap:null, since:-Infinity, label:camera.querySelector(".frame-status")};
  }
  function selectView(view) {


    // The third, unrelated camera stays in its original slot.
    for (const [name, el] of Object.entries(canvases)) {
      const large = name === view;
      const slot = live() ? (large ? "primary" : name === "external" ? "external" : "secondary") : (name === "head" ? view : name);
      const parent = el.parentElement;
      parent.dataset.slot = live() ? slot : (large ? "primary" : slot);
      parent.setAttribute("aria-pressed", String(large));
      parent.setAttribute("aria-label", (large ? "主画面，" : "放大") + views[name] + (live() ? "相机" : "模拟视角"));
      parent.disabled = large || (live() && name === "external");
      parent.title = large ? "" : "放大" + views[name] + "视角";
    }
    schedule();
  }
  let frame = 0;
  let tween = null;
  let shown = null;
  const reduce = matchMedia("(prefers-reduced-motion: reduce)");
  function schedule() {
    if (!frame) frame = requestAnimationFrame(draw);
  }
  function draw(now) {
    frame = 0;
    if (document.hidden || !state) return;
    if (live()) {
      for (const name of liveViews) paintFrame(name);
      return;
    }
    if (mode !== "simulation") return;
    if (tween) {
      const t = Math.min(1, Math.max(0, (now - tween.start) / 130));
      const progress = 1 - (1 - t) ** 3;
      shown = {...state};
      for (const part of ["arm","hand","torso"]) {
        shown[part] = state[part].map((v, i) => tween.from[part][i] + (v - tween.from[part][i]) * progress);
      }
      if (t < 1) schedule();
      else {tween = null; shown = state;}
    } else shown = state;
    let failed = false;
    const dpr = window.devicePixelRatio || 1;
    for (const [view, el] of Object.entries(canvases)) {
      const {width, height} = el.getBoundingClientRect();
      if (!width || !height) continue;
      const w = Math.round(width*dpr);
      const h = Math.round(height*dpr);
      if (el.width !== w || el.height !== h) {el.width = w; el.height = h;}
      try {window.drawRobotScene(el, view, shown);}
      catch (err) {
        if ($("scene-error").hidden && !failed) console.error("模拟画面绘制失败", err);
        failed = true;
      }
    }
    $("scene-error").hidden = !failed;
  }
  const resize = new ResizeObserver(schedule);
  Object.values(canvases).forEach(el => resize.observe(el));
  window.addEventListener("resize", schedule);
  function units() {
    const [mm, degrees, pct] = sizes[step];
    $("move-step").textContent = mm + " mm";
    $("turn-step").textContent = degrees + "°";
    $("hand-step").textContent = pct + "%";
    $("hand-step").title = "每步改变闭合度 " + pct + " 个百分点";
    for (const k of Object.keys(sizes)) {
      $("step-" + k).setAttribute("aria-pressed", String(k === step));
    }
  }
  function report(text, kind = "") {
    $("feedback").textContent = text;
    $("feedback").title = text;
    $("feedback").parentElement.dataset.kind = kind;
  }
  const signed = v => (v > 0 ? "+" : "") + v;
  function chooseMode(nextMode) {
    mode = nextMode;
    document.body.dataset.mode = mode;
    $("mode-name").textContent = live() ? "实机模式" : "模拟模式";
    document.title = "XW5800 · " + $("mode-name").textContent;
    $("basis").textContent = live() ? "相对首帧" : "相对初始";
    $("device").innerHTML = live() ? "仅限本机终端授权" : icon("offline") + "未连接实机";
    if (live()) {
      $("move-title").childNodes[1].textContent = "基座平移";
      $("rotate-title").childNodes[1].textContent = "绕基座轴";
      const labels = ["X", "Y", "Z", "Rx", "Ry", "Rz"];
      labels.forEach((label, i) => $("axis-" + i).setAttribute("aria-label", "左臂基座 " + label));
      for (const btn of motions.filter(el => el.dataset.group === "arm")) {
        const action = btn.dataset.action;
        const i = axisGroups.arm.indexOf(action.slice(0, -1));
        const axis = labels[i % 3];
        const sign = action.endsWith("+") ? "+" : "−";
        const label = "左臂末端" + (i < 3 ? "沿基座 " : "绕基座 ") + axis + " 轴 " + sign;
        btn.querySelector("span").textContent = labels[i] + sign;
        btn.setAttribute("aria-label", label);
        actionNames.set(action, label);
      }
      $("toggle-control").removeAttribute("role");
      $("toggle-control").removeAttribute("aria-checked");
      $("reset-label").textContent = "实机禁用复原";
      $("reset").setAttribute("aria-label", "实机禁止网页复原");
      $("reset").removeAttribute("aria-keyshortcuts");
      $("stop").setAttribute("aria-label", "停止本页动作并锁定，非硬件急停");
      $("stop-label").textContent = "停止本页";
      $("view-head").querySelector(".view-label").lastChild.textContent = "头部相机";
      $("view-wrist").querySelector(".view-label").lastChild.textContent = "左腕相机";
      $("view-external").title = "";
      feeds.external.label.textContent = "未接入";
      $("view-external").querySelector(".view-label").lastChild.textContent = "外部相机";
      setupCurves();
      setupHandReset();
      setupClearFault();
    }
    selectView(initialView);
  }

  function clearFrame(name, text) {
    const feed = feeds[name];
    if (feed.bitmap) {
      feed.bitmap.close();
      feed.bitmap = null;
    }
    feed.label.textContent = text;
    feed.label.hidden = false;
    const canvas = canvases[name];
    canvas.hidden = true;
    const ctx = canvas.getContext("2d");
    if (ctx) ctx.clearRect(0, 0, canvas.width, canvas.height);
  }
  function clearFeeds(text) {
    ++frameEpoch;
    for (const name of liveViews) clearFrame(name, text);
  }
  function paintFrame(name) {
    const feed = feeds[name];
    if (!feed.bitmap) return;
    if (!online || !focused() || !state.cameras[name] || performance.now() - feed.since >= cameraTTL) {
      clearFrame(name, "画面已过期");
      return;
    }
    const canvas = canvases[name];
    canvas.hidden = false;
    const rect = canvas.getBoundingClientRect();
    const width = Math.round(rect.width * devicePixelRatio);
    const height = Math.round(rect.height * devicePixelRatio);
    if (!width || !height) return;
    if (canvas.width !== width || canvas.height !== height) {
      canvas.width = width;
      canvas.height = height;
    }
    const ctx = canvas.getContext("2d");
    const ratio = Math.min(width/feed.bitmap.width, height/feed.bitmap.height);
    const w = ratio * feed.bitmap.width, h = ratio * feed.bitmap.height;
    ctx.clearRect(0, 0, width, height);
    ctx.drawImage(feed.bitmap, (width-w)/2, (height-h)/2, w, h);
    feed.label.hidden = true;
  }
  async function fetchFrame(name) {
    const feed = feeds[name];
    if (!live() || !focused() || !online || !state.cameras[name] || feed.pending) return;
    feed.pending = true;
    const epoch = frameEpoch, started = performance.now();
    try {
      const res = await request("/api/frame/" + name, {
        signal:AbortSignal.timeout(cameraTTL), headers:{"X-Panel-Session":session}
      });
      if (!res.ok || res.headers.get("Content-Type")?.split(";")[0] !== "image/jpeg") throw new Error();
      // Fetching a cached JPEG must not reset the source frame's expiration.
      const header = res.headers.get("X-Panel-Frame-Age-Ms");
      const age = Number(header);
      if (!header?.trim() || !Number.isFinite(age) || age < 0 || age >= cameraTTL) throw new Error();
      const since = started - age;
      const bitmap = await createImageBitmap(await res.blob());
      if (epoch !== frameEpoch || !focused() || !online || !state.cameras[name]) {
        bitmap.close();
        return;
      }
      if (performance.now() - since >= cameraTTL) {
        bitmap.close();
        loseFrame(name);
        return;
      }
      feed.bitmap?.close();
      feed.bitmap = bitmap;
      feed.since = since;
      paintFrame(name);
      render();
    } catch {
      if (epoch === frameEpoch) loseFrame(name);
    } finally {feed.pending = false;}
  }

  function loseFrame(name) {
    clearFrame(name,"画面不可用或已过期");
    if (state.enabled && !locked) suspend(views[name] + "画面丢失，已请求停用");
    else render();
  }
  function curveSeries(id) {
    if (!curve.catalog?.topics) return null;
    for (const topic of curve.catalog.topics) {
      for (const series of topic.series || []) {
        if (series.id === id) return {...series, topic:topic.topic};
      }
    }
    return null;
  }
  function formatCurveValue(v) {
    if (!Number.isFinite(v)) return "—";
    const a = Math.abs(v);
    if (a >= 1000) return v.toFixed(0);
    if (a >= 100) return v.toFixed(1);
    if (a >= 10) return v.toFixed(2);
    return v.toFixed(3);
  }
  function setupCurves() {
    if (!live() || curve.initialized) return;
    const controls = $("curve-controls");
    if (!controls) return;
    curve.initialized = true;
    const select = document.createElement("select");
    select.id = "curve-series";
    select.setAttribute("aria-label", "选择要添加的曲线 topic 与字段");
    controls.append(select);
    const add = document.createElement("button");
    add.id = "curve-add";
    add.type = "button";
    add.dataset.action = "curve-add";
    add.setAttribute("aria-label", "添加曲线");
    add.textContent = "添加";
    controls.append(add);
    const clear = document.createElement("button");
    clear.id = "curve-clear";
    clear.type = "button";
    clear.dataset.action = "curve-clear";
    clear.setAttribute("aria-label", "清空全部曲线");
    clear.textContent = "清空";
    controls.append(clear);
    const win = document.createElement("select");
    win.id = "curve-window";
    win.setAttribute("aria-label", "曲线时间窗");
    for (const seconds of [5, 10, 20]) {
      const option = document.createElement("option");
      option.value = String(seconds);
      option.textContent = seconds + " 秒";
      win.append(option);
    }
    win.value = String(curve.window);
    win.addEventListener("change", () => {
      if (!live()) return;
      curve.window = Number(win.value);
      curve.epoch++;
      curve.pending = false;
      curve.data = null;
      refreshCurves();
      scheduleCurve();
    });
    controls.append(win);
    if (typeof ResizeObserver === "function") new ResizeObserver(scheduleCurve).observe($("curve-canvas"));
    updateCurveMessage();
    scheduleCurve();
  }
  function setupHandReset() {
    if ($("hand-reset")) return;
    const btn = button("grip-keys", "hand-reset", "hand_reset", "三指手复位到复位位置", null,
      icon("reset") + '<span>复位</span>', "key linked");
    btn.disabled = true;
    actionNames.set("hand_reset", "三指手复位");
    btn.dataset.group = "hand";
    btn.addEventListener("pointerenter", () => { inspected = btn; if (live()) showDetails(); });
    btn.addEventListener("pointerleave", () => { inspected = null; $("key-info").hidden = true; });
    motions.push(btn);
    $("grip-keys").classList.add("has-reset");
  }
  function setupClearFault() {
    if ($("clear-fault")) return;
    const btn = document.createElement("button");
    btn.id = "clear-fault";
    btn.type = "button";
    btn.dataset.action = "clear_fault";
    btn.className = "recover live-only";
    btn.setAttribute("aria-label", "清除面板异常锁定并重新核验");
    btn.title = "仅在控制已空闲且反馈静止时解除异常锁定";
    btn.hidden = true;
    btn.innerHTML = icon("reset") + '<span>清除异常</span>';
    $("toggle-control").before(btn);
  }
  function buildCurveOptions() {
    const select = $("curve-series");
    if (!select || !curve.catalog) return;
    select.replaceChildren();
    const presets = [];
    if (curveSeries("arm.effort.6") && curveSeries("arm.effort.7")) presets.push(["preset:wrist", "左腕 J6+J7 力矩"]);
    if (curveSeries("tactile.finger0.max")) presets.push(["preset:tactile", "三指最大触觉压力"]);
    if (presets.length) {
      const group = document.createElement("optgroup");
      group.label = "快捷预设";
      for (const [value, label] of presets) {
        const option = document.createElement("option");
        option.value = value;
        option.textContent = label;
        group.append(option);
      }
      select.append(group);
    }
    for (const topic of curve.catalog.topics || []) {
      const group = document.createElement("optgroup");
      group.label = topic.topic;
      for (const series of topic.series || []) {
        const option = document.createElement("option");
        option.value = series.id;
        option.textContent = series.label + "（" + series.unit + "）";
        group.append(option);
      }
      select.append(group);
    }
  }
  function renderCurveLegend() {
    const legend = $("curve-legend");
    if (!legend) return;
    legend.replaceChildren();
    curve.selected.forEach((id, index) => {
      const meta = curveSeries(id) || {id, label:id, unit:"", topic:""};
      const chip = document.createElement("span");
      chip.className = "curve-chip";
      const dot = document.createElement("i");
      dot.className = "curve-dot";
      dot.style.background = curveColors[index % curveColors.length];
      const label = document.createElement("span");
      label.textContent = meta.label;
      label.title = meta.topic ? meta.topic + " · " + meta.unit : meta.label;
      const out = document.createElement("output");
      out.id = "curve-value-" + index;
      const remove = document.createElement("button");
      remove.type = "button";
      remove.id = "curve-remove-" + index;
      remove.className = "curve-remove";
      remove.dataset.action = "curve-remove";
      remove.dataset.series = id;
      remove.setAttribute("aria-label", "移除曲线 " + meta.label);
      remove.title = "移除 " + meta.label;
      remove.textContent = "×";
      chip.append(dot, label, out, remove);
      legend.append(chip);
    });
    updateCurveValues();
  }
  function updateCurveValues() {
    if (!curve.initialized) return;
    const byId = new Map((curve.data?.series || []).map(series => [series.id, series]));
    curve.selected.forEach((id, index) => {
      const out = $("curve-value-" + index);
      if (!out) return;
      const samples = byId.get(id)?.samples;
      const last = samples?.length ? samples[samples.length - 1] : null;
      const meta = curveSeries(id);
      out.textContent = last && Number.isFinite(last[1]) ?
        formatCurveValue(last[1]) + (meta?.unit ? " " + meta.unit : "") : "—";
    });
  }
  function updateCurveMessage() {
    const empty = $("curve-empty");
    if (!empty) return;
    const hasSamples = (curve.data?.series || []).some(series => (series.samples || []).length);
    if (curve.selected.length && hasSamples) {
      empty.hidden = true;
      return;
    }
    empty.hidden = false;
    empty.textContent = curve.catalogError ? "曲线接口暂不可用" :
      !curve.catalog ? "正在加载可用 topic…" :
      !curve.selected.length ? "添加曲线，例如左腕 J6/J7 力矩或三指触觉压力" :
      curve.error ? curve.error : "等待实时数据…";
  }
  function curveAction(btn) {
    if (!live() || !curve.initialized) return;
    if (btn.dataset.action === "curve-add") {
      const select = $("curve-series");
      if (!select) return;
      const value = select.value;
      if (value === "preset:wrist") addCurveSeries(["arm.effort.6", "arm.effort.7"]);
      else if (value === "preset:tactile") addCurveSeries(["tactile.finger0.max", "tactile.finger1.max", "tactile.finger2.max"]);
      else if (value) addCurveSeries([value]);
    } else if (btn.dataset.action === "curve-clear") {
      curve.selected = [];
      curve.userCleared = true;
      curve.epoch++;
      curve.pending = false;
      curve.data = null;
      curve.error = "";
      renderCurveLegend();
      refreshCurves();
      scheduleCurve();
    } else if (btn.dataset.action === "curve-remove") {
      curve.selected = curve.selected.filter(id => id !== btn.dataset.series);
      curve.epoch++;
      curve.pending = false;
      curve.data = null;
      renderCurveLegend();
      refreshCurves();
      scheduleCurve();
    }
  }
  function addCurveSeries(ids) {
    if (!curve.catalog) return;
    const known = new Set();
    for (const topic of curve.catalog.topics || []) {
      for (const series of topic.series || []) known.add(series.id);
    }
    const room = Math.max(0, (curve.catalog.max_series || 8) - curve.selected.length);
    const next = ids.filter(id => known.has(id) && !curve.selected.includes(id)).slice(0, room);
    if (!next.length) return;
    curve.selected.push(...next);
    curve.epoch++;
    curve.pending = false;
    curve.data = null;
    curve.userCleared = false;
    renderCurveLegend();
    refreshCurves();
    scheduleCurve();
  }
  async function refreshCurves() {
    if (!live() || !online || document.hidden || !focused() || !curve.initialized) return;
    if (!curve.catalog) {
      if (curve.catalogPending || performance.now() < curve.nextCatalogAt) return;
      curve.catalogPending = true;
      try {
        const res = await request("/api/curves", {signal:AbortSignal.timeout(2500)});
        const body = await res.json();
        if (!res.ok || !body?.catalog || !Array.isArray(body.catalog.topics)) throw new Error();
        if (!live()) return;
        curve.catalog = body.catalog;
        curve.catalogError = "";
        curve.nextCatalogAt = 0;
        buildCurveOptions();
        if (!curve.userCleared && !curve.selected.length) {
          const defaults = ["arm.effort.6", "arm.effort.7"].filter(id => curveSeries(id));
          if (defaults.length) {
            curve.selected.push(...defaults);
            renderCurveLegend();
          }
        }
        curve.epoch++;
      } catch {
        curve.catalogError = "曲线接口暂不可用";
        curve.nextCatalogAt = performance.now() + 2000;
        updateCurveMessage();
        scheduleCurve();
        return;
      } finally {
        curve.catalogPending = false;
        scheduleCurve();
      }
    }
    if (!curve.selected.length) {
      curve.data = null;
      curve.error = "";
      updateCurveValues();
      updateCurveMessage();
      scheduleCurve();
      return;
    }
    if (curve.pending) return;
    const ids = curve.selected.slice();
    const windowS = curve.window;
    const epoch = curve.epoch;
    curve.pending = true;
    try {
      const params = new URLSearchParams({series:ids.join(","), window:String(windowS)});
      const res = await request("/api/curves?" + params.toString(), {signal:AbortSignal.timeout(2500)});
      const body = await res.json();
      if (!res.ok || !body || !Array.isArray(body.series)) throw new Error();
      if (!live() || !focused() || epoch !== curve.epoch || windowS !== curve.window) return;
      curve.data = body;
      curve.error = "";
      updateCurveValues();
      updateCurveMessage();
      scheduleCurve();
    } catch {
      if (live() && epoch === curve.epoch) {
        curve.error = "曲线数据不可用";
        updateCurveMessage();
        scheduleCurve();
      }
    } finally {
      curve.pending = false;
    }
  }
  function scheduleCurve() {
    if (curve.frame) return;
    curve.frame = requestAnimationFrame(() => {
      curve.frame = 0;
      drawCurve();
    });
  }
  function drawCurve() {
    if (!live()) return;
    const canvas = $("curve-canvas");
    if (!canvas || !canvas.getClientRects().length) {
      updateCurveMessage();
      return;
    }
    const rect = canvas.getBoundingClientRect();
    if (!rect.width || !rect.height) return;
    const dpr = window.devicePixelRatio || 1;
    const width = Math.round(rect.width * dpr);
    const height = Math.round(rect.height * dpr);
    if (canvas.width !== width || canvas.height !== height) {
      canvas.width = width;
      canvas.height = height;
    }
    const ctx = canvas.getContext("2d");
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    ctx.clearRect(0, 0, rect.width, rect.height);
    updateCurveMessage();
    const dataById = new Map((curve.data?.series || []).map(series => [series.id, series]));
    const plotted = curve.selected.map(id => dataById.get(id)).filter(Boolean);
    const values = [];
    for (const series of plotted) {
      for (const point of series.samples || []) {
        if (Array.isArray(point) && point.length >= 2 && Number.isFinite(point[0]) && Number.isFinite(point[1])) {
          values.push(point[1]);
        }
      }
    }
    if (!values.length) return;
    let lo = Math.min(...values);
    let hi = Math.max(...values);
    if (hi - lo < 1e-9) {
      const pad = Math.max(Math.abs(hi) * 0.05, 0.5);
      lo -= pad;
      hi += pad;
    } else {
      const pad = (hi - lo) * 0.08;
      lo -= pad;
      hi += pad;
    }
    const left = 50, right = 8, top = 6, bottom = 18;
    const plotW = Math.max(1, rect.width - left - right);
    const plotH = Math.max(1, rect.height - top - bottom);
    ctx.font = '10px "SFMono-Regular",Consolas,"Liberation Mono",monospace';
    ctx.lineWidth = 1;
    ctx.strokeStyle = "rgba(255,255,255,0.07)";
    ctx.fillStyle = "#aeb6bf";
    ctx.textAlign = "right";
    ctx.textBaseline = "middle";
    for (let i = 0; i <= 4; i++) {
      const y = top + plotH * i / 4;
      ctx.beginPath();
      ctx.moveTo(left, y);
      ctx.lineTo(rect.width - right, y);
      ctx.stroke();
      ctx.fillText(formatCurveValue(hi - (hi - lo) * i / 4), left - 6, y);
    }
    const windowS = curve.window;
    const stepS = windowS <= 5 ? 1 : windowS <= 10 ? 2 : 5;
    ctx.textBaseline = "top";
    for (let s = -windowS; s <= 0; s += stepS) {
      const x = left + (s + windowS) / windowS * plotW;
      ctx.strokeStyle = "rgba(255,255,255,0.045)";
      ctx.beginPath();
      ctx.moveTo(x, top);
      ctx.lineTo(x, top + plotH);
      ctx.stroke();
      ctx.fillStyle = "rgba(190,198,207,0.62)";
      ctx.textAlign = s === 0 ? "right" : "center";
      ctx.fillText(s === 0 ? "现在" : s + "s", x, top + plotH + 4);
    }
    plotted.forEach(series => {
      const index = curve.selected.indexOf(series.id);
      const color = curveColors[(index < 0 ? 0 : index) % curveColors.length];
      const points = (series.samples || []).filter(point =>
        Array.isArray(point) && point.length >= 2 && Number.isFinite(point[0]) && Number.isFinite(point[1]));
      if (!points.length) return;
      ctx.strokeStyle = color;
      ctx.lineWidth = 1.6;
      ctx.lineJoin = "round";
      ctx.beginPath();
      points.forEach((point, i) => {
        const t = Math.min(1, Math.max(0, (point[0] + windowS) / windowS));
        const x = left + t * plotW;
        const y = top + (hi - point[1]) / (hi - lo) * plotH;
        if (i) ctx.lineTo(x, y);
        else ctx.moveTo(x, y);
      });
      ctx.stroke();
      const last = points[points.length - 1];
      const lx = left + Math.min(1, Math.max(0, (last[0] + windowS) / windowS)) * plotW;
      const ly = top + (hi - last[1]) / (hi - lo) * plotH;
      ctx.fillStyle = color;
      ctx.beginPath();
      ctx.arc(lx, ly, 2, 0, Math.PI * 2);
      ctx.fill();
    });
  }
  function camerasReady() {
    return liveViews.every(name => state.cameras[name] && feeds[name].bitmap &&
      performance.now() - feeds[name].since < cameraTTL);
  }
  function valid(s) {
    if (!s || !["live","simulation"].includes(s.mode) || (mode && mode !== s.mode)) return false;
    if (!Number.isSafeInteger(s.seq) || s.seq < 0 ||
        !["busy","enabled","stopped"].every(k => typeof s[k] === "boolean")) return false;
    const hardware = s.mode === "live";
    if (hardware && s.hand_rad != null && !(Array.isArray(s.hand_rad) && s.hand_rad.length === 4 &&
        s.hand_rad.every(v => v === null || Number.isFinite(v)))) return false;
    if (hardware && !(typeof s.session === "string" && s.session.length >= 8 &&
        (!session || session === s.session) && typeof s.reason === "string" && typeof s.ready === "boolean" &&
        (s.no_auth === undefined || typeof s.no_auth === "boolean") &&
        (s.recoverable === undefined || typeof s.recoverable === "boolean") &&
        (s.other_page === undefined || typeof s.other_page === "boolean") &&
        Number.isFinite(s.expires_ms) && s.expires_ms >= 0 &&
        (!s.blocked || (typeof s.blocked === "object" && !Array.isArray(s.blocked) &&
          Object.values(s.blocked).every(v => typeof v === "string"))) &&
        (s.last === null || (typeof s.last?.ok === "boolean" && typeof s.last.action === "string" &&
          typeof s.last.message === "string")) &&
        Array.isArray(s.available) && s.available.every(a => typeof a === "string") &&
        (s.age_ms === null || (Number.isFinite(s.age_ms) && s.age_ms >= 0)) &&
        s.cameras && s.cameras.external === false && liveViews.every(k => typeof s.cameras[k] === "boolean"))) return false;
    return [6,4,2].every((n,i) => {
      const a = s[["arm","hand","torso"][i]];
      return (hardware && a === null) || (Array.isArray(a) && a.length === n &&
        a.every(v => (hardware && v === null) || Number.isFinite(v)));
    });
  }
  function stale() {
    return performance.now() - sampledAt >= staleAfter || state.age_ms === null || state.age_ms > ageLimit;
  }
  function hasValue(action) {
    const axis = action.slice(0,-1);
    const hasHand = i => Number.isFinite(state.hand?.[i]) || Number.isFinite(state.hand_rad?.[i]);
    if (action === "hand_reset") return fingers.every((_,i) => hasHand(i));
    if (axis === "grip") return fingers.every((_,i) => hasHand(i));
    const finger = fingers.findIndex(([name]) => name === axis);
    if (finger >= 0) return hasHand(finger);
    return Number.isFinite(state.arm?.[axisGroups.arm.indexOf(axis)]);
  }
  function supported(btn) {
    const action = btn.dataset.action;
    return online && focused() && !stale() && state.ready && !state.blocked?.[btn.dataset.group] &&
      !state.blocked?.[action] && state.available.includes(action) && hasValue(action);
  }
  function active() {
    return online && state.enabled && !state.stopped && !locked &&
      (!live() || (focused() && state.ready && !stale() && camerasReady() &&
        performance.now() < leaseEnd && !syncing && !suspended));
  }
  function allowed(btn) {
    return active() && !pending && !state.busy && (!live() || supported(btn));
  }
  function showDetails() {
    if (!inspected) return;
    $("key-info").textContent = inspected.title;
    $("key-info").hidden = false;
  }
  function renderCapabilities(reason) {
    const groups = {arm:[],hand:[]};
    for (const btn of motions) {
      const {action,group} = btn.dataset;
      const usable = supported(btn);
      const axisReason = !online || !focused() ? reason :
        state.blocked?.[action] || state.blocked?.[group] ||
        (stale() ? reason : !hasValue(action) ? "该方向缺少实测反馈" : !state.ready ? reason :
          !state.available.includes(action) ? "服务端未开放该方向" : "");
      btn.disabled = !allowed(btn);
      btn.dataset.supported = String(usable);
      btn.setAttribute("aria-disabled",String(btn.disabled));
      btn.dataset.reason = axisReason || (btn.disabled ? $("availability").textContent : "");
      const shortcut = btn.getAttribute("aria-keyshortcuts");
      btn.title = actionNames.get(action) + (shortcut ? " · " + shortcut : "") +
        " · " + (btn.dataset.reason || "可单步操作");
      btn.setAttribute("aria-description",btn.dataset.reason);
      if (usable) groups[group].push(shortcut || "复位");
    }
    for (const [group,keys] of Object.entries(groups)) {
      const label = $("support-" + group);
      const missing = motions.filter(btn => btn.dataset.group === group && btn.dataset.supported === "false");
      const reasons = new Map();
      for (const btn of missing) {
        const why = btn.dataset.reason;
        if (!reasons.has(why)) reasons.set(why,[]);
        reasons.get(why).push(btn.querySelector("kbd")?.textContent || "复位");
      }
      const details = Array.from(reasons, ([why,labels]) =>
        (keys.length || reasons.size > 1 ? labels.join(" ") + " " : "") + why).join(" · ");
      const supportedKeys = keys.length ? "支持 " + keys.join(" ") : "";
      const message = [supportedKeys,details].filter(Boolean).join("  ·  ");
      label.textContent = label.title = message;
      label.dataset.usable = String(!!keys.length);
    }
    showDetails();
  }
  function renderLive() {
    const expired = stale();
    const busy = state.busy || !!pending;
    const bench = state.no_auth === true;
    const remaining = Math.max(0,leaseEnd-performance.now());
    const noView = !camerasReady();
    const status = !online ? "offline" : !focused() ? "paused" :
      expired && state.age_ms !== null ? "stale" :
      state.preview && !expired && !noView && state.arm && state.arm_joints && state.hand_rad && state.torso ? "readonly" :
      !state.ready || expired || noView ? "unavailable" :
      locked || suspended || (state.enabled && (state.stopped || !remaining)) ? "locked" :
      !state.enabled ? "readonly" : syncing ? "syncing" : busy ? "busy" : "enabled";
    document.body.dataset.status = status;
    $("availability").textContent = {
      offline:"已失联", paused:"已暂停", stale:"反馈过期", unavailable:"不可用",
      locked:"已锁定", readonly:"只读", syncing:"同步中", busy:"执行中", enabled:"已使能"
    }[status];
    $("session-id").textContent = "会话 " + session.slice(0,8);
    $("device").textContent = bench ? "bench 免授权" : "仅限本机终端授权";
    const review = $("field-review");
    review.hidden = !state.preview;
    if (!state.preview) review.open = false;
    $("lease").textContent = online && focused() && state.enabled && !locked ?
      (bench ? "bench 免授权" : "剩余 " + Math.ceil(remaining/1000) + " s") : "";
    $("freshness").textContent = online && focused() && state.age_ms !== null ?
      "采样时延 " + Math.round(state.age_ms) + " ms" : "反馈 —";
    let reason = !online ? "状态未确认，已锁定本页" : !focused() ? "窗口失焦，已请求停用本页" :
      expired ? "反馈缺失或已过期 · " + state.reason : !state.ready ? state.reason || "反馈不可用" :
      noView ? "等待头部与左腕新鲜画面" :
      suspended ? "本页已锁定，等待确认停用" :
      status === "locked" ? "本页锁定 · 需终端重新授权" : !state.enabled ?
      (bench ? "bench 已停用 · 点击“启用控制”" : "终端授权 enable " + session.slice(0,8)) :
      state.reason || "仅限本页单步操作";
    const recoverable = bench && state.recoverable === true;
    const otherPage = bench && state.other_page === true;
    if (recoverable) reason += " · 可点“清除异常”重新核验";
    else if (otherPage) reason += " · 可点“接管控制”";
    $("reason").textContent = $("reason").title = reason;
    $("stop-state").textContent = stopOutstanding ? "停稳未确认" :
      online && state.stop_status === "confirmed" ? "已确认停稳交还" : "仅停止本页动作";
    const toggle = $("toggle-control");
    if (state.enabled) {
      toggle.dataset.action = "disable";
      toggle.setAttribute("aria-label", "停用本页实机控制");
      toggle.setAttribute("aria-keyshortcuts", "P");
      toggle.disabled = !online || !focused() || ["disable","stop"].includes(pending?.action);
      $("toggle-label").textContent = bench || !toggle.disabled ? "停用本页" : "仅终端使能";
    } else if (bench) {
      const takeover = state.other_page === true && !recoverable;
      toggle.dataset.action = "enable";
      toggle.setAttribute("aria-label", takeover ? "接管本页 bench 控制" : "启用本页 bench 控制");
      toggle.setAttribute("aria-keyshortcuts", "P");
      toggle.disabled = !online || !focused() || state.busy || !!pending || !(state.ready || takeover);
      $("toggle-label").textContent = takeover ? "接管本页" : "启用控制";
    } else {
      toggle.dataset.action = "disable";
      toggle.setAttribute("aria-label", "停用本页实机控制");
      toggle.setAttribute("aria-keyshortcuts", "P");
      toggle.disabled = true;
      $("toggle-label").textContent = "仅终端使能";
    }
    $("reset").disabled = true;
    $("stop").disabled = !session || pending?.action === "stop" || !focused();
    const recover = $("clear-fault");
    recover.hidden = !recoverable;
    recover.disabled = !online || !focused() || state.busy || !!pending;
    recover.setAttribute("aria-disabled", String(recover.disabled));
    renderCapabilities(reason);
    renderValues(online && focused() && !expired);
  }

  function renderValues(known) {
    const value = (part,i) => known ? state[part]?.[i] : null;
    const fmt = (v,unit,sign=true) => {
      if (!Number.isFinite(v)) return "—";
      const n = live() ? Number(v.toFixed(1)) : v;
      return (sign ? signed(n) : n) + unit;
    };
    $("seq").textContent = "#" + String(state.seq).padStart(4,"0");
    for (let i=0; i<6; ++i) {
      const el = $("axis-" + i);
      const v = value("arm",i);
      el.textContent = fmt(v,i < 3 ? " mm" : "°");
      el.classList.toggle("changed",Number.isFinite(v) && v !== 0);
    }
    for (const [i,[id]] of fingers.entries()) {
      const v = value("hand", i);
      const radians = value("hand_rad",i);
      const showAngle = live() && !Number.isFinite(v) && Number.isFinite(radians);
      const channel = $("value-" + id);
      channel.textContent = showAngle ? radians.toFixed(3) + " rad" : fmt(v,"%",false);
      channel.parentElement.parentElement.classList.toggle("raw", showAngle);
      $("bar-" + id).parentElement.hidden = live() && !Number.isFinite(v);
      $("bar-" + id).style.width = (Number.isFinite(v) ? Math.min(100,Math.max(0,v)) : 0) + "%";
    }
    ["waist","knee"].forEach((id,i) => $("value-" + id).textContent = fmt(value("torso",i),"°"));
  }
  function render() {
    if (live()) return renderLive();
    const on = active();
    const busy = !!pending || !!state?.busy;
    const stopped = locked || state?.stopped;
    const toggle = $("toggle-control");
    document.body.dataset.status = !online ? "offline" : stopped ? "stopped" : on ? "enabled" : "disabled";
    toggle.dataset.action = on ? "disable" : "enable";
    toggle.setAttribute("aria-label", on ? "禁用模拟控制" : "启用模拟控制");
    toggle.setAttribute("aria-keyshortcuts","P");
    toggle.setAttribute("aria-checked", String(!!on));
    toggle.disabled = !online;
    toggle.setAttribute("aria-disabled", String(!online || busy));
    $("toggle-label").textContent = !online ? (uiReady ? "服务离线" : "正在同步") : stopped ? "已锁定 · 启用" : on ? "控制已启用" : "控制已禁用";
    $("stop").disabled = !online || pending?.action === "stop";
    $("reset").disabled = !online || busy;
    for (const btn of motions) {
      btn.disabled = !on;
      btn.setAttribute("aria-disabled",String(!on || busy));
    }
    if (state) renderValues(true);
  }
  function receive(next, posted, sentAt) {
    if (!valid(next)) throw new Error("状态无效");
    if (!mode) {
      if ((location.port === "8765" && next.mode !== "simulation") ||
          (location.port === "8766" && next.mode !== "live")) throw new Error("端口模式不匹配");
      if (next.mode === "live") session = next.session;
      chooseMode(next.mode);
    }
    const moved = state?.seq !== next.seq;
    const replaced = state && next.seq < state.seq;
    if (replaced && live()) throw new Error("服务已变化");
    if (replaced) locked = true;
    if (posted === "enable" && next.enabled && !next.stopped && !next.error && !live()) locked = false;
    const glide = !live() && moved && shown && !replaced && posted && next.enabled && !next.stopped && !reduce.matches;
    const previouslyOn = state?.enabled;
    state = next;
    uiReady = true;
    online = true;
    sampledAt = sentAt;
    if (live()) {
      leaseEnd = sentAt + next.expires_ms;
      if (next.stop_status === "pending" || next.stop_status === "unconfirmed") stopOutstanding = true;
      else if (!next.busy && !pending && (next.stop_status === "confirmed" || next.stop_status === null)) stopOutstanding = false;
      // A terminal grant may be consumed by the first focused heartbeat.
      // Only a later grant after an acknowledged blur lock can reopen this page.
      const granted = next.enabled && next.last?.action === "enable" && next.last.ok &&
        pausedAtSeq !== null && confirmedDisable !== null && next.seq > confirmedDisable &&
        confirmedDisable > pausedAtSeq;
      if ((!next.enabled || granted) && !posted && !pending && focused()) {
        pausedAtSeq = confirmedDisable = null;
        locked = false;
        suspended = false;
        disableSent = false;
      }
      if (blurPaused && next.enabled && focused() && !posted && !pending) {
        blurPaused = false;
        locked = false;
        suspended = false;
        disableSent = false;
        pausedAtSeq = confirmedDisable = null;
      }
      if (next.no_auth === true && !next.enabled && focused() && blurPaused && next.ready &&
          !next.busy && !pending && !posted && !localFailure) {
        blurPaused = false;
        setTimeout(() => {
          if (live() && focused() && state?.no_auth === true && !state.enabled && state.ready && !pending && !state.busy) {
            post("enable");
          }
        }, 0);
      }
      if (next.enabled && (!next.ready || stale() || !liveViews.every(name => next.cameras[name]) ||
          next.stopped || performance.now() >= leaseEnd) && !locked) {
        suspend("画面、授权或反馈异常，已请求停用");
        return;
      }
      if (previouslyOn !== next.enabled || !next.ready || next.busy || next.stopped) {
        if (!["stop","disable"].includes(pointer?.action)) pointer = null;
      }
      for (const name of liveViews) {
        if (!next.cameras[name]) clearFrame(name,"无可用画面");
        else fetchFrame(name);
      }
    } else if (moved || posted) {
      tween = glide ? {from:shown, start:performance.now()} : null;
      schedule();
    }
    render();
  }
  const baseOK = location.protocol === "http:" && ["127.0.0.1","localhost"].includes(location.hostname);
  let checking = false;
  let nextCheck = null;
  function planRefresh(ms) {
    clearTimeout(nextCheck);
    if (baseOK && !document.hidden && (!live() || focused())) nextCheck = setTimeout(refresh,ms);
  }
  async function refresh() {
    if (checking || document.hidden || !baseOK || (live() && !focused())) return;
    const mark = version;
    const start = performance.now();
    checking = true;
    try {
      const res = await request("/api/state", {
        headers:session ? {"X-Panel-Session":session} : {},
        signal:AbortSignal.timeout(live() ? staleAfter : 2200)
      });
      const next = await res.json();
      if (mark !== version || (!live() && pending)) return;
      if (!res.ok || !valid(next)) throw new Error();
      if (live() && pending && next.seq < state.seq) return;
      const changed = !online || next.seq !== state?.seq || (live() && (next.last?.action !== state?.last?.action ||
        next.last?.message !== state?.last?.message || next.last?.ok !== state?.last?.ok));
      syncing = false;
      receive(next, null, start);
      if (live() && !focused()) {suspend("本页已失焦");return;}
      if (changed && !pending && !suspended) {
        if (live()) {
          if (localFailure && !next.enabled) report(localFailure, "error");
          else {
            localFailure = "";
            receipt(next.last);
          }
        } else report(locked ? "本页已锁定" : next.last?.message || "模拟就绪，等待操作");
      }
    } catch {
      if (mark === version) disconnected(false);
    } finally {
      checking = false;
      planRefresh(live() ? Math.max(0, heartbeat - (performance.now()-start)) : 2500);
    }
  }
  function transmit(action,keepalive=false) {
    const body = {id:crypto.randomUUID(),seq:state.seq,action,step};
    if (live()) body.session = session;
    return request("/api/command",{
      method:"POST", headers:{"Content-Type":"application/json"}, body:JSON.stringify(body),
      keepalive, signal:AbortSignal.timeout(live() ? 24000 : 2400)
    });
  }
  function receipt(last) {
    if (!last) {report("暂无操作");return;}
    if (["stop","disable"].includes(last.action) && !last.ok && state.busy) stopOutstanding = true;
    const name = actionNames.get(last.action);
    const label = name ? name + " · " : "";
    report(label + last.message, last.ok ? "ok" : "error");
  }
  function suspend(message,blur=false) {
    releaseInput();
    if (!live()) return;
    const mark = ++version;
    const resume = blur && state?.no_auth === true;
    locked = true;
    pending = null;
    clearFeeds("画面已暂停");
    if (!disableSent) {
      disableSent = true;
      if (blur) pausedAtSeq = state.seq;
      transmit("disable",true).then(async res => {
        const next = await res.json();
        if (version !== mark) return;
        if (!res.ok || !valid(next) || next.enabled || next.error || next.last?.action !== "disable") throw new Error();
        if (next.stop_status === "pending" || next.stop_status === "unconfirmed") stopOutstanding = true;
        else if (next.stop_status === null && !next.busy) stopOutstanding = false;
        if (blur) confirmedDisable = next.seq;
        if (focused() && resume && !localFailure) {
          blurPaused = true;
          receive(next, null, performance.now());
          return;
        }
        if (!localFailure && !focused()) receipt(next.last);
      }).catch(() => {
        if (mark === version && suspended) report("停用未确认，请检查现场", "error");
      });
    }
    suspended = true;
    render();
    report(message, "error");
  }
  function disconnected(stop) {
    uiReady = true;
    online = false;
    locked = true;
    tween = null;
    if (live()) suspend(stop ? "停止未确认，请检查现场" : "失联 · 停用未确认，请检查现场");
    else {
      render();
      report(stop ? "停止未确认 · 已锁定本页" : "服务已断开 · 操作未确认", "error");
    }
  }
  async function post(action) {
    const mark = ++version;
    const start = performance.now();
    const sentSeq = state.seq;
    const safety = action === "stop" || action === "disable";
    if (live() && (safety || action === "enable")) blurPaused = false;
    if (live()) {
      localFailure = "";
      if (safety && (state.busy || pending)) stopOutstanding = true;
      if (!safety) report((action === "enable" ? "启用控制" : actionNames.get(action)) +
        (action === "enable" ? "" : " · " + stepLabels[step]) + " · 等待回执");
    }
    pending = {action, mark};
    if (action === "stop" || (live() && safety)) {
      locked = true;
      tween = null;
      for (const el of motions) el.classList.remove("pressed");
      report(action === "stop" ? "正在停止本页…" : "正在停用本页…","error");
      schedule();
    }
    render();
    try {
      const res = await transmit(action, live() && safety);
      const next = await res.json();
      if (version !== mark) return;
      if (!valid(next) || (!res.ok && !next.error) ||
          (res.ok && !next.error && (next.last?.action !== action || next.seq <= sentSeq))) throw new Error();
      const error = next.error || (next.last?.ok === false && next.last.message);
      const recovery = action === "clear_fault";
      if (live() && safety) {
        if (!next.last?.ok || next.enabled || next.busy) stopOutstanding = true;
        else if (next.stop_status === null || next.stop_status === "confirmed") stopOutstanding = false;
      }
      if (live() && recovery) {
        if (error) {
          localFailure = error;
          locked = true;
          report(error, "error");
        } else {
          localFailure = "";
          locked = false;
          suspended = false;
          blurPaused = false;
          stopOutstanding = false;
        }
      } else if (live() && (error || (safety && next.enabled))) {
        const fatal = next.stop_status === "unconfirmed" || next.recoverable === true;
        if (!safety) {
          if (fatal) {localFailure = error; suspend(error);}
          else {localFailure = ""; report(error || "动作未完成，已停在当前位置，可继续下一条", "error");}
        } else {locked = true; suspended = true;}
      }
      // Command replies can arrive long after their feedback was sampled.
      // Keep the lease GET authoritative while waiting for an action result.
      if (!live()) receive(next,action,start);
      else if (next.seq >= state.seq) state = {...state, seq:next.seq, last:next.last};
      if (version !== mark) return;
      const text = error || next.last?.message || "状态已更新";
      if (live() && !error && !(safety && next.enabled)) {
        receipt(next.last);
      } else report(safety && next.enabled && live() ? "停用未确认" : text, error || next.stopped ? "error" : "ok");
    } catch {
      if (version === mark) disconnected(safety);
    } finally {
      if (version === mark) {
        pending = null;
        if (live()) {
          ++version;
          syncing = true;
          planRefresh(0);
        }
        render();
      }
    }
  }
  const timers = new WeakMap();
  function flash(btn) {
    clearTimeout(timers.get(btn));
    btn.classList.add("pressed");
    timers.set(btn,setTimeout(() => btn.classList.remove("pressed"),180));
  }
  function operate(btn) {
    const value = btn.dataset.action;
    if (value.startsWith("curve-")) {
      if (live()) curveAction(btn);
      return;
    }
    if (value.startsWith("view-")) {
      if (!btn.disabled) selectView(value.slice(5));
      return;
    }
    if (value.startsWith("step-")) {
      step = value.slice(5);
      units();
      const [distance, angle, hand] = sizes[step];
      if (!live()) report(stepLabels[step] + "步进 · " + distance + " mm / " + angle + "° / 手 " + hand + "%");
      return;
    }
    if (!focused()) return;
    if (live()) {
      if (value === "reset" || (value === "enable" && state.no_auth !== true)) {report("实机网页禁止此操作","error");return;}
      if (value === "clear_fault") {
        if (btn.disabled || pending || state?.busy) {report("当前不可清除异常","error");return;}
        flash(btn);
        post(value);
        return;
      }
      if (value === "stop" || value === "disable") {
        if (btn.disabled || pending?.action === "stop") return;
      } else if (value === "enable") {
        if (btn.disabled || pending) {report("当前不可启用","error");return;}
        flash(btn);
        post(value);
        return;
      } else {
        if (!allowed(btn) || performance.now()-lastInput < 260) {
          report("当前不可执行，未提交","error");
          return;
        }
        lastInput = performance.now();
      }
      flash(btn);
      post(value);
      return;
    }
    if (!online) { report("未连接模拟服务","error"); return; }
    if (value === "stop" && pending?.action === "stop") return;
    if (value !== "stop" && (pending || state.busy)) {report("处理中，未追加操作","error");return;}
    if (btn.disabled) {report("控制已锁定 · 请手动启用","error");return;}
    flash(btn);
    post(value);
  }
  let pointer = null;
  const held = new Set();
  document.addEventListener("pointerdown", event => {
    const btn = event.target.closest("button");
    if (!focused() || !event.isPrimary || event.button !== 0 || !btn || btn.disabled || document.hidden) {
      pointer = null;
      return;
    }
    pointer = {seq:state?.seq, step, btn, id:event.pointerId, x:event.clientX, y:event.clientY, valid:true,
      blocked:!!pending || !!state?.busy, action:btn.dataset.action};
  }, true);
  document.addEventListener("pointermove", e => {
    if (pointer && e.pointerId === pointer.id && Math.hypot(e.clientX-pointer.x, e.clientY-pointer.y)>9) pointer.valid=false;
  }, true);
  document.addEventListener("pointercancel", () => pointer = null, true);
  document.addEventListener("pointerup", e => {
    if (pointer && e.pointerId === pointer.id && Math.hypot(e.clientX-pointer.x, e.clientY-pointer.y)>9) pointer.valid=false;
  }, true);
  document.addEventListener("dragstart", e => {pointer = null;e.preventDefault();});
  document.addEventListener("click", event => {
    const btn = event.target.closest("button");
    if (!btn || btn.disabled || !event.isTrusted) return;
    const local = ["step-","view-","curve-"].some(prefix => btn.dataset.action.startsWith(prefix));
    const direct = local || ["enable", "disable", "stop", "clear_fault"].includes(btn.dataset.action);
    if (live() && motions.includes(btn) && (!event.detail || event.detail > 1)) return;
    if (!direct && event.detail && (!pointer?.valid || pointer.btn !== btn ||
        Math.hypot(event.clientX - pointer.x, event.clientY - pointer.y) > 9 ||
        (event.pointerId > 0 && event.pointerId !== pointer.id))) return;
    const down = pointer;
    pointer = null;
    if (!direct && event.detail && down.action !== "stop" && down.action !== "disable" &&
        (down.blocked || down.action !== btn.dataset.action || (live() && (down.seq !== state.seq || down.step !== step)))) {
      report("状态变化，未追加操作","error");
      return;
    }
    operate(btn);
  });
  document.addEventListener("keydown", e => {
    if (!e.isTrusted || document.hidden || !document.hasFocus()) return;
    const stop = e.code === "Space" || e.code === "Escape";
    if (!stop && e.isComposing) return;
    const enter = e.code === "Enter" || e.code === "NumpadEnter";
    const btn = enter ? e.target.closest?.("button") : keys.get(e.code);
    if (!btn) return;
    if (live() && enter && btn !== $("stop") && btn !== $("toggle-control") && btn !== $("clear-fault") && !["view-","step-","curve-"].some(prefix => btn.dataset.action.startsWith(prefix))) {
      e.preventDefault();
      return;
    }
    if (!stop && (e.metaKey || e.altKey || e.ctrlKey || e.shiftKey)) {
      if (enter) e.preventDefault();
      return;
    }
    e.preventDefault();
    if (held.has(e.code) || e.repeat) return;
    held.add(e.code);
    operate(btn);
  });
  document.addEventListener("keyup", e => {
    held.delete(e.code);
    if (e.code === "Space" || e.code === "Enter" || e.code === "NumpadEnter") e.preventDefault();
  });
  function releaseInput() {pointer = null;held.clear();}
  function leave() {
    if (!foreground) return;
    foreground = false;
    releaseInput();
    if (live()) {
      blurPaused = state?.no_auth === true && state?.enabled === true;
      clearTimeout(nextCheck);
      suspend("窗口失焦，已请求停用本页",true);
    }
  }
  function enter() {
    if (document.hidden || !document.hasFocus()) return;
    foreground = true;
    if (live()) {syncing = true; render(); refreshCurves();}
    schedule();
    refresh();
  }
  window.addEventListener("blur",leave);
  window.addEventListener("pagehide",leave);
  document.addEventListener("visibilitychange",() => document.hidden ? leave() : enter());
  window.addEventListener("focus",enter);
  window.addEventListener("pageshow", e => {if (e.persisted) enter();});
  setInterval(() => {
    if (!live() || !online || !focused()) return;
    if (performance.now() - sampledAt >= staleAfter) {disconnected(false);return;}
    if (state.enabled && !locked && performance.now() >= leaseEnd) {suspend("人工授权已到期，已请求停用");return;}
    for (const name of liveViews) {
      if (feeds[name].bitmap && performance.now()-feeds[name].since >= cameraTTL) loseFrame(name);
    }
    if (state.cameras) {
      for (const name of liveViews) if (state.cameras[name]) fetchFrame(name);
    }
    render();
  },100);
  setInterval(() => {
    if (live() && online && focused()) refreshCurves();
  },120);
  selectView(initialView);
  units();
  render();
  if (baseOK) refresh();
  else {uiReady = true; render(); report("请通过本机服务打开控制台","error");}
})();
