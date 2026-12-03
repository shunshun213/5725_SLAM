// 遥控面板：/state 里有 "control" 字段时显示（服务端没开遥控就保持隐藏、网页只读）。
// 按住才走：按住方向键 / 按钮期间每 100 ms 发一次 /api/cmd，全部松开立即发一次 0；
// 服务端 WEB_CMD_TIMEOUT_S（0.3 s）收不到就停车。页面失焦 / 隐藏时也立即发 0。
"use strict";
(() => {
  const SEND_MS = 100;
  const panel = document.getElementById("panel");
  const pad = document.getElementById("pad");
  const estopBtn = document.getElementById("estop");
  const maxV = document.getElementById("maxV"), maxVo = document.getElementById("maxVo");
  const maxW = document.getElementById("maxW"), maxWo = document.getElementById("maxWo");
  const safetyEl = document.getElementById("safety"), srcEl = document.getElementById("ctlSrc");

  const held = new Set();          // 当前按住的方向：up / down / left / right
  let enabled = false, estopped = false, limitsInit = false, timer = null, sentZero = true;

  const KEYMAP = { ArrowUp: "up", KeyW: "up", ArrowDown: "down", KeyS: "down",
                   ArrowLeft: "left", KeyA: "left", ArrowRight: "right", KeyD: "right" };

  function post(url, body) {
    return fetch(url, { method: "POST", headers: { "Content-Type": "application/json" },
                        body: JSON.stringify(body || {}), keepalive: true }).catch(() => {});
  }

  function command() {
    const v = (held.has("up") ? 1 : 0) - (held.has("down") ? 1 : 0);
    const w = (held.has("left") ? 1 : 0) - (held.has("right") ? 1 : 0);
    return { v: v * Number(maxV.value), w: w * Number(maxW.value) };
  }

  function send() {
    if (!enabled) return;
    if (held.size === 0) {
      if (!sentZero) { post("/api/cmd", { v: 0, w: 0 }); sentZero = true; }
      return;
    }
    post("/api/cmd", command());
    sentZero = false;
  }

  function changed() {
    for (const b of pad.querySelectorAll("button")) b.classList.toggle("on", held.has(b.dataset.k));
    send();
    if (held.size && !timer) timer = setInterval(send, SEND_MS);
    if (!held.size && timer) { clearInterval(timer); timer = null; }
  }

  function releaseAll() { if (held.size) { held.clear(); changed(); } }

  // 键盘（页面有焦点时）
  window.addEventListener("keydown", (e) => {
    if (!enabled) return;
    if (e.code === "Space") { e.preventDefault(); if (!e.repeat) toggleEstop(); return; }
    const k = KEYMAP[e.code];
    if (!k) return;
    e.preventDefault();
    if (document.activeElement && document.activeElement.type === "range") document.activeElement.blur();
    if (!held.has(k)) { held.add(k); changed(); }
  });
  window.addEventListener("keyup", (e) => {
    const k = KEYMAP[e.code];
    if (k && held.delete(k)) changed();
  });
  window.addEventListener("blur", releaseAll);
  document.addEventListener("visibilitychange", () => { if (document.hidden) releaseAll(); });

  // 屏幕按钮（鼠标 / 触摸）
  for (const b of pad.querySelectorAll("button")) {
    const k = b.dataset.k;
    b.addEventListener("pointerdown", (e) => { e.preventDefault(); b.setPointerCapture(e.pointerId); held.add(k); changed(); });
    const up = () => { if (held.delete(k)) changed(); };
    b.addEventListener("pointerup", up);
    b.addEventListener("pointercancel", up);
    b.addEventListener("lostpointercapture", up);
  }

  function toggleEstop() {
    releaseAll();
    post(estopped ? "/api/release" : "/api/estop");
  }
  estopBtn.addEventListener("click", toggleEstop);

  function pushLimits() {
    maxVo.textContent = maxV.value + " mm/s";
    maxWo.textContent = maxW.value + " °/s";
    post("/api/limits", { max_v: Number(maxV.value), max_w: Number(maxW.value) });
  }
  maxV.addEventListener("input", pushLimits);
  maxW.addEventListener("input", pushLimits);
  maxV.addEventListener("change", () => maxV.blur());
  maxW.addEventListener("change", () => maxW.blur());

  const fmt = (v, d = 0) => (v == null ? "–" : Number(v).toFixed(d));

  window.onState = (S, alive) => {
    const c = S && S.control;
    enabled = !!c && alive;
    panel.hidden = !c;
    if (!c) return;
    if (!alive) releaseAll();
    if (!limitsInit) {
      maxV.value = c.max_v; maxW.value = c.max_w; limitsInit = true;
      maxVo.textContent = maxV.value + " mm/s"; maxWo.textContent = maxW.value + " °/s";
    }
    estopped = c.estopped;
    estopBtn.textContent = estopped ? `已急停（${c.estop_by === "web" ? "网页" : c.estop_by === "keyboard" ? "键盘" : c.estop_by || "系统"}）— 点击解除`
                                    : "急停（空格）";
    estopBtn.classList.toggle("latched", estopped);
    for (const b of pad.querySelectorAll("button")) b.disabled = estopped || !alive;
    srcEl.textContent = !alive ? "断开" : c.source === "web" ? "网页控制中" : c.source === "keyboard" ? "SSH 键盘控制中" : "待命";
    const sf = c.safety || {};
    safetyEl.className = "safety " + (sf.level || "");
    const level = { ok: "安全", slow: "减速", stop: "阻挡", blind: "雷达无数据", off: "避障关闭" }[sf.level] || "–";
    safetyEl.innerHTML =
      `${level}${sf.msg ? "：" + sf.msg : ""}<br>` +
      `前 <b>${fmt(sf.front_mm)}</b> mm · 后 <b>${fmt(sf.rear_mm)}</b> mm<br>` +
      `下发 v <b>${fmt(c.out_v)}</b> mm/s · ω <b>${fmt(c.out_w)}</b> °/s` +
      (c.drive ? `<br>实测 L <b>${fmt(c.drive.meas_l)}</b> · R <b>${fmt(c.drive.meas_r)}</b> mm/s` : "");
  };
})();
