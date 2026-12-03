// SLAM 小车网页前端：原生 JS + canvas，不依赖外网。
// 雷达模式：车在画面中心、车头朝上，画当前一圈点（车体系 x 前 y 左，mm）。
// SLAM 模式：画地图、轨迹、位姿箭头，雷达点按位姿变换到世界系。
"use strict";

const POLL_MS = 100;          // /state 10 Hz
const MAP_MIN_MS = 500;       // 地图最多 2 Hz
const cv = document.getElementById("cv");
const ctx = cv.getContext("2d");
const $ = (id) => document.getElementById(id);

let S = null;                 // 最新 /state
let lastOk = 0, frames = [];
let view = { scale: 0.12, panX: 0, panY: 0 };   // 像素 / mm
let mapImg = null, mapVer = 0, mapLoading = false, mapLast = 0;
const layers = { map: true, points: true, traj: true };   // 图层开关（左上角）
for (const k of Object.keys(layers)) {
  const el = document.getElementById("lay_" + k);
  if (el) el.addEventListener("change", () => { layers[k] = el.checked; draw(); });
}

// 雷达点：深色描边 + 亮色填充，叠在黑色的墙上也看得清；大小随缩放
function drawPoints(pts, toS, k) {
  const r = Math.max(1.6, Math.min(5, k * 20));
  ctx.fillStyle = css("--pt");
  ctx.strokeStyle = css("--panel");
  ctx.lineWidth = 1;
  ctx.beginPath();
  for (const p of pts) {
    const [sx, sy] = toS(p[0], p[1]);
    ctx.moveTo(sx + r, sy);
    ctx.arc(sx, sy, r, 0, 2 * Math.PI);
  }
  ctx.stroke();
  ctx.fill();
}

function css(name) { return getComputedStyle(document.documentElement).getPropertyValue(name).trim(); }

function resize() {
  const r = cv.getBoundingClientRect(), d = window.devicePixelRatio || 1;
  cv.width = Math.round(r.width * d); cv.height = Math.round(r.height * d);
  ctx.setTransform(d, 0, 0, d, 0, 0);
}
window.addEventListener("resize", () => { resize(); draw(); });

// ---- 交互：缩放 / 平移 ----
cv.addEventListener("wheel", (e) => {
  e.preventDefault();
  const k = Math.exp(-e.deltaY * 0.0015);
  view.scale = Math.min(2, Math.max(0.01, view.scale * k));
  draw();
}, { passive: false });
let drag = null;
cv.addEventListener("pointerdown", (e) => { drag = { x: e.clientX, y: e.clientY }; cv.setPointerCapture(e.pointerId); cv.style.cursor = "grabbing"; });
cv.addEventListener("pointermove", (e) => {
  if (!drag) return;
  view.panX += e.clientX - drag.x; view.panY += e.clientY - drag.y;
  drag = { x: e.clientX, y: e.clientY }; draw();
});
cv.addEventListener("pointerup", () => { drag = null; cv.style.cursor = "grab"; });
cv.addEventListener("dblclick", () => { view = { scale: 0.12, panX: 0, panY: 0 }; draw(); });

// ---- 数据 ----
async function poll() {
  try {
    const r = await fetch("/state", { cache: "no-store" });
    S = await r.json();
    lastOk = performance.now();
    const now = performance.now();
    frames = frames.filter((t) => now - t < 2000); frames.push(now);
    if (S.mode === "slam" && S.map_version !== mapVer) loadMap(S.map_version);
    updateBar();
    draw();
  } catch (e) {
    S && (S._stale = true);
    updateBar();
  } finally {
    if (window.onState) window.onState(S, performance.now() - lastOk < 1500);
    setTimeout(poll, POLL_MS);
  }
}

function loadMap(ver) {
  const now = performance.now();
  if (mapLoading || now - mapLast < MAP_MIN_MS) return;
  mapLoading = true; mapLast = now;
  const img = new Image();
  img.onload = () => { mapImg = img; mapVer = ver; mapLoading = false; draw(); };
  img.onerror = () => { mapLoading = false; };
  img.src = "/map.png?v=" + ver;
}

function fmt(v, d = 1) { return v == null || isNaN(v) ? "–" : Number(v).toFixed(d); }

function updateBar() {
  const alive = S && performance.now() - lastOk < 1500;
  const stale = S && S.scan_age_s != null && S.scan_age_s > 0.5;
  $("conn").className = "dot " + (!alive ? "bad" : stale ? "warn" : "ok");
  if (!S) return;
  $("mode").textContent = !alive ? "断开" : S.mode === "slam" ? "SLAM" : "只看雷达";
  const ls = S.lidar_stats || {};
  $("lidarHz").textContent = fmt(ls.scan_hz, 2);
  $("rpm").textContent = fmt(ls.rpm, 0);
  $("npts").textContent = ls.n_points ?? "–";
  $("crc").textContent = ls.crc_errors ?? "–";
  $("temp").textContent = fmt(S.cpu_temp_c, 1);
  $("fps").textContent = fmt(frames.length > 1 ? (frames.length - 1) / ((frames.at(-1) - frames[0]) / 1000) : null, 1);
  const slam = S.mode === "slam";
  $("slamStat").hidden = !slam; $("poseStat").hidden = !slam;
  if (slam) {
    $("slamHz").textContent = fmt(S.rates && S.rates.slam, 1);
    if (S.pose) $("pose").textContent = `${fmt(S.pose[0] / 1000, 2)}, ${fmt(S.pose[1] / 1000, 2)} m, ${fmt(S.pose[2], 0)}°`;
  }
  $("hint").textContent = slam
    ? "滚轮缩放 · 拖动平移 · 双击复位　｜　世界系，网格 1 m"
    : "滚轮缩放 · 拖动平移 · 双击复位　｜　车头朝上，网格 1 m";
}

// ---- 绘制 ----
function draw() {
  const w = cv.clientWidth, h = cv.clientHeight;
  ctx.clearRect(0, 0, w, h);
  if (!S) return;
  if (S.mode === "slam") drawSlam(w, h); else drawLidar(w, h);
}

// 雷达模式：车体系 (x 前, y 左) → 屏幕 (右, 下)：sx = cx − y·k，sy = cy − x·k
function drawLidar(w, h) {
  const k = view.scale, cx = w / 2 + view.panX, cy = h / 2 + view.panY;
  const toS = (x, y) => [cx - y * k, cy - x * k];
  // 距离环
  ctx.strokeStyle = css("--grid"); ctx.fillStyle = css("--muted"); ctx.lineWidth = 1;
  ctx.font = "11px system-ui";
  const maxR = Math.hypot(w, h) / k;
  for (let r = 1000; r < Math.min(maxR, 13000); r += 1000) {
    ctx.beginPath(); ctx.arc(cx, cy, r * k, 0, 2 * Math.PI); ctx.stroke();
    ctx.fillText(r / 1000 + " m", cx + 4, cy - r * k - 3);
  }
  ctx.beginPath(); ctx.moveTo(cx, 0); ctx.lineTo(cx, h); ctx.moveTo(0, cy); ctx.lineTo(w, cy); ctx.stroke();
  if (layers.points) drawPoints(S.points, toS, k);
  drawCar(cx, cy, -Math.PI / 2, k);
}

// SLAM 模式：世界系 (x 右, y 上，mm) → 屏幕。地图像素 (col=x, row=y)，绘制时上下翻转。
function drawSlam(w, h) {
  const k = view.scale, sizeMm = S.map_size_m * 1000 || 10000;
  const ox = w / 2 + view.panX - (sizeMm / 2) * k, oy = h / 2 + view.panY + (sizeMm / 2) * k;
  const toS = (x, y) => [ox + x * k, oy - y * k];
  if (mapImg && layers.map) {
    ctx.save(); ctx.imageSmoothingEnabled = false;
    ctx.translate(ox, oy); ctx.scale(1, -1);
    ctx.drawImage(mapImg, 0, 0, sizeMm * k, sizeMm * k);
    ctx.restore();
  }
  // 网格
  ctx.strokeStyle = css("--grid"); ctx.globalAlpha = 0.5; ctx.beginPath();
  for (let g = 0; g <= sizeMm; g += 1000) {
    const [a, b] = toS(g, 0), [c, d] = toS(g, sizeMm); ctx.moveTo(a, b); ctx.lineTo(c, d);
    const [e, f] = toS(0, g), [p, q] = toS(sizeMm, g); ctx.moveTo(e, f); ctx.lineTo(p, q);
  }
  ctx.stroke(); ctx.globalAlpha = 1;
  // 轨迹
  if (layers.traj && S.traj && S.traj.length > 1) {
    ctx.strokeStyle = css("--traj"); ctx.lineWidth = 2; ctx.beginPath();
    S.traj.forEach(([x, y], i) => { const [sx, sy] = toS(x, y); i ? ctx.lineTo(sx, sy) : ctx.moveTo(sx, sy); });
    ctx.stroke();
  }
  if (!S.pose) return;
  const [px, py, pt] = S.pose, th = pt * Math.PI / 180, c = Math.cos(th), s = Math.sin(th);
  // 当前一圈雷达点：车体系 → 世界系（按 SLAM 位姿旋转平移），叠加在地图上
  if (layers.points) {
    const world = S.points.map(([x, y]) => [px + x * c - y * s, py + x * s + y * c]);
    drawPoints(world, toS, k);
  }
  const [sx, sy] = toS(px, py);
  drawCar(sx, sy, -th, k);
}

// 小车：屏幕坐标 (x, y)，屏幕角 ang（0 = 向右），箭头长 ~ 200 mm
function drawCar(x, y, ang, k) {
  const L = Math.max(14, 200 * k), W = L * 0.6;
  ctx.save(); ctx.translate(x, y); ctx.rotate(ang);
  ctx.fillStyle = css("--car"); ctx.strokeStyle = css("--panel"); ctx.lineWidth = 1.5;
  ctx.beginPath(); ctx.moveTo(L * 0.6, 0); ctx.lineTo(-L * 0.4, W / 2); ctx.lineTo(-L * 0.2, 0); ctx.lineTo(-L * 0.4, -W / 2);
  ctx.closePath(); ctx.fill(); ctx.stroke();
  ctx.restore();
}

resize();
poll();
