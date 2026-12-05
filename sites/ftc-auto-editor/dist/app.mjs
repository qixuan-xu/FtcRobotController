import {
  clamp, DEFAULT_TIMEOUT, FIELD_SIZE, javaRoutine, localPose,
  MAX_TIMEOUT, MAX_WAIT, readRoute, round, routeLength, wrapHeading,
} from "./route.mjs";

const $ = id => document.getElementById(id);
const canvas = $("field-overlay");
const context = canvas.getContext("2d");
const pointList = $("point-list");
const code = $("code");
const copyStatus = $("copy-status");
const fields = {
  x: $("point-x"),
  y: $("point-y"),
  heading: $("point-heading"),
  timeout: $("point-timeout"),
  wait: $("point-wait"),
};
const storageKey = "ftc-auto-lab.biobuzz.v1";
const demo = [
  { x: 12, y: 30, heading: 90 },
  { x: 12, y: 54, heading: 90, timeout: 3000, wait: 0.5 },
  { x: 36, y: 54, heading: -180, timeout: 3000, wait: 0 },
];

let points = structuredClone(demo);
let selected = 0;
let movingStart = false;
let gesture = null;
let copyTimer = null;
const history = [];

try {
  const saved = readRoute(localStorage.getItem(storageKey));
  if (saved) points = saved;
  $("save-state").textContent = saved ? "已恢复上次路线" : "已载入示例路线";
} catch {
  $("save-state").textContent = "已载入示例路线";
}

function save() {
  try {
    localStorage.setItem(storageKey, JSON.stringify(points));
    $("save-state").textContent = "已保存到此浏览器";
  } catch {
    $("save-state").textContent = "此浏览器无法自动保存";
  }
}

function remember(snapshot) {
  history.push(snapshot);
  if (history.length > 80) history.shift();
}

function edit(next, selection) {
  remember({ points, selected });
  points = next;
  selected = selection;
  movingStart = false;
  save();
  render();
}

function addPoint(position) {
  const { heading } = points.at(-1);
  const waypoint = { ...position, heading, timeout: DEFAULT_TIMEOUT, wait: 0 };
  edit([...points, waypoint], points.length);
  pointList.lastElementChild.scrollIntoView({ block: "nearest", container: "nearest" });
}

function select(index) {
  selected = index;
  movingStart = false;
  render();
}

function pointName(index) {
  return index ? `途经点 ${index}` : "起点";
}

function renderPointList() {
  while (pointList.children.length > points.length) pointList.lastElementChild.remove();
  while (pointList.children.length < points.length) {
    const index = pointList.children.length;
    const item = document.createElement("li");
    const button = document.createElement("button");
    button.type = "button";

    const badge = document.createElement("span");
    badge.className = "point-badge";
    badge.setAttribute("aria-hidden", "true");
    badge.textContent = index || "S";

    const label = document.createElement("span");
    label.textContent = pointName(index);

    const detail = document.createElement("span");
    detail.className = "point-details";
    button.append(badge, label, detail);
    button.addEventListener("click", () => select(index));
    item.append(button);
    pointList.append(item);
  }
  points.forEach((point, index) => {
    const button = pointList.children[index].firstElementChild;
    if (index === selected) button.setAttribute("aria-current", "step");
    else button.removeAttribute("aria-current");
    button.lastElementChild.textContent = `${point.x.toFixed(1)}, ${point.y.toFixed(1)} · ${point.heading}°`;
  });
}

function render() {
  const active = points[selected];
  const relative = localPose(points[0], active);
  $("point-title").textContent = pointName(selected);
  $("local-pose").textContent = `Java (${relative.x}, ${relative.y}, ${relative.heading}°)`;
  $("route-summary").textContent = `${points.length - 1} 个途经点 · ${routeLength(points).toFixed(1)} in`;
  renderPointList();
  for (const [key, input] of Object.entries(fields)) input.value = active[key] ?? "";
  $("waypoint-options").hidden = selected === 0;
  $("up").disabled = selected <= 1;
  $("down").disabled = selected >= points.length - 1;
  $("undo").disabled = !history.length;
  $("clear").disabled = points.length === 1;
  $("place-start").setAttribute("aria-pressed", String(movingStart));
  $("map-tip").textContent = movingStart
    ? "点击地图，把起点放到机器人车身中心。"
    : "点空地添加途经点。拖动圆点调整位置。";

  const output = javaRoutine(points);
  if (code.value !== output) {
    code.value = output;
    copyStatus.hidden = true;
  }
  code.placeholder = "添加至少一个途经点以生成 Java。";
  $("copy").disabled = !output;
  draw();
}

function updatePoint(index, position) {
  const next = points.map((point, at) => at === index ? { ...point, ...position } : point);
  if (Object.keys(position).every(key => next[index][key] === points[index][key])) return;
  edit(next, index);
}

function reorder(offset) {
  const target = selected + offset;
  if (target < 1 || target >= points.length) return;
  const next = [...points];
  [next[selected], next[target]] = [next[target], next[selected]];
  edit(next, target);
  const button = offset < 0 ? $("up") : $("down");
  if (button.disabled) (offset < 0 ? $("down") : $("up")).focus();
}

const normalizeInput = {
  x: value => round(clamp(value, 0, FIELD_SIZE)),
  y: value => round(clamp(value, 0, FIELD_SIZE)),
  heading: value => round(wrapHeading(round(value))),
  timeout: value => Math.round(clamp(value, 0, MAX_TIMEOUT)),
  wait: value => round(clamp(value, 0, MAX_WAIT), 2),
};
for (const [key, input] of Object.entries(fields)) {
  input.addEventListener("change", () => {
    if (Number.isFinite(input.valueAsNumber)) updatePoint(selected, { [key]: normalizeInput[key](input.valueAsNumber) });
    input.value = points[selected][key] ?? "";
  });
  input.addEventListener("keydown", event => {
    if (event.key === "Enter") input.blur();
  });
}

$("place-start").addEventListener("click", () => {
  selected = 0;
  movingStart = !movingStart;
  render();
});
$("add-point").addEventListener("click", () => {
  const { x, y } = points.at(-1);
  addPoint({ x, y });
  fields.x.focus();
  fields.x.select();
});
$("up").addEventListener("click", () => reorder(-1));
$("down").addEventListener("click", () => reorder(1));
$("delete").addEventListener("click", () => {
  edit(points.filter((_, index) => index !== selected), selected - 1);
  pointList.children[selected].firstElementChild.focus();
});
$("clear").addEventListener("click", () => edit([points[0]], 0));
$("undo").addEventListener("click", () => {
  ({ points, selected } = history.pop());
  movingStart = false;
  save();
  render();
});

$("copy").addEventListener("click", async () => {
  if (!code.value) return;
  let message;
  try {
    await navigator.clipboard.writeText(code.value);
    message = "Java 已复制。";
  } catch {
    code.focus();
    code.select();
    message = "已选中代码，可按 Ctrl+C 或 ⌘C 复制。";
  }
  clearTimeout(copyTimer);
  copyStatus.textContent = message;
  copyStatus.hidden = false;
  copyTimer = setTimeout(() => { copyStatus.hidden = true; }, 4000);
});

function pixelPosition(point, size) {
  return { x: point.x / FIELD_SIZE * size, y: (1 - point.y / FIELD_SIZE) * size };
}

function fieldPosition(x, y, size) {
  return {
    x: round(clamp(x / size, 0, 1) * FIELD_SIZE),
    y: round((1 - clamp(y / size, 0, 1)) * FIELD_SIZE),
  };
}

function pointerPosition(event) {
  const bounds = canvas.getBoundingClientRect();
  return { x: event.clientX - bounds.left, y: event.clientY - bounds.top, size: bounds.width };
}

function hitPoint(x, y, size) {
  const indices = [selected, ...points.map((_, index) => index).reverse()];
  return indices.find(index => {
    const pixel = pixelPosition(points[index], size);
    return Math.hypot(pixel.x - x, pixel.y - y) <= 16;
  });
}

canvas.addEventListener("pointerdown", event => {
  if (!event.isPrimary || event.button !== 0) return;
  document.activeElement.blur();
  const { x, y, size } = pointerPosition(event);
  const index = movingStart ? undefined : hitPoint(x, y, size);
  gesture = { id: event.pointerId, x, y, index, snapshot: { points, selected }, dragging: false };
  canvas.setPointerCapture(event.pointerId);
  if (index !== undefined) select(index);
});

canvas.addEventListener("pointermove", event => {
  if (gesture?.id !== event.pointerId || gesture.index === undefined) return;
  const { x, y, size } = pointerPosition(event);
  const dx = x - gesture.x;
  const dy = y - gesture.y;
  if (!gesture.dragging && Math.hypot(dx, dy) < 4) return;
  gesture.dragging = true;
  canvas.classList.add("dragging");
  const origin = pixelPosition(gesture.snapshot.points[gesture.index], size);
  const position = fieldPosition(origin.x + dx, origin.y + dy, size);
  points = points.map((point, index) => index === gesture.index ? { ...point, ...position } : point);
  render();
});

canvas.addEventListener("pointerup", event => {
  if (gesture?.id !== event.pointerId) return;
  const { x, y, size } = pointerPosition(event);
  const completedGesture = gesture;
  gesture = null;
  canvas.classList.remove("dragging");

  if (completedGesture.dragging) {
    const oldPoint = completedGesture.snapshot.points[completedGesture.index];
    const point = points[completedGesture.index];
    if (point.x !== oldPoint.x || point.y !== oldPoint.y) {
      remember(completedGesture.snapshot);
      save();
      render();
    }
  } else if (completedGesture.index === undefined && Math.hypot(x - completedGesture.x, y - completedGesture.y) < 12) {
    const position = fieldPosition(x, y, size);
    if (movingStart) {
      updatePoint(0, position);
      movingStart = false;
      render();
    } else {
      addPoint(position);
    }
  }
});

function cancelGesture(event) {
  if (gesture?.id !== event.pointerId) return;
  if (gesture.dragging) ({ points, selected } = gesture.snapshot);
  gesture = null;
  canvas.classList.remove("dragging");
  render();
}
canvas.addEventListener("pointercancel", cancelGesture);
canvas.addEventListener("lostpointercapture", cancelGesture);

function draw() {
  const size = canvas.getBoundingClientRect().width;
  if (!size || !context) return;
  const resolution = Math.round(size * window.devicePixelRatio);
  if (canvas.width !== resolution || canvas.height !== resolution) {
    canvas.width = resolution;
    canvas.height = resolution;
  }
  context.setTransform(resolution / size, 0, 0, resolution / size, 0, 0);
  context.clearRect(0, 0, size, size);
  const pixels = points.map(point => pixelPosition(point, size));

  context.lineCap = "round";
  context.lineJoin = "round";
  context.beginPath();
  context.moveTo(pixels[0].x, pixels[0].y);
  for (const pixel of pixels.slice(1)) context.lineTo(pixel.x, pixel.y);
  context.strokeStyle = "#242012";
  context.lineWidth = 6;
  context.stroke();
  context.strokeStyle = "#f6d25f";
  context.lineWidth = 3;
  context.stroke();

  for (let index = 0; index < pixels.length; index++) {
    if (index !== selected) drawMarker(pixels[index], index);
  }
  drawMarker(pixels[selected], selected);
}

function drawMarker(pixel, index) {
  const point = points[index];
  const active = index === selected;
  const gold = "#f6d25f";
  const dark = "#242012";

  context.save();
  context.translate(pixel.x, pixel.y);
  context.rotate(-point.heading * Math.PI / 180);
  context.beginPath();
  context.moveTo(9, 0);
  context.lineTo(28, 0);
  context.lineTo(22, 5);
  context.moveTo(28, 0);
  context.lineTo(22, -5);
  context.strokeStyle = dark;
  context.lineWidth = 6;
  context.stroke();
  context.strokeStyle = active ? "#fff4bc" : gold;
  context.lineWidth = 2.5;
  context.stroke();
  context.restore();

  context.beginPath();
  context.arc(pixel.x, pixel.y, active ? 12 : 10.5, 0, 2 * Math.PI);
  context.fillStyle = !index || active ? gold : dark;
  context.fill();
  context.strokeStyle = !index || active ? dark : gold;
  context.lineWidth = 2;
  context.stroke();
  context.fillStyle = !index || active ? dark : gold;
  context.font = "700 11px ui-monospace, monospace";
  context.textAlign = "center";
  context.textBaseline = "middle";
  context.fillText(index || "S", pixel.x, pixel.y + 0.5);
}

$("field-image").addEventListener("error", () => {
  $("field-title").textContent = "BIOBUZZ 底图加载失败";
});
new ResizeObserver(draw).observe(canvas);
render();
