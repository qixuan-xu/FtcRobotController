export const FIELD_SIZE = 144;
export const DEFAULT_TIMEOUT = 3000;
export const MAX_TIMEOUT = 2147483647;
export const MAX_WAIT = 2147483647;
export const MIN_ARC_SWEEP = 1;
export const MAX_ARC_SWEEP = 350;
export const DEFAULT_ARC_SWEEP = 90;
export const DEFAULT_ARC_SPEED = 16;
export const MIN_ARC_SPEED = 0.1;
export const MAX_ARC_SPEED = 60;
const DEGREES_TO_RADIANS = Math.PI / 180;

export function clamp(value, min, max) {
  return Math.min(max, Math.max(min, value));
}

export function round(value, places = 1) {
  return Number(value.toFixed(places)) || 0;
}

export function wrapHeading(degrees) {
  return ((degrees % 360 + 540) % 360) - 180;
}

export function localPose(start, point, precision = 1) {
  const angle = start.heading * DEGREES_TO_RADIANS;
  const dx = point.x - start.x;
  const dy = point.y - start.y;

  // Project onto MyAuto's starting forward (+X) and right (+Y) vectors.
  return {
    x: round(dx * Math.cos(angle) + dy * Math.sin(angle), precision),
    y: round(dx * Math.sin(angle) - dy * Math.cos(angle), precision),
    heading: round(wrapHeading(point.heading - start.heading)),
  };
}

export function normalizeSweep(value) {
  return (Math.sign(value) || 1) * round(clamp(Math.abs(value), MIN_ARC_SWEEP, MAX_ARC_SWEEP), 3);
}

export function arcGeometry(start, end) {
  const dx = end.x - start.x;
  const dy = end.y - start.y;
  const chord = Math.hypot(dx, dy);
  if (chord < 0.01) return null;

  const sweep = end.arcSweep * DEGREES_TO_RADIANS;
  const offset = 0.5 / Math.tan(sweep / 2);
  const x = start.x + dx * 0.5 - dy * offset;
  const y = start.y + dy * 0.5 + dx * offset;
  const radius = chord / (2 * Math.sin(Math.abs(sweep) / 2));
  return { x, y, radius, sweep, startAngle: Math.atan2(start.y - y, start.x - x), length: radius * Math.abs(sweep) };
}

export function arcPoint(arc, fraction) {
  const angle = arc.startAngle + arc.sweep * fraction;
  return { x: arc.x + arc.radius * Math.cos(angle), y: arc.y + arc.radius * Math.sin(angle) };
}

export function sweepForLength(start, end, length) {
  const chord = Math.hypot(end.x - start.x, end.y - start.y);
  const direction = Math.sign(end.arcSweep);
  let low = MIN_ARC_SWEEP;
  let high = MAX_ARC_SWEEP;
  for (let i = 0; i < 24; i++) {
    const angle = (low + high) / 2;
    const half = angle * DEGREES_TO_RADIANS / 2;
    if (chord * half / Math.sin(half) < length) low = angle;
    else high = angle;
  }
  return normalizeSweep(direction * (low + high) / 2);
}

export function routeSegments(points) {
  return points.slice(1).map((end, index) => {
    const start = points[index];
    const isArc = end.mode === "arc";
    const arc = isArc ? arcGeometry(start, end) : null;
    const length = isArc ? arc?.length : Math.hypot(end.x - start.x, end.y - start.y);
    return { start, end, arc, length };
  });
}

export function javaRoutine(points, segments = routeSegments(points)) {
  const start = points[0];
  if (!segments.length || segments.some(segment => segment.length === undefined)) return "";

  const commands = [];
  for (const segment of segments) {
    const { end, arc } = segment;
    const { x, y, heading } = localPose(start, end, arc ? 4 : 1);
    if (arc) {
      const from = localPose(start, segment.start, 4);
      commands.push(`move.moveArcWithLoopOdometry(\n                            odo, ${from.x}, ${from.y}, ${x}, ${y},\n                            ${end.arcSweep}, ${heading}, ${end.arcSpeed}, ${end.timeout})`);
    } else {
      commands.push(`move.moveToPositionWithLoopOdometry(\n                            odo, ${x}, ${y}, ${heading}, ${end.timeout})`);
    }
    if (end.wait > 0) commands.push(`new WaitCommand(${end.wait})`);
  }

  const lines = commands.map(command => `                    ${command}`).join(",\n");
  return `Command routine = new SequentialCommandGroup(\n${lines}\n            );`;
}

export function readRoute(serialized) {
  const points = JSON.parse(serialized);
  if (!Array.isArray(points) || !points.length || !points.every(validPose)) return null;
  return points.map(({ x, y, heading, timeout, wait, mode, arcSweep, arcSpeed }, index) => {
    const point = { x: round(x), y: round(y), heading: round(wrapHeading(heading)) };
    if (!index) return point;
    return {
      ...point,
      timeout: Number.isInteger(timeout) ? clamp(timeout, 0, MAX_TIMEOUT) : DEFAULT_TIMEOUT,
      wait: Number.isFinite(wait) ? round(clamp(wait, 0, MAX_WAIT), 2) : 0,
      mode: mode === "arc" ? "arc" : "line",
      arcSweep: Number.isFinite(arcSweep) ? normalizeSweep(arcSweep) : DEFAULT_ARC_SWEEP,
      arcSpeed: Number.isFinite(arcSpeed) ? round(clamp(arcSpeed, MIN_ARC_SPEED, MAX_ARC_SPEED)) : DEFAULT_ARC_SPEED,
    };
  });
}

function validPose(point) {
  return point && Number.isFinite(point.x) && Number.isFinite(point.y)
    && Number.isFinite(point.heading)
    && point.x >= 0 && point.x <= FIELD_SIZE && point.y >= 0 && point.y <= FIELD_SIZE;
}
