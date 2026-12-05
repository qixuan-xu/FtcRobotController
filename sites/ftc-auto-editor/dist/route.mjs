export const FIELD_SIZE = 144;
export const DEFAULT_TIMEOUT = 3000;
export const MAX_TIMEOUT = 2147483647;
export const MAX_WAIT = 2147483647;

export function clamp(value, min, max) {
  return Math.min(max, Math.max(min, value));
}

export function round(value, places = 1) {
  return Number(value.toFixed(places)) || 0;
}

export function wrapHeading(degrees) {
  return ((degrees % 360 + 540) % 360) - 180;
}

export function localPose(start, point) {
  const angle = start.heading * Math.PI / 180;
  const dx = point.x - start.x;
  const dy = point.y - start.y;

  // Project onto MyAuto's starting forward (+X) and right (+Y) vectors.
  return {
    x: round(dx * Math.cos(angle) + dy * Math.sin(angle)),
    y: round(dx * Math.sin(angle) - dy * Math.cos(angle)),
    heading: round(wrapHeading(point.heading - start.heading)),
  };
}

export function routeLength(points) {
  return points.slice(1).reduce((distance, point, index) => {
    const previous = points[index];
    return distance + Math.hypot(point.x - previous.x, point.y - previous.y);
  }, 0);
}

export function javaRoutine(points) {
  const [start, ...waypoints] = points;
  if (!waypoints.length) return "";

  const commands = [];
  for (const point of waypoints) {
    const { x, y, heading } = localPose(start, point);
    commands.push(`move.moveToPositionWithLoopOdometry(\n                            odo, ${x}, ${y}, ${heading}, ${point.timeout})`);
    if (point.wait > 0) commands.push(`new WaitCommand(${point.wait})`);
  }

  const lines = commands.map(command => `                    ${command}`).join(",\n");
  return `Command routine = new SequentialCommandGroup(\n${lines}\n            );`;
}

export function readRoute(serialized) {
  const points = JSON.parse(serialized);
  if (!Array.isArray(points) || !points.length || !points.every(validPose)) return null;
  return points.map(({ x, y, heading, timeout, wait }, index) => {
    const point = { x: round(x), y: round(y), heading: round(wrapHeading(heading)) };
    if (!index) return point;
    return {
      ...point,
      timeout: Number.isInteger(timeout) ? clamp(timeout, 0, MAX_TIMEOUT) : DEFAULT_TIMEOUT,
      wait: Number.isFinite(wait) ? round(clamp(wait, 0, MAX_WAIT), 2) : 0,
    };
  });
}

function validPose(point) {
  return point && Number.isFinite(point.x) && Number.isFinite(point.y)
    && Number.isFinite(point.heading)
    && point.x >= 0 && point.x <= FIELD_SIZE && point.y >= 0 && point.y <= FIELD_SIZE;
}
