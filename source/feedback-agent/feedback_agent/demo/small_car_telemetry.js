/* Read-only console samples. All time values use the observation's sim clock. */
var SmallCarTelemetry = (() => {
  const finite = value => typeof value === 'number' && Number.isFinite(value);

  function pathError(vehicle, path) {
    if (!vehicle || !finite(vehicle.x_m) || !finite(vehicle.y_m)) return null;
    let nearest = null;
    for (let i = 1; i < (path || []).length; i++) {
      const a = path[i - 1], b = path[i];
      if (![...a.slice(0, 2), ...b.slice(0, 2)].every(finite)) continue;
      const dx = b[0] - a[0], dy = b[1] - a[1], length2 = dx * dx + dy * dy;
      if (length2 === 0) continue;
      const ratio = Math.max(0, Math.min(1,
        ((vehicle.x_m - a[0]) * dx + (vehicle.y_m - a[1]) * dy) / length2));
      const ex = vehicle.x_m - a[0] - ratio * dx;
      const ey = vehicle.y_m - a[1] - ratio * dy;
      const distance = Math.hypot(ex, ey);
      if (nearest === null || distance < nearest.distance) {
        const side = Math.sign(dx * ey - dy * ex) || 1;
        const angle = finite(vehicle.yaw_rad) ? vehicle.yaw_rad - Math.atan2(dy, dx) : null;
        nearest = {distance, lateral: side * distance,
          heading: angle === null ? null : Math.atan2(Math.sin(angle), Math.cos(angle))};
      }
    }
    return nearest;
  }

  function append(buffer, state, limit = 1200) {
    const view = state.tracking || {};
    const key = [view.mode, view.task_id, state.identity?.run_id || state.observation?.run_id].join('|');
    if (buffer.key !== key) Object.assign(buffer, {key, rows: [], lastId: null});
    if (view.mode !== 'execution' || !view.task_id || !view.vehicle_live ||
        !view.observation_id || !finite(view.sim_time_s)) return buffer;
    const previous = buffer.rows.at(-1);
    if (buffer.lastId === view.observation_id || previous && view.sim_time_s <= previous.time) return buffer;
    const error = pathError(view.vehicle, view.local_path);
    buffer.rows.push({time: view.sim_time_s,
      speed: finite(view.vehicle?.speed_mps) ? view.vehicle.speed_mps : null,
      lateral: error?.lateral ?? null, heading: error?.heading ?? null});
    if (buffer.rows.length > limit) buffer.rows.splice(0, buffer.rows.length - limit);
    buffer.lastId = view.observation_id;
    return buffer;
  }

  return {pathError, append};
})();
if (typeof module !== 'undefined') module.exports = SmallCarTelemetry;
