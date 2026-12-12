/* Logic of the RMF Lane Maker (no GUI: window.RmfGraph in the browser, module.exports in node).
 * Model: nodes {id, x, y, name, props} and lanes {a, b, two, props, back}; x/y are metres in the ROS map frame.
 * An RMF lane is one-way, so a two-way lane is written as two lanes (a->b and b->a). */
(function (root) {
  'use strict';
  const LM = root.LaneMath || require('./lane_math.js');
  const FLAGS = ['is_charger', 'is_parking_spot', 'is_holding_point'];

  const empty = () => ({ building: 'warehousermf', level: 'L1', nodes: [], lanes: [], nextId: 1, mapYaw: null, axis: 0, footprint: 0.2, vicinity: 0.6, hold: true, length: 0, width: 0 });
  const byId = g => new Map(g.nodes.map(n => [n.id, n]));
  const findLane = (g, a, b) => g.lanes.find(l => (l.a === a && l.b === b) || (l.a === b && l.b === a));

  function nextName(g) {
    let max = 0;
    for (const n of g.nodes) if (/^\d+$/.test(n.name)) max = Math.max(max, Number(n.name));
    return String(max + 1);
  }
  /** Give every waypoint without a name the next free number; returns how many were named. */
  function numberUnnamed(g) {
    const todo = g.nodes.filter(n => !n.name || n.name === '<Unnamed>');
    for (const n of todo) n.name = nextName(g);
    return todo.length;
  }
  function addNode(g, x, y, name, props) {
    const n = { id: g.nextId++, x, y, name: name || nextName(g), props: Object.assign(g.hold === false ? {} : { is_holding_point: true }, props) };
    g.nodes.push(n);
    return n;
  }
  function addLane(g, a, b, two) {
    if (a === b) return null;
    const old = findLane(g, a, b);
    if (old) {                               // drawing over a lane applies the current choice to it
      if (old.a !== a) { [old.a, old.b] = [a, b]; [old.props, old.back] = [old.back, old.props]; }
      old.two = !!two; return old;
    }
    const l = { a, b, two: !!two, props: { is_bidirectional: false }, back: { is_bidirectional: false } };
    g.lanes.push(l);
    return l;
  }
  function removeNode(g, id) {
    g.nodes = g.nodes.filter(n => n.id !== id);
    g.lanes = g.lanes.filter(l => l.a !== id && l.b !== id);
  }
  /** Put node `id` into a lane, keeping its direction(s). */
  function splitLane(g, lane, id) {
    const i = g.lanes.indexOf(lane);
    const piece = (a, b) => ({ a, b, two: lane.two, props: Object.assign({}, lane.props), back: Object.assign({}, lane.back) });
    g.lanes.splice(i, 1, piece(lane.a, id), piece(id, lane.b));
  }

  /** Replace the straight stretch a -> b by n evenly spaced waypoints (gap = length / (n + 1)). */
  function fill(g, a, b, n, two, makeName) {
    const p = byId(g).get(a), q = byId(g).get(b), old = findLane(g, a, b);
    if (old) g.lanes.splice(g.lanes.indexOf(old), 1);
    let prev = a;
    for (let i = 1; i <= n; i++) {
      const m = addNode(g, p.x + (q.x - p.x) * i / (n + 1), p.y + (q.y - p.y) * i / (n + 1), makeName ? nextName(g) : '');
      addLane(g, prev, m.id, two); prev = m.id;
    }
    return prev;               // the caller joins it to b (b may need to be numbered after these)
  }
  /** Waypoints lying on the stretch p-q, not counting its two ends. */
  function nodesBetween(g, p, q, tol = 0.05) {
    const dx = q.x - p.x, dy = q.y - p.y, len = Math.hypot(dx, dy) || 1;
    return g.nodes.filter(v => {
      const t = ((v.x - p.x) * dx + (v.y - p.y) * dy) / len;
      return t > tol && t < len - tol && Math.abs((v.x - p.x) * dy - (v.y - p.y) * dx) / len < tol;
    });
  }

  /* ---------------- map frame (origin yaw in radians) ---------------- */
  /** World position of the point (mx, my) metres from the image's bottom-left corner. */
  function mapToWorld(map, mx, my) {
    const c = Math.cos(map.yaw || 0), s = Math.sin(map.yaw || 0);
    return { x: map.ox + c * mx - s * my, y: map.oy + s * mx + c * my };
  }
  /** Image top-left corner in the world: the origin RMF Site Editor wants. */
  const topLeft = map => mapToWorld(map, 0, map.h * map.res);
  /** Turn the waypoints about the map origin, so they stay on the same pixels when its yaw changes. */
  function turnNodes(g, ox, oy, delta) {
    const c = Math.cos(delta), s = Math.sin(delta);
    for (const n of g.nodes) {
      const dx = n.x - ox, dy = n.y - oy;
      n.x = ox + c * dx - s * dy; n.y = oy + s * dx + c * dy;
    }
  }

  /* ---------------- files ---------------- */
  function fromNavYaml(text) {
    const parsed = LM.parseNavGraph(text), g = empty();
    if (!parsed.verts.length) throw new Error('no vertices found');
    g.level = parsed.level;
    const b = text.match(/^building_name:\s*(.+)$/m);
    if (b) g.building = b[1].trim().replace(/^['"]|['"]$/g, '');
    for (const v of parsed.verts) {
      const props = Object.assign({}, v.props); delete props.name;
      g.nodes.push({ id: g.nextId++, x: v.x, y: v.y, name: String(v.props.name ?? ''), props });
    }
    // lane properties are the 3rd list item; parseNavGraph returns only the ends, so read them here
    const props = laneProps(text);
    parsed.lanes.forEach(([i, j], k) => {
      const a = g.nodes[i].id, b2 = g.nodes[j].id, p = props[k] || {};
      const old = findLane(g, a, b2);
      if (old && old.b === a && !old.two) { old.two = true; old.back = p; }
      else if (!old) g.lanes.push({ a, b: b2, two: false, props: p, back: Object.assign({}, p) });
    });
    return g;
  }
  function laneProps(text) {
    const at = text.search(/^\s*lanes:\s*$/m);
    if (at < 0) return [];
    const rest = text.slice(at).split('\n').slice(1), out = [];
    for (const line of rest) {
      if (/^\s*[A-Za-z_]+:/.test(line)) break;
      const m = line.match(/\{(.*)\}/);
      if (!m) continue;
      const p = {};
      for (const part of m[1].split(',')) {
        const [k, v] = part.split(':').map(s => s && s.trim());
        if (k) p[k] = v === 'true' ? true : v === 'false' ? false : isNaN(Number(v)) ? v.replace(/^['"]|['"]$/g, '') : Number(v);
      }
      out.push(p);
    }
    return out;
  }

  const yamlValue = v => typeof v === 'string' ? `'${v.replace(/'/g, "''")}'` : String(v);
  const flow = o => '{' + Object.entries(o).map(([k, v]) => `${k}: ${yamlValue(v)}`).join(', ') + '}';
  const num = v => Number(v.toFixed(4)).toString();

  /** Directed lanes as [fromIndex, toIndex, props]; index = position of the vertex in the file. */
  function directed(g) {
    const idx = new Map(g.nodes.map((n, i) => [n.id, i])), out = [];
    for (const l of g.lanes) {
      out.push([idx.get(l.a), idx.get(l.b), l.props]);
      if (l.two) out.push([idx.get(l.b), idx.get(l.a), l.back]);
    }
    return out;
  }
  function toNavYaml(g) {
    let y = `building_name: ${g.building}\ndoors: {}\nlevels:\n  ${g.level}:\n    lanes:\n`;
    for (const [a, b, p] of directed(g)) y += `    - [${a}, ${b}, ${flow(p)}]\n`;
    y += '    vertices:\n';
    for (const n of g.nodes) y += `    - [${num(n.x)}, ${num(n.y)}, ${flow(Object.assign({}, n.props, { name: n.name }))}]\n`;
    return y + 'lifts: {}\n';
  }
  function toJson(g) {
    const n = byId(g);
    return JSON.stringify({
      building_name: g.building, level: g.level, frame: 'map', units: 'm', robot: { footprint: g.footprint, vicinity: g.vicinity },
      waypoints: g.nodes.map((v, i) => Object.assign({ index: i, name: v.name, x: +num(v.x), y: +num(v.y) }, v.props)),
      lanes: g.lanes.map(l => ({ from: g.nodes.indexOf(n.get(l.a)), to: g.nodes.indexOf(n.get(l.b)), two_way: l.two })),
    }, null, 1);
  }

  /* ---------------- checks ---------------- */
  /** Value of the map at (x, y): 0 free, 1 unknown, 2 occupied (outside the image = unknown). */
  function occAt(map, x, y) {
    const cs = Math.cos(map.yaw || 0), sn = Math.sin(map.yaw || 0), dx = x - map.ox, dy = y - map.oy;
    const c = Math.floor((cs * dx + sn * dy) / map.res), r = map.h - 1 - Math.floor((-sn * dx + cs * dy) / map.res);
    return c < 0 || r < 0 || c >= map.w || r >= map.h ? 1 : map.occ[r * map.w + c];
  }
  /** Worst map value within `radius` of the segment p-q. */
  function segmentStatus(map, p, q, radius) {
    const len = Math.hypot(q.x - p.x, q.y - p.y), steps = Math.max(1, Math.ceil(len / map.res));
    const ring = [[0, 0]];
    for (let k = 0; k < 8; k++) ring.push([radius * Math.cos(k * Math.PI / 4), radius * Math.sin(k * Math.PI / 4)]);
    let worst = 0;
    for (let i = 0; i <= steps; i++) {
      const x = p.x + (q.x - p.x) * i / steps, y = p.y + (q.y - p.y) * i / steps;
      for (const [dx, dy] of ring) { worst = Math.max(worst, occAt(map, x + dx, y + dy)); if (worst === 2) return 2; }
    }
    return worst;
  }
  function crosses(p, q, r, s) {
    const d = (a, b, c) => (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x);
    return d(p, q, r) * d(p, q, s) < -1e-9 && d(r, s, p) * d(r, s, q) < -1e-9;
  }
  /** Robot radii at a waypoint: its own values if set, else the graph's defaults. */
  const radii = (g, n) => ({ footprint: n.props.robot_footprint ?? g.footprint ?? 0.2, vicinity: n.props.robot_vicinity ?? g.vicinity ?? 0.6 });
  /** Robot body at a waypoint in metres (0 = not given) and the heading it is drawn at (degrees). */
  const body = (g, n) => ({ length: n.props.robot_length ?? g.length ?? 0, width: n.props.robot_width ?? g.width ?? 0, heading: n.props.robot_heading ?? 0 });
  /** Footprint radius that just covers a length x width body, rounded up to 1 cm. */
  const coverRadius = (length, width) => Math.ceil(Math.hypot(length, width) * 50 - 1e-9) / 100;
  /** Closest two robots can stand without RMF seeing a conflict (one's footprint in the other's vicinity). */
  const spacingNeeded = (g, a, b) => Math.max(radii(g, a).footprint + radii(g, b).vicinity, radii(g, b).footprint + radii(g, a).vicinity);
  /** List of problems: {level: 'bad'|'warn', text, ids}. */
  function check(g, map, radius) {
    const out = [], n = byId(g), say = (level, text, ids) => out.push({ level, text, ids });
    const label = v => v.name || `#${g.nodes.indexOf(v)}`;
    const names = new Map();
    for (const v of g.nodes) if (v.name) names.set(v.name, (names.get(v.name) || []).concat(v.id));
    for (const [name, ids] of names) if (ids.length > 1) say('bad', `name "${name}" used ${ids.length} times`, ids);
    const next = new Map(g.nodes.map(v => [v.id, []])), used = new Set();
    for (const l of g.lanes) {
      next.get(l.a).push(l.b); if (l.two) next.get(l.b).push(l.a);
      used.add(l.a); used.add(l.b);
    }
    for (const v of g.nodes) {
      if (!used.has(v.id)) say('warn', `${label(v)} has no lane`, [v.id]);
      else if (!next.get(v.id).length) say('bad', `${label(v)} is a dead end (lanes go in, none go out)`, [v.id]);
    }
    const spots = g.nodes.filter(v => v.props.is_charger || v.props.is_parking_spot);
    spots.forEach((p, i) => spots.slice(i + 1).forEach(q => {
      const d = Math.hypot(q.x - p.x, q.y - p.y), need = spacingNeeded(g, p, q);
      if (d < need - 1e-6) say('warn', `${label(p)} and ${label(q)} are ${d.toFixed(2)} m apart; two parked robots need ${need.toFixed(2)} m`, [p.id, q.id]);
    }));
    const noHold = g.nodes.filter(v => !v.props.is_holding_point);
    if (noHold.length && g.hold !== false) say('warn', `${noHold.length} waypoint(s) are not holding points`, noHold.map(v => v.id));
    const chargers = g.nodes.filter(v => v.props.is_charger);
    if (g.nodes.length && !chargers.length) say('warn', 'no charger / dock yet', []);
    for (const c of chargers) {
      if (!c.name) say('bad', 'a charger has no name', [c.id]);
      const seen = new Set([c.id]), queue = [c.id];
      while (queue.length) for (const m of next.get(queue.shift())) if (!seen.has(m)) { seen.add(m); queue.push(m); }
      const lost = g.nodes.filter(v => used.has(v.id) && !seen.has(v.id));
      if (lost.length) say('bad', `from ${label(c)}: ${lost.length} waypoint(s) unreachable (${lost.slice(0, 6).map(label).join(', ')}${lost.length > 6 ? ', …' : ''})`, lost.map(v => v.id));
    }
    for (let i = 0; i < g.lanes.length; i++) {
      const l = g.lanes[i], p = n.get(l.a), q = n.get(l.b), tag = `lane ${label(p)} – ${label(q)}`;
      if (map) {
        const s = segmentStatus(map, p, q, radius);
        if (s === 2) say('bad', `${tag} is closer than ${radius} m to a wall`, [l.a, l.b]);
        else if (s === 1) say('warn', `${tag} goes near unmapped space`, [l.a, l.b]);
      }
      for (let j = i + 1; j < g.lanes.length; j++) {
        const m = g.lanes[j];
        if (crosses(p, q, n.get(m.a), n.get(m.b)))
          say('warn', `${tag} crosses ${label(n.get(m.a))} – ${label(n.get(m.b))} with no waypoint there`, [l.a, l.b, m.a, m.b]);
      }
    }
    return out;
  }

  const api = { FLAGS, empty, byId, findLane, nextName, numberUnnamed, addNode, addLane, removeNode, splitLane, fill, nodesBetween, mapToWorld, topLeft, turnNodes,
                fromNavYaml, toNavYaml, toJson, directed, body, coverRadius, radii, spacingNeeded, occAt, segmentStatus, check };
  if (typeof module !== 'undefined' && module.exports) module.exports = api;
  else root.RmfGraph = api;
})(typeof window !== 'undefined' ? window : globalThis);
