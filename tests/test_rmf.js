/* node tests/test_rmf.js [graph.yaml] : round trip of the fleet's graph + basic drawing checks. */
const fs = require('fs'), path = require('path'), assert = require('assert');
const R = require('../rmf_graph_core.js');
const file = process.argv[2] || path.join(__dirname, '..', 'testmap', 'limo1_nav_graph_0.yaml');
let n = 0; const ok = (c, m) => { assert(c, m); n++; console.log('  ok  ' + m); };

const g = R.fromNavYaml(fs.readFileSync(file, 'utf8')), out = R.toNavYaml(g), again = R.fromNavYaml(out);
const key = gr => R.directed(gr).map(([a, b]) => a + '>' + b).sort().join();
ok(again.nodes.length === g.nodes.length, `round trip keeps ${g.nodes.length} waypoints`);
ok(again.nodes.every((v, i) => v.name === g.nodes[i].name && Math.hypot(v.x - g.nodes[i].x, v.y - g.nodes[i].y) < 1e-3 &&
   JSON.stringify(Object.entries(v.props).sort()) === JSON.stringify(Object.entries(g.nodes[i].props).sort())), 'same order, names, places and flags');
ok(key(again) === key(g), `same ${R.directed(g).length} directed lanes`);

const d = R.empty(), a = R.addNode(d, 0, 0, '1', { is_charger: true }), b = R.addNode(d, 2, 0, '2'), c = R.addNode(d, 2, 2, '3');
R.addLane(d, a.id, b.id, true); R.addLane(d, b.id, c.id, false);
ok(R.directed(d).length === 3, 'a two-way lane is written as two lanes');
ok(R.check(d).some(i => /dead end/.test(i.text)), 'dead end reported');
R.addLane(d, c.id, a.id, false);
ok(!R.check(d).some(i => i.level === 'bad'), 'closed loop has no errors');
const m = R.addNode(d, 1, 0, '4'); R.splitLane(d, R.findLane(d, a.id, b.id), m.id);
ok(R.directed(d).length === 6 && !R.check(d).some(i => i.level === 'bad'), 'splitting a lane keeps both directions');
const f = R.empty(), s0 = R.addNode(f, 0, 0, '1'), s1 = R.addNode(f, 6, 0, '2');
R.addLane(f, s0.id, s1.id, false);
R.addLane(f, R.fill(f, s0.id, s1.id, 2, false, true), s1.id, false);
ok(f.nodes.length === 4 && f.lanes.length === 3 && f.nodes.map(v => v.x).sort().join() === '0,2,4,6', '2 points on a 6 m line give three 2 m gaps');
const map = { ox: -13.2, oy: -23.2, res: 0.05, w: 571, h: 609, yaw: 0.3, occ: new Uint8Array(571 * 609) };
const t = R.topLeft(map), H = 609 * 0.05;
ok(Math.abs(t.x - (-13.2 - H * Math.sin(0.3))) < 1e-9 && Math.abs(t.y - (-23.2 + H * Math.cos(0.3))) < 1e-9, 'top-left matches the RMF origin formula');
map.occ[(609 - 1 - 40) * 571 + 100] = 2;
const w = R.mapToWorld(map, 100.5 * 0.05, 40.5 * 0.05);
ok(R.occAt(map, w.x, w.y) === 2, 'wall lookup follows the origin yaw');
const tn = R.empty(); R.addNode(tn, w.x, w.y, '1'); R.turnNodes(tn, map.ox, map.oy, 0.2); map.yaw += 0.2;
ok(R.occAt(map, tn.nodes[0].x, tn.nodes[0].y) === 2, 'waypoints stay on the same pixel when the yaw changes');
console.log(n + ' checks passed');
