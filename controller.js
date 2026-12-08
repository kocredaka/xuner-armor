// xuner-armor v3 — Season 3 "Combined Arms" controller for the Payday December Cup.
// Draft: 2x MBT (focus fire) + scout (fast anti-air) + drone (spotter).
//
// v3 lesson (from ladder replays): greedy steering alone traps hulls against
// rivers and city blocks — units oscillated in a 5-tile pocket for whole games,
// scoring 0 objectives. v3 routes every long ground move over a coarse BFS
// distance field (32x32 cells of 4 tiles, one field per objective + one from
// spawn), computed once in hello(). Short moves and dodges stay greedy.
//
// Tactics: contact memory with lead prediction, focus fire on the weakest visible
// enemy (missile carriers first), halt-to-shoot (zero move dispersion), artillery
// dodge on incoming warnings, scout kites heavy guns, ammo-aware fire (MBTs
// carry 18 rounds) + resupply runs home. Terrain passability is always read from
// h.rules.terrainSpeed (buildings = class 8 are impassable).

const FP = 65536;
const FULL = 4096;

let rules, map, side, W, H, centreXY, mySpawn, centreOpensAt = 500;
let mem = {};          // enemy id -> {x,y,heading,speed,kind,hpFrac,seen}
let stuck = {};        // unit id -> {x,y,tick}
let reverseUntil = {}; // unit id -> tick until which we reverse out of a block
let pauseUntil = {};   // unit id -> tick until which we sit still after a bump
let movedLast = {};    // unit id -> whether the PREVIOUS tick's order had throttle > 0
let movedNow = {};     // unit id -> whether this tick's order has throttle > 0
let lastSay = -1000;
let capperMbtId = 0;   // first MBT: the objective-holder; the other MBT is the fighter
let curUnits = [];      // our units this tick (for friendly-collision avoidance)
let assignObj = {};     // unit id -> objective index assigned this tick

// ---- coarse pathfinding (hello only) ----
// 2-tile cells (64x64): fine enough that a street, ford or bridge deck reads
// as passable and a building wall as blocked. A cell is drivable if ANY of
// its tiles is, and its waypoint is a PASSABLE tile in the cell (never the
// cell centre, which can sit inside a building — the v3 bug that wedged
// hulls against a wall for whole games).
const CS = 2, N = 64; // 64x64 cells of 2x2 tiles over the 128x128 map
let coarsePass = null; // Uint8Array(N*N): 1 = drivable
let cellRep = null;    // Int16Array(N*N*2): representative passable tile [x,y] per cell
let objFields = [];    // per objective: Int16Array(N*N) BFS distance, -1 = unreachable
let homeField = null;  // BFS distance from own spawn cell
let objCells = [];     // per objective: [cx, cy]
let homeCell = null;

function dist(ax, ay, bx, by) { return Math.hypot(bx - ax, by - ay); }
function angleTo(ax, ay, bx, by) { return Math.round((Math.atan2(by - ay, bx - ax) / (2 * Math.PI)) * FULL) & (FULL - 1); }
function angDiff(a, b) { let d = (b - a) & (FULL - 1); return d > FULL / 2 ? d - FULL : d; }
function clamp(v, lo, hi) { return v < lo ? lo : v > hi ? hi : v; }

function passableXY(x, y) {
  const tx = Math.floor(x / FP), ty = Math.floor(y / FP);
  if (tx < 0 || ty < 0 || tx >= W || ty >= H) return false;
  return (rules.terrainSpeed[map.terrain[ty * W + tx]] ?? 0) > 0;
}
function cellOf(x, y) {
  return [clamp(Math.floor(x / FP / CS), 0, N - 1), clamp(Math.floor(y / FP / CS), 0, N - 1)];
}
// Two adjacent cells connect only if a passable tile pair straddles their
// shared border — a cell holding a lone passable tile behind a building wall
// must not read as a through-route (the v3 bug: the field sent hulls into a
// walled pocket they could never leave).
function tilePassable(tx, ty) {
  if (tx < 0 || ty < 0 || tx >= W || ty >= H) return false;
  return (rules.terrainSpeed[map.terrain[ty * W + tx]] ?? 0) > 0;
}
function cellsConnected(cx, cy, nx, ny) {
  if (nx === cx + 1) { // east border: tiles (cx*CS+CS-1, cy*CS+k) <-> (nx*CS, ny*CS+k)
    for (let k = 0; k < CS; k++) if (tilePassable(cx * CS + CS - 1, cy * CS + k) && tilePassable(nx * CS, ny * CS + k)) return true;
  } else if (nx === cx - 1) {
    for (let k = 0; k < CS; k++) if (tilePassable(cx * CS, cy * CS + k) && tilePassable(nx * CS + CS - 1, ny * CS + k)) return true;
  } else if (ny === cy + 1) {
    for (let k = 0; k < CS; k++) if (tilePassable(cx * CS + k, cy * CS + CS - 1) && tilePassable(nx * CS + k, ny * CS)) return true;
  } else if (ny === cy - 1) {
    for (let k = 0; k < CS; k++) if (tilePassable(cx * CS + k, cy * CS) && tilePassable(nx * CS + k, ny * CS + CS - 1)) return true;
  }
  return false;
}
// BFS from a seed cell over coarsePass; returns Int16Array distances (-1 unreachable)
function bfs(sx, sy) {
  const d = new Int16Array(N * N).fill(-1);
  const q = new Int32Array(N * N);
  let qh = 0, qt = 0;
  d[sy * N + sx] = 0; q[qt++] = sy * N + sx;
  while (qh < qt) {
    const c = q[qh++], cx = c % N, cy = (c / N) | 0, cd = d[c];
    const nb = [[1, 0], [-1, 0], [0, 1], [0, -1]];
    for (const [dx, dy] of nb) {
      const nx = cx + dx, ny = cy + dy;
      if (nx < 0 || ny < 0 || nx >= N || ny >= N) continue;
      const ni = ny * N + nx;
      if (coarsePass[ni] && d[ni] < 0 && cellsConnected(cx, cy, nx, ny)) { d[ni] = cd + 1; q[qt++] = ni; }
    }
  }
  return d;
}
// nearest passable coarse cell to (cx,cy), searching outward a few rings
function nearestPassable(cx, cy) {
  for (let r = 0; r <= 6; r++) {
    for (let dy = -r; dy <= r; dy++) for (let dx = -r; dx <= r; dx++) {
      if (Math.max(Math.abs(dx), Math.abs(dy)) !== r) continue;
      const x = cx + dx, y = cy + dy;
      if (x < 0 || y < 0 || x >= N || y >= N) continue;
      if (coarsePass[y * N + x]) return [x, y];
    }
  }
  return [cx, cy];
}
function leadPoint(u, c) {
  const spec = rules.units[u.kind];
  const ss = spec.gun.shellSpeed || 0;
  if (!ss || !c.speed) return [c.x, c.y];
  const d = dist(u.x, u.y, c.x, c.y);
  const t = d / ss;
  const rad = (c.heading / FULL) * 2 * Math.PI;
  return [Math.round(c.x + Math.cos(rad) * c.speed * t), Math.round(c.y + Math.sin(rad) * c.speed * t)];
}
function isCentreObjective(o) {
  return o.weight >= 3 && dist(o.x, o.y, centreXY[0], centreXY[1]) < 15 * FP;
}
function pickObjective(o, ux, uy) {
  let best = null, bs = -1;
  for (const ob of o.objectives || []) {
    if (ob.owner === side && ob.state === "held") continue;
    if (o.tick < centreOpensAt && isCentreObjective(ob)) continue;
    const dTiles = dist(ux, uy, ob.x, ob.y) / FP;
    const s = ob.weight / (1 + dTiles / 8);
    if (s > bs) { bs = s; best = ob; }
  }
  return best;
}
// shared-objective parking slots: the squad holds ONE point together (mutual
// support) but each hull parks on its own offset inside the capture radius,
// so they never stack bumper-to-bumper and jam each other
function objPoint(u, ob) {
  if (u.kind === "drone") return [ob.x, ob.y];
  if (u.id === capperMbtId) return [ob.x, ob.y];
  if (u.kind === "mbt") return [ob.x + 4 * FP, ob.y + 2 * FP];
  return [ob.x - 4 * FP, ob.y - 2 * FP]; // scout
}
// a friendly ground hull within ~1.2 tiles of a point (drones never collide)
function friendlyNear(x, y, selfId) {
  for (const u of curUnits) {
    if (!u.alive || u.id === selfId || u.kind === "drone") continue;
    if (dist(x, y, u.x, u.y) < 1.2 * FP) return true;
  }
  return false;
}
// greedy short-range drive with fan-out around impassable tiles (ground units)
function driveTo(u, gx, gy, order, frac) {
  const spec = rules.units[u.kind];
  let want = angleTo(u.x, u.y, gx, gy);
  if (u.kind !== "drone") {
    const offsets = [0, 341, -341, 683, -683, 1024, -1024, 2048];
    let found = false;
    for (const off of offsets) {
      const a = (want + off) & (FULL - 1);
      const rad = (a / FULL) * 2 * Math.PI;
      const px = u.x + Math.cos(rad) * FP * 1.2, py = u.y + Math.sin(rad) * FP * 1.2;
      // terrain and friendly hulls both block at ~1.2 tiles (two hull radii):
      // a longer friendly probe deadlocks the spawn, where hulls start 2 apart
      if (passableXY(px, py) && !friendlyNear(px, py, u.id)) { want = a; found = true; break; }
    }
    if (!found) {
      // nowhere clear to go: WAIT for the hull ahead to clear instead of
      // spinning around and reversing into the same jam
      order.throttle = 0;
      order.steer = 0;
      return;
    }
  }
  const d = angDiff(u.heading, want);
  order.steer = clamp(Math.round((d / spec.turnRate) * FP), -FP, FP);
  const f = frac === undefined ? FP : Math.round(FP * frac);
  order.throttle = Math.abs(d) > 512 ? Math.round(f * 0.25) : f;
  movedNow[u.id] = true;
}
// long-range ground drive: follow the BFS field of the objective nearest the
// target, then go greedy once close. Falls back to greedy if no field applies.
function driveField(u, gx, gy, order, frac) {
  if (u.kind === "drone") { driveTo(u, gx, gy, order, frac); return; }
  const dTiles = dist(u.x, u.y, gx, gy) / FP;
  if (dTiles < 8 || !objFields.length) { driveTo(u, gx, gy, order, frac); return; }
  // field of the objective nearest the target point
  let bi = -1, bd = Infinity;
  for (let i = 0; i < objCells.length; i++) {
    const oc = objCells[i];
    const d = (oc[0] * CS + CS / 2 - gx / FP) * (oc[0] * CS + CS / 2 - gx / FP) +
              (oc[1] * CS + CS / 2 - gy / FP) * (oc[1] * CS + CS / 2 - gy / FP);
    if (d < bd) { bd = d; bi = i; }
  }
  const field = bi >= 0 ? objFields[bi] : null;
  const [ucx, ucy] = cellOf(u.x, u.y);
  const [tcx, tcy] = cellOf(gx, gy);
  if (!field || field[ucy * N + ucx] < 0) { driveTo(u, gx, gy, order, frac); return; }
  // close to the target cell: go direct
  if (Math.abs(ucx - tcx) + Math.abs(ucy - tcy) <= 1) { driveTo(u, gx, gy, order, frac); return; }
  // step to the neighbouring cell with the lowest field value, following
  // only edges the hull can actually cross (see cellsConnected)
  let best = null, bv = field[ucy * N + ucx];
  const nb = [[1, 0], [-1, 0], [0, 1], [0, -1]];
  for (const [dx, dy] of nb) {
    const nx = ucx + dx, ny = ucy + dy;
    if (nx < 0 || ny < 0 || nx >= N || ny >= N) continue;
    const v = field[ny * N + nx];
    if (v >= 0 && v < bv && cellsConnected(ucx, ucy, nx, ny)) { bv = v; best = [nx, ny]; }
  }
  if (!best) { driveTo(u, gx, gy, order, frac); return; }
  const ri = (best[1] * N + best[0]) * 2;
  driveTo(u, cellRep[ri] * FP + FP / 2, cellRep[ri + 1] * FP + FP / 2, order, frac);
}
// drive home via the spawn field
function driveHome(u, order, frac) {
  if (u.kind === "drone") return false;
  const [ucx, ucy] = cellOf(u.x, u.y);
  if (!homeField || homeField[ucy * N + ucx] < 0) return false;
  if (homeField[ucy * N + ucx] <= 1) {
    const sx = mySpawn[0] * FP + FP / 2, sy = mySpawn[1] * FP + FP / 2;
    driveTo(u, sx, sy, order, frac);
    return true;
  }
  let best = null, bv = homeField[ucy * N + ucx];
  const nb = [[1, 0], [-1, 0], [0, 1], [0, -1]];
  for (const [dx, dy] of nb) {
    const nx = ucx + dx, ny = ucy + dy;
    if (nx < 0 || ny < 0 || nx >= N || ny >= N) continue;
    const v = homeField[ny * N + nx];
    if (v >= 0 && v < bv && cellsConnected(ucx, ucy, nx, ny)) { bv = v; best = [nx, ny]; }
  }
  if (!best) return false;
  const ri = (best[1] * N + best[0]) * 2;
  driveTo(u, cellRep[ri] * FP + FP / 2, cellRep[ri + 1] * FP + FP / 2, order, frac);
  return true;
}
function reverseOut(u, order) {
  order.throttle = -FP;
  order.steer = (u.id % 2 === 0) ? FP : -FP;
  movedNow[u.id] = true;
}

globalThis.controller = {
  draft(h) {
    const d = h.draft;
    if (!d) return undefined;
    const pick = ["mbt", "mbt", "scout", "drone"];
    const cost = pick.reduce((c, k) => c + (d.costs[k] ?? 99), 0);
    return cost <= d.budget && pick.every(k => d.roster.includes(k)) ? pick : undefined;
  },

  hello(h) {
    rules = h.rules; map = h.map; side = h.side;
    W = map.width; H = map.height;
    centreXY = [Math.floor(W / 2) * FP + FP / 2, Math.floor(H / 2) * FP + FP / 2];
    mySpawn = h.map.spawns ? h.map.spawns[side] : [centreXY[0], centreXY[1]];
    if (rules.objectives && rules.objectives.centreOpensAt) centreOpensAt = rules.objectives.centreOpensAt;
    mem = {}; stuck = {}; reverseUntil = {}; pauseUntil = {}; movedLast = {}; movedNow = {};
    capperMbtId = 0;
    for (const u of h.units || []) if (u.kind === "mbt") { capperMbtId = u.id; break; }
    // coarse passability: a 2x2 cell is drivable if any tile in it is; its
    // waypoint is the passable tile nearest the cell centre
    coarsePass = new Uint8Array(N * N);
    cellRep = new Int16Array(N * N * 2);
    for (let cy = 0; cy < N; cy++) for (let cx = 0; cx < N; cx++) {
      let best = null, bd = Infinity;
      for (let ty = cy * CS; ty < cy * CS + CS; ty++) for (let tx = cx * CS; tx < cx * CS + CS; tx++) {
        if ((rules.terrainSpeed[map.terrain[ty * W + tx]] ?? 0) > 0) {
          const d = (tx - (cx * CS + 0.5)) * (tx - (cx * CS + 0.5)) + (ty - (cy * CS + 0.5)) * (ty - (cy * CS + 0.5));
          if (d < bd) { bd = d; best = [tx, ty]; }
        }
      }
      const i = cy * N + cx;
      coarsePass[i] = best ? 1 : 0;
      if (best) { cellRep[i * 2] = best[0]; cellRep[i * 2 + 1] = best[1]; }
    }
    objFields = []; objCells = [];
    for (const ob of h.objectives || []) {
      const [ocx, ocy] = cellOf(ob.x, ob.y);
      const seed = nearestPassable(ocx, ocy);
      objCells.push(seed);
      objFields.push(bfs(seed[0], seed[1]));
    }
    const [hcx, hcy] = cellOf(mySpawn[0] * FP + FP / 2, mySpawn[1] * FP + FP / 2);
    homeCell = nearestPassable(hcx, hcy);
    homeField = bfs(homeCell[0], homeCell[1]);
  },

  tick(o) {
    movedLast = movedNow; movedNow = {};
    curUnits = o.units || [];
    const units = [];
    for (const c of o.contacts) {
      mem[c.id] = { x: c.x, y: c.y, heading: c.heading, speed: c.speed, kind: c.kind, hpFrac: c.hpFrac, seen: o.tick };
    }
    for (const id in mem) if (o.tick - mem[id].seen > 400) delete mem[id];

    let focus = null, focusScore = Infinity;
    let cx = 0, cy = 0, nAlive = 0;
    for (const u of o.units) if (u.alive) { cx += u.x; cy += u.y; nAlive++; }
    if (nAlive) { cx /= nAlive; cy /= nAlive; }
    for (const c of o.contacts) {
      const dTiles = dist(cx, cy, c.x, c.y) / FP;
      const value = (c.kind === "drone" ? 0.3 : c.kind === "missile" ? 1.4 : c.kind === "artillery" ? 1.3 : c.kind === "mbt" ? 1.0 : c.kind === "scout" ? 0.5 : 0.7);
      const s = (c.hpFrac / FP) / value + dTiles / 40;
      if (s < focusScore) { focusScore = s; focus = c; }
    }
    let memTarget = null;
    if (!focus) {
      let bs = Infinity;
      for (const id in mem) {
        const m = mem[id];
        if (o.tick - m.seen > 120) continue;
        const d = dist(cx, cy, m.x, m.y);
        if (d < bs) { bs = d; memTarget = m; }
      }
    }

    for (const u of o.units) {
      if (!u.alive) continue;
      const spec = rules.units[u.kind];
      const order = { id: u.id };
      const ux = u.x, uy = u.y;

      // ---- artillery dodge ----
      let flee = null;
      for (const inc of o.incoming || []) {
        if (dist(ux, uy, inc.x, inc.y) < 3.5 * FP) { flee = inc; break; }
      }
      if (flee && o.canMove) {
        const away = angleTo(flee.x, flee.y, ux, uy);
        const rad = (away / FULL) * 2 * Math.PI;
        driveTo(u, ux + Math.cos(rad) * FP * 6, uy + Math.sin(rad) * FP * 6, order, 1);
        units.push(order);
        continue;
      }

      // ---- stuck / blocked recovery (only when we were ordered to move) ----
      const st = stuck[u.id] || (stuck[u.id] = { x: ux, y: uy, tick: o.tick });
      if (o.tick - st.tick >= 60) {
        if (movedLast[u.id] && dist(ux, uy, st.x, st.y) < 0.3 * FP && o.canMove) reverseUntil[u.id] = o.tick + 18;
        st.x = ux; st.y = uy; st.tick = o.tick;
      }
      // A bump is usually a friendly hull (terrain is routed around by the
      // BFS field): just pause and let it clear. Reversing into the hull
      // behind starts a pinball. Genuine terrain traps are escaped by the
      // 60-tick stuck detector's reverse below.
      if (u.blocked) pauseUntil[u.id] = o.tick + 6;
      if (pauseUntil[u.id] && o.tick < pauseUntil[u.id] && o.canMove) {
        order.throttle = 0;
        units.push(order);
        continue;
      }
      if (reverseUntil[u.id] && o.tick < reverseUntil[u.id] && o.canMove) {
        reverseOut(u, order);
        units.push(order);
        continue;
      }

      // ---- drone: spotter, standoff ~16-26 tiles from nearest known enemy ----
      if (u.kind === "drone") {
        let near = null, nd = Infinity;
        for (const id in mem) {
          const m = mem[id];
          const d = dist(ux, uy, m.x, m.y);
          if (d < nd) { nd = d; near = m; }
        }
        if (near && nd < 16 * FP) {
          const away = angleTo(near.x, near.y, ux, uy);
          const rad = (away / FULL) * 2 * Math.PI;
          driveTo(u, ux + Math.cos(rad) * FP * 8, uy + Math.sin(rad) * FP * 8, order, 1);
        } else if (near && nd > 26 * FP) {
          driveTo(u, near.x, near.y, order, 0.8);
        } else if (o.canMove) {
          const ob = pickObjective(o, ux, uy);
          if (ob) driveTo(u, ob.x, ob.y, order, 0.5);
        }
        units.push(order);
        continue;
      }

      // ---- firing target: scouts prefer enemy drones (anti-air) ----
      let tgt = focus;
      if (u.kind === "scout") {
        let bd = Infinity;
        for (const c of o.contacts) if (c.kind === "drone") { const d = dist(ux, uy, c.x, c.y); if (d < bd) { bd = d; tgt = c; } }
      }
      const hasAmmo = (u.ammo === undefined || u.ammo === -1 || u.ammo > 0);
      let firing = false;
      let aim = null, aimDist = Infinity;
      if (tgt && spec.gun.mode === "direct") {
        aim = leadPoint(u, tgt);
        aimDist = dist(ux, uy, aim[0], aim[1]);
        const tol = spec.gun.aimTolerance || 102;
        if (u.reload === 0 && hasAmmo && aimDist <= spec.gun.maxRange * 0.98 && aimDist >= (spec.gun.minRange || 0)) {
          if (u.kind === "scout") {
            const want = angleTo(ux, uy, aim[0], aim[1]);
            if (Math.abs(angDiff(u.heading, want)) <= tol) { order.fire = true; firing = true; }
          } else {
            order.aimAt = aim;
            const want = angleTo(ux, uy, aim[0], aim[1]);
            if (Math.abs(angDiff(u.turret, want)) <= tol) { order.fire = true; firing = true; }
          }
        } else if (aimDist <= spec.gun.maxRange * 0.98 && u.kind !== "scout") {
          order.aimAt = aim; // keep tracking while reloading
        }
      }

      // ---- movement ----
      if (o.canMove) {
        if (firing && u.kind !== "scout") {
          order.throttle = 0; // halt to shoot: zero move dispersion
        } else if (u.kind === "scout" && tgt) {
          const heavy = tgt.kind === "mbt" || tgt.kind === "artillery" || tgt.kind === "missile";
          if (heavy && aimDist < 11 * FP) {
            const away = angleTo(tgt.x, tgt.y, ux, uy);
            const rad = (away / FULL) * 2 * Math.PI;
            driveTo(u, ux + Math.cos(rad) * FP * 6, uy + Math.sin(rad) * FP * 6, order, 1);
          } else if (aimDist > spec.gun.maxRange * 0.75) {
            driveField(u, aim[0], aim[1], order, 1);
          } else {
            const want = angleTo(ux, uy, aim[0], aim[1]);
            const dd = angDiff(u.heading, want);
            order.steer = clamp(Math.round((dd / spec.turnRate) * FP), -FP, FP);
            order.throttle = Math.abs(dd) > 256 ? Math.round(FP * 0.3) : 0;
          }
        } else if (u.kind === "mbt") {
          const lowAmmo = (u.ammo !== undefined && u.ammo !== -1 && u.ammo <= 3);
          const nearFight = tgt && aimDist < 30 * FP;
          const isCapper = (u.id === capperMbtId);
          if (lowAmmo && !nearFight) {
            const sx = mySpawn[0] * FP + FP / 2, sy = mySpawn[1] * FP + FP / 2;
            if (dist(ux, uy, sx, sy) > 3 * FP) { if (!driveHome(u, order, 1)) driveField(u, sx, sy, order, 1); }
            else order.throttle = 0; // parked at spawn: resupplying
          } else if (isCapper) {
            // objective-holder: go to the point and sit on it; never chase —
            // the fighter does that. Only halt to shoot once ON the point
            // (halting mid-route to snipe is how it got pinned and shot up).
            const ob = pickObjective(o, ux, uy);
            const tp = ob ? objPoint(u, ob) : null;
            const dOb = tp ? dist(ux, uy, tp[0], tp[1]) : Infinity;
            if (tgt && aimDist <= spec.gun.maxRange * 0.98 && dOb <= 8 * FP) {
              order.throttle = 0; // on the point and in range: hold and shoot
            } else if (ob) {
              if (dOb > (ob.radius || 5 * FP) * 0.6) driveField(u, tp[0], tp[1], order, 0.9);
              else order.throttle = 0;
            }
          } else if (tgt && aimDist > spec.gun.maxRange * 0.85) {
            driveField(u, aim[0], aim[1], order, 0.95); // close to firing range
          } else if (tgt) {
            order.throttle = 0; // in range: hold and shoot
          } else if (memTarget && dist(ux, uy, memTarget.x, memTarget.y) < 35 * FP) {
            driveField(u, memTarget.x, memTarget.y, order, 0.9);
          } else {
            const ob = pickObjective(o, ux, uy);
            if (ob) {
              const tp = objPoint(u, ob);
              const d = dist(ux, uy, tp[0], tp[1]);
              if (d > (ob.radius || 5 * FP) * 0.6) driveField(u, tp[0], tp[1], order, 0.9);
              else order.throttle = 0;
            }
          }
        } else if (u.kind === "scout") {
          const ob = pickObjective(o, ux, uy);
          if (ob) {
            const tp = objPoint(u, ob);
            const d = dist(ux, uy, tp[0], tp[1]);
            if (d > (ob.radius || 5 * FP) * 0.6) driveField(u, tp[0], tp[1], order, 0.9);
            else order.throttle = 0;
          }
        }
      }
      units.push(order);
    }

    const out = { units };
    if (o.tick - lastSay >= 600) {
      lastSay = o.tick;
      out.say = focus ? "engaging " + focus.kind : (memTarget ? "moving to last contact" : "holding objectives");
    }
    return out;
  },
};
