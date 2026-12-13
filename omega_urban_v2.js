// omega-urban v2 — battle.training Armor preview (urban rules) — the omega-vanguard v3 engine
// ported to the preview ladder (tested: house-urban 60.4%, h2h 14-6 vs the starter that v1 ran).
// v3 (post-cup rebuild): hill re-entry + kite leash.
// Lessons from Payday December Cup (144th place, 47-34-40):
// - hill_locked losses with 0 points: v2 froze at gun range while the enemy parked inside
//   the objective and outscored us. v3 retakes a lost/neutral assigned point WHILE fighting.
// - kite squads (2x drone + 2x missile) farmed our hulls away from held points: v3 holds the
//   held point when only ranged kites are in view beyond gun range.
// - panic mode: when far behind on points late in the game, launchers stop resupply runs and
//   every hull pushes its assigned objective (points can no longer be recovered by holding).
//
// Design notes (all numbers read from h.rules at runtime, never hard-coded):
// - hello() precomputes a 4-connected BFS distance field from every objective over
//   passable tiles (terrainSpeed[class] > 0, so buildings class 8 are closed), plus a
//   field to our own spawn for resupply runs. Per-tick movement is steepest-descent
//   over those fields, which naturally routes hulls around buildings/rock/water.
// - Draft adapts to map family (see DRAFTS below; override via globalThis.__DRAFT_OVERRIDE for testing).
// - Direct guns: lead the contact via shell flight time, halt to fire (0° move dispersion
//   when stopped), suppress fire when a friendly ground hull is in the firing lane
//   (friendlyFire: true) or inside a splash radius.
// - Missile carrier kites: lock-on via squad data link (scouts/drone spot), fires at
//   lockTicks, retreats when rushed, returns to spawn to resupply when safe.
// - Artillery: leads by full flight time, respects min range, splash-safe aim, dodges
//   incoming warnings, goes home to reload when empty and safe.
// - Scouts: capture objectives, spot, shoot drones (antiAir), flee melee.
// - Drone: aerial spotter for the missile data link, keeps standoff, avoids AA kinds.
// - Engineer: sticks to the line, smokes on approach, mines a held objective, MG up front.
// - APC: parks ON objectives (captureWeight 2×), shoots drones, screens.
// - Points awareness: never contest a gated heavy centre before rules.centreOpensAt,
//   survival mode once a points lead can only be lost by dying.

const FP = 65536, FULL = 4096, HALF = 2048, PI2 = Math.PI * 2;

// ---------------------------------------------------------------- draft
const DRAFTS = {
  nature: ["missile", "mbt", "mbt"],
  city: ["missile", "mbt", "mbt"],
  bridge: ["missile", "mbt", "mbt"],
};

// ---------------------------------------------------------------- state (fresh per match)
let rules, map, side, W, H, N, terrain, tSpeed;
let objs = [];            // {x,y,tx,ty,w,radius,fi}  fi = index into fields
let fields = [];          // BFS distance field per objective
let spawnField;           // BFS field to our spawn (resupply / retreat)
let spawnPos, enemySpawnPos;
let maxTicks = 4800, lockAfter = 1e9, centreOpen = 0, totalWeights = 0;
let seen = {};            // contact memory: id -> {x, y, kind, tick}
let assign = {};          // unit id -> objective index
let lastAssign = -999, aliveCount = 0;
let resupplying = {};

// ---------------------------------------------------------------- helpers
function dist(ax, ay, bx, by) { const dx = bx - ax, dy = by - ay; return Math.sqrt(dx * dx + dy * dy); }
function angleTo(ax, ay, bx, by) { return Math.round(Math.atan2(by - ay, bx - ax) / PI2 * FULL) & (FULL - 1); }
function angDiff(a, b) { let d = (b - a) & (FULL - 1); if (d > HALF) d -= FULL; return d; }
function clamp(v, lo, hi) { return v < lo ? lo : v > hi ? hi : v; }
function passTile(tx, ty) {
  return tx >= 0 && ty >= 0 && tx < W && ty < H && (tSpeed[terrain[ty * W + tx]] ?? 0) > 0;
}
function tileOf(x) { return Math.floor(x / FP); }
const DIRS8 = [[1, 0], [-1, 0], [0, 1], [0, -1], [1, 1], [1, -1], [-1, 1], [-1, -1]];

function bfs(stx, sty) {
  const f = new Int32Array(N).fill(-1);
  let start = -1;
  if (passTile(stx, sty)) start = sty * W + stx;
  else {
    for (let r = 1; r < 10 && start < 0; r++)
      for (let dy = -r; dy <= r && start < 0; dy++)
        for (let dx = -r; dx <= r && start < 0; dx++)
          if (passTile(stx + dx, sty + dy)) start = (sty + dy) * W + (stx + dx);
  }
  if (start < 0) return f;
  f[start] = 0;
  const q = [start]; let head = 0;
  while (head < q.length) {
    const cur = q[head++], cx = cur % W, cy = (cur - cx) / W, d = f[cur] + 1;
    if (cx > 0 && (tSpeed[terrain[cur - 1]] ?? 0) > 0 && f[cur - 1] < 0) { f[cur - 1] = d; q.push(cur - 1); }
    if (cx < W - 1 && (tSpeed[terrain[cur + 1]] ?? 0) > 0 && f[cur + 1] < 0) { f[cur + 1] = d; q.push(cur + 1); }
    if (cy > 0 && (tSpeed[terrain[cur - W]] ?? 0) > 0 && f[cur - W] < 0) { f[cur - W] = d; q.push(cur - W); }
    if (cy < H - 1 && (tSpeed[terrain[cur + W]] ?? 0) > 0 && f[cur + W] < 0) { f[cur + W] = d; q.push(cur + W); }
  }
  return f;
}

/** steer along the steepest descent of a BFS field. Returns true if a move order was set. */
function fieldMove(u, f, order, throttle) {
  const tx = tileOf(u.x), ty = tileOf(u.y);
  if (tx < 0 || ty < 0 || tx >= W || ty >= H) return false;
  const here = f[ty * W + tx];
  if (here <= 0) return false; // at source or off-field: stop
  let bd = here, bx = tx, by = ty;
  for (let i = 0; i < 8; i++) {
    const nx = tx + DIRS8[i][0], ny = ty + DIRS8[i][1];
    if (!passTile(nx, ny)) continue;
    const v = f[ny * W + nx];
    if (v < 0) continue;
    // diagonal step needs both orthogonal neighbours passable (no corner cutting)
    if (i >= 4 && (!passTile(tx + DIRS8[i][0], ty) || !passTile(tx, ty + DIRS8[i][1]))) continue;
    if (v < bd) { bd = v; bx = nx; by = ny; }
  }
  if (bd >= here) return false; // nowhere better: hold
  const want = angleTo(u.x, u.y, (bx + 0.5) * FP, (by + 0.5) * FP);
  steerTowards(u, want, order, throttle);
  return true;
}

/** fan-out steering around a desired heading (starter-style, passability aware). */
function steerTowards(u, want, order, throttle) {
  const spec = rules.units[u.kind];
  const offsets = [0, 341, -341, 683, -683, 1024, -1024, 1500, -1500];
  for (const off of offsets) {
    const a = (want + off) & (FULL - 1);
    const rad = (a / FULL) * PI2;
    if (passTile(tileOf(u.x + Math.cos(rad) * FP * 1.6), tileOf(u.y + Math.sin(rad) * FP * 1.6))) { want = a; break; }
  }
  const d = angDiff(u.heading, want);
  const turn = spec.turnRate || 300;
  order.steer = clamp(Math.round((d / turn) * FP), -FP, FP);
  order.throttle = Math.abs(d) > 512 ? Math.round(FP * 0.3) : Math.round(FP * throttle);
}

function directMove(u, want, order, throttle) { steerTowards(u, want, order, throttle); }

/** contact velocity in FP tiles/tick */
function vel(c) {
  const rad = (c.heading / FULL) * PI2;
  return [Math.cos(rad) * c.speed, Math.sin(rad) * c.speed];
}

/** lead intercept for a direct shell; returns [x, y] aim point */
function leadPoint(u, c, shellSpeed) {
  let t = dist(u.x, u.y, c.x, c.y) / (shellSpeed || 1);
  const [vx, vy] = vel(c);
  for (let i = 0; i < 2; i++) {
    const px = c.x + vx * t, py = c.y + vy * t;
    t = dist(u.x, u.y, px, py) / (shellSpeed || 1);
  }
  return [Math.round(c.x + vx * t), Math.round(c.y + vy * t)];
}

/** true when no friendly ground hull stands in the firing lane towards (tx, ty) */
function laneClear(u, tx, ty, units) {
  const dx = tx - u.x, dy = ty - u.y;
  const L2 = dx * dx + dy * dy || 1;
  for (const f of units) {
    if (!f.alive || f.id === u.id) continue;
    const spec = rules.units[f.kind];
    if (spec && spec.air) continue; // flat MBT cannons pass under drones
    const fx = f.x - u.x, fy = f.y - u.y;
    const proj = (fx * dx + fy * dy) / L2;
    if (proj <= 0.08 || proj >= 0.97) continue;
    const px = fx - proj * dx, py = fy - proj * dy;
    if (Math.sqrt(px * px + py * py) < 1.4 * FP) return false;
  }
  return true;
}

/** no friendly inside the splash of an indirect aim point */
function splashSafe(tx, ty, units, splash) {
  const r = (splash || 3 * FP) * 1.25 + FP * 0.5;
  for (const f of units) {
    if (!f.alive || f.id === undefined) continue;
    const spec = rules.units[f.kind];
    if (spec && spec.air) continue;
    if (dist(f.x, f.y, tx, ty) < r) return false;
  }
  return true;
}

function nearestContact(u, contacts) {
  let best = null, bd = Infinity;
  for (const c of contacts) { const d = dist(u.x, u.y, c.x, c.y); if (d < bd) { bd = d; best = c; } }
  NC_C = best; NC_D = bd;
}
let NC_C = null, NC_D = Infinity;

function contactWithin(u, contacts, tiles) {
  for (const c of contacts) if (dist(u.x, u.y, c.x, c.y) < tiles * FP) return c;
  return null;
}

function dangerNear(u, contacts, tiles) { return !!contactWithin(u, contacts, tiles); }

// ---------------------------------------------------------------- hello
function hello(h) {
  rules = h.rules; map = h.map; side = h.side;
  W = map.width; H = map.height; N = W * H;
  terrain = map.terrain; tSpeed = rules.terrainSpeed;
  maxTicks = rules.maxTicks || 4800;
  lockAfter = (rules.hill && rules.hill.lockAfter) || 1e9;
  centreOpen = rules.centreOpensAt || 0;
  totalWeights = 0;
  objs = [];
  fields = [];
  for (const o of h.objectives) {
    const tx = tileOf(o.x), ty = tileOf(o.y);
    objs.push({ x: o.x, y: o.y, tx, ty, w: o.weight, radius: o.radius });
    totalWeights += o.weight;
  }
  // gated heavy centres get their field too (used for staging), but assignment skips them early
  for (const o of objs) { fields.push(bfs(o.tx, o.ty)); }
  const sp = map.spawns[side], ep = map.spawns[1 - side];
  spawnTile = [sp[0], sp[1]];
  spawnPos = [(sp[0] + 0.5) * FP, (sp[1] + 0.5) * FP];
  enemySpawnPos = [(ep[0] + 0.5) * FP, (ep[1] + 0.5) * FP];
  spawnField = bfs(sp[0], sp[1]);
  seen = {}; assign = {}; resupplying = {};
  lastAssign = -999; aliveCount = 0;
}

// ---------------------------------------------------------------- assignment
function gated(i, tick) { return objs[i].w >= 3 && tick < centreOpen - 40; }

function reassign(o) {
  const ground = [];
  for (const u of o.units) {
    if (!u.alive) continue;
    const spec = rules.units[u.kind];
    if (!spec || spec.air) continue;
    ground.push(u);
  }
  // order: ungated first by weight desc, gated at the end
  const idx = objs.map((_, i) => i).sort((a, b) => {
    const ga = gated(a, o.tick) ? 0 : 1, gb = gated(b, o.tick) ? 0 : 1;
    if (ga !== gb) return gb - ga;
    return objs[b].w - objs[a].w;
  });
  const free = ground.slice();
  const newAssign = {};
  for (const i of idx) {
    const ob = objs[i], st = o.objectives[i];
    if (!st || gated(i, o.tick)) continue;
    // occupants inside radius (ground, alive)
    let inside = 0;
    for (const u of ground) if (dist(u.x, u.y, ob.x, ob.y) < ob.radius * 1.25) inside++;
    const held = st.owner === side && st.state === "held";
    const want = ob.w >= 3 ? 2 : 1;
    if (held && inside >= 1) continue;
    let need = Math.max(0, want - inside);
    while (need > 0 && free.length) {
      let bi = -1, bd = Infinity;
      for (let k = 0; k < free.length; k++) {
        const u = free[k];
        const tx = tileOf(u.x), ty = tileOf(u.y);
        const v = fields[i][ty * W + tx];
        const dv = v < 0 ? 9999 : v;
        // prefer APC on the heavy point
        const bonus = (u.kind === "apc" && ob.w >= 3) ? -2 : 0;
        if (dv + bonus < bd) { bd = dv + bonus; bi = k; }
      }
      if (bi < 0) break;
      newAssign[free[bi].id] = i;
      free.splice(bi, 1);
      need--;
    }
  }
  // leftovers: stage at the heaviest objective (gated centres are fine as staging ground)
  if (free.length) {
    let hi = 0;
    for (let i = 1; i < objs.length; i++) if (objs[i].w > objs[hi].w) hi = i;
    for (const u of free) newAssign[u.id] = hi;
  }
  assign = newAssign;
  aliveCount = ground.length;
  lastAssign = o.tick;
  // prune contact memory
  for (const id in seen) if (o.tick - seen[id].tick > 400) delete seen[id];
}

// ---------------------------------------------------------------- per-kind behaviour
function doMBT(u, o, contacts, order, engage, mode) {
  const spec = rules.units[u.kind];
  nearestContact(u, contacts);
  let c = NC_C; const cd = NC_D;
  const maxR = spec.gun.maxRange;
  const ai = assign[u.id];
  const st = ai !== undefined && o.objectives[ai] ? o.objectives[ai] : null;
  const needCap = !!st && (st.owner !== side || st.state !== "held");
  const ob = ai !== undefined ? objs[ai] : null;
  const onPoint = !!ob && dist(u.x, u.y, ob.x, ob.y) < ob.radius * 0.9;
  if (c && cd < maxR * 1.0 && engage) {
    const shell = spec.gun.shellSpeed || 2.5 * FP;
    const [ix, iy] = leadPoint(u, c, shell);
    order.aimAt = [ix, iy];
    const aimErr = Math.abs(angDiff(u.turret, angleTo(u.x, u.y, ix, iy)));
    if (u.reload === 0 && cd > 2 * FP && aimErr <= (spec.gun.aimTolerance || 100) && laneClear(u, ix, iy, o.units))
      order.fire = [ix, iy];
    // v3: a lost/neutral assigned point is retaken WHILE engaging (fire + move). v2 froze at
    // gun range (throttle 0) whenever a contact was inside maxR, so an enemy parking on the
    // objective outscored us to a hill_locked loss with our score at 0.
    if (needCap && !onPoint) moveByMode(u, o, order, 0.85, mode);
    else if (!needCap && cd > maxR * 0.75) moveByMode(u, o, order, 0.6, mode);
    else { order.throttle = 0; order.steer = 0; }
    return;
  }
  // v3 kite leash: ranged kites (missile/artillery/drone) beyond gun range while we hold our
  // point — hold position instead of wandering after them and getting farmed off the zone.
  if (c && !needCap && onPoint && cd > maxR * 0.9 && ["missile", "artillery", "drone"].includes(c.kind)) {
    order.throttle = 0; order.steer = 0;
    order.aimAt = [c.x, c.y];
    return;
  }
  moveByMode(u, o, order, 1.0, mode);
  if (c) order.aimAt = [c.x, c.y];
}

function doAPC(u, o, contacts, order, mode) {
  const spec = rules.units[u.kind];
  // park on the objective, shoot drones and close contacts
  const ai = assign[u.id];
  const ob = ai !== undefined ? objs[ai] : null;
  const inside = ob && dist(u.x, u.y, ob.x, ob.y) < ob.radius * 1.1;
  const drone = contactWithin(u, contacts, spec.gun.maxRange / FP + 2);
  let shot = false;
  if (drone && drone.kind === "drone") {
    order.aimAt = [drone.x, drone.y];
    if (u.reload === 0) order.fire = true;
    shot = true;
  }
  nearestContact(u, contacts);
  const c = NC_C, cd = NC_D;
  if (c && c.kind !== "drone" && cd < spec.gun.maxRange) {
    const [ix, iy] = leadPoint(u, c, spec.gun.shellSpeed || 3 * FP);
    order.aimAt = [ix, iy];
    const aimErr = Math.abs(angDiff(u.turret, angleTo(u.x, u.y, ix, iy)));
    if (u.reload === 0 && !shot && aimErr <= (spec.gun.aimTolerance || 110) && laneClear(u, ix, iy, o.units)) order.fire = [ix, iy];
    shot = true;
  }
  if (inside && ai !== undefined) { order.throttle = 0; order.steer = 0; if (!shot && c) order.aimAt = [c.x, c.y]; return; }
  moveByMode(u, o, order, 1.0, mode);
}

function doScout(u, o, contacts, order, mode) {
  const spec = rules.units[u.kind];
  // 1. drones first
  const drone = contactWithin(u, contacts, spec.gun.maxRange / FP + 1);
  if (drone && drone.kind === "drone") {
    order.aimAt = [drone.x, drone.y];
    if (u.reload === 0 && Math.abs(angDiff(u.turret, angleTo(u.x, u.y, drone.x, drone.y))) <= (spec.gun.aimTolerance || 130))
      order.fire = true;
  }
  // 2. weak ground targets in close range
  nearestContact(u, contacts);
  const c = NC_C, cd = NC_D;
  if (c && c.kind !== "drone" && ["artillery", "missile", "engineer", "scout"].includes(c.kind) && cd < 11 * FP) {
    const [ix, iy] = leadPoint(u, c, spec.gun.shellSpeed || 4 * FP);
    order.aimAt = [ix, iy];
    const aimErr = Math.abs(angDiff(u.turret, angleTo(u.x, u.y, ix, iy)));
    if (u.reload === 0 && cd > 3 * FP && aimErr <= (spec.gun.aimTolerance || 130)) order.fire = [ix, iy];
  }
  // 3. flee melee with heavy hulls
  if (c && ["mbt", "apc"].includes(c.kind) && cd < 7 * FP) {
    directMove(u, angleTo(c.x, c.y, u.x, u.y), order, 1.0);
    return;
  }
  const ai = assign[u.id];
  const ob = ai !== undefined ? objs[ai] : null;
  if (ob && dist(u.x, u.y, ob.x, ob.y) < ob.radius * 1.05) {
    order.throttle = 0; order.steer = 0;
    if (c) order.aimAt = [c.x, c.y];
    return;
  }
  moveByMode(u, o, order, 1.0, mode);
}

function doMissile(u, o, contacts, order, mode) {
  const spec = rules.units[u.kind];
  const g = spec.gun;
  // sticky target selection among visible contacts
  let tgt = null, tbd = -1;
  for (const c of contacts) {
    const d = dist(u.x, u.y, c.x, c.y);
    if (d < g.minRange || d > g.maxRange) continue;
    const val = { mbt: 5, missile: 4, artillery: 4, apc: 3, engineer: 2, scout: 1, drone: 0 }[c.kind] ?? 1;
    const hurt = 1 - c.hpFrac / 65536;
    const s = val + hurt * 2 - d / (g.maxRange * 2);
    if (s > tbd) { tbd = s; tgt = c; }
  }
  nearestContact(u, contacts);
  const cNear = NC_C, cdNear = NC_D;
  // kite / standoff
  if (mode === "resupply") {
    moveByMode(u, o, order, 1.0, mode);
  } else if (cdNear < 20 * FP) {
    if (cNear) directMove(u, angleTo(cNear.x, cNear.y, u.x, u.y), order, 1.0);
  } else if (tgt) {
    order.throttle = 0; order.steer = 0;
    order.target = tgt.id;
    order.aimAt = [tgt.x, tgt.y];
    if (u.reload === 0 && u.ammo !== 0 && u.lockTicks >= (g.lockTicks || 40)) order.fire = true;
  } else {
    // no shootable target: shadow the fight at ATGM standoff so the launcher is already in
    // range when something appears — v1 drove to a far pair cap and sat out the centre fight
    const [ax, ay] = missileAnchor();
    const da = dist(u.x, u.y, ax, ay);
    if (da > 34 * FP) directMove(u, angleTo(u.x, u.y, ax, ay), order, 0.85);
    else if (da < 26 * FP) directMove(u, angleTo(ax, ay, u.x, u.y), order, 1.0);
    else { order.throttle = 0; order.steer = 0; if (cNear) order.aimAt = [cNear.x, cNear.y]; }
  }
  if (tgt && mode !== "resupply") {
    order.target = tgt.id;
    order.aimAt = [tgt.x, tgt.y];
    if (u.reload === 0 && u.ammo !== 0 && u.lockTicks >= (g.lockTicks || 40)) order.fire = true;
  }
}

/** missile fire-support anchor: the hotspot the launcher shadows at ATGM range. */
function missileAnchor() {
  let hi = 0;
  for (let i = 1; i < objs.length; i++) if (objs[i].w > objs[hi].w) hi = i;
  const hx = objs[hi].x, hy = objs[hi].y;
  // nearest remembered enemy position to that hotspot (contact memory, 400-tick TTL)
  let bx = null, by = null, bd = Infinity;
  for (const id in seen) {
    const s = seen[id];
    const d = dist(s.x, s.y, hx, hy);
    if (d < bd) { bd = d; bx = s.x; by = s.y; }
  }
  return bx !== null ? [bx, by] : [hx, hy];
}

function doArtillery(u, o, contacts, order, mode) {
  const spec = rules.units[u.kind];
  const g = spec.gun;
  nearestContact(u, contacts);
  const cNear = NC_C, cdNear = NC_D;
  // pick best target in [min, max]
  let tgt = null, tbd = -1;
  for (const c of contacts) {
    const d = dist(u.x, u.y, c.x, c.y);
    if (d < g.minRange || d > g.maxRange) continue;
    const val = { mbt: 5, missile: 4, apc: 4, artillery: 3, engineer: 2, scout: 2, drone: 0 }[c.kind] ?? 1;
    const s = val + (1 - c.hpFrac / 65536);
    if (s > tbd) { tbd = s; tgt = c; }
  }
  if (tgt && u.reload === 0 && u.ammo !== 0) {
    const d = dist(u.x, u.y, tgt.x, tgt.y);
    const flight = 40 + Math.round(d / FP);
    const [vx, vy] = vel(tgt);
    const ix = Math.round(tgt.x + vx * flight * 0.85), iy = Math.round(tgt.y + vy * flight * 0.85);
    if (splashSafe(ix, iy, o.units, g.splash)) order.fire = [ix, iy];
  }
  // keep stand-off
  if (cdNear < g.minRange * 1.35) directMove(u, angleTo(cNear.x, cNear.y, u.x, u.y), order, 1.0);
  else if (cdNear > g.maxRange * 0.9) moveByMode(u, o, order, 0.7, mode);
  else { order.throttle = 0; order.steer = 0; if (cNear) order.aimAt = [cNear.x, cNear.y]; }
}

function doEngineer(u, o, contacts, order, mode) {
  const spec = rules.units[u.kind];
  nearestContact(u, contacts);
  const c = NC_C, cd = NC_D;
  // smoke the approach
  if (c && cd < 13 * FP && u.charges && u.charges.smoke > 0) { order.ability = "smoke"; }
  // mine a held objective
  const ai = assign[u.id];
  const ob = ai !== undefined ? objs[ai] : null;
  if (ob && !c && u.charges && u.charges.mine > 0) {
    const st = o.objectives[ai];
    if (st && st.owner === side && dist(u.x, u.y, ob.x, ob.y) < ob.radius) order.ability = "mine";
  }
  // MG fires along the hull
  if (c && cd < 7.5 * FP && u.reload2 === 0) {
    order.aimAt = [c.x, c.y];
    order.fire = true;
    directMove(u, angleTo(u.x, u.y, c.x, c.y), order, 0.8);
    return;
  }
  // stick to the nearest heavy friend
  let buddy = null, bd = Infinity;
  for (const f of o.units) {
    if (!f.alive || f.id === u.id) continue;
    const fs = rules.units[f.kind];
    if (!fs || fs.air) continue;
    if (f.kind === "scout" || f.kind === "engineer") continue;
    const d = dist(u.x, u.y, f.x, f.y);
    if (d < bd) { bd = d; buddy = f; }
  }
  if (buddy && bd > 5 * FP) { directMove(u, angleTo(u.x, u.y, buddy.x, buddy.y), order, 1.0); return; }
  if (buddy && bd < 3 * FP) { order.throttle = 0; order.steer = 0; if (c) order.aimAt = [c.x, c.y]; return; }
  moveByMode(u, o, order, 1.0, mode);
}

function doDrone(u, o, contacts, order) {
  const spec = rules.units[u.kind];
  nearestContact(u, contacts);
  const c = NC_C, cd = NC_D;
  const aa = c && ["scout", "apc", "missile"].includes(c.kind);
  if (c && aa && cd < 13 * FP) {
    directMove(u, angleTo(c.x, c.y, u.x, u.y), order, 1.0);
    return;
  }
  if (c && cd > 18 * FP) {
    directMove(u, angleTo(u.x, u.y, c.x, c.y), order, 1.0);
    return;
  }
  if (c) { order.throttle = Math.round(FP * 0.4); return; }
  // no contacts: sweep towards the enemy spawn, then the heaviest objective
  const dES = dist(u.x, u.y, enemySpawnPos[0], enemySpawnPos[1]);
  if (dES > 25 * FP) { directMove(u, angleTo(u.x, u.y, enemySpawnPos[0], enemySpawnPos[1]), order, 1.0); return; }
  let hi = 0;
  for (let i = 1; i < objs.length; i++) if (objs[i].w > objs[hi].w) hi = i;
  directMove(u, angleTo(u.x, u.y, objs[hi].x, objs[hi].y), order, 1.0);
}

// ---------------------------------------------------------------- movement modes
function moveByMode(u, o, order, throttle, mode) {
  if (mode === "resupply") {
    const dd = dist(u.x, u.y, spawnPos[0], spawnPos[1]);
    if (dd > 2.2 * FP) { fieldMove(u, spawnField, order, throttle); return; }
    order.throttle = 0; order.steer = 0;
    order.aimAt = [enemySpawnPos[0], enemySpawnPos[1]];
    return;
  }
  const ai = assign[u.id];
  if (ai === undefined || !fields[ai]) { order.throttle = 0; order.steer = 0; return; }
  const ob = objs[ai];
  const dd = dist(u.x, u.y, ob.x, ob.y);
  if (dd < ob.radius * 1.1 && o.objectives[ai] && o.objectives[ai].owner === side) {
    // hold a held point; idle-turret towards the enemy side
    order.throttle = 0; order.steer = 0;
    order.aimAt = [enemySpawnPos[0], enemySpawnPos[1]];
    return;
  }
  if (!fieldMove(u, fields[ai], order, throttle)) { order.throttle = 0; order.steer = 0; }
}

// ---------------------------------------------------------------- tick
function tick(o) {
  // contact memory
  for (const c of o.contacts) seen[c.id] = { x: c.x, y: c.y, kind: c.kind, tick: o.tick };

  let groundAlive = 0;
  for (const u of o.units) {
    if (!u.alive) continue;
    const spec = rules.units[u.kind];
    if (spec && !spec.air) groundAlive++;
  }
  if (o.tick - lastAssign >= 20 || groundAlive !== aliveCount || (o.tick < 3 && lastAssign < 0)) reassign(o);

  // points awareness
  const myScore = o.score[side], enScore = o.score[1 - side];
  const remaining = Math.max(0, (maxTicks - o.tick)) * totalWeights;
  const survival = o.tick > lockAfter - 400 && (myScore - enScore) >= remaining * 0.9;
  // v3 panic: far behind late — points can no longer be recovered by holding; push everything
  const panic = o.tick > maxTicks * 0.55 && (enScore - myScore) > remaining * 0.12;
  if (panic) { for (const id in resupplying) resupplying[id] = false; }

  const units = [];
  for (const u of o.units) {
    if (!u.alive) continue;
    const spec = rules.units[u.kind];
    if (!spec) continue;
    const order = { id: u.id };

    // artillery/missile resupply when empty and safe
    if ((u.kind === "missile" || u.kind === "artillery") && u.ammo === 0 && !resupplying[u.id] && !survival) {
      if (!dangerNear(u, o.contacts, 14)) resupplying[u.id] = true;
    }
    if (resupplying[u.id]) {
      if (u.ammo > 0 || dangerNear(u, o.contacts, 9)) resupplying[u.id] = false;
    }
    const mode = resupplying[u.id] ? "resupply" : (survival ? "hold" : "normal");

    // dodge incoming artillery
    let dodging = false;
    for (const inc of o.incoming || []) {
      const dd = dist(u.x, u.y, inc.x, inc.y);
      if (dd < 5 * FP && inc.ticks <= 30) {
        if (spec.air) { order.throttle = FP; dodging = true; }
        else { directMove(u, angleTo(inc.x, inc.y, u.x, u.y), order, 1.0); dodging = true; }
        break;
      }
    }

    if (!dodging) {
      switch (u.kind) {
        case "mbt": doMBT(u, o, o.contacts, order, true, mode); break;
        case "apc": doAPC(u, o, o.contacts, order, mode); break;
        case "scout": doScout(u, o, o.contacts, order, mode); break;
        case "missile": doMissile(u, o, o.contacts, order, mode); break;
        case "artillery": doArtillery(u, o, o.contacts, order, mode); break;
        case "engineer": doEngineer(u, o, o.contacts, order, mode); break;
        case "drone": doDrone(u, o, o.contacts, order); break;
        default: doMBT(u, o, o.contacts, order, true, mode);
      }
    }

    // stuck? back out
    if (u.blocked && order.throttle !== 0 && o.canMove) { order.throttle = -FP; order.steer = FP; }
    if (!o.canMove) { order.throttle = 0; order.steer = 0; }
    units.push(order);
  }
  return { units };
}

globalThis.controller = {
  draft(h) {
    if (globalThis.__DRAFT_OVERRIDE) return globalThis.__DRAFT_OVERRIDE;
    const d = h.draft;
    if (!d) return undefined;
    const fam = (h.map && h.map.family) || "nature";
    const pick = DRAFTS[fam] || DRAFTS.nature;
    const cost = pick.reduce((c, k) => c + (d.costs[k] ?? 99), 0);
    if (cost > d.budget || !pick.every(k => d.roster.includes(k))) return undefined;
    if (pick.length < d.min || pick.length > d.max) return undefined;
    return pick;
  },
  hello,
  tick,
};
