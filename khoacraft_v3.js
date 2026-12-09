// KhoaCraft Armor S3 Combined Arms Controller (v3 — QuickJS ultra-fast flat-queue BFS)
// Pure integer flat-array BFS flow fields (<15ms total in QuickJS), 4-connected around S3 buildings (class 8),
// dual 2x-capture anti-air APCs + MBT + Drone spotter, halt-to-shoot 0-deg MBT accuracy, tile-exact LOS & FF guard.

const FP = 65536;
const FULL = 4096;
const TWO_PI = Math.PI * 2;

let rules, map, side, W, H;
let passableGrid; // Uint8Array(W*H)
let objFlows = []; // { dist: Int16Array, dir: Int8Array, gx, gy }
let spawnFlow = null;
let lastContacts = new Map();
let mySpawn = [0, 0];
let enemySpawn = [0, 0];
let mapCenter = [0, 0];

const DX4 = [1, -1, 0, 0];
const DY4 = [0, 0, 1, -1];
const REV4 = [1, 0, 3, 2];

function dist(ax, ay, bx, by) { return Math.hypot(bx - ax, by - ay); }
function angleTo(ax, ay, bx, by) { return Math.round((Math.atan2(by - ay, bx - ax) / TWO_PI) * FULL) & (FULL - 1); }
function angDiff(a, b) { let d = (b - a) & (FULL - 1); return d > FULL / 2 ? d - FULL : d; }
function clamp(v, lo, hi) { return v < lo ? lo : v > hi ? hi : v; }

function tilePassable(tx, ty) {
  return tx >= 0 && ty >= 0 && tx < W && ty < H && passableGrid[ty * W + tx] === 1;
}
function posPassable(x, y) { return tilePassable((x / FP) | 0, (y / FP) | 0); }

// Ultra-fast integer flat-queue BFS (runs in ~10ms per objective even in QuickJS)
let bfsQueue = null;
function computeBFSFlow(goalTx, goalTy) {
  const N = W * H;
  if (!bfsQueue || bfsQueue.length < N) bfsQueue = new Int32Array(N);
  const distArr = new Int16Array(N);
  distArr.fill(-1);
  const nextDir = new Int8Array(N);
  nextDir.fill(-1);

  let gx = clamp(goalTx, 0, W - 1), gy = clamp(goalTy, 0, H - 1);
  if (!tilePassable(gx, gy)) {
    outer: for (let r = 1; r <= 8; r++) {
      for (let dy = -r; dy <= r; dy++) {
        for (let dx = -r; dx <= r; dx++) {
          if (tilePassable(gx + dx, gy + dy)) { gx += dx; gy += dy; break outer; }
        }
      }
    }
  }

  let head = 0, tail = 0;
  const start = gy * W + gx;
  distArr[start] = 0;
  bfsQueue[tail++] = start;

  while (head < tail) {
    const cur = bfsQueue[head++];
    const nd = distArr[cur] + 1;
    const cx = cur % W;
    const cy = (cur - cx) / W;

    // 4-connected neighbors unrolled for maximum QuickJS speed
    if (cx + 1 < W) {
      const ni = cur + 1;
      if (passableGrid[ni] === 1 && distArr[ni] === -1) { distArr[ni] = nd; nextDir[ni] = 1; bfsQueue[tail++] = ni; }
    }
    if (cx - 1 >= 0) {
      const ni = cur - 1;
      if (passableGrid[ni] === 1 && distArr[ni] === -1) { distArr[ni] = nd; nextDir[ni] = 0; bfsQueue[tail++] = ni; }
    }
    if (cy + 1 < H) {
      const ni = cur + W;
      if (passableGrid[ni] === 1 && distArr[ni] === -1) { distArr[ni] = nd; nextDir[ni] = 3; bfsQueue[tail++] = ni; }
    }
    if (cy - 1 >= 0) {
      const ni = cur - W;
      if (passableGrid[ni] === 1 && distArr[ni] === -1) { distArr[ni] = nd; nextDir[ni] = 2; bfsQueue[tail++] = ni; }
    }
  }
  return { dist: distArr, dir: nextDir, gx, gy };
}

function flowTarget(flow, x, y) {
  let tx = clamp((x / FP) | 0, 0, W - 1);
  let ty = clamp((y / FP) | 0, 0, H - 1);
  if (flow.dir[ty * W + tx] === -1) {
    for (let r = 1; r <= 4; r++) {
      for (let dy = -r; dy <= r; dy++) {
        for (let dx = -r; dx <= r; dx++) {
          const nx = tx + dx, ny = ty + dy;
          if (nx >= 0 && ny >= 0 && nx < W && ny < H && flow.dir[ny * W + nx] !== -1) {
            return [nx * FP + 32768, ny * FP + 32768];
          }
        }
      }
    }
    return [flow.gx * FP + 32768, flow.gy * FP + 32768];
  }
  for (let step = 0; step < 3; step++) {
    const d = flow.dir[ty * W + tx];
    if (d === -1) break;
    const nx = tx + DX4[d], ny = ty + DY4[d];
    if (!tilePassable(nx, ny)) break;
    tx = nx; ty = ny;
  }
  return [tx * FP + 32768, ty * FP + 32768];
}

function clearDirectShot(ax, ay, bx, by) {
  const dx = bx - ax, dy = by - ay;
  const dTiles = Math.hypot(dx, dy) / FP;
  if (dTiles < 0.5) return true;
  const steps = Math.ceil(dTiles * 2);
  const sTx = clamp((ax / FP) | 0, 0, W - 1), sTy = clamp((ay / FP) | 0, 0, H - 1);
  const eTx = clamp((bx / FP) | 0, 0, W - 1), eTy = clamp((by / FP) | 0, 0, H - 1);
  const hScale = (rules.heightScale ?? 3277) / FP;
  const z0 = map.heights[sTy * W + sTx] * hScale + 0.5;
  const z1 = map.heights[eTy * W + eTx] * hScale + 0.35;
  let forestCount = 0;
  let lastTile = sTy * W + sTx;
  const maxForest = rules.forestStopsShellsAfter ?? 4;

  for (let i = 1; i < steps; i++) {
    const t = i / steps;
    const tx = ((ax + dx * t) / FP) | 0;
    const ty = ((ay + dy * t) / FP) | 0;
    if (tx < 0 || ty < 0 || tx >= W || ty >= H) return false;
    const idx = ty * W + tx;
    if (idx === lastTile) continue;
    lastTile = idx;
    const terr = map.terrain[idx];
    if (terr === 6 || terr === 8) return false;
    if (terr === 1) {
      forestCount++;
      if (forestCount >= maxForest) return false;
    }
    if (map.heights[idx] * hScale > z0 + (z1 - z0) * t + 0.15) return false;
  }
  return true;
}

function friendlyInLineOfFire(shooter, tx, ty, myUnits) {
  const vx = tx - shooter.x, vy = ty - shooter.y;
  const len2 = vx * vx + vy * vy;
  if (len2 < 1) return false;
  const len = Math.sqrt(len2);
  for (let i = 0; i < myUnits.length; i++) {
    const f = myUnits[i];
    if (!f.alive || f.id === shooter.id || f.kind === "drone") continue;
    const fx = f.x - shooter.x, fy = f.y - shooter.y;
    const proj = (fx * vx + fy * vy) / len;
    if (proj <= 0 || proj >= len) continue;
    if (Math.abs(fx * vy - fy * vx) / len < FP * 1.15) return true;
  }
  return false;
}

function canAntiAir(spec) {
  if (spec.gun && spec.gun.antiAir === true) return true;
  if (spec.gun && spec.gun.antiAir === false) return false;
  return true;
}

const STEER_OFFSETS = [0, 256, -256, 512, -512, 768, -768, 1024, -1024, 1365, -1365];
function steerToPoint(u, spec, gx, gy, allowReverse) {
  let want = angleTo(u.x, u.y, gx, gy);
  const isDrone = u.kind === "drone";
  if (!isDrone) {
    for (let i = 0; i < STEER_OFFSETS.length; i++) {
      const a = (want + STEER_OFFSETS[i]) & (FULL - 1);
      const rad = (a / FULL) * TWO_PI;
      const c = Math.cos(rad), s = Math.sin(rad);
      if (posPassable(u.x + c * FP * 0.85, u.y + s * FP * 0.85) &&
          posPassable(u.x + c * FP * 1.6, u.y + s * FP * 1.6)) {
        want = a;
        break;
      }
    }
  }
  const d = angDiff(u.heading, want);
  if (u.blocked && !isDrone) return { steer: d >= 0 ? FP : -FP, throttle: -FP };
  if (allowReverse && Math.abs(d) > 1365) {
    const revWant = (want + FULL / 2) & (FULL - 1);
    const rd = angDiff(u.heading, revWant);
    return { steer: clamp(Math.round((rd / Math.max(1, spec.turnRate)) * FP), -FP, FP), throttle: -Math.round(FP * 0.85) };
  }
  const steer = clamp(Math.round((d / Math.max(1, spec.turnRate)) * FP), -FP, FP);
  let throttle = FP;
  if (Math.abs(d) > 800) throttle = Math.round(FP * 0.15);
  else if (Math.abs(d) > 400) throttle = Math.round(FP * 0.55);
  return { steer, throttle };
}

function faceHeading(u, spec, wantAngle) {
  const d = angDiff(u.heading, wantAngle);
  if (Math.abs(d) <= 45) return { steer: 0, throttle: 0 };
  return { steer: clamp(Math.round((d / Math.max(1, spec.turnRate)) * FP), -FP, FP), throttle: 0 };
}

globalThis.controller = {
  draft(h) {
    const d = h.draft;
    if (!d) return undefined;
    // Budget 12: MBT (4) + APC (3) + APC (3) + Drone (2) = 12
    const pick = ["mbt", "apc", "apc", "drone"];
    const cost = pick.reduce((c, k) => c + (d.costs[k] ?? 99), 0);
    if (cost <= d.budget && pick.every(k => d.roster.includes(k))) return pick;
    const fb = ["mbt", "mbt", "scout", "scout"];
    return fb.every(k => d.roster.includes(k)) ? fb : undefined;
  },

  hello(h) {
    rules = h.rules; map = h.map; side = h.side; W = map.width; H = map.height;
    mySpawn = [map.spawns[side][0] * FP + 32768, map.spawns[side][1] * FP + 32768];
    enemySpawn = [map.spawns[1 - side][0] * FP + 32768, map.spawns[1 - side][1] * FP + 32768];
    mapCenter = [Math.floor(W / 2) * FP + 32768, Math.floor(H / 2) * FP + 32768];

    const N = W * H;
    passableGrid = new Uint8Array(N);
    const tSpeed = rules.terrainSpeed || [];
    for (let i = 0; i < N; i++) {
      passableGrid[i] = (tSpeed[map.terrain[i]] ?? 0) > 0 ? 1 : 0;
    }

    objFlows = (h.objectives || []).map(ob => computeBFSFlow((ob.x / FP) | 0, (ob.y / FP) | 0));
    spawnFlow = null; // lazy compute only if ammo runs out
    lastContacts = new Map();
  },

  tick(o) {
    const curContacts = new Map();
    for (let i = 0; i < o.contacts.length; i++) {
      const c = o.contacts[i];
      const prev = lastContacts.get(c.id);
      let vx = 0, vy = 0;
      if (prev && o.tick - prev.tick === 1) { vx = c.x - prev.x; vy = c.y - prev.y; }
      else { const r = (c.heading / FULL) * TWO_PI; vx = Math.cos(r) * c.speed; vy = Math.sin(r) * c.speed; }
      const item = { id: c.id, kind: c.kind, x: c.x, y: c.y, heading: c.heading, speed: c.speed, hpFrac: c.hpFrac, vx, vy, tick: o.tick };
      curContacts.set(c.id, item);
      lastContacts.set(c.id, item);
    }

    const objs = o.objectives || [];
    const centreOpensAt = rules.centreOpensAt ?? (rules.hill && rules.hill.opensAt) ?? 0;
    const centreActive = o.tick >= centreOpensAt - 120;

    let centreIdx = -1, bestCD = Infinity;
    for (let i = 0; i < objs.length; i++) {
      const d = dist(objs[i].x, objs[i].y, mapCenter[0], mapCenter[1]);
      if (d < FP * 14 && d < bestCD) { bestCD = d; centreIdx = i; }
    }

    const groundUnits = o.units.filter(u => u.alive && u.kind !== "drone");
    const assignedObj = new Map();
    const objLoad = new Array(objs.length).fill(0);
    const orderedGround = groundUnits.slice().sort((a, b) => {
      const pa = a.kind === "apc" ? 0 : a.kind === "mbt" ? 1 : 2;
      const pb = b.kind === "apc" ? 0 : b.kind === "mbt" ? 1 : 2;
      return pa - pb || a.id - b.id;
    });

    for (let g = 0; g < orderedGround.length; g++) {
      const u = orderedGround[g];
      let bestI = -1, bestSc = -1e9;
      const tx = clamp((u.x / FP) | 0, 0, W - 1);
      const ty = clamp((u.y / FP) | 0, 0, H - 1);
      const tIdx = ty * W + tx;
      for (let i = 0; i < objs.length; i++) {
        const ob = objs[i];
        const isCentre = (i === centreIdx);
        const fd = objFlows[i] ? objFlows[i].dist[tIdx] : -1;
        const pathDist = fd >= 0 ? fd : dist(u.x, u.y, ob.x, ob.y) / FP;

        const heldByUs = ob.owner === side && ob.state === "held";
        const heldByEnemy = ob.owner === (1 - side);
        const contested = ob.state === "contested";

        let pri = ob.weight * 40;
        if (isCentre && !centreActive) pri *= 0.1;
        else if (isCentre && centreActive) pri *= 1.65;

        if (heldByEnemy) pri *= 1.45;
        else if (contested) pri *= 1.55;
        else if (!heldByUs) pri *= 1.25;
        else pri *= 0.55;

        if (objLoad[i] > 0) {
          if (isCentre && centreActive && objLoad[i] === 1 && (contested || heldByEnemy || !heldByUs)) pri *= 0.9;
          else pri *= 0.22 / objLoad[i];
        }
        if (u.kind === "apc" && isCentre && centreActive) pri *= 1.3;

        const sc = pri / (8 + pathDist);
        if (sc > bestSc) { bestSc = sc; bestI = i; }
      }
      if (bestI >= 0) { assignedObj.set(u.id, bestI); objLoad[bestI]++; }
    }

    function dodgeIncoming(u) {
      const incs = o.incoming;
      if (!incs || incs.length === 0) return null;
      for (let i = 0; i < incs.length; i++) {
        const inc = incs[i];
        const d = dist(u.x, u.y, inc.x, inc.y);
        if (d < FP * 4.5) {
          const ang = d > 100 ? angleTo(inc.x, inc.y, u.x, u.y) : (u.heading + 1024) & (FULL - 1);
          const rad = (ang / FULL) * TWO_PI;
          return [u.x + Math.cos(rad) * FP * 6, u.y + Math.sin(rad) * FP * 6];
        }
      }
      return null;
    }

    let focusId = -1, lowestHp = Infinity;
    for (const c of curContacts.values()) {
      if (c.kind !== "drone" && c.hpFrac < lowestHp) { lowestHp = c.hpFrac; focusId = c.id; }
    }

    const units = [];
    for (let ui = 0; ui < o.units.length; ui++) {
      const u = o.units[ui];
      if (!u.alive) continue;
      const spec = rules.units[u.kind];
      const order = { id: u.id };

      if (u.kind === "drone") {
        let gx = mapCenter[0], gy = mapCenter[1];
        if (curContacts.size > 0) {
          let closestAA = null, minAAD = Infinity, sx = 0, sy = 0, cnt = 0;
          for (const c of curContacts.values()) {
            sx += c.x; sy += c.y; cnt++;
            if (c.kind === "scout" || c.kind === "apc" || c.kind === "missile") {
              const d = dist(u.x, u.y, c.x, c.y);
              if (d < minAAD) { minAAD = d; closestAA = c; }
            }
          }
          if (closestAA && minAAD < FP * 22) {
            const away = angleTo(closestAA.x, closestAA.y, u.x, u.y);
            const rad = (away / FULL) * TWO_PI;
            gx = clamp(closestAA.x + Math.cos(rad) * FP * 27, FP * 4, (W - 4) * FP);
            gy = clamp(closestAA.y + Math.sin(rad) * FP * 27, FP * 4, (H - 4) * FP);
          } else {
            const cx = sx / cnt, cy = sy / cnt;
            const ang = (angleTo(cx, cy, u.x, u.y) + 210) & (FULL - 1);
            const rad = (ang / FULL) * TWO_PI;
            gx = clamp(cx + Math.cos(rad) * FP * 24, FP * 4, (W - 4) * FP);
            gy = clamp(cy + Math.sin(rad) * FP * 24, FP * 4, (H - 4) * FP);
          }
        } else {
          const sweepLen = objs.length + 2;
          const slot = Math.floor(o.tick / 120) % sweepLen;
          if (slot === 0) { gx = mapCenter[0]; gy = mapCenter[1]; }
          else if (slot <= objs.length) { gx = objs[slot - 1].x; gy = objs[slot - 1].y; }
          else { gx = (mapCenter[0] + enemySpawn[0]) / 2; gy = (mapCenter[1] + enemySpawn[1]) / 2; }
        }
        if (o.canMove) {
          const mv = steerToPoint(u, spec, gx, gy, false);
          order.steer = mv.steer; order.throttle = mv.throttle;
        }
        units.push(order);
        continue;
      }

      let target = null, bestSc = -1e9, targetDist = Infinity;
      const aa = canAntiAir(spec);
      for (const c of curContacts.values()) {
        if (c.kind === "drone" && !aa) continue;
        const d = dist(u.x, u.y, c.x, c.y);
        const kindPri = c.kind === "missile" ? 135 : c.kind === "artillery" ? 130 : c.kind === "apc" ? 120 : c.kind === "mbt" ? 115 : c.kind === "drone" ? 105 : 90;
        const lowHp = ((FP - c.hpFrac) / FP) * 65;
        const focus = c.id === focusId ? 35 : 0;
        const inRange = (spec.gun && d <= spec.gun.maxRange * 1.05) ? 75 : 0;
        let los = 0;
        if (spec.gun && spec.gun.mode === "direct" && d <= spec.gun.maxRange * 1.1) {
          los = clearDirectShot(u.x, u.y, c.x, c.y) ? 55 : -75;
        }
        const sc = kindPri + lowHp + focus + inRange + los - (d / FP) * 1.5;
        if (sc > bestSc) { bestSc = sc; target = c; targetDist = d; }
      }

      let haltForShot = false;
      if (target && spec.gun && spec.gun.mode === "direct") {
        const shellSpd = spec.gun.shellSpeed || (FP * 2.5);
        const flight = clamp(targetDist / shellSpd, 0, 14);
        const leadX = Math.round(target.x + target.vx * flight * 0.85);
        const leadY = Math.round(target.y + target.vy * flight * 0.85);
        order.aimAt = [leadX, leadY];

        const aimAng = angleTo(u.x, u.y, leadX, leadY);
        const aimErr = Math.abs(angDiff(u.turret, aimAng));
        const aimed = aimErr <= spec.gun.aimTolerance;
        const clear = clearDirectShot(u.x, u.y, leadX, leadY);
        const ff = friendlyInLineOfFire(u, leadX, leadY, o.units);

        if (targetDist <= spec.gun.maxRange * 0.98 && clear && !ff && u.ammo !== 0) {
          if (u.kind === "mbt" && u.reload <= 4 && aimErr <= spec.gun.aimTolerance * 2) haltForShot = true;
          if (u.reload === 0 && aimed) {
            if (u.kind !== "mbt" || Math.abs(u.speed) < spec.maxSpeed * 0.45 || targetDist < FP * 15) {
              order.fire = true;
            }
          }
        }
      }

      if (o.canMove) {
        const evade = dodgeIncoming(u);
        if (evade) {
          const mv = steerToPoint(u, spec, evade[0], evade[1], true);
          order.steer = mv.steer; order.throttle = mv.throttle;
        } else if (u.ammo === 0) {
          if (!spawnFlow) spawnFlow = computeBFSFlow(map.spawns[side][0], map.spawns[side][1]);
          if (dist(u.x, u.y, mySpawn[0], mySpawn[1]) > FP * 2.5) {
            const wp = flowTarget(spawnFlow, u.x, u.y);
            const mv = steerToPoint(u, spec, wp[0], wp[1], false);
            order.steer = mv.steer; order.throttle = mv.throttle;
          }
        } else if (haltForShot) {
          order.throttle = 0; order.steer = 0;
        } else {
          const objIdx = assignedObj.get(u.id);
          const ob = objIdx !== undefined ? objs[objIdx] : null;
          const distToObj = ob ? dist(u.x, u.y, ob.x, ob.y) : Infinity;

          if (ob && distToObj <= ob.radius * 0.6) {
            const faceAng = target ? angleTo(u.x, u.y, target.x, target.y) : angleTo(u.x, u.y, enemySpawn[0], enemySpawn[1]);
            const mv = faceHeading(u, spec, faceAng);
            order.steer = mv.steer; order.throttle = mv.throttle;
          } else if (ob) {
            const wp = distToObj < FP * 4.5 ? [ob.x, ob.y] : flowTarget(objFlows[objIdx], u.x, u.y);
            const mv = steerToPoint(u, spec, wp[0], wp[1], false);
            order.steer = mv.steer; order.throttle = mv.throttle;
          }
        }
      }
      units.push(order);
    }
    return { units };
  },
};
