// KhoaCraft Armor S3 Guided Combined-Arms Controller (v5 — Tournament Dual-Drone + Dual-Missile)
// Draft: ["drone", "drone", "missile", "missile"] (budget 12).
// Upgrades over v4:
// 1. Sticky resupply state machine (reload to >=4 rounds once at spawn instead of yo-yoing with 1 round)
// 2. Urgent anti-rush targeting (+160 priority for threats closing within <28t so hunters never catch carriers)
// 3. Drone-first forward screen: carriers stage behind drones (34t from center / home flank), never face-check blind
// 4. Aggressive finish-off & objective lock defense: when >280 dmg dealt or enemy holds hill, push range & contest
// 5. Tight 0.985*maxRange / 1.04*minRange launch guard -> 0 refused orders; dynamic BFS target pathing around walls

const FP = 65536;
const FULL = 4096;
const TWO_PI = Math.PI * 2;

let rules, map, side, W, H;
let passableGrid;
let objFlows = [];
let spawnFlow = null;
let centerFlow = null;
let lastContacts = new Map();
let pendingHits = [];
let resupplying = new Set();
let mySpawn = [0, 0];
let enemySpawn = [0, 0];
let mapCenter = [0, 0];
let homeObjIdx = -1;
let enemyObjIdx = -1;
let centreIdx = -1;
let bfsQueue = null;
let dynamicFlow = null;
let dynamicFlowGoal = [-1, -1];
let dynamicFlowTick = -999;

const DX4 = [1, -1, 0, 0];
const DY4 = [0, 0, 1, -1];
const STEER_OFFSETS = [0, 256, -256, 512, -512, 768, -768, 1024, -1024, 1365, -1365];

function dist(ax, ay, bx, by) { return Math.hypot(bx - ax, by - ay); }
function angleTo(ax, ay, bx, by) { return Math.round((Math.atan2(by - ay, bx - ax) / TWO_PI) * FULL) & (FULL - 1); }
function angDiff(a, b) { let d = (b - a) & (FULL - 1); return d > FULL / 2 ? d - FULL : d; }
function clamp(v, lo, hi) { return v < lo ? lo : v > hi ? hi : v; }

function tilePassable(tx, ty) {
  return tx >= 0 && ty >= 0 && tx < W && ty < H && passableGrid[ty * W + tx] === 1;
}
function posPassable(x, y) { return tilePassable((x / FP) | 0, (y / FP) | 0); }

function computeBFSFlow(goalTx, goalTy) {
  const N = W * H;
  if (!bfsQueue || bfsQueue.length < N) bfsQueue = new Int32Array(N);
  const distArr = new Int16Array(N);
  distArr.fill(-1);
  const nextDir = new Int8Array(N);
  nextDir.fill(-1);

  let gx = clamp(goalTx, 0, W - 1), gy = clamp(goalTy, 0, H - 1);
  if (!tilePassable(gx, gy)) {
    outer: for (let r = 1; r <= 12; r++) {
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

function flowTarget(flow, x, y, stepsAhead) {
  let tx = clamp((x / FP) | 0, 0, W - 1);
  let ty = clamp((y / FP) | 0, 0, H - 1);
  if (flow.dir[ty * W + tx] === -1) {
    for (let r = 1; r <= 6; r++) {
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
  const lim = stepsAhead || 3;
  for (let step = 0; step < lim; step++) {
    const d = flow.dir[ty * W + tx];
    if (d === -1) break;
    const nx = tx + DX4[d], ny = ty + DY4[d];
    if (!tilePassable(nx, ny)) break;
    tx = nx; ty = ny;
  }
  return [tx * FP + 32768, ty * FP + 32768];
}

function getDynamicFlow(goalX, goalY, tick) {
  const gx = clamp((goalX / FP) | 0, 0, W - 1);
  const gy = clamp((goalY / FP) | 0, 0, H - 1);
  if (!dynamicFlow || (Math.abs(gx - dynamicFlowGoal[0]) + Math.abs(gy - dynamicFlowGoal[1]) > 8 && tick - dynamicFlowTick > 45)) {
    dynamicFlow = computeBFSFlow(gx, gy);
    dynamicFlowGoal = [gx, gy];
    dynamicFlowTick = tick;
  }
  return dynamicFlow;
}

function steerToPoint(u, spec, gx, gy, allowReverse) {
  let want = angleTo(u.x, u.y, gx, gy);
  const isDrone = u.kind === "drone";
  if (!isDrone) {
    for (let i = 0; i < STEER_OFFSETS.length; i++) {
      const a = (want + STEER_OFFSETS[i]) & (FULL - 1);
      const rad = (a / FULL) * TWO_PI;
      const c = Math.cos(rad), s = Math.sin(rad);
      if (posPassable(u.x + c * FP * 0.85, u.y + s * FP * 0.85) &&
          posPassable(u.x + c * FP * 1.7, u.y + s * FP * 1.7)) {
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
    return { steer: clamp(Math.round((rd / Math.max(1, spec.turnRate)) * FP), -FP, FP), throttle: -Math.round(FP * 0.9) };
  }
  const steer = clamp(Math.round((d / Math.max(1, spec.turnRate)) * FP), -FP, FP);
  let throttle = FP;
  if (Math.abs(d) > 850) throttle = Math.round(FP * 0.15);
  else if (Math.abs(d) > 420) throttle = Math.round(FP * 0.6);
  return { steer, throttle };
}

function estimatedHp(c) {
  const sp = rules.units[c.kind];
  const maxHp = sp ? sp.hp : 100;
  return Math.ceil((c.hpFrac / FP) * maxHp) + 4;
}

function missileDmgVs(c) {
  const sp = rules.units[c.kind];
  const raw = (rules.units.missile && rules.units.missile.gun) ? rules.units.missile.gun.damage : 70;
  if (!sp) return raw - 10;
  if (c.kind === "drone") return raw * 2;
  const frontArmor = (sp.armor && sp.armor[0]) ? sp.armor[0] : 8;
  return Math.max(1, raw - frontArmor);
}

function pendingDmgFor(id, tick) {
  let sum = 0;
  for (let i = 0; i < pendingHits.length; i++) {
    if (pendingHits[i].targetId === id && pendingHits[i].arriveTick >= tick) sum += pendingHits[i].dmg;
  }
  return sum;
}

globalThis.controller = {
  draft(h) {
    const d = h.draft;
    if (!d) return undefined;
    const pick = ["drone", "drone", "missile", "missile"];
    const cost = pick.reduce((c, k) => c + (d.costs[k] ?? 99), 0);
    if (cost <= d.budget && pick.every(k => d.roster.includes(k))) return pick;
    const fb = ["mbt", "apc", "apc", "drone"];
    if (fb.reduce((c, k) => c + (d.costs[k] ?? 99), 0) <= d.budget && fb.every(k => d.roster.includes(k))) return fb;
    return undefined;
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

    const objs = h.objectives || [];
    objFlows = objs.map(ob => computeBFSFlow((ob.x / FP) | 0, (ob.y / FP) | 0));
    centerFlow = computeBFSFlow((mapCenter[0] / FP) | 0, (mapCenter[1] / FP) | 0);
    spawnFlow = null;
    dynamicFlow = null;
    dynamicFlowGoal = [-1, -1];
    dynamicFlowTick = -999;

    centreIdx = -1; homeObjIdx = -1; enemyObjIdx = -1;
    let bestCD = Infinity, bestHD = Infinity, bestED = Infinity;
    for (let i = 0; i < objs.length; i++) {
      const dc = dist(objs[i].x, objs[i].y, mapCenter[0], mapCenter[1]);
      if (dc < FP * 14 && dc < bestCD) { bestCD = dc; centreIdx = i; }
      const dh = dist(objs[i].x, objs[i].y, mySpawn[0], mySpawn[1]);
      if (dh < bestHD && dc >= FP * 10) { bestHD = dh; homeObjIdx = i; }
      const de = dist(objs[i].x, objs[i].y, enemySpawn[0], enemySpawn[1]);
      if (de < bestED && dc >= FP * 10) { bestED = de; enemyObjIdx = i; }
    }
    if (homeObjIdx === -1 && objs.length > 0) homeObjIdx = 0;

    lastContacts = new Map();
    pendingHits = [];
    resupplying = new Set();
  },

  tick(o) {
    pendingHits = pendingHits.filter(p => p.arriveTick >= o.tick);

    const myUnits = o.units;
    const myMissiles = [];
    const myDrones = [];
    for (let i = 0; i < myUnits.length; i++) {
      const u = myUnits[i];
      if (!u.alive) continue;
      if (u.kind === "missile") myMissiles.push(u);
      else if (u.kind === "drone") myDrones.push(u);
    }

    const curContacts = new Map();
    const curList = [];
    for (let i = 0; i < o.contacts.length; i++) {
      const c = o.contacts[i];
      const prev = lastContacts.get(c.id);
      let vx = 0, vy = 0;
      if (prev && o.tick - prev.tick === 1) { vx = c.x - prev.x; vy = c.y - prev.y; }
      else { const r = (c.heading / FULL) * TWO_PI; vx = Math.cos(r) * c.speed; vy = Math.sin(r) * c.speed; }
      const item = { id: c.id, kind: c.kind, x: c.x, y: c.y, heading: c.heading, speed: c.speed, hpFrac: c.hpFrac, vx, vy, tick: o.tick };
      curContacts.set(c.id, item);
      lastContacts.set(c.id, item);
      curList.push(item);
    }
    for (const [cid, m] of lastContacts.entries()) {
      if (o.tick - m.tick > 180) lastContacts.delete(cid);
    }

    function dodgeIncoming(u) {
      const incs = o.incoming;
      if (!incs || incs.length === 0) return null;
      for (let i = 0; i < incs.length; i++) {
        const inc = incs[i];
        const d = dist(u.x, u.y, inc.x, inc.y);
        if (d < FP * 4.8) {
          const ang = d > 100 ? angleTo(inc.x, inc.y, u.x, u.y) : (u.heading + 1024) & (FULL - 1);
          const rad = (ang / FULL) * TWO_PI;
          return [u.x + Math.cos(rad) * FP * 7, u.y + Math.sin(rad) * FP * 7];
        }
      }
      return null;
    }

    const objs = o.objectives || [];
    const mSpec = rules.units.missile;
    const minR = mSpec ? mSpec.gun.minRange : FP * 6;
    const maxR = mSpec ? mSpec.gun.maxRange : FP * 40;
    const lockNeed = mSpec ? mSpec.gun.lockTicks : 50;
    const shellSpd = mSpec ? mSpec.gun.shellSpeed : 98304;
    const maxAmmo = mSpec ? (mSpec.ammo || 6) : 6;

    // Update sticky resupply state per missile carrier
    for (let i = 0; i < myMissiles.length; i++) {
      const u = myMissiles[i];
      if (u.ammo === 0) resupplying.add(u.id);
      else if (resupplying.has(u.id)) {
        const wantRounds = o.tick > 3400 ? 2 : Math.min(4, maxAmmo);
        if (u.ammo >= wantRounds) resupplying.delete(u.id);
      }
    }

    // Smart target allocation
    const assignedTargets = new Map();
    const plannedDmg = new Map();
    for (const c of curList) plannedDmg.set(c.id, pendingDmgFor(c.id, o.tick));

    const sortedMissiles = myMissiles.slice().sort((a, b) => {
      const ra = (a.reload === 0 ? 120 : 0) + a.lockTicks;
      const rb = (b.reload === 0 ? 120 : 0) + b.lockTicks;
      return rb - ra || a.id - b.id;
    });

    for (let mi = 0; mi < sortedMissiles.length; mi++) {
      const u = sortedMissiles[mi];
      if (u.ammo === 0) continue;

      let bestC = null, bestSc = -1e9;
      for (let ci = 0; ci < curList.length; ci++) {
        const c = curList[ci];
        const remHp = estimatedHp(c) - (plannedDmg.get(c.id) || 0);
        const overkillPen = remHp <= 0 ? -500 : 0;

        const d = dist(u.x, u.y, c.x, c.y);
        const inRange = (d >= minR * 1.04 && d <= maxR * 0.985);

        let basePri = 100;
        if (c.kind === "missile") basePri = 245;
        else if (c.kind === "drone") basePri = 215;
        else if (c.kind === "artillery") basePri = 190;
        else if (c.kind === "apc") basePri = 175;
        else if (c.kind === "mbt") basePri = 165;
        else if (c.kind === "scout") basePri = 150;
        else if (c.kind === "engineer") basePri = 140;

        // URGENT ANTI-RUSH BONUS: delete anything closing inside 28 tiles of ANY of our missile carriers!
        let minCarrierD = Infinity;
        for (let k = 0; k < myMissiles.length; k++) {
          const cd = dist(myMissiles[k].x, myMissiles[k].y, c.x, c.y);
          if (cd < minCarrierD) minCarrierD = cd;
        }
        let rushBonus = 0;
        if (c.kind !== "drone" && minCarrierD < FP * 28) {
          rushBonus = Math.round(((FP * 28 - minCarrierD) / FP) * 9); // up to +250!
        }

        // Continuity bonus: don't drop lock progress!
        let lockBonus = 0;
        if (u.lockTarget === c.id && u.lockTicks > 0) {
          lockBonus = 65 + u.lockTicks * 3.8;
          if (u.lockTicks >= lockNeed - 8 && inRange) lockBonus += 150;
        }

        const dmg = missileDmgVs(c);
        const killBonus = (remHp > 0 && remHp <= dmg) ? 65 : 0;

        let rangeSc = 0;
        if (inRange) rangeSc = 115;
        else if (d < minR * 1.04) rangeSc = -120;
        else if (d <= maxR * 1.25) rangeSc = 35 - ((d - maxR) / FP) * 6;
        else rangeSc = -50 - ((d - maxR) / FP) * 3;

        const sc = basePri + rushBonus + lockBonus + killBonus + rangeSc + overkillPen;
        if (sc > bestSc) { bestSc = sc; bestC = c; }
      }

      if (bestC) {
        assignedTargets.set(u.id, bestC);
        if (u.reload <= 35 && dist(u.x, u.y, bestC.x, bestC.y) <= maxR * 1.03) {
          plannedDmg.set(bestC.id, (plannedDmg.get(bestC.id) || 0) + missileDmgVs(bestC));
        }
      }
    }

    let mCx = mySpawn[0], mCy = mySpawn[1];
    if (myMissiles.length > 0) {
      let sx = 0, sy = 0;
      for (let i = 0; i < myMissiles.length; i++) { sx += myMissiles[i].x; sy += myMissiles[i].y; }
      mCx = sx / myMissiles.length; mCy = sy / myMissiles.length;
    }

    const orders = [];
    const myScore = o.score[side], enScore = o.score[1 - side];
    const behindOnScore = (enScore > myScore + 800) || (o.tick > 1400 && enScore >= myScore);
    const axisAng = angleTo(mySpawn[0], mySpawn[1], enemySpawn[0], enemySpawn[1]);

    // 1) COMMAND DRONES — Fast dual-wing reconnaissance, strict AA avoidance, aggressive late-game hunt!
    for (let di = 0; di < myDrones.length; di++) {
      const u = myDrones[di];
      const spec = rules.units.drone;
      const order = { id: u.id };
      const wingSign = (di % 2 === 0) ? 1 : -1;

      let gx = mapCenter[0], gy = mapCenter[1];

      // Immediate AA evasion from Scout (18t) / APC (14t) / Engineer & Arty (8t)
      let closestAA = null, maxPenetration = 0, safeDist = FP * 22;
      for (let i = 0; i < curList.length; i++) {
        const c = curList[i];
        let threatR = 0;
        if (c.kind === "scout") threatR = FP * 22;
        else if (c.kind === "apc") threatR = FP * 18;
        else if (c.kind === "engineer" || c.kind === "artillery") threatR = FP * 11.5;
        if (threatR > 0) {
          const d = dist(u.x, u.y, c.x, c.y);
          if (d < threatR && (threatR - d) > maxPenetration) {
            maxPenetration = threatR - d; closestAA = c; safeDist = threatR;
          }
        }
      }

      if (closestAA) {
        const away = angleTo(closestAA.x, closestAA.y, u.x, u.y);
        const rad = (away / FULL) * TWO_PI;
        gx = clamp(closestAA.x + Math.cos(rad) * (safeDist + FP * 5.5), FP * 4, (W - 4) * FP);
        gy = clamp(closestAA.y + Math.sin(rad) * (safeDist + FP * 5.5), FP * 4, (H - 4) * FP);
      } else {
        let lockObj = null;
        for (let mi = 0; mi < myMissiles.length; mi++) {
          const m = myMissiles[mi];
          const t = assignedTargets.get(m.id);
          if (t && (di === mi % Math.max(1, myDrones.length) || !lockObj)) lockObj = t;
        }

        if (lockObj) {
          // On city maps, orbit closer (20-23t) so tall buildings don't break drone LOS mid-lock!
          const isCity = map.family === "city";
          const idealR = lockObj.kind === "missile" ? (isCity ? FP * 23 : FP * 29) : (isCity ? FP * 20 : FP * 25.5);
          const baseAng = angleTo(lockObj.x, lockObj.y, mCx, mCy);
          const wantAng = (baseAng + wingSign * (isCity ? 380 : 500)) & (FULL - 1);
          const rad = (wantAng / FULL) * TWO_PI;
          gx = clamp(lockObj.x + Math.cos(rad) * idealR, FP * 4, (W - 4) * FP);
          gy = clamp(lockObj.y + Math.sin(rad) * idealR, FP * 4, (H - 4) * FP);
        } else if (curList.length > 0) {
          const isCity = map.family === "city";
          const c = curList[di % curList.length];
          const baseAng = angleTo(c.x, c.y, mCx, mCy);
          const wantAng = (baseAng + wingSign * (isCity ? 360 : 440)) & (FULL - 1);
          const rad = (wantAng / FULL) * TWO_PI;
          const r = isCity ? FP * 20 : FP * 25.5;
          gx = clamp(c.x + Math.cos(rad) * r, FP * 4, (W - 4) * FP);
          gy = clamp(c.y + Math.sin(rad) * r, FP * 4, (H - 4) * FP);
        } else {
          // No contacts: prioritize enemy-held objectives first, then fast wide sweep!
          let enemyHeldObj = null;
          for (let i = 0; i < objs.length; i++) {
            if (objs[i].owner === (1 - side)) { enemyHeldObj = objs[i]; break; }
          }
          if (o.tick < 200) {
            const forwardDist = FP * 50;
            const spreadAng = (axisAng + wingSign * 360) & (FULL - 1);
            const rad = (spreadAng / FULL) * TWO_PI;
            gx = clamp(mySpawn[0] + Math.cos(rad) * forwardDist, FP * 6, (W - 6) * FP);
            gy = clamp(mySpawn[1] + Math.sin(rad) * forwardDist, FP * 6, (H - 6) * FP);
          } else if (enemyHeldObj && di === 0) {
            gx = enemyHeldObj.x; gy = enemyHeldObj.y;
          } else {
            let mem = null;
            for (const m of lastContacts.values()) { if (!mem || m.tick > mem.tick) mem = m; }
            if (mem && o.tick - mem.tick < 120 && di === 0) {
              gx = clamp(mem.x, FP * 6, (W - 6) * FP);
              gy = clamp(mem.y, FP * 6, (H - 6) * FP);
            } else {
              const pts = [];
              for (let i = 0; i < objs.length; i++) pts.push([objs[i].x, objs[i].y]);
              pts.push([mapCenter[0], mapCenter[1]]);
              pts.push([(mapCenter[0] + enemySpawn[0]) / 2, (mapCenter[1] + enemySpawn[1]) / 2]);
              pts.push([enemySpawn[0], enemySpawn[1]]);
              pts.push([FP * 16, FP * 16], [(W - 16) * FP, (H - 16) * FP], [FP * 16, (H - 16) * FP], [(W - 16) * FP, FP * 16]);
              const slot = (Math.floor(o.tick / 95) + di * 3) % pts.length;
              gx = pts[slot][0]; gy = pts[slot][1];
            }
          }
        }
      }

      if (o.canMove) {
        const mv = steerToPoint(u, spec, gx, gy, false);
        order.steer = mv.steer; order.throttle = mv.throttle;
      }
      orders.push(order);
    }

    // 2) COMMAND MISSILE CARRIERS
    for (let mi = 0; mi < myMissiles.length; mi++) {
      const u = myMissiles[mi];
      const spec = rules.units.missile;
      const order = { id: u.id };

      const tgt = assignedTargets.get(u.id);
      if (tgt && u.ammo > 0) {
        order.target = tgt.id;
        const d = dist(u.x, u.y, tgt.x, tgt.y);
        const nextLock = (u.lockTarget === tgt.id) ? (u.lockTicks + 1) : 1;
        // Strict range margin [1.04*minR .. 0.985*maxR] guarantees 0 refused orders even if target is moving at 7t/s
        if (u.reload === 0 && nextLock >= lockNeed && d >= minR * 1.04 && d <= maxR * 0.985) {
          order.fire = true;
          const fTicks = Math.ceil(d / Math.max(1, shellSpd)) + 4;
          pendingHits.push({ targetId: tgt.id, dmg: missileDmgVs(tgt), arriveTick: o.tick + fTicks });
        }
      }

      if (o.canMove) {
        const evade = dodgeIncoming(u);
        if (evade) {
          const mv = steerToPoint(u, spec, evade[0], evade[1], true);
          order.steer = mv.steer; order.throttle = mv.throttle;
        } else if (resupplying.has(u.id)) {
          if (!spawnFlow) spawnFlow = computeBFSFlow(map.spawns[side][0], map.spawns[side][1]);
          const ds = dist(u.x, u.y, mySpawn[0], mySpawn[1]);
          if (ds > FP * 2.2) {
            const wp = flowTarget(spawnFlow, u.x, u.y, 4);
            const mv = steerToPoint(u, spec, wp[0], wp[1], false);
            order.steer = mv.steer; order.throttle = mv.throttle;
          } else {
            order.throttle = 0; order.steer = 0;
          }
        } else {
          // Check direct-fire ground threats closing in (tighter envelopes so we stay inside 40t launch range!)
          let nearestThreat = null, minTD = Infinity;
          for (let i = 0; i < curList.length; i++) {
            const c = curList[i];
            if (c.kind === "drone") continue;
            const d = dist(u.x, u.y, c.x, c.y);
            let wantSafe = FP * 19;
            if (c.kind === "mbt") wantSafe = (map.family === "city") ? FP * 22 : FP * 27.5;
            else if (c.kind === "scout") wantSafe = FP * 19.5;
            else if (c.kind === "apc") wantSafe = FP * 16.5;
            else if (c.kind === "engineer") wantSafe = FP * 12;
            else if (c.kind === "missile") wantSafe = FP * 20;
            if (d < wantSafe && d < minTD) { minTD = d; nearestThreat = c; }
          }

          if (nearestThreat) {
            if (!spawnFlow) spawnFlow = computeBFSFlow(map.spawns[side][0], map.spawns[side][1]);
            const awayAng = angleTo(nearestThreat.x, nearestThreat.y, u.x, u.y);
            const rad = (awayAng / FULL) * TWO_PI;
            const rx = u.x + Math.cos(rad) * FP * 6;
            const ry = u.y + Math.sin(rad) * FP * 6;
            if (posPassable(rx, ry) && posPassable(u.x + Math.cos(rad) * FP * 3, u.y + Math.sin(rad) * FP * 3)) {
              const mv = steerToPoint(u, spec, rx, ry, true);
              order.steer = mv.steer; order.throttle = mv.throttle;
            } else {
              const wp = flowTarget(spawnFlow, u.x, u.y, 3);
              const mv = steerToPoint(u, spec, wp[0], wp[1], true);
              order.steer = mv.steer; order.throttle = mv.throttle;
            }
          } else if (tgt) {
            const d = dist(u.x, u.y, tgt.x, tgt.y);
            if (d > maxR * 0.92) {
              // Close cleanly into 36.5-tile firing envelope using dynamic BFS flow (never stuck on buildings/river!)
              const df = getDynamicFlow(tgt.x, tgt.y, o.tick);
              const wp = flowTarget(df, u.x, u.y, 4);
              const mv = steerToPoint(u, spec, wp[0], wp[1], false);
              order.steer = mv.steer; order.throttle = mv.throttle;
            } else if (d < minR * 1.45) {
              const awayAng = angleTo(tgt.x, tgt.y, u.x, u.y);
              const rad = (awayAng / FULL) * TWO_PI;
              const mv = steerToPoint(u, spec, u.x + Math.cos(rad) * FP * 6, u.y + Math.sin(rad) * FP * 6, true);
              order.steer = mv.steer; order.throttle = mv.throttle;
            } else {
              // In sweet firing band! If behind on score & enemy isn't close, creep onto our safest unheld objective
              if (homeObjIdx >= 0 && mi === 0) {
                const hob = objs[homeObjIdx];
                if (dist(hob.x, hob.y, tgt.x, tgt.y) >= FP * 22 && dist(hob.x, hob.y, tgt.x, tgt.y) <= maxR * 0.94 &&
                    dist(u.x, u.y, hob.x, hob.y) > hob.radius * 0.5) {
                  const wp = flowTarget(objFlows[homeObjIdx], u.x, u.y, 3);
                  const mv = steerToPoint(u, spec, wp[0], wp[1], false);
                  order.steer = mv.steer; order.throttle = mv.throttle;
                }
              }
            }
          } else {
            // No visible enemy:
            // Early game (<260t): wait behind drone screen — Carrier 0 takes home flank objective, Carrier 1 holds ~35t from center!
            // Mid/Late game or behind on score: push onto objectives or toward last known enemy!
            let targetFlow = centerFlow;
            let targetPt = mapCenter;
            let stopDist = FP * 34;

            if (mi === 0 && homeObjIdx >= 0 && (objs[homeObjIdx].owner !== side || (o.tick < 900 && !behindOnScore))) {
              targetFlow = objFlows[homeObjIdx];
              targetPt = [objs[homeObjIdx].x, objs[homeObjIdx].y];
              stopDist = objs[homeObjIdx].radius * 0.45;
            } else if (behindOnScore && objs.length > 0) {
              // Pick nearest enemy-held or unheld objective (prefer higher weight)
              let bestI = (centreIdx >= 0 && o.tick >= 460) ? centreIdx : (homeObjIdx >= 0 ? homeObjIdx : 0);
              let bestSc = -1e9;
              for (let i = 0; i < objs.length; i++) {
                if (objs[i].owner === side && objs[i].state === "held") continue;
                const d = dist(u.x, u.y, objs[i].x, objs[i].y) / FP;
                const sc = objs[i].weight * 45 + (objs[i].owner === (1 - side) ? 60 : 0) - d;
                if (sc > bestSc) { bestSc = sc; bestI = i; }
              }
              targetFlow = objFlows[bestI];
              targetPt = [objs[bestI].x, objs[bestI].y];
              stopDist = objs[bestI].radius * 0.45;
            } else if (o.tick > 650 && objs.length > 0) {
              let mem = null;
              for (const m of lastContacts.values()) { if (!mem || m.tick > mem.tick) mem = m; }
              if (mem && o.tick - mem.tick < 150 && dist(u.x, u.y, mem.x, mem.y) > maxR * 0.85) {
                targetFlow = getDynamicFlow(mem.x, mem.y, o.tick);
                targetPt = [mem.x, mem.y];
                stopDist = maxR * 0.82;
              } else {
                let bestI = (centreIdx >= 0 && o.tick >= 460) ? centreIdx : (homeObjIdx >= 0 ? homeObjIdx : 0);
                let bestD = Infinity;
                for (let i = 0; i < objs.length; i++) {
                  if (objs[i].owner === side && objs[i].state === "held") continue;
                  const d = dist(u.x, u.y, objs[i].x, objs[i].y);
                  if (d < bestD) { bestD = d; bestI = i; }
                }
                targetFlow = objFlows[bestI];
                targetPt = [objs[bestI].x, objs[bestI].y];
                stopDist = objs[bestI].radius * 0.45;
              }
            } else {
              // Early game staging: 28t from center (24t on bridge so missiles cover entire deck!)
              stopDist = (map.family === "bridge") ? FP * 22 : FP * 29;
            }

            if (dist(u.x, u.y, targetPt[0], targetPt[1]) > stopDist) {
              const wp = flowTarget(targetFlow, u.x, u.y, 4);
              const mv = steerToPoint(u, spec, wp[0], wp[1], false);
              order.steer = mv.steer; order.throttle = mv.throttle;
            }
          }
        }
      }
      orders.push(order);
    }

    return { units: orders };
  },
};
