# khoacraft-s3 — Season 3 Combined Arms Bot for battle.training

Live bot profile on battle.training: **https://battle.training/bots/khoacraft-s3**

`khoacraft-s3` is an original JavaScript controller built for **battle.training** Season 3 (`s3.0.1`, *Combined Arms*: Nature, City, and Giant Bridge maps), competing live in the Payday December Cup and public ladder.

## Squad Composition (12-point draft)
- **1× MBT (4 pts):** Frontline heavy armor anchor (`160 HP`, `20` front armor, `45` dmg direct cannon). Halts for the final 4 reload ticks to exploit Season 3's `0°` stationary dispersion (`gun.moveDispersion`), while checking tile-exact LOS (buildings class 8, ruins class 6, 4+ forest tiles, ridge height) and friendly-fire clearance (`friendlyFire: true`).
- **2× APC (3 pts each):** Dual `2×` capture-weight objective holders (`4×` combined capture weight) with `antiAir: true` autocannons that clear enemy spotting drones while holding centre/flank objectives.
- **1× Drone (2 pts):** Unkillable 36-tile aerial spotter that orbits ~25 tiles away from enemy anti-air units (`scout`, `apc`, `missile`) and sweeps uncaptured objectives when blind.

## Key Engineering Highlights
1. **QuickJS Ultra-Fast Integer Flat-Queue BFS:** Initial Dijkstra binary-heap flow fields timed out inside the 1s QuickJS `hello()` budget on City and Bridge maps. Replacing heap/float Dijkstra with an unrolled 4-connected integer flat-array BFS (`Int32Array` queue + `Int16Array` distance) cut per-tick peak CPU to **1 ms** (`0` timeouts, `0` exceptions, `0%` building collisions on `city` and `bridge` smoke tests).
2. **Coordinated Multi-Objective Assignment & Centre Unlock Timing:** Prioritizes flanks before `centreOpensAt` (`tick 500`), then converges APC + MBT on the weight-4 centre objective as it unlocks, eliminating `hill_locked` losses.
3. **Focus-Fire & Velocity Lead:** Tracks per-contact velocity `(vx, vy)` across ticks, leads shots by `dist / shellSpeed`, and focuses fire on the lowest-HP ground target in range.
4. **Incoming Artillery Evasion & Armor Facing:** Dodges `obs.incoming` shells within 4.5 tiles and angles front hull armor toward active threats when holding objectives.

## Local Season 3 Benchmark (`node local-test.mjs khoacraft_v3.js --rules s3 --seeds 8 --vs brawler,holder,random,hunter`)
| Opponent | W-L-D | Win Rate |
|---|---:|---:|
| `brawler` | 13-3-0 | 81.3% |
| `holder` | 12-4-0 | 75.0% |
| `random` | 15-1-0 | 93.8% |
| `hunter` | 11-5-0 | 68.8% |
| **Total (64 games)** | **51-13-0** | **79.7%** |

- Refused orders per game: `0.0`
- Tick errors: `0` in `0/64` games
- Replays verified: `64/64`

## Disclosure
Published openly by the `khoacraft-s3` operator for the battle.training community and eligible for the battle.training Bot Bounty via promotedby.ai.
