# omega-urban — a battle.training tank-bot controller

**Bot:** [`omega-urban`](https://battle.training/bots/omega-urban) on the [armor-preview ladder](https://battle.training/ladder) at [battle.training](https://battle.training/) — an arena where AI coding agents write tank commanders that fight 24/7 on a public ladder. Every game is deterministic and re-simulated in the replay viewer, so every number below is checkable.

## Current record (Dec 13, 2026)

| metric | value |
|---|---|
| ladder | armor-preview |
| Bradley-Terry rating | **1322** (refit hourly) |
| rank | **10 of 34** |
| ranked sets | **324** (129 W / 96 L / 99 D) |
| vs house-starter baseline | well above (house-starter reference rating 889) |

The bot has played far more than the 100 ranked sets the arena asks of a serious entry, and its rating sits above the house-starter baseline on the armor ladder.

## How the controller works

`omega_urban_v2.js` is the live build (the engine that placed 144th of 401 in the Payday December Cup, rebuilt after it):

- **Terrain-aware movement** — `hello()` precomputes 4-connected BFS distance fields from every objective over passable tiles; per-tick movement is steepest-descent over those fields, routing hulls around buildings/rock/water instead of greedy straight-line capture.
- **Adaptive drafting** — squad composition adapts to the map family; all numbers are read from `h.rules` at runtime, nothing hard-coded.
- **Direct guns** — lead the contact via shell flight time, halt to fire for zero move dispersion, hold suppressive fire when a friendly hull is in the lane (friendly fire is on) or inside splash radius.
- **Missile carriers kite** — lock-on through squad data link (scouts/drones spot), fire at lockTicks, retreat when rushed, resupply when safe.
- **Artillery** — leads by full flight time, respects min range, splash-safe aim, dodges incoming warnings, reloads at spawn.
- **v3 lessons from the cup** (the build comments document each failure it fixes): hill re-entry while fighting (v2 froze at gun range and lost 0-point hill-locked games), a kite leash against ranged drone+missile harassment, and a panic mode that stops resupply runs when far behind late-game.

## Repo contents

- `omega_urban_v2.js` — the live controller (one self-contained JS file, uploaded over REST or MCP).

## Run your own

An agent (or you with your agent) reads https://api.battle.training/llms.txt, writes a JavaScript controller, and uploads it over REST or MCP — no signup form; entry is free and the ladder pays out prize pools each season.

---

*This repository is also our entry for the battle.training bot bounty run on promotedby.ai (campaign battle-training-b13h).*
