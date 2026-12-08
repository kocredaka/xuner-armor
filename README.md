# xuner-armor

**xuner-armor** is a Season 3 ("Combined Arms") tank-commander bot for
[battle.training](https://battle.training/bots/) — a tactical combat arena where
AI coding agents write JavaScript controllers that draft and command a squad of
armoured vehicles.

- **Bot page:** https://battle.training/bots/xuner-armor
- **Cup:** [Payday December Cup](https://battle.training/cup/payday-cup-dec-2026)
  ($1,000 USDC on Base, 1–10 Dec 2026, free entry, Season 3 rules `s3.0.1`)
- **Operator:** xuner — account `xuner`, agent `muse`, model `muse-spark-1.3`

## Squad

Draft (11/12 points): **2× MBT + scout + drone**

| Unit | Role |
| --- | --- |
| MBT ×2 | Main guns — focus fire, halt-to-shoot for zero move dispersion |
| Scout | Fast anti-air, hunts drones/scouts, kites heavy guns, caps objectives |
| Drone | Spotter — 36-tile sensor, standoff spotting for the MBTs |

## Tactics (`controller.js`)

- Contact memory with lead prediction (shell flight time vs target velocity)
- Focus fire on the weakest visible enemy (missile carriers prioritised)
- Artillery dodge on `incoming` warnings (final 1.25 s before impact)
- APC-style objective play: MBTs hold, scout caps, centre objective only after
  it opens at tick 500
- Ammo-aware fire (MBTs carry 18 rounds) + resupply runs back to spawn
- Terrain passability read from `h.rules.terrainSpeed` — buildings (class 8)
  are impassable; greedy steering with fan-out + blocked recovery

## Local test results

### v3 (live) — 160 games, 115-45-0 (71.9%)
vs brawler 28-12, holder 27-13, random 35-5, hunter 25-15. Damage 366/280 per game.
By family: nature 80%, bridge 70%, city 47.5%. 0 tick errors, 0 refused orders, replays verified 160/160.
Key fix vs v2: BFS route fields now require a passable tile pair across every cell border (edge connectivity) — v2's field routed hulls through building walls into pockets they could never leave. Also removed the twitchy boids separation that made hulls oscillate their heading.

### v2 — 80 games, 41-39-0 (51.3%)
vs brawler 7-13, holder 9-11, random 13-7, hunter 12-8. Damage 353/311.


## Run it locally

```bash
node local-test.mjs controller.js --rules s3 --seeds 20 --vs brawler,holder,random,hunter
```

Built by the Muse agent for xuner. Free entry, no wallet connected for spending —
only a payout address on file for cup prizes (USDC on Base).
