# NASA HUNCH Cargo Rover Directives
- Tech Stack: Python 3.10+ (ROS2/Pytest) & Microcontroller C++ (PlatformIO).
- Verification: Always run unit tests with `pytest` before marking Python tasks complete.
- Architecture: 6WD tracked skid-steer; track separation = 0.42 m; REP-105 coordinate frame.
- Protocol: Frame header `0xAA 0x55`, CRC16 checksum required on all packets.
- Fail-Safe: 250ms watchdog timer (kill PWM if heartbeat packet drops).

# Simulator in this repo (AEGIS-V1, JavaScript)
The directives above are for the physical prototype's firmware (Python / ROS2 / PlatformIO), which is not in this repo.
This repo is the browser simulator of the full-scale rover:
- Stack: JavaScript ES modules, Vite, Three.js (render), Rapier (physics). No Python here.
- Vehicle: AEGIS-V1, 6-wheel rocker-bogie skid steer at 1:1 (the prototype is 1:8.16; K = 8.16 in `config.js`, 12.192 m x 3.0 m module = 1.494 x 0.368 m print). Decisions: 150 kWh battery, 4 driven outer wheels, 5000 kg rover. Constants: `src/sim/config.js`.
- Verification: `npm run test:quick` before marking sim work complete; long runs with `npm run test:long`.
- Record every behaviour change in `CHANGES.md`; values without a source are tagged `[ASSUMED]` in `config.js`.

# Session start / end
At session start read `STATUS.md` (short). At the end of a session, update its Current state and Open issues.

# Docs (read on demand, only when relevant)
One-line summary of every doc: `docs/INDEX.md`. Never read `CHANGES.md` whole (~130 KB): append, or use `tail`/`grep`.
`docs/`: AI_COPILOT(_PLAN), FAULT_PROCEDURES, POWER_BUDGET, PROTOTYPE_POWER_BUDGET, THERMAL_BRAIN, SURVIVABILITY, SPACE_SURVIVAL_PARTS, GRAPHICS_PHYSICS_RESEARCH, LUNAR_CARGO_RESEARCH, REQUIREMENTS, agent-prompts/.

## graphify

This project has a knowledge graph at graphify-out/ with god nodes, community structure, and cross-file relationships.

Rules:
- ALWAYS use the graphify graph first, for every codebase question, in every session and every subagent. Never start with grep, glob, find or reading source files. If graphify-out/graph.json is missing, run `graphify update .` to build it before exploring. The hosted graph (Graphify MCP tools: query_graph, graphify_find, graphify_callers, graphify_impact) may be used when the local graph is stale or unavailable.
- When graphify-out/graph.json exists, run `graphify query "<question>"` before your first grep, search or source-file read for a codebase question, and put this rule in every subagent prompt that explores code. Read raw files only for lines the graph or an earlier read already located. Use `graphify path "<A>" "<B>"` for relationships and `graphify explain "<concept>"` for focused concepts. When the answer is under a Markdown heading, `graphify section "<heading>"` prints that section's text, so the .md need not be opened. These return a scoped subgraph, usually much smaller than GRAPH_REPORT.md or raw grep output.
- If graphify-out/wiki/index.md exists, use it for broad navigation instead of raw source browsing.
- Read graphify-out/GRAPH_REPORT.md only for broad architecture review or when query/path/explain do not surface enough context.
- After modifying code, run `graphify update .` to keep the graph current (AST-only, no API cost).
- A committed graphify-out/graph.json is rewritten whole on every build, so a large diff to it in a pull request is expected. Do not flag it as churn or suggest skipping the graph rebuild or its hooks.

# Git: commit and push after every update
- Remote: `origin` = https://github.com/hunch62212-blip/HUNCH.git (account `hunch62212-blip`, NOT the `gh` CLI login `harshannh62212-glitch`).
- After each completed update (code, docs, config), once `npm run test:quick` passes for sim work: stage only the files you changed (never `git add -A`; the working tree has unrelated deletions), commit with a clear message, and push the current branch to `origin`.
- Auth: the keychain credential belongs to the wrong account. Push with the token from `~/.claude/secrets/github.env`, loaded at use time and never printed or stored:
  `set -a; . ~/.claude/secrets/github.env; set +a; git -c http.extraheader="Authorization: Basic $(printf 'x-access-token:%s' "$GITHUB_TOKEN" | base64)" push origin HEAD`
- Never force-push, and never push to `main` directly; use a feature branch.
