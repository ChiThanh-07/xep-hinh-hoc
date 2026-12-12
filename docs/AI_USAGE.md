# AI tool usage

| Date | Tool | Scope | Purpose |
|---|---|---|---|
| 2026-12-08 | Claude Code (Claude Opus 5.5) | planning + scaffold | project setup |
| 2026-12-08 | Claude Code (Claude Opus 5.5, subagents) | solver C++ (geom, collide, validate, place, opt), Python tooling, docs | implementation under human-approved plan; outputs reviewed and benchmarked |
| 2026-12-12 | Claude Code (Claude Opus 5.5, subagents) | test bench UI (tools/ui/, docs/UI.md) | design and spec by the team with Claude; server and page written by subagents, reviewed and run on real data |
| 2026-12-12 | Claude Code (Claude Opus 5.5, subagent) | improvement study (docs/ALGO.md §14, research/imp_*.py, default-off prototype knobs in solver/src/opt, main.cpp, place/portfolio.cpp) | benchmarks and analysis to rank candidate improvements; decisions left to the team |
