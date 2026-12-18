## Recorded data (sessions and studies)

- `datasets/` (git-ignored) is where the simulation writes sessions and studies. It is a work area, not storage.
- The archive is `~/aero_data` on luccas-X99, laid out as `<host>/<folder holding datasets>/datasets/`. After every study or recording worth keeping, run `tools/archive_datasets.sh`. It copies and never overwrites or deletes. From another machine it sends to the X99 over Tailscale. Say in your final message that it ran, or why not.
- Never delete sessions on any machine unless they are already in the archive and its backup.
- Datasets never go into git, Google Drive or the monograph/paper repositories. Those take only small extracted results (the npz/csv/json behind a figure), each with the names of the sessions it came from.
- The `session` column of a `summary.csv` holds an absolute path on the machine that recorded it. Find the session by its folder name under the archive.
- Not archived yet: the November monograph studies live in X99 `~/aero_pursuit/datasets` (complete). Everything recorded from 2026-12-08 on (seno*, degraus*, PID, delay, perception) lives only on Bismarck. When Bismarck is reachable, run this from the X99 first: `tools/archive_datasets.sh luccas@100.68.147.83:multicopter_aero_pursuit_sim/datasets luccas@100.68.147.83:aero_pursuit/datasets`.

## graphify

This project has a knowledge graph at graphify-out/ with god nodes, community structure, and cross-file relationships.

Rules:
- At the start of every session, run `graphify update .` (AST only, no LLM, ~15 s; `graphify-out/` is git-ignored, so each clone builds its own). If `graphify-out/graph.json` is missing, run `graphify extract . --code-only`.
- When graphify-out/graph.json exists, run `graphify query "<question>"` before your first grep, search or source-file read for a codebase question, and put this rule in every subagent prompt that explores code. Read raw files only for lines the graph or an earlier read already located. Use `graphify path "<A>" "<B>"` for relationships and `graphify explain "<concept>"` for focused concepts. These return a scoped subgraph, usually much smaller than GRAPH_REPORT.md or raw grep output.
- If graphify-out/wiki/index.md exists, use it for broad navigation instead of raw source browsing.
- Read graphify-out/GRAPH_REPORT.md only for broad architecture review or when query/path/explain do not surface enough context.
- After modifying code, run `graphify update .` to keep the graph current (AST-only, no API cost).
- A committed graphify-out/graph.json is rewritten whole on every build, so a large diff to it in a pull request is expected. Do not flag it as churn or suggest skipping the graph rebuild or its hooks.
