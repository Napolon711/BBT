## External repository boundary (`Jiu-xiao/rmsim`)

`Jiu-xiao/rmsim` is **read-only** upstream (owner instruction 2026-11-29, updated 2026-11-30): never rewrite, modify, delete or commit anything in that repository, and never push to it. A local clone may be pulled, used and modified, and **rmsim code may enter our repositories when it improves our simulation** (the owner, 2026-11-30; it replaces the earlier "nothing derived enters any repository"). The one red line: **simulation content, rmsim-derived content included, is never uploaded to GitHub — what is not uploaded is not shared**; until the owner says otherwise nothing simulated is pushed to any GitHub repository.

## Agent skills

### Issue tracker

Issues and specs live in GitHub Issues and are managed with the `gh` CLI. See `docs/agents/issue-tracker.md`.

### Triage labels

Use the canonical labels `needs-triage`, `needs-info`, `ready-for-agent`, `ready-for-human`, and `wontfix`. See `docs/agents/triage-labels.md`.

### Domain docs

This is a single-context repo using root `GLOSSARY.md` and `docs/adr/`. See `docs/agents/domain.md`.

### Project references

- Build and test: see `README.md` → 构建与验证.
- Decision logic: see `docs/decision-logic.md`, the master design document; four adapted 27BT-UC baseline docs (wire protocol/A, coordinates, B navigation executor, D-side calling boundaries) defer to it.
- Executor, bridge, interface, navigation and safety designs are awaiting redesign. Existing implementation and historical Git documents are not approved design requirements; use the user's current instructions.
