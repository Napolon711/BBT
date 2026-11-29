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
