# Domain Docs

> **External repository boundary (`Jiu-xiao/rmsim`, owner 2026-11-29, updated 2026-11-30):** the upstream repository itself is **read-only** — never rewrite, modify, delete or commit anything in it, and never push to it. A local clone may be pulled, used and modified, and **rmsim code may enter our repositories when it improves our simulation** (the owner, 2026-11-30; it replaces the 2026-11-29 "nothing derived enters any repository"). The one red line: **simulation content, rmsim-derived content included, is never uploaded to GitHub — what is not uploaded is not shared**; until the owner says otherwise nothing simulated is pushed to any GitHub repository, and its code, fields and assets are not published anywhere. Any requirement, design or verification step in this document that involves rmsim is bound by this boundary.

How the engineering skills should consume this repo's domain documentation.

## Before exploring, read these

- `GLOSSARY.md` at the repo root.
- `docs/adr/` for ADRs that touch the area being explored.

If these files do not exist, proceed silently. The domain-modeling skill creates them lazily when terms or decisions are resolved.

## File structure

This is a single-context repo:

```
/
├── GLOSSARY.md
├── docs/adr/
└── src/
```

## Use the glossary's vocabulary

When naming a domain concept in an issue title, refactor proposal, or test name, use the term defined in `GLOSSARY.md`. If the concept is not defined, note the gap for domain modeling.

## Flag ADR conflicts

If an output contradicts an existing ADR, surface the conflict explicitly rather than silently overriding it.
