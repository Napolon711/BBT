# Issue tracker: GitHub

> **External repository boundary (`Jiu-xiao/rmsim`, owner 2026-11-29, updated 2026-11-30):** the upstream repository itself is **read-only** — never rewrite, modify, delete or commit anything in it, and never push to it. A local clone may be pulled, used and modified, and **rmsim code may enter our repositories when it improves our simulation** (the owner, 2026-11-30; it replaces the 2026-11-29 "nothing derived enters any repository"). The one red line: **simulation content, rmsim-derived content included, is never uploaded to GitHub — what is not uploaded is not shared**; until the owner says otherwise nothing simulated is pushed to any GitHub repository, and its code, fields and assets are not published anywhere. Any requirement, design or verification step in this document that involves rmsim is bound by this boundary.

Issues and specs for this repo live as GitHub issues in `Napolon711/BBT`. Use the `gh` CLI for all operations.

## Conventions

- Create an issue with `gh issue create`.
- Read an issue with `gh issue view <number>`.
- List issues with `gh issue list`.
- Comment with `gh issue comment <number>`.
- Apply or remove labels with `gh issue edit`.
- Close an issue with `gh issue close`.

## Pull requests as a triage surface

PRs as a request surface: no.

When a skill says “publish to the issue tracker”, create a GitHub issue.
