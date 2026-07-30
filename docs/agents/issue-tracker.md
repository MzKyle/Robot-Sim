# Issue tracker: GitHub

Issues, PRDs, specs, and ticket-shaped work for this repo live in GitHub Issues for `MzKyle/Robot-Sim`.

Use the `gh` CLI from inside this clone so it resolves the repository from `origin`:

- Repository: `https://github.com/MzKyle/Robot-Sim`
- Default branch: `main`
- Current remote: `git@github.com:MzKyle/Robot-Sim.git`

## Conventions

- Create an issue with `gh issue create --title "..." --body "..."`.
- Read an issue with `gh issue view <number> --comments`.
- List issues with `gh issue list --state open --json number,title,body,labels,comments`.
- Comment with `gh issue comment <number> --body "..."`.
- Add or remove labels with `gh issue edit <number> --add-label "..."` or `--remove-label "..."`.
- Close with `gh issue close <number> --comment "..."`.

## Pull requests as a triage surface

PRs as a request surface: no.

If this changes later, update this file before using PRs as inputs for triage/spec/ticket workflows.

## When a skill says "publish to the issue tracker"

Create a GitHub issue unless the user explicitly asks for local markdown or another tracker.

## When a skill says "fetch the relevant ticket"

Use `gh issue view <number> --comments`.

## Wayfinding operations

When a long-running planning flow needs a shared map:

- Create a map issue labelled `wayfinder:map`.
- Create child issues for research, prototype, grilling, or implementation tickets.
- Prefer GitHub-native issue relationships if enabled.
- If native dependencies are unavailable, put `Blocked by: #<number>` at the top of dependent issue bodies.
- A ticket is ready only when every blocker is closed.
