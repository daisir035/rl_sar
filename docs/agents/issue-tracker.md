# Issue tracker: GitHub

Issues and specs for this repo live as GitHub issues on **`daisir035/rl_sar`**. Use the `gh` CLI for all operations.

## This repo is a fork: always pass `--repo`

`origin` is `daisir035/rl_sar` (ours), a fork of `fan-ziqi/rl_sar` (not ours). `gh` can resolve to the fork's parent, so **every** `gh issue` / `gh pr` command must carry `--repo daisir035/rl_sar`, and every `gh api` path must use `repos/daisir035/rl_sar/...`. Never file, comment, or label anything on `fan-ziqi/rl_sar`.

The local `gh` is **2.4.0**: it has no `gh label`, no `--parent` / `--blocked-by` / `--add-sub-issue` / `--add-blocked-by` flags, and no `blockedBy` JSON field. Use the `gh api` forms below.

## Conventions

- **Create an issue**: `gh issue create --repo daisir035/rl_sar --title "..." --body "..."`. Use a heredoc for multi-line bodies.
- **Read an issue**: `gh issue view <number> --repo daisir035/rl_sar --json number,title,body,labels,comments`.
- **List issues**: `gh issue list --repo daisir035/rl_sar --state open --json number,title,body,labels,comments --jq '[.[] | {number, title, body, labels: [.labels[].name], comments: [.comments[].body]}]'` with appropriate `--label` and `--state` filters.
- **Database id of an issue** (needed for sub-issues and dependencies): `gh api repos/daisir035/rl_sar/issues/<n> --jq .id` (not the `#number` or `node_id`).
- **Make an issue a sub-issue of a parent**: `gh api --method POST repos/daisir035/rl_sar/issues/<parent>/sub_issues -F sub_issue_id=<child-db-id>`. If that fails, put `Part of #<parent>` at the top of the child body.
- **Blocking**: GitHub's native issue dependencies: `gh api --method POST repos/daisir035/rl_sar/issues/<child>/dependencies/blocked_by -F issue_id=<blocker-db-id>`. If that fails, fall back to a `Blocked by: #<n>, #<n>` line at the top of the child body. A ticket is unblocked when every blocker is closed.
- **Count open blockers**: `gh api repos/daisir035/rl_sar/issues/<n> --jq .issue_dependencies_summary.blocked_by` (open blockers only; 0 means startable).
- **Comment on an issue**: `gh issue comment <number> --repo daisir035/rl_sar --body "..."`
- **Apply / remove labels**: `gh issue edit <number> --repo daisir035/rl_sar --add-label "..."` / `--remove-label "..."`
- **Create a label**: `gh api --method POST repos/daisir035/rl_sar/labels -f name="..." -f color="ededed"`.
- **Close**: post the explanation with `gh issue comment <number> --repo daisir035/rl_sar --body "..."`, then `gh issue close <number> --repo daisir035/rl_sar`.

## Pull requests as a triage surface

**PRs as a request surface: no.** _(Set to `yes` if this repo treats external PRs as feature requests; `/triage` reads this flag.)_

When set to `yes`, PRs run through the same labels and states as issues, using the `gh pr` equivalents (always with `--repo daisir035/rl_sar`):

- **Read a PR**: `gh pr view <number> --repo daisir035/rl_sar`, then `--comments`, and `gh pr diff <number> --repo daisir035/rl_sar` for the diff.
- **List external PRs for triage**: `gh api --paginate 'repos/daisir035/rl_sar/pulls?state=open' --jq '.[] | select(.author_association | IN("OWNER","MEMBER","COLLABORATOR") | not) | {number, title, author: .user.login, author_association, labels: [.labels[].name]}'`.
- **Comment / label / close**: `gh pr comment`, `gh pr edit --add-label`/`--remove-label`, `gh pr close`.

GitHub shares one number space across issues and PRs, so a bare `#42` may be either: resolve with `gh pr view 42 --repo daisir035/rl_sar` and fall back to `gh issue view 42 --repo daisir035/rl_sar`.

## When a skill says "publish to the issue tracker"

Create a GitHub issue on `daisir035/rl_sar`.

## When a skill says "fetch the relevant ticket"

Read it as in **Read an issue** above.

## Wayfinding operations

Used by `/wayfinder`. The **map** is a single issue with **child** issues as tickets.

- **Map**: a single issue labelled `wayfinder:map`, holding the Notes / Decisions-so-far / Fog body. `gh issue create --repo daisir035/rl_sar --label wayfinder:map` (create the label first if missing; see **Create a label**).
- **Child ticket**: an issue linked to the map as a GitHub sub-issue (see **Make an issue a sub-issue of a parent**). Where sub-issues aren't available, add the child to a task list in the map body and put `Part of #<map>` at the top of the child body. Labels: `wayfinder:<type>` (`research`/`prototype`/`grilling`/`task`). Once claimed, the ticket is assigned to the driving dev.
- **Blocking**: see **Blocking** under Conventions.
- **Frontier query**: list the map's open children (`gh issue list --repo daisir035/rl_sar --state open`, scoped to the map's sub-issues / task list), drop any with an open blocker (see **Count open blockers**, or an open issue in the `Blocked by` line) or an assignee; first in map order wins.
- **Claim**: `gh issue edit <n> --repo daisir035/rl_sar --add-assignee @me`, the session's first write.
- **Resolve**: `gh issue comment <n> --repo daisir035/rl_sar --body "<answer>"`, then `gh issue close <n> --repo daisir035/rl_sar`, then append a context pointer (gist + link) to the map's Decisions-so-far.
