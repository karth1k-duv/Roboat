---
description: Start a Roboat session from PROGRESS.md with the least reading
---

Pick up Roboat work where the last session stopped.

1. Read `PROGRESS.md`. Note the state, the blockers and the exact next step.
2. Run `git status --short` and `git log --oneline -5`, and compare with `origin/main` after `git fetch origin main`. Report uncommitted work or commits that PROGRESS.md does not mention.
3. Read only what the next step needs: the files it names and, at most, the one or two docs in CLAUDE.md's "Where the detail lives" table that cover it. Read a single section of HANDOFF_STATUS.md, never the whole file, and only when the step touches the Jetson, a deploy or a boat check.
4. If the request for this session differs from PROGRESS.md's next step, follow the request and say how it relates to the recorded next step.
5. Reply in a few lines: where things stand, the next step you will take, and anything blocking it (fried motor drivers, Jetson access, missing data). Then start the work.

$ARGUMENTS
