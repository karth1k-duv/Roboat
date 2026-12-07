---
description: Record this session's state and the exact next step in PROGRESS.md before stopping
---

Hand off Roboat work so the next session can start from `/pickup` without asking anything again.

1. Check the working tree with `git status --short`. Note what is committed, pushed, uncommitted or deliberately left out.
2. Rewrite the top of `PROGRESS.md`:
   - **State:** what is on `main`, what the Jetson runs, and the phase table, changed only where this session changed it.
   - **Blockers:** current ones only.
   - **Next step:** one concrete action with the files, commands and the check that shows it is done. Write it so a fresh session can start on it immediately.
3. Add a log entry at the top of `## Log`, headed `### YYYY-MM-DD · topic`: what changed and why, the commands run with their results (test counts, run IDs, commits), and what is still unverified. Keep it to about six lines.
4. Keep PROGRESS.md under about 80 lines. Move the oldest log entries into `docs/development-handoff.md` under its dated entries.
5. When deploy state, a decision, rollback or a pending boat check changed, update the matching section of `HANDOFF_STATUS.md` as well, citing the commit or run ID.
6. Save anything a future session would otherwise have to ask the owner (a decision, a preference, a hardware fact) to project memory.
7. Commit the PROGRESS.md and HANDOFF_STATUS.md changes on their own with a short message. Push only if this session's work is already being pushed.
8. Reply with the next step in one or two lines.

$ARGUMENTS
