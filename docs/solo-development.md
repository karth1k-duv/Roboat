# Solo development with Codex

Use the Windows Roboat checkout for coding, simulation, and review. [AGENTS.md](../AGENTS.md) holds the repository instructions. [CLAUDE.md](../CLAUDE.md) imports the same instructions for Claude Code compatibility. Both entry points lead to the [software plan](software-plan.md) for acceptance criteria and the [development handoff](development-handoff.md) for current decisions, evidence, and open checks. A fresh session can recover that context from Git while each client retains its own chat history.

## Route work by complexity

You set the objective, constraints, and final engineering decisions. The primary Codex session coordinates the task and integrates verified work. The [repo config](../.codex/config.toml) caps spawned agents at three and uses medium reasoning by default. [Workers](../.codex/agents/roboat-worker.toml) handle scoped implementation and testing. The [reviewer](../.codex/agents/roboat-reviewer.toml) uses high reasoning and reports findings without editing.

| Mode | Use it when | Run it |
| --- | --- | --- |
| Single agent | Routine fixes, docs, tests, or sequential work | Use low reasoning for simple fixes or medium for defined implementation. |
| Coordinator and workers | A change splits into independently testable assignments | Use high reasoning in the primary session for planning. Delegate up to three independent assignments to `roboat_worker`. |
| Implementer and reviewer | A complex change affects controls, interfaces, scoring, or other critical behavior | Use `roboat_reviewer` on the exact commit and include human review for critical controls. |
| Independent designs | A consequential architecture choice needs competing approaches | Use extra-high reasoning when available. Give two agents the same requirements and acceptance criteria, collect both proposals independently, then compare against tests or benchmarks. |

Start with roughly 70% of AI use for implementation and debugging, 20% for architecture and planning, and 10% for independent review. These are targets. Cap the review loop at two rounds and surface a recurring blocker instead of retrying automatically.

For a parallel job, start a new Codex session in the Roboat repo. For example:

> Coordinate this change using the Roboat workflow. Read the software plan and handoff, define acceptance criteria, and split independently testable work. Use `roboat_worker` for separate implementation assignments and `roboat_reviewer` for consequential changes. Integrate and verify the result.

Give each worker the base SHA, assigned files and worktree path, dependencies, acceptance criteria, and relevant tests. Use separate Git worktrees from the same base for simultaneous edits. Codex desktop can start Worktree chats, or the coordinator can create each worktree with `git worktree add -b codex/TASK PATH BASE_SHA`. Tell each worker to use its assigned path and check it before editing. If isolation is unavailable, run editing assignments in sequence. The coordinator checks worker diffs, resolves overlap, and updates the shared handoff. Workers return evidence to the coordinator and leave integration to the primary session.

## Verify and publish

1. Start with a single change and its acceptance criteria. Keep one editing session per checkout.
2. Inspect the diff and run the offline test suite. For firmware changes, also run `arduino-cli compile --fqbn arduino:avr:uno BoatController`. Record the acceptance criteria, test results, and any pending hardware checks in the commit or pull request.

   ```powershell
   git diff --check
   python -m unittest discover -s tests -v
   ```

3. Commit the verified change. When independent review is warranted, use `git rev-parse HEAD` to capture its SHA. Give the reviewer that SHA and the acceptance criteria. Ask for findings with file and line references, and keep fixes in the implementation session. If the reviewer cannot run Git, provide the output of `git show $reviewCommit` and the handoff directly in the review prompt.

   ```powershell
   $reviewCommit = 'PASTE_COMMIT_SHA'
   codex review --commit $reviewCommit
   ```

4. Check the review findings against the code. Fix confirmed issues and rerun the relevant checks. Update the handoff when a decision, result, or blocker affects the next task, and include the tested commit or run ID when available. Commit the verified fixes and handoff updates before pushing to GitHub.

## Jetson AGX Orin

Keep coding sessions and their account credentials on the internet-connected laptop. Use [offline simulation and replay](offline-simulation.md) for local verification. For hardware validation, use SSH over Roboat-Pilot for native ARM64 checks and follow the [Jetson inventory checklist](development-handoff.md#pending-checks) before measuring inference performance. Use the [documented deploy path](../README.md#deploy-to-the-jetson) for pilot service updates. The onboard software runs without a coding agent or internet access.
