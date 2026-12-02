# Roboat development workflow

Use a local Roboat checkout for coding, simulation, and review. Codex reads [AGENTS.md](../AGENTS.md), and Claude Code reads it through the import in [CLAUDE.md](../CLAUDE.md). Both entry points lead to the [software plan](software-plan.md) for acceptance criteria and the [development handoff](development-handoff.md) for current decisions, evidence, and open checks. A fresh session recovers that context from Git while each client retains its own chat history.

## Work together from two computers

Each developer uses their own GitHub account and a checkout of the [same Roboat repository](https://github.com/karth1k-duv/Roboat). The owner uses Codex on `main`. The collaborator uses Claude Code on `claude`. Before starting, agree on each task and which files it owns. If both tasks need the same interface or file, agree on its change before starting the dependent work.

**Codex on the owner’s computer.** Open the existing checkout on `main` and bring it up to date.

```sh
git switch main
git pull --ff-only origin main
```

**Claude Code on the collaborator’s computer.** Clone the shared repo with `claude` checked out. To push, use a GitHub account with collaborator access to Roboat. [GitHub collaborator setup](https://docs.github.com/en/repositories/managing-your-repositorys-settings-and-features/repository-access-and-collaboration/inviting-collaborators-to-a-personal-repository)

```sh
git clone --branch claude https://github.com/karth1k-duv/Roboat.git
cd Roboat
claude
```

Before each new task, the collaborator fetches `origin` and merges `origin/main` into `claude` to pick up the latest shared instructions, software plan, and handoff. If one of those files changed on both branches, resolve it together before continuing.

Open Codex or Claude Code from the root of your own checkout. In a fresh Claude Code session, `/context all` shows the loaded project instruction files. Give either agent a focused assignment, such as the following.

> Read the repository instructions and development handoff. Work on this task and its acceptance criteria on the current branch. Stay within the files we agreed on. Run the offline tests and report the results and any pending checks for the pull request.

After verification, the owner pushes `main` and the collaborator pushes `claude`. The collaborator opens a pull request with base `main` and compare branch `claude`. The owner reviews the diff and test results before merging. Keep `claude` for the next task and record durable decisions in the handoff as part of the merge.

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

Keep coding sessions and their account credentials on the internet-connected development computers. Use [offline simulation and replay](offline-simulation.md) for local verification. For hardware validation, use SSH over Roboat-Pilot for native ARM64 checks and follow the [Jetson inventory checklist](development-handoff.md#pending-checks) before measuring inference performance. Use the [documented deploy path](../README.md#deploy-to-the-jetson) for pilot service updates. The onboard software runs without a coding agent or internet access.
