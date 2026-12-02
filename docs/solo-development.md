# Roboat development workflow

Use a local Roboat checkout for coding, simulation, and review. Codex reads [AGENTS.md](../AGENTS.md), and Claude Code reads it through the import in [CLAUDE.md](../CLAUDE.md). Both entry points lead to the [software plan](software-plan.md) for acceptance criteria and the [development handoff](development-handoff.md) for current decisions, evidence, and open checks. A fresh session recovers that context from Git while each client retains its own chat history.

## Work together from two computers

Each developer uses their own GitHub account and coding tool. Use the [Roboat repository](https://github.com/karth1k-duv/Roboat) as the shared base. Before starting in parallel, agree on two tasks, a base commit, and which files each task owns. Record the work in separate pull requests so each developer can review and test the other's change. If both tasks need the same interface or file, agree on its change first and merge that work before starting the dependent task.

**Codex on the owner’s computer.** From the existing checkout, fetch the shared base and start a task branch. Replace `my-task` with a short task name.

```sh
git fetch origin
git switch -c codex/my-task origin/main
git rev-parse HEAD
```

**Claude Code on the collaborator’s computer.** Fork Roboat from your own GitHub account, then clone your fork. Replace `YOUR_GITHUB_USERNAME` and `my-task` before running these commands. The `upstream` remote points to the shared repository, while `origin` points to your fork.

```sh
git clone https://github.com/YOUR_GITHUB_USERNAME/Roboat.git
cd Roboat
git remote add upstream https://github.com/karth1k-duv/Roboat.git
git fetch upstream
git switch -c claude/my-task upstream/main
git rev-parse HEAD
```

For later tasks, fetch the shared base again and create a new branch. Compare the starting SHAs. If `main` moved after you agreed on the base, use the agreed SHA in place of `origin/main` or `upstream/main` when creating the task branch.

Open Codex or Claude Code from the root of your own checkout. In a fresh Claude Code session, `/context all` shows the loaded project instruction files. Give either agent a focused assignment, such as the following.

> Read the repository instructions and development handoff. Work on this task and its acceptance criteria on the current branch. Stay within the files we agreed on. Run the offline tests and report the results and any pending checks for the pull request.

After verification, each developer runs `git push -u origin HEAD` and opens a pull request targeting `karth1k-duv/Roboat:main`. For the collaborator, the head branch is on their fork. The other developer can review the exact PR diff while continuing on their own branch. After the owner merges the first PR, check the second PR against the updated `main` and rerun tests if it needs changes. Record durable decisions in the shared handoff when integrating so both developers get the same update on their next fetch. [GitHub fork and pull request guide](https://docs.github.com/en/pull-requests/how-tos/work-with-forks/fork-a-repo)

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
