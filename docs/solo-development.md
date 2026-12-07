# Roboat development workflow

Use a local Roboat checkout for coding, simulation, and review. Claude Code is the only coding agent (owner decision, 2026-12-07). It reads the rules, commands and topic contracts in [CLAUDE.md](../CLAUDE.md), then [PROGRESS.md](../PROGRESS.md) for the current state and the exact next step. Start a session with `/pickup` and end it with `/handoff` ([commands](../.claude/commands)), so a fresh session recovers its context from Git instead of from chat history. The [software plan](software-plan.md) holds the acceptance criteria and the [development handoff](development-handoff.md) the dated decisions and evidence.

## Work together from two computers

Each developer uses their own GitHub account and a checkout of the [same Roboat repository](https://github.com/karth1k-duv/Roboat). The owner works on `main`, and the collaborator works on `claude`. Both can use either coding tool. Before starting, agree on each task and which files it owns. If both tasks need the same interface or file, agree on its change before starting the dependent work.

**Owner’s checkout.** Open the existing checkout on `main` and bring it up to date.

```sh
git switch main
git pull --ff-only origin main
```

**Collaborator’s checkout.** Clone the shared repo with `claude` checked out. To push, use a GitHub account with collaborator access to Roboat. [GitHub collaborator setup](https://docs.github.com/en/repositories/managing-your-repositorys-settings-and-features/repository-access-and-collaboration/inviting-collaborators-to-a-personal-repository)

```sh
git clone --branch claude https://github.com/karth1k-duv/Roboat.git
cd Roboat
```

Before each new task, the collaborator fetches `origin` and merges `origin/main` into `claude` to pick up the latest shared instructions, software plan, and handoff. If one of those files changed on both branches, resolve it together before continuing.

Open Claude Code from the root of your own checkout and run `/pickup`. `/context all` shows the loaded project instruction files. Give it a focused assignment, such as the following.

> Work on this task and its acceptance criteria on the current branch. Stay within the files we agreed on. Run the offline tests and report the results and any pending checks for the pull request.

After verification, the owner pushes `main` and the collaborator pushes `claude`. The collaborator opens a pull request with base `main` and compare branch `claude`. The owner reviews the diff and test results before merging. Keep `claude` for the next task and record durable decisions in the handoff as part of the merge.

## Route work by complexity

You set the objective, constraints, and final engineering decisions. One Claude Code session does routine work: fixes, docs, tests and sequential changes. For a change that splits into independently testable parts, the session may use subagents or separate sessions, each in its own Git worktree from the same base, when you ask for it. The primary session gives each one the base SHA, its files and worktree path, the acceptance criteria and the tests, then checks every diff, resolves overlap and updates the handoff. Without isolation, run editing work in sequence.

For a change to controls, interfaces, scoring or other critical behavior, review the exact commit before merging: run `/code-review` in a fresh Claude Code session on the commit or pull request, and add human review for critical controls. Cap the review loop at two rounds and surface a recurring blocker instead of retrying.

## Verify and publish

1. Start with a single change and its acceptance criteria. Keep one editing session per checkout.
2. Inspect the diff and run the offline test suite. For firmware changes, also run `arduino-cli compile --fqbn arduino:avr:uno BoatController`. Record the acceptance criteria, test results, and any pending hardware checks in the commit or pull request.

   ```bash
   git diff --check
   python3 -m unittest discover -s tests -v
   ```

   On the Linux laptop, run the full suite, including the ROS tests, inside the `roboat-noble` distrobox (see [CLAUDE.md](../CLAUDE.md#commands)).

3. Commit the verified change. When independent review is warranted, give a fresh Claude Code session the commit SHA (`git rev-parse HEAD`) and the acceptance criteria, and run `/code-review` on it. Ask for findings with file and line references, and keep fixes in the implementation session.

4. Check the review findings against the code. Fix confirmed issues and rerun the relevant checks. Update the handoff when a decision, result, or blocker affects the next task, and include the tested commit or run ID when available. Commit the verified fixes and handoff updates before pushing to GitHub.

## Jetson AGX Orin

Keep coding sessions and their account credentials on the internet-connected development computers. Use [offline simulation and replay](offline-simulation.md) for local verification. For hardware validation, use SSH over Roboat-Pilot for native ARM64 checks and follow the [Jetson inventory checklist](development-handoff.md#pending-checks) before measuring inference performance. Use the [documented deploy path](../README.md#deploy-to-the-jetson) for pilot service updates. The onboard software runs without a coding agent or internet access.
