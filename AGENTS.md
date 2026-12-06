# Roboat

These rules apply to Codex and Claude Code on both developers’ computers. Start each task with the relevant sections of the [2027 software plan](docs/software-plan.md) and [development handoff](docs/development-handoff.md). Search narrowly and read only the files, diffs, and logs needed for the task. Pass focused context to workers and summarize results without repeating logs.

## Evidence

- Verify behavior from the code or a test, hardware claims from bench evidence, and scoring claims from organizer sources. Mark assumptions, missing evidence, and checks still pending. Report actual commands and results. Claim a check passed only with evidence.
- Record the acceptance criteria covered and how they were verified. Update the handoff when status, decisions, or pending checks change, and cite the supporting commit, run ID, or source.

## Collaboration

- Follow the [development workflow](docs/solo-development.md). Either developer can use either tool. The owner works on `main`, and the collaborator works on `claude`. Integrate `claude` through a [pull request to `main`](docs/solo-development.md#work-together-from-two-computers).
- Use one agent for routine work and one writer per checkout. For parallel edits, the primary session coordinates the work and gives each additional editing agent its own worktree. Keep deployment in the separate Jetson workflow.

## Roboat checks

- Keep the pilot (`server.py`) and firmware entry points stable as new subsystems are added.
- Simulation means Gazebo + VRX ([guide](docs/gazebo.md)). There is no built-in Python simulator. Pilot's Simulation mode drives only Gazebo and shows "No simulator connected" with zero output when Gazebo is unreachable. Tests use small deterministic fakes under `tests/`, never a user-facing simulator.
- Keep simulation, dataset replay, scoring, and research independent of live motor or actuator output. Real time must never drive Gazebo, and Simulation must never drive the Uno.
- Extend the shared record format for new sensors and mission evidence. Preserve source, sequence, capture time, validity, and software revision.
- Store scored eligibility and points in a versioned rules file. Treat historical rules as practice inputs until the organizers confirm the applicable rules.
- Run `python -m unittest discover -s tests -v` before calling a change complete. Run the Uno compile check for firmware changes and identify unverified hardware checks.
- Commit each cohesive change after verification and push it to GitHub when ready. Keep unrelated work and local artifacts out of the commit.

## Current context

- Read [HANDOFF_STATUS.md](HANDOFF_STATUS.md) first. It holds the current state, decisions, rollback and test evidence, and both agents keep it current.
- Ground Control is at `https://roboat.local` on the hotspot (Tailscale: `roboat-jetson`). Deploy a commit with `deploy/install-gcs.sh RELEASE.tgz COMMIT` from a `git archive`, and roll back with `--rollback`. Ask the owner before deploying, rebooting, or installing anything on the Jetson.
- The look is fixed: Purdue black and gold with Inter for all text, tabular figures on readouts (bundled in web/fonts). Green, amber and red are only for hardware state. Keep the shell locked to the viewport, and check desktop and phone.
- The remote already has a `claude` branch, so a `claude/...` branch can't be pushed. Use dash-separated session branch names.
