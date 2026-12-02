# Roboat

Read [the Roboat 2027 software plan](docs/software-plan.md) and the [current development handoff](docs/development-handoff.md) at the start of a coding or review task. Keep the pilot, firmware, and gate simulation entry points stable as new subsystems are added. Record which acceptance criteria a change covers and how they were verified.

Update the handoff when project status, decisions, or pending checks change. Link to the commit, test result, or project document that supports the update.

Follow the [development workflow](docs/solo-development.md). When the two developers work in parallel, the owner works on `main` with Codex and the collaborator works on `claude` with Claude Code. Integrate changes through a [pull request from `claude` into `main`](docs/solo-development.md#work-together-from-two-computers). Use one agent for routine or sequential work. For parallel assignments within one Codex session, the primary session coordinates and integrates, and each editing worker gets its own worktree. Keep AI-assisted work on development computers and deployment in the separately initiated Jetson workflow.

- Keep simulation, dataset replay, scoring, and research independent of live motor or actuator output.
- Extend the shared record format for new sensors and mission evidence. Preserve source, sequence, capture time, validity, and software revision.
- Store scored eligibility and points in a versioned rules file. Treat historical rules as practice inputs until the organizers confirm the applicable rules.
- Run `python -m unittest discover -s tests -v` before calling a change complete. Run the Uno compile check for firmware changes and identify unverified hardware checks.
- Commit each cohesive change after verification and push it to GitHub when ready. Keep unrelated work and local artifacts out of the commit.
