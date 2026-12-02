# Solo development with Codex

Use the Windows Roboat checkout for coding, simulation, and review. [AGENTS.md](../AGENTS.md) holds the repository instructions. [CLAUDE.md](../CLAUDE.md) imports the same instructions for Claude Code compatibility. The [software plan](software-plan.md) defines the acceptance criteria.

1. Start a Codex session from the repo and give it one change and the acceptance criteria it should meet. Keep one session editing the checkout at a time.
2. Inspect the diff and run the offline test suite. Record the acceptance criteria, test results, and any pending hardware checks in the commit or pull request.

   ```powershell
   git diff --check
   python -m unittest discover -s tests -v
   ```

3. Commit the verified change, then review that exact commit from the same checkout. `HEAD` should point to the change you want to review.

   ```powershell
   codex review --commit HEAD
   ```

4. Check the review findings against the code. Fix confirmed issues, rerun the relevant checks, and push the verified change to GitHub. A handoff between sessions can be as short as the commit SHA, the result you expect, and any unresolved checks.

## Jetson AGX Orin

Keep coding sessions and their account credentials on the internet-connected laptop. Use [offline simulation and replay](offline-simulation.md) for local verification. When the Jetson is reachable over Roboat-Pilot, use SSH for native ARM64 checks and record its module and memory, JetPack/L4T, CUDA, and power mode before measuring inference performance. Use the [documented deploy path](../README.md#deploy-to-the-jetson) for pilot service updates. The onboard software runs without a coding agent or internet access.
