# Ground Control fonts

`web/gcs-shell.css` declares these fonts with `font-display: swap`. `server.py` serves every file in this folder through its `PAGES` table, and `tests/test_web_pages.py` checks that each listed file exists.

| File | Use | Source | License |
|---|---|---|---|
| `InterVariable.woff2` | Inter, variable weights 100–900, all UI text | [rsms/inter v4.1 release](https://github.com/rsms/inter/releases/tag/v4.1) | SIL Open Font License 1.1 (`Inter-OFL.txt`) |
| `JetBrainsMono-Regular.woff2` | JetBrains Mono 400, live readouts | [JetBrains/JetBrainsMono v2.304 release](https://github.com/JetBrains/JetBrainsMono/releases/tag/v2.304) | SIL Open Font License 1.1 (`JetBrainsMono-OFL.txt`) |
| `JetBrainsMono-Medium.woff2` | JetBrains Mono 500, live readouts | same release | same license |
| `JetBrainsMono-Bold.woff2` | JetBrains Mono 700 | same release | same license |

JetBrains Mono ships no variable WOFF2, so the stylesheet declares one `@font-face` rule per static weight.

If a file is missing, the browser falls back to the stacks in `gcs-shell.css` (`system-ui`, Segoe UI, Roboto for text; `ui-monospace`, Cascadia Mono, Consolas for readouts).

The Jetson installer (`deploy/install-jetson.sh`) copies an explicit file list. Add `web/fonts/*` to that list before deploying this restyle.
