# Ground Control fonts

`web/gcs-shell.css` declares these fonts with `font-display: swap` and names them only in the `--font-ui` and `--font-mono` custom properties. `server.py` serves every file in this folder through its `PAGES` table, and `tests/test_web_pages.py` checks that each listed file exists.

| File | Use | Source | License |
|---|---|---|---|
| `IBMPlexSans-Regular.woff2` | IBM Plex Sans 400, interface text | [IBM/plex](https://github.com/IBM/plex) (master) | SIL Open Font License 1.1 (`IBMPlex-OFL.txt`) |
| `IBMPlexSans-Medium.woff2` | IBM Plex Sans 500, labels, tabs, buttons | same | same |
| `IBMPlexSans-SemiBold.woff2` | IBM Plex Sans 600, headings, selected tabs | same | same |
| `IBMPlexSans-Bold.woff2` | IBM Plex Sans 700, title, E-STOP | same | same |
| `IBMPlexMono-Regular.woff2` | IBM Plex Mono 400, numeric inputs, IDs, record dumps | same | same |
| `IBMPlexMono-Medium.woff2` | IBM Plex Mono 500, live readouts | same | same |
| `IBMPlexMono-SemiBold.woff2` | IBM Plex Mono 600, map waypoint numbers | same | same |

The stylesheet declares one `@font-face` rule per static weight. Readouts also set `font-variant-numeric: tabular-nums`.

If a file is missing, the browser falls back to the stacks in `gcs-shell.css` (`system-ui`, Segoe UI, Roboto for text; `ui-monospace`, Cascadia Mono, Consolas for readouts).

The Jetson installer (`deploy/install-jetson.sh`) copies an explicit file list, which names each file above.
