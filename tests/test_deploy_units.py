"""Consistency checks for the Jetson unit files that deploy/install-gcs.sh installs."""

from pathlib import Path
import re
import unittest

DEPLOY = Path(__file__).resolve().parents[1] / "deploy"
SYSTEMD = DEPLOY / "systemd"
INSTALLER = (DEPLOY / "install-gcs.sh").read_text(encoding="utf-8")


class DeployUnitsTest(unittest.TestCase):
    def test_installer_installs_every_unit_file(self):
        files = {path.relative_to(SYSTEMD).as_posix() for path in SYSTEMD.rglob("*")
                 if path.is_file() and path.suffix in (".service", ".conf")}
        listed = set(re.findall(r"[\w.-]+\.(?:service|conf)(?:\.d/[\w.-]+\.conf)?", INSTALLER.split("for path in", 1)[1].split("; do", 1)[0]))
        self.assertEqual(files, listed)

    def test_managed_drop_ins_only_use_known_variables(self):
        hardware = set(re.findall(r"^(ROBOAT_\w+)=", (SYSTEMD / "roboat-hardware.env").read_text(encoding="utf-8"), re.M))
        known = hardware | {"ROBOAT_RELEASE"}
        for unit in ("roboat-live", "roboat-propulsion-lab"):
            text = (SYSTEMD / f"{unit}.service.d" / "99-gcs-current.conf").read_text(encoding="utf-8")
            with self.subTest(unit=unit):
                self.assertLessEqual(set(re.findall(r"\$\{(\w+)\}", text)), known)
                self.assertIn("WorkingDirectory=/home/aimmvip/roboat-gcs/current", text)

    def test_pilot_always_starts_in_simulation_on_the_hotspot_only(self):
        text = (SYSTEMD / "roboat-live.service.d" / "99-gcs-current.conf").read_text(encoding="utf-8")
        start = [line for line in text.splitlines() if line.startswith("ExecStart=/")]
        self.assertEqual(len(start), 1)
        self.assertIn("--simulate", start[0])
        self.assertIn("--bind 127.0.0.1", start[0])
        self.assertIn("--hotspot-https-only", start[0])

    def test_installer_refuses_while_armed_or_recording(self):
        guard = INSTALLER.index('pilot_idle || fail')
        self.assertLess(guard, INSTALLER.index('if [[ ${1:-} == --rollback ]]'))
        self.assertLess(INSTALLER.index('recorder_idle || fail'), INSTALLER.index('switch_to "$release"'))


if __name__ == "__main__":
    unittest.main()
