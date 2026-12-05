"""Consistency checks for the Jetson unit files and their installers."""

import ast
from pathlib import Path
import re
import shutil
import subprocess
from tempfile import TemporaryDirectory
import unittest

from server import PAGES

ROOT = Path(__file__).resolve().parents[1]
DEPLOY = ROOT / "deploy"
SYSTEMD = DEPLOY / "systemd"
INSTALLER = (DEPLOY / "install-gcs.sh").read_text(encoding="utf-8")
JETSON_INSTALLER = (DEPLOY / "install-jetson.sh").read_text(encoding="utf-8")
EASY_NAME_INSTALLER = (DEPLOY / "network/install-easy-name.sh").read_text(encoding="utf-8")
SENSOR_SETTINGS = "/var/lib/roboat-gcs/sensor-settings.json"


class DeployUnitsTest(unittest.TestCase):
    def test_every_unit_file_has_an_installer(self):
        files = {path.relative_to(SYSTEMD).as_posix() for path in SYSTEMD.rglob("*")
                 if path.is_file() and path.suffix in (".service", ".conf")}
        listed = set(re.findall(r"[\w.-]+\.(?:service|conf)(?:\.d/[\w.-]+\.conf)?", INSTALLER.split("for path in", 1)[1].split("; do", 1)[0]))
        easy_name_unit = "roboat-https-443.service"
        self.assertIn(f"nat_service={easy_name_unit}\n", EASY_NAME_INSTALLER)
        self.assertIn('"$deploy/systemd/$nat_service" "$unit"', EASY_NAME_INSTALLER)
        self.assertNotIn(easy_name_unit, listed)
        ssh_guard_unit = "roboat-ssh-guard.service"
        ssh_installer = (DEPLOY / "network/install-ssh-guard.sh").read_text(encoding="utf-8")
        self.assertIn(f'"$deploy/systemd/{ssh_guard_unit}"', ssh_installer)
        self.assertNotIn(ssh_guard_unit, listed)
        self.assertEqual(files, listed | {easy_name_unit, ssh_guard_unit})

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

    def test_camera_and_gps_drop_ins_request_fast_sensor_rates(self):
        oak = (SYSTEMD / "roboat-oak-preview.service.d" / "50-rotate-180.conf").read_text(encoding="utf-8")
        recorder = (SYSTEMD / "roboat-propulsion-lab.service.d" / "99-gcs-current.conf").read_text(encoding="utf-8")
        pilot = (SYSTEMD / "roboat-live.service.d" / "99-gcs-current.conf").read_text(encoding="utf-8")
        # The OAK runs on USB power until a PoE+ switch arrives and browns out with depth or IMU on
        # (2026-12-04), so it runs color only at a low rate.
        for flag, value in (("--color-size", "640x400"), ("--fps", "10"), ("--preview-fps", "10")):
            self.assertIn(f"{flag} {value} ", oak.replace("\n", " "))
        self.assertNotIn("--depth-output-dir", oak)
        self.assertNotIn("--imu-output", oak)
        self.assertIn("--rotate-180", oak)
        self.assertIn("--gps-rate-hz 10", recorder)
        self.assertIn("--camera ${ROBOAT_ZED1} --camera ${ROBOAT_ZED2}", pilot)
        self.assertNotIn("--zed-profile", pilot)
        self.assertNotIn("--camera-capture-fps", pilot)

    def test_sensor_services_follow_the_pilot_state_path_with_read_only_access(self):
        for unit, dropin in (
            ("roboat-oak-preview.service", "50-rotate-180.conf"),
            ("roboat-zed-imu.service", None),
            ("roboat-propulsion-lab.service", "99-gcs-current.conf"),
        ):
            with self.subTest(unit=unit):
                base = (SYSTEMD / unit).read_text(encoding="utf-8")
                self.assertIn("User=aimmvip", base)
                active = (SYSTEMD / f"{unit}.d" / dropin).read_text(encoding="utf-8") if dropin else base
                self.assertIn(f"--sensor-settings {SENSOR_SETTINGS}", active)
                self.assertIn("ReadOnlyPaths=-/var/lib/roboat-gcs", active)
                self.assertIn("WorkingDirectory=/home/aimmvip/roboat-gcs/current", active)
        oak = (SYSTEMD / "roboat-oak-preview.service.d" / "50-rotate-180.conf").read_text(encoding="utf-8")
        self.assertIn("-m roboat.sensors.oak_preview", oak)
        self.assertIn("for service in roboat-propulsion-lab roboat-live roboat-oak-preview", INSTALLER)

    def test_zed_imu_publishes_from_current_and_restarts_on_release_switch(self):
        unit = (SYSTEMD / "roboat-zed-imu.service").read_text(encoding="utf-8").splitlines()
        root = "/home/aimmvip/roboat-gcs"
        for setting in (
            "User=aimmvip", f"WorkingDirectory={root}/current", "Restart=on-failure",
            f"ExecStart=/usr/bin/python3 -B -m roboat.sensors.zed_hid_imu --output-dir {root}/hardware"
            f" --sensor-settings {SENSOR_SETTINGS}",
            f"ConditionPathExists={root}/current/roboat/sensors/zed_hid_imu.py",
            "EnvironmentFile=-/etc/roboat/release.env", "NoNewPrivileges=yes", "PrivateTmp=yes",
            f"ReadWritePaths={root}/hardware", "WantedBy=multi-user.target",
        ):
            self.assertIn(setting, unit)
        self.assertRegex(INSTALLER, r"systemctl enable [^\n]*\broboat-zed-imu\b")
        switch = re.search(r"^switch_to\(\) \{\n(.*?)^\}", INSTALLER, re.M | re.S)[1]
        self.assertLess(switch.index('ln -sfn "$target"'), switch.index("service_action restart roboat-zed-imu"))
        self.assertIn('if [[ -f "$target/roboat/sensors/zed_hid_imu.py" ]]; then', switch)
        self.assertIn("service_action stop roboat-zed-imu", switch)

    def test_installer_refuses_while_armed_or_recording(self):
        guard = INSTALLER.index('pilot_idle || fail')
        self.assertLess(guard, INSTALLER.index('if [[ ${1:-} == --rollback ]]'))
        self.assertLess(INSTALLER.index('recorder_idle || fail'), INSTALLER.index('activate_release "$release"'))

    def test_activation_rolls_back_on_each_sensor_restart_failure(self):
        bash = shutil.which("bash")
        if bash is None:
            self.skipTest("Bash is required to exercise release activation")
        functions = INSTALLER[INSTALLER.index("say() {"):INSTALLER.index("sudo -n true")]
        harness = r'''
set -euo pipefail
base=$1
units="$base/units"
backup="$base/backups"
ln() { current=$2; }
verify() { printf 'verified %s\n' "${current##*/}"; }
sudo() {
    case "$1 $2" in
        'tee /etc/roboat/release.env') cat >"$base/release.env" ;;
        'systemctl daemon-reload') : ;;
        'systemctl restart')
            [[ $(<"$base/release.env") == "ROBOAT_RELEASE=${current##*/}" ]] || return 2
            printf '%s restarted %s\n' "${current##*/}" "$3"
            [[ ${current##*/} != candidate || $3 != "$failed_service" ]]
            ;;
        *) return 2 ;;
    esac
}
failed_service=$2
activate_release "$base/candidate" "$base/previous"
'''
        for service in ("roboat-oak-preview", "roboat-zed-imu"):
            with self.subTest(service=service), TemporaryDirectory() as directory:
                base = Path(directory)
                (base / "units").mkdir()
                (base / "units/roboat-zed-imu.service").touch()
                for release in ("candidate", "previous"):
                    sensors = base / release / "roboat/sensors"
                    sensors.mkdir(parents=True)
                    (sensors / "zed_hid_imu.py").touch()
                result = subprocess.run([bash, "--noprofile", "--norc", "-c", functions + harness,
                                         "rollback-test", base.as_posix(), service],
                                        capture_output=True, text=True, timeout=15)
                self.assertEqual(result.returncode, 1, result.stderr)
                self.assertIn(f"systemctl restart {service} failed.", result.stderr)
                self.assertIn("Restored previous", result.stderr)
                self.assertNotIn("verified candidate", result.stdout)
                self.assertIn("verified previous", result.stdout)
                for unit in ("roboat-live", "roboat-propulsion-lab", "roboat-oak-preview", "roboat-zed-imu"):
                    self.assertIn(f"previous restarted {unit}", result.stdout)
                self.assertEqual((base / "release.env").read_text(encoding="ascii"), "ROBOAT_RELEASE=previous\n")

    def test_live_unit_provisions_writable_state_and_cache(self):
        settings = (SYSTEMD / "roboat-live.service").read_text(encoding="utf-8").splitlines()
        self.assertIn("StateDirectory=roboat-gcs", settings)
        self.assertIn("CacheDirectory=roboat-gcs", settings)

    def test_jetson_manifest_covers_server_imports_and_web_pages(self):
        manifest = set(re.search(r"^files=\(([^)]*)\)", JETSON_INSTALLER, re.M)[1].split())
        server = ast.parse((ROOT / "server.py").read_text(encoding="utf-8"))
        sources = ast.parse((ROOT / "roboat/telemetry/gcs_sources.py").read_text(encoding="utf-8"))
        imports = {node.module for tree in (server, sources) for node in ast.walk(tree)
                   if isinstance(node, ast.ImportFrom) and node.module}
        imports.update(alias.name for node in ast.walk(server) if isinstance(node, ast.Import) for alias in node.names)
        modules = {name.replace(".", "/") + ".py" for name in imports if name.startswith("roboat.")}
        pages = {f"web/{name}" for name, _ in PAGES.values()}
        self.assertEqual((modules | pages | {"config/sensor-mounts.json"}) - manifest, set())
        self.assertEqual({name for name in manifest if not (ROOT / name).is_file()}, set())

    def test_easy_name_validates_staged_tls_before_swapping(self):
        trap = EASY_NAME_INSTALLER.index("trap rollback ERR")
        self.assertLess(EASY_NAME_INSTALLER.index('make-pilot-tls.sh" "$staged_tls"'), trap)
        for check in ('-verify_ip "$hotspot_ip"', '-verify_hostname "$alias_name"'):
            self.assertLess(EASY_NAME_INSTALLER.index(check), trap)
        backup = EASY_NAME_INSTALLER.index('mv -T -- "$tls" "$backup/tls"')
        replacement = EASY_NAME_INSTALLER.index('mv -T -- "$staged_tls" "$tls"')
        self.assertLess(trap, backup)
        self.assertLess(backup, replacement)
        self.assertLess(replacement, EASY_NAME_INSTALLER.index('hostnamectl --static --transient set-hostname "$name"'))

    def test_easy_name_rollback_restores_tls_and_system_settings(self):
        rollback = re.search(r"^rollback\(\) \{\n(.*?)^\}", EASY_NAME_INSTALLER, re.M | re.S)[1]
        for command in ('systemctl disable --now "$nat_service"', 'rm -f -- "$unit" "$dropin"',
                        'restore_tls', 'hostnamectl --static set-hostname', 'hostnamectl --transient set-hostname',
                        'cp -a -- "$backup/hosts" /etc/hosts', 'systemctl daemon-reload',
                        'systemctl restart avahi-daemon', 'systemctl restart "$service"', 'exit "$status"'):
            with self.subTest(command=command):
                self.assertIn(command, rollback)
        self.assertIn('mv -T -- "$backup/tls" "$tls"', EASY_NAME_INSTALLER)


if __name__ == "__main__":
    unittest.main()
