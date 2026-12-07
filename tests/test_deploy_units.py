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

    def test_perception_runs_sandboxed_from_current_beside_pilot(self):
        unit = (SYSTEMD / "roboat-perception.service").read_text(encoding="utf-8")
        lines = unit.splitlines()
        root = "/home/aimmvip/roboat-gcs"
        for setting in (
            "After=roboat-live.service", "Wants=roboat-live.service",
            f"ConditionPathExists={root}/current/roboat/perception/live.py",
            "User=aimmvip", f"WorkingDirectory={root}/current", "EnvironmentFile=-/etc/roboat/release.env",
            "Restart=on-failure", "Nice=5", "UMask=0077", "NoNewPrivileges=yes", "PrivateTmp=yes",
            "ProtectSystem=full", "ProtectHome=read-only", "ReadOnlyPaths=-/var/lib/roboat-gcs",
            "RuntimeDirectory=roboat-perception", "RuntimeDirectoryPreserve=yes", "WantedBy=multi-user.target",
        ):
            self.assertIn(setting, lines)
        # No serial, video, or motor access: perception only reads files and writes the map.
        for forbidden in ("dialout", "DeviceAllow", "SupplementaryGroups", "server.py", "actuator"):
            self.assertNotIn(forbidden, unit)
        start = [line for line in lines if line.startswith("ExecStart=")]
        self.assertEqual(len(start), 1)
        self.assertIn("/usr/bin/python3 -B -m roboat.perception.live ", start[0])
        self.assertLessEqual(set(re.findall(r"\$\{(\w+)\}", unit)), {"ROBOAT_RELEASE"})
        self.assertIn("--revision ${ROBOAT_RELEASE}", start[0])

    def test_zed_frames_reach_perception_at_full_rate_and_raw(self):
        import camera_preview

        pilot = (SYSTEMD / "roboat-live.service.d" / "99-gcs-current.conf").read_text(encoding="utf-8")
        perception = (SYSTEMD / "roboat-perception.service").read_text(encoding="utf-8")
        # The units rely on the defaults: every captured frame, raw BGR, polled every millisecond.
        self.assertEqual((camera_preview.DEFAULT_EXPORT_FPS, camera_preview.DEFAULT_EXPORT_ENCODING), (0.0, "raw"))
        for throttle in ("--zed-export-fps", "--zed-export-encoding", "--camera-capture-fps"):
            self.assertNotIn(throttle, pilot)
        for throttle in ("--poll-s", "--once"):
            self.assertNotIn(throttle, perception)

    def test_perception_shares_frames_map_and_mounts_with_pilot(self):
        live = (SYSTEMD / "roboat-live.service").read_text(encoding="utf-8").splitlines()
        pilot = (SYSTEMD / "roboat-live.service.d" / "99-gcs-current.conf").read_text(encoding="utf-8")
        perception = (SYSTEMD / "roboat-perception.service").read_text(encoding="utf-8")

        def flag(text, name):
            return re.search(rf"{name} (\S+)", text)[1]

        self.assertIn("RuntimeDirectory=roboat-frames", pilot.splitlines())
        self.assertIn("RuntimeDirectoryMode=0750", pilot.splitlines())
        self.assertEqual(flag(pilot, "--zed-frame-dir"), "/run/roboat-frames")
        self.assertEqual(flag(perception, "--frames"), flag(pilot, "--zed-frame-dir"))
        self.assertEqual(flag(perception, "--output"), flag(pilot, "--map-observations"))
        self.assertTrue(flag(perception, "--output").startswith("/run/roboat-perception/"))
        self.assertEqual(flag(perception, "--oak-preview"), flag(pilot, "--oak-preview"))
        # server.py keeps the active mounts in $STATE_DIRECTORY, which StateDirectory=roboat-gcs makes /var/lib/roboat-gcs.
        self.assertIn("StateDirectory=roboat-gcs", live)
        self.assertEqual(flag(perception, "--mounts"), "/var/lib/roboat-gcs/sensor-mounts.json")

    def test_pilot_gets_a_shared_gazebo_directory_that_stays_off_until_configured(self):
        live = (SYSTEMD / "roboat-live.service").read_text(encoding="utf-8").splitlines()
        pilot = (SYSTEMD / "roboat-live.service.d" / "99-gcs-current.conf").read_text(encoding="utf-8").splitlines()
        drop_in = (SYSTEMD / "roboat-live.service.d" / "60-gazebo.conf").read_text(encoding="utf-8")
        hardware = dict(re.findall(r"^(ROBOAT_\w+)=(.*)$",
                                   (SYSTEMD / "roboat-hardware.env").read_text(encoding="utf-8"), re.M))
        # PrivateTmp hides the bridge's default /tmp/roboat-gazebo from Pilot, so the drop-in
        # provides /run/roboat-gazebo; a failure to create it never blocks Pilot ("-").
        self.assertIn("PrivateTmp=yes", live)
        self.assertIn("User=aimmvip", live)
        settings = [line for line in drop_in.splitlines() if line and not line.startswith("#")]
        self.assertEqual(settings, [
            "[Service]",
            "ExecStartPre=-+/usr/bin/install -d -o aimmvip -g aimmvip -m 0750 /run/roboat-gazebo",
        ])
        # Pilot reads both settings from hardware.env; empty keeps the earlier behavior.
        self.assertIn("EnvironmentFile=/etc/roboat/hardware.env", pilot)
        self.assertEqual((hardware["ROBOAT_GAZEBO_HOST"], hardware["ROBOAT_GAZEBO_OUTPUT"]), ("", ""))
        self.assertNotIn("--gazebo", "".join(line for line in pilot if line.startswith("ExecStart=/")))
        self.assertIn("ROBOAT_GAZEBO_OUTPUT=/run/roboat-gazebo", drop_in)
        managed = re.search(r"^managed_paths\(\) \{\n(.*?)^\}", INSTALLER, re.M | re.S)[1]
        self.assertIn("roboat-live.service.d/60-gazebo.conf", managed)

    def test_pilot_loads_the_ros_environment_only_when_it_exists(self):
        # rclpy for Pilot's Gazebo drive publisher and ROS gate comes from deploy/write-ros-env.sh. The "-"
        # keeps Pilot starting as before on a Jetson without ROS, and 99-gcs-current still loads last.
        drop_in = (SYSTEMD / "roboat-live.service.d" / "65-ros.conf").read_text(encoding="utf-8")
        settings = [line for line in drop_in.splitlines() if line and not line.startswith("#")]
        self.assertEqual(settings, ["[Service]", "EnvironmentFile=-/etc/roboat/ros.env"])
        self.assertLess("65-ros.conf", "99-gcs-current.conf")
        managed = re.search(r"^managed_paths\(\) \{\n(.*?)^\}", INSTALLER, re.M | re.S)[1]
        self.assertIn("roboat-live.service.d/65-ros.conf", managed)
        writer = (DEPLOY / "write-ros-env.sh").read_text(encoding="utf-8")
        self.assertIn("output=/etc/roboat/ros.env", writer)
        self.assertIn("ROS_LOG_DIR=", writer)  # Home is read-only in the units; rclpy needs a log directory.

    def test_gazebo_client_is_opt_in_and_never_touches_hardware(self):
        unit = (SYSTEMD / "roboat-gazebo-client.service").read_text(encoding="utf-8")
        lines = unit.splitlines()
        root = "/home/aimmvip/roboat-gcs"
        for setting in (
            "User=aimmvip", f"WorkingDirectory={root}/current", "EnvironmentFile=/etc/roboat/hardware.env",
            "EnvironmentFile=/etc/roboat/ros.env", "EnvironmentFile=-/etc/roboat/release.env",
            "ExecStartPre=+/usr/bin/install -d -o aimmvip -g aimmvip -m 0750 /run/roboat-gazebo",
            "Restart=on-failure", "NoNewPrivileges=yes", "PrivateTmp=yes", "ProtectSystem=full",
            "ProtectHome=read-only", "ReadWritePaths=/run/roboat-gazebo",
        ):
            self.assertIn(setting, lines)
        # Started by hand for a split session only: no [Install], so nothing can enable it at boot.
        self.assertNotIn("[Install]", lines)
        for forbidden in ("dialout", "DeviceAllow", "SupplementaryGroups", "server.py"):
            self.assertNotIn(forbidden, unit)
        start = [line for line in lines if line.startswith("ExecStart=")]
        self.assertEqual(len(start), 1)
        self.assertIn("/usr/bin/python3 -B -m roboat.simulation.gazebo --gazebo-host ${ROBOAT_GAZEBO_HOST} "
                      "--output-dir /run/roboat-gazebo --perception --preview-jpeg", start[0])
        self.assertLessEqual(set(re.findall(r"\$\{(\w+)\}", unit)), {"ROBOAT_GAZEBO_HOST", "ROBOAT_RELEASE"})
        managed = re.search(r"^managed_paths\(\) \{\n(.*?)^\}", INSTALLER, re.M | re.S)[1]
        self.assertIn("roboat-gazebo-client.service", managed)
        self.assertNotRegex(INSTALLER, r"systemctl enable [^\n]*roboat-gazebo-client")
        switch = re.search(r"^switch_to\(\) \{\n(.*?)^\}", INSTALLER, re.M | re.S)[1]
        self.assertIn("if systemctl is-active --quiet roboat-gazebo-client", switch)

    def test_installer_manages_and_checks_perception_like_other_units(self):
        self.assertRegex(INSTALLER, r"enabled_services=\([^)]*\broboat-perception\b")
        self.assertRegex(INSTALLER, r"systemctl enable [^\n]*\broboat-perception\b")
        self.assertRegex(INSTALLER, r"python3 -B -c 'import server,[^']*\broboat\.perception\.live'")
        switch = re.search(r"^switch_to\(\) \{\n(.*?)^\}", INSTALLER, re.M | re.S)[1]
        self.assertLess(switch.index("for service in roboat-propulsion-lab roboat-live"),
                        switch.index("service_action restart roboat-perception"))
        self.assertIn('if [[ -f "$target/roboat/perception/live.py" ]]; then', switch)
        self.assertIn("service_action stop roboat-perception", switch)

    def test_installer_refuses_while_armed_or_recording(self):
        guard = INSTALLER.index('pilot_idle || fail')
        self.assertLess(guard, INSTALLER.index('if [[ ${1:-} == --rollback ]]'))
        self.assertLess(INSTALLER.index('recorder_idle || fail'), INSTALLER.index('install_units "$release"'))

    def test_activation_rolls_back_on_each_sensor_restart_failure(self):
        for service in ("roboat-oak-preview", "roboat-zed-imu", "roboat-perception"):
            with self.subTest(service=service):
                self.check_unit_rollback(failed_service=service)

    def test_manual_rollback_restores_old_files_and_removes_new_units(self):
        self.check_unit_rollback()

    def check_unit_rollback(self, *, failed_service=""):
        bash = shutil.which("bash")
        if bash is None:
            self.skipTest("Bash is required to exercise release activation")
        harness = r'''
set -euo pipefail
test_base=$1
failed_service=$2
commit=1111111111111111111111111111111111111111
ln() { printf '%s\n' "$2" >"$3"; }
readlink() { [[ -f $2 ]] && cat "$2"; }
sleep() { :; }
python3() { :; }
curl() {
    case "${*: -1}" in
        */api/arm) printf '401' ;;
        */api/status) printf '{}' ;;
        *) printf '200' ;;
    esac
}
systemctl() {
    case "$1" in
        is-enabled) [[ -f "$base/enabled/$3" ]] ;;
        daemon-reload)
            printf '%s reloaded\n' "$(basename "$(<"$base/current")")"
            if [[ $(<"$base/current") == "$base/old" ]]; then
                [[ $(<"$units/roboat-live.service.d/99-gcs-current.conf") == 'old local drop-in' ]]
                [[ $(<"$units/roboat-live.service.d/95-legacy.conf") == 'old legacy drop-in' ]]
                [[ ! -e "$units/roboat-zed-imu.service" ]]
                [[ ! -e "$units/roboat-perception.service" ]]
            fi
            ;;
        restart)
            local current
            current=$(basename "$(<"$base/current")")
            [[ $(<"$base/etc/roboat/release.env") == "ROBOAT_RELEASE=$current" ]] || return 2
            printf '%s restarted %s\n' "$current" "$2"
            [[ $current != "$commit" || $2 != "$failed_service" ]]
            ;;
        enable|disable)
            local action=$1 service
            shift
            for service in "$@"; do
                if [[ $action == enable ]]; then
                    touch "$base/enabled/$service"
                else
                    rm -f "$base/enabled/$service"
                fi
            done
            ;;
        stop) printf 'stopped %s\n' "$2" ;;
        *) return 2 ;;
    esac
}
sudo() {
    case "$1" in
        -n) [[ $2 == true ]] ;;
        systemctl|test|install|cmp|mkdir|cp|rm|tee) "$@" ;;
        *) return 2 ;;
    esac
}
(source "$test_base/installer.sh" unused.tar "$commit")
if [[ -z $failed_service ]]; then
    (source "$test_base/installer.sh" --rollback)
fi
'''
        with TemporaryDirectory() as directory:
            base = Path(directory)
            candidate = base / "releases" / ("1" * 40)
            (base / "old").mkdir()
            (base / "enabled").mkdir()
            (base / "enabled/roboat-sim").touch()
            (base / "current").write_bytes(b"./old\n")
            (candidate / "roboat/sensors").mkdir(parents=True)
            (candidate / "roboat/sensors/zed_hid_imu.py").touch()
            (candidate / "roboat/perception").mkdir()
            (candidate / "roboat/perception/live.py").touch()
            ignored = {"roboat-https-443.service", "roboat-ssh-guard.service"}
            for path in SYSTEMD.rglob("*"):
                if path.is_file() and path.name not in ignored:
                    installed = candidate / "deploy/systemd" / path.relative_to(SYSTEMD)
                    installed.parent.mkdir(parents=True, exist_ok=True)
                    shutil.copyfile(path, installed)
            old_units = {
                "roboat-live.service": "old live unit",
                "roboat-propulsion-lab.service": "old lab unit",
                "roboat-oak-preview.service": "old OAK unit",
                "roboat-live.service.d/99-gcs-current.conf": "old local drop-in",
                "roboat-live.service.d/95-legacy.conf": "old legacy drop-in",
            }
            for unit, content in old_units.items():
                old = base / "units" / unit
                old.parent.mkdir(parents=True, exist_ok=True)
                old.write_text(content, encoding="ascii")
            script = INSTALLER.replace('base="$HOME/roboat-gcs"', 'base="$test_base"')
            script = script.replace('units=/etc/systemd/system', 'units="$base/units"')
            script = script.replace('/etc/roboat', '$base/etc/roboat')
            (base / "installer.sh").write_bytes(script.encode("utf-8"))
            # Git Bash starts many subprocesses in this fixture. Allow for slow
            # process startup on Windows without relaxing the rollback assertions.
            result = subprocess.run([bash, "--noprofile", "--norc", "-c", harness,
                                     "rollback-test", ".", failed_service],
                                    cwd=base, capture_output=True, text=True, timeout=45)
            self.assertEqual(result.returncode, 1 if failed_service else 0, result.stdout + result.stderr)
            if failed_service:
                self.assertIn(f"systemctl restart {failed_service} failed.", result.stderr)
                self.assertIn("Restored old", result.stderr)
            else:
                self.assertIn("Rolled back to old", result.stdout)
            self.assertEqual((base / "current").read_text().strip(), "./old")
            self.assertEqual((base / "etc/roboat/release.env").read_text(), "ROBOAT_RELEASE=old\n")
            reloaded = result.stdout.index("old reloaded")
            for service in ("roboat-live", "roboat-propulsion-lab", "roboat-oak-preview"):
                self.assertLess(reloaded, result.stdout.index(f"old restarted {service}"))
            self.assertIn("stopped roboat-zed-imu.service", result.stdout)
            self.assertIn("stopped roboat-perception.service", result.stdout)
            if not failed_service:
                candidate_log = result.stdout[:result.stdout.index("Release 1111111")]
                self.assertLess(candidate_log.index(f"{'1' * 40} restarted roboat-live"),
                                candidate_log.index(f"{'1' * 40} restarted roboat-perception"))
            self.assertEqual({path.name for path in (base / "enabled").iterdir()}, {"roboat-sim"})
            restored = {path.relative_to(base / "units").as_posix(): path.read_text()
                        for path in (base / "units").rglob("*") if path.is_file()}
            self.assertEqual(restored, old_units)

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
