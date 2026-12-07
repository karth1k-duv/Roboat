"""Ground Control tuning for a mission: latched at start, live fields applied while running.

Sections: ``autonomy`` (course speeds, clearances, timeouts, search, estimator
limits), ``guidance`` (heading controller and allocation) and ``ekf`` (filter
noise and validity). Fields marked ``live: false`` keep their mission-start
values until the next mission. Only fields that differ from the repository
defaults are applied to the loaded course, so a field course passed with
--mission-course keeps its own values unless an operator overrode them.
"""

from dataclasses import fields
import logging

from roboat.autonomy.goto import DEFAULT_GAINS, GuidanceGains
from roboat.core.tuning import TuningStore, TuningWatcher, UnknownSection, default_path
from roboat.localization.ekf import EkfConfig


LOG = logging.getLogger(__name__)
SECTIONS = ("autonomy", "guidance", "ekf")


def _metadata_free(document):
    return {key: value for key, value in document.items() if key not in ("version", "note", "tuning_schema")}


class MissionTuning:
    """Snapshots per section. With no store, every consumer uses repository defaults."""

    def __init__(self, store=None, *, monotonic=None, sections=SECTIONS, deferred=False):
        """deferred: poll() never reads files; the caller runs prefetch() outside its locks first."""
        self.watchers = {}
        self.deferred = deferred
        self._prefetched = None
        if store is not None:
            for section in sections:
                try:
                    kwargs = {} if monotonic is None else {"monotonic": monotonic}
                    self.watchers[section] = TuningWatcher(store, section, **kwargs)
                except UnknownSection:
                    continue
                except (OSError, ValueError) as error:
                    LOG.warning("Mission tuning section %s unavailable (%s)", section, error)
        self.start = {section: watcher.mission_start() for section, watcher in self.watchers.items()}
        self.current = dict(self.start)

    @classmethod
    def from_environment(cls):
        """Use the same tuning file as Ground Control (ROBOAT_TUNING, STATE_DIRECTORY or home)."""
        try:
            return cls(TuningStore(default_path()))
        except (OSError, ValueError) as error:
            LOG.warning("Using repository mission tuning (%s)", error)
            return cls(None)

    def versions(self):
        return {section: snapshot["version"] for section, snapshot in self.current.items()}

    def prefetch(self):
        """Read and validate the tuning file (rate-limited) for the next poll(). Call outside any lock."""
        self._prefetched = {section: watcher.poll(mission_start=self.start[section])
                            for section, watcher in self.watchers.items()}

    def poll(self):
        """Refresh live fields. Returns the sections whose values changed."""
        snapshots, self._prefetched = self._prefetched, None
        if snapshots is None:
            if self.deferred:
                return set()
            self.prefetch()
            snapshots, self._prefetched = self._prefetched, None
        changed = set()
        for section, snapshot in snapshots.items():
            if snapshot["values"] != self.current[section]["values"]:
                self.current[section] = snapshot
                changed.add(section)
        return changed

    def overrides(self, section):
        """Field values that differ from repository defaults, keyed by JSON pointer."""
        if section not in self.current:
            return {}
        defaults = self.watchers[section].section.defaults
        return {key: value for key, value in self.current[section]["values"].items() if value != defaults[key]}

    def live_keys(self, section):
        if section not in self.watchers:
            return set()
        return {key for key, field in self.watchers[section].section.fields.items() if field["live"]}

    def gains(self):
        if "guidance" not in self.current:
            return DEFAULT_GAINS
        return GuidanceGains.from_mapping(self.watchers["guidance"].configuration(self.current["guidance"]))

    def ekf_config(self):
        if "ekf" not in self.current:
            return None
        document = _metadata_free(self.watchers["ekf"].configuration(self.current["ekf"]))
        names = {field.name for field in fields(EkfConfig)}
        return EkfConfig(**{key: value for key, value in document.items() if key in names})


def apply_course_overrides(raw, overrides, defaults):
    """Return a copy of raw with tuning overrides. Task fields apply only to the same course."""
    result = {**raw, "tasks": [dict(task) for task in raw["tasks"]]}
    same_course = raw.get("course_id") == defaults.get("course_id")
    for key, value in overrides.items():
        parts = key[1:].split("/")
        if parts[0] != "tasks":
            if len(parts) == 1:
                result[parts[0]] = value
            continue
        if not same_course or len(parts) < 3 or not parts[1].isdigit():
            continue
        index = int(parts[1])
        if index >= len(result["tasks"]) or index >= len(defaults["tasks"]):
            continue
        if result["tasks"][index]["task"] != defaults["tasks"][index]["task"]:
            continue
        target = result["tasks"][index]
        for part in parts[2:-1]:
            child = target[int(part)] if isinstance(target, list) else target.get(part)
            if not isinstance(child, (dict, list)):
                target = None
                break
            child = list(child) if isinstance(child, list) else dict(child)
            if isinstance(target, list):
                target[int(part)] = child
            else:
                target[part] = child
            target = child
        if target is None:
            continue
        last = parts[-1]
        if isinstance(target, list):
            if last.isdigit() and int(last) < len(target):
                target[int(last)] = value
        else:
            target[last] = value
    return result
