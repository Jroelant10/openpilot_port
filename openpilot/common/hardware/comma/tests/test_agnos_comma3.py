import json
import os
import tempfile
from pathlib import Path
from typing import Any
from unittest import mock

from openpilot.common.hardware.comma import agnos
from openpilot.common.test import OpenpilotTestCase

MANIFEST = os.path.join(os.path.dirname(os.path.abspath(__file__)), "../agnos.json")
# bootloader shipped with openpilot 1.0 for the comma 3X and four
UPSTREAM_ABL = "c8270604f6"


class TestAgnosComma3(OpenpilotTestCase):
  def setup_method(self):
    self.dir = tempfile.TemporaryDirectory()
    self.model = Path(self.dir.name) / "model"
    self.patches = [
      mock.patch.object(agnos, "DEVICE_MODEL_PATH", self.model),
      mock.patch.object(agnos.subprocess, "run"),
      mock.patch.object(agnos.subprocess, "check_output", return_value="lun as boot lun"),
      mock.patch.object(agnos, "flash_partition"),
      mock.patch.object(agnos, "clear_partition_hash"),
      mock.patch.object(agnos, "verify_partition", return_value=True),
      mock.patch.object(agnos.time, "sleep"),
    ]
    mocks: list[Any] = [p.start() for p in self.patches]
    _, self.run_cmd, self.check_output, self.flash, self.clear, _, _ = mocks

  def teardown_method(self):
    for p in self.patches:
      p.stop()
    self.dir.cleanup()

  def _write(self, update):
    p = os.path.join(self.dir.name, "m.json")
    with open(p, "w") as f:
      json.dump(update, f)
    return p

  def _assert_refused(self, manifest):
    for fn in (agnos.flash_agnos_update, agnos.swap):
      with self.assertRaises(RuntimeError):
        fn(manifest, 1, mock.Mock())
    with self.assertRaises(RuntimeError):
      agnos.verify_agnos_update(manifest, 1)
    # nothing written, no slot touched
    for m in (self.run_cmd, self.check_output, self.flash, self.clear):
      m.assert_not_called()

  def test_comma3_flashes(self):
    self.model.write_bytes(b"comma tici\0")
    agnos.flash_agnos_update(MANIFEST, 1, mock.Mock())
    with open(MANIFEST) as f:
      names = [p["name"] for p in json.load(f)]
    assert [c.args[1]["name"] for c in self.flash.call_args_list] == names
    assert agnos.verify_agnos_update(MANIFEST, 1)

  def test_other_devices_refused(self):
    for model in (b"comma tizi\0", b"comma mici\0", b"", b"comma ticix\0"):
      self.model.write_bytes(model)
      self._assert_refused(MANIFEST)

  def test_unknown_device_refused(self):
    self._assert_refused(MANIFEST)

  def test_wrong_bootloader_refused(self):
    self.model.write_bytes(b"comma tici\0")
    with open(MANIFEST) as f:
      good = json.load(f)

    upstream = [{**p, "hash_raw": UPSTREAM_ABL + "0" * 54} if p["name"] == "abl" else p for p in good]
    self._assert_refused(self._write(upstream))
    self._assert_refused(self._write([p for p in good if p["name"] != "abl"]))
    self._assert_refused(self._write(good + upstream))

  def test_fallback_urls(self):
    self.model.write_bytes(b"comma tici\0")
    self.flash.side_effect = agnos.requests.exceptions.ConnectionError
    with open(MANIFEST) as f:
      boot = next(p for p in json.load(f) if p["name"] == "boot")
      f.seek(0)
      abl = next(p for p in json.load(f) if p["name"] == "abl")
    with self.assertRaisesRegex(Exception, "Maximum retries"):
      agnos.flash_agnos_update(self._write([boot, abl]), 1, mock.Mock())
    tried = {c.args[1]["url"] for c in self.flash.call_args_list}
    assert tried == {boot["url"], *boot["fallback_urls"]}
