"""Parts of the comma 3 port that only matter on the device and would stop it from starting or going online."""
import importlib.util
import os
import subprocess
import sys
import tempfile
from unittest import mock
from unittest.mock import patch

from openpilot.common.basedir import BASEDIR
from openpilot.common.hardware.comma import modem
from openpilot.common.test import OpenpilotTestCase


class TestVendoredLibusb(OpenpilotTestCase):
  def test_used_only_without_the_package(self):
    # run SConstruct's own function
    src = open(os.path.join(BASEDIR, "SConstruct")).read()
    body = src[src.index("def import_pkg(name):"):src.index("pkgs = [import_pkg")]
    for arch, installed, expected in (("comma_arm64", False, "third_party.libusb"), ("comma_arm64", True, "libusb"), ("x86_64", True, "libusb")):
      ns: dict = {"arch": arch, "importlib": importlib, "sys": mock.Mock(), "Dir": mock.Mock()}
      exec(body, ns)
      with patch("importlib.util.find_spec", return_value=object() if installed else None), patch("importlib.import_module", side_effect=lambda n: n):
        self.assertEqual(ns["import_pkg"]("libusb"), expected)

  def test_files(self):
    libusb = importlib.import_module("third_party.libusb")
    self.assertTrue(os.path.isfile(os.path.join(libusb.INCLUDE_DIR, "libusb-1.0/libusb.h")))
    with open(os.path.join(libusb.LIB_DIR, "libusb-1.0.a"), "rb") as f:
      self.assertEqual(f.read(8), b"!<arch>\n")


class TestModem(OpenpilotTestCase):
  def run_init(self, device, simdet):
    m = modem.Modem()
    sent = []
    with patch.object(modem, "get_device_type", return_value=device), patch.object(modem.glob, "glob", return_value=["/dev/ttyUSB0"]), \
         patch.object(m._ppp, "kill"), patch.object(m._ppp, "cleanup_routes"), patch.object(m, "_sync_ports", return_value=True), \
         patch.object(m, "_init_at_channel", return_value=True), patch.object(m, "_atv", return_value=simdet), \
         patch.object(m, "_at", side_effect=lambda cmd: sent.append(cmd) or []), \
         patch.object(m, "_read_identity", return_value={"iccid": "89", "imei": "1", "modem_version": "EG25"}), \
         patch.object(m, "_configure_modem"), patch.object(m, "_publish_state"):
      state = m._do_initializing()
    return state, sent

  def test_sim_detection_is_ignored(self):
    # the pin reads "removed" on a comma 3, with detection on its SIM never comes up
    state, sent = self.run_init("tici", "1,0")
    self.assertEqual(state, modem.State.INITIALIZING)
    self.assertEqual(sent, ["AT+QSIMDET=0,0", "AT+CFUN=1,1"])
    state, sent = self.run_init("tici", "0,0")
    self.assertEqual(state, modem.State.SEARCHING)
    self.assertFalse([c for c in sent if "QSIMDET" in c])

  def test_only_runs_on_the_comma3(self):
    code = """
import sys
from unittest.mock import patch
from openpilot.common.hardware import HARDWARE
with patch.object(type(HARDWARE), 'get_device_type', return_value=sys.argv[1]):
  from openpilot.system.manager.process_config import managed_processes
print(managed_processes['modem'].enabled)
"""
    for device, enabled in (("tici", "True"), ("tizi", "False"), ("mici", "False")):
      out = subprocess.check_output([sys.executable, "-c", code, device], cwd=BASEDIR, env={**os.environ, "PYTHONPATH": BASEDIR}, encoding="utf8")
      self.assertEqual(out.split()[-1], enabled, device)


class TestLaunchEnv(OpenpilotTestCase):
  def test_os_version_matches_manifest(self):
    out = subprocess.check_output(["bash", "-c", "source ./launch_env.sh; echo $AGNOS_VERSION"], cwd=BASEDIR, encoding="utf8",
                                  env={"PATH": os.environ["PATH"], "HOME": tempfile.gettempdir()}).strip()
    with open(os.path.join(BASEDIR, "openpilot/common/hardware/comma/agnos.json")) as f:
      self.assertTrue(f"/{out}/system-" in f.read())
