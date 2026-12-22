import json
import os

from openpilot.common.basedir import BASEDIR
from openpilot.common.brand import BRAND
from openpilot.common.test import OpenpilotTestCase
from openpilot.selfdrive.selfdrived.events import NoEntryAlert, SoftDisableAlert
from openpilot.system.ui.lib.multilang import tr


class TestBrand(OpenpilotTestCase):
  def test_name(self):
    self.assertEqual(tr("openpilot is on. Restart openpilot."), f"{BRAND} is on. Restart {BRAND}.")
    self.assertEqual(tr("see openpilot.comma.ai or commaai/openpilot"), "see openpilot.comma.ai or commaai/openpilot")

  def test_alerts(self):
    with open(os.path.join(BASEDIR, "openpilot/selfdrive/selfdrived/alerts_offroad.json")) as f:
      texts = [a["text"] for a in json.load(f).values()]
    texts += [NoEntryAlert("").alert_text_1, SoftDisableAlert("").alert_text_1]
    self.assertFalse([t for t in texts if "openpilot" in t.replace("openpilot.comma.ai", "")])
