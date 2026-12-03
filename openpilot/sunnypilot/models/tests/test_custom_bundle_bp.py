import hashlib

import pytest

from openpilot.cereal import custom
from openpilot.sunnypilot.models import helpers

DATA = b"hand compiled model"


@pytest.fixture
def model_root(tmp_path, mocker):
  mocker.patch.object(helpers.Paths, "model_root", return_value=str(tmp_path))
  (tmp_path / "ft.pkl").write_bytes(DATA)
  return tmp_path


def bundle(ref: str, sha256: str = hashlib.sha256(DATA).hexdigest()):
  return custom.ModelManagerSP.ModelBundle(ref=ref, internalName="FT", minimumSelectorVersion=helpers.REQUIRED_JSON_VERSION,
                                           models=[{"artifact": {"fileName": "ft.pkl", "downloadUri": {"sha256": sha256}}}])


CATALOG = [custom.ModelManagerSP.ModelBundle(ref="abc", internalName="OTHER")]


def test_unlisted_bundle_is_reset(model_root):
  assert helpers._bundle_needs_reset(bundle("deadbeef"), CATALOG)


def test_custom_bundle_is_kept(model_root):
  assert not helpers._bundle_needs_reset(bundle("cust:ft2"), CATALOG)


def test_custom_bundle_still_needs_its_file(model_root):
  assert helpers._bundle_needs_reset(bundle("cust:ft2", sha256="0" * 64), CATALOG)
  (model_root / "ft.pkl").unlink()
  assert helpers._bundle_needs_reset(bundle("cust:ft2"), CATALOG)
