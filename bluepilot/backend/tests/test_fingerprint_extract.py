"""Characterization tests for the portal's fingerprint extraction (routes/processing.py).

Both sources must produce the same dict: the live CarParams cached in Params (current route)
and the carParams message in a segment's log.
"""
import unittest
import tempfile
from pathlib import Path
from unittest import mock
import openpilot.cereal.messaging as messaging
import openpilot.common.params as params_mod
import openpilot.tools.lib.logreader as logreader_mod

from bluepilot.backend.routes import processing

FW = [
  ('eps', b'LJ8C-14D003-AE\x00\x00'),          # printable Ford part number (NULs stripped)
  ('abs', bytes(range(40))),                    # binary: first 16 bytes as hex
  ('fwdCamera', b''),                           # empty
]


def fill(cp, source='fw', fuzzy=True):
  cp.carFingerprint = 'FORD_MUSTANG_MACH_E_MK1'
  cp.carVin = '3FMTK3SS9MMXXXXXX'
  cp.brand = 'ford'
  cp.fuzzyFingerprint = fuzzy
  cp.fingerprintSource = source
  fws = cp.init('carFw', len(FW))
  for f, (ecu, ver) in zip(fws, FW, strict=True):
    f.ecu = ecu
    f.fwVersion = ver
  return cp


def car_params_msg(source='fw', fuzzy=True):
  m = messaging.new_message('carParams')
  fill(m.carParams, source, fuzzy)
  return m


EXPECTED = {
  'carFingerprint': 'FORD_MUSTANG_MACH_E_MK1',
  'carVin': '3FMTK3SS9MMXXXXXX',
  'brand': 'ford',
  'fingerprintSource': 'fw',
  'fuzzyFingerprint': True,
  'firmwareVersions': [
    {'ecu': 'eps', 'version': 'LJ8C-14D003-AE'},
    {'ecu': 'abs', 'version': bytes(range(16)).hex()},
    {'ecu': 'fwdCamera', 'version': ''},
  ],
}


class FakeParams:
  def __init__(self, values):
    self.values = values

  def get(self, key, block=False):
    return self.values.get(key)


class TestFingerprintExtract(unittest.TestCase):
  def make_tmp(self):
    tmp = tempfile.TemporaryDirectory()
    self.addCleanup(tmp.cleanup)
    return Path(tmp.name)

  def patch(self, *args, **kw):
    p = mock.patch.object(*args, **kw)
    p.start()
    self.addCleanup(p.stop)

  def setUp(self):
    self.tmp_path = self.make_tmp()

  def segment(self, msgs, log_name='rlog.zst', params=None):
    d = self.tmp_path / '00000511--625a4ca2e7--0'
    d.mkdir(exist_ok=True)
    (d / log_name).write_bytes(b'')
    self.patch(logreader_mod, 'LogReader', lambda p: iter([m.as_reader() for m in msgs]))
    self.patch(params_mod, 'Params', lambda: FakeParams(params or {}))
    return str(d)

  def test_from_log(self):
    path = self.segment([messaging.new_message('carState'), car_params_msg()])
    assert processing.extract_fingerprint_from_segment(path) == EXPECTED

  def test_from_cached_car_params_for_current_route(self):
    from opendbc.car.structs import car
    cp_bytes = fill(car.CarParams.new_message()).to_bytes()  # how the device stores the CarParams param
    path = self.segment([], params={'CurrentRoute': '00000511--625a4ca2e7', 'CarParams': cp_bytes})
    assert processing.extract_fingerprint_from_segment(path) == EXPECTED

  def test_fingerprint_sources(self):
    for source in ['can', 'fixed']:
      with self.subTest(source=source):
        path = self.segment([car_params_msg(source=source, fuzzy=False)])
        out = processing.extract_fingerprint_from_segment(path)
        assert out['fingerprintSource'] == source and out['fuzzyFingerprint'] is False

  def test_no_car_params_or_no_log(self):
    assert processing.extract_fingerprint_from_segment(self.segment([messaging.new_message('carState')])) is None
    empty = self.tmp_path / 'empty'
    empty.mkdir()
    assert processing.extract_fingerprint_from_segment(str(empty)) is None


if __name__ == "__main__":
  unittest.main()
