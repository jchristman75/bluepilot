"""GPS route metrics (routes/processing.py) read the GPS the device actually logs.

comma four (u-blox) logs gpsLocationExternal only; qcom devices log gpsLocation.
Reading just gpsLocation meant no GPS metrics, ever, on a comma four.
"""
import unittest
import tempfile
from pathlib import Path
from unittest import mock
from openpilot.bluepilot.tests.bp_approx import approx
import openpilot.cereal.messaging as messaging
import openpilot.tools.lib.logreader as logreader_mod

from bluepilot.backend.routes import processing


def gps(service, lat, lon, speed):
  m = messaging.new_message(service)
  g = getattr(m, service)
  g.latitude, g.longitude, g.speed = lat, lon, speed
  return m.as_reader()


class TestGpsMetrics(unittest.TestCase):
  def make_tmp(self):
    tmp = tempfile.TemporaryDirectory()
    self.addCleanup(tmp.cleanup)
    return Path(tmp.name)

  def patch(self, *args, **kw):
    p = mock.patch.object(*args, **kw)
    p.start()
    self.addCleanup(p.stop)

  def segment(self, msgs):
    tmp_path = self.make_tmp()
    (tmp_path / 'qlog.zst').write_bytes(b'')
    self.patch(logreader_mod, 'LogReader', lambda p: iter(msgs))
    return str(tmp_path)

  def test_reads_either_gps_service(self):
    for service in ['gpsLocationExternal', 'gpsLocation']:
      with self.subTest(service=service):
        path = self.segment([gps(service, 42.0, -83.0, 10.0), gps(service, 42.001, -83.0, 12.0), gps(service, 0.0, 0.0, 0.0)])
        m = processing.extract_gps_metrics_from_segment(path)
        assert m is not None and m['gps_count'] == 2                 # the 0,0 (no fix) sample is skipped
        assert m['distance_meters'] == approx(111.2, abs=0.5)  # 0.001 deg of latitude
        assert m['avg_speed_ms'] == approx(11.0) and m['max_speed_ms'] == approx(12.0)

  def test_no_fix_means_no_metrics(self):
    assert processing.extract_gps_metrics_from_segment(self.segment([gps('gpsLocationExternal', 0.0, 0.0, 0.0)])) is None


if __name__ == "__main__":
  unittest.main()
