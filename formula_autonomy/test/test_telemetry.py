import csv

from formula_autonomy.telemetry import FIELDS, TelemetryRecorder


def test_recorder_disabled_is_noop():
    rec = TelemetryRecorder('')
    rec.record(t=1.0)
    rec.close()
    assert not rec.enabled


def test_recorder_writes_header_and_rows(tmp_path):
    p = tmp_path / 'tel.csv'
    rec = TelemetryRecorder(str(p), flush_every=1)
    rec.record(t=0.0, x=1.0, mode='RECONHECIMENTO')
    rec.record(t=0.033, x=1.1, mode='RECONHECIMENTO', kappa_real='')
    rec.close()
    rows = list(csv.DictReader(open(p)))
    assert list(rows[0].keys()) == FIELDS
    assert len(rows) == 2 and rows[1]['x'] == '1.1' and rows[0]['delta_cmd'] == ''
