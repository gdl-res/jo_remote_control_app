import json
import logging

import pytest

fastapi = pytest.importorskip('fastapi')
from fastapi.testclient import TestClient  # noqa: E402

from jo_operator import logs  # noqa: E402
from jo_operator.server import create_app  # noqa: E402
from jo_operator.sim_backend import SimBackend  # noqa: E402


@pytest.fixture
def logfile(tmp_path):
    fh = logging.FileHandler(tmp_path / 'jo_operator.log')
    fh.setFormatter(logs.JsonFormatter())
    logs.log.addHandler(fh)
    yield tmp_path / 'jo_operator.log'
    logs.log.removeHandler(fh)


def entries(path):
    return [json.loads(line) for line in path.read_text().splitlines()]


def test_browser_errors_server_errors_and_safe_stops_are_logged(logfile):
    backend = SimBackend('missions')
    app = create_app(backend)

    @app.get('/boom')
    def boom():
        raise ValueError('test failure')

    c = TestClient(app, raise_server_exceptions=False)
    assert c.post('/api/client_log', json={'client_id': 'A', 'message': 'TypeError: x', 'kind': 'js_error',
                                           'stack': 'at render'}).json() == {'ok': True}
    r = c.get('/boom')
    assert r.status_code == 500 and not r.json()['ok']
    backend.controller._safe_stop('prova')
    e = entries(logfile)
    browser = [x for x in e if x['source'] == 'browser']
    assert browser and browser[0]['msg'] == 'TypeError: x' and browser[0]['level'] == 'ERROR'
    assert any(x['level'] == 'ERROR' and 'ValueError: test failure' in x.get('traceback', '') for x in e)
    assert any(x['msg'] == 'SAFE_STOP' and x['reason'] == 'prova' for x in e)


def test_client_log_is_rate_limited(logfile):
    c = TestClient(create_app(SimBackend('missions')))
    oks = [c.post('/api/client_log', json={'client_id': 'B', 'message': f'm{i}'}).json()['ok'] for i in range(40)]
    assert oks.count(True) == 30
