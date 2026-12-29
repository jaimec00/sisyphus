# Copyright (c) 2026 Jaime C.
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""Unit tests for ``robot_mcp --backend ros`` option and lifecycle wiring (#190)."""

from mcp.client import Client
from mcp_fixtures import payload
import pytest
from robot_backends import MockBackend
from robot_mcp import server as srv
from robot_mcp.server import (
    BACKEND_ENV,
    backend_from_options,
    BACKENDS,
    build_server,
    parse_args,
    run_stdio,
)
from robot_safety import SafetyLimits


class _FakeRuntime:
    def __init__(self):
        self.closed = 0

    def close(self):
        self.closed += 1


def test_backend_flag_accepts_ros_and_env_and_rejects_world_files(monkeypatch, tmp_path):
    monkeypatch.delenv(BACKEND_ENV, raising=False)
    assert parse_args(['--backend', 'ros']).backend == 'ros'

    monkeypatch.setenv(BACKEND_ENV, 'ros')
    assert parse_args([]).backend == 'ros'
    # Explicit flag beats env var.
    assert parse_args(['--backend', 'mock']).backend == 'mock'

    with pytest.raises(SystemExit):
        parse_args(['--backend', 'ros', '--world-state', str(tmp_path / 'w.json')])
    with pytest.raises(SystemExit):
        parse_args(['--backend', 'ros', '--world-seed', str(tmp_path / 's.json')])
    with pytest.raises(ValueError, match='ros'):
        backend_from_options(None, None, backend='ros')


def test_backends_tuple_and_default_mock_unchanged(monkeypatch):
    monkeypatch.delenv(BACKEND_ENV, raising=False)
    assert 'ros' in BACKENDS and 'mock' in BACKENDS and 'mujoco' in BACKENDS
    args = parse_args([])
    assert args.backend is None  # historical no-flag default preserved
    assert backend_from_options(None, None, backend=args.backend) is None


def test_default_build_server_never_calls_ros_factory(monkeypatch):
    def _forbidden():
        raise AssertionError('ROS runtime must not be built for default server')

    monkeypatch.setattr(srv, '_make_ros_backend_and_runtime', _forbidden)
    server = build_server()
    assert server is not None


@pytest.mark.anyio
async def test_allow_reset_false_refuses_reset_over_mcp_without_touching_backend():
    backend = MockBackend()
    calls = {'reset': 0}
    orig_reset = backend.reset

    def counting_reset():
        calls['reset'] += 1
        return orig_reset()

    backend.reset = counting_reset
    server = build_server(backend, allow_reset=False)
    async with Client(server) as client:
        denied = await client.call_tool('reset', {})
        body = payload(denied)
        obs = payload(await client.call_tool('get_observation', {}))

    assert denied.is_error is True
    assert body['error'] == 'reset_disabled'
    assert calls['reset'] == 0
    assert 'robot' in obs


@pytest.mark.anyio
async def test_run_stdio_forwards_allow_reset_false_to_build_server(monkeypatch):
    seen = {}

    class _FakeServerObj:
        def create_initialization_options(self):
            return {}

        async def run(self, read_stream, write_stream, opts):
            seen['ran'] = True

    def fake_build(backend, safety, *, allow_reset):
        seen['allow_reset'] = allow_reset
        seen['backend'] = backend
        return _FakeServerObj()

    class _FakeStdio:
        async def __aenter__(self):
            return ('read', 'write')

        async def __aexit__(self, *exc):
            return False

    monkeypatch.setattr(srv, 'build_server', fake_build)
    monkeypatch.setattr(srv, 'stdio_server', lambda: _FakeStdio())

    marker = object()
    await run_stdio(marker, allow_reset=False)
    assert seen == {'allow_reset': False, 'backend': marker, 'ran': True}


def test_main_ros_uses_allow_reset_false_and_closes_runtime(monkeypatch):
    fake_backend = object()
    fake_rt = _FakeRuntime()
    captured = []

    monkeypatch.setattr(
        srv, '_make_ros_backend_and_runtime',
        lambda: (fake_backend, fake_rt))
    monkeypatch.setattr(srv.anyio, 'run', lambda fn: captured.append(fn))

    srv.main(['--backend', 'ros'])
    assert len(captured) == 1
    call = captured[0]
    assert call.func is run_stdio
    assert call.args == (fake_backend,)
    assert call.keywords == {'allow_reset': False}
    assert fake_rt.closed == 1


def test_main_ros_closes_runtime_even_when_serving_raises(monkeypatch):
    fake_backend = object()
    fake_rt = _FakeRuntime()

    monkeypatch.setattr(
        srv, '_make_ros_backend_and_runtime',
        lambda: (fake_backend, fake_rt))

    def _boom(fn):
        raise RuntimeError('stdio transport failed')

    monkeypatch.setattr(srv.anyio, 'run', _boom)
    with pytest.raises(RuntimeError, match='stdio transport failed'):
        srv.main(['--backend', 'ros'])
    assert fake_rt.closed == 1


def test_main_mock_keeps_allow_reset_true_and_never_touches_ros_runtime(monkeypatch):
    captured = []

    def _forbidden():
        raise AssertionError('mock main must not build a ROS runtime')

    monkeypatch.setattr(srv, '_make_ros_backend_and_runtime', _forbidden)
    monkeypatch.setattr(srv.anyio, 'run', lambda fn: captured.append(fn))

    srv.main(['--backend', 'mock'])
    assert len(captured) == 1
    assert captured[0].args == (None,)  # None = fresh in-memory MockBackend
    assert captured[0].keywords == {'allow_reset': True}


def test_ros_factory_passes_safety_column_limits_and_keeps_grasp_bridge_off(monkeypatch):
    import sys
    import types

    calls = {}

    def fake_make_ros_backend(*, column_limits, grasp_place_enabled,
                              grasp_place_timeout_s):
        calls['limits'] = column_limits
        calls['gpp'] = grasp_place_enabled
        calls['gpp_timeout'] = grasp_place_timeout_s
        return object(), object()

    fake_mod = types.ModuleType('robot_ros_backend.runtime')
    fake_mod.make_ros_backend = fake_make_ros_backend
    monkeypatch.setitem(sys.modules, 'robot_ros_backend.runtime', fake_mod)

    srv._make_ros_backend_and_runtime()
    col = SafetyLimits.defaults().column
    assert calls['limits'] == (col.min_height, col.max_height)
    # Standalone Grasp lacks a place target and Place lacks object_id; PickAndPlace
    # is one atomic chore, so standalone grasp/place must NOT call it blindly.
    assert calls['gpp'] is False
    assert calls['gpp_timeout'] == 480.0
