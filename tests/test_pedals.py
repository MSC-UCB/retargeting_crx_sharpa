"""PCsensor events over pipes and pedal-controlled flows with no devices or ROS."""
import fcntl
import os
from pathlib import Path
import threading
import time
from types import SimpleNamespace as NS

import numpy as np
import pytest

from teleoperation import pedals
from teleoperation.bimanual_execution import BimanualExecutionFlow
from test_bimanual_execution import Pipeline, sample


def wait_for(predicate):
    deadline = time.monotonic() + 2
    while not predicate():
        assert time.monotonic() < deadline, 'pedal event not received'
        time.sleep(.005)


def event(code, value=1, kind=1):
    return pedals.EVENT.pack(0, 0, kind, code, value)


@pytest.fixture
def pipe_reader(monkeypatch):
    read, write = os.pipe2(os.O_NONBLOCK)
    real_open = os.open
    monkeypatch.setattr(pedals.os, 'open', lambda path, flags:
                        os.dup(read) if str(path) == '/fake-pedal' else real_open(path, flags))
    grabs = []
    monkeypatch.setattr(fcntl, 'ioctl', lambda fd, code, value: grabs.append(value))
    reader = pedals.PedalInput(paths=['/fake-pedal'])
    events = []
    reader.start(lambda action, reason: events.append((action, reason)))
    yield reader, write, events, grabs
    reader.close()
    os.close(read)
    try:
        os.close(write)
    except OSError:
        pass


def test_actual_pedal_codes_and_no_key_repeat(pipe_reader):
    reader, write, events, grabs = pipe_reader
    os.write(write, event(30, 2) + event(29) + event(29, 0))  # held-at-start and unrelated key
    time.sleep(.025)
    assert not events
    os.write(write, event(30) + event(30, 2) + event(30) + event(30, 0))
    wait_for(lambda: len(events) == 1)
    assert events[0][0] == 'resume'
    os.write(write, event(48) + event(48, 0))
    wait_for(lambda: len(events) == 2)
    assert events[1][0] == 'pause'
    os.write(write, event(46) + event(46, 0))
    wait_for(lambda: len(events) == 3)
    assert events[2][0] == 'exit'
    reader.close()
    assert grabs == [1, 0] and not reader._thread.is_alive()


@pytest.mark.parametrize('codes,expected', [([30, 48], 'pause'), ([30, 48, 46], 'exit')])
def test_stop_priority_over_simultaneous_resume(pipe_reader, codes, expected):
    _, write, events, _ = pipe_reader
    os.write(write, b''.join(event(code) for code in codes))
    wait_for(lambda: events)
    assert [a for a, _ in events] == [expected]


@pytest.mark.parametrize('overflow', [False, True])
def test_input_loss_or_overflow_faults_once(pipe_reader, overflow):
    reader, write, events, _ = pipe_reader
    if overflow:
        os.write(write, event(3, 0, kind=0))
    else:
        os.close(write)
    wait_for(lambda: events)
    assert len(events) == 1 and events[0][0] == 'fault'
    assert reader.error


def test_partial_events_and_duplicate_interfaces(monkeypatch):
    reader = pedals.PedalInput()
    reader._buffers = {1: b'', 2: b''}
    now = [10.]
    monkeypatch.setattr(pedals, 'time', NS(monotonic=lambda: now[0]))
    raw = event(30)
    assert reader._decode(1, raw[:9]) == set()
    assert reader._decode(1, raw[9:]) == {'resume'}
    assert reader._decode(2, raw) == set()
    reader._decode(1, event(30, 0))
    reader._decode(2, event(30, 0))
    assert reader._decode(1, raw + event(30, 0)) == set()  # switch bounce
    now[0] += .16
    assert reader._decode(1, raw) == {'resume'}


def test_missing_device_and_permission_fail_before_thread(monkeypatch):
    with pytest.raises(RuntimeError, match='not found'):
        pedals.PedalInput(paths=[]).start(lambda *_: None)
    def refused(*_):
        raise PermissionError('denied')
    monkeypatch.setattr(pedals.os, 'open', refused)
    reader = pedals.PedalInput(paths=['/fake-pedal'])
    with pytest.raises(RuntimeError, match='permissions'):
        reader.start(lambda *_: None)
    assert reader._thread is None and not reader._fds


def make_flow():
    actions = []
    backend = NS(measured=np.zeros(44), paused=False, stopped=False, ready=True)
    def pause():
        backend.paused = True
        actions.append('pause')
    def resume():
        actions.append('resume')
        backend.paused = not backend.ready
        return backend.ready
    def stop(reason):
        backend.stopped = True
        actions.append('stop')
    def execute(q):
        assert not backend.paused and not backend.stopped
        actions.append('execute')
    backend.pause_tracking, backend.resume_tracking = pause, resume
    backend.request_stop, backend.execute = stop, execute
    backend.get_joint_pos = lambda: backend.measured.copy()
    backend.close = lambda: actions.append('backend_closed')
    reader = NS(start=lambda callback: actions.append('reader_started'),
                close=lambda: actions.append('reader_closed'))
    source = NS(max_age_s=2., close=lambda: actions.append('source_closed'))
    flow = BimanualExecutionFlow(source=source, pipeline=Pipeline(),
                                initial_qpos=np.zeros(44), arm_dofs=(0, 0),
                                backend_factory=lambda: backend, pedals=reader)
    return flow, backend, actions


def start_flow(flow):
    assert flow.step(sample(1)) is None  # fresh tracking while paused
    flow.on_pedal('resume')
    assert flow.step(sample(2)) is None  # reset; acquire a new sample
    assert flow.step(sample(3)) is None  # backend startup; acquire another new sample
    assert flow.step(sample(4)) is not None


def test_start_paused_fresh_press_resume_and_hold():
    flow, backend, actions = make_flow()
    flow.on_pedal('resume')  # pressing before tracking is ready cannot arm later
    assert flow.pedal_paused
    assert flow.step(sample(0)) is None and flow.backend is None
    start_flow(flow)
    assert actions == ['execute']
    epoch = flow._pedal_epoch
    flow.on_pedal('resume')
    assert flow._pedal_epoch == epoch  # A while running is not a recalibration
    flow.on_pedal('pause')
    assert backend.paused
    for n in range(5, 9):
        assert flow.step(sample(n)) is None
    assert actions == ['execute', 'pause']
    backend.measured[:] = .3
    flow.on_pedal('resume')
    assert flow.step(sample(9)) is None
    assert flow.step(sample(10)) is not None
    np.testing.assert_allclose(flow.pipeline.seeds[-2:], .3)


def test_tracking_loss_needs_another_press_and_bad_feedback_refuses_resume():
    flow, backend, actions = make_flow()
    start_flow(flow)
    flow.step(sample(5, complete=False))
    flow.on_pedal('resume')  # still no tracking
    assert flow.pedal_paused
    flow.step(sample(6))
    assert flow.pedal_paused  # restored tracking alone never resumes
    backend.ready = False
    flow.on_pedal('resume')
    assert flow.step(sample(7)) is None and flow.pedal_paused
    backend.ready = True
    flow.step(sample(8))
    assert flow.pedal_paused
    flow.on_pedal('resume')
    flow.step(sample(9, complete=False))  # tracking lost before the resume can commit
    assert flow.pedal_paused


@pytest.mark.parametrize('pause_seconds', [.1, 1., 30.])
@pytest.mark.parametrize('tracking_lost', [False, True])
@pytest.mark.parametrize('feedback_ready', [False, True])
def test_run_loop_resumes_paused_backend_before_watchdog(
        monkeypatch, pause_seconds, tracking_lost, feedback_ready):
    from teleoperation import bimanual_execution

    now = [10.]
    flow, backend, actions = make_flow()
    pressed = False

    def sleep(_):
        nonlocal pressed
        now[0] += .05
        if not pressed:
            pressed = True
            flow.on_pedal('resume')  # Reader callback between main-loop iterations.

    monkeypatch.setattr(bimanual_execution, 'time', NS(
        monotonic=lambda: now[0], sleep=sleep))
    backend.assert_tracking = lambda: backend.ready and not backend.paused
    start_flow(flow)
    if tracking_lost:
        flow.step(sample(5, complete=False))
    else:
        flow.on_pedal('pause')
    now[0] += pause_seconds
    backend.measured[:] = .3
    backend.ready = feedback_ready
    frames = iter(sample(n) for n in range(6, 9))
    flow.source.open = lambda: None
    flow.source.stats = NS(accepted=0)
    flow.source.read = lambda: next(frames)

    flow.run()

    assert actions.count('resume') == 1
    assert actions.count('execute') == 1 + int(feedback_ready)
    if feedback_ready:
        np.testing.assert_allclose(flow.pipeline.seeds[-2:], .3)
    else:
        assert 'feedback not ready; resume refused' in flow.pedal_status
    assert actions[-3:] == ['backend_closed', 'source_closed', 'reader_closed']


@pytest.mark.parametrize('action', ['exit', 'fault'])
def test_exit_and_disconnect_latch_until_restart(action):
    flow, backend, actions = make_flow()
    start_flow(flow)
    cancelled = []
    flow.pair_solver = NS(cancel=lambda: cancelled.append(True))
    flow.on_pedal(action, 'test')
    assert flow._pedal_exit.is_set() and backend.stopped and cancelled
    flow.on_pedal('resume')
    assert flow.step(sample(5)) is None
    assert actions.count('execute') == 1


def test_pause_during_solve_gates_output_and_discards_pre_resume_result():
    flow, backend, actions = make_flow()
    start_flow(flow)
    entered, release = threading.Event(), threading.Event()
    def slow_step(_):
        entered.set()
        assert release.wait(2)
        return NS(qpos=np.ones(44))
    flow.pipeline.step = slow_step
    results = []
    thread = threading.Thread(target=lambda: results.append(flow.step(sample(5))))
    thread.start()
    try:
        assert entered.wait(2)
        flow.on_pedal('pause')
        assert backend.paused  # takes effect while the solve is still blocked
        flow.on_pedal('resume')
        release.set()
        thread.join(2)
        assert not thread.is_alive() and results == [None]
        assert actions.count('execute') == 1
        assert flow._pedal_reset_pending
    finally:
        release.set()
        thread.join(2)


def test_backend_pause_error_latches_session_exit():
    flow, backend, _ = make_flow()
    start_flow(flow)
    def broken():
        raise RuntimeError('feedback failure')
    backend.pause_tracking = broken
    flow.on_pedal('pause')
    assert flow._pedal_exit.is_set() and flow.pedal_paused
    assert 'feedback failure' in flow._pedal_fault


def test_flow_owns_pedal_reader_start_and_cleanup():
    flow, _, actions = make_flow()
    flow.source.open = lambda: actions.append('source_opened')
    flow.source.stats = NS(accepted=0)
    def read():
        flow.on_pedal('exit')
        return sample()
    flow.source.read = read
    flow.run()
    assert actions == ['reader_started', 'source_opened', 'source_closed', 'reader_closed']


@pytest.mark.parametrize('with_arms', [False, True])
def test_cli_refuses_pedals_for_synthetic_input(with_arms):
    from retargeting_apps.sharpa_teleop import main
    with pytest.raises(SystemExit) as info:
        main(['--pedals', '--synthetic-frames', '2'], with_arms=with_arms)
    assert info.value.code == 2
