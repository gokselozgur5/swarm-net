import math
from swarm_net.buzzer_tone_queue import BuzzerToneQueue, TonePriority, ToneStep


def test_invalid_inputs_rejected() -> None:
    q = BuzzerToneQueue(max_queue_len=4)
    assert not q.enqueue(TonePriority.NORMAL, ToneStep(freq_hz=440.0, duration_ms=0.0))
    assert not q.enqueue(TonePriority.NORMAL, ToneStep(freq_hz=-10.0, duration_ms=50.0))
    assert not q.enqueue(TonePriority.NORMAL, ToneStep(freq_hz=math.nan, duration_ms=50.0))
    assert q.step(-5.0) is None
    assert q.step(math.nan) is None


def test_melody_sequence_and_timing() -> None:
    q = BuzzerToneQueue(max_queue_len=4)
    assert q.enqueue(TonePriority.NORMAL, ToneStep(freq_hz=440.0, duration_ms=100.0))
    assert q.enqueue(TonePriority.NORMAL, ToneStep(freq_hz=880.0, duration_ms=50.0))
    assert q.active_freq_hz() == 440.0
    assert q.step(60.0) == 440.0
    assert q.step(40.0) == 880.0
    assert q.step(50.0) is None


def test_alarm_preempts_normal_melody() -> None:
    q = BuzzerToneQueue(max_queue_len=4)
    assert q.enqueue(TonePriority.NORMAL, ToneStep(freq_hz=440.0, duration_ms=200.0))
    assert q.enqueue(TonePriority.HIGH, ToneStep(freq_hz=660.0, duration_ms=100.0))
    assert q.enqueue(TonePriority.ALARM, ToneStep(freq_hz=2000.0, duration_ms=80.0))
    assert q.active_freq_hz() == 2000.0
    assert q.pending_len() == 0
    assert q.step(80.0) is None
