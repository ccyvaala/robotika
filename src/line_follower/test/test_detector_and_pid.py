from line_follower.detector_core import IRLineAnalyzer
from line_follower.pid_core import PIDCore


def test_reactive_states():
    analyzer = IRLineAnalyzer(stop_confirm_ticks=5, gap_bridge_ticks=10)
    # Di dalam kotak START
    assert analyzer.update([1, 1, 1, 1, 1]) == ('START', 0.0)
    # Mengikuti garis lurus selama 25 tick hingga melewati START
    for _ in range(25):
        state, err = analyzer.update([0, 0, 1, 0, 0])
    assert state == 'FOLLOW' and err == 0.0
    # Melewati garis putus-putus
    assert analyzer.update([0, 0, 0, 0, 0]) == ('GAP', 0.0)
    # Masuk lingkaran STOP
    for _ in range(5):
        state, _ = analyzer.update([1, 1, 1, 1, 1])
    assert state == 'STOP'


def test_pid_output():
    pid = PIDCore(kp=2.0, ki=0.0, kd=0.0, max_out=5.0)
    assert pid.compute(1.0, 0.05) == 2.0
