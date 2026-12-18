import time
from wpilib.simulation import pauseTiming, resumeTiming, stepTiming


def test_benchmark_500_frames(control):
    pauseTiming()
    with control.run_robot():
        control.step_timing(seconds=0.1, autonomous=False, enabled=True)
        
        t0 = time.perf_counter()
        for i in range(500):
            stepTiming(0.02)
            if i % 10 == 0:
                print(f"{i // 5}%")
        t1 = time.perf_counter()
        
        print(f"Time for 500 frames = {t1 - t0:.4f}s, time per frame ="
              f" {(t1 - t0) / 500:.6f}s")
    resumeTiming()
