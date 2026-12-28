"""Generate C# controller parity fixtures from the Python cruise control's afb_controller.py.
Usage: python generate_reference.py PATH_TO/cruise_control/afb_controller.py

Each scenario runs the Python controller against a small vehicle model, so that slope estimation,
set speed changes, downhill approaches, pedal caps and missing readings are all exercised.
"""
import csv
import importlib.util
import random
from pathlib import Path
import sys

path = Path(sys.argv[1]).resolve()
spec = importlib.util.spec_from_file_location('reference_afb', path)
module = importlib.util.module_from_spec(spec)
sys.modules[spec.name] = module
spec.loader.exec_module(module)

rows = []


def fixture(name, hz, duration, target, grade=lambda t: 0.0, start=0.0, cap=lambda t: 1.0,
            brake_cap=lambda t: 1.0, omit=lambda t: False, gas=4.5, brake=7.0, lag=0.3, noise=0.0):
    afb = module.AFBController(module.AFBTuning())
    rnd = random.Random(1)
    speed, throttle, braking, dt = start, 0.0, 0.0, 1.0 / hz
    rows.append(['RESET', name])
    for i in range(int(round(duration * hz)) + 1):
        t = i * dt
        read = not omit(t)
        measured = speed + rnd.gauss(0.0, noise) if read else ''
        if read:
            afb.add_sample(measured, now=t)
        r = afb.step(target(t), throttle_cap=cap(t), brake_cap=brake_cap(t), now=t)
        assert not (r.throttle > 0 and r.brake > 0)
        rows.append(['STEP', t, measured, target(t), cap(t), brake_cap(t), afb.accel, r.throttle, r.brake, r.road])
        throttle += (r.throttle - throttle) * dt / (lag + dt)
        braking += (r.brake - braking) * dt / (lag + dt)
        a = gas * throttle + grade(t) - (0.1 + 0.004 * speed if speed > 0 else 0.0)
        if speed > 0:
            a -= brake * braking
        speed = max(0.0, speed + a * dt)


for hz in (40, 100, 144):
    fixture(f'run_up_and_target_changes_{hz}hz', hz, 30, lambda t: 40 if t < 15 else 25)
fixture('downhill_approach', 100, 20, lambda t: 30, grade=lambda t: 1.77, start=18)
fixture('downhill_starts_and_ends', 100, 45, lambda t: 30, grade=lambda t: 1.77 if 10 < t < 25 else 0.0, start=30)
fixture('uphill_then_flat', 100, 40, lambda t: 50, grade=lambda t: -2.0 if t < 20 else 0.0, start=50)
fixture('noisy_readings', 100, 30, lambda t: 30, start=10, noise=0.05, lag=0.5, gas=2.5)
fixture('pedal_caps', 100, 20, lambda t: 40 if t < 10 else 10, cap=lambda t: 0.56, brake_cap=lambda t: 0.4)
fixture('missing_readings', 40, 3.975, lambda t: 40, start=38, omit=lambda t: 2 < t < 4)
fixture('very_high_set_speed', 40, 12, lambda t: 1000.0, start=30)

with (Path(__file__).parent / 'reference_vectors.csv').open('w', newline='') as f:
    csv.writer(f).writerows(rows)
print(f'Generated {sum(r[0] == "STEP" for r in rows)} reference control steps in {sum(r[0] == "RESET" for r in rows)} scenarios')
