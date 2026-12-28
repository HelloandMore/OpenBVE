"""Generate C# controller parity fixtures from the supplied working afb_controller.py.
Usage: python generate_reference.py PATH_TO_ORIGINAL_AFB_CONTROLLER [PATH_TO_PEDAL_CONFIG_JSON]
"""
import csv
import importlib.util
import json
import math
from pathlib import Path
import sys

path = Path(sys.argv[1]).resolve()
spec = importlib.util.spec_from_file_location('reference_afb', path)
module = importlib.util.module_from_spec(spec)
sys.modules[spec.name] = module
spec.loader.exec_module(module)
base = module.AFBTuning()
if len(sys.argv) > 2:
    base, unknown = module.AFBTuning.from_overrides(base, json.loads(Path(sys.argv[2]).read_text())['afb_tuning']['tram'])
    assert not unknown, unknown

rows = []
def fixture(name, hz, duration, speed_fn, target_fn, cap_fn=lambda t: 1.0, brake_fn=lambda t: 1.0, omit=lambda t:False):
    afb = module.AFBController(base)
    rows.append(['RESET', name])
    for i in range(round(duration * hz)+1):
        t = i/hz
        v = speed_fn(t)
        target, cap, brake = target_fn(t), cap_fn(t), brake_fn(t)
        read = not omit(t)
        if read:
            afb.add_sample(v, now=t)
        res = afb.step(target, throttle_cap=cap, brake_cap=brake, now=t)
        assert 0 <= res.throttle <= cap+1e-10 and 0 <= res.brake <= brake+1e-10
        assert not (res.throttle > 0 and res.brake > 0)
        rows.append(['STEP', t, v if read else '', target, cap, brake, afb.accel, res.throttle, res.brake, res.hold_power, res.hold_brake])

for hz in (40, 100, 144):
    fixture(f'runup_and_target_changes_{hz}hz', hz, 20,
            lambda t: min(40, 3*t) if t < 14 else 40 - min(10, (t-14)*3),
            lambda t: 40 if t < 14 else 30)
fixture('steady_uphill_learning', 100, 12, lambda t: 39.5 + 0.03*math.sin(t), lambda t: 40)
fixture('steady_downhill_learning', 100, 12, lambda t: 40.55 + 0.03*math.sin(t), lambda t: 40)
fixture('brake_and_traction_caps', 100, 8, lambda t: 35 if t < 4 else 42,
        lambda t: 40, lambda t: 0.56 if t < 2 else 1.0, lambda t: 0.4)
# Stop before recovery: the C# port intentionally clears old history on a long stale gap,
# whereas the Python reference keeps it. The standalone C# test separately checks resets.
fixture('stale_reading', 40, 3.975, lambda t: 40.4, lambda t: 40, omit=lambda t: 2<t<4)
fixture('unlimited_target', 40, 3, lambda t: 30+t, lambda t: math.inf)
with (Path(__file__).parent/'reference_vectors.csv').open('w',newline='') as f:
    csv.writer(f).writerows(rows)
print(f'Generated {sum(r[0]=="STEP" for r in rows)} reference control steps in {sum(r[0]=="RESET" for r in rows)} scenarios')
