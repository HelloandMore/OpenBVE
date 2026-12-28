# OpenBVE: AFB power management in the AI driver

## Scope

The built-in driver `Game.SimpleHumanDriverAI` uses one AFB controller for power and brake, both to hold
the set speed and to brake for the route (stations, red signals, lower limits, buffers, track end,
trains ahead). Plugin AI that returns a response other than `None` still has priority.
`BogusPretrainAI` is unchanged. `AI.AfbController.cs` is in the folder but is not compiled by
`OpenBve.csproj`; this work does not touch it.

Files:

- `source/OpenBVE/Game/AI/AI.AfbPowerManager.cs`: the controller. No game dependencies.
- `source/OpenBVE/Game/AI/AI.SimpleHuman.cs`: the route scan and the connection to the train's handles.

## Speed keeping

The controller is the one of the Python cruise control. Units are km/h and km/h/s.

    wanted = response * (set speed - speed), or what the route asks for if that is lower
    road   = measured acceleration - what the motors and brakes are doing
    effort = wanted - road              (one signed value: above 0 is power, below 0 is brake)

- `road` covers gradient, curve drag, rolling resistance and any error in the assumed strengths.
  It is measured again all the time. Nothing accumulates the speed error, so nothing learned uphill
  is carried onto the flat.
- "What the motors and brakes are doing" is read from the train: the motors' current acceleration and
  the driver car's brake cylinder pressure. Brake filling time and power ramp are therefore included.
- A guard reacts more firmly if the speed is off the set speed and not coming back.
- On a downhill approach the road is learned before the set speed is reached, so braking starts
  before the speed runs past it.

## Braking

**Station stops, red signals, buffers, track end and trains ahead** use the original braking logic:
it compares the deceleration still needed with the deceleration of the train and steps the brake
handle up or down. While it is braking, the AFB is not in control. It takes over again from whatever
the train is doing when the braking ends.

**Lower speed limits** (track limits and signals that restrict without blocking) are braked for by the
AFB. Each one goes through `Constrain(speed there, distance)`, which gives the highest acceleration
allowed right now, from a braking curve:

    usable   = distance - reaction time * speed
    envelope = sqrt(speed there² + 2 * plan deceleration * usable)

The plan deceleration is `PlanFraction` times the usable braking of the train: the deceleration curve,
limited to `motorDeceleration` if the train has electric braking, less the downhill gradient that the
AFB has measured. While braking, the controller closes the loop on the train's real deceleration, so a
weak or slow brake gets more of the handle.

If the original stop braking has the handles and a lower limit needs more braking than the stop does,
it brakes for the limit.

## Settings

At the top of the lower-limit braking section in `AI.SimpleHuman.cs`. They do **not** affect braking
for stops or red signals.

| Constant | Value | Meaning |
|---|---:|---|
| `PlanFraction` | 0.8 | share of the usable braking used for planning. Higher = later and harder |
| `BrakeReactionTime` | 2.0 s | time allowed for the brakes to act |
| `CurveGain` | 0.5 /s | how firmly the braking curve is followed |

The controller's settings are in `AfbTuning` (`AI.AfbPowerManager.cs`), with the defaults of the Python
version. `ApplyAfb` sets these for each train on every update, so change them there and not in the
defaults: `GasStrength`, `BrakeStrength`, `Response` (0.4), `GuardGain` (0.5), `GuardMargin` (1.0),
`ActuatorLag` (0.1), `MaxDecel`, `JerkUp`, `JerkDown`. `RouteKp` (0.5) and `RouteKi` (1.0) are only in
`AfbTuning`.

## Handles

- Notched handles: the demand (0 to 1) is rounded to a notch with 0.2 notch hysteresis, limited by the
  driver maximum and the wheel slip limit.
- Automatic air brake: release, lap and service, chosen from the cylinder pressure.
- When something else has had the handles (doors, safety system, emergency), the controller carries on
  from what the train is doing at that moment.

## Tests

- `tests/AFB/`: compares the C# controller with the Python one.
- `tools/AfbHarness/`: runs the whole driver against simulated trains.

Neither is a test in the real game.
