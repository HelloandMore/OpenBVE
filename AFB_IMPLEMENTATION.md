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

## Braking for the route

Every restriction goes through `Constrain(speed there, distance)`, which gives the highest
acceleration allowed right now, from a braking curve:

    usable   = distance - reaction time * speed
    envelope = sqrt(speed there² + 2 * plan deceleration * usable)

The lowest result of all restrictions is passed to the controller, which takes the lower of that and
what the set speed asks for. While braking for the route, power is not used.

The plan deceleration is `PlanFraction` (0.5) times the train's full service braking. If the train is
late, the value asked for rises by itself, up to full service braking. The emergency brake remains
the last resort.

| Restriction | Aimed at |
|---|---|
| Lower speed limit, restrictive signal | that speed at the sign or signal |
| Red signal | 35 m before it (less in the cases the old driver already treated differently) |
| Station stop | the stop point |
| Request stop that is passed | the speed from which a stop would take the last 25 m |
| Track end | 10 m before it |
| Buffer | 8 m before it |
| Train ahead | 7.5 m + 1 s of travel before it |

The close-range emergency actions for buffers and trains are unchanged.

## Settings

At the top of the route braking section in `AI.SimpleHuman.cs`:

| Constant | Value | Meaning |
|---|---:|---|
| `PlanFraction` | 0.5 | share of full service braking used for planning. Higher = later and harder |
| `BrakeReactionTime` | 1.0 s | time allowed for the brakes to act |
| `CurveGain` | 0.5 /s | how firmly the braking curve is followed |

The controller's settings are in `AfbTuning` (`AI.AfbPowerManager.cs`), with the defaults of the Python
version. `ApplyAfb` sets these for each train on every update, so change them there and not in the
defaults: `GasStrength`, `BrakeStrength`, `Response` (0.4), `GuardGain` (0.5), `GuardMargin` (1.0),
`ActuatorLag` (0.1), `MaxDecel`, `JerkUp`, `JerkDown`.

## Changes in behaviour

- The separate route braking code, which moved the brake handle on its own, is gone.
- The stop emergency brake now ignores speeds under 1 m/s (3.6 km/h) instead of 0.15 m/s, unless it
  is already applied. Without this, a train creeping the last metre could be stopped by the emergency
  brake.
- The small random "personality" factor that shifted braking points is gone.
- The hold brake is no longer applied while braking for the route.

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
