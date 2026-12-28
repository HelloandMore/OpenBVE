# OpenBVE — AFB power management integration

## Scope

This is the supplied OpenBVE-clean source tree, with the active `Game.SimpleHumanDriverAI` modified. The supplied externally corrected Python `afb_controller.py` and the **tram, precision-mode** section of `pedal_config.json` were the reference, not any earlier strict or smooth AFB revisions. OpenBVE is a rail simulator, so the tram profile was selected over the bus-specific 56% throttle ceiling and gentler 6 km/h brake denominator.

The existing player autopilot, visible traffic trains and scripted trains that instantiate `SimpleHumanDriverAI` use the new controller. Plugin AI that returns a non-None `AIResponse` remains authoritative. The separate `BogusPretrainAI` (non-visible timetable-following pretrain) is unchanged. Historical/backup AI source directories are also unchanged and are not compiled by the active project.

## Build

1. Extract the full archive into a new directory. The archive has the same root structure as the original source.
2. Open `OpenBVE.sln` in Visual Studio, restore the project's normal dependencies and build the desired configuration using the existing instructions in `Building.md`.
3. The new file is already registered in `source/OpenBVE/OpenBve.csproj`; no additional packages or external runtime dependencies are required by AFB.
4. Use the resulting OpenBVE build, enable the normal built-in AI and test on a familiar route. No additional key, plugin or Python process is required.

If using the smaller overlay archive, extract it over the original OpenBVE-clean source root, accepting replacement of `AI.SimpleHuman.cs` and `OpenBve.csproj`. Keep the original archive as a backup.

## Design

```
Train.CurrentSpeed (m/s) + simulation time
                 |
                 v
AFB speed samples and acceleration estimate (km/h, km/h/s)
                 |
Current route / signal / configured AI limit ----> requested speed
Upcoming positive speed restrictions ------------> temporary lower target
                 |
                 v
AfbPowerManager: proportional + predicted demand + learned holds
                 |
                 v
Continuous normalized traction / brake requests (0..1)
                 |
                 v
Notched-handle adapter OR air-brake pressure feedback
                 |
                 v
Existing public driver handle APIs (not the Actual/Safety fields)
```

The original route planner remains a higher-priority layer. Its station stops, red signals, track ends, buffers, trains ahead, door handling, wheel-slip and toppling reactions are retained. The existing required-deceleration approach branch can still apply an immediate brake notch when the route planner requires it. This intentionally prioritizes stop accuracy and safety over the smoothness of a normal cruise-speed correction. The AFB learns only when it owns the handles; ownership changes reset its learned forces, and it resumes from the existing handle/pressure demand instead of assuming everything is at neutral.

### Normal speed keeping

The exact speed target is the minimum of the train's configured AI limit, current route limit and current signal-section limit. No constant speed reserve is subtracted. Infinite (unrestricted) targets permit traction up to the available cap. The pre-existing timetable lateness bonus (up to 3% over the limit) was removed. The existing personality factor remains in spatial approach decisions, not the normal speed target.

The reference calculations, in km/h and km/h/s, are:

```
error = target - speed
traction_goal = clamp((error - 0.8 * acceleration) / 6 + hold_power)

brake_lead = 0.5 * acceleration
if speed < target: brake_lead = min(brake_lead, 0)
brake_error = speed - target + brake_lead - 0.2
brake_goal = clamp(brake_error / 2 + hold_brake)
```

The learned power and brake holding forces, anti-windup conditions, light-brake threshold, pedal ramp limits, order of integration and arbitration, and speed-sample regression are ported from the supplied Python algorithm. Below the target, positive acceleration does not create an early brake demand; the traction controller manages the approach. Light braking (below 15%) takes power off first. Larger calculated demands can cut traction directly, but there is no unconditional maximum brake on prediction of overspeed. Gas and brake demands remain mutually exclusive.

Sampling runs on every `SimpleHumanDriverAI.Trigger` call, with the same 0.02-second sample-bucketing logic as the Python controller. Normal AFB control runs at every simulation update, with measured simulation-time `dt` (clamped to 0.25 seconds) rather than a fixed FPS assumption. The legacy plugin scheduling intervals remain in effect. Time rewinds and long stale gaps clear the speed history and learned demands. The latter is a deliberate game-lifecycle adaptation, not part of the ordinary Python control law.

### Mapping analog demand to train handles

- **Notched traction and brakes:** normalize against the physical maximum notch, clamp to the driver maximum and the wheel-slip power limit, and apply a +/-0.1-notch hysteresis around rounding boundaries. A zero demand always selects neutral. Commands are sent through `ApplyState` only when the driver handle changes. Real handle delays, brake physics, and plugin safety remain active.
- **Automatic air brakes:** release, lap and service are states, not numerical levels of force. Compare the normalized requested brake against the driver car's measured brake-cylinder/service-pressure ratio; service increases pressure, release reduces it and lap holds it within a 3% pressure band. The actual brake must release before power builds up again. No direct writes to the pressure, acceleration, brake Safety or brake Actual fields are made.
- **Normal coasting:** do not engage the original hold-brake/constant-speed devices merely because both AFB demands are zero; these would add a second, competing regulation mechanism. Boarding/route-specific brake behavior is retained.

### Anticipating lower limits

The original route lookahead is still used. For positive (non-stop) upcoming track or section restrictions it also supplies a smooth temporary AFB target:

```
comfortable_deceleration = min(0.5 m/s^2, 0.30 * full_service_deceleration)
usable_distance = max(0, distance - 1.5 s * current_speed)
preview_speed = sqrt(next_limit^2 + 2 * comfortable_deceleration * usable_distance)
AFB_target = min(current_limit, all preview_speeds)
```

This anticipates the real handle response time without subtracting a permanent speed buffer. All quantities in this calculation are SI units; the resulting target is converted to km/h at the AFB boundary. The original spatial brake-deceleration logic still overrides the AFB when more braking is necessary, and zero-speed stops remain under the original station/signal planner. Positive-preview restrictions remain active until the relevant leading axle passes the event. Reverse-direction speed/signal event distances and the reverse scan boundary were corrected to match the event positions and travel direction. The lookahead's immediate close-obstacle actions now exit `PerformDefault` as well, so they cannot be immediately overwritten by the subsequent emergency release or normal AFB action. The existing train-ahead calculation also handles the case where the remaining distance after its safety shift would be zero or negative.

## Tuning

All reference control-law constants are together in `source/OpenBVE/Game/AI/AI.AfbPowerManager.cs`. These are the supplied tram precision values:

| Constant | Value | Meaning |
|---|---:|---|
| `FullPowerError` | 6.0 | km/h predicted underspeed needed for full proportional power |
| `Ki` | 0.12 | learned traction integration gain |
| `OvershootKiFactor` | 3.0 | faster learned traction unwind during slight overspeed |
| `BrakeUnwindRate` | 0.3 | learned traction unwind during light braking per second |
| `MaxHoldPower` | 0.7 | maximum learned power fraction |
| `IntegralMaxAccel` | 0.5 | steady acceleration bound in km/h/s for learning |
| `LeadTime` | 0.8 s | traction lookahead |
| `PowerRiseRate` | 1.0/s | traction addition rate |
| `PowerFallRate` | 2.0/s | traction reduction rate |
| `BrakeStartMargin` | 0.2 km/h | predicted overspeed before proportional brake starts |
| `FullBrakeOverspeed` | 2.0 km/h | proportional overspeed denominator |
| `BrakeLeadTime` | 0.5 s | braking lookahead at/above the target |
| `BrakeKi` | 0.5 | learned brake integration gain |
| `MaxHoldBrake` | 0.8 | maximum learned brake fraction |
| `BrakeRiseRate` | 4.0/s | brake addition rate |
| `BrakeFallRate` | 3.0/s | brake release rate |
| `AccelWindow` | 0.6 s | acceleration regression window |
| `MinSampleInterval` | 0.02 s | faster samples are merged |
| `StaleTimeout` | 1.0 s | release on missing speed information |
| `LightBrake` | 0.15 | cut traction gradually before light braking |

The notch hysteresis, air-brake pressure deadband and approach curve are **OpenBVE-specific adapter decisions**. No bus boost logic, OCR profile, virtual gamepad or memory polling is needed. There is no `brake_speed_buffer`, artificial 0.5 km/h underspeed, or full-brake emergency guard for normal speed regulation.

## Verification and limitations

See `tests/AFB/README.md` for test instructions, results and limitations. The arithmetic was compared against 9,167 control steps generated from the actual supplied Python controller at 40, 100 and 144 Hz. All five numerical outputs (acceleration, power, brake, learned power, learned brake) matched in a mechanical Java adaptation of the C# core; adapter boundary and time-reset checks also passed. Static integration checks and the project XML check passed. A standalone native C# regression executable can be built with the included PowerShell script.

**The full game and native C# tests have not been compiled or run in the preparation environment.** No .NET/Mono compiler was installed, and package-server DNS resolution failed. The numerical cross-check is not a substitute for compiling the C# or running the game. The core is designed for the existing C# 7.3 / .NET Framework project and uses only standard library APIs.

The actual game uses discrete notches, train-specific nonlinear traction/brake curves, cylinder filling times and plugin safety delays. Thus the original analog AFB response cannot be reproduced perfectly on every train, and brief overspeed or notch cycling can still occur. The supplied Python controller itself permits a small brake margin and does not guarantee zero overspeed. Existing station approach or urgent braking can still be stronger than ordinary AFB braking. Test those paths in-game before changing their tuning further.

Recommended first in-game checks:

- Accelerate to a constant limit on flat track; compare the power and brake handle behavior.
- Hold speed uphill and on a sustained downhill; check whether the learned force stays stable rather than alternating full power and heavy braking.
- Enter a lower speed restriction and watch the earlier target reduction.
- Test station stops, red signal approaches and a train ahead to ensure the original approach controller still takes over.
- Test both a notched brake train and an automatic air-brake train, including delayed brake release.
- Enable a train with plugin AI and verify that the plugin retains priority.

## Files changed

- `source/OpenBVE/Game/AI/AI.SimpleHuman.cs`: active AI integration and route preview/override handling.
- `source/OpenBVE/Game/AI/AI.AfbPowerManager.cs`: new dependency-free C# AFB core and pure adapter functions.
- `source/OpenBVE/OpenBve.csproj`: includes the new file.
- `tests/AFB/`: standalone native C# regression harness, reference data and reproducible numerical cross-check.
- `AFB_IMPLEMENTATION.md`: this guide.

No existing historical AI copies, assets, other projects or train physics modules were modified.
