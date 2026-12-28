# AFB regression tests

From the extracted OpenBVE root on Windows, run:

```powershell
powershell -ExecutionPolicy Bypass -File .\tests\AFB\run-afb-tests.ps1
```

If necessary, use a Visual Studio Developer PowerShell so `csc.exe` is on PATH. The script compiles the actual `AI.AfbPowerManager.cs` with `AfbRegression.cs` into a temporary standalone executable, runs it against `reference_vectors.csv`, and removes the executable. It does not need the OpenBVE solution or NuGet packages.

The CSV contains 9,167 reference steps, calculated by the supplied corrected `afb_controller.py` using the tram precision tuning in the supplied JSON. It covers 40, 100 and 144 Hz samples, acceleration and deceleration, learned uphill/downhill holds, cap changes, stale readings, and unrestricted targets. The native harness checks every output to an absolute tolerance of 1e-8, verifies mutual exclusion and caps, tests notch hysteresis/ceilings, air-brake state mapping, the preview curve, and a simulation-time rewind. Stale-gap recovery deliberately resets history in C#, unlike the Python baseline; the comparison stops before that intentional divergence.

The reference CSV can be regenerated with:

```
python tests/AFB/generate_reference.py PATH_TO_SUPPLIED/afb_controller.py PATH_TO_SUPPLIED/pedal_config.json
```

## Checks actually performed during preparation

- Generated all 9,167 Python reference rows; each was checked for caps and simultaneous traction/braking.
- Executed a mechanical Java adaptation of the new C# core against every reference row, plus 13 adapter checks and three rewind checks. All passed. This is reproducible with `python tests/AFB/verify_numeric_port.py` (requires a JDK and Python; does not compile C#).
- Parsed the MSBuild XML and verified that the existing driver and new AFB source are each included once.
- Checked balanced C# delimiters and the integration's key call sites and lookahead priority returns.
- Ran an exploratory simplified Python train model with the reference controller and the notched adapter's mapping (5 power/8 brake notches, 100 Hz, 0.5 s traction lag, 0.3 s brake lag). At a 40 km/h target it held 39.898–40.076 km/h over the selected level-track window, 40.211–40.383 km/h over the selected +2.5 km/h/s downhill window, and 29.697–30.066 km/h after a target change to 30. This was only an illustrative physics model, not OpenBVE or the native C# controller. It demonstrates that discrete notches and the original brake margin can still lead to small deviations.

## Not executed here

The native C# harness, the full OpenBVE build, route simulation, plugin integration and actual brake/traction physics. The environment had no native C# compiler, and attempts to reach the package repository failed DNS resolution. Run the above native regression test and build/run the game locally. Do not treat the numerical checks as a guarantee of build success or in-game behavior.
