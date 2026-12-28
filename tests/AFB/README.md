# AFB regression test

On Windows, from the OpenBVE root:

    powershell -ExecutionPolicy Bypass -File .\tests\AFB\run-afb-tests.ps1

It compiles `AI.AfbPowerManager.cs` with `AfbRegression.cs` into a temporary program and runs it against
`reference_vectors.csv`. It does not need the OpenBVE solution or NuGet packages.

The CSV holds 24,669 control steps in 10 scenarios, produced by the Python cruise control's
`afb_controller.py` with its default tuning. Acceleration, throttle, brake and road estimate must match
to 1e-8. The program also checks the notch and air brake adapters, the braking curve, the route braking correction
and a time rewind. Those parts exist only in C#, so they are checked against expected values, not Python.

To regenerate the CSV:

    python tests/AFB/generate_reference.py PATH_TO/cruise_control/afb_controller.py

Last run during preparation: passed, built with .NET 8 and the language level set to C# 5.
The PowerShell script itself was not run.
