AFB AI TEST HARNESS
===================
Runs the real SimpleHumanDriverAI against a simulated train, route and station and prints
one RESULT line per run. Not part of the game build: it needs the .NET 8 SDK and uses
stand-ins (Stubs.cs) for the game API. The simulated trains are synthetic (an 8-notch EMU,
a heavy 5-notch loco with slow brakes, an air brake EMU); they say nothing about your
own trains, but they show whether the control logic is stable and how it compares with
the old driver.

Run the PATCHED driver (the one in source/):
    dotnet run -c Release

Run the ORIGINAL driver for comparison (kept in reference/):
    dotnet run -c Release -p:AiFile=reference/AI.SimpleHuman.pre_afb.cs -p:WithAfb=false

Options (after "--"):
    -s=ABCD       scenarios: A hold 80, B gradients, C limit drop/raise, D station stop,
                  E single handle train, F no speed limit, G wheelslip
    -p=EMU        only one train (EMU, Loco, AirEMU, EMU-single, EMU-slippery, EMU-nolimit)
    -dt=0.033     frame time in seconds (default 0.02)
    -t=EMUD       print a time series for one run (train name + scenario letter)
    FullPowerError=5 LeadTime=1.2    override AfbTuning values (patched driver only)

Example:   dotnet run -c Release -- -s=D -p=EMU -t=EMUD FullBrakeOverspeed=3
