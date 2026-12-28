AFB AI TEST HARNESS
===================
Runs the real SimpleHumanDriverAI against simulated trains, signals and stations and prints one line
per run. Not part of the game build: it needs the .NET 8 SDK and uses stand-ins (Stubs.cs) for the
game API. The trains are synthetic (an 8-notch EMU, a heavy 5-notch loco with slow brakes, an air
brake EMU), so the numbers say nothing exact about your trains.

    dotnet run -c Release                      all scenarios
    dotnet run -c Release -- -game             1296 runs with the brake physics of the game
    dotnet run -c Release -- -game -hard       the same under harsher conditions
    dotnet run -c Release -- -stress           360 runs with random trains, gradients and approaches
    dotnet run -c Release -- -t=EMU:station    time series of one run

Environment variable SHOW=1 lists the failing runs of -stress and -game.
The -game trains copy the electric command brake of TrainManager (cylinder filling, electric braking,
lock-out valve, delay filling) and are the better guide for braking; the others have simple brakes.

To compare with another version of the driver, put its AI.SimpleHuman.cs and AI.AfbPowerManager.cs in
a folder and add -p:AiDir=<folder>. It has to compile against Stubs.cs.

Columns: maxDec = strongest deceleration (m/s²), over = speed above the limit (km/h),
stopErr = stopping error at the station (m), stopGap = distance left before a red signal (m),
go = seconds to get moving after green, atSign = speed at a limit sign minus the limit (km/h),
eb = seconds of emergency brake, P / B = number of power / brake handle movements.
jerk = strongest change of deceleration (m/s³), arrived = seconds until standing at the station,
toLimit = seconds from the green signal or departure until back near the speed limit,
brakeFrom = distance before the limit sign where braking began (m), creeps = extra starts while
waiting at red, minKmh = lowest speed when the signal turned green on the approach.
