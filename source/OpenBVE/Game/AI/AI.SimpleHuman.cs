using System;
using OpenBveApi.Interface;
using OpenBveApi.Routes;
using OpenBveApi.Runtime;
using OpenBveApi.Trains;
using RouteManager2.Events;
using TrainManager.Car;
using TrainManager.Handles;
using TrainManager.Trains;

namespace OpenBve
{
	internal static partial class Game
	{
		/// <summary>This class forms an AI representation of a simple human driver</summary>
		internal class SimpleHumanDriverAI : GeneralAI
		{
			/// <summary>The time last processed, in seconds since midnight</summary>
			private double TimeLastProcessed;
			/// <summary>The processing interval in seconds</summary>
			private double CurrentInterval;
			/// <summary>The last notch at which wheelslip was observed</summary>
			private int PowerNotchAtWhichWheelSlipIsObserved;
			/// <summary>The time when wheelslip was last detected, used for automatic retry</summary>
			private double TimeLastWheelSlipDetected = -1.0;
			/// <summary>The AI speed limit (if set by routefile)</summary>
			private readonly double SpeedLimit;
			/// <summary>Holds a reference to the train the AI is driving</summary>
			private readonly TrainBase Train;
			/// <summary>The index to the first motor car, if the driver car is not a motor car</summary>
			private readonly int MotorCar;
			// functions
			internal SimpleHumanDriverAI(TrainBase train, double Limit)
			{
				this.Train = train;
				this.TimeLastProcessed = 0.0;
				this.CurrentInterval = 0.0;
				this.PowerNotchAtWhichWheelSlipIsObserved = Train.Handles.Power.MaximumNotch + 1;
				this.SpeedLimit = Limit;
				MotorCar = train.DriverCar;
				if (!train.Cars[train.DriverCar].TractionModel.ProvidesPower)
				{
					for (int i = 0; i < train.Cars.Length; i++)
					{
						if (train.Cars[i].TractionModel.ProvidesPower)
						{
							MotorCar = i;
							break;
						}
					}
				}
			}

			/// <summary>Sets the response time for actions triggered by a runtime plugin</summary>
			/// <param name="timeElapsed">The elapsed time</param>
			/// <returns>The response time</returns>
			private AIResponse PerformPlugin(double timeElapsed)
			{
				AIResponse response = Train.Plugin.UpdateAI(timeElapsed);
				if (response == AIResponse.Short)
				{
					CurrentInterval = 0;
				}
				else if (response == AIResponse.Medium)
				{
					CurrentInterval = 0.25;
				}
				else if (response == AIResponse.Long)
				{
					CurrentInterval = 1.0;
				}
				return response;
			}

			// Temp variables
			// ---- braking for the route -------------------------------------------------
			/// <summary>The share of the full service braking that stops, signals and limits are planned with</summary>
			private const double PlanFraction = 0.75;
			/// <summary>The time the brakes are allowed to take to act (s)</summary>
			private const double BrakeReactionTime = 1.0;
			/// <summary>How firmly the braking curve is followed (1/s)</summary>
			private const double CurveGain = 0.5;
			/// <summary>Full service braking of this train at the present speed (m/s²)</summary>
			private double serviceDecel;
			/// <summary>The deceleration that braking curves are planned with (m/s²)</summary>
			private double planDeceleration;
			/// <summary>The highest acceleration the route allows at the moment (m/s²)</summary>
			private double routeAcceleration;
			/// <summary>Whether the train is on or above a braking curve</summary>
			private bool routeBraking;
			// Nearest mandatory stop in the direction of travel (metres); reset on every scan.
			private double emergencyStopDistance;
			private readonly AfbPowerManager afb = new AfbPowerManager();
			private bool afbOwnsHandles;
			private bool lookAheadOverride;

			/// <summary>Performs all default actions</summary>
			private void PerformDefault()
			{
				if (Train.Derailed)
				{
					SuspendAfb();
					if (Train.Handles.EmergencyBrake.Driver != true)
					{
						Train.Handles.EmergencyBrake.Apply();
					}
					return;
				}
				// door states
				bool doorsopen = false;
				for (int i = 0; i < Train.Cars.Length; i++)
				{
					for (int j = 0; j < Train.Cars[i].Doors.Length; j++)
					{
						if (Train.Cars[i].Doors[j].State != 0.0)
						{
							doorsopen = true;
							break;
						}
					}
					if (doorsopen) break;
				}
				// do the ai
				Train.Specs.CurrentConstSpeed = false;
				if (Train.Handles.HoldBrake.Driver) Train.Handles.HoldBrake.ApplyState(false);
				int stopIndex = Train.Station >= 0 ? Program.CurrentRoute.Stations[Train.Station].GetStopIndex(Train.NumberOfCars) : -1;
				if (Train.CurrentSectionLimit == 0.0)
				{
					// passing red signal
					SuspendAfb();
					Train.Handles.EmergencyBrake.Apply();
					Train.Handles.Brake.ApplyState(1, true);
					Train.Handles.Power.ApplyState(0, false);
					CurrentInterval = 0;
				}
				else if (doorsopen | Train.StationState == TrainStopState.Boarding)
				{
					// door opened or boarding at station
					SuspendAfb();
					this.PowerNotchAtWhichWheelSlipIsObserved = Train.Handles.Power.MaximumNotch + 1;
					if (Train.Station >= 0 && Program.CurrentRoute.Stations[Train.Station].Type != StationType.Normal && Program.CurrentRoute.Stations[Train.Station].Type != StationType.RequestStop && Train.IsPlayerTrain)
					{
						// player's terminal station
						if (Train.Plugin == null || Train.Plugin.LastReverser == -2)
						{
							Train.Handles.Reverser.ApplyState(ReverserPosition.Neutral);
						}
						Train.Handles.Brake.ApplyState(1, true);
						Train.Handles.Power.ApplyState(0, false);
						if (!Train.Handles.EmergencyBrake.Driver)
						{
							Train.Handles.EmergencyBrake.Apply();
						}
						if (Train.Station >= 0 && stopIndex >= 0 && Train.StationDistanceToStopPoint < Program.CurrentRoute.Stations[Train.Station].Stops[stopIndex].BackwardTolerance && (Program.CurrentRoute.Stations[Train.Station].StopsHere(Train) & (Program.CurrentRoute.Stations[Train.Station].OpenLeftDoors | Program.CurrentRoute.Stations[Train.Station].OpenRightDoors) & Math.Abs(Train.CurrentSpeed) == 0 & Train.StationState == TrainStopState.Pending))
						{
							// doors not fully open at station - open doors
							if (Train.Specs.DoorOpenMode != DoorMode.Automatic)
							{
								AttemptToOpenDoors();
							}
						}
						CurrentInterval = 0;
					}
					else
					{
						CurrentInterval = 0;
						Train.Handles.Power.ApplyState(0, false);
						if (Train.Handles.Brake is AirBrakeHandle)
						{
							if (Train.StationDepartureTime - Program.CurrentRoute.SecondsSinceMidnight > 10 || Train.Cars[Train.DriverCar].CarBrake.brakeCylinder.CurrentPressure < 0.3 * Train.Cars[Train.DriverCar].CarBrake.brakeCylinder.ServiceMaximumPressure)
							{
								Train.Handles.Brake.ApplyState(AirBrakeHandleState.Service);
							}
							else if (Train.Cars[Train.DriverCar].CarBrake.brakeCylinder.CurrentPressure > 0.9 * Train.Cars[Train.DriverCar].CarBrake.brakeCylinder.EmergencyMaximumPressure)
							{
								Train.Handles.Brake.ApplyState(AirBrakeHandleState.Release);
							}
							else
							{
								Train.Handles.Brake.ApplyState(AirBrakeHandleState.Lap);
							}
						}
						else
						{
							CurrentInterval = 0;
							if (Math.Abs(Train.CurrentSpeed) > 0)
							{
								Train.Handles.EmergencyBrake.Apply();
							}
							else
							{
								Train.Handles.EmergencyBrake.Release();
								Train.Handles.Brake.ApplyState(Train.Handles.Brake.MaximumNotch, true);
							}
						}
						if (Train.Station >= 0 && Train.StationState == TrainStopState.Completed)
						{
							// ready for departure - close doors
							if (Train.Specs.DoorOpenMode != DoorMode.Automatic)
							{
								doorOpenAttempted = false;
								Train.CloseDoors(true, true);
							}
						}
						else if (Train.Station >= 0 && Train.StationState == TrainStopState.Boarding)
						{
						}
						else if (Train.Station >= 0 && stopIndex >= 0 && Train.StationDistanceToStopPoint < Program.CurrentRoute.Stations[Train.Station].Stops[stopIndex].BackwardTolerance && (Program.CurrentRoute.Stations[Train.Station].StopsHere(Train) & (Program.CurrentRoute.Stations[Train.Station].OpenLeftDoors | Program.CurrentRoute.Stations[Train.Station].OpenRightDoors) & Math.Abs(Train.CurrentSpeed) == 0 & Train.StationState == TrainStopState.Pending))
						{
							// doors not fully open at station - open doors
							if (Train.Specs.DoorOpenMode != DoorMode.Automatic)
							{
								AttemptToOpenDoors();
							}
							CurrentInterval = 0;
						}
						else
						{
							// not at station - close doors
							if (Train.Specs.DoorOpenMode != DoorMode.Automatic)
							{
								doorOpenAttempted = false;
								Train.CloseDoors(true, true);
							}
						}
					}
				}
				else if (Train.Station >= 0 && stopIndex >= 0 && Train.StationDistanceToStopPoint < Program.CurrentRoute.Stations[Train.Station].Stops[stopIndex].BackwardTolerance && (Program.CurrentRoute.Stations[Train.Station].StopsHere(Train) & (Program.CurrentRoute.Stations[Train.Station].OpenLeftDoors | Program.CurrentRoute.Stations[Train.Station].OpenRightDoors) & Math.Abs(Train.CurrentSpeed) == 0 & Train.StationState == TrainStopState.Pending))
				{
					// arrived at station - open doors
					SuspendAfb();
					if (Train.Specs.DoorOpenMode != DoorMode.Automatic)
					{
						AttemptToOpenDoors();
					}
					CurrentInterval = 0;
				}
				else if (Train.Station >= 0 && stopIndex >= 0 && Program.CurrentRoute.Stations[Train.Station].Type != StationType.Normal && Program.CurrentRoute.Stations[Train.Station].Type != StationType.RequestStop && Train.IsPlayerTrain && Train.StationDistanceToStopPoint < Program.CurrentRoute.Stations[Train.Station].Stops[stopIndex].BackwardTolerance && -Train.StationDistanceToStopPoint < Program.CurrentRoute.Stations[Train.Station].Stops[stopIndex].ForwardTolerance && Math.Abs(Train.CurrentSpeed) == 0.0)
				{
					// player's terminal station (not boarding any longer)
					SuspendAfb();
					if (Train.Plugin != null && Train.Plugin.LastReverser == -2)
					{
						Train.Handles.Reverser.ApplyState(ReverserPosition.Neutral);
					}
					Train.Handles.Brake.ApplyState(1, true);
					Train.Handles.Power.ApplyState(0, false);
					Train.Handles.Brake.ApplyState(AirBrakeHandleState.Service);
					Train.Handles.EmergencyBrake.Apply();
					CurrentInterval = 0;
				}
				else
				{
					// drive
					Train.Handles.Reverser.ApplyState(ReverserPosition.Forwards);

					/*
					 * BVETS motor cars detect wheelslip, others do not at present
					 * FIXME: When new traction modelling is merged, this changes
					 */
					if (Train.Cars[MotorCar].FrontAxle.CurrentWheelSlip | Train.Cars[MotorCar].RearAxle.CurrentWheelSlip)
					{
						// react to wheel slip
						if (Train.Handles.Power.Driver > 1)
						{
							SuspendAfb();
							this.PowerNotchAtWhichWheelSlipIsObserved = Train.Handles.Power.Driver;
							this.TimeLastWheelSlipDetected = Program.CurrentRoute.SecondsSinceMidnight;
							Train.Handles.Brake.ApplyState(-1, true);
							// Drop by 2 notches rather than cutting to 0, so the retry can increment back up gradually
							Train.Handles.Power.ApplyState(Train.Handles.Power.Driver - 2, false);
							Train.Handles.Brake.ApplyState(AirBrakeHandleState.Release);
							this.CurrentInterval = 0;
							return;
						}
					}

					// Wheelslip retry: gradually allow higher power again after slip clears
					if (this.TimeLastWheelSlipDetected >= 0 &&
						Program.CurrentRoute.SecondsSinceMidnight - this.TimeLastWheelSlipDetected > 0.1 &&
						this.PowerNotchAtWhichWheelSlipIsObserved < Train.Handles.Power.MaximumNotch + 1)
					{
						this.PowerNotchAtWhichWheelSlipIsObserved++;
						this.TimeLastWheelSlipDetected = Program.CurrentRoute.SecondsSinceMidnight;
					}

					if (Interface.CurrentOptions.Toppling && Math.Abs(Train.Cars[Train.DriverCar].Specs.RollDueToTopplingAngle) > Train.Cars[Train.DriverCar].Specs.CriticalTopplingAngle * 0.3)
					{
						// react to train toppling angle on a curve
						SuspendAfb();
						if (Train.Handles.Power.Driver > 0)
						{
							//Dump the power
							Train.Handles.Power.ApplyState(0, false);
						}
						else
						{
							//Still toppling, so brake
							Train.Handles.Brake.ApplyState(1, true);
						}
						this.CurrentInterval = 0;
						return;
					}
					// initialize
					double acc = Train.Specs.CurrentAverageAcceleration;
					double lim = SpeedLimit;
					if (Train.CurrentRouteLimit < lim)
					{
						lim = Train.CurrentRouteLimit;
					}
					if (Train.CurrentSectionLimit < lim)
					{
						lim = Train.CurrentSectionLimit;
					}
					// AFB regulates to the exact active speed limit (m/s here, km/h in the core).
					// Everything the route asks for on top of that is collected by Constrain().
					int serviceNotch = Train.Handles.Brake is AirBrakeHandle ? (int)AirBrakeHandleState.Service : Math.Min(Train.Handles.Brake.MaximumDriverNotch, Train.Handles.Brake.MaximumNotch);
					serviceDecel = Train.Cars[Train.DriverCar].CarBrake.DecelerationAtServiceMaximumPressure(serviceNotch, Math.Abs(Train.CurrentSpeed));
					planDeceleration = Math.Max(0.1, PlanFraction * serviceDecel);
					routeAcceleration = double.PositiveInfinity;
					routeBraking = false;
					lookAheadOverride = false;
					emergencyStopDistance = double.PositiveInfinity;
					if (Train.CurrentDirection == TrackDirection.Reverse)
					{
						LookAheadBackwards();
					}
					else
					{
						LookAheadForwards();
					}

					if (lookAheadOverride)
					{
						SuspendAfb();
						return;
					}

					// current station
					if (Train.Station >= 0 && Train.StationState == TrainStopState.Pending)
					{
						if (Program.CurrentRoute.Stations[Train.Station].StopsHere(Train))
						{
							int s = Program.CurrentRoute.Stations[Train.Station].GetStopIndex(Train.NumberOfCars);
							if (s >= 0)
							{
								double dist = Program.CurrentRoute.Stations[Train.Station].Stops[s].TrackPosition - Train.FrontCarTrackPosition;
								if (Train.CurrentDirection == TrackDirection.Reverse) dist = -dist;
								if (Train.NextStopSkipped == StopSkipMode.None) emergencyStopDistance = Math.Min(emergencyStopDistance, dist);
								Constrain(0.0, dist);
							}
						}
					}
					// power / brake
					if (NeedsStopEmergency(Train.CurrentSpeed, emergencyStopDistance, serviceDecel, Train.Handles.EmergencyBrake.Driver))
					{
						SuspendAfb();
						Train.Handles.Power.ApplyState(0, false);
						if (!Train.Handles.EmergencyBrake.Driver) Train.Handles.EmergencyBrake.Apply();
						CurrentInterval = 0;
						return;
					}
					Train.Handles.EmergencyBrake.Release();
					// one controller for power and brake, both for the set speed and for the route
					ApplyAfb(lim);
				}

				if (Train.Cars[Train.DriverCar].Windscreen != null)
				{
					if (wiperTimer < 0)
					{
						if (Train.Cars[Train.DriverCar].Windscreen.currentDrops < Train.Cars[Train.DriverCar].Windscreen.RainDrops.Length / 4)
						{
							if (Train.Cars[Train.DriverCar].Windscreen.Wipers.CurrentSpeed != WiperSpeed.Off)
							{
								Train.Cars[Train.DriverCar].Windscreen.Wipers.ChangeSpeed(Translations.Command.WiperSpeedDown);
							}
						}
						else if (Train.Cars[Train.DriverCar].Windscreen.currentDrops > Train.Cars[Train.DriverCar].Windscreen.RainDrops.Length / 4 && Train.Cars[Train.DriverCar].Windscreen.currentDrops < Train.Cars[Train.DriverCar].Windscreen.RainDrops.Length / 2)
						{
							switch (Train.Cars[Train.DriverCar].Windscreen.Wipers.CurrentSpeed)
							{
								case WiperSpeed.Off:
									Train.Cars[Train.DriverCar].Windscreen.Wipers.ChangeSpeed(Translations.Command.WiperSpeedUp);
									break;
								case WiperSpeed.Fast:
									Train.Cars[Train.DriverCar].Windscreen.Wipers.ChangeSpeed(Translations.Command.WiperSpeedDown);
									break;
							}

						}
						else
						{
							if (Train.Cars[Train.DriverCar].Windscreen.Wipers.CurrentSpeed != WiperSpeed.Fast)
							{
								Train.Cars[Train.DriverCar].Windscreen.Wipers.ChangeSpeed(Translations.Command.WiperSpeedUp);
							}
						}
						wiperTimer = 5.0;
					}

				}
			}


			/// <summary>Something else (doors, safety, emergency) has the handles.</summary>
			private void SuspendAfb()
			{
				afbOwnsHandles = false;
			}

			private double BrakePressureFraction()
			{
				var cylinder = Train.Cars[Train.DriverCar].CarBrake.brakeCylinder;
				return cylinder.ServiceMaximumPressure > 0.0
					? AfbPowerManager.Clamp(cylinder.CurrentPressure / cylinder.ServiceMaximumPressure, 0.0, 1.0) : 0.0;
			}

			private void SetPowerNotch(int notch)
			{
				if (Train.Handles.Power.Driver != notch) Train.Handles.Power.ApplyState(notch, false);
			}

			private void SetBrakeNotch(int notch)
			{
				if (Train.Handles.Brake.Driver != notch) Train.Handles.Brake.ApplyState(notch, false);
			}

			/// <summary>What full power does, in km/h/s</summary>
			private double TractionStrength()
			{
				double best = 0.0;
				for (int i = 0; i < Train.Cars.Length; i++)
				{
					if (Train.Cars[i].TractionModel.ProvidesPower)
					{
						best = Math.Max(best, Train.Cars[i].TractionModel.MaximumPossibleAcceleration);
					}
				}
				return best > 0.0 ? AfbPowerManager.Clamp(best * 3.6, 1.0, 6.0) : 3.0;
			}

			/// <summary>What the motors and brake cylinders are doing right now, in km/h/s (negative = braking).
			/// This includes every delay of the real train, electric braking and the emergency brake.</summary>
			private double AppliedEffort()
			{
				double motors = 0.0;
				for (int i = 0; i < Train.Cars.Length; i++)
				{
					motors += Train.Cars[i].TractionModel.CurrentAcceleration;
				}
				motors /= Train.Cars.Length;
				var cylinder = Train.Cars[Train.DriverCar].CarBrake.brakeCylinder;
				double friction = cylinder != null && cylinder.ServiceMaximumPressure > 0.0
					? Math.Max(0.0, cylinder.CurrentPressure / cylinder.ServiceMaximumPressure) * serviceDecel : 0.0;
				return (motors - friction) * 3.6;
			}

			/// <summary>Adapt normalized AFB demands to the train's real handles. Never write Actual or Safety.</summary>
			private void ApplyAfb(double limit)
			{
				CurrentInterval = 0.0; // use every simulation update; no FPS-dependent polling cap
				var power = Train.Handles.Power;
				var brake = Train.Handles.Brake;
				bool airBrake = brake is AirBrakeHandle;
				int maxPower = Math.Max(0, power.MaximumNotch);
				int maxBrake = Math.Max(0, brake.MaximumNotch);
				int powerCap = Math.Max(0, Math.Min(Math.Min(maxPower, power.MaximumDriverNotch), PowerNotchAtWhichWheelSlipIsObserved - 1));
				int brakeCap = Math.Max(0, Math.Min(maxBrake, brake.MaximumDriverNotch));
				double pressure = airBrake ? BrakePressureFraction() : 0.0;
				// Plugin emergency intervention retains authority, and AFB must not request traction against it.
				if (Train.Handles.EmergencyBrake.Safety || Train.Handles.EmergencyBrake.Actual)
				{
					SuspendAfb();
					SetPowerNotch(0);
					return;
				}

				var tuning = afb.Tuning;
				tuning.GasStrength = TractionStrength();
				tuning.BrakeStrength = Math.Max(0.5, serviceDecel * 3.6);
				tuning.Response = 0.4;     // trains are slow to respond, so gentler than a road vehicle
				tuning.GuardGain = 0.5;
				tuning.GuardMargin = 1.0;
				tuning.ActuatorLag = 0.1; // the delays of the train are already in what is measured below
				tuning.MaxDecel = planDeceleration * 3.6;
				tuning.JerkUp = tuning.GasStrength;     // full power within a second
				tuning.JerkDown = tuning.BrakeStrength; // full brake within a second

				double applied = AppliedEffort();
				if (!afbOwnsHandles)
				{
					// Carry on from what the handles are doing instead of jumping to neutral.
					afb.Takeover(applied);
					afbOwnsHandles = true;
				}
				if (Math.Abs(Train.CurrentSpeed) < 0.1)
				{
					afb.ForgetRoad(); // a gradient cannot be measured while standing
				}

				bool brakeStillApplied = airBrake ? brake.Actual != (int)AirBrakeHandleState.Release || pressure > 0.03 : brake.Actual > 0;
				// Do not accumulate a hidden power ramp while waiting for a delayed brake release.
				int effectivePowerCap = brakeStillApplied || routeBraking ? 0 : powerCap;
				afb.Step(Math.Min(limit * 3.6, 1000.0), maxPower > 0 ? (double)effectivePowerCap / maxPower : 0.0,
					airBrake ? 1.0 : maxBrake > 0 ? (double)brakeCap / maxBrake : 0.0, Program.CurrentRoute.SecondsSinceMidnight,
					routeAcceleration * 3.6, applied);
				int requestedPower = AfbPowerManager.ToNotch(afb.Throttle, power.Driver, maxPower, effectivePowerCap);
				if (airBrake)
				{
					// An automatic air brake has three states, not three force notches. Use cylinder
					// pressure feedback and lap to hold the requested fraction of service pressure.
					const double pressureDeadband = 0.03;
					if (afb.Brake > pressureDeadband || (afb.Brake > 0.0 && pressure > pressureDeadband))
					{
						SetPowerNotch(0);
						var state = (AirBrakeHandleState)AfbPowerManager.AirBrakePosition(afb.Brake, pressure);
						if (brake.Driver != (int)state) brake.ApplyState(state);
					}
					else
					{
						if (brake.Driver != (int)AirBrakeHandleState.Release) brake.ApplyState(AirBrakeHandleState.Release);
						// Let pressure actually fall before asking for traction.
						SetPowerNotch(brake.Actual == (int)AirBrakeHandleState.Release && pressure <= pressureDeadband ? requestedPower : 0);
					}
				}
				else
				{
					int requestedBrake = AfbPowerManager.ToNotch(afb.Brake, brake.Driver, maxBrake, brakeCap);
					if (requestedBrake > 0)
					{
						SetPowerNotch(0);
						SetBrakeNotch(requestedBrake);
					}
					else
					{
						SetBrakeNotch(0);
						SetPowerNotch(brake.Actual == 0 ? requestedPower : 0);
					}
				}
			}

			/// <summary>Take account of a place where the train must be down to a certain speed.</summary>
			/// <param name="targetSpeed">That speed in m/s, 0 to stop there</param>
			/// <param name="distance">The distance to the place in metres</param>
			private void Constrain(double targetSpeed, double distance)
			{
				if (double.IsNaN(targetSpeed) || double.IsInfinity(targetSpeed) || targetSpeed < 0.0 || double.IsNaN(distance)) return;
				double allowed = AfbPowerManager.RouteAcceleration(Math.Abs(Train.CurrentSpeed), targetSpeed, distance,
					planDeceleration, BrakeReactionTime, CurveGain, out bool braking);
				if (allowed < routeAcceleration) routeAcceleration = allowed;
				routeBraking |= braking;
			}

			// Compare squared speed with the full-service stopping envelope (v² = 2ad).
			// A small release margin avoids cycling the handle at the boundary. At a marker,
			// let service braking finish a crawl (under 1 m/s), but hold an existing emergency until stopped.
			private static bool NeedsStopEmergency(double speed, double distance, double fullServiceDecel, bool applied)
			{
				if (double.IsPositiveInfinity(distance) || speed == 0.0 || (!applied && Math.Abs(speed) < 1.0)) return false;
				double curve = 2.0 * Math.Max(0.0, fullServiceDecel) * Math.Max(0.0, distance);
				return speed * speed > curve * (applied ? 0.85 : 1.0);
			}

			private void LookAheadForwards()
			{
				double lookahead = (Train.Station >= 0 ? 150.0 : 100.0) + Math.Abs(Train.CurrentSpeed) * BrakeReactionTime
					+ (Train.CurrentSpeed * Train.CurrentSpeed) / (2.0 * planDeceleration);
				double stopDistance = double.MaxValue;
				{
					// next station stop
					int te = Train.Cars[0].FrontAxle.Follower.LastTrackElement;
					int currentTrack = Train.Cars[0].FrontAxle.Follower.TrackIndex;
					for (int i = te; i < Program.CurrentRoute.Tracks[currentTrack].Elements.Length; i++)
					{
						double stp = Program.CurrentRoute.Tracks[currentTrack].Elements[i].StartingTrackPosition;
						if (Train.FrontCarTrackPosition + lookahead <= stp) break;
						for (int j = 0; j < Program.CurrentRoute.Tracks[currentTrack].Elements[i].Events.Count; j++)
						{
							if (!(Program.CurrentRoute.Tracks[currentTrack].Elements[i].Events[j] is StationStartEvent stationEvent) || Train.NextStopSkipped != StopSkipMode.None)
							{
								continue;
							}
							if (Program.CurrentRoute.Stations[stationEvent.StationIndex].StopsHere(Train) & Train.LastStation != stationEvent.StationIndex)
							{
								int s = Program.CurrentRoute.Stations[stationEvent.StationIndex].GetStopIndex(Train.NumberOfCars);
								if (s >= 0)
								{
									double dist = Program.CurrentRoute.Stations[stationEvent.StationIndex].Stops[s].TrackPosition - Train.FrontCarTrackPosition;
									if (dist > 0.0 & dist < stopDistance)
									{
										stopDistance = dist;
									}
								}
							}
						}
					}
				}
				{
					// events
					int te = Train.Cars[0].FrontAxle.Follower.LastTrackElement;
					int currentTrack = Train.Cars[0].FrontAxle.Follower.TrackIndex;
					for (int i = te; i < Program.CurrentRoute.Tracks[currentTrack].Elements.Length; i++)
					{
						double stp = Program.CurrentRoute.Tracks[currentTrack].Elements[i].StartingTrackPosition;
						if (Train.FrontCarTrackPosition + lookahead <= stp) break;
						for (int j = 0; j < Program.CurrentRoute.Tracks[currentTrack].Elements[i].Events.Count; j++)
						{
							if (Program.CurrentRoute.Tracks[currentTrack].Elements[i].Events[j] is LimitChangeEvent limitEvent)
							{
								// speed limit
								double dist = stp + limitEvent.TrackPositionDelta - Train.FrontCarTrackPosition;
								double previewDistance = stp + limitEvent.TrackPositionDelta - Train.Cars[0].FrontAxle.Follower.TrackPosition;
								if (previewDistance >= 0.0 && previewDistance <= lookahead) Constrain(limitEvent.NextSpeedLimit, Math.Max(0.0, dist));
							}
							else if (Program.CurrentRoute.Tracks[currentTrack].Elements[i].Events[j] is SectionChangeEvent sectionEvent)
							{
								// section
								double dist = stp + sectionEvent.TrackPositionDelta - Train.FrontCarTrackPosition;
								int sectionIndex = sectionEvent.NextSectionIndex;
								double previewDistance = stp + sectionEvent.TrackPositionDelta - Train.Cars[0].FrontAxle.Follower.TrackPosition;
								if ((dist > 0.0 || previewDistance >= 0.0) && dist <= lookahead && sectionIndex >= 0 && sectionIndex < Program.CurrentRoute.Sections.Length)
								{
									var section = Program.CurrentRoute.Sections[sectionIndex];
									if (!section.Invisible && section.CurrentAspect >= 0 && section.CurrentAspect < section.Aspects.Length)
									{
										double signalLimit = section.Aspects[section.CurrentAspect].Speed;
										if (signalLimit > 0.0)
										{
											if (previewDistance >= 0.0) Constrain(signalLimit, Math.Max(0.0, dist));
										}
										else if (dist > 0.0)
										{
											double redstopdist;
											double signalDistance = dist;
											if (Train.Station >= 0 && Train.StationState == TrainStopState.Completed && dist < 120.0)
											{
												dist = 1.0;
												redstopdist = 25.0;
											}
											else if ((Train.Station >= 0 && Train.StationState == TrainStopState.Pending) || stopDistance < dist)
											{
												redstopdist = 1.0;
											}
											else
											{
												redstopdist = Math.Abs(Train.CurrentSpeed) > 9.72222222222222 ? 55.0 : 35.0;
											}
										
											emergencyStopDistance = Math.Min(emergencyStopDistance, signalDistance - redstopdist);
											Constrain(0.0, dist - Math.Min(redstopdist, 35.0)); // the 55 m are only for the emergency check
										}
									}
								}
							}
							else if (Program.CurrentRoute.Tracks[currentTrack].Elements[i].Events[j] is StationStartEvent e && Train.NextStopSkipped == StopSkipMode.None)
							{
								// station start
								if (Train.Station == -1)
								{
									if (Program.CurrentRoute.Stations[e.StationIndex].StopsHere(Train) & Train.LastStation != e.StationIndex)
									{
										int s = Program.CurrentRoute.Stations[e.StationIndex].GetStopIndex(Train.NumberOfCars);
										if (s >= 0)
										{
											double dist = Program.CurrentRoute.Stations[e.StationIndex].Stops[s].TrackPosition - Train.FrontCarTrackPosition;
											if (dist > -Program.CurrentRoute.Stations[e.StationIndex].Stops[s].ForwardTolerance)
											{
												emergencyStopDistance = Math.Min(emergencyStopDistance, dist);
												Constrain(0.0, dist);
											}
										}
									}
								}
							}
							else if (Program.CurrentRoute.Tracks[currentTrack].Elements[i].Events[j] is StationStartEvent stationEvent && Train.NextStopSkipped == StopSkipMode.Decelerate)
							{
								// Brakes the train when passing through a request stop, which is not to be passed at linespeed
								if (Train.Station == -1)
								{
									if (Program.CurrentRoute.Stations[stationEvent.StationIndex].StopsHere(Train) & Train.LastStation != stationEvent.StationIndex)
									{
										int s = Program.CurrentRoute.Stations[stationEvent.StationIndex].GetStopIndex(Train.NumberOfCars);
										if (s >= 0)
										{
											double dist = Program.CurrentRoute.Stations[stationEvent.StationIndex].Stops[s].TrackPosition - Train.FrontCarTrackPosition;
											if (dist > -Program.CurrentRoute.Stations[stationEvent.StationIndex].Stops[s].ForwardTolerance)
											{
												// down to the speed from which a stop would take the last 25 m
												if (dist > 25.0) Constrain(Math.Sqrt(50.0 * planDeceleration), dist - 25.0);
											}
										}
									}
								}
							}
							else if (Program.CurrentRoute.Tracks[currentTrack].Elements[i].Events[j] is StationEndEvent stationEndEvent && Train.NextStopSkipped == StopSkipMode.None)
							{
								// station end
								if (Train.Station == -1)
								{
									if (Program.CurrentRoute.Stations[stationEndEvent.StationIndex].StopsHere(Train) & Train.LastStation != stationEndEvent.StationIndex)
									{
										int s = Program.CurrentRoute.Stations[stationEndEvent.StationIndex].GetStopIndex(Train.NumberOfCars);
										if (s >= 0)
										{
											double dist = Program.CurrentRoute.Stations[stationEndEvent.StationIndex].Stops[s].TrackPosition - Train.FrontCarTrackPosition;
											if (dist > -Program.CurrentRoute.Stations[stationEndEvent.StationIndex].Stops[s].ForwardTolerance)
											{
												emergencyStopDistance = Math.Min(emergencyStopDistance, dist);
												Constrain(0.0, dist);
											}
										}
									}
								}
							}
							else if (Program.CurrentRoute.Tracks[currentTrack].Elements[i].Events[j] is TrackEndEvent trackEndEvent)
							{
								// track end
								if (Train.IsPlayerTrain)
								{
									double dist = stp + trackEndEvent.TrackPositionDelta - Train.FrontCarTrackPosition;
									Constrain(0.0, dist - 10.0);
								}
							}
						}
					}
				}
				// buffers ahead
				if (Train.IsPlayerTrain)
				{
					for (int i = 0; i < Program.CurrentRoute.BufferTrackPositions.Count; i++)
					{
						if (Program.CurrentRoute.BufferTrackPositions[i].TrackIndex != Train.Cars[0].FrontAxle.Follower.TrackIndex)
						{
							// different rail
							continue;
						}
						double dist = Program.CurrentRoute.BufferTrackPositions[i].TrackPosition - Train.FrontCarTrackPosition;
						if (dist > 0.0)
						{
							if (dist >= 10.0)
							{
								Constrain(0.0, dist - 8.0);
							}
							else if (dist >= 5.0)
							{
								Train.Handles.Brake.ApplyState(1, true);
								Train.Handles.Power.ApplyState(0, false);
								Train.Handles.Brake.ApplyState(AirBrakeHandleState.Service);
								this.CurrentInterval = 0;
								lookAheadOverride = true;
								return;
							}
							else
							{
								Train.Handles.Brake.ApplyState(1, true);
								Train.Handles.Power.ApplyState(0, false);
								Train.Handles.Brake.ApplyState(AirBrakeHandleState.Service);
								Train.Handles.EmergencyBrake.Apply();
								this.CurrentInterval = 0;
								lookAheadOverride = true;
								return;
							}
						}
					}
				}

				// trains ahead
				for (int i = 0; i < Program.TrainManager.Trains.Count; i++)
				{
					if (Program.TrainManager.Trains[i] != Train && Program.TrainManager.Trains[i].State == TrainState.Available)
					{
						double pos =
							Program.TrainManager.Trains[i].Cars[Program.TrainManager.Trains[i].Cars.Length - 1].RearAxle.Follower.TrackPosition -
							Program.TrainManager.Trains[i].Cars[Program.TrainManager.Trains[i].Cars.Length - 1].RearAxle.Position -
							0.5 * Program.TrainManager.Trains[i].Cars[Program.TrainManager.Trains[i].Cars.Length - 1].Length;
						double dist = pos - Train.FrontCarTrackPosition;
						if (dist > -10.0 & dist < lookahead)
						{
							const double minDistance = 10.0;
							if (dist > minDistance)
							{
								Constrain(0.0, dist - (0.75 * minDistance + 1.0 * Math.Abs(Train.CurrentSpeed)));
							}
							else if (dist > 0.5 * minDistance)
							{
								Train.Handles.Brake.ApplyState(1, true);
								Train.Handles.Power.ApplyState(0, false);
								Train.Handles.Brake.ApplyState(AirBrakeHandleState.Service);
								this.CurrentInterval = 0;
								lookAheadOverride = true;
								return;
							}
							else
							{
								Train.Handles.Brake.ApplyState(1, true);
								Train.Handles.Power.ApplyState(0, false);
								Train.Handles.Brake.ApplyState(AirBrakeHandleState.Service);
								Train.Handles.EmergencyBrake.Apply();
								this.CurrentInterval = 0;
								lookAheadOverride = true;
								return;
							}
						}
					}
				}
			}

			private void LookAheadBackwards()
			{
				double lookahead = (Train.Station >= 0 ? 150.0 : 100.0) + Math.Abs(Train.CurrentSpeed) * BrakeReactionTime
					+ (Train.CurrentSpeed * Train.CurrentSpeed) / (2.0 * planDeceleration);
				double stopDistance = double.MaxValue;
				{
					// next station stop
					int te = Train.Cars[Train.Cars.Length - 1].FrontAxle.Follower.LastTrackElement;
					int currentTrack = Train.Cars[Train.Cars.Length - 1].FrontAxle.Follower.TrackIndex;
					for (int i = te; i >= 0; i--)
					{
						double stp = Program.CurrentRoute.Tracks[currentTrack].Elements[i].StartingTrackPosition;
						if (i + 1 < Program.CurrentRoute.Tracks[currentTrack].Elements.Length && Program.CurrentRoute.Tracks[currentTrack].Elements[i + 1].StartingTrackPosition < Train.FrontCarTrackPosition - lookahead) break;
						for (int j = 0; j < Program.CurrentRoute.Tracks[currentTrack].Elements[i].Events.Count; j++)
						{
							if (Program.CurrentRoute.Tracks[currentTrack].Elements[i].Events[j] is StationStartEvent e && Train.NextStopSkipped == StopSkipMode.None)
							{
								if (Program.CurrentRoute.Stations[e.StationIndex].StopsHere(Train) & Train.LastStation != e.StationIndex)
								{
									int s = Program.CurrentRoute.Stations[e.StationIndex].GetStopIndex(Train.NumberOfCars);
									if (s >= 0)
									{
										double dist = Train.FrontCarTrackPosition - Program.CurrentRoute.Stations[e.StationIndex].Stops[s].TrackPosition;
										if (dist > 0.0 & dist < stopDistance)
										{
											stopDistance = dist;
										}
									}
								}
							}
						}
					}
				}
				{
					// events
					int te = Train.Cars[Train.Cars.Length - 1].FrontAxle.Follower.LastTrackElement;
					int currentTrack = Train.Cars[Train.Cars.Length - 1].FrontAxle.Follower.TrackIndex;
					for (int i = te; i >= 0; i--)
					{
						double stp = Program.CurrentRoute.Tracks[currentTrack].Elements[i].StartingTrackPosition;
						if (i + 1 < Program.CurrentRoute.Tracks[currentTrack].Elements.Length && Program.CurrentRoute.Tracks[currentTrack].Elements[i + 1].StartingTrackPosition < Train.FrontCarTrackPosition - lookahead) break;
						for (int j = 0; j < Program.CurrentRoute.Tracks[currentTrack].Elements[i].Events.Count; j++)
						{
							if (Program.CurrentRoute.Tracks[currentTrack].Elements[i].Events[j] is LimitChangeEvent limitEvent)
							{
								// speed limit
								double dist = Train.FrontCarTrackPosition - (stp + limitEvent.TrackPositionDelta);
								double previewDistance = Train.Cars[Train.Cars.Length - 1].FrontAxle.Follower.TrackPosition - (stp + limitEvent.TrackPositionDelta);
								if (previewDistance >= 0.0 && previewDistance <= lookahead) Constrain(limitEvent.NextSpeedLimit, Math.Max(0.0, dist));
							}
							else if (Program.CurrentRoute.Tracks[currentTrack].Elements[i].Events[j] is SectionChangeEvent sectionEvent)
							{
								// section
								double dist = Train.FrontCarTrackPosition - (stp + sectionEvent.TrackPositionDelta);
								int sectionIndex = sectionEvent.PreviousSectionIndex;
								double previewDistance = Train.Cars[Train.Cars.Length - 1].FrontAxle.Follower.TrackPosition - (stp + sectionEvent.TrackPositionDelta);
								if ((dist > 0.0 || previewDistance >= 0.0) && dist <= lookahead && sectionIndex >= 0 && sectionIndex < Program.CurrentRoute.Sections.Length)
								{
									var section = Program.CurrentRoute.Sections[sectionIndex];
									if (!section.Invisible && section.CurrentAspect >= 0 && section.CurrentAspect < section.Aspects.Length)
									{
										double signalLimit = section.Aspects[section.CurrentAspect].Speed;
										if (signalLimit > 0.0)
										{
											if (previewDistance >= 0.0) Constrain(signalLimit, Math.Max(0.0, dist));
										}
										else if (dist > 0.0)
										{
											double redstopdist;
											double signalDistance = dist;
											if (Train.Station >= 0 && Train.StationState == TrainStopState.Completed && dist < 120.0)
											{
												dist = 1.0;
												redstopdist = 25.0;
											}
											else if ((Train.Station >= 0 && Train.StationState == TrainStopState.Pending) || stopDistance < dist)
											{
												redstopdist = 1.0;
											}
											else
											{
												redstopdist = Math.Abs(Train.CurrentSpeed) > 9.72222222222222 ? 55.0 : 35.0;
											}
										
											emergencyStopDistance = Math.Min(emergencyStopDistance, signalDistance - redstopdist);
											Constrain(0.0, dist - Math.Min(redstopdist, 35.0)); // the 55 m are only for the emergency check
										}
									}
								}
							}
							else if (Program.CurrentRoute.Tracks[currentTrack].Elements[i].Events[j] is StationStartEvent stationStartEvent && Train.NextStopSkipped == StopSkipMode.None)
							{
								// station start
								if (Train.Station == -1)
								{
									if (Program.CurrentRoute.Stations[stationStartEvent.StationIndex].StopsHere(Train) & Train.LastStation != stationStartEvent.StationIndex)
									{
										int s = Program.CurrentRoute.Stations[stationStartEvent.StationIndex].GetStopIndex(Train.NumberOfCars);
										if (s >= 0)
										{
											double dist = Train.FrontCarTrackPosition - Program.CurrentRoute.Stations[stationStartEvent.StationIndex].Stops[s].TrackPosition;
											if (dist > -Program.CurrentRoute.Stations[stationStartEvent.StationIndex].Stops[s].ForwardTolerance)
											{
												emergencyStopDistance = Math.Min(emergencyStopDistance, dist);
												Constrain(0.0, dist);
											}
										}
									}
								}
							}
							else if (Program.CurrentRoute.Tracks[currentTrack].Elements[i].Events[j] is StationStartEvent e && Train.NextStopSkipped == StopSkipMode.Decelerate)
							{
								// Brakes the train when passing through a request stop, which is not to be passed at linespeed
								if (Train.Station == -1)
								{
									if (Program.CurrentRoute.Stations[e.StationIndex].StopsHere(Train) & Train.LastStation != e.StationIndex)
									{
										int s = Program.CurrentRoute.Stations[e.StationIndex].GetStopIndex(Train.NumberOfCars);
										if (s >= 0)
										{
											double dist = Train.FrontCarTrackPosition - Program.CurrentRoute.Stations[e.StationIndex].Stops[s].TrackPosition;
											if (dist > -Program.CurrentRoute.Stations[e.StationIndex].Stops[s].ForwardTolerance)
											{
												// down to the speed from which a stop would take the last 25 m
												if (dist > 25.0) Constrain(Math.Sqrt(50.0 * planDeceleration), dist - 25.0);
											}
										}
									}
								}
							}
							else if (Program.CurrentRoute.Tracks[currentTrack].Elements[i].Events[j] is StationEndEvent stationEndEvent && Train.NextStopSkipped == StopSkipMode.None)
							{
								// station end
								if (Train.Station == -1)
								{
									if (Program.CurrentRoute.Stations[stationEndEvent.StationIndex].StopsHere(Train) & Train.LastStation != stationEndEvent.StationIndex)
									{
										int s = Program.CurrentRoute.Stations[stationEndEvent.StationIndex].GetStopIndex(Train.NumberOfCars);
										if (s >= 0)
										{
											double dist = Train.FrontCarTrackPosition - Program.CurrentRoute.Stations[stationEndEvent.StationIndex].Stops[s].TrackPosition;
											if (dist > -Program.CurrentRoute.Stations[stationEndEvent.StationIndex].Stops[s].ForwardTolerance)
											{
												emergencyStopDistance = Math.Min(emergencyStopDistance, dist);
												Constrain(0.0, dist);
											}
										}
									}
								}
							}
							else if (Program.CurrentRoute.Tracks[currentTrack].Elements[i].Events[j] is TrackEndEvent trackEndEvent)
							{
								// track end
								if (Train.IsPlayerTrain)
								{
									double dist = stp + Train.FrontCarTrackPosition - trackEndEvent.TrackPositionDelta;
									Constrain(0.0, dist - 10.0);
								}
							}
						}
					}
				}
				// buffers ahead
				if (Train.IsPlayerTrain)
				{
					for (int i = 0; i < Program.CurrentRoute.BufferTrackPositions.Count; i++)
					{
						if (Program.CurrentRoute.BufferTrackPositions[i].TrackIndex != Train.Cars[0].FrontAxle.Follower.TrackIndex)
						{
							// different rail
							continue;
						}
						double dist = Train.RearCarTrackPosition - Program.CurrentRoute.BufferTrackPositions[i].TrackPosition;
						if (dist > 0.0)
						{
							if (dist >= 10.0)
							{
								Constrain(0.0, dist - 8.0);
							}
							else if (dist >= 5.0)
							{
								Train.Handles.Brake.ApplyState(1, true);
								Train.Handles.Power.ApplyState(0, false);
								Train.Handles.Brake.ApplyState(AirBrakeHandleState.Service);
								this.CurrentInterval = 0;
								lookAheadOverride = true;
								return;
							}
							else
							{
								Train.Handles.Brake.ApplyState(1, true);
								Train.Handles.Power.ApplyState(0, false);
								Train.Handles.Brake.ApplyState(AirBrakeHandleState.Service);
								Train.Handles.EmergencyBrake.Apply();
								this.CurrentInterval = 0;
								lookAheadOverride = true;
								return;
							}
						}
					}
				}

				// trains ahead
				for (int i = 0; i < Program.TrainManager.Trains.Count; i++)
				{
					if (Program.TrainManager.Trains[i] != Train && Program.TrainManager.Trains[i].State == TrainState.Available)
					{
						double pos =
							Program.TrainManager.Trains[i].Cars[Program.TrainManager.Trains[i].Cars.Length - 1].RearAxle.Follower.TrackPosition -
							Program.TrainManager.Trains[i].Cars[Program.TrainManager.Trains[i].Cars.Length - 1].RearAxle.Position -
							0.5 * Program.TrainManager.Trains[i].Cars[Program.TrainManager.Trains[i].Cars.Length - 1].Length;
						double dist = Train.FrontCarTrackPosition - pos;
						if (dist > -10.0 & dist < lookahead)
						{
							const double minDistance = 10.0;
							if (dist > minDistance)
							{
								Constrain(0.0, dist - (0.75 * minDistance + 1.0 * Math.Abs(Train.CurrentSpeed)));
							}
							else if (dist > 0.5 * minDistance)
							{
								Train.Handles.Brake.ApplyState(1, true);
								Train.Handles.Power.ApplyState(0, false);
								Train.Handles.Brake.ApplyState(AirBrakeHandleState.Service);
								this.CurrentInterval = 0;
								lookAheadOverride = true;
								return;
							}
							else
							{
								Train.Handles.Brake.ApplyState(1, true);
								Train.Handles.Power.ApplyState(0, false);
								Train.Handles.Brake.ApplyState(AirBrakeHandleState.Service);
								Train.Handles.EmergencyBrake.Apply();
								this.CurrentInterval = 0;
								lookAheadOverride = true;
								return;
							}
						}
					}
				}
			}

			/// <summary>The timer unti the doors may be opened</summary>
			private double doorWaitingTimer = 2.0;
			/// <summary>Controls the AI operating the wipers</summary>
			private double wiperTimer;
			/// <summary>Whether a door open has yet been attempted</summary>
			private bool doorOpenAttempted = false;


			/// <summary>Provides a simple random delay timer, so the driver does not appear to open the doors instantly</summary>
			private void AttemptToOpenDoors()
			{
				if (doorOpenAttempted == false)
				{
					// doorWaitingTimer = Program.RandomNumberGenerator.Next(0, 5);
					doorWaitingTimer = 0;
					doorOpenAttempted = true;
				}
				if (doorWaitingTimer < 0)
				{
					Train.OpenDoors(Program.CurrentRoute.Stations[Train.Station].OpenLeftDoors, Program.CurrentRoute.Stations[Train.Station].OpenRightDoors);
				}

			}
			public override void Trigger(double timeElapsed)
			{
				double now = Program.CurrentRoute.SecondsSinceMidnight;
				afb.AddSample(Math.Abs(Train.CurrentSpeed) * 3.6, now);
				if (TimeLastProcessed > now)
				{
					TimeLastProcessed = now;
					SuspendAfb();
					afb.Clear();
					CurrentInterval = 0.0;
				}
				else if (Program.CurrentRoute.SecondsSinceMidnight - TimeLastProcessed >= CurrentInterval)
				{
					doorWaitingTimer -= Program.CurrentRoute.SecondsSinceMidnight - TimeLastProcessed;
					wiperTimer -= Program.CurrentRoute.SecondsSinceMidnight - TimeLastProcessed;
					TimeLastProcessed = Program.CurrentRoute.SecondsSinceMidnight;
					if (Train.Plugin != null && Train.Plugin.SupportsAI != AISupport.None)
					{
						if (PerformPlugin(timeElapsed) != AIResponse.None)
						{
							SuspendAfb();
							return;
						}
					}
					PerformDefault();
				}
			}
		}
	}
}
