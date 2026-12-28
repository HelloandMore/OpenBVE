// Minimal stand-ins for the OpenBVE game API used by AI.SimpleHuman.cs.
// Handle classes mirror the semantics of the real TrainManager handles.
using System;
using System.Collections.Generic;

namespace OpenBveApi.Trains
{
	public abstract class GeneralAI { public abstract void Trigger(double TimeElapsed); }
	public enum TrackDirection { Reverse = -1, Forward = 1 }
	public enum TrainStopState { Pending, Boarding, Completed, Jumping }
	public enum DoorMode { AutomaticManualOverride, Semi, Manual, Automatic }
	public enum StationType { Normal, RequestStop, ChangeEnds, Terminal, ChangeEndsRequestStop }
	public enum ReverserPosition { Backwards = -1, Neutral = 0, Forwards = 1 }
}
namespace OpenBveApi.Interface { }
namespace OpenBveApi.Runtime { public enum AIResponse { None, Short, Medium, Long }
	public enum AISupport { None, Basic } }
namespace OpenBveApi.Routes
{
	public class Section { public double TrackPosition; public int CurrentAspect; public bool Invisible; public SectionAspect[] Aspects = new SectionAspect[0]; }
	public enum StopSkipMode { None, Decelerate, Jump }
	public class SectionAspect { public double Speed; }
}

namespace RouteManager2.Events
{
	public abstract class GeneralEvent { public double TrackPositionDelta; }
	public class LimitChangeEvent : GeneralEvent { public double NextSpeedLimit; public double PreviousSpeedLimit; }
	public class SectionChangeEvent : GeneralEvent { public int PreviousSectionIndex; public int NextSectionIndex; }
	public class StationStartEvent : GeneralEvent { public int StationIndex; }
	public class StationEndEvent : GeneralEvent { public int StationIndex; }
	public class TrackEndEvent : GeneralEvent { }
}

namespace TrainManager.Handles
{
	using OpenBveApi.Trains;
	public enum AirBrakeHandleState { Invalid = -1, Release = 0, Lap = 1, Service = 2 }
	public enum HandleType { TwinHandle, SingleHandle, InterlockedHandle }

	public abstract class AbstractHandle
	{
		public int Driver, Actual, MaximumNotch, MaximumDriverNotch;
		public virtual void ApplyState(int newState, bool relative) { }
		public virtual void ApplyState(AirBrakeHandleState newState) { }
	}
	public class PowerHandle : AbstractHandle
	{
		public Func<int> BrakeDriver; public HandleType HandleType = HandleType.TwinHandle;
		public override void ApplyState(int newState, bool relative)
		{
			int p = relative ? Driver + newState : newState;
			if (p < 0) p = 0;
			if (p > MaximumDriverNotch) p = MaximumDriverNotch;
			if (HandleType != HandleType.TwinHandle && BrakeDriver() != 0) p = 0;   // single handle: brake wins
			Driver = p;
		}
	}
	public class BrakeHandle : AbstractHandle
	{
		public override void ApplyState(int newState, bool relative)
		{
			int b = relative ? Driver + newState : newState;
			if (b < 0) b = 0;
			if (b > MaximumDriverNotch) b = MaximumDriverNotch;
			Driver = b;
		}
	}
	public class AirBrakeHandle : AbstractHandle
	{
		public AirBrakeHandle() { MaximumNotch = 2; MaximumDriverNotch = 3; }
		public override void ApplyState(AirBrakeHandleState newState) { Driver = (int)newState; }
	}
	public class EmergencyHandle { public bool Driver, Safety, Actual; public void Apply() { Driver = true; } public void Release() { Driver = false; } }
	public class HoldBrakeHandle { public bool Driver; public void ApplyState(bool s) { Driver = s; } }
	public class ReverserHandle { public ReverserPosition Driver; public void ApplyState(ReverserPosition p) { Driver = p; } }
	public class CabHandles
	{
		public PowerHandle Power = new PowerHandle(); public AbstractHandle Brake;
		public EmergencyHandle EmergencyBrake = new EmergencyHandle(); public HoldBrakeHandle HoldBrake = new HoldBrakeHandle();
		public ReverserHandle Reverser = new ReverserHandle(); public bool HasHoldBrake;
	}
}

namespace TrainManager.Car
{
	public class BrakeCylinder { public double CurrentPressure; public double ServiceMaximumPressure = 1.0; public double EmergencyMaximumPressure = 1.5; }
	public class CarBrake
	{
		public BrakeCylinder brakeCylinder = new BrakeCylinder(); public double motorDeceleration; public double brakeControlSpeed;
		public Func<int, double, double> Decel = (n, v) => 1.0;
		public double DecelerationAtServiceMaximumPressure(int notch, double speed) { return Decel(notch, speed); }
	}
	public class TractionModel { public bool ProvidesPower = true; public double MaximumPossibleAcceleration, CurrentAcceleration; }
	public class TrackFollowerStub { public int LastTrackElement, TrackIndex; public double TrackPosition; }
	public class Axle { public bool CurrentWheelSlip; public TrackFollowerStub Follower = new TrackFollowerStub(); public double Position; }
	public class Door { public double State; }
	public class CarSpecs { public double RollDueToTopplingAngle, CriticalTopplingAngle = 1.0; }
	public enum WiperSpeed { Off, Slow, Fast }
	public class Wipers { public WiperSpeed CurrentSpeed; public void ChangeSpeed(OpenBve.Translations.Command c) { } }
	public class Windscreen { public int currentDrops; public int[] RainDrops = new int[8]; public Wipers Wipers = new Wipers(); }
	public class CarBase
	{
		public CarBrake CarBrake = new CarBrake(); public TractionModel TractionModel = new TractionModel();
		public Axle FrontAxle = new Axle(), RearAxle = new Axle(); public CarSpecs Specs = new CarSpecs();
		public double CurrentSpeed, Length = 20.0; public Windscreen Windscreen; public Door[] Doors = new Door[0];
	}
}

namespace TrainManager.Trains
{
	using OpenBveApi.Trains; using TrainManager.Car; using TrainManager.Handles;
	public enum TrainState { Pending, Available, Disposed, Bogus }
	public class TrainSpecs { public double CurrentAverageAcceleration; public bool CurrentConstSpeed, HasConstSpeed; public DoorMode DoorOpenMode = DoorMode.Automatic; }
	public class PluginStub { public OpenBveApi.Runtime.AISupport SupportsAI; public int LastReverser; public OpenBveApi.Runtime.AIResponse UpdateAI(double t) { return OpenBveApi.Runtime.AIResponse.None; } }
	public class TrainBase
	{
		public CarBase[] Cars; public CabHandles Handles = new CabHandles(); public TrainSpecs Specs = new TrainSpecs();
		public int DriverCar, NumberOfCars; public bool Derailed, IsPlayerTrain; public TrainState State = TrainState.Available;
		public double CurrentSpeed, CurrentRouteLimit = double.PositiveInfinity, CurrentSectionLimit = double.PositiveInfinity;
		public double FrontCarTrackPosition, RearCarTrackPosition, TimetableDelta, StationDepartureTime, StationDistanceToStopPoint;
		public TrackDirection CurrentDirection = TrackDirection.Forward;
		public int Station = -1, LastStation = -1; public TrainStopState StationState; public OpenBveApi.Routes.StopSkipMode NextStopSkipped;
		public PluginStub Plugin; public GeneralAI AI;
		public void CloseDoors(bool l, bool r) { } public void OpenDoors(bool l, bool r) { }
	}
}

namespace OpenBve
{
	using OpenBveApi.Trains; using RouteManager2.Events; using TrainManager.Trains;
	public static class Interface { public static class CurrentOptions { public static bool Toppling; } }
	public static class Translations { public enum Command { WiperSpeedUp, WiperSpeedDown } }
	public static class Program
	{
		public static Random RandomNumberGenerator = new Random(1);
		public static RouteStub CurrentRoute = new RouteStub();
		public static class TrainManagerStub { }
		public static TrainManagerHolder TrainManager = new TrainManagerHolder();
	}
	public class TrainManagerHolder { public List<TrainBase> Trains = new List<TrainBase>(); }
	public class StopPoint { public double TrackPosition, ForwardTolerance, BackwardTolerance; public int Cars; }
	public class StationStub
	{
		public StopPoint[] Stops = new StopPoint[0]; public bool OpenLeftDoors, OpenRightDoors;
		public double ArrivalTime = -1, DepartureTime = -1, StopTime; public StationType Type;
		public bool StopsHere(TrainBase t) { return Stops.Length > 0; }
		public int GetStopIndex(int cars) { return Stops.Length > 0 ? 0 : -1; }
	}
	public struct BufferStub { public int TrackIndex; public double TrackPosition; }
	public class TrackElement { public double StartingTrackPosition; public List<GeneralEvent> Events = new List<GeneralEvent>(); }
	public class TrackStub { public TrackElement[] Elements = new TrackElement[0]; }
	public class RouteStub
	{
		public double SecondsSinceMidnight;
		public StationStub[] Stations = new StationStub[0];
		public OpenBveApi.Routes.Section[] Sections = new OpenBveApi.Routes.Section[0];
		public Dictionary<int, TrackStub> Tracks = new Dictionary<int, TrackStub>();
		public List<BufferStub> BufferTrackPositions = new List<BufferStub>();
	}
}
