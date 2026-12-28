"""Optional numerical cross-check with a JDK: mechanically adapt the dependency-free C# core to Java.
This executes the arithmetic and branch conditions, not the C# compiler or the OpenBVE game.
Run: python tests/AFB/verify_numeric_port.py
"""
from pathlib import Path
import re, subprocess, tempfile
root=Path(__file__).resolve().parents[2]; p=root/'source/OpenBVE/Game/AI/AI.AfbPowerManager.cs'; s=p.read_text()
# Mechanical adaptation of dependency-free C# core to Java solely to execute numerical logic here.
# No control expressions or branch conditions are changed. This does not substitute for a C# build.
s=s[s.index('internal sealed class AfbPowerManager'):].rsplit('}',1)[0]
s=s.replace('internal sealed class','final class').replace('internal const double','static final double').replace('private struct Sample','private static final class Sample').replace('internal readonly','final').replace('private readonly List<Sample> samples = new List<Sample>();','private final java.util.List<Sample> samples = new java.util.ArrayList<Sample>();')
s=re.sub(r'internal double (\w+) \{ get; private set; \}',r'double \1;',s)
s=s.replace('internal ', '').replace('double.NaN','Double.NaN').replace('double.PositiveInfinity','Double.POSITIVE_INFINITY').replace('double.IsNaN','Double.isNaN').replace('double.IsInfinity','Double.isInfinite')
s=s.replace('Math.Max','Math.max').replace('Math.Min','Math.min').replace('Math.Abs','Math.abs').replace('Math.Sqrt','Math.sqrt').replace('Math.Ceiling','Math.ceil').replace('Math.Floor','Math.floor')
s=s.replace('Reset(double throttle = 0.0, double brake = 0.0)','Reset(double throttle, double brake)').replace('Reset();','Reset(0.0, 0.0);')
s=s.replace('samples.Count','samples.size()').replace('samples.Clear()','samples.clear()').replace('samples.Add(','samples.add(').replace('samples.RemoveAt(','samples.remove(')
s=s.replace('samples[n - 1] = new Sample(samples[n - 1].Time, speed);','samples.set(n - 1, new Sample(samples.get(n - 1).Time, speed));')
s=re.sub(r'samples\[(.*?)\]',r'samples.get(\1)',s)
s=s.replace('const double ', 'final double ').replace('bool steady', 'boolean steady')
# Test same controller math against the golden fixtures, plus pure adapter helpers.
harness='''import java.nio.file.*;
class Verify { static double n(String x) { return x.equals("inf") ? Double.POSITIVE_INFINITY : Double.parseDouble(x); }
static void eq(double a,double b,String at) { if (!(Math.abs(a-b)<1e-8)) throw new RuntimeException(at+": "+a+" != "+b); }
static void ck(boolean ok,String name){if(!ok)throw new RuntimeException(name);}
public static void main(String[] args) throws Exception {
AfbPowerManager afb=new AfbPowerManager(); String scenario=""; int count=0;
for(String line:Files.readAllLines(Paths.get(args[0]))) {String[] c=line.split(",",-1); if(c[0].equals("RESET")){afb.Clear();scenario=c[1];continue;}
double now=n(c[1]);if(!c[2].isEmpty())afb.AddSample(n(c[2]),now);afb.Step(n(c[3]),n(c[4]),n(c[5]),now);String at=scenario+" @ "+now;
eq(afb.Acceleration,n(c[6]),at+" accel");eq(afb.Throttle,n(c[7]),at+" throttle");eq(afb.Brake,n(c[8]),at+" brake");eq(afb.HoldPower,n(c[9]),at+" hold");eq(afb.HoldBrake,n(c[10]),at+" brake hold"); ck(afb.Throttle==0||afb.Brake==0,"pedal conflict");count++;}
ck(AfbPowerManager.ToNotch(0,4,8,8)==0,"release");ck(AfbPowerManager.ToNotch(1,0,8,3)==3,"cap");ck(AfbPowerManager.ToNotch(.067,0,8,8)==0,"boundary");ck(AfbPowerManager.ToNotch(.08,0,8,8)==1,"engage");ck(AfbPowerManager.ToNotch(.06,1,8,8)==1,"hold");ck(AfbPowerManager.ToNotch(.04,1,8,8)==0,"release threshold");ck(AfbPowerManager.ToNotch(.5,0,0,0)==0,"no notches");
ck(AfbPowerManager.AirBrakePosition(0,.5)==0,"air release");ck(AfbPowerManager.AirBrakePosition(.5,.2)==2,"air service");ck(AfbPowerManager.AirBrakePosition(.5,.49)==1,"air lap");ck(AfbPowerManager.AirBrakePosition(.5,.8)==0,"air reduce");
eq(AfbPowerManager.ApproachSpeed(10,0,20,.4),10,"approach endpoint");ck(AfbPowerManager.ApproachSpeed(10,500,20,.4)>AfbPowerManager.ApproachSpeed(10,100,20,.4),"approach slope");
afb.Clear();afb.AddSample(40,50);afb.Step(40,1,1,50);afb.AddSample(41,50.1);afb.Step(40,1,1,50.1);afb.AddSample(10,1);eq(afb.Acceleration,0,"rewind accel");eq(afb.HoldPower,0,"rewind hold");eq(afb.Brake,0,"rewind brake");
System.out.println("PASS: "+count+" Python-reference steps, 13 adapter checks, 3 rewind checks (mechanical Java translation of C# core). ");}}
'''
with tempfile.TemporaryDirectory() as td:
 p=Path(td);(p/'AfbPowerManager.java').write_text(s);(p/'Verify.java').write_text(harness)
 subprocess.run(['javac',str(p/'AfbPowerManager.java'),str(p/'Verify.java')],check=True)
 subprocess.run(['java','-cp',td,'Verify',str(root/'tests/AFB/reference_vectors.csv')],check=True)
