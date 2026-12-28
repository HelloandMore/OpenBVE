using System;

namespace TrainManager.AfbThrottleControl
{
    /// <summary>
    /// Stateful speed-tendency controller for AFB-style speed hold.
    /// </summary>
    public class AfbThrottleController
    {
        private enum ControlMode
        {
            Hold = 0,
            Power = 1,
            Brake = -1
        }

        private readonly double responseGain;
        private readonly double trendGain;
        private readonly double accelerationGain;
        private readonly double trendSmoothing;
        private readonly double modeHoldSeconds;
        private readonly double modeSwitchMargin;
        private readonly double demandRiseRate;
        private readonly double demandFallRate;
        private readonly double maxDemand;

        private bool hasSpeedSample;
        private double lastSpeedKmh;
        private double filteredTrendKmhPerSecond;
        private ControlMode activeMode;
        private double timeInActiveMode;
        private double smoothedDemand;

        public AfbThrottleController(
            double responseGain = 0.34,
            double trendGain = 0.34,
            double accelerationGain = 0.40,
            double trendSmoothing = 0.45,
            double modeHoldSeconds = 0.08,
            double modeSwitchMargin = 0.05,
            double demandRiseRate = 5.50,
            double demandFallRate = 3.20,
            double maxDemand = 1.00)
        {
            this.responseGain = Math.Max(0.0, responseGain);
            this.trendGain = Math.Max(0.0, trendGain);
            this.accelerationGain = Math.Max(0.0, accelerationGain);
            this.trendSmoothing = Clamp(trendSmoothing, 0.0, 1.0);
            this.modeHoldSeconds = Math.Max(0.0, modeHoldSeconds);
            this.modeSwitchMargin = Math.Max(0.0, modeSwitchMargin);
            this.demandRiseRate = Math.Max(0.01, demandRiseRate);
            this.demandFallRate = Math.Max(0.01, demandFallRate);
            this.maxDemand = Clamp(maxDemand, 0.0, 1.0);
            this.hasSpeedSample = false;
            this.lastSpeedKmh = 0.0;
            this.filteredTrendKmhPerSecond = 0.0;
            this.activeMode = ControlMode.Hold;
            this.timeInActiveMode = 0.0;
            this.smoothedDemand = 0.0;
        }

        /// <summary>
        /// Computes a signed drive command in range [-1, 1]. Positive values request power,
        /// negative values request braking, and zero requests hold.
        /// </summary>
        public double ComputeDriveCommand(double vActualKmh, double vTargetKmh, double currentAccelerationMs2, double dtSeconds, bool suspended, double decelerationDemandMs2, double decelerationCruiseMs2, double decelerationStartMs2, bool speedLimitExceeded, bool nearStopApproach)
        {
            if (suspended)
            {
                // Suspension freezes trend state and requests no traction.
                return 0.0;
            }

            double dt = Math.Max(0.0, dtSeconds);
            if (dt <= 0.0)
            {
                return 0.0;
            }

            double rawTrend;
            if (!this.hasSpeedSample)
            {
                this.hasSpeedSample = true;
                this.lastSpeedKmh = vActualKmh;
                rawTrend = 0.0;
            }
            else
            {
                rawTrend = (vActualKmh - this.lastSpeedKmh) / dt;
                this.lastSpeedKmh = vActualKmh;
            }

            this.filteredTrendKmhPerSecond =
                this.filteredTrendKmhPerSecond * (1.0 - this.trendSmoothing) + rawTrend * this.trendSmoothing;

            double error = vTargetKmh - vActualKmh;
            double absError = Math.Abs(error);
            double absTrend = Math.Abs(this.filteredTrendKmhPerSecond);
            double currentAccelerationKmhPerSecond = currentAccelerationMs2 * 3.6;
            double desiredTrendKmhPerSecond = Clamp(error * 0.45, -2.00, 2.00);
            double trendError = desiredTrendKmhPerSecond - this.filteredTrendKmhPerSecond;
            bool largePositiveDeficit = error > 3.0;
            bool severeDecelerationDemand = decelerationDemandMs2 >= decelerationStartMs2 * 1.35;
            bool urgentBrakeRequested = speedLimitExceeded || nearStopApproach || severeDecelerationDemand || (!largePositiveDeficit && decelerationDemandMs2 >= decelerationStartMs2);
            bool brakeHoldRequested = urgentBrakeRequested || (!largePositiveDeficit && decelerationDemandMs2 >= decelerationCruiseMs2);

            const double errorDeadbandKmh = 0.07;
            const double trendDeadbandKmhPerSecond = 0.05;
            const double activeModeSwitchScore = 0.05;

            double powerScore = 0.0;
            if (error > errorDeadbandKmh)
            {
                powerScore += Math.Min(2.5, (error - errorDeadbandKmh) / 1.2) * this.responseGain;
            }
            if (trendError > trendDeadbandKmhPerSecond)
            {
                powerScore += Math.Min(2.5, (trendError - trendDeadbandKmhPerSecond) / 0.6) * this.trendGain;
            }
            powerScore += Math.Max(0.0, -currentAccelerationKmhPerSecond) * this.accelerationGain * 0.45;

            double brakeScore = 0.0;
            if (error < -errorDeadbandKmh)
            {
                brakeScore += Math.Min(2.5, (-error - errorDeadbandKmh) / 1.0) * this.responseGain;
            }
            if (-trendError > trendDeadbandKmhPerSecond)
            {
                brakeScore += Math.Min(2.5, (-trendError - trendDeadbandKmhPerSecond) / 0.5) * this.trendGain;
            }
            brakeScore += Math.Max(0.0, currentAccelerationKmhPerSecond) * this.accelerationGain * 0.90;

            if (brakeHoldRequested)
            {
                double brakeBonus = 0.30 + Math.Min(0.65, Math.Max(0.0, decelerationDemandMs2 - decelerationCruiseMs2) * 0.45);
                if (!urgentBrakeRequested && absError < 0.80)
                {
                    brakeBonus *= 0.70;
                    if (error > 0.20)
                    {
                        powerScore += 0.12;
                    }
                }
                brakeScore += brakeBonus;
            }

            if (nearStopApproach)
            {
                brakeScore += 0.30;
            }

            if (largePositiveDeficit && !speedLimitExceeded && !nearStopApproach && !severeDecelerationDemand)
            {
                // Prevent dec look-ahead braking from suppressing acceleration recovery.
                brakeScore *= 0.35;
            }

            // Launch assist prevents underpower from rest while keeping response smooth.
            if (vActualKmh < 6.0 && error > 0.8)
            {
                double launchBoost = Clamp((6.0 - vActualKmh) / 6.0, 0.0, 1.0);
                powerScore += 0.35 * launchBoost;
            }

            ControlMode candidateMode;
            if (powerScore > brakeScore + activeModeSwitchScore)
            {
                candidateMode = ControlMode.Power;
            }
            else if (brakeScore > powerScore + activeModeSwitchScore)
            {
                candidateMode = ControlMode.Brake;
            }
            else
            {
                candidateMode = ControlMode.Hold;
            }

            if (!speedLimitExceeded && !nearStopApproach && absError < 0.10 && absTrend < 0.05)
            {
                candidateMode = ControlMode.Hold;
            }

            if (candidateMode != this.activeMode)
            {
                bool switchingBetweenPowerAndBrake =
                    (this.activeMode == ControlMode.Power && candidateMode == ControlMode.Brake) ||
                    (this.activeMode == ControlMode.Brake && candidateMode == ControlMode.Power);

                if (switchingBetweenPowerAndBrake && this.timeInActiveMode < this.modeHoldSeconds && !urgentBrakeRequested)
                {
                    if (candidateMode == ControlMode.Power && powerScore <= brakeScore + this.modeSwitchMargin)
                    {
                        candidateMode = this.activeMode;
                    }
                    else if (candidateMode == ControlMode.Brake && brakeScore <= powerScore + this.modeSwitchMargin)
                    {
                        candidateMode = this.activeMode;
                    }
                }

                if (candidateMode != this.activeMode)
                {
                    this.activeMode = candidateMode;
                    this.timeInActiveMode = 0.0;
                }
            }
            else
            {
                this.timeInActiveMode += dt;
            }

            double demandTarget;
            if (this.activeMode == ControlMode.Power)
            {
                demandTarget = Clamp(powerScore, 0.0, this.maxDemand);
                if (error > 6.0)
                {
                    demandTarget = Math.Max(demandTarget, 1.0);
                }
                else if (error > 3.0)
                {
                    demandTarget = Math.Max(demandTarget, 0.90);
                }
                else if (error > 1.5)
                {
                    demandTarget = Math.Max(demandTarget, 0.60);
                }

                if (error > 6.0 && this.filteredTrendKmhPerSecond < -0.6)
                {
                    demandTarget = Math.Min(1.0, Math.Max(demandTarget, 0.95));
                }
            }
            else if (this.activeMode == ControlMode.Brake)
            {
                demandTarget = Clamp(brakeScore, 0.0, this.maxDemand);
                if (urgentBrakeRequested)
                {
                    demandTarget = Math.Max(demandTarget, 0.85);
                }
                if (error < -6.0 && this.filteredTrendKmhPerSecond > 0.6)
                {
                    demandTarget = Math.Min(1.0, Math.Max(demandTarget, 0.95));
                }
            }
            else
            {
                demandTarget = 0.0;
            }

            double responseRate = demandTarget >= this.smoothedDemand ? this.demandRiseRate : this.demandFallRate;
            double maxDelta = responseRate * dt;
            this.smoothedDemand += Clamp(demandTarget - this.smoothedDemand, -maxDelta, maxDelta);
            this.smoothedDemand = Clamp01(this.smoothedDemand);

            if (this.activeMode == ControlMode.Hold || this.smoothedDemand <= 0.01)
            {
                return 0.0;
            }

            return this.activeMode == ControlMode.Power ? this.smoothedDemand : -this.smoothedDemand;
        }

        public void Reset()
        {
            this.hasSpeedSample = false;
            this.lastSpeedKmh = 0.0;
            this.filteredTrendKmhPerSecond = 0.0;
            this.activeMode = ControlMode.Hold;
            this.timeInActiveMode = 0.0;
            this.smoothedDemand = 0.0;
        }

        private static double Clamp(double value, double min, double max)
        {
            if (value < min)
            {
                return min;
            }

            if (value > max)
            {
                return max;
            }

            return value;
        }

        private static double Clamp01(double value)
        {
            return Clamp(value, 0.0, 1.0);
        }
    }
}