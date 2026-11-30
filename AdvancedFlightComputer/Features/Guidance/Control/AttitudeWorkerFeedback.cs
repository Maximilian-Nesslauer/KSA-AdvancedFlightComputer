#nullable disable

namespace AdvancedFlightComputer.Features.Guidance;

using Brutal.Numerics;
using KSA;

internal static partial class AttitudeController
{
    /// <summary>
    /// WORKER FEEDBACK: the controller's feedback law as one frame's step leaves it, for the vehicle worker to evaluate at every run of the flight computer on that run's
    /// state (KsaGimbalControl's Lsq pass, through its Command's Law). Immutable once built: the main thread builds a new one each frame and publishes it whole.
    ///  - The target is its axes in CCI at <see cref="T0"/>, turned on at its rate to the run's instant (AdvanceColumns), and the error is taken against the run's attitude
    ///    (ErrorFromColumns) and rate.
    ///  - The capture (pointing and roll apart, capped, or the square-root law of AuthorityCapture on the frame's spare acceleration) and the PD are the frame's own
    ///    (Feedback, which the frame's step also uses); the gyroscopic torque is the run's; the integral and the air's moment, slow, are the frame's (ConstantNm).
    ///  - The deadband's verdict is the frame's (FeedbackOn): a hysteresis decided per frame.
    /// </summary>
    internal sealed class WorkerFeedback : IGimbalTorqueLaw
    {
        internal readonly UniverseTime T0;
        internal readonly double3 C0, C1, C2, TargetRateCci;
        internal readonly double3 Mx, My, Mz;
        internal readonly double Ixx, Iyy, Izz;
        internal readonly bool RollFree;
        internal readonly double Kp, Kd, KpRoll, KdRoll, CaptureMaxRadS;
        /// <summary>The roll's own capture cap, rad/s (NaN: the pointing's), and the roll acceleration a fast roll is held to stopping from, rad/s^2 (NaN: not held).</summary>
        internal readonly double RollCaptureRadS, RollAccelRadS2;
        internal readonly bool AuthorityCapture;
        /// <summary>The acceleration the craft can spare about each model axis, rad/s^2, for the square-root capture.</summary>
        internal readonly double3 Spare;
        internal readonly bool FeedbackOn;
        /// <summary>The integral less the air's moment, body axes, N m: held at the frame's.</summary>
        internal readonly double3 ConstantNm;

        internal WorkerFeedback(UniverseTime t0, double3 c0, double3 c1, double3 c2, double3 targetRateCci, double3 mx, double3 my, double3 mz,
                                double ixx, double iyy, double izz, bool rollFree, double kp, double kd, double kpRoll, double kdRoll, double captureMaxRadS,
                                double rollCaptureRadS, double rollAccelRadS2, bool authorityCapture, double3 spare, bool feedbackOn, double3 constantNm)
        {
            T0 = t0;
            C0 = c0; C1 = c1; C2 = c2; TargetRateCci = targetRateCci;
            Mx = mx; My = my; Mz = mz;
            Ixx = ixx; Iyy = iyy; Izz = izz;
            RollFree = rollFree;
            Kp = kp; Kd = kd; KpRoll = kpRoll; KdRoll = kdRoll; CaptureMaxRadS = captureMaxRadS;
            RollCaptureRadS = rollCaptureRadS; RollAccelRadS2 = rollAccelRadS2;
            AuthorityCapture = authorityCapture;
            Spare = spare;
            FeedbackOn = feedbackOn;
            ConstantNm = constantNm;
        }

        /// <summary>
        /// The feedback torque, body axes, N m: I kd (w_capture + rate error), pointing and roll each on its own gains and capture (see the class); none inside the deadband.
        /// <paramref name="rateError"/> is the target's rate less the body's, body axes.
        /// </summary>
        internal double3 Feedback(double3 thetaPoint, double3 thetaRoll, double3 rateError)
        {
            if (!FeedbackOn)
                return default;
            double3 rateRoll = double3.Dot(rateError, Mz) * Mz, ratePoint = rateError - rateRoll;
            double3 capturePoint, captureRoll;
            if (AuthorityCapture)
            {
                double rollCap = double.IsFinite(RollCaptureRadS) ? RollCaptureRadS : CaptureMaxRadS;
                capturePoint = SqrtCapture(thetaPoint, Kd > 0.0 ? Kp / Kd : 0.0, CaptureMaxRadS, Math.Min(Spare.X, Spare.Y));
                captureRoll = SqrtCapture(thetaRoll, KdRoll > 0.0 ? KpRoll / KdRoll : 0.0, rollCap, Spare.Z);
            }
            else
            {
                double rollCaptureMax = CaptureMaxRadS;
                if (double.IsFinite(RollCaptureRadS))
                {
                    rollCaptureMax = RollCaptureRadS;
                    if (double.IsFinite(RollAccelRadS2))
                        rollCaptureMax = Math.Min(rollCaptureMax, Math.Max(Math.Sqrt(2.0 * RollBrakingShare * RollAccelRadS2 * thetaRoll.Length()), CaptureMaxRadS));
                }
                capturePoint = Capped(Kd > 0.0 ? Kp / Kd * thetaPoint : default, CaptureMaxRadS);
                captureRoll = Capped(KdRoll > 0.0 ? KpRoll / KdRoll * thetaRoll : default, rollCaptureMax);
            }
            return Inertia(Kd * (capturePoint + ratePoint) + KdRoll * (captureRoll + rateRoll), Mx, My, Mz, Ixx, Iyy, Izz);
        }

        /// <summary>
        /// Vehicle worker, at a run of the flight computer: the controller's whole demand at that run's state, body (assembly) axes, N m: the feedback on the error to the
        /// target turned on to <paramref name="nav"/>'s instant, the gyroscopic torque at its rate, and the frame's integral less the air's moment.
        /// </summary>
        public double3 DemandAt(in FlightComputerNavigation nav)
        {
            double3 c0 = C0, c1 = C1, c2 = C2;
            AdvanceColumns(ref c0, ref c1, ref c2, TargetRateCci, (nav.Time - T0).Seconds());
            doubleQuat cci2Body = doubleQuat.Inverse(nav.Body2Cci);
            ErrorFromColumns(c0, c1, c2, cci2Body, Mz, RollFree, out _, out double3 thetaPoint, out double3 thetaRoll);
            double3 w = nav.BodyRates;
            double3 rateError = TargetRateCci.Transform(cci2Body) - w;
            double3 gyro = double3.Cross(w, Inertia(w, Mx, My, Mz, Ixx, Iyy, Izz));
            double3 demand = Feedback(thetaPoint, thetaRoll, rateError) + gyro + ConstantNm;
            return double.IsFinite(demand.X) && double.IsFinite(demand.Y) && double.IsFinite(demand.Z) ? demand : ConstantNm;
        }
    }
}
