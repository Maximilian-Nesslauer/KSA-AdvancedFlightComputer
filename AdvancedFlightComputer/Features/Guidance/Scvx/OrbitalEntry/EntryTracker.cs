namespace AdvancedFlightComputer.Guidance.Scvx.OrbitalEntry;

/// <summary>
/// Flies an entry plan: drag and sink-rate feedback on the plan's vertical L/D, bank from the measured L/D, the bank's side from a heading-error band, and a roll that slews through lift-up on a reversal.
///
///   u_cmd = u_ref(e) + (w^2 H / D^2)(D - D_ref(e)) - (2 zeta w / D)(hdot - hdot_ref(e))
///   |bank| = acos(u_cmd / (L/D)_measured)
///
/// The two gains put the drag error on a damped spring of natural frequency w (Shuttle entry guidance's form, derived from dD/D = -dh/H). The tracker's bank reaches further than the plan's (OverbankDeg against BankMaxDeg), so it has room to absorb a spike in L/D or a climb the plan did not foresee; past the plan's limit is ordinary tracking, with no state or timer of its own.
///
/// THE CROSSRANGE'S FLOOR: the plan's CrossrangeBankDeg (EntryCrossrange) is the least bank the tracker flies too. Wanting more lift up than that, it holds the floor and lets the drag run: the downrange is the deorbit's to set, the crossrange is not, and at lift-up nothing turns the craft (2026-12-10: 0 deg bank for minutes, 92 km across at the hand-over).
///
/// The side: the bank turns the lift towards the site, and reverses when the heading error to the site, the angle between the ground track and the great circle to the site, leaves a band (ReversalBandDeg, narrowing at low speed).
///
/// Positive bank lifts to the right of the flight path. A positive heading error means the site is to the left.
/// </summary>
public sealed class EntryTracker
{
    public enum Phase { PreEntry, Tracking, HandOver, NoPlan }

    public readonly record struct Input(
        double Dt,
        double E,                 // normalised energy now
        double DragMs2,           // measured drag acceleration
        double HdotMs,
        double LiftToDrag,        // measured
        double ScaleHeightM,      // local, from the atmosphere table
        double HeadingErrorRad,   // the site's bearing off the ground track, + to the left
        double SpeedNorm,         // normalised speed
        EntryPlan? Plan,
        bool InAtmosphere = false,   // below the top of the air
        double BankAccelDegS2 = double.NaN);  // the angular acceleration the craft can spare about the airflow, deg/s^2 (its attitude controller's); NaN: unknown

    public readonly record struct Output(
        Phase Phase,
        double BankDeg,           // signed, as flown (slewed)
        double BankTargetDeg,     // signed, before the slew
        double UCmd,
        double DragRefMs2,
        double HdotRefMs,
        double BankRefDeg,        // the plan's, unsigned
        double DeadbandRad,
        int Side,                 // +1 right, -1 left
        bool Reversing,
        bool Overbanked,
        bool LiftUpLimit,
        bool LiftDownLimit,
        string Status);

    readonly EntryConfig _cfg;
    double _bank;            // signed, as flown
    int _side;               // 0 until the first roll
    bool _reversing;
    double _bankRate;        // the slew's own rate, deg/s, where the craft's authority shapes it
    double _bankAccel = double.NaN;
    bool _inAir;
    double _uFilt = double.NaN;
    double _dragF = double.NaN, _hdotF = double.NaN;

    public EntryTracker(EntryConfig cfg) => _cfg = cfg;

    public double BankDeg => _bank;
    public int Side => _side;

    /// <summary>The drag has reached the start value once: from then on the tracker flies the plan, whatever the drag does next. A lifting craft pulled up out of the thin air at its first touch (2026-11-21) and, unlatched, went back to lift-up and floated on.</summary>
    public bool InAir => _inAir;

    /// <summary>Takes the craft over in the air from another guidance, at the bank and side it flies.</summary>
    public void Take(double bankDeg, int side)
    {
        Reset();
        _bank = bankDeg;
        _side = side;
        _inAir = true;
    }

    public void Reset()
    {
        _bank = 0;
        _side = 0;
        _reversing = false;
        _bankRate = 0;
        _inAir = false;
        _uFilt = double.NaN;
        _dragF = _hdotF = double.NaN;
    }

    /// <summary>Slew the flown bank toward zero at the configured roll rate and clear tracker state once wings are level.</summary>
    public double SlewToLevel(double dt)
    {
        double step = _cfg.RollRateDegS * Math.Max(dt, 0.0);
        if (Math.Abs(_bank) <= step)
            Reset();
        else
            _bank -= Math.Sign(_bank) * step;
        return _bank;
    }

    public Output Update(in Input inp)
    {
        var cfg = _cfg;
        double db = cfg.ReversalBand(inp.SpeedNorm);
        _bankAccel = inp.BankAccelDegS2;

        if (inp.Plan == null)
            return Hold(inp, Phase.NoPlan, db, "NO PLAN: HOLDING BANK");

        if (inp.E >= inp.Plan.EF)
            return Hold(inp, Phase.HandOver, db, "HAND-OVER ENERGY REACHED");

        // Takes hold on the first touch of the air, latched: inside the atmosphere where EngageInAtmosphere, or at the start drag.
        if (inp.DragMs2 >= cfg.StartDrag || (cfg.EngageInAtmosphere && inp.InAtmosphere))
            _inAir = true;
        if (!_inAir)
        {
            Slew(0.0, inp.Dt);
            return new Output(Phase.PreEntry, _bank, 0, 0, 0, 0, 0, db, _side, false, false, false, false,
                cfg.EngageInAtmosphere ? "PRE-ENTRY: LIFT-UP UNTIL THE AIR" : $"PRE-ENTRY: LIFT-UP UNTIL DRAG {cfg.StartDrag:F2} m/s^2");
        }

        // In the air but short of the plan's start: the bank the coast to it was predicted with, on the side towards the site. The plan's first reference is for a state not reached yet, and tracking it would ask the near-vacuum for drag it does not have (2026-11-21: 112 deg overbank for 20 minutes at 190 to 105 km).
        if (inp.E < inp.Plan.E0)
        {
            if (_side == 0) _side = inp.HeadingErrorRad > 0 ? -1 : 1;
            double coastBank = _side * cfg.PreStartBankDeg;
            Slew(coastBank, inp.Dt);
            return new Output(Phase.PreEntry, _bank, coastBank, 0, 0, 0, cfg.PreStartBankDeg, db, _side, false, false, false, false,
                $"COASTING TO THE AIR AT {cfg.PreStartBankDeg:F0} deg BANK UNTIL THE PLAN TAKES HOLD");
        }

        var p = inp.Plan.At(inp.E);
        // The measured drag and sink rate, lightly low-passed: the flaps and the bank stir them faster than the drag loop should answer.
        double km = cfg.MeasureSmoothS > 0 ? Math.Clamp(inp.Dt / cfg.MeasureSmoothS, 0.0, 1.0) : 1.0;
        _dragF = double.IsNaN(_dragF) ? inp.DragMs2 : _dragF + km * (inp.DragMs2 - _dragF);
        _hdotF = double.IsNaN(_hdotF) ? inp.HdotMs : _hdotF + km * (inp.HdotMs - _hdotF);
        // The gains are 1/D and 1/D^2, taken at the plan's reference drag (smooth, where the measured drag is not) and at no less than GainDragFloor, which matters at the first wisp of air.
        double d = Math.Max(p.DragMs2, cfg.GainDragFloor);
        double w = cfg.TrackOmega, z = cfg.TrackZeta;
        double f1 = w * w * inp.ScaleHeightM / (d * d);
        double f2 = 2 * z * w / d;
        double ld = Math.Max(inp.LiftToDrag, 1e-3);
        // The feedback trims the plan, within FeedbackShare of the craft's L/D either way: held to that, it cannot throw the bank from one limit to the other.
        double fbMax = cfg.FeedbackShare * ld;
        double fb = Math.Clamp(f1 * (_dragF - p.DragMs2) - f2 * (_hdotF - p.HdotMs), -fbMax, fbMax);
        double uRaw = p.U + fb;

        double over = cfg.OverbankDeg * Math.PI / 180;
        // The crossrange's floor: the most lift up the tracker may ask for is the lift at that bank.
        double floorDeg = Math.Clamp(inp.Plan.CrossrangeBankDeg, 0.0, cfg.BankMaxDeg);
        double cosFloor = Math.Cos(floorDeg * Math.PI / 180);
        bool liftUp = uRaw >= ld * cosFloor;
        bool liftDown = uRaw <= ld * Math.Cos(over);

        // SMOOTHED: the command is held to what the craft can give, then low-passed, so a reference that steps (a new plan) or swings faster than the craft can follow is eased in rather than flipping the bank between its limits.
        double uSat = Math.Clamp(uRaw, ld * Math.Cos(over), ld * cosFloor);
        if (double.IsNaN(_uFilt)) _uFilt = uSat;
        double k = cfg.CommandSmoothS > 0 ? Math.Clamp(inp.Dt / cfg.CommandSmoothS, 0.0, 1.0) : 1.0;
        _uFilt += k * (uSat - _uFilt);
        double uCmd = _uFilt;
        double cosB = uCmd / ld;
        // The limit flags from the smoothed command, so they do not flicker with the raw feedback.
        liftUp &= cosB >= Math.Min(cosFloor, 1.0) - 0.005;
        liftDown &= cosB <= Math.Cos(over) + 0.005;
        double bankMag = Math.Acos(Math.Clamp(cosB, Math.Cos(over), cosFloor)) * 180 / Math.PI;

        // Past the plan's largest bank is still just tracking: flagged for the log, with nothing else of its own.
        bool overbankHeld = bankMag > cfg.BankMaxDeg;

        // Side: first roll towards the target, then reverse whenever the crossrange leaves the deadband.
        int prevSide = _side;
        if (_side == 0) _side = inp.HeadingErrorRad > 0 ? -1 : 1;
        if (inp.HeadingErrorRad > db) _side = -1;
        else if (inp.HeadingErrorRad < -db) _side = 1;
        if (prevSide != 0 && _side != prevSide) _reversing = true;

        double target = _side * bankMag;
        // A reversal rolls at the full rate; tracking at its own, gentler one.
        Slew(target, inp.Dt, _reversing ? cfg.RollRateDegS : cfg.TrackRollRateDegS);
        if (_reversing && Math.Abs(_bank - target) < 1.0) _reversing = false;

        string status;
        if (_reversing) status = $"ROLL REVERSAL TO THE {(_side > 0 ? "RIGHT" : "LEFT")}";
        else if (liftUp) status = floorDeg >= 0.5
            ? $"AT {floorDeg:F0} deg BANK, THE LEAST THE CROSSRANGE NEEDS: THE TRACKER WANTS MORE LIFT UP"
            : "AT LIFT-UP: THE TRACKER WANTS MORE LIFT THAN THE CRAFT HAS";
        else if (liftDown) status = $"AT {cfg.OverbankDeg:F0} deg BANK: THE TRACKER WANTS MORE LIFT DOWN THAN IT MAY USE";
        else
        {
            double err = inp.DragMs2 - p.DragMs2;
            string trend = Math.Abs(err) < 0.05 * Math.Max(p.DragMs2, 1) ? "ON PROFILE"
                         : err > 0 ? "DRAG HIGH: CLIMBING BACK" : "DRAG LOW: SINKING TO PROFILE";
            status = $"TRACKING DRAG - {trend}";
        }

        return new Output(Phase.Tracking, _bank, target, uCmd, p.DragMs2, p.HdotMs, p.BankRefDeg, db, _side,
                          _reversing, overbankHeld, liftUp, liftDown, status);
    }

    Output Hold(in Input inp, Phase phase, double db, string status)
        => new(phase, _bank, _bank, 0, 0, 0, 0, db, _side, false, false, false, false, status);

    /// <summary>Move the flown bank towards the target at the roll rate. A sign change passes through zero, so a reversal rolls through lift-up.</summary>
    /// <summary>The share of the craft's spare acceleration about the airflow the bank's slew counts on (the rest is the attitude controller's to close errors with).</summary>
    const double BankAccelShare = 0.5;

    /// <summary>
    /// Moves the bank towards <paramref name="target"/> at up to <paramref name="rateDegS"/>. Where the craft's spare acceleration about the airflow is known (Input.BankAccelDegS2), the slew is held to what the craft can follow, a reference governor: its rate grows and falls by no more than BankAccelShare of that acceleration a second, and it is never faster than it can stop from in the bank left, sqrt(2 a delta). A bank swung faster than the craft can turn only runs away from it, and the surfaces slam from stop to stop chasing it (2026-11-21).
    /// </summary>
    void Slew(double target, double dt, double rateDegS = double.NaN)
    {
        double rate = double.IsFinite(rateDegS) ? rateDegS : _cfg.RollRateDegS;
        double diff = target - _bank;
        if (!(double.IsFinite(_bankAccel) && _bankAccel > 0.0) || !(dt > 0.0))
        {
            double step = rate * dt;
            _bank += Math.Abs(diff) <= step ? diff : Math.Sign(diff) * step;
            _bankRate = 0.0;
            return;
        }
        double a = BankAccelShare * _bankAccel;
        double want = Math.Sign(diff) * Math.Min(rate, Math.Sqrt(2.0 * a * Math.Abs(diff)));
        _bankRate += Math.Clamp(want - _bankRate, -a * dt, a * dt);
        double move = _bankRate * dt;
        if (Math.Abs(move) >= Math.Abs(diff) && Math.Sign(move) == Math.Sign(diff))
        {
            _bank = target;
            _bankRate = 0.0;
        }
        else
            _bank += move;
    }
}
