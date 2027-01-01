using System;
using System.Collections.Generic;
using Xunit;
namespace AxlePhysics.Tests;

/// <summary>Awake-skip walk equivalence, resting sensor stays, and trigger kind flips while touching.</summary>
public class ContactTrackerRestingTests
{
    static readonly BodyId B1 = new(1), B2 = new(2), B3 = new(3), B4 = new(4);
    static readonly ColliderId C1 = new(1), C2 = new(2), C3 = new(3), C4 = new(4);

    static ContactRecord Rec(BodyId ba, BodyId bb, ColliderId ca, ColliderId cb, uint sa = 0, uint sb = 0, bool sensor = false, float sep = -0.01f)
    {
        return new ContactRecord
        {
            BodyA = ba, BodyB = bb, ColliderA = ca, ColliderB = cb,
            SubShapeA = sa, SubShapeB = sb, Sensor = sensor,
            PointCount = 1, P0 = new ContactPoint { Separation = sep }
        };
    }

    static List<ContactChange> Step(ContactTracker t, List<ContactRecord> recs = null, List<RemovedContact> ends = null)
    {
        var ch = new List<ContactChange>();
        t.Update(recs ?? new List<ContactRecord>(), ends ?? new List<RemovedContact>(), ch);
        return ch;
    }

    static (BodyId, BodyId) BodiesOf(ContactChange c) => (c.BodyA, c.BodyB);

    static string Key(ContactChange c)
    {
        var a = c.A.Value; var b = c.B.Value;
        if (a > b) (a, b) = (b, a);
        var ba = c.BodyA.Value; var bb = c.BodyB.Value;
        if (ba > bb) (ba, bb) = (bb, ba);
        return $"{c.Phase}:{a}-{b}:{ba}-{bb}:{c.Sensor}:{c.RecordIndex}";
    }

    static void AssertSameMultiset(List<ContactChange> expected, List<ContactChange> actual, string context)
    {
        Assert.True(expected.Count == actual.Count, $"{context}: expected {expected.Count} changes, got {actual.Count}");
        var counts = new Dictionary<string, int>();
        foreach (var c in expected)
        {
            var k = Key(c);
            counts[k] = counts.TryGetValue(k, out var n) ? n + 1 : 1;
        }
        foreach (var c in actual)
        {
            var k = Key(c);
            Assert.True(counts.TryGetValue(k, out var n) && n > 0, $"{context}: unexpected change {c}");
            counts[k] = n - 1;
        }
    }

    [Fact]
    public void AwakeKnownMatchesFullWalkRandomScenario()
    {
        const int bodyCount = 60;
        const int colliderSlots = 2;
        const int subShapes = 3;
        var rng = new Random(20261231);
        var atRest = new HashSet<BodyId>();
        var awakeBodies = new List<BodyId>();
        // Two trackers see the same feeds: one walks every resting sub, the other gets the awake list.
        var full = new ContactTracker(atRest.Contains);
        var known = new ContactTracker(atRest.Contains);
        var recs = new List<ContactRecord>();
        var ends = new List<RemovedContact>();
        var aChanges = new List<ContactChange>();
        var bChanges = new List<ContactChange>();
        int total = 0;

        BodyId Body(int index) => new((uint)(index + 1));
        ColliderId Collider(int body, int slot) => new((uint)(body * colliderSlots + slot + 1));

        // Start with everybody awake, then let bodies fall asleep and wake again at random.
        for (int i = 0; i < bodyCount; i++) awakeBodies.Add(Body(i));

        for (int round = 0; round < 200; round++)
        {
            // Bodies fall asleep, bodies wake up: only the awake ones are passed to the second tracker.
            awakeBodies.RemoveAll(b => rng.Next(4) == 0 ? atRest.Add(b) : false);
            foreach (var b in awakeBodies) atRest.Remove(b);
            int wakeCount = rng.Next(0, 6);
            for (int i = 0; i < wakeCount; i++)
            {
                var w = Body(rng.Next(bodyCount));
                atRest.Remove(w);
                if (!awakeBodies.Contains(w)) awakeBodies.Add(w);
            }
            // Sleeping bodies stay in the awake list sometimes; both trackers judge by isAtRest anyway.

            recs.Clear();
            ends.Clear();
            int recCount = rng.Next(0, 50);
            for (int i = 0; i < recCount; i++)
            {
                int ba = rng.Next(bodyCount);
                int bb;
                if (rng.Next(12) == 0) bb = ba;
                else
                {
                    bb = rng.Next(bodyCount);
                    if (bb == ba) bb = (bb + 1 + rng.Next(bodyCount - 1)) % bodyCount;
                }
                int slotA = rng.Next(colliderSlots);
                int slotB = rng.Next(colliderSlots);
                if (ba == bb && slotA == slotB) slotB = (slotA + 1) % colliderSlots;
                uint subA = (uint)rng.Next(subShapes);
                uint subB = (uint)rng.Next(subShapes);
                bool sensor = rng.Next(5) == 0;
                float sep = -0.001f * rng.Next(1, 100);
                if (rng.Next(2) == 0)
                    recs.Add(Rec(Body(ba), Body(bb), Collider(ba, slotA), Collider(bb, slotB), subA, subB, sensor, sep));
                else
                    recs.Add(Rec(Body(bb), Body(ba), Collider(bb, slotB), Collider(ba, slotA), subB, subA, sensor, sep));
            }
            int endCount = rng.Next(0, 25);
            for (int i = 0; i < endCount; i++)
            {
                int ea = rng.Next(bodyCount);
                int eb;
                if (rng.Next(10) == 0) eb = ea;
                else
                {
                    eb = rng.Next(bodyCount);
                    if (eb == ea) eb = (eb + 1 + rng.Next(bodyCount - 1)) % bodyCount;
                }
                uint subA = (uint)rng.Next(subShapes);
                uint subB = (uint)rng.Next(subShapes);
                if (rng.Next(2) == 0) ends.Add(new RemovedContact(Body(ea), subA, Body(eb), subB));
                else ends.Add(new RemovedContact(Body(eb), subB, Body(ea), subA));
            }

            aChanges.Clear(); bChanges.Clear();
            full.Update(recs, ends, aChanges);
            known.Update(recs, ends, bChanges, System.Runtime.InteropServices.CollectionsMarshal.AsSpan(awakeBodies), awakeKnown: true);
            AssertSameMultiset(aChanges, bChanges, $"round {round}");
            Assert.Equal(full.ActivePairs, known.ActivePairs);
            total += aChanges.Count;
        }

        Assert.True(total > 0);
    }

    [Fact]
    public void SleepingTriggerReportsStayEveryUpdate()
    {
        var atRest = new HashSet<BodyId> { B1, B2 };
        var t = new ContactTracker(atRest.Contains);
        var rec = Rec(B1, B2, C1, C2, sensor: true);
        Assert.Single(Step(t, new() { rec }));

        // The contact goes resting while both sleep: no Exit, and every update reports one sensor Stay.
        var ch = Step(t, ends: new() { new RemovedContact(B1, 0, B2, 0) });
        Assert.Single(ch);
        Assert.Equal(ContactPhase.Stay, ch[0].Phase);
        Assert.True(ch[0].Sensor);
        Assert.Equal(-1, ch[0].RecordIndex);
        Assert.Equal(1, t.ActivePairs);

        for (int i = 0; i < 3; i++)
        {
            ch = Step(t);
            Assert.Single(ch);
            Assert.Equal(ContactPhase.Stay, ch[0].Phase);
            Assert.True(ch[0].Sensor);
            Assert.Equal(-1, ch[0].RecordIndex);
            Assert.Equal(1, t.ActivePairs);
        }

        // A record in the same update replaces the resting Stay with a record Stay (same sensor kind).
        ch = Step(t, new() { rec });
        Assert.Single(ch);
        Assert.Equal(0, ch[0].RecordIndex);

        // Asleep again, then awake without a record: that ends the contact.
        Assert.Single(Step(t, ends: new() { new RemovedContact(B1, 0, B2, 0) }));
        atRest.Remove(B1); atRest.Remove(B2);
        ch = Step(t);
        Assert.Single(ch);
        Assert.Equal(ContactPhase.Exit, ch[0].Phase);
        Assert.Equal(0, t.ActivePairs);
    }

    [Fact]
    public void SolidToSensorWhileTouchingGivesExitEnterStayThenExit()
    {
        var t = new ContactTracker();
        var solid = Rec(B1, B2, C1, C2, sensor: false);
        var sensor = Rec(B1, B2, C1, C2, sensor: true);
        var ch = Step(t, new() { solid });
        Assert.Single(ch);
        Assert.Equal(ContactPhase.Enter, ch[0].Phase);
        Assert.False(ch[0].Sensor);

        ch = Step(t, new() { sensor });
        Assert.Equal(2, ch.Count);
        Assert.Equal(ContactPhase.Exit, ch[0].Phase);
        Assert.False(ch[0].Sensor);
        Assert.Equal(-1, ch[0].RecordIndex);
        Assert.Equal((C1, C2), (ch[0].A, ch[0].B));
        Assert.Equal((B1, B2), BodiesOf(ch[0]));
        Assert.Equal(ContactPhase.Enter, ch[1].Phase);
        Assert.True(ch[1].Sensor);
        Assert.Equal(0, ch[1].RecordIndex);

        ch = Step(t, new() { sensor });
        Assert.Single(ch);
        Assert.Equal(ContactPhase.Stay, ch[0].Phase);
        Assert.True(ch[0].Sensor);

        ch = Step(t, ends: new() { new RemovedContact(B1, 0, B2, 0) });
        Assert.Single(ch);
        Assert.Equal(ContactPhase.Exit, ch[0].Phase);
        Assert.True(ch[0].Sensor);
        Assert.Equal(0, t.ActivePairs);
    }

    [Fact]
    public void SensorToSolidWhileTouchingGivesExitEnterStayThenExit()
    {
        var t = new ContactTracker();
        var sensor = Rec(B1, B2, C1, C2, sensor: true);
        var solid = Rec(B1, B2, C1, C2, sensor: false);
        var ch = Step(t, new() { sensor });
        Assert.Single(ch);
        Assert.True(ch[0].Sensor);

        ch = Step(t, new() { solid });
        Assert.Equal(2, ch.Count);
        Assert.Equal(ContactPhase.Exit, ch[0].Phase);
        Assert.True(ch[0].Sensor);
        Assert.Equal(ContactPhase.Enter, ch[1].Phase);
        Assert.False(ch[1].Sensor);

        ch = Step(t, new() { solid });
        Assert.Single(ch);
        Assert.Equal(ContactPhase.Stay, ch[0].Phase);
        Assert.False(ch[0].Sensor);

        ch = Step(t, ends: new() { new RemovedContact(B1, 0, B2, 0) });
        Assert.Single(ch);
        Assert.Equal(ContactPhase.Exit, ch[0].Phase);
        Assert.False(ch[0].Sensor);
        Assert.Equal(0, t.ActivePairs);
    }

    [Fact]
    public void FlipThenEndingInSameUpdateEndsOnceWithOldKind()
    {
        var t = new ContactTracker();
        Step(t, new() { Rec(B1, B2, C1, C2, sensor: false) });
        // The record says sensor, but the pair also ends this step: behaves as before (one solid Exit).
        var ch = Step(t, new() { Rec(B1, B2, C1, C2, sensor: true) }, new() { new RemovedContact(B1, 0, B2, 0) });
        Assert.Single(ch);
        Assert.Equal(ContactPhase.Exit, ch[0].Phase);
        Assert.False(ch[0].Sensor);
        Assert.Equal(0, t.ActivePairs);
    }

    [Fact]
    public void EnteringPairTakesTheKindOfItsDeepestRecord()
    {
        var t = new ContactTracker();
        var solidDeep = Rec(B1, B2, C1, C2, sa: 0, sb: 0, sensor: false, sep: -0.05f);
        var sensorShallow = Rec(B1, B2, C1, C2, sa: 0, sb: 1, sensor: true, sep: -0.001f);
        var ch = Step(t, new() { solidDeep, sensorShallow });
        Assert.Single(ch);
        Assert.Equal(ContactPhase.Enter, ch[0].Phase);
        Assert.False(ch[0].Sensor);
        Assert.Equal(0, ch[0].RecordIndex);

        // The next step is all sensor records: flip to sensor, deepest sensor record wins.
        var sensorDeep = Rec(B1, B2, C1, C2, sa: 0, sb: 0, sensor: true, sep: -0.05f);
        var sensorShallow2 = Rec(B1, B2, C1, C2, sa: 0, sb: 1, sensor: true, sep: -0.001f);
        ch = Step(t, new() { sensorDeep, sensorShallow2 });
        Assert.Equal(2, ch.Count);
        Assert.Equal(ContactPhase.Exit, ch[0].Phase);
        Assert.False(ch[0].Sensor);
        Assert.Equal(ContactPhase.Enter, ch[1].Phase);
        Assert.True(ch[1].Sensor);
        Assert.Equal(0, ch[1].RecordIndex);
    }

    [Fact]
    public void RestingPairFlipsKindAndWakesCleanly()
    {
        var atRest = new HashSet<BodyId> { B1, B2 };
        var t = new ContactTracker(atRest.Contains);
        var solid = Rec(B1, B2, C1, C2, sensor: false);
        var sensor = Rec(B1, B2, C1, C2, sensor: true);

        // Solid contact rests untouched while the bodies sleep.
        var ch = Step(t, new() { solid });
        Assert.Single(ch);
        ch = Step(t, ends: new() { new RemovedContact(B1, 0, B2, 0) });
        Assert.Empty(ch);
        Assert.Equal(1, t.ActivePairs);
        ch = Step(t);
        Assert.Empty(ch); // a resting solid reports nothing

        // isTrigger flips while touching and sleeping: Exit(solid), Enter(sensor), no Stay yet.
        ch = Step(t, new() { sensor });
        Assert.Equal(2, ch.Count);
        Assert.Equal(ContactPhase.Exit, ch[0].Phase);
        Assert.False(ch[0].Sensor);
        Assert.Equal(-1, ch[0].RecordIndex);
        Assert.Equal(ContactPhase.Enter, ch[1].Phase);
        Assert.True(ch[1].Sensor);
        Assert.Equal(0, ch[1].RecordIndex);
        Assert.Equal(1, t.ActivePairs);

        // Still asleep: the now-sensor pair reports its resting Stay every update.
        ch = Step(t, ends: new() { new RemovedContact(B1, 0, B2, 0) });
        Assert.Single(ch);
        Assert.Equal(ContactPhase.Stay, ch[0].Phase);
        Assert.True(ch[0].Sensor);
        Assert.Equal(-1, ch[0].RecordIndex);

        // Flip back while resting: Exit(sensor), Enter(solid), then silence while asleep.
        ch = Step(t, new() { solid });
        Assert.Equal(2, ch.Count);
        Assert.Equal(ContactPhase.Exit, ch[0].Phase);
        Assert.True(ch[0].Sensor);
        Assert.Equal(ContactPhase.Enter, ch[1].Phase);
        Assert.False(ch[1].Sensor);
        ch = Step(t, ends: new() { new RemovedContact(B1, 0, B2, 0) });
        Assert.Empty(ch);

        // Wake without a record: one solid Exit, and the pair is gone.
        atRest.Remove(B1); atRest.Remove(B2);
        ch = Step(t);
        Assert.Single(ch);
        Assert.Equal(ContactPhase.Exit, ch[0].Phase);
        Assert.False(ch[0].Sensor);
        Assert.Equal(0, t.ActivePairs);
    }

    [Fact]
    public void RestingSensorFlipsToSolidAndStaysQuietWhileAsleep()
    {
        var atRest = new HashSet<BodyId> { B1, B2 };
        var t = new ContactTracker(atRest.Contains);
        var sensor = Rec(B1, B2, C1, C2, sensor: true);
        Step(t, new() { sensor });
        var ch = Step(t, ends: new() { new RemovedContact(B1, 0, B2, 0) });
        Assert.Single(ch); // resting sensor Stay
        Assert.Equal(ContactPhase.Stay, ch[0].Phase);
        Assert.True(ch[0].Sensor);

        ch = Step(t, new() { Rec(B1, B2, C1, C2, sensor: false) });
        Assert.Equal(2, ch.Count);
        Assert.Equal(ContactPhase.Exit, ch[0].Phase);
        Assert.True(ch[0].Sensor);
        Assert.Equal(ContactPhase.Enter, ch[1].Phase);
        Assert.False(ch[1].Sensor);

        ch = Step(t, ends: new() { new RemovedContact(B1, 0, B2, 0) });
        Assert.Empty(ch); // solid pairs rest silently
        Assert.Equal(1, t.ActivePairs);

        // Sleeping trigger again, then wake: the pair flips back and ends as solid.
        ch = Step(t, new() { sensor });
        Assert.Equal(2, ch.Count);
        Assert.True(ch[0].Sensor == false);
        Assert.True(ch[1].Sensor);
        ch = Step(t, ends: new() { new RemovedContact(B1, 0, B2, 0) });
        Assert.Single(ch);
        Assert.Equal(ContactPhase.Stay, ch[0].Phase);
        Assert.True(ch[0].Sensor);

        atRest.Remove(B1);
        ch = Step(t);
        Assert.Single(ch);
        Assert.Equal(ContactPhase.Exit, ch[0].Phase);
        Assert.True(ch[0].Sensor);
        Assert.Equal(0, t.ActivePairs);
    }

    [Fact]
    public void RestingPairForgetExitsWithCurrentKind()
    {
        var atRest = new HashSet<BodyId> { B1, B2 };
        var t = new ContactTracker(atRest.Contains);
        Step(t, new() { Rec(B1, B2, C1, C2, sensor: true) });
        var ch = Step(t, ends: new() { new RemovedContact(B1, 0, B2, 0) });
        Assert.Single(ch); // resting sensor Stay
        Assert.True(ch[0].Sensor);

        // Flip to solid while resting, then forget the body: Exit must be solid, not stale sensor.
        Step(t, new() { Rec(B1, B2, C1, C2, sensor: false) });
        var forget = new List<ContactChange>();
        t.ForgetBody(B1, forget);
        Assert.Single(forget);
        Assert.Equal(ContactPhase.Exit, forget[0].Phase);
        Assert.False(forget[0].Sensor);
        Assert.Equal(0, t.ActivePairs);

        // No resting sensor leftover: waking step stays quiet.
        atRest.Remove(B1); atRest.Remove(B2);
        Assert.Empty(Step(t));
    }
    }
