using System;
using System.Collections.Generic;
using System.Diagnostics;
using Xunit;
namespace AxlePhysics.Tests;

/// <summary>Enter/Stay/Exit transitions of ContactTracker fed with hand-built records.</summary>
public class ContactTrackerTests
{
    static readonly BodyId B1 = new(1), B2 = new(2), B3 = new(3), B4 = new(4);
    static readonly ColliderId C1 = new(1), C2 = new(2), C3 = new(3), C4 = new(4);

    static ContactRecord Rec(BodyId ba, BodyId bb, ColliderId ca, ColliderId cb, uint sa = 0, uint sb = 0, bool sensor = false, float sep = -0.01f, bool added = false)
    {
        var r = new ContactRecord
        {
            BodyA = ba, BodyB = bb, ColliderA = ca, ColliderB = cb,
            SubShapeA = sa, SubShapeB = sb, Sensor = sensor, Added = added,
            PointCount = 1, P0 = new ContactPoint { Separation = sep }
        };
        return r;
    }

    static List<ContactChange> Step(ContactTracker t, List<ContactRecord> recs = null, List<RemovedContact> ends = null)
    {
        var ch = new List<ContactChange>();
        t.Update(recs ?? new List<ContactRecord>(), ends ?? new List<RemovedContact>(), ch);
        return ch;
    }

    [Fact]
    public void EnterThenStayThenExit()
    {
        var t = new ContactTracker();
        var r = Rec(B1, B2, C1, C2, added: true);
        var ch = Step(t, new() { r });
        Assert.Single(ch);
        Assert.Equal(ContactPhase.Enter, ch[0].Phase);
        Assert.Equal(C1, ch[0].A); Assert.Equal(C2, ch[0].B);
        Assert.Equal(B1, ch[0].BodyA); Assert.Equal(B2, ch[0].BodyB);
        Assert.Equal(0, ch[0].RecordIndex);
        Assert.Equal(1, t.ActivePairs);

        ch = Step(t, new() { r });
        Assert.Single(ch);
        Assert.Equal(ContactPhase.Stay, ch[0].Phase);
        Assert.Equal(1, t.ActivePairs);

        ch = Step(t, ends: new() { new RemovedContact(B1, 0, B2, 0) });
        Assert.Single(ch);
        Assert.Equal(ContactPhase.Exit, ch[0].Phase);
        Assert.Equal(-1, ch[0].RecordIndex);
        Assert.Equal(0, t.ActivePairs);
    }

    [Fact]
    public void TwoSubShapesEnterOnceExitAfterLast()
    {
        var t = new ContactTracker();
        var r0 = Rec(B1, B2, C1, C2, sa: 0, sb: 0, added: true);
        var r1 = Rec(B1, B2, C1, C2, sa: 0, sb: 1, added: true);
        var ch = Step(t, new() { r0, r1 });
        Assert.Single(ch);
        Assert.Equal(ContactPhase.Enter, ch[0].Phase);

        // stay with both
        ch = Step(t, new() { r0, r1 });
        Assert.Single(ch);
        Assert.Equal(ContactPhase.Stay, ch[0].Phase);

        // end first sub-shape -> no exit yet
        ch = Step(t, new() { r1 }, new() { new RemovedContact(B1, 0, B2, 0) });
        Assert.Single(ch);
        Assert.Equal(ContactPhase.Stay, ch[0].Phase);
        Assert.Equal(1, t.ActivePairs);

        // end second -> exit
        ch = Step(t, ends: new() { new RemovedContact(B1, 0, B2, 1) });
        Assert.Single(ch);
        Assert.Equal(ContactPhase.Exit, ch[0].Phase);
        Assert.Equal(0, t.ActivePairs);
    }

    [Fact]
    public void TriangleChangeInOneStepGivesOnlyStay()
    {
        var t = new ContactTracker();
        Step(t, new() { Rec(B1, B2, C1, C2, sa: 0, sb: 0, added: true) });
        // next step: contact moved to sb=1 and sb=0 ends in same step
        var ch = Step(t, new() { Rec(B1, B2, C1, C2, sa: 0, sb: 1) }, new() { new RemovedContact(B1, 0, B2, 0) });
        Assert.Single(ch);
        Assert.Equal(ContactPhase.Stay, ch[0].Phase);
        Assert.Equal(1, t.ActivePairs);
    }

    [Fact]
    public void SwappedOrderIsSamePair()
    {
        var t = new ContactTracker();
        Step(t, new() { Rec(B1, B2, C1, C2, added: true) });
        // swapped bodies/colliders, same sub-shapes swapped: same sub-pair -> Stay, A/B follow the record
        var ch = Step(t, new() { Rec(B2, B1, C2, C1) });
        Assert.Single(ch);
        Assert.Equal(ContactPhase.Stay, ch[0].Phase);
        Assert.Equal(C2, ch[0].A); Assert.Equal(C1, ch[0].B);
        Assert.Equal(B2, ch[0].BodyA); Assert.Equal(B1, ch[0].BodyB);
        Assert.Equal(1, t.ActivePairs);
    }

    [Fact]
    public void SleepingNoRecordsGivesNothing()
    {
        var t = new ContactTracker();
        Step(t, new() { Rec(B1, B2, C1, C2, added: true) });
        var ch = Step(t); // sleeping: no records, no ends
        Assert.Empty(ch);
        Assert.Equal(1, t.ActivePairs);
    }

    [Fact]
    public void ForgetBodyGivesExitOnce()
    {
        var t = new ContactTracker();
        Step(t, new() { Rec(B1, B2, C1, C2, added: true), Rec(B1, B3, C1, C3, added: true) });
        Assert.Equal(2, t.ActivePairs);
        var ch = new List<ContactChange>();
        t.ForgetBody(B1, ch);
        Assert.Equal(2, ch.Count);
        Assert.All(ch, c => Assert.Equal(ContactPhase.Exit, c.Phase));
        Assert.Equal(0, t.ActivePairs);
        // second call: nothing left
        var ch2 = new List<ContactChange>();
        t.ForgetBody(B1, ch2);
        Assert.Empty(ch2);
    }

    [Fact]
    public void UnknownEndIgnored()
    {
        var t = new ContactTracker();
        var ch = Step(t, ends: new() { new RemovedContact(B1, 0, B2, 0) });
        Assert.Empty(ch);
        Assert.Equal(0, t.ActivePairs);
        // also ignored mid-pair
        Step(t, new() { Rec(B1, B2, C1, C2, added: true) });
        ch = Step(t, new() { Rec(B1, B2, C1, C2) }, new() { new RemovedContact(B1, 9, B2, 9) });
        Assert.Single(ch);
        Assert.Equal(ContactPhase.Stay, ch[0].Phase);
        Assert.Equal(1, t.ActivePairs);
    }

    [Fact]
    public void SensorFlagCarried()
    {
        var t = new ContactTracker();
        var ch = Step(t, new() { Rec(B1, B2, C1, C2, sensor: true, added: true) });
        Assert.Single(ch);
        Assert.True(ch[0].Sensor);
        ch = Step(t, new() { Rec(B1, B2, C1, C2, sensor: true) });
        Assert.Single(ch);
        Assert.Equal(ContactPhase.Stay, ch[0].Phase);
        Assert.True(ch[0].Sensor);
        ch = Step(t, ends: new() { new RemovedContact(B1, 0, B2, 0) });
        Assert.Single(ch);
        Assert.True(ch[0].Sensor);
    }

    [Fact]
    public void DeepestRecordChosen()
    {
        var t = new ContactTracker();
        var shallow = Rec(B1, B2, C1, C2, sa: 0, sb: 0, sep: -0.001f, added: true);
        var deep = Rec(B1, B2, C1, C2, sa: 0, sb: 1, sep: -0.05f, added: true);
        var ch = Step(t, new() { shallow, deep });
        Assert.Single(ch);
        Assert.Equal(ContactPhase.Enter, ch[0].Phase);
        Assert.Equal(1, ch[0].RecordIndex); // deepest is index 1

        // order swapped: deepest now first
        var t2 = new ContactTracker();
        ch = Step(t2, new() { deep, shallow });
        Assert.Single(ch);
        Assert.Equal(0, ch[0].RecordIndex);
    }

    [Fact]
    public void RecordOrderSwapsBodiesAndChangeFollowsBestRecord()
    {
        var t = new ContactTracker();
        var forward = Rec(B1, B2, C1, C2, added: true);
        var ch = Step(t, new() { forward });
        Assert.Single(ch);
        Assert.Equal(forward.ColliderA, ch[0].A);
        Assert.Equal(forward.ColliderB, ch[0].B);
        Assert.Equal(forward.BodyA, ch[0].BodyA);
        Assert.Equal(forward.BodyB, ch[0].BodyB);
        Assert.Equal(0, ch[0].RecordIndex);

        // stay with the order swapped: A/B and BodyA/BodyB come from this step's record.
        var swapped = Rec(B2, B1, C2, C1);
        ch = Step(t, new() { swapped });
        Assert.Single(ch);
        Assert.Equal(ContactPhase.Stay, ch[0].Phase);
        Assert.Equal(swapped.ColliderA, ch[0].A);
        Assert.Equal(swapped.ColliderB, ch[0].B);
        Assert.Equal(swapped.BodyA, ch[0].BodyA);
        Assert.Equal(swapped.BodyB, ch[0].BodyB);
        Assert.Equal(0, ch[0].RecordIndex);

        // multiple records for one pair: A/B come from the deepest (RecordIndex) record.
        var t2 = new ContactTracker();
        var shallowSwapped = Rec(B2, B1, C2, C1, sa: 0, sb: 0, sep: -0.001f, added: true);
        var deepForward = Rec(B1, B2, C1, C2, sa: 0, sb: 1, sep: -0.05f, added: true);
        var recs = new List<ContactRecord> { shallowSwapped, deepForward };
        ch = Step(t2, recs);
        Assert.Single(ch);
        int ri = ch[0].RecordIndex;
        Assert.Equal(recs[ri].ColliderA, ch[0].A);
        Assert.Equal(recs[ri].ColliderB, ch[0].B);
        Assert.Equal(recs[ri].BodyA, ch[0].BodyA);
        Assert.Equal(recs[ri].BodyB, ch[0].BodyB);

        // again swapped: the deepest record is now the swapped one.
        var deepSwapped = Rec(B2, B1, C2, C1, sa: 0, sb: 1, sep: -0.05f);
        var shallowForward = Rec(B1, B2, C1, C2, sa: 0, sb: 0, sep: -0.001f);
        recs = new List<ContactRecord> { shallowForward, deepSwapped };
        ch = Step(t2, recs);
        Assert.Single(ch);
        Assert.Equal(ContactPhase.Stay, ch[0].Phase);
        ri = ch[0].RecordIndex;
        Assert.Equal(recs[ri].ColliderA, ch[0].A);
        Assert.Equal(recs[ri].ColliderB, ch[0].B);
        Assert.Equal(recs[ri].BodyA, ch[0].BodyA);
        Assert.Equal(recs[ri].BodyB, ch[0].BodyB);
    }

    [Fact]
    public void ManyPairsBeginStayEndWithinBudget()
    {
        const int n = 20000;
        var recs = new List<ContactRecord>(n);
        var ends = new List<RemovedContact>(n);
        for (int i = 0; i < n; i++)
        {
            uint id = (uint)(i + 1);
            recs.Add(Rec(new BodyId(id), new BodyId((uint)(n + i + 1)), new ColliderId(id), new ColliderId((uint)(n + i + 1)), added: true));
            ends.Add(new RemovedContact(new BodyId(id), 0, new BodyId((uint)(n + i + 1)), 0));
        }
        var t = new ContactTracker();
        var empty = new List<RemovedContact>();
        var emptyRecs = new List<ContactRecord>();
        var ch = new List<ContactChange>(n);
        // warm-up so dictionary/list growth does not skew the timed part
        var warm = new ContactTracker();
        warm.Update(recs, empty, new List<ContactChange>());
        warm.Update(recs, empty, new List<ContactChange>());
        warm.Update(emptyRecs, ends, new List<ContactChange>());

        var sw = Stopwatch.StartNew();
        t.Update(recs, empty, ch);
        Assert.Equal(n, ch.Count);
        Assert.Equal(n, t.ActivePairs);
        ch.Clear();
        t.Update(recs, empty, ch);
        Assert.Equal(n, ch.Count);
        ch.Clear();
        t.Update(emptyRecs, ends, ch);
        Assert.Equal(n, ch.Count);
        sw.Stop();
        Assert.True(sw.Elapsed < TimeSpan.FromSeconds(1), $"took {sw.Elapsed}");
        Assert.Equal(0, t.ActivePairs);
    }

    [Fact]
    public void NoAllocationForRepeatedCycleAfterWarmUp()
    {
        const int n = 100;
        var recs = new List<ContactRecord>(n);
        var ends = new List<RemovedContact>(n);
        for (int i = 0; i < n; i++)
        {
            uint id = (uint)(i + 1);
            recs.Add(Rec(new BodyId(id), new BodyId((uint)(n + i + 1)), new ColliderId(id), new ColliderId((uint)(n + i + 1)), added: true));
            ends.Add(new RemovedContact(new BodyId(id), 0, new BodyId((uint)(n + i + 1)), 0));
        }
        var emptyRecs = new List<ContactRecord>();
        var emptyEnds = new List<RemovedContact>();
        var ch = new List<ContactChange>(n);
        var t = new ContactTracker();
        // warm-up: grow every internal list/dictionary and the pool to steady state.
        for (int k = 0; k < 5; k++)
        {
            t.Update(recs, emptyEnds, ch); ch.Clear();
            t.Update(recs, emptyEnds, ch); ch.Clear();
            t.Update(emptyRecs, ends, ch); ch.Clear();
            t.ForgetBody(new BodyId(999999), ch); ch.Clear();
        }
        long allocated = Allocations.Steady(() =>
        {
            for (int k = 0; k < 20; k++)
            {
                t.Update(recs, emptyEnds, ch); ch.Clear();
                t.Update(recs, emptyEnds, ch); ch.Clear();
                t.Update(emptyRecs, ends, ch); ch.Clear();
            }
        });
        Assert.True(allocated == 0, $"allocated {allocated} bytes");
    }

    [Fact]
    public void ForgetBodyThreePairsExitAndLaterEndsIgnored()
    {
        var t = new ContactTracker();
        var ends = new List<RemovedContact>
        {
            new(B1, 0, B2, 0), new(B1, 0, B3, 0), new(B1, 0, B4, 0),
        };
        // three pairs, all involving B1, plus a fourth pair not involving B1 that must survive.
        Step(t, new()
        {
            Rec(B1, B2, C1, C2, added: true),
            Rec(B1, B3, C1, C3, added: true),
            Rec(B1, B4, C1, C4, added: true),
            Rec(B2, B3, C2, C3, added: true),
        });
        Assert.Equal(4, t.ActivePairs);
        var ch = new List<ContactChange>();
        t.ForgetBody(B1, ch);
        Assert.Equal(3, ch.Count);
        Assert.All(ch, c => Assert.Equal(ContactPhase.Exit, c.Phase));
        Assert.Equal(1, t.ActivePairs);
        // later ends for the forgotten pairs are ignored; the surviving pair still exits normally.
        ends.Add(new RemovedContact(B2, 0, B3, 0));
        var ch2 = Step(t, ends: ends);
        Assert.Single(ch2);
        Assert.Equal(ContactPhase.Exit, ch2[0].Phase);
        Assert.Equal(C2, ch2[0].A); Assert.Equal(C3, ch2[0].B);
        Assert.Equal(0, t.ActivePairs);
    }

    [Fact]
    public void SleepingAndWakingGivesNoExitOrEnter()
    {
        using var world = new TestWorld();
        using var recorder = new ContactRecorder(world.Context);
        world.Box(new ColliderId(1), new System.Numerics.Vector3(5, 0.5f, 5), new System.Numerics.Vector3(0, -0.5f, 0));
        BodyId ball = world.Ball(new ColliderId(2), 0.5f, new System.Numerics.Vector3(0, 0.51f, 0));
        var tracker = new ContactTracker(world.IsAtRest);
        var contacts = new List<ContactRecord>(); var removed = new List<RemovedContact>(); var changes = new List<ContactChange>();
        void Step(int times)
        {
            for (int i = 0; i < times; i++) { world.Step(); recorder.Drain(contacts, removed); tracker.Update(contacts, removed, changes); contacts.Clear(); removed.Clear(); }
        }
        int Count(ContactPhase phase) => changes.FindAll(c => c.Phase == phase).Count;

        Step(60);
        Assert.True(world.IsAtRest(ball));
        world.Wake(ball); Step(60);
        Assert.Equal((1, 0), (Count(ContactPhase.Enter), Count(ContactPhase.Exit)));

        Assert.True(world.IsAtRest(ball));
        world.Teleport(ball, new System.Numerics.Vector3(0, 20, 0)); Step(1);
        Assert.Equal((1, 1), (Count(ContactPhase.Enter), Count(ContactPhase.Exit)));
    }
}
