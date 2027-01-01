using System;
using System.Collections.Generic;
using System.Diagnostics;
using Xunit;
namespace AxlePhysics.Tests;

/// <summary>ForgetBody exits only the forgotten body's pairs, in the old scan order, and keeps its bookkeeping exact.</summary>
public class ContactTrackerForgetTests
{
    static readonly BodyId B1 = new(1), B2 = new(2), B3 = new(3);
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

    static void AssertSameChanges(List<ContactChange> expected, List<ContactChange> actual, string context)
    {
        Assert.True(expected.Count == actual.Count, $"{context}: expected {expected.Count} changes, got {actual.Count}");
        for (int i = 0; i < expected.Count; i++)
            Assert.True(expected[i].Equals(actual[i]), $"{context}: change {i} expected {expected[i]}, got {actual[i]}");
    }

    struct SubKey : IEquatable<SubKey>
    {
        public BodyId BodyA, BodyB;
        public uint SubShapeA, SubShapeB;
        public bool Equals(SubKey o) =>
            (BodyA.Equals(o.BodyA) && BodyB.Equals(o.BodyB) && SubShapeA == o.SubShapeA && SubShapeB == o.SubShapeB) ||
            (BodyA.Equals(o.BodyB) && BodyB.Equals(o.BodyA) && SubShapeA == o.SubShapeB && SubShapeB == o.SubShapeA);
        public override bool Equals(object obj) => obj is SubKey k && Equals(k);
        public override int GetHashCode()
        {
            unchecked
            {
                int h1 = BodyA.Value.GetHashCode() ^ (int)SubShapeA;
                int h2 = BodyB.Value.GetHashCode() ^ (int)SubShapeB;
                int lo = h1 < h2 ? h1 : h2, hi = h1 < h2 ? h2 : h1;
                return hi * 397 ^ lo;
            }
        }
    }

    struct PairKey : IEquatable<PairKey>
    {
        public ColliderId A, B;
        public bool Equals(PairKey o) => (A.Equals(o.A) && B.Equals(o.B)) || (A.Equals(o.B) && B.Equals(o.A));
        public override bool Equals(object obj) => obj is PairKey k && Equals(k);
        public override int GetHashCode()
        {
            unchecked
            {
                int va = A.Value.GetHashCode(), vb = B.Value.GetHashCode();
                return (int)(va ^ vb) * 397 + (va < vb ? va : vb) * 31;
            }
        }
    }

    sealed class RefPair
    {
        public ColliderId A, B;
        public BodyId BodyA, BodyB;
        public bool Sensor;
        public int Count;
        public bool EnteredThisUpdate, SawRecordThisUpdate, HasBestRecord;
        public int BestRecordIndex;
        public float BestSeparation;
        public bool BestSensor;
        public int PendingListIndex = -1, PendingExitIndex = -1;
    }

    /// <summary>Brute-force model of the tracker's update rules; forget rescans all pairs like the old implementation.</summary>
    sealed class RefTracker
    {
        readonly Dictionary<SubKey, RefPair> subMap = new();
        readonly Dictionary<PairKey, RefPair> pairMap = new();
        readonly List<RefPair> pairs = new();
        readonly List<RefPair> pendingExits = new();
        readonly List<RefPair> pendingEntersStays = new();
        public int ActivePairs => pairs.Count;

        public void Update(IReadOnlyList<ContactRecord> contacts, IReadOnlyList<RemovedContact> ended, List<ContactChange> changes)
        {
            pendingExits.Clear();
            pendingEntersStays.Clear();
            for (int i = 0; i < pairs.Count; i++)
            {
                var p = pairs[i];
                p.EnteredThisUpdate = false;
                p.SawRecordThisUpdate = false;
                p.HasBestRecord = false;
                p.BestRecordIndex = -1;
                p.BestSeparation = float.PositiveInfinity;
                p.PendingListIndex = -1;
                p.PendingExitIndex = -1;
            }
            for (int i = 0; i < contacts.Count; i++)
            {
                var r = contacts[i];
                var sub = new SubKey { BodyA = r.BodyA, BodyB = r.BodyB, SubShapeA = r.SubShapeA, SubShapeB = r.SubShapeB };
                var key = new PairKey { A = r.ColliderA, B = r.ColliderB };
                if (!pairMap.TryGetValue(key, out var st))
                {
                    st = new RefPair { A = r.ColliderA, B = r.ColliderB, BodyA = r.BodyA, BodyB = r.BodyB, Sensor = r.Sensor };
                    pairMap[key] = st;
                    pairs.Add(st);
                }
                // Going on under other colliders means an end for the old pair.
                if (subMap.TryGetValue(sub, out var before) && !ReferenceEquals(before, st)) EndSub(sub, before);
                if (!subMap.ContainsKey(sub))
                {
                    subMap[sub] = st;
                    if (st.Count == 0)
                    {
                        st.EnteredThisUpdate = true;
                        st.Sensor = r.Sensor;
                        st.BodyA = r.BodyA; st.BodyB = r.BodyB;
                    }
                    st.Count++;
                }
                st.SawRecordThisUpdate = true;
                float sep = DeepestSeparation(in r);
                if (!st.HasBestRecord || sep < st.BestSeparation)
                {
                    st.HasBestRecord = true;
                    st.BestSeparation = sep;
                    st.BestRecordIndex = i;
                    st.BestSensor = r.Sensor;
                }
                if (st.PendingListIndex < 0)
                {
                    st.PendingListIndex = pendingEntersStays.Count;
                    pendingEntersStays.Add(st);
                }
            }
            for (int i = 0; i < ended.Count; i++)
            {
                var e = ended[i];
                var sub = new SubKey { BodyA = e.BodyA, BodyB = e.BodyB, SubShapeA = e.SubShapeA, SubShapeB = e.SubShapeB };
                if (!subMap.TryGetValue(sub, out var st))
                {
                    var rev = new SubKey { BodyA = e.BodyB, BodyB = e.BodyA, SubShapeA = e.SubShapeB, SubShapeB = e.SubShapeA };
                    if (!subMap.TryGetValue(rev, out st)) continue;
                    sub = rev;
                }
                EndSub(sub, st);
            }
            for (int i = 0; i < pendingEntersStays.Count; i++)
            {
                var st = pendingEntersStays[i];
                if (st.EnteredThisUpdate)
                {
                    st.Sensor = st.BestSensor;
                    var rec = contacts[st.BestRecordIndex];
                    changes.Add(new ContactChange(ContactPhase.Enter, rec.ColliderA, rec.ColliderB, rec.BodyA, rec.BodyB, st.BestSensor, st.BestRecordIndex));
                }
                else if (st.Count > 0 && st.BestSensor != st.Sensor)
                {
                    // isTrigger was switched while touching: the old kind ends and the new one starts.
                    var rec = contacts[st.BestRecordIndex];
                    changes.Add(new ContactChange(ContactPhase.Exit, st.A, st.B, st.BodyA, st.BodyB, st.Sensor, -1));
                    changes.Add(new ContactChange(ContactPhase.Enter, rec.ColliderA, rec.ColliderB, rec.BodyA, rec.BodyB, st.BestSensor, st.BestRecordIndex));
                    st.Sensor = st.BestSensor;
                }
                else if (st.SawRecordThisUpdate && st.Count > 0)
                {
                    var rec = contacts[st.BestRecordIndex];
                    changes.Add(new ContactChange(ContactPhase.Stay, rec.ColliderA, rec.ColliderB, rec.BodyA, rec.BodyB, st.BestSensor, st.BestRecordIndex));
                }
            }
            for (int i = 0; i < pendingExits.Count; i++)
            {
                var st = pendingExits[i];
                if (st.Count != 0) continue;
                changes.Add(new ContactChange(ContactPhase.Exit, st.A, st.B, st.BodyA, st.BodyB, st.Sensor, -1));
                DetachPair(st);
            }
            pendingEntersStays.Clear();
            pendingExits.Clear();
        }

        public void ForgetBody(BodyId body, List<ContactChange> changes)
        {
            var scratch = new List<RefPair>();
            for (int i = 0; i < pairs.Count; i++)
            {
                var st = pairs[i];
                if (st.BodyA.Equals(body) || st.BodyB.Equals(body)) scratch.Add(st);
            }
            if (scratch.Count > 0)
            {
                var keys = new List<SubKey>();
                foreach (var kv in subMap)
                    if (scratch.Contains(kv.Value)) keys.Add(kv.Key);
                for (int i = 0; i < keys.Count; i++) subMap.Remove(keys[i]);
            }
            for (int i = 0; i < scratch.Count; i++)
            {
                var st = scratch[i];
                changes.Add(new ContactChange(ContactPhase.Exit, st.A, st.B, st.BodyA, st.BodyB, st.Sensor, -1));
                DetachPair(st);
            }
        }

        void EndSub(SubKey sub, RefPair st)
        {
            subMap.Remove(sub);
            if (st.Count > 0) st.Count--;
            if (st.Count != 0 || st.PendingExitIndex >= 0) return;
            st.PendingExitIndex = pendingExits.Count;
            pendingExits.Add(st);
        }

        void DetachPair(RefPair st)
        {
            pairMap.Remove(new PairKey { A = st.A, B = st.B });
            int idx = pairs.IndexOf(st);
            if (idx >= 0)
            {
                int last = pairs.Count - 1;
                if (idx != last) pairs[idx] = pairs[last];
                pairs.RemoveAt(last);
            }
        }

        static float DeepestSeparation(in ContactRecord r)
        {
            float best = float.PositiveInfinity;
            int n = r.PointCount;
            if (n > 0 && r.P0.Separation < best) best = r.P0.Separation;
            if (n > 1 && r.P1.Separation < best) best = r.P1.Separation;
            if (n > 2 && r.P2.Separation < best) best = r.P2.Separation;
            if (n > 3 && r.P3.Separation < best) best = r.P3.Separation;
            return best;
        }
    }

    [Fact]
    public void ForgetOneBodyOf2000PairsExitsOnlyItsPairsInOldOrder()
    {
        const int initialPairs = 2000;
        var tracker = new ContactTracker();
        var reference = new RefTracker();
        var recs = new List<ContactRecord>(initialPairs);
        var targetColliderPairs = new HashSet<(uint, uint)>();
        var targetPairCount = 0;
        var emptyEnds = new List<RemovedContact>();

        for (int i = 0; i < initialPairs; i++)
        {
            var ca = new ColliderId((uint)(i * 2 + 1));
            var cb = new ColliderId((uint)(i * 2 + 2));
            BodyId ba, bb;
            if (i % 3 == 0)
            {
                ba = B1;
                bb = new BodyId((uint)(2 + i % 7));
                targetPairCount++;
                targetColliderPairs.Add((ca.Value, cb.Value));
            }
            else
            {
                ba = new BodyId((uint)(2 + i % 11));
                bb = new BodyId((uint)(20 + i % 13));
            }
            recs.Add(Rec(ba, bb, ca, cb, (uint)i, 0));
        }

        var changesA = new List<ContactChange>();
        var changesB = new List<ContactChange>();
        tracker.Update(recs, emptyEnds, changesA);
        reference.Update(recs, emptyEnds, changesB);
        AssertSameChanges(changesB, changesA, "create");
        Assert.Equal(initialPairs, tracker.ActivePairs);

        // End some non-target pairs so _pairs order is no longer insertion order.
        var ends = new List<RemovedContact>();
        for (int i = 0; i < initialPairs; i += 20)
        {
            if (i % 3 == 0) continue;
            var r = recs[i];
            ends.Add(new RemovedContact(r.BodyA, r.SubShapeA, r.BodyB, r.SubShapeB));
        }
        int removedCount = ends.Count;
        Assert.True(removedCount > 0);
        changesA.Clear(); changesB.Clear();
        tracker.Update(new List<ContactRecord>(), ends, changesA);
        reference.Update(new List<ContactRecord>(), ends, changesB);
        AssertSameChanges(changesB, changesA, "remove");
        Assert.Equal(initialPairs - removedCount, reference.ActivePairs);

        // Refill to 2000 active pairs with fresh collider pairs, some touching the target body.
        var added = new List<ContactRecord>(removedCount);
        for (int k = 0; k < removedCount; k++)
        {
            int i = initialPairs + k;
            var ca = new ColliderId((uint)(i * 2 + 1));
            var cb = new ColliderId((uint)(i * 2 + 2));
            BodyId ba, bb;
            if (k % 4 == 0)
            {
                ba = B1;
                bb = new BodyId((uint)(2 + k % 7));
                targetPairCount++;
                targetColliderPairs.Add((ca.Value, cb.Value));
            }
            else
            {
                ba = new BodyId((uint)(2 + k % 11));
                bb = new BodyId((uint)(20 + k % 13));
            }
            added.Add(Rec(ba, bb, ca, cb, (uint)i, 0));
        }
        changesA.Clear(); changesB.Clear();
        tracker.Update(added, emptyEnds, changesA);
        reference.Update(added, emptyEnds, changesB);
        AssertSameChanges(changesB, changesA, "refill");
        Assert.Equal(2000, tracker.ActivePairs);
        Assert.Equal(2000, reference.ActivePairs);

        var expected = new List<ContactChange>();
        var actual = new List<ContactChange>();
        reference.ForgetBody(B1, expected);
        tracker.ForgetBody(B1, actual);
        AssertSameChanges(expected, actual, "forget");
        Assert.Equal(targetPairCount, actual.Count);
        Assert.Equal(2000 - targetPairCount, tracker.ActivePairs);
        Assert.Equal(reference.ActivePairs, tracker.ActivePairs);
        var seen = new HashSet<(uint, uint)>();
        foreach (var c in actual)
        {
            Assert.Equal(ContactPhase.Exit, c.Phase);
            Assert.Equal(-1, c.RecordIndex);
            Assert.True(c.BodyA.Equals(B1) || c.BodyB.Equals(B1));
            var key = c.A.Value < c.B.Value ? (c.A.Value, c.B.Value) : (c.B.Value, c.A.Value);
            Assert.Contains(key, targetColliderPairs);
            Assert.True(seen.Add(key), "duplicate exit");
        }

        // A surviving pair still reports Stay and the two models stay in step.
        var survivor = added[1];
        Assert.False(survivor.BodyA.Equals(B1) || survivor.BodyB.Equals(B1));
        changesA.Clear(); changesB.Clear();
        tracker.Update(new List<ContactRecord> { survivor }, emptyEnds, changesA);
        reference.Update(new List<ContactRecord> { survivor }, emptyEnds, changesB);
        AssertSameChanges(changesB, changesA, "survivor");
        Assert.Single(changesA);
        Assert.Equal(ContactPhase.Stay, changesA[0].Phase);
    }

    [Fact]
    public void RandomUpdatesAndForgetsMatchReference()
    {
        const int bodyCount = 40;
        const int colliderSlots = 2;
        const int subShapes = 4;
        var rng = new Random(20261231);
        var tracker = new ContactTracker();
        var reference = new RefTracker();
        var recs = new List<ContactRecord>();
        var ends = new List<RemovedContact>();
        var trackerChanges = new List<ContactChange>();
        var refChanges = new List<ContactChange>();
        var trackerForget = new List<ContactChange>();
        var refForget = new List<ContactChange>();
        int totalChanges = 0, totalForgetExits = 0;

        BodyId Body(int index) => new((uint)(index + 1));
        ColliderId Collider(int body, int slot) => new((uint)(body * colliderSlots + slot + 1));

        for (int round = 0; round < 300; round++)
        {
            recs.Clear();
            ends.Clear();
            int recCount = rng.Next(0, 40);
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
            int endCount = rng.Next(0, 20);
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

            trackerChanges.Clear();
            refChanges.Clear();
            tracker.Update(recs, ends, trackerChanges);
            reference.Update(recs, ends, refChanges);
            AssertSameChanges(refChanges, trackerChanges, $"round {round} update");
            Assert.Equal(reference.ActivePairs, tracker.ActivePairs);
            totalChanges += trackerChanges.Count;

            int forgotten = rng.Next(bodyCount);
            trackerForget.Clear();
            refForget.Clear();
            reference.ForgetBody(Body(forgotten), refForget);
            tracker.ForgetBody(Body(forgotten), trackerForget);
            AssertSameChanges(refForget, trackerForget, $"round {round} forget body {forgotten + 1}");
            Assert.Equal(reference.ActivePairs, tracker.ActivePairs);
            totalForgetExits += trackerForget.Count;
        }

        Assert.True(totalChanges > 0);
        Assert.True(totalForgetExits > 0);
    }

    [Fact]
    public void SelfTouchingBodyThroughTwoCollidersForgetsOnceAndKeepsOtherPairs()
    {
        var tracker = new ContactTracker();
        var reference = new RefTracker();
        var emptyEnds = new List<RemovedContact>();
        var c5 = new ColliderId(5);
        var recs = new List<ContactRecord>
        {
            Rec(B1, B1, C1, C2),
            Rec(B1, B2, C1, C3),
            Rec(B1, B1, C1, C4, 1, 2),
            Rec(B2, B3, C3, c5),
        };
        var trackerChanges = new List<ContactChange>();
        var refChanges = new List<ContactChange>();
        tracker.Update(recs, emptyEnds, trackerChanges);
        reference.Update(recs, emptyEnds, refChanges);
        AssertSameChanges(refChanges, trackerChanges, "enter");
        Assert.Equal(4, tracker.ActivePairs);

        refChanges.Clear(); trackerChanges.Clear();
        reference.ForgetBody(B3, refChanges);
        tracker.ForgetBody(B3, trackerChanges);
        AssertSameChanges(refChanges, trackerChanges, "forget B3");
        Assert.Single(trackerChanges);
        Assert.Equal(3, tracker.ActivePairs);

        // B1's pairs, including both self pairs, still report Stay.
        var stays = recs.GetRange(0, 3);
        trackerChanges.Clear(); refChanges.Clear();
        tracker.Update(stays, emptyEnds, trackerChanges);
        reference.Update(stays, emptyEnds, refChanges);
        AssertSameChanges(refChanges, trackerChanges, "stay");
        Assert.Equal(3, trackerChanges.Count);

        trackerChanges.Clear(); refChanges.Clear();
        reference.ForgetBody(B1, refChanges);
        tracker.ForgetBody(B1, trackerChanges);
        AssertSameChanges(refChanges, trackerChanges, "forget B1");
        Assert.Equal(3, trackerChanges.Count);
        Assert.All(trackerChanges, c => Assert.Equal(ContactPhase.Exit, c.Phase));
        Assert.Equal(0, tracker.ActivePairs);
        Assert.Equal(0, reference.ActivePairs);

        trackerChanges.Clear();
        tracker.ForgetBody(B1, trackerChanges);
        Assert.Empty(trackerChanges);

        // Ends for the forgotten sub-shapes are ignored.
        trackerChanges.Clear(); refChanges.Clear();
        var lateEnds = new List<RemovedContact>
        {
            new(B1, 0, B1, 0),
            new(B1, 0, B2, 0),
            new(B2, 1, B1, 2),
        };
        tracker.Update(new List<ContactRecord>(), lateEnds, trackerChanges);
        reference.Update(new List<ContactRecord>(), lateEnds, refChanges);
        AssertSameChanges(refChanges, trackerChanges, "late ends");
        Assert.Empty(trackerChanges);
    }

    [Fact]
    public void SelfPairNormalExitKeepsBodyPairListConsistent()
    {
        var tracker = new ContactTracker();
        var reference = new RefTracker();
        var recs = new List<ContactRecord>
        {
            Rec(B1, B1, C1, C2),
            Rec(B1, B2, C1, C3),
        };
        var emptyEnds = new List<RemovedContact>();
        var trackerChanges = new List<ContactChange>();
        var refChanges = new List<ContactChange>();
        tracker.Update(recs, emptyEnds, trackerChanges);
        reference.Update(recs, emptyEnds, refChanges);
        AssertSameChanges(refChanges, trackerChanges, "enter");

        var selfEnd = new List<RemovedContact> { new(B1, 0, B1, 0) };
        trackerChanges.Clear(); refChanges.Clear();
        tracker.Update(new List<ContactRecord>(), selfEnd, trackerChanges);
        reference.Update(new List<ContactRecord>(), selfEnd, refChanges);
        AssertSameChanges(refChanges, trackerChanges, "self exit");
        Assert.Single(trackerChanges);
        Assert.Equal(1, tracker.ActivePairs);

        trackerChanges.Clear(); refChanges.Clear();
        reference.ForgetBody(B1, refChanges);
        tracker.ForgetBody(B1, trackerChanges);
        AssertSameChanges(refChanges, trackerChanges, "forget B1");
        Assert.Single(trackerChanges);
        Assert.Equal(ContactPhase.Exit, trackerChanges[0].Phase);
        Assert.Equal(0, tracker.ActivePairs);
    }

    [Fact]
    public void PairWithManySubShapesRemovesAllKeysOnForget()
    {
        const int subCount = 512;
        var tracker = new ContactTracker();
        var reference = new RefTracker();
        var recs = new List<ContactRecord>(subCount);
        for (int i = 0; i < subCount; i++)
            recs.Add(Rec(B1, B2, C1, C2, (uint)i, (uint)(subCount - i), sensor: (i & 1) == 0));
        var trackerChanges = new List<ContactChange>();
        var refChanges = new List<ContactChange>();
        var emptyEnds = new List<RemovedContact>();
        tracker.Update(recs, emptyEnds, trackerChanges);
        reference.Update(recs, emptyEnds, refChanges);
        AssertSameChanges(refChanges, trackerChanges, "enter");
        Assert.Single(trackerChanges);
        Assert.Equal(ContactPhase.Enter, trackerChanges[0].Phase);

        // End every other sub-shape, in reverse order with some swapped orientations.
        var ends = new List<RemovedContact>();
        for (int i = subCount - 1; i >= 0; i -= 2)
        {
            if ((i & 2) == 0) ends.Add(new RemovedContact(B1, (uint)i, B2, (uint)(subCount - i)));
            else ends.Add(new RemovedContact(B2, (uint)(subCount - i), B1, (uint)i));
        }
        trackerChanges.Clear(); refChanges.Clear();
        tracker.Update(new List<ContactRecord>(), ends, trackerChanges);
        reference.Update(new List<ContactRecord>(), ends, refChanges);
        AssertSameChanges(refChanges, trackerChanges, "partial ends");
        Assert.Empty(trackerChanges);
        Assert.Equal(1, tracker.ActivePairs);

        trackerChanges.Clear(); refChanges.Clear();
        reference.ForgetBody(B2, refChanges);
        tracker.ForgetBody(B2, trackerChanges);
        AssertSameChanges(refChanges, trackerChanges, "forget");
        Assert.Single(trackerChanges);
        Assert.Equal(ContactPhase.Exit, trackerChanges[0].Phase);
        Assert.Equal(0, tracker.ActivePairs);

        // No sub-shape key is left behind: the same sub-shapes enter again from scratch.
        var single = new List<ContactRecord> { Rec(B1, B2, C1, C2, 0, (uint)subCount) };
        trackerChanges.Clear(); refChanges.Clear();
        tracker.Update(single, emptyEnds, trackerChanges);
        reference.Update(single, emptyEnds, refChanges);
        AssertSameChanges(refChanges, trackerChanges, "re-enter");
        Assert.Single(trackerChanges);
        Assert.Equal(ContactPhase.Enter, trackerChanges[0].Phase);
        Assert.Equal(1, tracker.ActivePairs);
    }

    [Fact]
    public void ForgettingBodyRemovesItsRestingKeys()
    {
        var atRest = new HashSet<BodyId> { B1, B2 };
        var tracker = new ContactTracker(atRest.Contains);
        var changes = new List<ContactChange>();
        var emptyRecs = new List<ContactRecord>();
        var emptyEnds = new List<RemovedContact>();
        var recs = new List<ContactRecord> { Rec(B1, B2, C1, C2) };

        tracker.Update(recs, emptyEnds, changes);
        Assert.Single(changes);
        Assert.Equal(ContactPhase.Enter, changes[0].Phase);

        // The end is held as resting while both bodies sleep.
        changes.Clear();
        tracker.Update(emptyRecs, new List<RemovedContact> { new(B1, 0, B2, 0) }, changes);
        Assert.Empty(changes);
        Assert.Equal(1, tracker.ActivePairs);

        changes.Clear();
        tracker.ForgetBody(B1, changes);
        Assert.Single(changes);
        Assert.Equal(ContactPhase.Exit, changes[0].Phase);
        Assert.Equal(0, tracker.ActivePairs);

        // Reusing the same sub-shape ids must not revive a stale resting entry.
        changes.Clear();
        tracker.Update(recs, emptyEnds, changes);
        Assert.Single(changes);
        Assert.Equal(ContactPhase.Enter, changes[0].Phase);

        atRest.Remove(B1);
        changes.Clear();
        tracker.Update(emptyRecs, emptyEnds, changes);
        Assert.Empty(changes);
        Assert.Equal(1, tracker.ActivePairs);
    }

    [Fact]
    public void ForgetBodyNoAllocationAfterWarmUp()
    {
        const int pairCount = 50;
        const int targetPairs = 10;
        var recs = new List<ContactRecord>(pairCount * 2);
        var ends = new List<RemovedContact>(pairCount * 2);
        for (int i = 0; i < pairCount; i++)
        {
            BodyId ba = i < targetPairs ? B1 : new BodyId((uint)(2 + i));
            BodyId bb = new BodyId((uint)(100 + i));
            var ca = new ColliderId((uint)(i * 4 + 1));
            var cb = new ColliderId((uint)(i * 4 + 2));
            recs.Add(Rec(ba, bb, ca, cb, 0, 0));
            recs.Add(Rec(ba, bb, ca, cb, 0, 1));
            ends.Add(new RemovedContact(ba, 0, bb, 0));
            ends.Add(new RemovedContact(ba, 0, bb, 1));
        }
        var emptyRecs = new List<ContactRecord>();
        var emptyEnds = new List<RemovedContact>();
        var changes = new List<ContactChange>(128);
        var tracker = new ContactTracker();

        void Cycle()
        {
            tracker.Update(recs, emptyEnds, changes); changes.Clear();
            tracker.Update(recs, emptyEnds, changes); changes.Clear();
            tracker.ForgetBody(B1, changes); changes.Clear();
            tracker.Update(emptyRecs, ends, changes); changes.Clear();
        }

        for (int k = 0; k < 5; k++) Cycle();
        Assert.Equal(0, tracker.ActivePairs);

        long before = GC.GetAllocatedBytesForCurrentThread();
        for (int k = 0; k < 20; k++) Cycle();
        long allocated = GC.GetAllocatedBytesForCurrentThread() - before;
        Assert.True(allocated == 0, $"allocated {allocated} bytes");
    }

    [Fact]
    public void Forgetting1000BodiesOutOf20000PairsTakesUnder100Ms()
    {
        const int forgetBodies = 1000;
        const int pairCount = 20000;
        var recs = new List<ContactRecord>(pairCount);
        for (int i = 0; i < pairCount; i++)
        {
            int forgottenIndex = i % forgetBodies;
            uint c1 = (uint)(i * 2 + 1), c2 = (uint)(i * 2 + 2);
            var forgotten = new BodyId((uint)(forgottenIndex + 1));
            var survivor = new BodyId((uint)(forgetBodies + 1 + i / forgetBodies));
            recs.Add(Rec(forgotten, survivor, new ColliderId(c1), new ColliderId(c2)));
        }
        var emptyEnds = new List<RemovedContact>();

        var warm = new ContactTracker();
        var warmChanges = new List<ContactChange>();
        warm.Update(recs.GetRange(0, 100), emptyEnds, warmChanges);
        warmChanges.Clear();
        warm.ForgetBody(B1, warmChanges);

        var tracker = new ContactTracker();
        var changes = new List<ContactChange>(pairCount);
        tracker.Update(recs, emptyEnds, changes);
        Assert.Equal(pairCount, tracker.ActivePairs);
        changes.Clear();

        var sw = Stopwatch.StartNew();
        int totalExits = 0;
        for (int b = 0; b < forgetBodies; b++)
        {
            tracker.ForgetBody(new BodyId((uint)(b + 1)), changes);
            totalExits += changes.Count;
            changes.Clear();
        }
        sw.Stop();
        Assert.Equal(pairCount, totalExits);
        Assert.Equal(0, tracker.ActivePairs);
        Assert.True(sw.Elapsed < TimeSpan.FromMilliseconds(100), $"took {sw.Elapsed}");
    }

    [Fact]
    public void TwoThousandRestingPairsWithOneRecordGiveOneStay()
    {
        const int pairCount = 2000;
        var atRest = new HashSet<BodyId>();
        atRest.Add(B1);
        atRest.Add(B2);
        var tracker = new ContactTracker(atRest.Contains);
        var recs = new List<ContactRecord>(pairCount);
        for (int i = 0; i < pairCount; i++)
        {
            var ca = new ColliderId((uint)(i * 4 + 1));
            var cb = new ColliderId((uint)(i * 4 + 2));
            recs.Add(Rec(B1, B2, ca, cb, (uint)i, 0));
        }
        var emptyEnds = new List<RemovedContact>();
        var changes = new List<ContactChange>();
        tracker.Update(recs, emptyEnds, changes);
        Assert.Equal(pairCount, tracker.ActivePairs);

        // End every pair while both bodies sleep: all subs go resting.
        var ends = new List<RemovedContact>(pairCount);
        for (int i = 0; i < pairCount; i++) ends.Add(new RemovedContact(B1, (uint)i, B2, 0));
        changes.Clear();
        tracker.Update(new List<ContactRecord>(), ends, changes);
        Assert.Empty(changes);
        Assert.Equal(pairCount, tracker.ActivePairs);

        // One record for one pair: exactly one Stay (the record's), and the others stay resting.
        changes.Clear();
        tracker.Update(new List<ContactRecord> { recs[1] }, emptyEnds, changes);
        Assert.Single(changes);
        Assert.Equal(ContactPhase.Stay, changes[0].Phase);
        Assert.Equal(recs[1].ColliderA, changes[0].A);
        Assert.Equal(recs[1].ColliderB, changes[0].B);
        Assert.Equal(0, changes[0].RecordIndex);
    }

    [Fact]
    public void ContactThatGoesOnUnderOtherCollidersEndsAndStarts()
    {
        var tracker = new ContactTracker();
        var ends = new List<RemovedContact>();
        var changes = new List<ContactChange>();
        tracker.Update(new List<ContactRecord> { Rec(B1, B2, C1, C2, 0, 0) }, ends, changes);

        // A collider was added or removed: Jolt goes on with the same sub-shapes, which now belong to others.
        changes.Clear();
        tracker.Update(new List<ContactRecord> { Rec(B1, B2, C3, C4, 0, 0) }, ends, changes);
        Assert.Equal(2, changes.Count);
        Assert.Equal((ContactPhase.Enter, C3, C4), (changes[0].Phase, changes[0].A, changes[0].B));
        Assert.Equal((ContactPhase.Exit, C1, C2), (changes[1].Phase, changes[1].A, changes[1].B));
        Assert.Equal(1, tracker.ActivePairs);

        ends.Add(new RemovedContact(B1, 0, B2, 0));
        changes.Clear();
        tracker.Update(new List<ContactRecord>(), ends, changes);
        Assert.Equal((ContactPhase.Exit, C3, C4), (Assert.Single(changes).Phase, changes[0].A, changes[0].B));
        Assert.Equal(0, tracker.ActivePairs);
    }

    [Fact]
    public void SteadyUpdateWith500PairsAllocatesNothing()
    {
        const int pairCount = 500;
        var tracker = new ContactTracker();
        var recs = new List<ContactRecord>(pairCount);
        for (int i = 0; i < pairCount; i++)
        {
            var ca = new ColliderId((uint)(i * 2 + 1));
            var cb = new ColliderId((uint)(i * 2 + 2));
            recs.Add(Rec(B1, B2, ca, cb, (uint)i, 0));
        }
        var emptyEnds = new List<RemovedContact>();
        var changes = new List<ContactChange>(pairCount);
        tracker.Update(recs, emptyEnds, changes);
        Assert.Equal(pairCount, tracker.ActivePairs);

        long allocated = Allocations.Steady(() => { changes.Clear(); tracker.Update(recs, emptyEnds, changes); });
        Assert.Equal(0, allocated);
    }
}
