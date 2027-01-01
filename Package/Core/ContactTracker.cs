using System;
using System.Collections.Generic;
using System.Runtime.InteropServices;
namespace AxlePhysics;

/// <summary>One Enter, Stay or Exit transition for a collider pair. For Exit, RecordIndex is -1.</summary>
public readonly record struct ContactChange(ContactPhase Phase, ColliderId A, ColliderId B, BodyId BodyA, BodyId BodyB, bool Sensor, int RecordIndex);

/// <summary>
/// Counts live sub-shape pairs per collider pair and emits Unity-style Enter, Stay and Exit changes.
/// Records are processed before ends, so moving between triangles in one step gives only Stay (or nothing on enter).
/// Jolt also ends a contact when its bodies fall asleep and adds it again when they wake. Unity reports neither, so such
/// contacts are kept as resting until a record confirms them or a body wakes without one.
/// </summary>
public sealed class ContactTracker
{
    struct SubPair
    {
        public BodyId BodyA, BodyB;
        public uint SubShapeA, SubShapeB;
        public ColliderId ColliderA, ColliderB;
    }

    struct PairKey : IEquatable<PairKey>
    {
        public ColliderId A, B;
        public bool Equals(PairKey other)
        {
            if (A.Equals(other.A) && B.Equals(other.B)) return true;
            if (A.Equals(other.B) && B.Equals(other.A)) return true;
            return false;
        }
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

    sealed class PairState
    {
        public ColliderId A, B;
        public BodyId BodyA, BodyB;
        public bool Sensor;
        public int Count;
        public int IndexInPairs = -1;
        public bool EnteredThisUpdate;
        public bool SawRecordThisUpdate;
        public bool HasBestRecord;
        public int BestRecordIndex;
        public float BestSeparation;
        public bool BestSensor;
        public int PendingListIndex = -1;
        public int PendingExitIndex = -1;
        public int Stamp;
        public PairState NextA, PrevA, NextB, PrevB;
        public readonly List<SubPair> Subs = new();
    }

    readonly Dictionary<SubPair, PairState> _subMap = new(SubPairComparer.Instance);
    readonly Dictionary<PairKey, PairState> _pairMap = new();
    readonly Dictionary<BodyId, PairState> _bodyFirst = new();
    readonly List<PairState> _pairs = new();
    readonly List<PairState> _pendingExits = new();
    readonly List<PairState> _pendingEntersStays = new();
    readonly List<PairState> _pool = new();
    readonly List<PairState> _forgetScratch = new();
    readonly List<SubPair> _subScratch = new();
    readonly HashSet<SubPair> _resting = new(SubPairComparer.Instance);
    readonly HashSet<SubPair> _restingSensors = new(SubPairComparer.Instance);
    readonly Func<BodyId, bool> _isAtRest;
    readonly Func<BodyId, bool> _isAwake;
    int _update;

    /// <param name="isAtRest">True for a body that exists and is not awake; static bodies are always at rest.</param>
    /// <param name="isAwake">True for an awake body; the cheap gate for resting subs. Defaults to not-at-rest.</param>
    public ContactTracker(Func<BodyId, bool> isAtRest = null, Func<BodyId, bool> isAwake = null)
    {
        _isAtRest = isAtRest ?? (_ => false);
        _isAwake = isAwake ?? (body => !_isAtRest(body));
    }

    public int ActivePairs => _pairs.Count;

    public void Update(List<ContactRecord> contacts, List<RemovedContact> ended, List<ContactChange> changes, ReadOnlySpan<BodyId> awake = default, bool awakeKnown = false)
    {
        if (contacts == null) throw new ArgumentNullException(nameof(contacts));
        if (ended == null) throw new ArgumentNullException(nameof(ended));
        if (changes == null) throw new ArgumentNullException(nameof(changes));

        _update++;
        _pendingExits.Clear();
        _pendingEntersStays.Clear();
        _subScratch.Clear();

        var records = CollectionsMarshal.AsSpan(contacts);
        for (int i = 0; i < records.Length; i++)
        {
            ref readonly ContactRecord r = ref records[i];
            var sub = new SubPair { BodyA = r.BodyA, BodyB = r.BodyB, SubShapeA = r.SubShapeA, SubShapeB = r.SubShapeB, ColliderA = r.ColliderA, ColliderB = r.ColliderB };
            // One lookup per record in the common case.
            PairState st;
            bool countNewSub;
            if (_subMap.TryGetValue(sub, out var existing) &&
                ((existing.A.Equals(r.ColliderA) && existing.B.Equals(r.ColliderB)) ||
                 (existing.A.Equals(r.ColliderB) && existing.B.Equals(r.ColliderA))))
            {
                // Existing sub pair for this collider pair: no new count, no _pairMap lookup.
                st = existing;
                countNewSub = false;
            }
            else
            {
                // The body's colliders changed under a contact that went on: it ends for the old pair and starts for the new one.
                if (existing != null)
                {
                    Touch(existing);
                    Unrest(sub, existing);
                    EndSub(sub, existing);
                }
                st = GetOrCreatePair(r);
                countNewSub = true;
            }
            Touch(st);
            if (countNewSub)
            {
                _subMap[sub] = st;
                st.Subs.Add(sub);
                if (st.Count == 0)
                {
                    // A new (or returning) pair has no resting subs, so _restingSensors stays right.
                    st.Sensor = r.Sensor;
                    st.EnteredThisUpdate = true;
                    if (!st.BodyA.Equals(r.BodyA) || !st.BodyB.Equals(r.BodyB))
                    {
                        UnlinkPair(st);
                        st.BodyA = r.BodyA; st.BodyB = r.BodyB;
                        LinkPair(st);
                    }
                }
                st.Count++;
            }
            else if (_resting.Count > 0) Unrest(sub, st);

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
                st.PendingListIndex = _pendingEntersStays.Count;
                _pendingEntersStays.Add(st);
            }
        }

        var ends = CollectionsMarshal.AsSpan(ended);
        for (int i = 0; i < ends.Length; i++)
        {
            ref readonly RemovedContact e = ref ends[i];
            var sub = new SubPair { BodyA = e.BodyA, BodyB = e.BodyB, SubShapeA = e.SubShapeA, SubShapeB = e.SubShapeB };
            // Try exact, then swapped orientation: Jolt may report an end in either body order.
            if (!_subMap.TryGetValue(sub, out var st))
            {
                var rev = new SubPair { BodyA = e.BodyB, BodyB = e.BodyA, SubShapeA = e.SubShapeB, SubShapeB = e.SubShapeA };
                if (!_subMap.TryGetValue(rev, out st)) continue;
                sub = rev;
            }
            Touch(st);
            if (_isAtRest(e.BodyA) && _isAtRest(e.BodyB)) Rest(sub, st);
            else EndSub(sub, st);
        }

        if (_resting.Count > 0)
        {
            // One pass: awake bodies go in the scratch to be ended. Sleeping sensor pairs without a
            // record this update stay in _resting for the Stay below. Sleeping subs cost only the two
            // cheap IsAwake probes: the subMap lookup and the isAtRest pair are only paid for subs with
            // an awake body. When the caller knows the awake bodies and there are fewer of them than
            // resting subs, walk only the pairs of awake bodies instead (same result, Exit order aside).
            if (awakeKnown && awake.Length < _resting.Count)
            {
                for (int a = 0; a < awake.Length; a++)
                {
                    var body = awake[a];
                    if (!_bodyFirst.TryGetValue(body, out var first)) continue;
                    for (var st = first; st != null; st = st.BodyA.Equals(body) ? st.NextA : st.NextB)
                    {
                        // A pair of two awake bodies is met from both ends: the smaller one takes it.
                        BodyId other = st.BodyA.Equals(body) ? st.BodyB : st.BodyA;
                        if (other.Value < body.Value && _isAwake(other)) continue;
                        for (int s = 0; s < st.Subs.Count; s++)
                        {
                            var sub = st.Subs[s];
                            if (!_resting.Contains(sub)) continue;
                            if (!_isAtRest(sub.BodyA) || !_isAtRest(sub.BodyB)) _subScratch.Add(sub);
                        }
                    }
                }
            }
            else
            {
                foreach (var sub in _resting)
                {
                    if (!_isAwake(sub.BodyA) && !_isAwake(sub.BodyB)) continue;
                    if (!_isAtRest(sub.BodyA) || !_isAtRest(sub.BodyB)) _subScratch.Add(sub);
                }
            }
            for (int i = 0; i < _subScratch.Count; i++)
            {
                var sub = _subScratch[i];
                if (_subMap.TryGetValue(sub, out var st))
                {
                    Unrest(sub, st);
                    Touch(st);
                    EndSub(sub, st);
                }
                else RemoveResting(sub);
            }
        }

        // Enters/Stays in record order. Enter requires the pair to be live at some point this step
        // (it was added this step); pairs that stayed and also ended this step are exits only.
        // A, B, BodyA and BodyB are taken from the record named by RecordIndex.
        // A live pair whose kind changed while touching (isTrigger switched) gets an Exit of the old
        // kind and an Enter of the new one instead of a Stay: Stay and later Exit would disagree.
        // A pair that also ends this step (Count == 0) keeps today's single Exit below.
        for (int i = 0; i < _pendingEntersStays.Count; i++)
        {
            var st = _pendingEntersStays[i];
            if (st.EnteredThisUpdate)
            {
                // The Exit must later be of the kind this Enter announces.
                if (st.Sensor != st.BestSensor)
                {
                    MoveRestingSensors(st, st.Sensor, st.BestSensor);
                    st.Sensor = st.BestSensor;
                }
                ref readonly ContactRecord rec = ref records[st.BestRecordIndex];
                changes.Add(new ContactChange(ContactPhase.Enter, rec.ColliderA, rec.ColliderB, rec.BodyA, rec.BodyB, st.BestSensor, st.BestRecordIndex));
            }
            else if (st.Count > 0 && st.BestSensor != st.Sensor)
            {
                ref readonly ContactRecord rec = ref records[st.BestRecordIndex];
                changes.Add(new ContactChange(ContactPhase.Exit, st.A, st.B, st.BodyA, st.BodyB, st.Sensor, -1));
                changes.Add(new ContactChange(ContactPhase.Enter, rec.ColliderA, rec.ColliderB, rec.BodyA, rec.BodyB, st.BestSensor, st.BestRecordIndex));
                // Keep the resting sets in step with the new kind for the Stay walk below.
                bool wasSensor = st.Sensor;
                st.Sensor = st.BestSensor;
                if (wasSensor != st.Sensor) MoveRestingSensors(st, wasSensor, st.Sensor);
            }
            else if (st.SawRecordThisUpdate && st.Count > 0)
            {
                ref readonly ContactRecord rec = ref records[st.BestRecordIndex];
                changes.Add(new ContactChange(ContactPhase.Stay, rec.ColliderA, rec.ColliderB, rec.BodyA, rec.BodyB, st.BestSensor, st.BestRecordIndex));
            }
        }

        // Resting sensor stays follow the record stays, in _restingSensors order. A pair counts only
        // when its stamp shows it had no record this update (Touched with no record, or untouched).
        // Nothing resting-sensor: the loop can emit nothing, so skip the walk entirely.
        if (_restingSensors.Count > 0)
        {
            foreach (var sub in _restingSensors)
            {
                if (!_subMap.TryGetValue(sub, out var st)) continue;
                bool hadRecord = st.Stamp == _update && st.SawRecordThisUpdate;
                Touch(st);
                if (hadRecord || !st.Sensor) continue;
                changes.Add(new ContactChange(ContactPhase.Stay, st.A, st.B, st.BodyA, st.BodyB, true, -1));
                st.SawRecordThisUpdate = true;
            }
        }

        // Exits in ends order. A normal Exit has no sub-shape entries left (its count reached 0),
        // so removal is O(1): no scan of _subMap needed.
        for (int i = 0; i < _pendingExits.Count; i++)
        {
            var st = _pendingExits[i];
            if (st.Count != 0) continue;
            changes.Add(new ContactChange(ContactPhase.Exit, st.A, st.B, st.BodyA, st.BodyB, st.Sensor, -1));
            RemovePair(st);
        }

        _pendingEntersStays.Clear();
        _pendingExits.Clear();
    }

    public void ForgetBody(BodyId body, List<ContactChange> changes)
    {
        if (changes == null) throw new ArgumentNullException(nameof(changes));
        if (!_bodyFirst.TryGetValue(body, out var first)) return;
        _forgetScratch.Clear();
        for (var st = first; st != null;)
        {
            var next = st.BodyA.Equals(body) ? st.NextA : st.NextB;
            _forgetScratch.Add(st);
            st = next;
        }
        SortByPairIndex(_forgetScratch);
        for (int i = 0; i < _forgetScratch.Count; i++)
        {
            var subs = _forgetScratch[i].Subs;
            for (int j = 0; j < subs.Count; j++)
            {
                var sub = subs[j];
                _subMap.Remove(sub);
                Unrest(sub, _forgetScratch[i]);
            }
            subs.Clear();
        }
        for (int i = 0; i < _forgetScratch.Count; i++)
        {
            var st = _forgetScratch[i];
            changes.Add(new ContactChange(ContactPhase.Exit, st.A, st.B, st.BodyA, st.BodyB, st.Sensor, -1));
            DetachPair(st);
            ReturnPair(st);
        }
        _forgetScratch.Clear();
    }

    // Allocation-free sort: List<T>.Sort(IComparer<T>) allocates per call on this runtime.
    static void SortByPairIndex(List<PairState> list)
    {
        int n = list.Count;
        for (int i = n / 2 - 1; i >= 0; i--) SiftDown(list, i, n);
        for (int end = n - 1; end > 0; end--)
        {
            (list[0], list[end]) = (list[end], list[0]);
            SiftDown(list, 0, end);
        }
    }

    static void SiftDown(List<PairState> list, int i, int n)
    {
        while (true)
        {
            int left = 2 * i + 1;
            if (left >= n) return;
            int largest = left;
            int right = left + 1;
            if (right < n && list[right].IndexInPairs > list[left].IndexInPairs) largest = right;
            if (list[i].IndexInPairs >= list[largest].IndexInPairs) return;
            (list[i], list[largest]) = (list[largest], list[i]);
            i = largest;
        }
    }

    void Rest(SubPair sub, PairState st)
    {
        if (_resting.Add(sub) && st.Sensor) _restingSensors.Add(sub);
    }

    void Unrest(SubPair sub, PairState st)
    {
        _resting.Remove(sub);
        _restingSensors.Remove(sub);
    }

    // The second downward loop ends only subs in _resting; remove any leftover from both sets.
    void RemoveResting(SubPair sub)
    {
        _resting.Remove(sub);
        _restingSensors.Remove(sub);
    }

    // After a kind flip, move the pair's resting subs between the sets. _resting is untouched:
    // a sub rests in _restingSensors exactly when its pair is a sensor and it is in _resting.
    void MoveRestingSensors(PairState st, bool fromSensor, bool toSensor)
    {
        if (fromSensor == toSensor) return;
        for (int i = 0; i < st.Subs.Count; i++)
        {
            if (!_resting.Contains(st.Subs[i])) continue;
            if (toSensor) _restingSensors.Add(st.Subs[i]);
            else _restingSensors.Remove(st.Subs[i]);
        }
    }

    void EndSub(SubPair sub, PairState st)
    {
        _subMap.Remove(sub);
        RemoveSub(st, sub);
        if (st.Count > 0) st.Count--;
        if (st.Count != 0 || st.PendingExitIndex >= 0) return;
        st.PendingExitIndex = _pendingExits.Count;
        _pendingExits.Add(st);
    }

    static void RemoveSub(PairState st, SubPair sub)
    {
        var subs = st.Subs;
        for (int i = 0; i < subs.Count; i++)
        {
            if (!SubPairEquals(subs[i], sub)) continue;
            int last = subs.Count - 1;
            if (i != last) subs[i] = subs[last];
            subs.RemoveAt(last);
            return;
        }
    }

    void RemovePair(PairState st)
    {
        // Normal exit path: the pair's sub-shape entries already reached zero, so
        // nothing remains in _subMap to clean up. O(1) via the stored index.
        DetachPair(st);
        ReturnPair(st);
    }

    void DetachPair(PairState st)
    {
        var key = new PairKey { A = st.A, B = st.B };
        _pairMap.Remove(key);
        UnlinkPair(st);
        int idx = st.IndexInPairs;
        int lastIdx = _pairs.Count - 1;
        if (idx >= 0 && idx < _pairs.Count)
        {
            if (idx != lastIdx)
            {
                var last = _pairs[lastIdx];
                _pairs[idx] = last;
                last.IndexInPairs = idx;
            }
            _pairs.RemoveAt(lastIdx);
        }
        st.IndexInPairs = -1;
    }

    void LinkPair(PairState st)
    {
        LinkToBody(st.BodyA, st);
        if (!st.BodyB.Equals(st.BodyA)) LinkToBody(st.BodyB, st);
    }

    void UnlinkPair(PairState st)
    {
        UnlinkFromBody(st.BodyA, st);
        if (!st.BodyB.Equals(st.BodyA)) UnlinkFromBody(st.BodyB, st);
    }

    void LinkToBody(BodyId body, PairState st)
    {
        _bodyFirst.TryGetValue(body, out var first);
        if (st.BodyA.Equals(body)) { st.PrevA = null; st.NextA = first; }
        else { st.PrevB = null; st.NextB = first; }
        if (first != null)
        {
            if (first.BodyA.Equals(body)) first.PrevA = st;
            else first.PrevB = st;
        }
        _bodyFirst[body] = st;
    }

    void UnlinkFromBody(BodyId body, PairState st)
    {
        bool stIsA = st.BodyA.Equals(body);
        var prev = stIsA ? st.PrevA : st.PrevB;
        var next = stIsA ? st.NextA : st.NextB;
        if (prev != null)
        {
            if (prev.BodyA.Equals(body)) prev.NextA = next;
            else prev.NextB = next;
        }
        else if (next != null) _bodyFirst[body] = next;
        else _bodyFirst.Remove(body);
        if (next != null)
        {
            if (next.BodyA.Equals(body)) next.PrevA = prev;
            else next.PrevB = prev;
        }
    }

    // The pair for a record's colliders, created if needed. The value ref is never held across a change to the same dictionary.
    PairState GetOrCreatePair(in ContactRecord r)
    {
        var key = new PairKey { A = r.ColliderA, B = r.ColliderB };
        ref PairState pairRef = ref CollectionsMarshal.GetValueRefOrAddDefault(_pairMap, key, out bool pairExists);
        if (pairExists) return pairRef;
        var created = RentPair();
        created.A = r.ColliderA; created.B = r.ColliderB; created.BodyA = r.BodyA; created.BodyB = r.BodyB; created.Sensor = r.Sensor; created.Count = 0; created.Stamp = 0; created.PendingListIndex = -1; created.PendingExitIndex = -1; created.IndexInPairs = _pairs.Count;
        pairRef = created;
        _pairs.Add(created);
        LinkPair(created);
        return created;
    }

    PairState RentPair()
    {
        if (_pool.Count > 0)
        {
            var st = _pool[_pool.Count - 1];
            _pool.RemoveAt(_pool.Count - 1);
            return st;
        }
        return new PairState();
    }

    void ReturnPair(PairState st)
    {
        st.Count = 0;
        st.EnteredThisUpdate = false;
        st.SawRecordThisUpdate = false;
        st.HasBestRecord = false;
        st.BestRecordIndex = -1;
        st.BestSeparation = float.PositiveInfinity;
        st.PendingListIndex = -1;
        st.PendingExitIndex = -1;
        st.Stamp = 0;
        st.IndexInPairs = -1;
        st.NextA = null; st.PrevA = null; st.NextB = null; st.PrevB = null;
        st.Subs.Clear();
        _pool.Add(st);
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

    static bool SubPairEquals(SubPair x, SubPair y)
    {
        if (x.BodyA.Equals(y.BodyA) && x.BodyB.Equals(y.BodyB) && x.SubShapeA == y.SubShapeA && x.SubShapeB == y.SubShapeB) return true;
        if (x.BodyA.Equals(y.BodyB) && x.BodyB.Equals(y.BodyA) && x.SubShapeA == y.SubShapeB && x.SubShapeB == y.SubShapeA) return true;
        return false;
    }

    // Dictionary key equality for SubPair: the bodies/sub-shapes compare in either order.
    sealed class SubPairComparer : IEqualityComparer<SubPair>
    {
        public static readonly SubPairComparer Instance = new();
        public bool Equals(SubPair x, SubPair y) => SubPairEquals(x, y);
        public int GetHashCode(SubPair s)
        {
            // A sum, so that both orders give the same value.
            return unchecked(HashCode.Combine(s.BodyA.Value, s.SubShapeA) + HashCode.Combine(s.BodyB.Value, s.SubShapeB));
        }
    }

    void Touch(PairState st)
    {
        if (st.Stamp == _update) return;
        st.Stamp = _update;
        st.EnteredThisUpdate = false;
        st.SawRecordThisUpdate = false;
        st.HasBestRecord = false;
        st.BestRecordIndex = -1;
        st.BestSeparation = float.PositiveInfinity;
        st.PendingListIndex = -1;
        st.PendingExitIndex = -1;
    }
}
