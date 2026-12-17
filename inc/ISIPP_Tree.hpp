//
// Created by User on 12/02/2026.
//

#ifndef SIPP_CBS_SIPPTREE_HPP
#define SIPP_CBS_SIPPTREE_HPP
#include <functional>
#include <memory>
#include <optional>
#include <ostream>
#include <ranges>
#include <unordered_set>
#include <list>

class IncrementalIntervalModification;
class DirtySIPPInterval;
class Problem;

struct SIPPIntervalKey
{
    int loc;
    int start_t;
    struct Hash
    {
        std::size_t operator()(const SIPPIntervalKey& key) const
        {
            return std::hash<int>()(key.loc) ^ (std::hash<int>()(key.start_t) << 1);
        }
    };
    bool operator==(const SIPPIntervalKey& other) const
    {
        return loc == other.loc && start_t == other.start_t;
    }
    bool operator!=(const SIPPIntervalKey& other) const
    {
        return !(*this == other);
    }
    bool operator<(const SIPPIntervalKey& other) const
    {
        return loc < other.loc || (loc == other.loc && start_t < other.start_t);
    }
    bool operator>(const SIPPIntervalKey& other) const
    {
        return other < *this;
    }
    bool operator<=(const SIPPIntervalKey& other) const
    {
        return !(*this > other);
    }
    bool operator>=(const SIPPIntervalKey& other) const
    {
        return (*this > other) || (*this == other);
    }
};

struct SIPPTransitionKey
{
    int from_loc, to_loc, arrival_start;
    struct Hash
    {
        std::size_t operator()(const SIPPTransitionKey& key) const
        {
            return std::hash<int>()(key.from_loc) ^ (std::hash<int>()(key.to_loc) << 1) ^ (std::hash<int>()(key.arrival_start) << 2);
        }
    };
    bool operator==(const SIPPTransitionKey& other) const
    {
        return from_loc == other.from_loc && to_loc == other.to_loc && arrival_start == other.arrival_start;
    }
    bool operator<(const SIPPTransitionKey& rhs) const
    {
        return from_loc < rhs.from_loc || (from_loc == rhs.from_loc && to_loc < rhs.to_loc) || (from_loc == rhs.from_loc && to_loc == rhs.to_loc && arrival_start < rhs.arrival_start);
    }
    bool operator!=(const SIPPTransitionKey& rhs) const
    {
        return !(*this == rhs);
    }
    bool operator<=(const SIPPTransitionKey& rhs) const
    {
        return (*this < rhs) || (*this == rhs);
    }
    bool operator>(const SIPPTransitionKey& rhs) const
    {
        return !(*this <= rhs);
    }
    bool operator>=(const SIPPTransitionKey& rhs) const
    {
        return !(*this < rhs);
    }
};

enum ConflictIntervalRelationship
{
    /* represent the relationship between
     * an existing interval I: [I.start, I.end)
     * and an unsafe interval U: [U.start, U.end)
     */

    // U.end <= I.start; no overlap
    BEFORE_NO_OVERLAP,

    // U.start <= I.start < U.end < I.end
    // the interval have to start later because conflict is at start
    LATER_START,

    // I.start < U.start < U.end < I.end
    // conflict is in the middle, interval split into two
    SPLIT,

    // I.start < U.start < I.end <= U.end
    // the interval have to end earlier because conflict is at end
    EARLIER_END,

    // U.start <= I.start < I.end <= U.end
    // entire interval is covered by the unsafe interval and should be removed
    COVERED,

    // I.end <= U.start; no overlap
    LATER_NO_OVERLAP
};

class UnsafeInterval
{
public:
    int loc, start_t, end_t;
    UnsafeInterval(const int loc, const int start_t, const int end_t): loc(loc), start_t(start_t), end_t(end_t) {}

    bool operator==(const UnsafeInterval& other) const
    {
        return loc == other.loc && start_t == other.start_t && end_t == other.end_t;
    }
    bool operator!=(const UnsafeInterval& other) const
    {
        return !(*this == other);
    }
    bool operator<(const UnsafeInterval& other) const
    {
        // for same location, sort by start_t first
        return loc < other.loc || (loc == other.loc && start_t < other.start_t) || (loc == other.loc && start_t == other.start_t && end_t < other.end_t);
    }
    bool operator>(const UnsafeInterval& other) const
    {
        return other < *this;
    }
    bool operator<=(const UnsafeInterval& other) const
    {
        return (*this < other) || (*this == other);
    }
    bool operator>=(const UnsafeInterval& other) const
    {
        return (*this > other) || (*this == other);
    }
};

class UnsafeTransition
{
public:
    // end time is exclusive, i.e. [departure_start, departure_end)
    int from_loc, to_loc, departure_start, departure_end;
    bool operator==(const UnsafeTransition& other) const
    {
        return from_loc == other.from_loc && to_loc == other.to_loc && departure_start == other.departure_start && departure_end == other.departure_end;
    }
    bool operator!=(const UnsafeTransition& other) const
    {
        return !(*this == other);
    }
    bool operator<(const UnsafeTransition& other) const
    {
        return from_loc < other.from_loc ||
            (from_loc == other.from_loc && to_loc < other.to_loc) ||
            (from_loc == other.from_loc && to_loc == other.to_loc && departure_start < other.departure_start) ||
            (from_loc == other.from_loc && to_loc == other.to_loc && departure_start == other.departure_start && departure_end < other.departure_end);
    }
    bool operator>(const UnsafeTransition& other) const
    {
        return other < *this;
    }
    bool operator<=(const UnsafeTransition& other) const
    {
        return (*this < other) || (*this == other);
    }
    bool operator>=(const UnsafeTransition& other) const
    {
        return (*this > other) || (*this == other);
    }
};

// transition between intervals
class SIPPTransition
{
public:
    SIPPIntervalKey from_interval, to_interval;
    int departure_start, departure_end; // exclusive
    int arrival_start, arrival_end; // exclusive

    SIPPTransition(SIPPIntervalKey from_interval, SIPPIntervalKey to_interval, int departure_start, int departure_end, int arrival_start, int arrival_end);
    SIPPTransition(const SIPPTransition& other) = default;

    SIPPTransitionKey getKey() const { return SIPPTransitionKey{.from_loc = from_interval.loc, .to_loc = to_interval.loc, .arrival_start = arrival_start}; }

    bool operator==(const SIPPTransition& other) const
    {
        return from_interval == other.from_interval && to_interval == other.to_interval &&
            departure_start == other.departure_start && departure_end == other.departure_end &&
            arrival_start == other.arrival_start && arrival_end == other.arrival_end;
    }
    bool operator!=(const SIPPTransition& other) const
    {
        return !(*this == other);
    }
};
// one specific interval
class SIPPInterval
{
public:
    int loc;
    int start_t, end_t;

    std::unordered_map<SIPPTransitionKey, SIPPTransition, SIPPTransitionKey::Hash> all_from_parents;
    std::vector<SIPPTransitionKey> sorted_keys_from_parents;
    std::unordered_set<SIPPIntervalKey, SIPPIntervalKey::Hash> seen_parents;

    std::unordered_map<SIPPTransitionKey, SIPPTransition, SIPPTransitionKey::Hash> all_to_children;
    std::vector<SIPPTransitionKey> sorted_keys_to_children;

    SIPPInterval(int loc, int start_t, int end_t);
    SIPPInterval(const SIPPInterval& other) = default;

    ConflictIntervalRelationship checkConflict(const UnsafeInterval& unsafe_interval) const;
    ConflictIntervalRelationship checkConflict(int unsafe_start, int unsafe_end) const;

    // add transition to the map and the key to the vector, using bisection to keep the vector sorted
    void addFromParentTransition(const SIPPTransition& transition);
    void addToChildTransition(const SIPPTransition& transition);

    int getSupportingTransitionCount() const;

    // for delay propagation
    void replaceFromParentTransition(const SIPPTransition& old_transition, const SIPPTransition& new_transition);
    void replaceToChildTransition(const SIPPTransition& old_transition, const SIPPTransition& new_transition);
    void dropFromParentTransition(const SIPPTransition& transition);
    void dropToChildTransition(const SIPPTransition& transition);
    std::optional<SIPPTransition> getTransitionForEarliestArrival() const;

    inline SIPPIntervalKey getKey() const { return SIPPIntervalKey{.loc = loc, .start_t = start_t}; }

};

// for recording what to update or propagate during SIPP interval update/propagation
class DirtySIPPInterval
{
public:
    SIPPInterval& interval;
    int new_start_t, new_end_t; // if end <= start interval is invalid (set if an unsafe interval completely covers the interval)

    DirtySIPPInterval(SIPPInterval& interval,
        const int new_start_t, const int new_end_t):
            interval(interval),
            new_start_t(new_start_t), new_end_t(new_end_t) {}

    bool matchesContainedInterval(const SIPPIntervalKey key) const
    {
        return interval.loc == key.loc && interval.start_t == key.start_t;
    }
};

// all intervals of a location
class SIPPEntry
{
public:
    int loc;
    // stores the actual intervals
    std::unordered_map<SIPPIntervalKey, SIPPInterval, SIPPIntervalKey::Hash> intervals;
    // stores the sorted order using keys
    std::list<SIPPIntervalKey> interval_keys;

    // default initializer: create a single interval at location loc from start_t to end_t
    SIPPEntry(int loc, int start_t, int end_t);

    // copy initializer
    SIPPEntry(const SIPPEntry& entry) = default;

    // get the interval containing given t
    std::optional<SIPPInterval> findIntervalContaining(int t) const;

    SIPPInterval getIntervalByKey(const SIPPIntervalKey& key) const
    {
        if (!intervals.contains(key))
        {
            throw std::runtime_error("Interval not found in entry");
        }
        return intervals.at(key);
    }

    void addInterval(SIPPInterval interval)
    {
        const SIPPIntervalKey key = interval.getKey();
        if (intervals.contains(key))
        {
            throw std::runtime_error("Interval already exists in entry");
        }
        intervals.insert({key, interval});

        // bisect-insert
        const auto& it = std::lower_bound(interval_keys.begin(), interval_keys.end(), key);
        interval_keys.insert(it, key);
    }

    void removeInterval(const SIPPIntervalKey& key)
    {
        if (!intervals.contains(key))
        {
            throw std::runtime_error("Interval not found in entry");
        }

        const auto& it = std::ranges::find(interval_keys, key);
        if (it == interval_keys.end())
        {
            throw std::runtime_error("Interval key not found in entry keys");
        }

        intervals.erase(key);
        interval_keys.erase(it);
    }

    std::list<SIPPIntervalKey> getIntervalKeys() const
    {
        return interval_keys;
    }

private:
    // initialize an entry with no intervals, used in SIPPData incremental constructor
    explicit SIPPEntry(int loc);
    explicit SIPPEntry(SIPPInterval initial_interval);

    friend class SIPPData;
};
// all SIPP entries for a given situation
class SIPPData
{
public:
    std::unordered_map<int, SIPPEntry> entries; // indexed by location
    int start_loc;
    int goal_loc;
    int max_t;
    const Problem& problem;

    SIPPData(const Problem& problem, int max_t, int start_loc, int goal_loc);
    explicit SIPPData(IncrementalIntervalModification& mod);
    SIPPData(const SIPPData& other);

    std::optional<SIPPInterval> getGoalInterval() const;
};

inline std::ostream& operator<<(std::ostream& os, const SIPPTransition& transition)
{
    os << "Transition from " << transition.from_interval.loc << " to " << transition.to_interval.loc
       << ", departure: [" << transition.departure_start << ", " << transition.departure_end << ")"
       << ", arrival: [" << transition.arrival_start << ", " << transition.arrival_end << ")" << std::endl;
    return os;
}

inline std::ostream& operator<<(std::ostream& os, const SIPPIntervalKey& key)
{
    os << "IntervalKey(loc: " << key.loc << ", start_t: " << key.start_t << ")";
    return os;
}

inline std::ostream& operator<<(std::ostream& os, const SIPPInterval& interval)
{
    os << "\t\t" << "Interval at loc " << interval.loc << ": [" << interval.start_t << ", " << interval.end_t << ")" << std::endl;
    os << "\t\t\t" << "From parents: " << interval.all_from_parents.size() << " transitions" << std::endl;
    for (const auto& transition : interval.all_from_parents | std::views::values)
    {
        os << "\t\t\t\t" << transition;
    }
    os << "\t\t\t" << "To children: " << interval.all_to_children.size() << " transitions" << std::endl;
    for (const auto& transition : interval.all_to_children | std::views::values)
    {
        os << "\t\t\t\t" << transition;
    }
    return os;
}
inline std::ostream& operator<<(std::ostream& os, const SIPPEntry& entry)
{
    os << "\t" << "Entry for loc " << entry.loc << ":" << std::endl;
    for (const auto& interval : entry.intervals | std::views::values)
    {
        os << interval;
    }
    return os;
}
inline std::ostream& operator<<(std::ostream& os, const SIPPData& data)
{
    os << "SIPP Data: " << std::endl;
    for (const auto& entry : data.entries | std::views::values)
    {
        os << entry;
    }
    return os;
}

#endif //SIPP_CBS_SIPPTREE_HPP
