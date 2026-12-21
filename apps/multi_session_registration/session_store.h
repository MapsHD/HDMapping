#pragma once

#include <Core/session.h>

#include <cstdint>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

//! Identifies a session of a step 3 project. Stays the same while sessions are added, removed or reordered.
using SessionID = std::int64_t;
inline constexpr SessionID InvalidSessionID = -1;

//! The sessions of a step 3 project, keyed by SessionID, in project order. A session is added with its file name
//! only and marked loaded once its point clouds are read. IDs are never reused until clear().
class SessionStore
{
public:
    //! Adds an unloaded session at the end, with a new ID.
    SessionID add(const std::string& file_name);
    //! Adds an unloaded session at the end with ID `id` (e.g. read from a project file); false if `id` is negative
    //! or taken.
    bool add(SessionID id, const std::string& file_name);
    //! Removes the session; false if there is none with this ID.
    bool remove(SessionID id);
    //! Removes all sessions and starts IDs from 0 again.
    void clear();

    bool contains(SessionID id) const;
    //! The session with this ID; throws std::out_of_range if there is none.
    Session& at(SessionID id);
    const Session& at(SessionID id) const;

    //! All sessions in project order.
    const std::vector<SessionID>& ids() const
    {
        return order_;
    }
    //! The loaded sessions in project order.
    std::vector<SessionID> loadedIds() const;
    //! Index of the session in ids(), or -1.
    int position(SessionID id) const;
    size_t size() const
    {
        return order_.size();
    }
    bool empty() const
    {
        return order_.empty();
    }

    bool isLoaded(SessionID id) const;
    //! Marks the session loaded (its point clouds were read) or not.
    void setLoaded(SessionID id, bool loaded);
    //! True if there is at least one session and every session is loaded.
    bool allLoaded() const;
    bool anyLoaded() const;

    //! Puts the sessions in the order of `order`; false (nothing changes) if it is not a permutation of ids().
    bool setOrder(const std::vector<SessionID>& order);

    //! Calls `f(std::vector<Session>&)` with the loaded sessions moved into a vector in project order, then moves
    //! them back. For functions written for a vector of sessions; `f` must not add or remove sessions.
    template<typename F>
    decltype(auto) withLoadedVector(F&& f);

private:
    std::unordered_map<SessionID, Session> sessions_; //!< Session container
    std::vector<SessionID> order_; //!<
    std::unordered_set<SessionID> loaded_;
    SessionID next_id_ = 0;
};

template<typename F>
decltype(auto) SessionStore::withLoadedVector(F&& f)
{
    const std::vector<SessionID> ids = loadedIds();
    std::vector<Session> vector;
    vector.reserve(ids.size());
    for (const SessionID id : ids)
    {
        vector.push_back(std::move(sessions_.at(id)));
    }

    struct MoveBack
    {
        SessionStore& store;
        const std::vector<SessionID>& ids;
        std::vector<Session>& vector;
        ~MoveBack()
        {
            for (size_t i = 0; i < ids.size(); i++)
            {
                store.sessions_.at(ids[i]) = std::move(vector[i]);
            }
        }
    } move_back{ *this, ids, vector };

    return std::forward<F>(f)(vector);
}
