#include "session_store.h"

#include <algorithm>
#include <stdexcept>

SessionID SessionStore::add(const std::string& file_name)
{
    const SessionID id = next_id_;
    add(id, file_name);
    return id;
}

bool SessionStore::add(SessionID id, const std::string& file_name)
{
    if (id < 0 || sessions_.contains(id))
    {
        return false;
    }

    Session session;
    session.session_file_name = file_name;
    sessions_.emplace(id, std::move(session));
    order_.push_back(id);
    next_id_ = std::max(next_id_, id + 1);
    return true;
}

bool SessionStore::remove(SessionID id)
{
    if (sessions_.erase(id) == 0)
    {
        return false;
    }
    order_.erase(std::find(order_.begin(), order_.end(), id));
    loaded_.erase(id);
    return true;
}

void SessionStore::clear()
{
    sessions_.clear();
    order_.clear();
    loaded_.clear();
    next_id_ = 0;
}

bool SessionStore::contains(SessionID id) const
{
    return sessions_.contains(id);
}

Session& SessionStore::at(SessionID id)
{
    return sessions_.at(id);
}

const Session& SessionStore::at(SessionID id) const
{
    return sessions_.at(id);
}

std::vector<SessionID> SessionStore::loadedIds() const
{
    std::vector<SessionID> ids;
    for (const SessionID id : order_)
    {
        if (loaded_.contains(id))
        {
            ids.push_back(id);
        }
    }
    return ids;
}

int SessionStore::position(SessionID id) const
{
    const auto it = std::find(order_.begin(), order_.end(), id);
    return it == order_.end() ? -1 : static_cast<int>(it - order_.begin());
}

bool SessionStore::isLoaded(SessionID id) const
{
    return loaded_.contains(id);
}

void SessionStore::setLoaded(SessionID id, bool loaded)
{
    if (!sessions_.contains(id))
    {
        throw std::out_of_range("SessionStore::setLoaded: no session with this ID");
    }
    if (loaded)
    {
        loaded_.insert(id);
    }
    else
    {
        loaded_.erase(id);
    }
}

bool SessionStore::allLoaded() const
{
    return !order_.empty() && loaded_.size() == order_.size();
}

bool SessionStore::anyLoaded() const
{
    return !loaded_.empty();
}

bool SessionStore::setOrder(const std::vector<SessionID>& order)
{
    if (order.size() != order_.size())
    {
        return false;
    }
    std::vector<SessionID> sorted_new = order;
    std::vector<SessionID> sorted_old = order_;
    std::sort(sorted_new.begin(), sorted_new.end());
    std::sort(sorted_old.begin(), sorted_old.end());
    if (sorted_new != sorted_old)
    {
        return false;
    }
    order_ = order;
    return true;
}
