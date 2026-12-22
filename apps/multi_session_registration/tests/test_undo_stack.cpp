#include <doctest.h>

#include "../undo_stack.h"

namespace
{
    // A loaded session with `scans` scans, each at x = `x`
    SessionID addLoaded(SessionStore& store, int scans, double x)
    {
        const SessionID id = store.add("s.mjs");
        auto& point_clouds = store.at(id).point_clouds_container.point_clouds;
        point_clouds.resize(scans);
        for (auto& pc : point_clouds)
        {
            pc.m_pose = Eigen::Affine3d::Identity();
            pc.m_pose.translation().x() = x;
        }
        store.setLoaded(id, true);
        return id;
    }

    double x(const SessionStore& store, SessionID id, int scan = 0)
    {
        return store.at(id).point_clouds_container.point_clouds[scan].m_pose.translation().x();
    }

    void setX(SessionStore& store, SessionID id, double value)
    {
        for (auto& pc : store.at(id).point_clouds_container.point_clouds)
            pc.m_pose.translation().x() = value;
    }

    Step3Memento withActiveEdge(int index)
    {
        Step3Memento memento;
        memento.index_active_edge = index;
        return memento;
    }
} // namespace

TEST_CASE("undo and redo walk the steps in order")
{
    UndoStack stack;
    CHECK_FALSE(stack.canUndo());
    CHECK_FALSE(stack.canRedo());
    CHECK_FALSE(stack.undo(withActiveEdge(0)).has_value());
    CHECK_FALSE(stack.redo(withActiveEdge(0)).has_value());

    // States 0 -a-> 1 -b-> 2
    stack.push(withActiveEdge(0), "a");
    stack.push(withActiveEdge(1), "b");
    CHECK(stack.undoLabel() == "b");
    CHECK(stack.redoLabel().empty());

    CHECK(stack.undo(withActiveEdge(2))->index_active_edge == 1);
    CHECK(stack.undoLabel() == "a");
    CHECK(stack.redoLabel() == "b");
    CHECK(stack.undo(withActiveEdge(1))->index_active_edge == 0);
    CHECK_FALSE(stack.canUndo());

    CHECK(stack.redo(withActiveEdge(0))->index_active_edge == 1);
    CHECK(stack.redo(withActiveEdge(1))->index_active_edge == 2);
    CHECK_FALSE(stack.canRedo());
    CHECK(stack.undoLabel() == "b");
}

TEST_CASE("a new step drops the redo steps")
{
    UndoStack stack;
    stack.push(withActiveEdge(0), "a");
    REQUIRE(stack.undo(withActiveEdge(1)).has_value());
    REQUIRE(stack.canRedo());

    stack.push(withActiveEdge(0), "c");
    CHECK_FALSE(stack.canRedo());
    CHECK(stack.undoLabel() == "c");
}

TEST_CASE("the oldest steps are dropped over the memory budget, the newest one stays")
{
    Step3Memento big;
    big.poses[0].resize(1000);
    const size_t step_bytes = big.bytes();
    CHECK(step_bytes >= 1000 * sizeof(Eigen::Affine3d));

    UndoStack stack(3 * step_bytes);
    for (int i = 0; i < 5; i++)
    {
        big.index_active_edge = i;
        stack.push(big, "step");
    }
    CHECK(stack.bytes() <= 3 * step_bytes);
    CHECK(stack.undo(big)->index_active_edge == 4);
    CHECK(stack.undo(big)->index_active_edge == 3);
    CHECK(stack.undo(big)->index_active_edge == 2);
    CHECK_FALSE(stack.canUndo());

    UndoStack tiny(1);
    tiny.push(big, "first");
    tiny.push(big, "second");
    CHECK(tiny.undoLabel() == "second");
    REQUIRE(tiny.undo(big).has_value());
    CHECK_FALSE(tiny.canUndo());
}

TEST_CASE("clear empties both directions")
{
    UndoStack stack;
    stack.push(withActiveEdge(0), "a");
    stack.push(withActiveEdge(1), "b");
    REQUIRE(stack.undo(withActiveEdge(2)).has_value());
    stack.clear();
    CHECK_FALSE(stack.canUndo());
    CHECK_FALSE(stack.canRedo());
    CHECK(stack.bytes() == 0);
}

TEST_CASE("restore puts back scan poses, their mirrors and the edges")
{
    SessionStore store;
    const SessionID a = addLoaded(store, 2, 1.0);
    const SessionID b = addLoaded(store, 3, 2.0);
    std::vector<Edge> edges(1);
    edges[0].session_id_from = a;
    edges[0].session_id_to = b;
    edges[0].index_from = 0;
    edges[0].index_to = 1;
    edges[0].relative_pose_tb.px = 5.0;

    const Step3Memento memento = captureMemento(store, edges);
    CHECK(memento.poses.at(a).size() == 2);
    CHECK(memento.poses.at(b).size() == 3);

    setX(store, a, 10.0);
    setX(store, b, 20.0);
    edges[0].relative_pose_tb.px = 6.0;
    edges.push_back(edges[0]);

    restoreMemento(memento, store, edges);
    CHECK(x(store, a) == 1.0);
    CHECK(x(store, b, 2) == 2.0);
    CHECK(store.at(b).point_clouds_container.point_clouds[2].pose.px == doctest::Approx(2.0));
    CHECK(store.at(b).point_clouds_container.point_clouds[2].gui_translation[0] == doctest::Approx(2.0f));
    REQUIRE(edges.size() == 1);
    CHECK(edges[0].relative_pose_tb.px == 5.0);
    CHECK(edges[0].is_valid);
}

TEST_CASE("restore skips sessions that no longer fit and invalidates their edges")
{
    SessionStore store;
    const SessionID gone = addLoaded(store, 2, 1.0);
    const SessionID resized = addLoaded(store, 2, 2.0);
    const SessionID unloaded = addLoaded(store, 2, 3.0);
    const SessionID kept = addLoaded(store, 2, 4.0);
    std::vector<Edge> edges(2);
    edges[0].session_id_from = gone;
    edges[0].session_id_to = kept;
    edges[1].session_id_from = unloaded;
    edges[1].session_id_to = kept;

    const Step3Memento memento = captureMemento(store, edges);

    store.remove(gone);
    store.at(resized).point_clouds_container.point_clouds.resize(3);
    setX(store, resized, 20.0);
    store.setLoaded(unloaded, false);
    setX(store, unloaded, 30.0);
    setX(store, kept, 40.0);

    restoreMemento(memento, store, edges);
    CHECK_FALSE(store.contains(gone));
    CHECK(x(store, resized) == 20.0);
    CHECK(x(store, unloaded) == 30.0);
    CHECK(x(store, kept) == 4.0);
    REQUIRE(edges.size() == 2);
    CHECK_FALSE(edges[0].is_valid);
    CHECK(edges[1].is_valid);
}

TEST_CASE("setScanPoses rejects a wrong number of poses")
{
    SessionStore store;
    const SessionID id = addLoaded(store, 2, 1.0);
    CHECK_FALSE(setScanPoses(store.at(id), std::vector<Eigen::Affine3d>(3, Eigen::Affine3d::Identity())));
    CHECK(x(store, id) == 1.0);
}
