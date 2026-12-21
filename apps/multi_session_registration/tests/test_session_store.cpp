#define DOCTEST_CONFIG_IMPLEMENT_WITH_MAIN
#include <doctest.h>

#include "../session_store.h"

TEST_CASE("add gives new IDs in project order, unloaded")
{
    SessionStore store;
    const SessionID a = store.add("a.mjs");
    const SessionID b = store.add("b.mjs");

    CHECK(a != b);
    CHECK(store.ids() == std::vector<SessionID>{ a, b });
    CHECK(store.at(a).session_file_name == "a.mjs");
    CHECK(store.at(b).session_file_name == "b.mjs");
    CHECK_FALSE(store.isLoaded(a));
    CHECK_FALSE(store.anyLoaded());
    CHECK_FALSE(store.allLoaded());
    CHECK(store.loadedIds().empty());
}

TEST_CASE("an ID is not reused after remove")
{
    SessionStore store;
    store.add("a.mjs");
    const SessionID b = store.add("b.mjs");
    REQUIRE(store.remove(b));

    const SessionID c = store.add("c.mjs");
    CHECK(c != b);
    CHECK_FALSE(store.contains(b));
    CHECK_FALSE(store.remove(b));
    CHECK_THROWS_AS(store.at(b), std::out_of_range);
}

TEST_CASE("add with an ID rejects a negative or taken ID and moves the counter past it")
{
    SessionStore store;
    CHECK(store.add(5, "a.mjs"));
    CHECK_FALSE(store.add(5, "b.mjs"));
    CHECK_FALSE(store.add(InvalidSessionID, "c.mjs"));
    CHECK(store.size() == 1);

    CHECK(store.add("d.mjs") == 6);
    CHECK(store.add(2, "e.mjs"));
    CHECK(store.add("f.mjs") == 7);
    CHECK(store.ids() == std::vector<SessionID>{ 5, 6, 2, 7 });
}

TEST_CASE("clear removes all sessions and starts IDs from 0")
{
    SessionStore store;
    store.add("a.mjs");
    store.add("b.mjs");
    store.setLoaded(0, true);
    store.clear();

    CHECK(store.empty());
    CHECK_FALSE(store.anyLoaded());
    CHECK(store.add("c.mjs") == 0);
}

TEST_CASE("loaded state per session")
{
    SessionStore store;
    const SessionID a = store.add("a.mjs");
    const SessionID b = store.add("b.mjs");
    const SessionID c = store.add("c.mjs");

    store.setLoaded(c, true);
    store.setLoaded(a, true);
    CHECK(store.loadedIds() == std::vector<SessionID>{ a, c });
    CHECK(store.anyLoaded());
    CHECK_FALSE(store.allLoaded());

    store.setLoaded(b, true);
    CHECK(store.allLoaded());

    store.setLoaded(b, false);
    CHECK_FALSE(store.isLoaded(b));
    CHECK_FALSE(store.allLoaded());

    store.remove(b);
    CHECK(store.allLoaded());
    CHECK_THROWS_AS(store.setLoaded(b, true), std::out_of_range);
}

TEST_CASE("setOrder takes only a permutation of the IDs")
{
    SessionStore store;
    const SessionID a = store.add("a.mjs");
    const SessionID b = store.add("b.mjs");
    const SessionID c = store.add("c.mjs");

    CHECK(store.setOrder({ c, a, b }));
    CHECK(store.ids() == std::vector<SessionID>{ c, a, b });
    CHECK(store.position(c) == 0);
    CHECK(store.position(b) == 2);
    CHECK(store.position(42) == -1);

    CHECK_FALSE(store.setOrder({ a, b }));
    CHECK_FALSE(store.setOrder({ a, a, b }));
    CHECK_FALSE(store.setOrder({ a, b, 42 }));
    CHECK(store.ids() == std::vector<SessionID>{ c, a, b });
}

TEST_CASE("withLoadedVector passes the loaded sessions in project order and moves them back")
{
    SessionStore store;
    const SessionID a = store.add("a.mjs");
    const SessionID b = store.add("b.mjs");
    const SessionID c = store.add("c.mjs");
    store.setLoaded(a, true);
    store.setLoaded(c, true);
    store.setOrder({ c, b, a });

    const size_t count = store.withLoadedVector(
        [](std::vector<Session>& loaded)
        {
            REQUIRE(loaded.size() == 2);
            CHECK(loaded[0].session_file_name == "c.mjs");
            CHECK(loaded[1].session_file_name == "a.mjs");
            loaded[0].is_ground_truth = true;
            return loaded.size();
        });

    CHECK(count == 2);
    CHECK(store.at(c).is_ground_truth);
    CHECK(store.at(c).session_file_name == "c.mjs");
    CHECK(store.at(a).session_file_name == "a.mjs");
    CHECK(store.at(b).session_file_name == "b.mjs");
}
