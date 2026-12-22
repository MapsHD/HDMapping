#include <doctest.h>

#include "../project_file.h"

#include <nlohmann/json.hpp>

#include <chrono>
#include <filesystem>
#include <fstream>

namespace fs = std::filesystem;

namespace
{
    // An empty folder under the system temporary folder, removed with everything in it when the test ends
    struct ScratchFolder
    {
        fs::path path;
        ScratchFolder()
        {
            const auto tick = std::chrono::steady_clock::now().time_since_epoch().count();
            path = fs::temp_directory_path() / ("hdmapping_test_project_file_" + std::to_string(tick));
            fs::create_directories(path);
        }
        ~ScratchFolder()
        {
            std::error_code ec;
            fs::remove_all(path, ec);
        }
    };

    void write(const fs::path& file, const std::string& text)
    {
        std::ofstream out(file);
        out << text;
    }

    nlohmann::json read(const fs::path& file)
    {
        std::ifstream in(file);
        return nlohmann::json::parse(in);
    }

    std::string edgeJson(const std::string& sessions)
    {
        return R"({ "px": 1, "py": 2, "pz": 3, "om": 0.1, "fi": 0.2, "ka": 0.3,
                    "w_px": 10, "w_py": 20, "w_pz": 30, "w_om": 40, "w_fi": 50, "w_ka": 60,
                    "index_from": 4, "index_to": 5,
                    "is_fixed_px": false, "is_fixed_py": false, "is_fixed_pz": false,
                    "is_fixed_om": false, "is_fixed_fi": false, "is_fixed_ka": true, )" +
            sessions + " }";
    }

    std::string fileName(const SessionStore& sessions, SessionID id)
    {
        return fs::path(sessions.at(id).session_file_name).filename().string();
    }
} // namespace

TEST_CASE("a project without session IDs gets ID = position, edges follow the positions")
{
    ScratchFolder folder;
    const fs::path project = folder.path / "old.mjp";
    write(
        project,
        R"({ "session_file_names": [ { "session_file_name": "a/session.mjs" }, { "session_file_name": "b/session.mjs" },
                                     { "session_file_name": "c/session.mjs" } ],
             "loop_closure_edges": [ )" +
            edgeJson(R"("index_session_from": 2, "index_session_to": 0)") + ", " +
            edgeJson(R"("index_session_from": 1, "index_session_to": 7)") + " ] }");

    SessionStore sessions;
    std::vector<Edge> edges;
    REQUIRE(loadProjectFile(project.string(), sessions, edges));

    CHECK(sessions.ids() == std::vector<SessionID>{ 0, 1, 2 });
    CHECK(sessions.at(0).session_file_name == (folder.path / "a" / "session.mjs").lexically_normal().string());
    CHECK_FALSE(sessions.anyLoaded());

    REQUIRE(edges.size() == 2);
    CHECK(edges[0].session_id_from == 2);
    CHECK(edges[0].session_id_to == 0);
    CHECK(edges[0].is_valid);
    CHECK(edges[0].index_from == 4);
    CHECK(edges[0].index_to == 5);
    CHECK(edges[0].relative_pose_tb.px == 1);
    CHECK(edges[0].relative_pose_tb.ka == 0.3);
    CHECK(edges[0].relative_pose_tb_weights.pz == 30);
    CHECK(edges[0].is_fixed_ka);
    CHECK_FALSE(edges[0].is_fixed_px);

    // Position 7 is not in the project
    CHECK_FALSE(edges[1].is_valid);
}

TEST_CASE("a project with session IDs keeps them, edges name sessions by ID")
{
    ScratchFolder folder;
    const fs::path project = folder.path / "new.mjp";
    write(
        project,
        R"({ "session_file_names": [ { "session_file_name": "a.mjs", "session_id": 7 }, { "session_file_name": "b.mjs", "session_id": 3 } ],
             "loop_closure_edges": [ )" +
            edgeJson(R"("index_session_from": 0, "index_session_to": 1, "session_id_from": 3, "session_id_to": 7)") + " ] }");

    SessionStore sessions;
    std::vector<Edge> edges;
    REQUIRE(loadProjectFile(project.string(), sessions, edges));

    CHECK(sessions.ids() == std::vector<SessionID>{ 7, 3 });
    CHECK(fileName(sessions, 7) == "a.mjs");
    REQUIRE(edges.size() == 1);
    // The IDs win over the positions
    CHECK(edges[0].session_id_from == 3);
    CHECK(edges[0].session_id_to == 7);
    CHECK(edges[0].is_valid);
    CHECK(sessions.add("c.mjs") == 8);
}

TEST_CASE("a project with a duplicate session ID or an unreadable file does not load")
{
    ScratchFolder folder;
    const fs::path project = folder.path / "duplicate.mjp";
    write(
        project,
        R"({ "session_file_names": [ { "session_file_name": "a.mjs", "session_id": 1 }, { "session_file_name": "b.mjs", "session_id": 1 } ],
             "loop_closure_edges": [] })");

    SessionStore sessions;
    const SessionID kept = sessions.add("kept.mjs");
    std::vector<Edge> edges(1);

    CHECK_FALSE(loadProjectFile(project.string(), sessions, edges));
    CHECK_FALSE(loadProjectFile((folder.path / "missing.mjp").string(), sessions, edges));
    write(folder.path / "broken.mjp", "{ not json");
    CHECK_FALSE(loadProjectFile((folder.path / "broken.mjp").string(), sessions, edges));

    CHECK(sessions.ids() == std::vector<SessionID>{ kept });
    CHECK(edges.size() == 1);
}

TEST_CASE("saving writes IDs and positions in project order and drops edges to removed sessions")
{
    ScratchFolder folder;
    SessionStore sessions;
    const SessionID a = sessions.add((folder.path / "a.mjs").string());
    const SessionID b = sessions.add((folder.path / "b.mjs").string());
    const SessionID c = sessions.add((folder.path / "c.mjs").string());
    sessions.remove(a);
    sessions.setOrder({ c, b });

    std::vector<Edge> edges(3);
    edges[0].session_id_from = b;
    edges[0].session_id_to = c;
    edges[0].index_from = 1;
    edges[0].index_to = 2;
    edges[0].relative_pose_tb.py = 0.5;
    edges[1].session_id_from = a;
    edges[1].session_id_to = c;
    edges[1].is_valid = false;
    edges[2].session_id_from = c;
    edges[2].session_id_to = a;

    const fs::path project = folder.path / "saved.mjp";
    REQUIRE(saveProjectFile(project.string(), sessions, edges));

    // What releases without session IDs read: positions in session_file_names
    const nlohmann::json data = read(project);
    REQUIRE(data["session_file_names"].size() == 2);
    CHECK(data["session_file_names"][0]["session_file_name"] == "c.mjs");
    CHECK(data["session_file_names"][0]["session_id"] == c);
    CHECK(data["session_file_names"][1]["session_id"] == b);
    REQUIRE(data["loop_closure_edges"].size() == 1);
    CHECK(data["loop_closure_edges"][0]["index_session_from"] == 1);
    CHECK(data["loop_closure_edges"][0]["index_session_to"] == 0);
    CHECK(data["loop_closure_edges"][0]["session_id_from"] == b);
    CHECK(data["loop_closure_edges"][0]["session_id_to"] == c);

    SessionStore reloaded;
    std::vector<Edge> reloaded_edges;
    REQUIRE(loadProjectFile(project.string(), reloaded, reloaded_edges));
    CHECK(reloaded.ids() == std::vector<SessionID>{ c, b });
    CHECK(fileName(reloaded, c) == "c.mjs");
    CHECK(fileName(reloaded, b) == "b.mjs");
    REQUIRE(reloaded_edges.size() == 1);
    CHECK(reloaded_edges[0].session_id_from == b);
    CHECK(reloaded_edges[0].session_id_to == c);
    CHECK(reloaded_edges[0].index_from == 1);
    CHECK(reloaded_edges[0].index_to == 2);
    CHECK(reloaded_edges[0].relative_pose_tb.py == 0.5);
}
