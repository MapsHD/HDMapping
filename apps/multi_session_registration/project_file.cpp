#include "project_file.h"

#include <HDMapping/BuildInfo.h>
#include <HDMapping/SessionPaths.h>

#include <nlohmann/json.hpp>

#include <filesystem>
#include <fstream>
#include <iostream>

namespace fs = std::filesystem;

bool loadProjectFile(const std::string& file_name, SessionStore& sessions, std::vector<Edge>& edges)
{
    std::cout << "Opening project file: '" << file_name << "'\n";

    SessionStore loaded_sessions;
    std::vector<Edge> loaded_edges;
    try
    {
        std::ifstream fs(file_name);
        if (!fs.good())
            return false;
        nlohmann::json data = nlohmann::json::parse(fs);
        fs.close();

        auto& jsessions = data["session_file_names"];
        bool has_ids = !jsessions.empty();
        for (const auto& fn_json : jsessions)
            has_ids = has_ids && fn_json.contains("session_id");

        std::cout << "Contained sessions:\n";
        for (size_t i = 0; i < jsessions.size(); i++)
        {
            auto& fn_json = jsessions[i];
            const std::string fn = resolveProjectPath(fn_json["session_file_name"].get<std::string>(), file_name);
            const SessionID id = has_ids ? fn_json["session_id"].get<SessionID>() : static_cast<SessionID>(i);
            if (!loaded_sessions.add(id, fn))
            {
                std::cout << "can't load project settings: session ID " << id << " is not valid or used twice\n";
                return false;
            }
            std::cout << id << ": '" << fn << "'";
            if (!fs::exists(fn))
                std::cout << "  (WARNING: session file does not exist! Please manually adapt path)";
            std::cout << "\n";
        }

        // Before session IDs, edges named sessions by their position in session_file_names.
        const auto session_of = [&](nlohmann::json& edge_json, const char* id_key, const char* position_key)
        {
            if (has_ids && edge_json.contains(id_key))
                return edge_json[id_key].get<SessionID>();
            const int position = edge_json[position_key].get<int>();
            const auto& ids = loaded_sessions.ids();
            return position >= 0 && position < static_cast<int>(ids.size()) ? ids[position] : InvalidSessionID;
        };

        for (auto& edge_json : data["loop_closure_edges"])
        {
            Edge edge;
            edge.index_from = edge_json["index_from"];
            edge.index_to = edge_json["index_to"];
            edge.is_fixed_fi = edge_json["is_fixed_fi"];
            edge.is_fixed_ka = edge_json["is_fixed_ka"];
            edge.is_fixed_om = edge_json["is_fixed_om"];
            edge.is_fixed_px = edge_json["is_fixed_px"];
            edge.is_fixed_py = edge_json["is_fixed_py"];
            edge.is_fixed_pz = edge_json["is_fixed_pz"];
            edge.relative_pose_tb.fi = edge_json["fi"];
            edge.relative_pose_tb.ka = edge_json["ka"];
            edge.relative_pose_tb.om = edge_json["om"];
            edge.relative_pose_tb.px = edge_json["px"];
            edge.relative_pose_tb.py = edge_json["py"];
            edge.relative_pose_tb.pz = edge_json["pz"];
            edge.relative_pose_tb_weights.fi = edge_json["w_fi"];
            edge.relative_pose_tb_weights.ka = edge_json["w_ka"];
            edge.relative_pose_tb_weights.om = edge_json["w_om"];
            edge.relative_pose_tb_weights.px = edge_json["w_px"];
            edge.relative_pose_tb_weights.py = edge_json["w_py"];
            edge.relative_pose_tb_weights.pz = edge_json["w_pz"];
            edge.session_id_from = session_of(edge_json, "session_id_from", "index_session_from");
            edge.session_id_to = session_of(edge_json, "session_id_to", "index_session_to");
            edge.is_valid = loaded_sessions.contains(edge.session_id_from) && loaded_sessions.contains(edge.session_id_to);
            if (!edge.is_valid)
                std::cout << "WARNING: edge " << loaded_edges.size() << " connects a session that is not in the project, ignored\n";
            loaded_edges.push_back(edge);
        }

        std::cout << "Found " << loaded_edges.size() << "edges\nOpening done\n";
    } catch (std::exception& e)
    {
        std::cout << "can't load project settings: " << e.what() << std::endl;
        return false;
    }

    sessions = std::move(loaded_sessions);
    edges = std::move(loaded_edges);
    return true;
}

bool saveProjectFile(const std::string& file_name, const SessionStore& sessions, const std::vector<Edge>& edges)
{
    std::cout << "saving file: '" << file_name << "'" << std::endl;

    nlohmann::json jj;

    nlohmann::json jsession_file_names = nlohmann::json::array();
    for (const SessionID id : sessions.ids())
    {
        nlohmann::json jfn{ { "session_file_name", toSessionPath(sessions.at(id).session_file_name, file_name) }, { "session_id", id } };
        jsession_file_names.push_back(jfn);
    }
    jj["session_file_names"] = jsession_file_names;

    nlohmann::json jloop_closure_edges = nlohmann::json::array();
    for (const auto& edge : edges)
    {
        const int position_from = sessions.position(edge.session_id_from);
        const int position_to = sessions.position(edge.session_id_to);
        if (!edge.is_valid || position_from < 0 || position_to < 0)
            continue;
        nlohmann::json jloop_closure_edge{
            { "px", edge.relative_pose_tb.px },
            { "py", edge.relative_pose_tb.py },
            { "pz", edge.relative_pose_tb.pz },
            { "om", edge.relative_pose_tb.om },
            { "fi", edge.relative_pose_tb.fi },
            { "ka", edge.relative_pose_tb.ka },
            { "w_px", edge.relative_pose_tb_weights.px },
            { "w_py", edge.relative_pose_tb_weights.py },
            { "w_pz", edge.relative_pose_tb_weights.pz },
            { "w_om", edge.relative_pose_tb_weights.om },
            { "w_fi", edge.relative_pose_tb_weights.fi },
            { "w_ka", edge.relative_pose_tb_weights.ka },
            { "index_from", edge.index_from },
            { "index_to", edge.index_to },
            { "is_fixed_px", edge.is_fixed_px },
            { "is_fixed_py", edge.is_fixed_py },
            { "is_fixed_pz", edge.is_fixed_pz },
            { "is_fixed_om", edge.is_fixed_om },
            { "is_fixed_fi", edge.is_fixed_fi },
            { "is_fixed_ka", edge.is_fixed_ka },
            { "index_session_from", position_from },
            { "index_session_to", position_to },
            { "session_id_from", edge.session_id_from },
            { "session_id_to", edge.session_id_to },
        };
        jloop_closure_edges.push_back(jloop_closure_edge);
    }
    jj["loop_closure_edges"] = jloop_closure_edges;
    jj["build_info"] = buildInfoJson();

    std::ofstream fs(file_name);
    if (!fs.good())
        return false;
    fs << jj.dump(2);
    fs.close();

    return true;
}
