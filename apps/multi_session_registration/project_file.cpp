#include "project_file.h"

#include <Core/gnss.h>
#include <HDMapping/BuildInfo.h>
#include <HDMapping/SessionPaths.h>

#include <nlohmann/json.hpp>

#include <filesystem>
#include <fstream>
#include <iostream>

namespace fs = std::filesystem;

namespace
{
    void readControlPoints(const nlohmann::json& data, const SessionStore& sessions, ProjectControlPoints& out)
    {
        if (data.contains("georeference"))
        {
            const auto& j = data["georeference"];
            out.georeference.is_set = true;
            out.georeference.latitude_deg = j.at("latitude").get<double>();
            out.georeference.longitude_deg = j.at("longitude").get<double>();
            out.georeference.geoid = GNSS::find_geoid(j.value("geoid", std::string()));
        }

        const auto read_position = [](const nlohmann::json& j, Eigen::Vector3d& position, Eigen::Vector3d& sigma)
        {
            position = Eigen::Vector3d(j.at("east").get<double>(), j.at("north").get<double>(), j.at("up").get<double>());
            sigma = Eigen::Vector3d(j.at("sigma_x").get<double>(), j.at("sigma_y").get<double>(), j.at("sigma_z").get<double>());
        };
        const auto known_session = [&](const std::string& name, SessionID id)
        {
            if (sessions.contains(id))
                return true;
            std::cout << "WARNING: '" << name << "' links session " << id << ", which is not in the project; link ignored\n";
            return false;
        };

        for (const auto& j : data.value("ground_control_points", nlohmann::json::array()))
        {
            ProjectGcp gcp;
            gcp.name = j.at("name").get<std::string>();
            read_position(j, gcp.position, gcp.sigma);
            gcp.lidar_height_above_ground = j.at("lidar_height_above_ground").get<double>();
            for (const auto& jl : j.value("links", nlohmann::json::array()))
            {
                NodeLink link{ jl.at("session_id").get<SessionID>(),
                               jl.at("index_to_node_inner").get<int>(),
                               jl.at("index_to_node_outer").get<int>() };
                if (known_session(gcp.name, link.session))
                    gcp.links.push_back(link);
            }
            out.gcps.push_back(gcp);
        }
        for (const auto& j : data.value("control_points", nlohmann::json::array()))
        {
            ProjectCp cp;
            cp.name = j.at("name").get<std::string>();
            read_position(j, cp.position, cp.sigma);
            cp.is_z_0 = j.value("is_z_0", false);
            for (const auto& jl : j.value("links", nlohmann::json::array()))
            {
                PointLink link{
                    jl.at("session_id").get<SessionID>(),
                    jl.at("index_to_pose").get<int>(),
                    Eigen::Vector3d(
                        jl.at("x_source_local").get<double>(), jl.at("y_source_local").get<double>(), jl.at("z_source_local").get<double>())
                };
                if (known_session(cp.name, link.session))
                    cp.links.push_back(link);
            }
            out.cps.push_back(cp);
        }
    }

    void writeControlPoints(nlohmann::json& data, const SessionStore& sessions, const ProjectControlPoints& points)
    {
        const auto& georeference = points.georeference;
        if (georeference.is_set)
        {
            data["georeference"] = { { "latitude", georeference.latitude_deg },
                                     { "longitude", georeference.longitude_deg },
                                     { "ellipsoid_height", 0.0 } };
            // The grid's file name, found again on load through GNSS::get_available_geoids(); absent for the ellipsoid.
            if (const std::string geoid = GNSS::geoid_file_name(georeference.geoid); !geoid.empty())
                data["georeference"]["geoid"] = geoid;
        }

        const auto position_json = [&](const std::string& name, const Eigen::Vector3d& position, const Eigen::Vector3d& sigma)
        {
            nlohmann::json j{ { "name", name },         { "east", position.x() }, { "north", position.y() }, { "up", position.z() },
                              { "sigma_x", sigma.x() }, { "sigma_y", sigma.y() }, { "sigma_z", sigma.z() } };
            // Written for the reader; ENU is what is read back.
            if (const auto lla = georeference.toWgs84(position))
            {
                j["latitude"] = lla->x();
                j["longitude"] = lla->y();
                j["ellipsoid_height"] = lla->z();
            }
            return j;
        };

        nlohmann::json jgcps = nlohmann::json::array();
        for (const auto& gcp : points.gcps)
        {
            nlohmann::json j = position_json(gcp.name, gcp.position, gcp.sigma);
            j["lidar_height_above_ground"] = gcp.lidar_height_above_ground;
            nlohmann::json jlinks = nlohmann::json::array();
            for (const auto& link : gcp.links)
                if (sessions.contains(link.session))
                    jlinks.push_back(
                        { { "session_id", link.session }, { "index_to_node_inner", link.scan }, { "index_to_node_outer", link.node } });
            j["links"] = jlinks;
            jgcps.push_back(j);
        }
        data["ground_control_points"] = jgcps;

        nlohmann::json jcps = nlohmann::json::array();
        for (const auto& cp : points.cps)
        {
            nlohmann::json j = position_json(cp.name, cp.position, cp.sigma);
            j["is_z_0"] = cp.is_z_0;
            nlohmann::json jlinks = nlohmann::json::array();
            for (const auto& link : cp.links)
                if (sessions.contains(link.session))
                    jlinks.push_back(
                        { { "session_id", link.session },
                          { "index_to_pose", link.scan },
                          { "x_source_local", link.local.x() },
                          { "y_source_local", link.local.y() },
                          { "z_source_local", link.local.z() } });
            j["links"] = jlinks;
            jcps.push_back(j);
        }
        data["control_points"] = jcps;
    }
} // namespace

bool loadProjectFile(const std::string& file_name, SessionStore& sessions, std::vector<Edge>& edges, ProjectControlPoints& control_points)
{
    std::cout << "Opening project file: '" << file_name << "'\n";

    SessionStore loaded_sessions;
    std::vector<Edge> loaded_edges;
    ProjectControlPoints loaded_control_points;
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
            // Absent in files written before edge labels; names this version does not know are dropped.
            if (edge_json.contains("labels"))
                for (const auto& name : edge_json["labels"])
                    for (const EdgeLabelInfo& info : kEdgeLabels)
                        if (name == info.name)
                            edge.labels.insert(info.label);
            edge.is_valid = loaded_sessions.contains(edge.session_id_from) && loaded_sessions.contains(edge.session_id_to);
            if (!edge.is_valid)
                std::cout << "WARNING: edge " << loaded_edges.size() << " connects a session that is not in the project, ignored\n";
            loaded_edges.push_back(edge);
        }

        readControlPoints(data, loaded_sessions, loaded_control_points);

        std::cout << "Found " << loaded_edges.size() << " edges, " << loaded_control_points.gcps.size() << " GCPs and "
                  << loaded_control_points.cps.size() << " CPs\nOpening done\n";
    } catch (std::exception& e)
    {
        std::cout << "can't load project settings: " << e.what() << std::endl;
        return false;
    }

    sessions = std::move(loaded_sessions);
    edges = std::move(loaded_edges);
    control_points = std::move(loaded_control_points);
    return true;
}

bool saveProjectFile(
    const std::string& file_name, const SessionStore& sessions, const std::vector<Edge>& edges, const ProjectControlPoints& control_points)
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
        nlohmann::json jlabels = nlohmann::json::array();
        for (const EdgeLabelInfo& info : kEdgeLabels)
            if (edge.labels.contains(info.label))
                jlabels.push_back(info.name);
        jloop_closure_edge["labels"] = jlabels;
        jloop_closure_edges.push_back(jloop_closure_edge);
    }
    jj["loop_closure_edges"] = jloop_closure_edges;
    writeControlPoints(jj, sessions, control_points);
    jj["build_info"] = buildInfoJson();

    std::ofstream fs(file_name);
    if (!fs.good())
        return false;
    fs << jj.dump(2);
    fs.close();

    return true;
}
