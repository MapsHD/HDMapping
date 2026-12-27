#include <pch/pch.h>

#include <Core/observation_picking.h>

#include <nlohmann/json.hpp>

void ObservationPicking::add_picked_to_current_observation(int index_picked, Eigen::Vector3d p)
{
    std::cout << "inserting observation: point cloud[" << index_picked << "], coordinates [" << p.x() << "," << p.y() << "," << p.z() << "]"
              << std::endl;

    // current_observation.insert_or_assign({ index_picked, p });
    auto [iterator, inserted] = current_observation.try_emplace(index_picked, p);
    if (!inserted)
    {
        iterator->second = p;
    }

    std::cout << "current_observation" << std::endl;
    for (const auto& [key, value] : current_observation)
    {
        std::cout << '[' << key << "] = " << value.x() << " " << value.y() << " " << value.z() << std::endl;
    }
}

void ObservationPicking::accept_current_observation(const std::vector<Eigen::Affine3d>& m_poses)
{
    for (auto& [key, value] : current_observation)
    {
        // glVertex3f(value.x(), value.y(), value.z());
        value = m_poses[key].inverse() * value;
    }

    observations.push_back(current_observation);

    current_observation.clear();
    std::cout << "current_observation.size(): " << current_observation.size() << std::endl;
}

void ObservationPicking::import_observations(/*std::vector<std::map<int, Eigen::Vector3d>>& observations,*/ const std::string& filename)
{
    observations.clear();
    std::ifstream fs(filename);
    nlohmann::json data = nlohmann::json::parse(fs);
    fs.close();
    for (auto& observation_json : data["observations"])
    {
        std::map<int, Eigen::Vector3d> visible_point;
        for (auto& visible_point_json : observation_json)
        {
            const auto local_coords = visible_point_json["local_coords"];
            const int scan_id = visible_point_json["scan_id"];
            assert(local_coords.size() == 3);
            visible_point[scan_id] = Eigen::Vector3d(local_coords[0], local_coords[1], local_coords[2]);
        }
        observations.push_back(visible_point);
    }
    std::cout << "number of loaded observations: " << observations.size() << std::endl;
}

void ObservationPicking::export_observation(/*std::vector<std::map<int, Eigen::Vector3d>>& observations,*/ const std::string& filename)
{
    nlohmann::json json;
    for (const auto& observation : observations)
    {
        nlohmann::json json_obs;
        for (const auto& [scan_id, local_coords] : observation)
        {
            nlohmann::json visible_point{ { "scan_id", scan_id },
                                          { "local_coords", { local_coords.x(), local_coords.y(), local_coords.z() } } };
            json_obs.push_back(visible_point);
        }
        json["observations"].push_back(json_obs);
    }
    std::ofstream fs(filename);
    fs << json.dump(2);
    fs.close();
    std::cout << "number of saved observations: " << observations.size() << std::endl;
}

void ObservationPicking::add_intersection(const Eigen::Vector3d& translation)
{
    std::cout << "ObservationPicking::add_intersection()" << std::endl;

    Intersection intersection;
    intersection.color[0] = 1.0;
    intersection.color[1] = 0.0;
    intersection.color[2] = 0.0;
    intersection.translation[0] = (float)translation.x();
    intersection.translation[1] = (float)translation.y();
    intersection.translation[2] = (float)translation.z();
    intersection.rotation[0] = 0.0f;
    intersection.rotation[1] = 0.0f;
    intersection.rotation[2] = 0.0f;
    intersection.width_length_height[0] = 2.0;
    intersection.width_length_height[1] = 2.0;
    intersection.width_length_height[2] = 2.0;

    this->intersections.push_back(intersection);
}