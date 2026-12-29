#include "go2_navigation/alignment.hpp"

#include <yaml-cpp/yaml.h>
#include <openssl/evp.h>
#include <array>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <limits>
#include <memory>
#include <sstream>
#include <stdexcept>

namespace go2_navigation {
namespace {
namespace fs = std::filesystem;

void require(bool condition, const std::string& message) {
    if (!condition) {
        throw std::runtime_error(message);
    }
}

Eigen::Vector3d vector3(const YAML::Node& value) {
    require(value.IsSequence() && value.size() == 3, "Expected a three-component vector in alignment.yaml");
    const Eigen::Vector3d vector(value[0].as<double>(), value[1].as<double>(), value[2].as<double>());
    require(vector.allFinite(), "Alignment vector contains non-finite values");
    return vector;
}

std::string sha256_file(const fs::path& path) {
    std::ifstream file(path, std::ios::binary);
    require(static_cast<bool>(file), "Cannot read " + path.string());
    const std::unique_ptr<EVP_MD_CTX, decltype(&EVP_MD_CTX_free)> context(EVP_MD_CTX_new(), EVP_MD_CTX_free);
    require(context && EVP_DigestInit_ex(context.get(), EVP_sha256(), nullptr) == 1, "Cannot initialize SHA-256");
    std::array<char, 64 * 1024> buffer;
    while (file.read(buffer.data(), buffer.size()) || file.gcount() > 0) {
        require(EVP_DigestUpdate(context.get(), buffer.data(), static_cast<std::size_t>(file.gcount())) == 1,
                "SHA-256 update failed");
    }
    require(file.eof() && !file.bad(), "Cannot read complete file " + path.string());
    unsigned char digest[EVP_MAX_MD_SIZE];
    unsigned int  size = 0;
    require(EVP_DigestFinal_ex(context.get(), digest, &size) == 1, "SHA-256 finalization failed");
    std::ostringstream hex;
    hex << std::hex << std::setfill('0');
    for (unsigned int i = 0; i < size; ++i) {
        hex << std::setw(2) << static_cast<unsigned int>(digest[i]);
    }
    return hex.str();
}

void verify_hash(const fs::path& path, const YAML::Node& expected_hash) {
    require(sha256_file(path) == expected_hash.as<std::string>(), "SHA-256 mismatch for " + path.string());
}

void verify_grid(const fs::path& directory, const YAML::Node& grid) {
    const fs::path yaml_file  = directory / grid["yaml"].as<std::string>();
    const fs::path image_file = directory / grid["image"].as<std::string>();
    verify_hash(yaml_file, grid["yaml_sha256"]);
    verify_hash(image_file, grid["image_sha256"]);
    const YAML::Node map_yaml = YAML::LoadFile(yaml_file.string());
    require(fs::weakly_canonical(yaml_file.parent_path() / map_yaml["image"].as<std::string>()) ==
                fs::weakly_canonical(image_file),
            "Map YAML image differs from alignment manifest");
    const double resolution = grid["resolution"].as<double>();
    require(std::isfinite(resolution) && resolution > 0.0 &&
                std::abs(resolution - map_yaml["resolution"].as<double>()) < 1e-9,
            "Map resolution differs from alignment manifest");
    const Eigen::Vector3d origin = vector3(grid["origin"]);
    require((origin - vector3(map_yaml["origin"])).norm() < 1e-9 && std::abs(origin.z()) < 1e-9,
            "Map origin differs from alignment manifest or is rotated");
    const double free_threshold     = map_yaml["free_thresh"].as<double>();
    const double occupied_threshold = map_yaml["occupied_thresh"].as<double>();
    require(map_yaml["mode"].as<std::string>() == "trinary" && map_yaml["negate"].as<int>() == 0 &&
                free_threshold > 1.0 / 255.0 && free_threshold < 1.0 - 128.0 / 255.0 &&
                occupied_threshold > 1.0 - 128.0 / 255.0 && occupied_threshold < 1.0,
            "Map thresholds do not preserve the three PGM states");

    std::ifstream image(image_file, std::ios::binary);
    std::string   magic;
    std::uint64_t width = 0, height = 0;
    int           max_value = 0;
    image >> magic >> width >> height >> max_value;
    require(image && magic == "P5" && max_value == 255 && width > 0 && height > 0 &&
                width == grid["width"].as<std::uint64_t>() && height == grid["height"].as<std::uint64_t>(),
            "Map PGM dimensions differ from alignment manifest");
    require(image.get() == '\n', "Invalid PGM header delimiter");
    const auto offset = image.tellg();
    require(offset >= 0 && width <= std::numeric_limits<std::uint64_t>::max() / height &&
                fs::file_size(image_file) - static_cast<std::uint64_t>(offset) == width * height,
            "Invalid PGM data length");
}
}  // namespace

MapAlignment load_alignment(const std::filesystem::path& alignment_file,
                            const std::filesystem::path& expected_prior_map) {
    const auto       path     = fs::absolute(alignment_file);
    const YAML::Node manifest = YAML::LoadFile(path.string());
    require(manifest["schema_version"].as<int>() == 1 && manifest["parent_frame"].as<std::string>() == "map_nav" &&
                manifest["child_frame"].as<std::string>() == "map",
            "Unsupported alignment schema or frame IDs");
    const auto transform = manifest["T_map_nav_map"];
    const auto rotation  = transform["quaternion_xyzw"];
    require(rotation.IsSequence() && rotation.size() == 4, "Expected a quaternion_xyzw in alignment.yaml");
    const Eigen::Quaterniond q(
        rotation[3].as<double>(), rotation[0].as<double>(), rotation[1].as<double>(), rotation[2].as<double>());
    require(q.coeffs().allFinite() && std::abs(q.norm() - 1.0) < 1e-6, "Alignment quaternion is not normalized");
    MapAlignment alignment;
    alignment.map_nav_map.linear()      = q.normalized().toRotationMatrix();
    alignment.map_nav_map.translation() = vector3(transform["translation"]);

    const auto            gravity = manifest["gravity_alignment"];
    const Eigen::Vector3d up      = vector3(gravity["up_map"]);
    require(std::abs(up.norm() - 1.0) < 1e-6 &&
                (alignment.map_nav_map.linear() * up - Eigen::Vector3d::UnitZ()).norm() < 1e-6 &&
                (alignment.map_nav_map * vector3(gravity["origin_map"])).norm() < 1e-6,
            "Alignment transform disagrees with its calibrated ground origin or up direction");

    const YAML::Node source_map = manifest["source"]["map_pcd"];
    const auto       map_path   = expected_prior_map.empty() ? path.parent_path() / source_map["path"].as<std::string>()
                                                             : fs::absolute(expected_prior_map);
    verify_hash(map_path, source_map["sha256"]);
    const auto grid = manifest["map_grid"];
    verify_grid(path.parent_path(), grid);
    alignment.resolution_m = grid["resolution"].as<double>();
    alignment.map_version  = grid["image_sha256"].as<std::string>();
    return alignment;
}

}  // namespace go2_navigation
