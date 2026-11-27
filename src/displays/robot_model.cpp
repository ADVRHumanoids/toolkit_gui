// RViz RobotModel: the URDF's visuals (meshes, boxes, cylinders, spheres) posed by TF.
#include "displays/display.hpp"

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <assimp/Importer.hpp>
#include <assimp/postprocess.h>
#include <assimp/scene.h>
#include <imgui.h>
#include <std_msgs/msg/string.hpp>
#include <urdf_model/model.h>
#include <urdf_parser/urdf_parser.h>

#include <map>
#include <set>

namespace debug_viz {

namespace {

Iso toIso(const urdf::Pose& p)
{
    Iso out = Iso::Identity();
    out.translate(Vec3(p.position.x, p.position.y, p.position.z));
    out.rotate(Eigen::Quaternionf(p.rotation.w, p.rotation.x, p.rotation.y, p.rotation.z));
    return out;
}

// package://pkg/path and file:// URIs as paths; empty if the package is unknown.
std::string resolve(const std::string& uri)
{
    const std::string package = "package://", file = "file://";
    if (uri.rfind(package, 0) == 0) {
        const auto rest = uri.substr(package.size());
        const auto slash = rest.find('/');
        try {
            return ament_index_cpp::get_package_share_directory(rest.substr(0, slash)) +
                   rest.substr(slash);
        } catch (const std::exception&) {
            return "";
        }
    }
    if (uri.rfind(file, 0) == 0) {
        return uri.substr(file.size());
    }
    return uri;
}

struct MeshData
{
    std::vector<MeshVertex> vertices;
    std::vector<std::uint32_t> indices;
};

bool loadMesh(const std::string& path, MeshData& out)
{
    Assimp::Importer importer;
    const aiScene* scene = importer.ReadFile(path, aiProcess_Triangulate | aiProcess_GenSmoothNormals |
                                                     aiProcess_JoinIdenticalVertices |
                                                     aiProcess_PreTransformVertices);
    if (!scene) {
        return false;
    }
    for (unsigned m = 0; m < scene->mNumMeshes; ++m) {
        const aiMesh* mesh = scene->mMeshes[m];
        const auto base = static_cast<std::uint32_t>(out.vertices.size());
        for (unsigned v = 0; v < mesh->mNumVertices; ++v) {
            const auto& p = mesh->mVertices[v];
            const aiVector3D n = mesh->HasNormals() ? mesh->mNormals[v] : aiVector3D(0, 0, 1);
            out.vertices.push_back({ p.x, p.y, p.z, n.x, n.y, n.z, 255, 255, 255, 255 });
        }
        for (unsigned f = 0; f < mesh->mNumFaces; ++f) {
            const aiFace& face = mesh->mFaces[f];
            if (face.mNumIndices == 3) {
                out.indices.insert(out.indices.end(),
                                   { base + face.mIndices[0], base + face.mIndices[1], base + face.mIndices[2] });
            }
        }
    }
    return !out.indices.empty();
}

class RobotModelDisplay : public Display
{
  public:
    explicit RobotModelDisplay(const YAML::Node& cfg)
      : Display(cfg)
      , alpha_(get<float>(cfg, "alpha", 1.0f))
    {
    }

    void draw(Scene& scene, const Context& ctx) override
    {
        std::unique_ptr<Model> model;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            model.swap(pending_);
        }
        if (model) {
            upload(*model);
        }
        std::size_t missing = 0;
        for (const auto& link : links_) {
            const auto pose = ctx.tf->lookup(ctx.fixed_frame, link.name, rclcpp::Time(), true);
            if (!pose) {
                ++missing;
                continue;
            }
            for (const auto& v : link.visuals) {
                const Iso p = *pose * v.origin;
                Rgba c = v.color;
                c.a *= alpha_;
                switch (v.kind) {
                    case Visual::Mesh: {
                        Mat4 m = p.matrix();
                        m.block<3, 3>(0, 0) *= v.size.asDiagonal();
                        scene.mesh(*meshes_.at(v.mesh), m, c);
                        break;
                    }
                    case Visual::Box: scene.box(p, v.size, c); break;
                    case Visual::Cylinder: scene.cylinder(p, v.size.x(), v.size.z(), c); break;
                    case Visual::Sphere: scene.sphere(p.translation(), v.size, c); break;
                }
            }
        }
        status_ = notes_;
        if (missing) {
            status_ += (status_.empty() ? "" : "\n") + std::to_string(missing) + " links without TF to " +
                       ctx.fixed_frame;
        }
    }

  protected:
    void subscribe(const rclcpp::Node::SharedPtr& node) override
    {
        sub_ = node->create_subscription<std_msgs::msg::String>(
          topic_, qos(rclcpp::QoS(1).transient_local()),
          [this](std_msgs::msg::String::SharedPtr msg) { parse(msg->data); });
    }

    void clear() override
    {
        std::lock_guard<std::mutex> lock(mutex_);
        pending_.reset();
        links_.clear();
        meshes_.clear();
    }

    void settings() override
    {
        ImGui::SliderFloat("alpha", &alpha_, 0.0f, 1.0f);
        ImGui::Text("%zu links with visuals, %zu meshes", links_.size(), meshes_.size());
    }

  private:
    struct Visual
    {
        enum Kind
        {
            Mesh,
            Box,
            Cylinder,
            Sphere
        } kind = Box;
        Iso origin = Iso::Identity();
        Vec3 size = Vec3::Ones(); // mesh scale; box size; cylinder (radius, -, length); sphere diameter
        std::string mesh;
        Rgba color{ 0.8f, 0.8f, 0.8f, 1.0f };
    };
    struct Link
    {
        std::string name;
        std::vector<Visual> visuals;
    };
    struct Model
    {
        std::vector<Link> links;
        std::map<std::string, MeshData> meshes;
        std::string notes;
    };

    // Callback thread: parses the URDF and loads its meshes.
    void parse(const std::string& xml)
    {
        received();
        auto model = std::make_unique<Model>();
        const auto urdf = urdf::parseURDF(xml);
        if (!urdf) {
            model->notes = "URDF does not parse";
        } else {
            std::set<std::string> failed;
            for (const auto& [name, link] : urdf->links_) {
                Link out{ name, {} };
                for (const auto& visual : link->visual_array) {
                    if (!visual || !visual->geometry) {
                        continue;
                    }
                    Visual v;
                    v.origin = toIso(visual->origin);
                    if (visual->material) {
                        const auto& c = visual->material->color;
                        if (c.a > 0.0f && (c.r > 0.0f || c.g > 0.0f || c.b > 0.0f)) {
                            v.color = { c.r, c.g, c.b, c.a };
                        }
                    }
                    const auto& g = visual->geometry;
                    if (g->type == urdf::Geometry::MESH) {
                        const auto& mesh = static_cast<const urdf::Mesh&>(*g);
                        v.kind = Visual::Mesh;
                        v.size = Vec3(mesh.scale.x, mesh.scale.y, mesh.scale.z);
                        v.mesh = resolve(mesh.filename);
                        if (!model->meshes.count(v.mesh)) {
                            MeshData data;
                            if (v.mesh.empty() || !loadMesh(v.mesh, data)) {
                                failed.insert(mesh.filename);
                                continue;
                            }
                            model->meshes[v.mesh] = std::move(data);
                        }
                    } else if (g->type == urdf::Geometry::BOX) {
                        const auto& d = static_cast<const urdf::Box&>(*g).dim;
                        v.kind = Visual::Box;
                        v.size = Vec3(d.x, d.y, d.z);
                    } else if (g->type == urdf::Geometry::CYLINDER) {
                        const auto& c = static_cast<const urdf::Cylinder&>(*g);
                        v.kind = Visual::Cylinder;
                        v.size = Vec3(c.radius, c.radius, c.length);
                    } else if (g->type == urdf::Geometry::SPHERE) {
                        v.kind = Visual::Sphere;
                        v.size = Vec3::Constant(2.0 * static_cast<const urdf::Sphere&>(*g).radius);
                    } else {
                        continue;
                    }
                    out.visuals.push_back(std::move(v));
                }
                if (!out.visuals.empty()) {
                    model->links.push_back(std::move(out));
                }
            }
            if (!failed.empty()) {
                model->notes = std::to_string(failed.size()) + " meshes not loaded, e.g. " + *failed.begin();
                RCLCPP_WARN(rclcpp::get_logger("robot_debug_viz"), "RobotModel: %s", model->notes.c_str());
            }
        }
        std::lock_guard<std::mutex> lock(mutex_);
        pending_ = std::move(model);
    }

    void upload(Model& model)
    {
        meshes_.clear();
        for (auto& [path, data] : model.meshes) {
            auto buffer = std::make_unique<GpuBuffer<MeshVertex>>();
            buffer->upload(data.vertices, data.indices);
            meshes_[path] = std::move(buffer);
        }
        links_ = std::move(model.links);
        notes_ = model.notes;
    }

    float alpha_;
    std::unique_ptr<Model> pending_;
    std::vector<Link> links_;
    std::map<std::string, std::unique_ptr<GpuBuffer<MeshVertex>>> meshes_;
    std::string notes_;
};

} // namespace

std::unique_ptr<Display> makeRobotModel(const YAML::Node& cfg)
{
    return std::make_unique<RobotModelDisplay>(cfg);
}

} // namespace debug_viz
