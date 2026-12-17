#pragma once

#include <GL/glew.h>

#include <Eigen/Geometry>

#include <cstdint>
#include <optional>
#include <string>
#include <vector>

struct ImDrawList;

namespace toolkit_gui {

using Mat4 = Eigen::Matrix4f;
using Iso = Eigen::Isometry3f;
using Vec3 = Eigen::Vector3f;

struct Rgba
{
    float r = 1.0f, g = 1.0f, b = 1.0f, a = 1.0f;
};

// RViz's rainbow: 0 red ... 1 magenta.
Rgba rainbow(float value);

// Cloud point: position and the scalar of the Intensity colouring.
struct CloudVertex
{
    float x, y, z, value;
};

struct ColorVertex
{
    float x, y, z;
    std::uint8_t r, g, b, a;
};

struct MeshVertex
{
    float x, y, z, nx, ny, nz;
    std::uint8_t r, g, b, a;
};

ColorVertex colorVertex(const Vec3& p, const Rgba& c);

// Vertices (and indices) on the GPU. MUST be created, used and destroyed on the render thread.
template <class V>
class GpuBuffer
{
  public:
    GpuBuffer() = default;
    ~GpuBuffer();
    GpuBuffer(const GpuBuffer&) = delete;
    GpuBuffer& operator=(const GpuBuffer&) = delete;

    void upload(const std::vector<V>& vertices, const std::vector<std::uint32_t>& indices = {});
    void draw(GLenum mode) const;
    bool empty() const { return count_ == 0; }
    std::size_t count() const { return static_cast<std::size_t>(count_); }

  private:
    GLuint vao_ = 0, vbo_ = 0, ebo_ = 0;
    GLsizei count_ = 0, index_count_ = 0;
};

// An RGBA image on the GPU, nearest-neighbour sampled. Render thread only, like GpuBuffer.
class GpuTexture
{
  public:
    GpuTexture() = default;
    ~GpuTexture();
    GpuTexture(const GpuTexture&) = delete;
    GpuTexture& operator=(const GpuTexture&) = delete;

    // rgba: width * height texels, row by row from texel (0, 0).
    void upload(int width, int height, const std::vector<std::uint8_t>& rgba);
    bool empty() const { return width_ == 0; }
    GLuint id() const { return tex_; }

  private:
    GLuint tex_ = 0;
    int width_ = 0, height_ = 0;
};

// RViz Orbit view: the eye on a sphere around the focal point, z up.
struct Camera
{
    Vec3 focal = Vec3::Zero();
    float distance = 30.0f;
    float yaw = 3.9f;
    float pitch = 1.2f;
    float fov_y = 0.785f;

    Vec3 eye(float yaw_offset = 0.0f) const;
    Mat4 view(float yaw_offset = 0.0f) const;
    Mat4 projection(float aspect) const;
};

enum class CloudColor
{
    Flat = 0,
    Axis = 1,
    Intensity = 2,
    Rgb = 3 // the scalar is r * 65536 + g * 256 + b (0-255 each)
};

struct CloudStyle
{
    CloudColor color = CloudColor::Flat;
    Rgba flat;
    float min = 0.0f, max = 1.0f;
    float size = 2.0f;       // pixels, or metres with world_size
    bool world_size = false; // Flat Squares, Boxes and Spheres
    bool sphere = false;     // round, shaded sprites
    float alpha = 1.0f;
};

class Scene
{
  public:
    bool init(std::string& error);
    // Starts a frame in the framebuffer rectangle at (x, y) from its top left, width x height;
    // yaw_offset turns the view with a followed frame.
    void begin(int x, int y, int width, int height, int framebuffer_height, const Camera& camera, float yaw_offset,
               const Rgba& background);

    void cloud(const GpuBuffer<CloudVertex>& buffer, const Mat4& model, const CloudStyle& style);
    void colored(const GpuBuffer<ColorVertex>& buffer,
                 GLenum mode,
                 const Mat4& model,
                 float size_px,
                 float alpha = 1.0f);
    void mesh(const GpuBuffer<MeshVertex>& buffer, const Mat4& model, const Rgba& tint);
    // The texture on the unit square [0, 1]² of the model's xy plane, texel (0, 0) at the origin.
    // Texels with alpha 0 are not drawn. Writes no depth (as RViz's translucent maps): what is drawn
    // after it, as paths and goals on a costmap, shows over it.
    void image(const GpuTexture& texture, const Mat4& model, float alpha);

    // Primitives with RViz's conventions: arrow along x from the pose's origin.
    void arrow(const Iso& pose,
               float shaft_length,
               float shaft_radius,
               float head_length,
               float head_radius,
               const Rgba& color);
    void axes(const Iso& pose, float length, float radius, float alpha = 1.0f);
    void sphere(const Vec3& centre, const Vec3& diameter, const Rgba& color);
    // Diameters along the pose's axes (a covariance ellipsoid: principal axes, 2 k σ).
    void ellipsoid(const Iso& pose, const Vec3& diameter, const Rgba& color);
    void box(const Iso& pose, const Vec3& size, const Rgba& color);
    void cylinder(const Iso& pose, float radius, float length, const Rgba& color); // centred, along z

    // Text at a fixed-frame point, drawn by flushLabels after the 3D scene.
    void label(const Vec3& position, const std::string& text, const Rgba& color);
    void flushLabels(ImDrawList* list);
    // Window position (ImGui display coordinates) of a fixed-frame point; none behind the camera.
    std::optional<Eigen::Vector2f> project(const Vec3& position) const;
    // Fixed-frame point of the plane z = height under a window position (ImGui display
    // coordinates); none if the ray misses it.
    std::optional<Vec3> unprojectToPlane(const Eigen::Vector2f& window, float height) const;

    float maxLineWidth() const { return max_line_width_; }

  private:
    GLuint cloud_prog_ = 0, color_prog_ = 0, mesh_prog_ = 0, image_prog_ = 0;
    GLuint quad_vao_ = 0, quad_vbo_ = 0;
    GpuBuffer<MeshVertex> unit_cylinder_, unit_cone_, unit_sphere_, unit_cube_;
    Mat4 view_ = Mat4::Identity(), proj_ = Mat4::Identity();
    int x_ = 0, y_ = 0, width_ = 1, height_ = 1; // y_ from the top
    float point_scale_ = 1.0f;
    float max_line_width_ = 1.0f;

    struct Label
    {
        Vec3 position;
        std::string text;
        Rgba color;
    };
    std::vector<Label> labels_;
};

} // namespace toolkit_gui
