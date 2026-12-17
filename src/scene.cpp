#include "scene.hpp"

#include <imgui.h>

#include <algorithm>
#include <cmath>
#include <cstddef>

namespace toolkit_gui {

namespace {

constexpr float kPi = 3.14159265358979f;

const char* kCloudVs = R"(#version 330 core
layout(location = 0) in vec4 a_point;
uniform mat4 u_model;
uniform mat4 u_view;
uniform mat4 u_proj;
uniform int u_mode;
uniform vec4 u_color;
uniform vec2 u_range;
uniform float u_size;
uniform int u_world;
uniform float u_scale;
uniform float u_alpha;
out vec4 v_color;
vec3 rainbow(float v) {
    v = clamp(v, 0.0, 1.0);
    float h = v * 5.0 + 1.0;
    float i = floor(h);
    float f = h - i;
    if (mod(i, 2.0) < 0.5) f = 1.0 - f;
    float n = 1.0 - f;
    if (i <= 1.0) return vec3(n, 0.0, 1.0);
    if (i == 2.0) return vec3(0.0, n, 1.0);
    if (i == 3.0) return vec3(0.0, 1.0, n);
    if (i == 4.0) return vec3(n, 1.0, 0.0);
    return vec3(1.0, n, 0.0);
}
void main() {
    vec4 world = u_model * vec4(a_point.xyz, 1.0);
    vec4 eye = u_view * world;
    gl_Position = u_proj * eye;
    gl_PointSize = u_world == 1 ? max(1.0, u_size * u_scale / max(-eye.z, 1e-3)) : u_size;
    float s = u_mode == 1 ? world.z : a_point.w;
    float t = (s - u_range.x) / max(u_range.y - u_range.x, 1e-6);
    vec3 c = u_mode == 0 ? u_color.rgb : rainbow(1.0 - t);
    if (u_mode == 3) {
        int v = int(a_point.w + 0.5);
        c = vec3((v >> 16) & 255, (v >> 8) & 255, v & 255) / 255.0;
    }
    v_color = vec4(c, u_alpha);
}
)";

const char* kColorVs = R"(#version 330 core
layout(location = 0) in vec3 a_position;
layout(location = 1) in vec4 a_color;
uniform mat4 u_mvp;
uniform float u_size;
uniform float u_alpha;
out vec4 v_color;
void main() {
    gl_Position = u_mvp * vec4(a_position, 1.0);
    gl_PointSize = u_size;
    v_color = vec4(a_color.rgb, a_color.a * u_alpha);
}
)";

const char* kColorFs = R"(#version 330 core
in vec4 v_color;
out vec4 o_color;
void main() { o_color = v_color; }
)";

// Spheres: the sprite's disc, lit as a sphere facing the camera.
const char* kCloudFs = R"(#version 330 core
in vec4 v_color;
uniform int u_sphere;
out vec4 o_color;
void main() {
    if (u_sphere == 0) {
        o_color = v_color;
        return;
    }
    vec2 p = gl_PointCoord * 2.0 - 1.0;
    float r2 = dot(p, p);
    if (r2 > 1.0) discard;
    o_color = vec4(v_color.rgb * (0.35 + 0.65 * sqrt(1.0 - r2)), v_color.a);
}
)";

const char* kMeshVs = R"(#version 330 core
layout(location = 0) in vec3 a_position;
layout(location = 1) in vec3 a_normal;
layout(location = 2) in vec4 a_color;
uniform mat4 u_mvp;
uniform mat3 u_normal;
uniform vec4 u_tint;
out vec4 v_color;
out vec3 v_normal;
void main() {
    gl_Position = u_mvp * vec4(a_position, 1.0);
    v_normal = u_normal * a_normal;
    v_color = a_color * u_tint;
}
)";

// Headlight: brightest facing the camera, both sides lit.
const char* kMeshFs = R"(#version 330 core
in vec4 v_color;
in vec3 v_normal;
out vec4 o_color;
void main() {
    float l = length(v_normal) > 0.0 ? abs(normalize(v_normal).z) : 1.0;
    o_color = vec4(v_color.rgb * (0.35 + 0.65 * l), v_color.a);
}
)";

const char* kImageVs = R"(#version 330 core
layout(location = 0) in vec2 a_uv;
uniform mat4 u_mvp;
out vec2 v_uv;
void main() {
    gl_Position = u_mvp * vec4(a_uv, 0.0, 1.0);
    v_uv = a_uv;
}
)";

const char* kImageFs = R"(#version 330 core
in vec2 v_uv;
uniform sampler2D u_texture;
uniform float u_alpha;
out vec4 o_color;
void main() {
    vec4 c = texture(u_texture, v_uv);
    if (c.a <= 0.0) discard;
    o_color = vec4(c.rgb, c.a * u_alpha);
}
)";

GLuint compile(GLenum type, const char* source, std::string& error)
{
    const GLuint shader = glCreateShader(type);
    glShaderSource(shader, 1, &source, nullptr);
    glCompileShader(shader);
    GLint ok = 0;
    glGetShaderiv(shader, GL_COMPILE_STATUS, &ok);
    if (!ok) {
        char log[2048];
        glGetShaderInfoLog(shader, sizeof(log), nullptr, log);
        error += log;
    }
    return shader;
}

GLuint program(const char* vs, const char* fs, std::string& error)
{
    const GLuint v = compile(GL_VERTEX_SHADER, vs, error);
    const GLuint f = compile(GL_FRAGMENT_SHADER, fs, error);
    const GLuint p = glCreateProgram();
    glAttachShader(p, v);
    glAttachShader(p, f);
    glLinkProgram(p);
    glDeleteShader(v);
    glDeleteShader(f);
    GLint ok = 0;
    glGetProgramiv(p, GL_LINK_STATUS, &ok);
    if (!ok) {
        char log[2048];
        glGetProgramInfoLog(p, sizeof(log), nullptr, log);
        error += log;
        return 0;
    }
    return p;
}

void setMat4(GLuint prog, const char* name, const Mat4& m)
{
    glUniformMatrix4fv(glGetUniformLocation(prog, name), 1, GL_FALSE, m.data());
}

MeshVertex meshVertex(const Vec3& p, const Vec3& n)
{
    return { p.x(), p.y(), p.z(), n.x(), n.y(), n.z(), 255, 255, 255, 255 };
}

constexpr int kSegments = 16;

// Radius 1, z from 0 to 1, with caps.
void unitCylinder(std::vector<MeshVertex>& v, std::vector<std::uint32_t>& idx)
{
    for (int k = 0; k <= kSegments; ++k) {
        const float a = 2.0f * kPi * k / kSegments;
        const Vec3 n(std::cos(a), std::sin(a), 0.0f);
        v.push_back(meshVertex(n, n));
        v.push_back(meshVertex(n + Vec3::UnitZ(), n));
    }
    for (int k = 0; k < kSegments; ++k) {
        const std::uint32_t b = 2 * k;
        idx.insert(idx.end(), { b, b + 2, b + 1, b + 1, b + 2, b + 3 });
    }
    for (float z : { 0.0f, 1.0f }) {
        const auto centre = static_cast<std::uint32_t>(v.size());
        const Vec3 n = z > 0.5f ? Vec3::UnitZ() : Vec3(-Vec3::UnitZ());
        v.push_back(meshVertex(Vec3(0, 0, z), n));
        for (int k = 0; k <= kSegments; ++k) {
            const float a = 2.0f * kPi * k / kSegments;
            v.push_back(meshVertex(Vec3(std::cos(a), std::sin(a), z), n));
        }
        for (int k = 0; k < kSegments; ++k) {
            idx.insert(idx.end(), { centre, centre + 1 + k, centre + 2 + k });
        }
    }
}

// Base radius 1 at z = 0, apex at z = 1.
void unitCone(std::vector<MeshVertex>& v, std::vector<std::uint32_t>& idx)
{
    for (int k = 0; k <= kSegments; ++k) {
        const float a = 2.0f * kPi * k / kSegments;
        const Vec3 n = Vec3(std::cos(a), std::sin(a), 1.0f).normalized();
        v.push_back(meshVertex(Vec3(std::cos(a), std::sin(a), 0.0f), n));
        v.push_back(meshVertex(Vec3::UnitZ(), n));
    }
    for (int k = 0; k < kSegments; ++k) {
        const std::uint32_t b = 2 * k;
        idx.insert(idx.end(), { b, b + 2, b + 1 });
    }
    const auto centre = static_cast<std::uint32_t>(v.size());
    v.push_back(meshVertex(Vec3::Zero(), -Vec3::UnitZ()));
    for (int k = 0; k <= kSegments; ++k) {
        const float a = 2.0f * kPi * k / kSegments;
        v.push_back(meshVertex(Vec3(std::cos(a), std::sin(a), 0.0f), -Vec3::UnitZ()));
    }
    for (int k = 0; k < kSegments; ++k) {
        idx.insert(idx.end(), { centre, centre + 2 + k, centre + 1 + k });
    }
}

void unitSphere(std::vector<MeshVertex>& v, std::vector<std::uint32_t>& idx)
{
    constexpr int kRings = 8;
    for (int r = 0; r <= kRings; ++r) {
        const float polar = kPi * r / kRings;
        for (int k = 0; k <= kSegments; ++k) {
            const float a = 2.0f * kPi * k / kSegments;
            const Vec3 p(std::sin(polar) * std::cos(a), std::sin(polar) * std::sin(a), std::cos(polar));
            v.push_back(meshVertex(p, p));
        }
    }
    for (int r = 0; r < kRings; ++r) {
        for (int k = 0; k < kSegments; ++k) {
            const std::uint32_t a = r * (kSegments + 1) + k;
            const std::uint32_t b = a + kSegments + 1;
            idx.insert(idx.end(), { a, b, a + 1, a + 1, b, b + 1 });
        }
    }
}

void unitCube(std::vector<MeshVertex>& v, std::vector<std::uint32_t>& idx)
{
    for (int axis = 0; axis < 3; ++axis) {
        for (float sign : { -1.0f, 1.0f }) {
            Vec3 n = Vec3::Zero();
            n[axis] = sign;
            const Vec3 u = Vec3::Unit((axis + 1) % 3) * 0.5f;
            const Vec3 w = Vec3::Unit((axis + 2) % 3) * 0.5f;
            const auto b = static_cast<std::uint32_t>(v.size());
            const Vec3 c = n * 0.5f;
            v.push_back(meshVertex(c - u - w, n));
            v.push_back(meshVertex(c + u - w, n));
            v.push_back(meshVertex(c + u + w, n));
            v.push_back(meshVertex(c - u + w, n));
            idx.insert(idx.end(), { b, b + 1, b + 2, b, b + 2, b + 3 });
        }
    }
}

Mat4 scaled(const Iso& pose, const Vec3& scale)
{
    Mat4 m = pose.matrix();
    m.block<3, 3>(0, 0) *= scale.asDiagonal();
    return m;
}

} // namespace

Rgba rainbow(float value)
{
    value = std::clamp(value, 0.0f, 1.0f);
    const float h = value * 5.0f + 1.0f;
    const int i = static_cast<int>(std::floor(h));
    float f = h - i;
    if (!(i & 1)) {
        f = 1.0f - f;
    }
    const float n = 1.0f - f;
    if (i <= 1) {
        return { n, 0.0f, 1.0f, 1.0f };
    }
    if (i == 2) {
        return { 0.0f, n, 1.0f, 1.0f };
    }
    if (i == 3) {
        return { 0.0f, 1.0f, n, 1.0f };
    }
    if (i == 4) {
        return { n, 1.0f, 0.0f, 1.0f };
    }
    return { 1.0f, n, 0.0f, 1.0f };
}

ColorVertex colorVertex(const Vec3& p, const Rgba& c)
{
    auto byte = [](float x) { return static_cast<std::uint8_t>(std::clamp(x, 0.0f, 1.0f) * 255.0f + 0.5f); };
    return { p.x(), p.y(), p.z(), byte(c.r), byte(c.g), byte(c.b), byte(c.a) };
}

template <class V>
GpuBuffer<V>::~GpuBuffer()
{
    if (vao_) {
        glDeleteVertexArrays(1, &vao_);
        glDeleteBuffers(1, &vbo_);
        glDeleteBuffers(1, &ebo_);
    }
}

template <class V>
void GpuBuffer<V>::upload(const std::vector<V>& vertices, const std::vector<std::uint32_t>& indices)
{
    if (!vao_) {
        glGenVertexArrays(1, &vao_);
        glGenBuffers(1, &vbo_);
        glGenBuffers(1, &ebo_);
        glBindVertexArray(vao_);
        glBindBuffer(GL_ARRAY_BUFFER, vbo_);
        glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, ebo_);
        const auto stride = static_cast<GLsizei>(sizeof(V));
        if constexpr (std::is_same_v<V, CloudVertex>) {
            glEnableVertexAttribArray(0);
            glVertexAttribPointer(0, 4, GL_FLOAT, GL_FALSE, stride, nullptr);
        } else if constexpr (std::is_same_v<V, ColorVertex>) {
            glEnableVertexAttribArray(0);
            glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, stride, nullptr);
            glEnableVertexAttribArray(1);
            glVertexAttribPointer(1, 4, GL_UNSIGNED_BYTE, GL_TRUE, stride,
                                  reinterpret_cast<void*>(offsetof(ColorVertex, r)));
        } else {
            glEnableVertexAttribArray(0);
            glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, stride, nullptr);
            glEnableVertexAttribArray(1);
            glVertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, stride,
                                  reinterpret_cast<void*>(offsetof(MeshVertex, nx)));
            glEnableVertexAttribArray(2);
            glVertexAttribPointer(2, 4, GL_UNSIGNED_BYTE, GL_TRUE, stride,
                                  reinterpret_cast<void*>(offsetof(MeshVertex, r)));
        }
    }
    glBindVertexArray(vao_);
    glBindBuffer(GL_ARRAY_BUFFER, vbo_);
    glBufferData(GL_ARRAY_BUFFER, static_cast<GLsizeiptr>(vertices.size() * sizeof(V)),
                 vertices.data(), GL_STATIC_DRAW);
    glBufferData(GL_ELEMENT_ARRAY_BUFFER,
                 static_cast<GLsizeiptr>(indices.size() * sizeof(std::uint32_t)), indices.data(),
                 GL_STATIC_DRAW);
    glBindVertexArray(0);
    count_ = static_cast<GLsizei>(vertices.size());
    index_count_ = static_cast<GLsizei>(indices.size());
}

template <class V>
void GpuBuffer<V>::draw(GLenum mode) const
{
    if (!count_) {
        return;
    }
    glBindVertexArray(vao_);
    if (index_count_) {
        glDrawElements(mode, index_count_, GL_UNSIGNED_INT, nullptr);
    } else {
        glDrawArrays(mode, 0, count_);
    }
    glBindVertexArray(0);
}

template class GpuBuffer<CloudVertex>;
template class GpuBuffer<ColorVertex>;
template class GpuBuffer<MeshVertex>;

GpuTexture::~GpuTexture()
{
    if (tex_) {
        glDeleteTextures(1, &tex_);
    }
}

void GpuTexture::upload(int width, int height, const std::vector<std::uint8_t>& rgba)
{
    if (!tex_) {
        glGenTextures(1, &tex_);
        glBindTexture(GL_TEXTURE_2D, tex_);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    }
    glBindTexture(GL_TEXTURE_2D, tex_);
    glPixelStorei(GL_UNPACK_ALIGNMENT, 1);
    if (width == width_ && height == height_) {
        glTexSubImage2D(GL_TEXTURE_2D, 0, 0, 0, width, height, GL_RGBA, GL_UNSIGNED_BYTE, rgba.data());
    } else {
        glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, width, height, 0, GL_RGBA, GL_UNSIGNED_BYTE, rgba.data());
    }
    glBindTexture(GL_TEXTURE_2D, 0);
    width_ = width, height_ = height;
}

Vec3 Camera::eye(float yaw_offset) const
{
    const float y = yaw + yaw_offset;
    return focal + distance * Vec3(std::cos(y) * std::cos(pitch), std::sin(y) * std::cos(pitch),
                                   std::sin(pitch));
}

Mat4 Camera::view(float yaw_offset) const
{
    const Vec3 e = eye(yaw_offset);
    const Vec3 f = (focal - e).normalized();
    Vec3 up = Vec3::UnitZ();
    if (std::abs(f.dot(up)) > 0.999f) {
        up = Vec3(-std::cos(yaw + yaw_offset), -std::sin(yaw + yaw_offset), 0.0f);
    }
    const Vec3 s = f.cross(up).normalized();
    const Vec3 u = s.cross(f);
    Mat4 m = Mat4::Identity();
    m.block<1, 3>(0, 0) = s.transpose();
    m.block<1, 3>(1, 0) = u.transpose();
    m.block<1, 3>(2, 0) = -f.transpose();
    m(0, 3) = -s.dot(e);
    m(1, 3) = -u.dot(e);
    m(2, 3) = f.dot(e);
    return m;
}

Mat4 Camera::projection(float aspect) const
{
    const float near = std::max(0.01f, distance * 0.002f);
    const float far = distance * 50.0f + 500.0f;
    const float t = 1.0f / std::tan(fov_y / 2.0f);
    Mat4 m = Mat4::Zero();
    m(0, 0) = t / aspect;
    m(1, 1) = t;
    m(2, 2) = (far + near) / (near - far);
    m(2, 3) = 2.0f * far * near / (near - far);
    m(3, 2) = -1.0f;
    return m;
}

bool Scene::init(std::string& error)
{
    cloud_prog_ = program(kCloudVs, kCloudFs, error);
    color_prog_ = program(kColorVs, kColorFs, error);
    mesh_prog_ = program(kMeshVs, kMeshFs, error);
    image_prog_ = program(kImageVs, kImageFs, error);
    if (!cloud_prog_ || !color_prog_ || !mesh_prog_ || !image_prog_) {
        return false;
    }
    const float quad[] = { 0.0f, 0.0f, 1.0f, 0.0f, 0.0f, 1.0f, 1.0f, 1.0f };
    glGenVertexArrays(1, &quad_vao_);
    glGenBuffers(1, &quad_vbo_);
    glBindVertexArray(quad_vao_);
    glBindBuffer(GL_ARRAY_BUFFER, quad_vbo_);
    glBufferData(GL_ARRAY_BUFFER, sizeof(quad), quad, GL_STATIC_DRAW);
    glEnableVertexAttribArray(0);
    glVertexAttribPointer(0, 2, GL_FLOAT, GL_FALSE, 2 * sizeof(float), nullptr);
    glBindVertexArray(0);
    std::vector<MeshVertex> v;
    std::vector<std::uint32_t> idx;
    unitCylinder(v, idx);
    unit_cylinder_.upload(v, idx);
    v.clear();
    idx.clear();
    unitCone(v, idx);
    unit_cone_.upload(v, idx);
    v.clear();
    idx.clear();
    unitSphere(v, idx);
    unit_sphere_.upload(v, idx);
    v.clear();
    idx.clear();
    unitCube(v, idx);
    unit_cube_.upload(v, idx);
    GLfloat range[2] = { 1.0f, 1.0f };
    glGetFloatv(GL_ALIASED_LINE_WIDTH_RANGE, range);
    max_line_width_ = range[1];
    return true;
}

void Scene::begin(int x,
                  int y,
                  int width,
                  int height,
                  int framebuffer_height,
                  const Camera& camera,
                  float yaw_offset,
                  const Rgba& background)
{
    x_ = x, y_ = y;
    width_ = std::max(width, 1);
    height_ = std::max(height, 1);
    view_ = camera.view(yaw_offset);
    proj_ = camera.projection(static_cast<float>(width_) / height_);
    point_scale_ = height_ / (2.0f * std::tan(camera.fov_y / 2.0f));
    labels_.clear();
    glViewport(x_, framebuffer_height - y_ - height_, width_, height_);
    glClearColor(background.r, background.g, background.b, 1.0f);
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
    glEnable(GL_DEPTH_TEST);
    // Ties go to the later display: points on a cloud's squares (MatchedPoints on Scan) show.
    glDepthFunc(GL_LEQUAL);
    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    glEnable(GL_PROGRAM_POINT_SIZE);
}

void Scene::cloud(const GpuBuffer<CloudVertex>& buffer, const Mat4& model, const CloudStyle& style)
{
    glUseProgram(cloud_prog_);
    setMat4(cloud_prog_, "u_model", model);
    setMat4(cloud_prog_, "u_view", view_);
    setMat4(cloud_prog_, "u_proj", proj_);
    glUniform1i(glGetUniformLocation(cloud_prog_, "u_mode"), static_cast<int>(style.color));
    glUniform4f(glGetUniformLocation(cloud_prog_, "u_color"), style.flat.r, style.flat.g,
                style.flat.b, 1.0f);
    glUniform2f(glGetUniformLocation(cloud_prog_, "u_range"), style.min, style.max);
    glUniform1f(glGetUniformLocation(cloud_prog_, "u_size"), style.size);
    glUniform1i(glGetUniformLocation(cloud_prog_, "u_world"), style.world_size ? 1 : 0);
    glUniform1i(glGetUniformLocation(cloud_prog_, "u_sphere"), style.sphere ? 1 : 0);
    glUniform1f(glGetUniformLocation(cloud_prog_, "u_scale"), point_scale_);
    glUniform1f(glGetUniformLocation(cloud_prog_, "u_alpha"), style.alpha);
    buffer.draw(GL_POINTS);
}

void Scene::colored(const GpuBuffer<ColorVertex>& buffer,
                    GLenum mode,
                    const Mat4& model,
                    float size_px,
                    float alpha)
{
    glUseProgram(color_prog_);
    setMat4(color_prog_, "u_mvp", proj_ * view_ * model);
    glUniform1f(glGetUniformLocation(color_prog_, "u_size"), size_px);
    glUniform1f(glGetUniformLocation(color_prog_, "u_alpha"), alpha);
    glLineWidth(std::clamp(size_px, 1.0f, max_line_width_));
    buffer.draw(mode);
    glLineWidth(1.0f);
}

void Scene::mesh(const GpuBuffer<MeshVertex>& buffer, const Mat4& model, const Rgba& tint)
{
    glUseProgram(mesh_prog_);
    const Mat4 mv = view_ * model;
    setMat4(mesh_prog_, "u_mvp", proj_ * mv);
    const Eigen::Matrix3f normal = mv.block<3, 3>(0, 0).inverse().transpose();
    glUniformMatrix3fv(glGetUniformLocation(mesh_prog_, "u_normal"), 1, GL_FALSE, normal.data());
    glUniform4f(glGetUniformLocation(mesh_prog_, "u_tint"), tint.r, tint.g, tint.b, tint.a);
    buffer.draw(GL_TRIANGLES);
}

void Scene::image(const GpuTexture& texture, const Mat4& model, float alpha)
{
    if (texture.empty()) {
        return;
    }
    glUseProgram(image_prog_);
    setMat4(image_prog_, "u_mvp", proj_ * view_ * model);
    glUniform1f(glGetUniformLocation(image_prog_, "u_alpha"), alpha);
    glActiveTexture(GL_TEXTURE0);
    glBindTexture(GL_TEXTURE_2D, texture.id());
    glUniform1i(glGetUniformLocation(image_prog_, "u_texture"), 0);
    glBindVertexArray(quad_vao_);
    glDepthMask(GL_FALSE);
    glDrawArrays(GL_TRIANGLE_STRIP, 0, 4);
    glDepthMask(GL_TRUE);
    glBindVertexArray(0);
    glBindTexture(GL_TEXTURE_2D, 0);
}

void Scene::arrow(const Iso& pose,
                  float shaft_length,
                  float shaft_radius,
                  float head_length,
                  float head_radius,
                  const Rgba& color)
{
    const Iso to_x = pose * Eigen::AngleAxisf(kPi / 2.0f, Vec3::UnitY());
    mesh(unit_cylinder_, scaled(to_x, Vec3(shaft_radius, shaft_radius, shaft_length)), color);
    mesh(unit_cone_,
         scaled(to_x * Eigen::Translation3f(0.0f, 0.0f, shaft_length),
                Vec3(head_radius, head_radius, head_length)),
         color);
}

void Scene::axes(const Iso& pose, float length, float radius, float alpha)
{
    const Iso to_x = pose * Eigen::AngleAxisf(kPi / 2.0f, Vec3::UnitY());
    const Iso to_y = pose * Eigen::AngleAxisf(-kPi / 2.0f, Vec3::UnitX());
    const Vec3 s(radius, radius, length);
    mesh(unit_cylinder_, scaled(to_x, s), { 1.0f, 0.0f, 0.0f, alpha });
    mesh(unit_cylinder_, scaled(to_y, s), { 0.0f, 1.0f, 0.0f, alpha });
    mesh(unit_cylinder_, scaled(pose, s), { 0.0f, 0.0f, 1.0f, alpha });
}

void Scene::sphere(const Vec3& centre, const Vec3& diameter, const Rgba& color)
{
    mesh(unit_sphere_, scaled(Iso(Eigen::Translation3f(centre)), diameter / 2.0f), color);
}

void Scene::ellipsoid(const Iso& pose, const Vec3& diameter, const Rgba& color)
{
    // A flat axis would make the normal matrix singular.
    mesh(unit_sphere_, scaled(pose, diameter.cwiseMax(1e-4f) / 2.0f), color);
}

void Scene::box(const Iso& pose, const Vec3& size, const Rgba& color)
{
    mesh(unit_cube_, scaled(pose, size), color);
}

void Scene::cylinder(const Iso& pose, float radius, float length, const Rgba& color)
{
    mesh(unit_cylinder_,
         scaled(pose * Eigen::Translation3f(0.0f, 0.0f, -length / 2.0f), Vec3(radius, radius, length)),
         color);
}

void Scene::label(const Vec3& position, const std::string& text, const Rgba& color)
{
    labels_.push_back({ position, text, color });
}

std::optional<Eigen::Vector2f> Scene::project(const Vec3& position) const
{
    const Eigen::Vector4f clip = proj_ * view_ * position.homogeneous();
    if (clip.w() <= 1e-4f) {
        return std::nullopt;
    }
    const ImVec2 scale = ImGui::GetIO().DisplayFramebufferScale;
    return Eigen::Vector2f((x_ + (clip.x() / clip.w() + 1.0f) * 0.5f * width_) / scale.x,
                           (y_ + (1.0f - clip.y() / clip.w()) * 0.5f * height_) / scale.y);
}

std::optional<Vec3> Scene::unprojectToPlane(const Eigen::Vector2f& window, float height) const
{
    const ImVec2 scale = ImGui::GetIO().DisplayFramebufferScale;
    const float nx = (window.x() * scale.x - x_) / width_ * 2.0f - 1.0f;
    const float ny = 1.0f - (window.y() * scale.y - y_) / height_ * 2.0f;
    const Mat4 inv = (proj_ * view_).inverse();
    const Eigen::Vector4f n = inv * Eigen::Vector4f(nx, ny, -1.0f, 1.0f);
    const Eigen::Vector4f f = inv * Eigen::Vector4f(nx, ny, 1.0f, 1.0f);
    const Vec3 a = n.head<3>() / n.w(), b = f.head<3>() / f.w();
    const Vec3 d = b - a;
    if (std::abs(d.z()) < 1e-9f) {
        return std::nullopt;
    }
    const float t = (height - a.z()) / d.z();
    if (t < 0.0f) {
        return std::nullopt;
    }
    return a + t * d;
}

void Scene::flushLabels(ImDrawList* list)
{
    for (const auto& l : labels_) {
        const auto p = project(l.position);
        if (!p) {
            continue;
        }
        const ImVec2 size = ImGui::CalcTextSize(l.text.c_str());
        list->AddText(ImVec2(p->x() - size.x / 2.0f, p->y() - size.y / 2.0f),
                      ImGui::ColorConvertFloat4ToU32(ImVec4(l.color.r, l.color.g, l.color.b, l.color.a)),
                      l.text.c_str());
    }
    labels_.clear();
}

} // namespace toolkit_gui
