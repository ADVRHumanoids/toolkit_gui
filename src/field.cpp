#include "field.hpp"

#include <rclcpp/serialization.hpp>
#include <rclcpp/typesupport_helpers.hpp>
#include <rosidl_typesupport_introspection_cpp/field_types.hpp>

#include <cstdint>
#include <cstring>
#include <stdexcept>

namespace toolkit_gui {

namespace {

namespace ti = rosidl_typesupport_introspection_cpp;

const ti::MessageMember* findMember(const ti::MessageMembers* members, const std::string& name)
{
    for (std::uint32_t i = 0; i < members->member_count_; ++i) {
        if (name == members->members_[i].name_) {
            return &members->members_[i];
        }
    }
    return nullptr;
}

template <class T>
double as(const void* p)
{
    T v;
    std::memcpy(&v, p, sizeof(T));
    return static_cast<double>(v);
}

std::optional<double> primitive(std::uint8_t type, const void* p)
{
    switch (type) {
        case ti::ROS_TYPE_FLOAT:
            return as<float>(p);
        case ti::ROS_TYPE_DOUBLE:
            return as<double>(p);
        case ti::ROS_TYPE_LONG_DOUBLE:
            return as<long double>(p);
        case ti::ROS_TYPE_CHAR:
        case ti::ROS_TYPE_INT8:
            return as<std::int8_t>(p);
        case ti::ROS_TYPE_OCTET:
        case ti::ROS_TYPE_UINT8:
            return as<std::uint8_t>(p);
        case ti::ROS_TYPE_BOOLEAN:
            return as<bool>(p);
        case ti::ROS_TYPE_INT16:
            return as<std::int16_t>(p);
        case ti::ROS_TYPE_UINT16:
            return as<std::uint16_t>(p);
        case ti::ROS_TYPE_INT32:
            return as<std::int32_t>(p);
        case ti::ROS_TYPE_UINT32:
            return as<std::uint32_t>(p);
        case ti::ROS_TYPE_INT64:
            return as<std::int64_t>(p);
        case ti::ROS_TYPE_UINT64:
            return as<std::uint64_t>(p);
        default:
            return std::nullopt;
    }
}

} // namespace

MessageReader::MessageReader(const std::string& type)
{
    library_ = rclcpp::get_typesupport_library(type, "rosidl_typesupport_introspection_cpp");
    introspection_ =
      rclcpp::get_message_typesupport_handle(type, "rosidl_typesupport_introspection_cpp", *library_);
    members_ = static_cast<const ti::MessageMembers*>(introspection_->data);
    const std::size_t words = (members_->size_of_ + sizeof(std::max_align_t) - 1) / sizeof(std::max_align_t);
    message_ = std::make_unique<std::max_align_t[]>(words);
    members_->init_function(message_.get(), rosidl_runtime_cpp::MessageInitialization::ALL);
}

MessageReader::~MessageReader()
{
    if (message_) {
        members_->fini_function(message_.get());
    }
}

bool MessageReader::hasField(const std::string& name) const
{
    return findMember(members_, name) != nullptr;
}

MessageReader::Path MessageReader::compile(const std::string& path) const
{
    Path out;
    const ti::MessageMembers* members = members_;
    std::size_t at = 0;
    while (at <= path.size()) {
        const std::size_t dot = path.find('.', at);
        std::string part = path.substr(at, dot == std::string::npos ? std::string::npos : dot - at);
        std::optional<std::size_t> index;
        if (const auto open = part.find('['); open != std::string::npos) {
            const auto close = part.find(']', open);
            if (close == std::string::npos) {
                throw std::invalid_argument("'" + path + "': unclosed [");
            }
            index = std::stoul(part.substr(open + 1, close - open - 1));
            part = part.substr(0, open);
        }
        if (!members) {
            throw std::invalid_argument("'" + path + "': '" + part + "' after a primitive field");
        }
        const ti::MessageMember* m = findMember(members, part);
        if (!m) {
            throw std::invalid_argument("'" + path + "': no field '" + part + "' in " + members->message_name_);
        }
        if (m->is_array_ != index.has_value()) {
            throw std::invalid_argument("'" + path + "': '" + part + (m->is_array_ ? "' needs an [index]" : "' is not an array"));
        }
        if (index && m->array_size_ && !m->is_upper_bound_ && *index >= m->array_size_) {
            throw std::invalid_argument("'" + path + "': index past " + std::to_string(m->array_size_));
        }
        out.steps.push_back({ m, index });
        members = m->type_id_ == ti::ROS_TYPE_MESSAGE ? static_cast<const ti::MessageMembers*>(m->members_->data) : nullptr;
        if (dot == std::string::npos) {
            break;
        }
        at = dot + 1;
    }
    if (out.steps.empty() || members) {
        throw std::invalid_argument("'" + path + "': not a numeric field");
    }
    if (out.steps.back().member->type_id_ == ti::ROS_TYPE_STRING || out.steps.back().member->type_id_ == ti::ROS_TYPE_WSTRING) {
        throw std::invalid_argument("'" + path + "': a string, not a number");
    }
    return out;
}

bool MessageReader::read(const rclcpp::SerializedMessage& serialized)
{
    try {
        rclcpp::SerializationBase(introspection_).deserialize_message(&serialized, message_.get());
        return true;
    } catch (const std::exception&) {
        return false;
    }
}

std::optional<double> MessageReader::value(const Path& path) const
{
    const void* p = message_.get();
    for (std::size_t i = 0; i < path.steps.size(); ++i) {
        const ti::MessageMember* m = path.steps[i].member;
        const auto& index = path.steps[i].index;
        p = static_cast<const std::uint8_t*>(p) + m->offset_;
        if (!index) {
            continue;
        }
        if (m->size_function && *index >= m->size_function(p)) {
            return std::nullopt;
        }
        if (i + 1 == path.steps.size()) {
            // A primitive element: copied out (std::vector<bool> has no element address).
            alignas(16) std::uint8_t element[16] = {};
            m->fetch_function(p, *index, element);
            return primitive(m->type_id_, element);
        }
        p = m->get_const_function(p, *index);
    }
    return primitive(path.steps.back().member->type_id_, p);
}

} // namespace toolkit_gui
