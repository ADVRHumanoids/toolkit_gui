#pragma once

// Numeric fields of any ROS message type, by path ("twist.twist.linear.x", "covariance[35]",
// "stance[2]"), read from serialized messages through the introspection type support: plots of any
// topic without depending on its message package.

#include <rclcpp/serialized_message.hpp>
#include <rosidl_typesupport_introspection_cpp/message_introspection.hpp>

#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace rcpputils {
class SharedLibrary;
}

namespace toolkit_gui {

class MessageReader
{
  public:
    // type: "pkg/msg/Type". Throws std::runtime_error if its type support is not installed.
    explicit MessageReader(const std::string& type);
    ~MessageReader();
    MessageReader(const MessageReader&) = delete;
    MessageReader& operator=(const MessageReader&) = delete;

    // A field path into the message; throws std::invalid_argument naming what is wrong.
    struct Path
    {
        struct Step
        {
            const rosidl_typesupport_introspection_cpp::MessageMember* member;
            std::optional<std::size_t> index;
        };
        std::vector<Step> steps;
    };
    Path compile(const std::string& path) const;
    bool hasField(const std::string& name) const;

    // Deserializes into the reader's message; false if it does not deserialize.
    bool read(const rclcpp::SerializedMessage& serialized);
    // The field's value in the last message read; none past the end of a sequence.
    std::optional<double> value(const Path& path) const;

  private:
    std::shared_ptr<rcpputils::SharedLibrary> library_;
    const rosidl_message_type_support_t* introspection_ = nullptr;
    const rosidl_typesupport_introspection_cpp::MessageMembers* members_ = nullptr;
    std::unique_ptr<std::max_align_t[]> message_;
};

} // namespace toolkit_gui
