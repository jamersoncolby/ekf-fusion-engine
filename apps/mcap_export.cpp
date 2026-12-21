#include "mcap_export.hpp"

// Exactly one .cpp in the program defines MCAP_IMPLEMENTATION (mcap is header-only).
#define MCAP_IMPLEMENTATION
#include <mcap/writer.hpp>

#include <cstddef>
#include <iomanip>
#include <iostream>
#include <map>
#include <sstream>

namespace ekf_cli {
namespace {

// JSON Schema for foxglove.PoseInFrame (subset of the fields Foxglove reads).
constexpr const char* kPoseInFrameSchemaName = "foxglove.PoseInFrame";
constexpr const char* kPoseInFrameSchema = R"({
  "title": "foxglove.PoseInFrame",
  "type": "object",
  "properties": {
    "timestamp": {
      "type": "object",
      "properties": {
        "sec": {"type": "integer", "minimum": 0},
        "nsec": {"type": "integer", "minimum": 0, "maximum": 999999999}
      }
    },
    "frame_id": {"type": "string"},
    "pose": {
      "type": "object",
      "properties": {
        "position": {
          "type": "object",
          "properties": {"x": {"type": "number"}, "y": {"type": "number"}, "z": {"type": "number"}}
        },
        "orientation": {
          "type": "object",
          "properties": {
            "x": {"type": "number"}, "y": {"type": "number"},
            "z": {"type": "number"}, "w": {"type": "number"}
          }
        }
      }
    }
  }
})";

std::string PoseInFrameJson(int64_t t_ns, const Eigen::Vector3d& p_world,
                            const Eigen::Quaterniond& q_world_body) {
  const int64_t sec = t_ns / 1000000000;
  const int64_t nsec = t_ns % 1000000000;
  std::ostringstream json;
  json << std::setprecision(9) << R"({"timestamp":{"sec":)" << sec << R"(,"nsec":)" << nsec
       << R"(},"frame_id":"world","pose":{"position":{"x":)" << p_world.x() << R"(,"y":)"
       << p_world.y() << R"(,"z":)" << p_world.z() << R"(},"orientation":{"x":)"
       << q_world_body.x() << R"(,"y":)" << q_world_body.y() << R"(,"z":)" << q_world_body.z()
       << R"(,"w":)" << q_world_body.w() << "}}}";
  return json.str();
}

}  // namespace

struct McapTrajectoryWriter::Impl {
  mcap::McapWriter writer;
  mcap::SchemaId pose_schema_id{0};
  std::map<std::string, mcap::ChannelId> channel_ids;
  uint32_t sequence{0};
  bool is_open{false};
};

McapTrajectoryWriter::McapTrajectoryWriter() : impl_(std::make_unique<Impl>()) {}

McapTrajectoryWriter::~McapTrajectoryWriter() { Close(); }

bool McapTrajectoryWriter::Open(const std::string& path) {
  mcap::McapWriterOptions options("");
  options.compression = mcap::Compression::None;  // built without zstd/lz4
  const mcap::Status status = impl_->writer.open(path, options);
  if (!status.ok()) {
    std::cerr << "[ERROR] Could not open " << path << " for MCAP writing: " << status.message
              << "\n";
    return false;
  }

  mcap::Schema schema(kPoseInFrameSchemaName, "jsonschema", kPoseInFrameSchema);
  impl_->writer.addSchema(schema);
  impl_->pose_schema_id = schema.id;
  impl_->is_open = true;
  return true;
}

void McapTrajectoryWriter::WritePose(const std::string& topic, int64_t t_ns,
                                     const Eigen::Vector3d& p_world,
                                     const Eigen::Quaterniond& q_world_body) {
  if (!impl_->is_open) {
    return;
  }

  auto it = impl_->channel_ids.find(topic);
  if (it == impl_->channel_ids.end()) {
    mcap::Channel channel(topic, "json", impl_->pose_schema_id);
    impl_->writer.addChannel(channel);
    it = impl_->channel_ids.emplace(topic, channel.id).first;
  }

  const std::string payload = PoseInFrameJson(t_ns, p_world, q_world_body);
  mcap::Message message;
  message.channelId = it->second;
  message.sequence = impl_->sequence++;
  message.logTime = static_cast<mcap::Timestamp>(t_ns);
  message.publishTime = message.logTime;
  message.data = reinterpret_cast<const std::byte*>(payload.data());
  message.dataSize = payload.size();

  const mcap::Status status = impl_->writer.write(message);
  if (!status.ok()) {
    std::cerr << "[WARN] MCAP write failed on " << topic << ": " << status.message << "\n";
  }
}

void McapTrajectoryWriter::Close() {
  if (impl_ && impl_->is_open) {
    impl_->writer.close();
    impl_->is_open = false;
  }
}

}  // namespace ekf_cli
