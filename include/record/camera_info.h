// Polls image_server GET /api/camera/status (default http://127.0.0.1:8824) in the background
// so the recorder can attach camera intrinsics, depth_scale, and device timestamps to metadata.
// Returns an empty string when the API is disabled or unreachable without blocking recording.

#pragma once

#include <memory>
#include <string>

namespace wbc::record {

class CameraInfoClient {
 public:
  CameraInfoClient(bool enabled, std::string host, int port);
  ~CameraInfoClient();
  CameraInfoClient(const CameraInfoClient&) = delete;
  CameraInfoClient& operator=(const CameraInfoClient&) = delete;

  // Starts the background polling thread (no-op when enabled is false).
  void start();
  void stop();

  // Returns the latest successful /api/camera/status JSON response, or empty if unavailable.
  std::string statusJson() const;

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace wbc::record
