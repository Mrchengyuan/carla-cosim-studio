// Talks to backend_server.py: newline-delimited JSON over TCP plus opt-in
// binary live-view frame packets (magic byte 0x42 'B' + 20-byte header).
// Requests are asynchronous: a writer thread sends them (the UI never waits on
// the socket, even when the backend stops reading); replies and pushed events
// are queued by a reader thread and dispatched on the UI thread in Poll(), so
// callbacks may touch UI state freely. Binary frames are coalesced per view
// and decoded (JPEG -> RGB24) on the reader thread so the UI thread does zero
// Base64/JSON/JPEG decoding.
#pragma once

#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <functional>
#include <map>
#include <mutex>
#include <string>
#include <thread>
#include <unordered_map>
#include <vector>

#include "json.hpp"
#include "platform.h"

using json = nlohmann::json;

class BackendClient {
 public:
  using Callback = std::function<void(bool ok, const json& result, const std::string& error)>;
  using EventHandler = std::function<void(const json& event)>;

  struct BinaryFrame {
    std::string view;
    int w = 0, h = 0;
    uint64_t frame = 0;
    std::vector<unsigned char> rgb;
  };

  ~BackendClient() { Disconnect(); }

  // Optional callback invoked from background threads whenever a message,
  // binary frame, or disconnect arrives (e.g. glfwPostEmptyEvent).
  void SetWakeCallback(std::function<void()> cb);

  bool Connect(const std::string& host, int port, std::string& err, int timeout_ms = 300);
  void Disconnect();
  bool Connected() const { return connected_; }

  // Queues a request; cb runs on the UI thread when the reply arrives.
  void Request(const std::string& cmd, json args = json::object(), Callback cb = nullptr);
  int PendingCount();

  // Call once per frame from the UI thread. Returns true if any message was handled.
  bool Poll(const EventHandler& on_event);
  // Drains latest coalesced binary frames (at most one per view id).
  bool PollFrames(std::vector<BinaryFrame>& out);

 private:
  void ReaderLoop(plat::Socket s);
  void WriterLoop(plat::Socket s);
  void FailPending(const std::string& why);
  void Wake();

  plat::Socket sock_ = plat::kInvalidSocket;
  std::atomic<bool> connected_{false};
  std::thread reader_;
  std::mutex mu_;
  std::deque<json> inbox_;
  std::unordered_map<std::string, BinaryFrame> frames_;
  std::map<int, Callback> pending_;
  int next_id_ = 1;
  std::thread writer_;
  std::mutex out_mu_;
  std::condition_variable out_cv_;
  std::deque<std::pair<int, std::string>> outbox_;  // (request id, line) not sent yet
  std::mutex wake_mu_;
  std::function<void()> wake_cb_;
};
