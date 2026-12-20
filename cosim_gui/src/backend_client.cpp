#include "backend_client.h"

#include <algorithm>
#include <cstring>

#include "jpeg_decode.h"

namespace {

constexpr unsigned char kBinaryFrameMagic = 0x42;  // 'B', never collides with JSON '{' (0x7B)
constexpr size_t kBinaryHeaderLen = 20;            // <BBHHHQI

uint16_t RdU16LE(const unsigned char* p) {
  return static_cast<uint16_t>(p[0]) | (static_cast<uint16_t>(p[1]) << 8);
}

uint32_t RdU32LE(const unsigned char* p) {
  return static_cast<uint32_t>(p[0]) | (static_cast<uint32_t>(p[1]) << 8) |
         (static_cast<uint32_t>(p[2]) << 16) | (static_cast<uint32_t>(p[3]) << 24);
}

uint64_t RdU64LE(const unsigned char* p) {
  return static_cast<uint64_t>(RdU32LE(p)) | (static_cast<uint64_t>(RdU32LE(p + 4)) << 32);
}

}  // namespace

void BackendClient::SetWakeCallback(std::function<void()> cb) {
  std::lock_guard<std::mutex> lock(wake_mu_);
  wake_cb_ = std::move(cb);
}

void BackendClient::Wake() {
  std::function<void()> cb;
  {
    std::lock_guard<std::mutex> lock(wake_mu_);
    cb = wake_cb_;
  }
  if (cb) cb();
}

bool BackendClient::Connect(const std::string& host, int port, std::string& err, int timeout_ms) {
  Disconnect();
  sock_ = plat::TcpConnect(host, port, err, timeout_ms);
  if (sock_ == plat::kInvalidSocket) return false;
  connected_ = true;
  reader_ = std::thread(&BackendClient::ReaderLoop, this, sock_);  // its own copy: Disconnect() resets sock_
  writer_ = std::thread(&BackendClient::WriterLoop, this, sock_);
  return true;
}

void BackendClient::Disconnect() {
  connected_ = false;
  out_cv_.notify_all();
  if (sock_ != plat::kInvalidSocket) {
    plat::CloseSocket(sock_);  // also ends a send that is blocked
    sock_ = plat::kInvalidSocket;
  }
  if (reader_.joinable()) reader_.join();
  if (writer_.joinable()) writer_.join();
  {
    std::lock_guard<std::mutex> lock(out_mu_);
    outbox_.clear();  // their requests get the error reply below
  }
  {
    // Events and live frames the old connection left unread must not reach the
    // next one (telemetry of a dead run, a stale ego or state).
    std::lock_guard<std::mutex> lock(mu_);
    std::deque<json> keep;
    for (auto& m : inbox_)
      if (m.is_object() && m.contains("id")) keep.push_back(std::move(m));
    inbox_.swap(keep);
    frames_.clear();
  }
  FailPending("与后端的连接已断开");
}

void BackendClient::FailPending(const std::string& why) {
  // Every outstanding request gets an error reply, so the UI never waits forever.
  std::lock_guard<std::mutex> lock(mu_);
  for (auto& kv : pending_) inbox_.push_back({{"id", kv.first}, {"ok", false}, {"error", why}});
}

void BackendClient::Request(const std::string& cmd, json args, Callback cb) {
  int id;
  {
    std::lock_guard<std::mutex> lock(mu_);
    id = next_id_++;
    pending_[id] = std::move(cb);
  }
  if (!connected_) {
    std::lock_guard<std::mutex> lock(mu_);
    inbox_.push_back({{"id", id}, {"ok", false}, {"error", "未连接后端"}});
    return;
  }
  json req = {{"id", id}, {"cmd", cmd}, {"args", std::move(args)}};
  // Invalid UTF-8 (e.g. a non-ASCII path from the Windows ANSI code page) is
  // replaced instead of throwing.
  std::string line = req.dump(-1, ' ', false, json::error_handler_t::replace) + "\n";
  {
    std::lock_guard<std::mutex> lock(out_mu_);
    // A backend that stopped reading: do not pile up requests without end.
    if (outbox_.size() < 500) {
      outbox_.emplace_back(id, std::move(line));
      out_cv_.notify_one();
      return;
    }
  }
  std::lock_guard<std::mutex> lock(mu_);
  inbox_.push_back({{"id", id}, {"ok", false}, {"error", "后端没有响应，请求未发送"}});
}

void BackendClient::WriterLoop(plat::Socket sock) {
  while (true) {
    std::pair<int, std::string> item;
    {
      std::unique_lock<std::mutex> lock(out_mu_);
      out_cv_.wait(lock, [this] { return !outbox_.empty() || !connected_; });
      if (!connected_) return;
      item = std::move(outbox_.front());
      outbox_.pop_front();
    }
    if (!plat::SendAll(sock, item.second)) {
      if (connected_.exchange(false)) {
        FailPending("发送失败，后端已断开");
        {
          std::lock_guard<std::mutex> lock(mu_);
          inbox_.push_back({{"event", "disconnected"}});
        }
        Wake();
      }
      return;
    }
  }
}

int BackendClient::PendingCount() {
  std::lock_guard<std::mutex> lock(mu_);
  return static_cast<int>(pending_.size());
}

void BackendClient::ReaderLoop(plat::Socket sock) {
  std::string buf;
  buf.reserve(256 * 1024);
  size_t off = 0;       // read cursor into buf
  size_t searched = 0;  // bytes of buf already known to hold no newline (for JSON line)
  int bad_lines = 0;
  char chunk[65536];

  struct RawBin {
    bool is_jpeg = false;
    int w = 0, h = 0;
    uint64_t frame = 0;
    size_t pay_off = 0, pay_len = 0;
  };
  std::unordered_map<std::string, RawBin> pending_bin;

  while (connected_) {
    int n = plat::Recv(sock, chunk, sizeof(chunk));
    if (n <= 0) break;
    buf.append(chunk, static_cast<size_t>(n));
    bool woke = false;
    pending_bin.clear();

    while (off < buf.size()) {
      const unsigned char b0 = static_cast<unsigned char>(buf[off]);
      if (b0 == kBinaryFrameMagic) {
        if (buf.size() - off < kBinaryHeaderLen) break;
        const auto* hdr = reinterpret_cast<const unsigned char*>(buf.data() + off);
        const unsigned char flags = hdr[1];
        const uint16_t vid_len = RdU16LE(hdr + 2);
        const uint16_t w = RdU16LE(hdr + 4);
        const uint16_t h = RdU16LE(hdr + 6);
        const uint64_t fno = RdU64LE(hdr + 8);
        const uint32_t plen = RdU32LE(hdr + 16);
        if (vid_len == 0 || vid_len > 128 || plen > 64u * 1024u * 1024u) {
          // Malformed header: resync on next newline.
          const size_t nl = buf.find('\n', off + 1);
          if (nl == std::string::npos) {
            off = buf.size();
            searched = off;
            break;
          }
          off = nl + 1;
          searched = off;
          continue;
        }
        const size_t total = kBinaryHeaderLen + static_cast<size_t>(vid_len) + static_cast<size_t>(plen);
        if (buf.size() - off < total) break;
        std::string vid(buf.data() + off + kBinaryHeaderLen, vid_len);
        // Coalesce duplicate frames for the same view in this recv batch BEFORE JPEG decode.
        pending_bin[std::move(vid)] = RawBin{(flags & 1u) != 0, static_cast<int>(w), static_cast<int>(h), fno,
                                             off + kBinaryHeaderLen + vid_len, static_cast<size_t>(plen)};
        off += total;
        searched = off;
        continue;
      }

      if (b0 == '\n' || b0 == '\r') {
        ++off;
        if (searched < off) searched = off;
        continue;
      }

      const size_t pos = buf.find('\n', std::max(off, searched));
      if (pos == std::string::npos) {
        searched = buf.size();
        break;
      }
      const char* line_beg = buf.data() + off;
      const char* line_end = buf.data() + pos;
      if (line_end > line_beg && line_end[-1] == '\r') --line_end;
      const size_t line_len = static_cast<size_t>(line_end - line_beg);
      off = pos + 1;
      searched = off;
      if (line_len == 0) continue;
      json msg = json::parse(line_beg, line_end, nullptr, false);
      {
        std::lock_guard<std::mutex> lock(mu_);
        if (msg.is_discarded()) {
          // Should not happen (the backend sends strict JSON); say so rather than
          // silently losing a reply the UI may be waiting for.
          if (bad_lines++ < 5)
            inbox_.push_back({{"event", "log"}, {"level", "error"},
                              {"msg", "收到后端无法解析的消息（" + std::to_string(line_len) + " 字节），已忽略"}});
          continue;
        }
        inbox_.push_back(std::move(msg));
      }
      woke = true;
    }

    // Decode only the newest binary frame per view on this background thread.
    for (auto& kv : pending_bin) {
      const RawBin& rb = kv.second;
      const auto* pay = reinterpret_cast<const unsigned char*>(buf.data() + rb.pay_off);
      BinaryFrame bf;
      bf.view = kv.first;
      bf.frame = rb.frame;
      bool ok = false;
      if (rb.is_jpeg) {
        ok = DecodeJpeg(pay, rb.pay_len, bf.rgb, bf.w, bf.h);
      } else {
        const size_t need = static_cast<size_t>(rb.w) * static_cast<size_t>(rb.h) * 3u;
        if (rb.w > 0 && rb.h > 0 && rb.pay_len >= need) {
          bf.w = rb.w;
          bf.h = rb.h;
          bf.rgb.assign(pay, pay + need);
          ok = true;
        }
      }
      if (ok) {
        std::lock_guard<std::mutex> lock(mu_);
        frames_[kv.first] = std::move(bf);
        woke = true;
      }
    }

    if (off == buf.size()) {
      buf.clear();
      off = searched = 0;
    } else if (off >= 65536) {
      buf.erase(0, off);
      searched = searched >= off ? searched - off : 0;
      off = 0;
    }
    if (woke) Wake();
  }
  if (connected_.exchange(false)) {  // (not both this and the writer)
    out_cv_.notify_all();
    FailPending("与后端的连接已断开");
    {
      std::lock_guard<std::mutex> lock(mu_);
      inbox_.push_back({{"event", "disconnected"}});
    }
    Wake();
  }
}

bool BackendClient::Poll(const EventHandler& on_event) {
  std::deque<json> msgs;
  {
    std::lock_guard<std::mutex> lock(mu_);
    msgs.swap(inbox_);
  }
  if (msgs.empty()) return false;
  // Frames of the same view that piled up since the last poll: only the newest
  // is worth decoding and uploading.
  std::unordered_map<std::string, size_t> last_frame;
  for (size_t i = 0; i < msgs.size(); ++i)
    if (msgs[i].is_object() && msgs[i].value("event", std::string()) == "frame")
      last_frame[msgs[i].value("view", std::string("p0"))] = i;
  for (size_t i = 0; i < msgs.size(); ++i) {
    json& msg = msgs[i];
    if (msg.is_object() && msg.value("event", std::string()) == "frame" &&
        last_frame[msg.value("view", std::string("p0"))] != i)
      continue;
    if (msg.contains("id")) {
      Callback cb;
      {
        std::lock_guard<std::mutex> lock(mu_);
        if (!msg["id"].is_number_integer()) continue;
        auto it = pending_.find(msg["id"].get<int>());
        if (it == pending_.end()) continue;
        cb = std::move(it->second);
        pending_.erase(it);
      }
      // A reply or event the UI cannot digest (e.g. an unexpected type) must
      // not take the whole GUI down: report it and go on.
      try {
        if (cb) {
          bool ok = msg.value("ok", false);
          cb(ok, ok ? msg.value("result", json()) : json(), msg.value("error", std::string()));
        }
      } catch (const std::exception& e) {
        if (on_event) on_event({{"event", "log"}, {"level", "error"}, {"msg", std::string("处理后端回复出错：") + e.what()}});
      }
    } else if (on_event) {
      try {
        on_event(msg);
      } catch (const std::exception& e) {
        on_event({{"event", "log"}, {"level", "error"}, {"msg", std::string("处理后端消息出错：") + e.what()}});
      }
    }
  }
  return true;
}

bool BackendClient::PollFrames(std::vector<BinaryFrame>& out) {
  out.clear();
  std::unordered_map<std::string, BinaryFrame> latest;
  {
    std::lock_guard<std::mutex> lock(mu_);
    if (frames_.empty()) return false;
    latest.swap(frames_);
  }
  out.reserve(latest.size());
  for (auto& kv : latest) out.push_back(std::move(kv.second));
  return !out.empty();
}
