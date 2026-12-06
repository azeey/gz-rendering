/*
 * Copyright (C) 2026 Open Source Robotics Foundation
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 *
 */
// Minimal C-ABI embedded headless backend plugin used by UNIT_remote_inproc_TEST
// to verify EmbeddedBackendLoader (dlopen, 1 primary + N sensor workers,
// dual-homed inproc+zenoh, BufferKind::InProcHeap=6 sensor readback, and clean
// background thread stop/join lifecycle).

#include <atomic>
#include <cstdint>
#include <cstring>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "gz/rendering/PixelFormat.hh"
#include "gz/rendering/remote/EmbeddedBackendApi.h"
#include "gz/rendering/remote/RemoteProtocol.hh"
#include "gz/rendering/remote/RemoteTransport.hh"
#include "gz/rendering/remote/SensorBufferRing.hh"

using namespace gz::rendering::remote;

namespace
{
  std::string ExtractJsonString(const std::string &_json, const char *_key)
  {
    const std::string needle = std::string("\"") + _key + "\":\"";
    const size_t pos = _json.find(needle);
    if (pos == std::string::npos)
      return "";
    const size_t start = pos + needle.size();
    const size_t end = _json.find('"', start);
    if (end == std::string::npos)
      return "";
    return _json.substr(start, end - start);
  }

  uint32_t ExtractJsonUint(const std::string &_json, const char *_key)
  {
    const std::string needle = std::string("\"") + _key + "\":";
    const size_t pos = _json.find(needle);
    if (pos == std::string::npos)
      return 0;
    const size_t start = pos + needle.size();
    return static_cast<uint32_t>(std::strtoul(_json.c_str() + start, nullptr, 10));
  }

  bool ExtractJsonBool(const std::string &_json, const char *_key)
  {
    const std::string needle = std::string("\"") + _key + "\":true";
    return _json.find(needle) != std::string::npos;
  }

  struct MockEmbeddedInstance
  {
    std::string session;
    std::string endpoint;
    std::string quality;
    std::string tonemap_lut;
    bool has_gi_override = false;
    bool gi_override = false;
    bool is_sensor_worker = false;
    uint32_t worker_index = 0;
    const gz_inproc_api_t *inproc_api = nullptr;

    RemoteTransport transport;
    std::mutex poolMtx;
    std::unique_ptr<SensorBufferPoolWriter> inprocPool;
    std::atomic<uint64_t> nextClientId{10};
    std::atomic<bool> authoritativePresent{false};
    std::atomic<bool> running{true};
    std::thread bgThread;
  };

  void *MockStart(const char *_configJson, const gz_inproc_api_t *_inprocApi)
  {
    if (!_configJson || !_inprocApi)
      return nullptr;
    const std::string cfg(_configJson);
    auto inst = std::make_unique<MockEmbeddedInstance>();
    inst->session = ExtractJsonString(cfg, "session");
    if (inst->session.empty())
      inst->session = "default";
    inst->endpoint = ExtractJsonString(cfg, "endpoint");
    inst->quality = ExtractJsonString(cfg, "quality");
    inst->tonemap_lut = ExtractJsonString(cfg, "tonemap_lut");
    if (cfg.find("\"gi\":") != std::string::npos)
    {
      inst->has_gi_override = true;
      inst->gi_override = ExtractJsonBool(cfg, "gi");
    }
    inst->is_sensor_worker = ExtractJsonBool(cfg, "is_sensor_worker");
    inst->worker_index = ExtractJsonUint(cfg, "worker_index");
    inst->inproc_api = _inprocApi;

    if (!inst->transport.Open(inst->endpoint, /*_listenMode=*/true, 0u,
                              _inprocApi))
    {
      return nullptr;
    }

    auto *raw = inst.get();

    raw->transport.DeclareSubscriber(
        topics::SceneDeltaPub(raw->session),
        [](const uint8_t *, size_t, bool) {});

    raw->transport.DeclareSubscriber(
        topics::ClientDisconnectPub(raw->session),
        [](const uint8_t *, size_t, bool) {});

    raw->transport.DeclareDirectQueryable(
        topics::HandshakeQuery(raw->session),
        [raw](const uint8_t *_reqData, size_t _reqLen,
              const RemoteTransport::DirectReplySink &_reply)
        {
          HandshakeRequest req;
          if (!Decode(_reqData, _reqLen, req))
            return;
          HandshakeReply rep;
          rep.accepted = 1;
          rep.world_epoch = 1;
          rep.client_id = raw->nextClientId.fetch_add(1u);
          if (req.role == ClientRole::Authoritative)
            raw->authoritativePresent.store(true, std::memory_order_release);
          rep.authoritative_present =
              raw->authoritativePresent.load(std::memory_order_acquire) ? 1 : 0;
          rep.supported_transports = kTransportShm |
              (_reply.IsInProc() ? kTransportInProc : 0u);
          rep.backend_name = "mock-embedded-" + raw->quality +
              (raw->is_sensor_worker
                  ? ("-sw" + std::to_string(raw->worker_index))
                  : "-primary") +
              (raw->has_gi_override
                  ? (raw->gi_override ? "-gi1" : "-gi0")
                  : "") +
              (raw->tonemap_lut.empty() ? "" : ("-lut:" + raw->tonemap_lut));
          _reply.Send(Encode(rep));
        });

    raw->transport.DeclareDirectQueryable(
        topics::SensorBatchQuery(raw->session),
        [raw](const uint8_t *_reqData, size_t _reqLen,
              const RemoteTransport::DirectReplySink &_reply)
        {
          SensorBatchTrigger trig;
          if (!Decode(_reqData, _reqLen, trig))
            return;
          SensorBatchResult res;
          res.world_epoch = trig.world_epoch;
          res.batch_seq = trig.batch_seq;
          res.sim_time = trig.sim_time;

          for (const auto &item : trig.items)
          {
            SensorResultItem out;
            out.sensor_id = item.sensor_id;
            out.kind = SensorKind::Camera;
            out.width = item.width > 0 ? item.width : 16u;
            out.height = item.height > 0 ? item.height : 16u;
            out.output_mask = kSensorOutRgba;
            out.pixel_format =
                static_cast<uint32_t>(gz::rendering::PF_R8G8B8A8);
            const uint64_t byteLen =
                static_cast<uint64_t>(out.width) * out.height * 4u;
            const uint8_t tag = static_cast<uint8_t>(
                (raw->is_sensor_worker ? (100u + raw->worker_index * 17u) : 55u) &
                0xFFu);

            if (_reply.IsInProc())
            {
              std::lock_guard<std::mutex> lk(raw->poolMtx);
              if (!raw->inprocPool ||
                  raw->inprocPool->SlotSizeBytes() < byteLen)
              {
                raw->inprocPool = std::make_unique<SensorBufferPoolWriter>();
                raw->inprocPool->Create(
                    1u + raw->worker_index, byteLen, "", 1u,
                    BufferKind::InProcHeap, raw->inproc_api);
              }
              uint32_t slot = 0;
              uint8_t *dst = raw->inprocPool->BeginWrite(slot);
              if (dst)
              {
                std::memset(dst, tag, static_cast<size_t>(byteLen));
                const uint64_t seq = raw->inprocPool->EndWrite(slot);
                out.rgb_buf = raw->inprocPool->MakeDescriptor(
                    slot, seq, 0u, byteLen, out.width, out.height,
                    out.width * 4u, out.pixel_format);
              }
            }
            else
            {
              out.rgb_data.assign(static_cast<size_t>(byteLen), tag);
            }
            res.results.push_back(std::move(out));
          }
          _reply.SendSensorBatchResult(res);
        });

    raw->bgThread = std::thread([raw]()
    {
      while (raw->running.load(std::memory_order_acquire))
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    });

    return inst.release();
  }

  void MockStop(void *_handle)
  {
    if (!_handle)
      return;
    std::unique_ptr<MockEmbeddedInstance> inst(
        static_cast<MockEmbeddedInstance *>(_handle));
    inst->running.store(false, std::memory_order_release);
    if (inst->bgThread.joinable())
      inst->bgThread.join();
    inst->transport.Close();
    {
      std::lock_guard<std::mutex> lk(inst->poolMtx);
      inst->inprocPool.reset();
    }
  }
}  // namespace

extern "C"
#if defined(_WIN32)
__declspec(dllexport)
#else
__attribute__((visibility("default")))
#endif
const gz_embedded_renderer_v1_t *gz_embedded_renderer_get_api(void)
{
  static const gz_embedded_renderer_v1_t kApi = {
    GZ_EMBEDDED_RENDERER_ABI_VERSION,
    sizeof(gz_embedded_renderer_v1_t),
    "mock",
    &MockStart,
    &MockStop,
  };
  return &kApi;
}
