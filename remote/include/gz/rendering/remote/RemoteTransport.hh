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
#ifndef GZ_RENDERING_REMOTE_REMOTETRANSPORT_HH_
#define GZ_RENDERING_REMOTE_REMOTETRANSPORT_HH_

#ifndef __EMSCRIPTEN__
  #ifndef Z_FEATURE_SHARED_MEMORY
    #define Z_FEATURE_SHARED_MEMORY
  #endif
  #ifndef Z_FEATURE_UNSTABLE_API
    #define Z_FEATURE_UNSTABLE_API
  #endif
  #include <zenoh.h>
#endif

#include <atomic>
#include <chrono>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <functional>
#include <iostream>
#include <memory>
#include <mutex>
#include <string>
#include <unordered_map>
#include <vector>

#include "gz/rendering/config.hh"
#include "gz/rendering/remote/RemoteProtocol.hh"
#include "gz/rendering/remote/SabControlRing.hh"

namespace gz
{
  namespace rendering
  {
    inline namespace GZ_RENDERING_VERSION_NAMESPACE {
    namespace remote
    {
      inline std::string DefaultSessionName()
      {
        if (const char *env = std::getenv("GZ_RENDERING_REMOTE_SESSION"))
        {
          if (env[0] != '\0')
            return std::string(env);
        }
        if (const char *env = std::getenv("GZ_EXT_RENDER_SESSION"))
        {
          if (env[0] != '\0')
            return std::string(env);
        }
        return "default";
      }

      inline std::string DefaultEndpoint()
      {
        if (const char *env = std::getenv("GZ_RENDERING_REMOTE_ENDPOINT"))
        {
          if (env[0] != '\0')
            return std::string(env);
        }
        if (const char *env = std::getenv("GZ_EXT_RENDER_ENDPOINT"))
        {
          if (env[0] != '\0')
            return std::string(env);
        }
#ifdef __EMSCRIPTEN__
        return "sab://control";
#else
        return "tcp/127.0.0.1:17447";
#endif
      }

      /// \brief RAII transport for Wire Protocol v2.
      /// Uses Zenoh-C 1.x (pub/sub, POSIX SHM, Queryable RPCs) on native builds
      /// and standalone JS SharedArrayBuffer `sab_control` dual SPSC rings
      /// (`globalThis.__gzSabControl`) with Atomics.wait/notify under Emscripten.
      class RemoteTransport
      {
        public: using SampleCallback =
            std::function<void(const uint8_t *_data, size_t _len, bool _isShm)>;

        public: using ReplyViewCallback =
            std::function<bool(const uint8_t *_data, size_t _len, bool _isShm)>;

        public: using FillBufferFn =
            std::function<bool(uint8_t *_dst, size_t _len)>;

        public: using QueryCallback =
            std::function<bool(const uint8_t *_reqData, size_t _reqLen,
                               std::vector<uint8_t> &_replyOut)>;

        public: using ReplySender =
            std::function<void(const std::vector<uint8_t> &_reply)>;

        public: using MultiReplyQueryCallback =
            std::function<void(const uint8_t *_reqData, size_t _reqLen,
                               const ReplySender &_sendReply)>;

#ifdef __EMSCRIPTEN__
        public: class DirectReplySink
        {
          public: bool Send(const uint8_t *, size_t) const { return false; }
          public: bool Send(const std::vector<uint8_t> &) const { return false; }
          public: bool SendDirect(size_t, const FillBufferFn &) const
          {
            return false;
          }
          public: bool SendSensorBatchResult(const SensorBatchResult &) const
          {
            return false;
          }
        };

        public: using DirectQueryCallback =
            std::function<void(const uint8_t *_reqData, size_t _reqLen,
                               const DirectReplySink &_reply)>;

        public: RemoteTransport() = default;
        public: ~RemoteTransport() { this->Close(); }

        public: RemoteTransport(const RemoteTransport &) = delete;
        public: RemoteTransport &operator=(const RemoteTransport &) = delete;

        /// \brief Attach to `globalThis.__gzSabControl` (with
        /// `Module.__gzSabControl` fallback) for serverless Worker <-> Bevy
        /// WebGPU communication over SharedArrayBuffer.
        public: bool Open(
            const std::string &_endpoint,
            bool /*_listenMode*/,
            size_t /*_shmPoolBytes*/ = 64u * 1024u * 1024u)
        {
          this->Close();
          if (!sab::EmSabControlInit())
          {
            std::cerr << "[gz-rendering-remote] SharedArrayBuffer sab_control "
                      << "not attached on globalThis.__gzSabControl."
                      << std::endl;
            return false;
          }
          this->endpoint_ = _endpoint.empty() ? "sab://control" : _endpoint;
          this->hasShm_ = true;
          this->open_.store(true, std::memory_order_release);
          return true;
        }

        public: void Close()
        {
          if (!this->open_.exchange(false, std::memory_order_acq_rel))
            return;
          {
            std::lock_guard<std::mutex> lk(this->pubMtx_);
            for (auto &pub : this->pubs_)
            {
              std::lock_guard<std::mutex> plk(pub->mtx_);
              pub->closed_ = true;
              pub->owner_ = nullptr;
            }
            this->pubs_.clear();
          }
          {
            std::lock_guard<std::mutex> lk(this->subMtx_);
            this->subs_.clear();
          }
          {
            std::lock_guard<std::mutex> lk(this->rpcMtx_);
            this->pendingReplies_.clear();
          }
          this->hasShm_ = false;
        }

        public: bool IsOpen() const
        {
          return this->open_.load(std::memory_order_acquire);
        }
        public: bool HasShm() const { return this->hasShm_; }
        public: const std::string &Endpoint() const { return this->endpoint_; }

        public: class Publisher
        {
          public: bool Publish(
              const uint8_t *_data, size_t _len, bool /*_preferShm*/ = true)
          {
            std::lock_guard<std::mutex> lk(this->mtx_);
            if (this->closed_ || !this->owner_ ||
                !this->owner_->open_.load(std::memory_order_acquire))
            {
              return false;
            }
            const int32_t timeoutMs = this->blockOnCongestion_ ? 5000 : 0;
            return sab::EmSabPushSimToRen(
                this->msgType_, sab::WsRpcKind::None, 0u,
                _data, static_cast<uint32_t>(_len), timeoutMs);
          }

          public: bool Publish(
              const std::vector<uint8_t> &_buf, bool _preferShm = true)
          {
            return this->Publish(_buf.data(), _buf.size(), _preferShm);
          }

          private: friend class RemoteTransport;
          private: std::mutex mtx_;
          private: bool closed_ = false;
          private: bool blockOnCongestion_ = true;
          private: sab::WsMsgType msgType_ = sab::WsMsgType::SceneDelta;
          private: RemoteTransport *owner_ = nullptr;
        };

        public: std::shared_ptr<Publisher> DeclarePublisher(
            const std::string &_keyExpr,
            bool _blockOnCongestion = true)
        {
          if (!this->IsOpen())
            return nullptr;
          auto pub = std::make_shared<Publisher>();
          pub->owner_ = this;
          pub->blockOnCongestion_ = _blockOnCongestion;
          pub->msgType_ = sab::KeyExprToWsMsgType(_keyExpr);
          std::lock_guard<std::mutex> lk(this->pubMtx_);
          this->pubs_.push_back(pub);
          return pub;
        }

        public: bool DeclareSubscriber(
            const std::string &_keyExpr, SampleCallback _cb)
        {
          return this->DeclareSubscriberWithId(_keyExpr, std::move(_cb)) != 0u;
        }

        public: uint64_t DeclareSubscriberWithId(
            const std::string &_keyExpr, SampleCallback _cb)
        {
          if (!this->IsOpen())
            return 0u;
          const uint64_t id =
              this->nextSubId_.fetch_add(1u, std::memory_order_relaxed);
          std::lock_guard<std::mutex> lk(this->subMtx_);
          this->subs_[id] = {_keyExpr, std::move(_cb)};
          return id;
        }

        public: void UndeclareSubscriber(uint64_t _id)
        {
          if (_id == 0u)
            return;
          std::lock_guard<std::mutex> lk(this->subMtx_);
          this->subs_.erase(_id);
        }

        public: bool DeclareQueryable(const std::string &, QueryCallback)
        {
          return false;
        }

        public: bool DeclareMultiReplyQueryable(
            const std::string &, MultiReplyQueryCallback)
        {
          return false;
        }

        public: bool DeclareDirectQueryable(
            const std::string &, DirectQueryCallback)
        {
          return false;
        }

        /// \brief Synchronous SAB RPC request/reply via `sab_control`
        /// sim_to_ren -> Atomics.wait on ren_to_sim.notify_seq.
        public: bool QueryDirect(
            const std::string &_keyExpr,
            const uint8_t *_reqData,
            size_t _reqLen,
            const ReplyViewCallback &_onReply,
            uint64_t _timeoutMs = 10000)
        {
          if (!this->IsOpen() || !_onReply)
            return false;

          const sab::WsRpcKind rpcKind = sab::KeyExprToWsRpcKind(_keyExpr);
          if (rpcKind == sab::WsRpcKind::None)
            return false;

          uint32_t reqId =
              this->nextReqId_.fetch_add(1u, std::memory_order_relaxed);
          if (reqId == 0u)
            reqId = this->nextReqId_.fetch_add(1u, std::memory_order_relaxed);

          const int32_t clampedTimeout = (_timeoutMs > 0x7FFFFFFFull)
              ? 0x7FFFFFFF
              : static_cast<int32_t>(_timeoutMs);

          const auto deadline = std::chrono::steady_clock::now() +
              std::chrono::milliseconds(_timeoutMs);

          if (!sab::EmSabPushSimToRen(
                  sab::WsMsgType::RpcRequest, rpcKind, reqId,
                  _reqData, static_cast<uint32_t>(_reqLen), clampedTimeout))
          {
            return false;
          }

          std::lock_guard<std::mutex> lk(this->rpcMtx_);
          bool anyOk = false;
          bool done = false;

          auto handleReplyPayload = [&](const uint8_t *_data, size_t _len)
          {
            if (_onReply(_data, _len, false))
              anyOk = true;
            if (rpcKind != sab::WsRpcKind::Snapshot)
            {
              done = true;
              return;
            }
            // SnapshotChunk wire layout: 16B MsgHeader + u64 world_epoch +
            // u32 chunk_index + u32 total_chunks.
            if (_len >= kMsgHeaderBytes + 16u)
            {
              const uint32_t chunkIdx =
                  sab::ReadU32LE(_data + kMsgHeaderBytes + 8u);
              const uint32_t totalChunks =
                  sab::ReadU32LE(_data + kMsgHeaderBytes + 12u);
              if (totalChunks == 0u || chunkIdx + 1u >= totalChunks)
                done = true;
            }
            else
            {
              done = true;
            }
          };

          // Drain any already-buffered replies for reqId first.
          auto pit = this->pendingReplies_.find(reqId);
          if (pit != this->pendingReplies_.end())
          {
            auto chunks = std::move(pit->second);
            this->pendingReplies_.erase(pit);
            for (const auto &buf : chunks)
            {
              handleReplyPayload(buf.data(), buf.size());
              if (done)
                break;
            }
          }

          if (this->replyScratch_.size() < 65536u)
            this->replyScratch_.resize(65536u);

          while (!done && this->IsOpen())
          {
            const auto now = std::chrono::steady_clock::now();
            if (now >= deadline)
              break;
            const auto remMs64 = std::chrono::duration_cast<
                std::chrono::milliseconds>(deadline - now).count();
            const int32_t remMs = (remMs64 <= 0)
                ? 1
                : (remMs64 > 0x7FFFFFFF ? 0x7FFFFFFF
                                        : static_cast<int32_t>(remMs64));

            uint32_t mtRk = 0u;
            uint32_t gotReqId = 0u;
            uint32_t payloadLen = 0u;
            int rc = sab::EmSabWaitPopRenToSim(
                &mtRk, &gotReqId,
                this->replyScratch_.data(),
                static_cast<uint32_t>(this->replyScratch_.size()),
                &payloadLen, remMs);
            if (rc == -2)
            {
              this->replyScratch_.resize(payloadLen);
              rc = sab::EmSabWaitPopRenToSim(
                  &mtRk, &gotReqId,
                  this->replyScratch_.data(),
                  static_cast<uint32_t>(this->replyScratch_.size()),
                  &payloadLen, 0);
            }
            if (rc <= 0)
              break;

            const auto msgType = static_cast<sab::WsMsgType>(mtRk & 0xFFu);
            if (msgType == sab::WsMsgType::RpcReply)
            {
              if (gotReqId == reqId)
              {
                handleReplyPayload(this->replyScratch_.data(), payloadLen);
              }
              else if (static_cast<int32_t>(gotReqId - reqId) > 0 &&
                       this->pendingReplies_.size() < 64u)
              {
                std::vector<uint8_t> saved(
                    this->replyScratch_.data(),
                    this->replyScratch_.data() + payloadLen);
                this->pendingReplies_[gotReqId].push_back(std::move(saved));
              }
            }
          }

          return anyOk;
        }
#else  // !__EMSCRIPTEN__
        /// \brief Zero-copy reply sink passed to DirectQueryCallback.
        /// Allows server queryables to serialize directly into a Zenoh SHM
        /// buffer without allocating an intermediate heap vector.
        public: class DirectReplySink
        {
          public: bool Send(const uint8_t *_data, size_t _len) const
          {
            if (!this->owner_ || !this->query_ || !this->replyKey_)
              return false;
            z_owned_bytes_t repBytes;
            this->owner_->MakeBytes(
                _data, _len, _len >= 4096u, &repBytes);
            z_query_reply_options_t ropts;
            z_query_reply_options_default(&ropts);
            return z_query_reply(
                this->query_, this->replyKey_, z_move(repBytes), &ropts) == Z_OK;
          }

          public: bool Send(const std::vector<uint8_t> &_buf) const
          {
            return this->Send(_buf.data(), _buf.size());
          }

          /// \brief Allocate a Zenoh SHM buffer of _exactBytes (falling back
          /// to heap when SHM is unavailable or _exactBytes < 4096), invoke
          /// _fillFn(dst, _exactBytes) directly in-place, and send the reply.
          public: bool SendDirect(
              size_t _exactBytes, const FillBufferFn &_fillFn) const
          {
            if (!this->owner_ || !this->query_ || !this->replyKey_ || !_fillFn)
              return false;
            z_owned_bytes_t repBytes;
            if (!this->owner_->MakeBytesDirect(
                    _exactBytes, _fillFn, _exactBytes >= 4096u, &repBytes))
            {
              return false;
            }
            z_query_reply_options_t ropts;
            z_query_reply_options_default(&ropts);
            return z_query_reply(
                this->query_, this->replyKey_, z_move(repBytes), &ropts) == Z_OK;
          }

          /// \brief Zero-copy encode & reply for SensorBatchResult straight
          /// into Zenoh shared memory.
          public: bool SendSensorBatchResult(
              const SensorBatchResult &_res) const
          {
            const size_t sz = EncodedSize(_res);
            return this->SendDirect(
                sz,
                [&_res](uint8_t *_dst, size_t _cap) -> bool
                {
                  return EncodeInto(_res, _dst, _cap) == _cap;
                });
          }

          private: friend class RemoteTransport;
          private: DirectReplySink(
              RemoteTransport *_owner,
              z_loaned_query_t *_query,
              const z_loaned_keyexpr_t *_replyKey)
            : owner_(_owner), query_(_query), replyKey_(_replyKey)
          {}
          private: RemoteTransport *owner_ = nullptr;
          private: z_loaned_query_t *query_ = nullptr;
          private: const z_loaned_keyexpr_t *replyKey_ = nullptr;
        };

        public: using DirectQueryCallback =
            std::function<void(const uint8_t *_reqData, size_t _reqLen,
                               const DirectReplySink &_reply)>;

        public: RemoteTransport() = default;
        public: ~RemoteTransport() { this->Close(); }

        public: RemoteTransport(const RemoteTransport &) = delete;
        public: RemoteTransport &operator=(const RemoteTransport &) = delete;

        /// \brief Open a Zenoh peer session listening on or connecting to
        /// _endpoint (e.g. "tcp/127.0.0.1:17447").
        public: bool Open(
            const std::string &_endpoint,
            bool _listenMode,
            size_t _shmPoolBytes = 64u * 1024u * 1024u)
        {
          this->Close();

          z_owned_config_t cfg;
          z_config_default(&cfg);
          zc_config_insert_json5(z_loan_mut(cfg), "mode", "\"peer\"");
          zc_config_insert_json5(
              z_loan_mut(cfg), "scouting/multicast/enabled", "false");
          zc_config_insert_json5(
              z_loan_mut(cfg), "transport/shared_memory/enabled", "true");

          if (!_endpoint.empty())
          {
            const std::string epJson = "[\"" + _endpoint + "\"]";
            if (_listenMode)
            {
              zc_config_insert_json5(
                  z_loan_mut(cfg), "listen/endpoints", epJson.c_str());
            }
            else
            {
              zc_config_insert_json5(
                  z_loan_mut(cfg), "connect/endpoints", epJson.c_str());
            }
          }

          if (z_open(&this->session_, z_move(cfg), nullptr) < 0)
          {
            std::cerr << "[gz-rendering-remote] Failed to open Zenoh session on "
                      << _endpoint << std::endl;
            return false;
          }
          this->open_.store(true, std::memory_order_release);
          this->endpoint_ = _endpoint;

          if (_shmPoolBytes > 0)
          {
            z_alloc_alignment_t align = {3};  // 8-byte alignment
            if (z_memory_layout_new(&this->shmLayout_, _shmPoolBytes, align) == Z_OK)
            {
              if (z_posix_shm_provider_with_layout_new(
                      &this->shmProvider_, z_loan(this->shmLayout_)) == Z_OK)
              {
                this->hasShm_ = true;
              }
              else
              {
                z_drop(z_move(this->shmLayout_));
              }
            }
          }
          return true;
        }

        public: void Close()
        {
          if (!this->open_.exchange(false, std::memory_order_acq_rel))
            return;
          {
            std::lock_guard<std::mutex> lk(this->queryableMtx_);
            for (auto &q : this->queryables_)
              z_drop(z_move(q->handle));
            this->queryables_.clear();
          }
          {
            std::vector<std::shared_ptr<SubState>> oldSubs;
            {
              std::lock_guard<std::mutex> lk(this->subMtx_);
              for (auto &sub : this->subs_)
                sub->active.store(false, std::memory_order_release);
              oldSubs.swap(this->subs_);
            }
            for (auto &sub : oldSubs)
              z_drop(z_move(sub->handle));
          }
          {
            std::lock_guard<std::mutex> lk(this->pubMtx_);
            for (auto &pub : this->pubs_)
            {
              std::lock_guard<std::mutex> plk(pub->mtx_);
              if (!pub->closed_)
              {
                pub->closed_ = true;
                pub->owner_ = nullptr;
                z_drop(z_move(pub->handle_));
              }
            }
            this->pubs_.clear();
          }
          if (this->hasShm_)
          {
            z_drop(z_move(this->shmProvider_));
            z_drop(z_move(this->shmLayout_));
            this->hasShm_ = false;
          }
          z_drop(z_move(this->session_));
        }

        public: bool IsOpen() const
        {
          return this->open_.load(std::memory_order_acquire);
        }
        public: bool HasShm() const { return this->hasShm_; }
        public: const std::string &Endpoint() const { return this->endpoint_; }

        public: class Publisher
        {
          public: bool Publish(
              const uint8_t *_data, size_t _len, bool _preferShm = true)
          {
            std::lock_guard<std::mutex> lk(this->mtx_);
            if (this->closed_ || !this->owner_ ||
                !this->owner_->open_.load(std::memory_order_acquire))
            {
              return false;
            }
            z_owned_bytes_t payload;
            this->owner_->MakeBytes(_data, _len, _preferShm, &payload);
            return z_publisher_put(
                z_loan(this->handle_), z_move(payload), nullptr) == Z_OK;
          }

          public: bool Publish(
              const std::vector<uint8_t> &_buf, bool _preferShm = true)
          {
            return this->Publish(_buf.data(), _buf.size(), _preferShm);
          }

          private: friend class RemoteTransport;
          private: std::mutex mtx_;
          private: bool closed_ = false;
          private: RemoteTransport *owner_ = nullptr;
          private: z_owned_publisher_t handle_{};
        };

        /// \brief Declare a Zenoh publisher. Defaults to
        /// Z_CONGESTION_CONTROL_BLOCK for reliable delta delivery.
        public: std::shared_ptr<Publisher> DeclarePublisher(
            const std::string &_keyExpr,
            bool _blockOnCongestion = true)
        {
          if (!this->IsOpen())
            return nullptr;
          auto pub = std::make_shared<Publisher>();
          pub->owner_ = this;

          z_view_keyexpr_t ke;
          if (z_view_keyexpr_from_str(&ke, _keyExpr.c_str()) < 0)
          {
            std::cerr << "[gz-rendering-remote] Invalid publisher keyexpr: "
                      << _keyExpr << std::endl;
            return nullptr;
          }

          z_publisher_options_t opts;
          z_publisher_options_default(&opts);
          opts.congestion_control = _blockOnCongestion
              ? Z_CONGESTION_CONTROL_BLOCK
              : Z_CONGESTION_CONTROL_DROP;

          if (z_declare_publisher(
                  z_loan(this->session_), &pub->handle_, z_loan(ke), &opts) < 0)
          {
            std::cerr << "[gz-rendering-remote] Failed to declare publisher: "
                      << _keyExpr << std::endl;
            return nullptr;
          }
          std::lock_guard<std::mutex> lk(this->pubMtx_);
          this->pubs_.push_back(pub);
          return pub;
        }

        public: bool DeclareSubscriber(
            const std::string &_keyExpr, SampleCallback _cb)
        {
          return this->DeclareSubscriberWithId(_keyExpr, std::move(_cb)) != 0u;
        }

        /// \brief Declare a Zenoh subscriber and return a non-zero ID that can
        /// be passed to UndeclareSubscriber() for deterministic teardown.
        public: uint64_t DeclareSubscriberWithId(
            const std::string &_keyExpr, SampleCallback _cb)
        {
          if (!this->IsOpen())
            return 0u;

          z_view_keyexpr_t ke;
          if (z_view_keyexpr_from_str(&ke, _keyExpr.c_str()) < 0)
          {
            std::cerr << "[gz-rendering-remote] Invalid subscriber keyexpr: "
                      << _keyExpr << std::endl;
            return 0u;
          }

          auto sub = std::make_shared<SubState>();
          sub->id = this->nextSubId_.fetch_add(1u, std::memory_order_relaxed);
          sub->cb = std::move(_cb);

          auto *ctx = new std::shared_ptr<SubState>(sub);
          z_owned_closure_sample_t closure;
          z_closure(&closure, &RemoteTransport::OnSampleTrampoline,
                    &RemoteTransport::OnSubDropTrampoline, ctx);

          if (z_declare_subscriber(
                  z_loan(this->session_), &sub->handle, z_loan(ke),
                  z_move(closure), nullptr) < 0)
          {
            std::cerr << "[gz-rendering-remote] Failed to declare subscriber: "
                      << _keyExpr << std::endl;
            return 0u;
          }
          std::lock_guard<std::mutex> lk(this->subMtx_);
          this->subs_.push_back(sub);
          return sub->id;
        }

        /// \brief Undeclare a previously registered subscriber by ID.
        public: void UndeclareSubscriber(uint64_t _id)
        {
          if (_id == 0u)
            return;
          std::shared_ptr<SubState> victim;
          {
            std::lock_guard<std::mutex> lk(this->subMtx_);
            for (auto it = this->subs_.begin(); it != this->subs_.end(); ++it)
            {
              if ((*it)->id == _id)
              {
                (*it)->active.store(false, std::memory_order_release);
                victim = std::move(*it);
                this->subs_.erase(it);
                break;
              }
            }
          }
          if (victim)
            z_drop(z_move(victim->handle));
        }

        /// \brief Register a single-reply Zenoh Queryable handler.
        public: bool DeclareQueryable(
            const std::string &_keyExpr, QueryCallback _cb)
        {
          return this->DeclareMultiReplyQueryable(
              _keyExpr,
              [cb = std::move(_cb)](
                  const uint8_t *_reqData, size_t _reqLen,
                  const ReplySender &_send)
              {
                std::vector<uint8_t> reply;
                if (cb && cb(_reqData, _reqLen, reply))
                {
                  _send(reply);
                }
              });
        }

        /// \brief Register a multi-reply Zenoh Queryable handler (e.g. chunked
        /// SnapshotQueryable).
        public: bool DeclareMultiReplyQueryable(
            const std::string &_keyExpr, MultiReplyQueryCallback _cb)
        {
          if (!this->IsOpen())
            return false;
          auto state = std::make_unique<QueryableState>();
          state->owner = this;
          state->keyExpr = _keyExpr;
          state->multiCb = std::move(_cb);

          z_owned_closure_query_t closure;
          z_closure(&closure, &RemoteTransport::OnQueryTrampoline,
                    nullptr, state.get());

          z_view_keyexpr_t ke;
          if (z_view_keyexpr_from_str(&ke, _keyExpr.c_str()) < 0)
          {
            std::cerr << "[gz-rendering-remote] Invalid queryable keyexpr: "
                      << _keyExpr << std::endl;
            return false;
          }
          z_queryable_options_t opts;
          z_queryable_options_default(&opts);
          opts.complete = true;

          if (z_declare_queryable(
                  z_loan(this->session_), &state->handle, z_loan(ke),
                  z_move(closure), &opts) < 0)
          {
            std::cerr << "[gz-rendering-remote] Failed to declare queryable: "
                      << _keyExpr << std::endl;
            return false;
          }
          std::lock_guard<std::mutex> lk(this->queryableMtx_);
          this->queryables_.push_back(std::move(state));
          return true;
        }

        /// \brief Register a zero-copy Zenoh Queryable handler that writes
        /// replies directly into Zenoh SHM via DirectReplySink.
        public: bool DeclareDirectQueryable(
            const std::string &_keyExpr, DirectQueryCallback _cb)
        {
          if (!this->IsOpen())
            return false;
          auto state = std::make_unique<QueryableState>();
          state->owner = this;
          state->keyExpr = _keyExpr;
          state->directCb = std::move(_cb);

          z_owned_closure_query_t closure;
          z_closure(&closure, &RemoteTransport::OnQueryTrampoline,
                    nullptr, state.get());

          z_view_keyexpr_t ke;
          if (z_view_keyexpr_from_str(&ke, _keyExpr.c_str()) < 0)
          {
            std::cerr << "[gz-rendering-remote] Invalid queryable keyexpr: "
                      << _keyExpr << std::endl;
            return false;
          }
          z_queryable_options_t opts;
          z_queryable_options_default(&opts);
          opts.complete = true;

          if (z_declare_queryable(
                  z_loan(this->session_), &state->handle, z_loan(ke),
                  z_move(closure), &opts) < 0)
          {
            std::cerr << "[gz-rendering-remote] Failed to declare queryable: "
                      << _keyExpr << std::endl;
            return false;
          }
          std::lock_guard<std::mutex> lk(this->queryableMtx_);
          this->queryables_.push_back(std::move(state));
          return true;
        }

        /// \brief Synchronous Zenoh z_get invoking _onReply directly on the
        /// loaned SHM buffer (zero intermediate copy/allocation) or slice view.
        public: bool QueryDirect(
            const std::string &_keyExpr,
            const uint8_t *_reqData,
            size_t _reqLen,
            const ReplyViewCallback &_onReply,
            uint64_t _timeoutMs = 10000)
        {
          if (!this->IsOpen() || !_onReply)
            return false;

          z_view_keyexpr_t ke;
          if (z_view_keyexpr_from_str(&ke, _keyExpr.c_str()) < 0)
            return false;

          z_owned_closure_reply_t closure;
          z_owned_fifo_handler_reply_t handler;
          z_fifo_channel_reply_new(&closure, &handler, 64);

          z_get_options_t opts;
          z_get_options_default(&opts);
          opts.target = Z_QUERY_TARGET_BEST_MATCHING;
          opts.consolidation.mode = Z_CONSOLIDATION_MODE_NONE;
          opts.congestion_control = Z_CONGESTION_CONTROL_BLOCK;
          opts.timeout_ms = _timeoutMs;

          z_owned_bytes_t reqPayload;
          if (_reqData && _reqLen > 0)
          {
            this->MakeBytes(
                _reqData, _reqLen, _reqLen >= 4096u, &reqPayload);
            opts.payload = z_move(reqPayload);
          }

          if (z_get(z_loan(this->session_), z_loan(ke), "",
                    z_move(closure), &opts) < 0)
          {
            z_drop(z_move(handler));
            return false;
          }

          bool anyOk = false;
          z_owned_reply_t reply;
          while (z_fifo_handler_reply_recv(z_loan(handler), &reply) == Z_OK)
          {
            const z_loaned_reply_t *loanedReply = z_loan(reply);
            if (z_reply_is_ok(loanedReply))
            {
              const z_loaned_sample_t *sample = z_reply_ok(loanedReply);
              const z_loaned_bytes_t *payload = z_sample_payload(sample);
              const z_loaned_shm_t *shm = nullptr;
              if (payload &&
                  z_bytes_as_loaned_shm(payload, &shm) == Z_OK &&
                  shm != nullptr)
              {
                if (_onReply(z_shm_data(shm), z_shm_len(shm), true))
                  anyOk = true;
              }
              else if (payload)
              {
                z_owned_slice_t slice;
                if (z_bytes_to_slice(payload, &slice) == Z_OK)
                {
                  const z_loaned_slice_t *loaned = z_loan(slice);
                  if (_onReply(z_slice_data(loaned), z_slice_len(loaned), false))
                    anyOk = true;
                  z_drop(z_move(slice));
                }
              }
            }
            z_drop(z_move(reply));
          }

          z_drop(z_move(handler));
          return anyOk;
        }
#endif  // __EMSCRIPTEN__

        /// \brief Overload of QueryDirect taking a std::vector<uint8_t> request.
        public: bool QueryDirect(
            const std::string &_keyExpr,
            const std::vector<uint8_t> &_request,
            const ReplyViewCallback &_onReply,
            uint64_t _timeoutMs = 10000)
        {
          return this->QueryDirect(
              _keyExpr, _request.data(), _request.size(), _onReply, _timeoutMs);
        }

        /// \brief Synchronous Zenoh z_get expecting a single reply payload.
        public: bool Query(
            const std::string &_keyExpr,
            const std::vector<uint8_t> &_request,
            std::vector<uint8_t> &_replyOut,
            uint64_t _timeoutMs = 5000)
        {
          _replyOut.clear();
          bool got = false;
          return this->QueryDirect(
              _keyExpr, _request.data(), _request.size(),
              [&_replyOut, &got](const uint8_t *_data, size_t _len, bool) -> bool
              {
                if (got)
                  return true;
                _replyOut.resize(_len);
                if (_len > 0)
                  std::memcpy(_replyOut.data(), _data, _len);
                got = true;
                return true;
              },
              _timeoutMs) && got;
        }

        /// \brief Synchronous Zenoh z_get collecting all OK replies (e.g.
        /// chunked SnapshotQueryable).
        public: bool QueryMulti(
            const std::string &_keyExpr,
            const std::vector<uint8_t> &_request,
            std::vector<std::vector<uint8_t>> &_repliesOut,
            uint64_t _timeoutMs = 10000)
        {
          _repliesOut.clear();
          return this->QueryDirect(
              _keyExpr, _request.data(), _request.size(),
              [&_repliesOut](const uint8_t *_data, size_t _len, bool) -> bool
              {
                std::vector<uint8_t> buf(_len);
                if (_len > 0)
                  std::memcpy(buf.data(), _data, _len);
                _repliesOut.push_back(std::move(buf));
                return true;
              },
              _timeoutMs) && !_repliesOut.empty();
        }

        // ====================================================================
        // Typed Wire Protocol v2 RPC Client Helpers
        // ====================================================================

        public: bool CallHandshake(
            const std::string &_session,
            const HandshakeRequest &_req,
            HandshakeReply &_rep,
            uint64_t _timeoutMs = 3000)
        {
          bool decoded = false;
          return this->QueryDirect(
              topics::HandshakeQuery(_session), Encode(_req),
              [&_rep, &decoded](const uint8_t *_d, size_t _n, bool) -> bool
              {
                if (decoded) return true;
                decoded = Decode(_d, _n, _rep);
                return decoded;
              },
              _timeoutMs) && decoded;
        }

        public: bool CallSnapshot(
            const std::string &_session,
            const SnapshotRequest &_req,
            std::vector<SnapshotChunk> &_chunksOut,
            uint64_t _timeoutMs = 15000)
        {
          _chunksOut.clear();
          bool allOk = true;
          const bool got = this->QueryDirect(
              topics::SnapshotQuery(_session), Encode(_req),
              [&_chunksOut, &allOk](const uint8_t *_d, size_t _n, bool) -> bool
              {
                SnapshotChunk chunk;
                if (!Decode(_d, _n, chunk))
                {
                  allOk = false;
                  return false;
                }
                _chunksOut.push_back(std::move(chunk));
                return true;
              },
              _timeoutMs);
          return got && allOk && !_chunksOut.empty();
        }

        public: bool CallSceneMeta(
            const std::string &_session,
            const SceneMetaRequest &_req,
            SceneMetaReply &_rep,
            uint64_t _timeoutMs = 5000)
        {
          bool decoded = false;
          return this->QueryDirect(
              topics::SceneMetaQuery(_session), Encode(_req),
              [&_rep, &decoded](const uint8_t *_d, size_t _n, bool) -> bool
              {
                if (decoded) return true;
                decoded = Decode(_d, _n, _rep);
                return decoded;
              },
              _timeoutMs) && decoded;
        }

        public: bool CallRayPick(
            const std::string &_session,
            const RayPickRequest &_req,
            RayPickReply &_rep,
            uint64_t _timeoutMs = 3000)
        {
          bool decoded = false;
          return this->QueryDirect(
              topics::RayPickQuery(_session), Encode(_req),
              [&_rep, &decoded](const uint8_t *_d, size_t _n, bool) -> bool
              {
                if (decoded) return true;
                decoded = Decode(_d, _n, _rep);
                return decoded;
              },
              _timeoutMs) && decoded;
        }

        public: bool CallSensorBatch(
            const std::string &_session,
            const SensorBatchTrigger &_req,
            SensorBatchResult &_rep,
            uint64_t _timeoutMs = 10000)
        {
          bool decoded = false;
          return this->QueryDirect(
              topics::SensorBatchQuery(_session), Encode(_req),
              [&_rep, &decoded](const uint8_t *_d, size_t _n, bool) -> bool
              {
                if (decoded) return true;
                decoded = Decode(_d, _n, _rep);
                return decoded;
              },
              _timeoutMs) && decoded;
        }

        public: bool CallAssetBlob(
            const std::string &_session,
            const AssetBlobRequest &_req,
            AssetBlobReply &_rep,
            uint64_t _timeoutMs = 10000)
        {
          bool decoded = false;
          return this->QueryDirect(
              topics::AssetBlobQuery(_session), Encode(_req),
              [&_rep, &decoded](const uint8_t *_d, size_t _n, bool) -> bool
              {
                if (decoded) return true;
                decoded = Decode(_d, _n, _rep);
                return decoded;
              },
              _timeoutMs) && decoded;
        }

        public: bool CallViewportConfig(
            const std::string &_session,
            const ViewportConfig &_req,
            ViewportConfigReply &_rep,
            uint64_t _timeoutMs = 3000)
        {
          bool decoded = false;
          return this->QueryDirect(
              topics::ViewportConfigQuery(_session), Encode(_req),
              [&_rep, &decoded](const uint8_t *_d, size_t _n, bool) -> bool
              {
                if (decoded) return true;
                decoded = Decode(_d, _n, _rep);
                return decoded;
              },
              _timeoutMs) && decoded;
        }

        public: bool CallRendererSettings(
            const std::string &_session,
            const RendererSettingsRequest &_req,
            RendererSettingsReply &_rep,
            uint64_t _timeoutMs = 5000)
        {
          bool decoded = false;
          return this->QueryDirect(
              topics::RendererSettingsQuery(_session), Encode(_req),
              [&_rep, &decoded](const uint8_t *_d, size_t _n, bool) -> bool
              {
                if (decoded) return true;
                decoded = Decode(_d, _n, _rep);
                return decoded;
              },
              _timeoutMs) && decoded;
        }

#ifdef __EMSCRIPTEN__
        private: struct SubEntry
        {
          std::string keyExpr;
          SampleCallback cb;
        };

        private: std::atomic<bool> open_{false};
        private: bool hasShm_ = false;
        private: std::string endpoint_;
        private: std::mutex pubMtx_;
        private: std::mutex subMtx_;
        private: std::mutex rpcMtx_;
        private: std::atomic<uint64_t> nextSubId_{1};
        private: std::atomic<uint32_t> nextReqId_{1};
        private: std::vector<std::shared_ptr<Publisher>> pubs_;
        private: std::unordered_map<uint64_t, SubEntry> subs_;
        private: std::unordered_map<uint32_t, std::deque<std::vector<uint8_t>>>
                     pendingReplies_;
        private: std::vector<uint8_t> replyScratch_;
#else  // !__EMSCRIPTEN__
        private: void MakeBytes(
            const uint8_t *_data, size_t _len, bool _preferShm,
            z_owned_bytes_t *_out)
        {
          z_buf_layout_alloc_result_t res;
          bool gotShm = false;
          if (_preferShm && this->hasShm_ && _len >= 4096u)
          {
            std::lock_guard<std::mutex> lk(this->shmMtx_);
            z_shm_provider_alloc_gc_defrag(
                &res, z_loan(this->shmProvider_), _len);
            gotShm = (res.status == ZC_BUF_LAYOUT_ALLOC_STATUS_OK);
          }
          if (gotShm)
          {
            std::memcpy(z_shm_mut_data_mut(z_loan_mut(res.buf)), _data, _len);
            z_bytes_from_shm_mut(_out, z_move(res.buf));
            return;
          }
          z_bytes_copy_from_buf(_out, _data, _len);
        }

        private: bool MakeBytesDirect(
            size_t _len, const FillBufferFn &_fillFn, bool _preferShm,
            z_owned_bytes_t *_out)
        {
          z_buf_layout_alloc_result_t res;
          bool gotShm = false;
          if (_preferShm && this->hasShm_ && _len >= 4096u)
          {
            std::lock_guard<std::mutex> lk(this->shmMtx_);
            z_shm_provider_alloc_gc_defrag(
                &res, z_loan(this->shmProvider_), _len);
            gotShm = (res.status == ZC_BUF_LAYOUT_ALLOC_STATUS_OK);
          }
          if (gotShm)
          {
            uint8_t *dst = z_shm_mut_data_mut(z_loan_mut(res.buf));
            if (!_fillFn(dst, _len))
            {
              z_drop(z_move(res.buf));
              return false;
            }
            z_bytes_from_shm_mut(_out, z_move(res.buf));
            return true;
          }
          std::vector<uint8_t> tmp(_len);
          if (!_fillFn(tmp.data(), _len))
            return false;
          z_bytes_copy_from_buf(_out, tmp.data(), _len);
          return true;
        }

        private: struct SubState
        {
          uint64_t id = 0;
          std::atomic<bool> active{true};
          z_owned_subscriber_t handle{};
          SampleCallback cb;
        };

        private: struct QueryableState
        {
          RemoteTransport *owner = nullptr;
          std::string keyExpr;
          z_owned_queryable_t handle{};
          MultiReplyQueryCallback multiCb;
          DirectQueryCallback directCb;
        };

        private: static void OnSubDropTrampoline(void *_ctx)
        {
          delete static_cast<std::shared_ptr<SubState> *>(_ctx);
        }

        private: static void OnSampleTrampoline(
            z_loaned_sample_t *_sample, void *_ctx)
        {
          auto *sp = static_cast<std::shared_ptr<SubState> *>(_ctx);
          if (!sp || !(*sp))
            return;
          auto state = *sp;
          if (!state->active.load(std::memory_order_acquire) || !state->cb)
            return;
          const z_loaned_bytes_t *payload = z_sample_payload(_sample);
          const z_loaned_shm_t *shm = nullptr;
          if (z_bytes_as_loaned_shm(payload, &shm) == Z_OK && shm != nullptr)
          {
            state->cb(z_shm_data(shm), z_shm_len(shm), true);
            return;
          }
          z_owned_slice_t slice;
          if (z_bytes_to_slice(payload, &slice) == Z_OK)
          {
            const z_loaned_slice_t *loaned = z_loan(slice);
            state->cb(z_slice_data(loaned), z_slice_len(loaned), false);
            z_drop(z_move(slice));
          }
        }

        private: static void OnQueryTrampoline(
            z_loaned_query_t *_query, void *_ctx)
        {
          auto *state = static_cast<QueryableState *>(_ctx);
          if (!state || !state->owner || (!state->multiCb && !state->directCb))
            return;

          const uint8_t *reqPtr = nullptr;
          size_t reqLen = 0;
          z_owned_slice_t reqSlice{};
          bool hasSlice = false;
          const z_loaned_bytes_t *reqPayload = z_query_payload(_query);
          if (reqPayload)
          {
            const z_loaned_shm_t *shm = nullptr;
            if (z_bytes_as_loaned_shm(reqPayload, &shm) == Z_OK &&
                shm != nullptr)
            {
              reqPtr = z_shm_data(shm);
              reqLen = z_shm_len(shm);
            }
            else if (z_bytes_to_slice(reqPayload, &reqSlice) == Z_OK)
            {
              const z_loaned_slice_t *loaned = z_loan(reqSlice);
              reqPtr = z_slice_data(loaned);
              reqLen = z_slice_len(loaned);
              hasSlice = true;
            }
          }

          const z_loaned_keyexpr_t *replyKey = z_query_keyexpr(_query);
          if (state->directCb)
          {
            DirectReplySink sink(state->owner, _query, replyKey);
            state->directCb(reqPtr, reqLen, sink);
          }
          else if (state->multiCb)
          {
            auto sendReply = [state, _query, replyKey](
                                 const std::vector<uint8_t> &_rep)
            {
              z_owned_bytes_t repBytes;
              state->owner->MakeBytes(
                  _rep.data(), _rep.size(), _rep.size() >= 4096u, &repBytes);
              z_query_reply_options_t ropts;
              z_query_reply_options_default(&ropts);
              z_query_reply(_query, replyKey, z_move(repBytes), &ropts);
            };
            state->multiCb(reqPtr, reqLen, sendReply);
          }

          if (hasSlice)
            z_drop(z_move(reqSlice));
        }

        private: std::atomic<bool> open_{false};
        private: bool hasShm_ = false;
        private: std::string endpoint_;
        private: z_owned_session_t session_{};
        private: z_owned_memory_layout_t shmLayout_{};
        private: z_owned_shm_provider_t shmProvider_{};
        private: std::mutex shmMtx_;
        private: std::mutex pubMtx_;
        private: std::mutex subMtx_;
        private: std::mutex queryableMtx_;
        private: std::atomic<uint64_t> nextSubId_{1};
        private: std::vector<std::shared_ptr<Publisher>> pubs_;
        private: std::vector<std::shared_ptr<SubState>> subs_;
        private: std::vector<std::unique_ptr<QueryableState>> queryables_;
#endif  // __EMSCRIPTEN__
      };
    }  // namespace remote
    }
  }
}

#endif  // GZ_RENDERING_REMOTE_REMOTETRANSPORT_HH_
