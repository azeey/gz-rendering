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
#ifndef GZ_RENDERING_REMOTE_INPROCBUS_HH_
#define GZ_RENDERING_REMOTE_INPROCBUS_HH_

#include <algorithm>
#include <atomic>
#include <cctype>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <limits>
#include <memory>
#include <mutex>
#include <string>
#include <string_view>
#include <unordered_map>
#include <vector>

#ifdef _WIN32
  #include <malloc.h>
#elif !defined(__EMSCRIPTEN__)
  #include <dlfcn.h>
#endif

#include "gz/rendering/config.hh"
#include "gz/rendering/remote/EmbeddedBackendApi.h"

namespace gz
{
  namespace rendering
  {
    inline namespace GZ_RENDERING_VERSION_NAMESPACE {
    namespace remote
    {
      /// \brief Parsed endpoint supporting pure Zenoh ("tcp/127.0.0.1:17447"),
      /// pure in-process ("inproc://default"), and dual-homed
      /// ("inproc://default+tcp/127.0.0.1:17447") endpoint specifications.
      struct ParsedEndpoint
      {
        bool has_inproc = false;
        bool has_zenoh = false;
        std::string inproc_bus;
        std::string zenoh_endpoint;
      };

      /// \brief Parse a single or dual-homed (`+`-joined) endpoint string.
      inline ParsedEndpoint ParseInProcEndpoint(std::string_view _endpoint)
      {
        ParsedEndpoint out;
        auto trim = [](std::string_view _s) -> std::string_view
        {
          while (!_s.empty() &&
                 std::isspace(static_cast<unsigned char>(_s.front())))
          {
            _s.remove_prefix(1u);
          }
          while (!_s.empty() &&
                 std::isspace(static_cast<unsigned char>(_s.back())))
          {
            _s.remove_suffix(1u);
          }
          return _s;
        };

        const std::string_view trimmed = trim(_endpoint);
        if (trimmed.empty())
          return out;

        constexpr std::string_view kInProcPrefix = "inproc://";

        auto handlePart = [&](std::string_view _part)
        {
          const std::string_view p = trim(_part);
          if (p.empty())
            return;
          if (p.size() > kInProcPrefix.size() &&
              p.compare(0, kInProcPrefix.size(), kInProcPrefix) == 0)
          {
            const std::string_view bus = trim(p.substr(kInProcPrefix.size()));
            if (!bus.empty())
            {
              out.has_inproc = true;
              out.inproc_bus = std::string(bus);
            }
          }
          else if (p != kInProcPrefix)
          {
            out.has_zenoh = true;
            out.zenoh_endpoint = std::string(p);
          }
        };

        const size_t plus = trimmed.find('+');
        if (plus == std::string_view::npos)
        {
          handlePart(trimmed);
        }
        else
        {
          handlePart(trimmed.substr(0, plus));
          handlePart(trimmed.substr(plus + 1u));
        }
        return out;
      }

      /// \brief Returns true if `_endpoint` contains an `inproc://<bus>` leg.
      inline bool IsInProcEndpoint(std::string_view _endpoint)
      {
        return ParseInProcEndpoint(_endpoint).has_inproc;
      }

      namespace detail
      {
        inline bool InProcTopicMatches(
            std::string_view _pattern, std::string_view _topic)
        {
          if (_pattern == _topic)
            return true;
          if (_pattern.size() >= 3u &&
              _pattern.compare(_pattern.size() - 3u, 3u, "/**") == 0)
          {
            const std::string_view prefix =
                _pattern.substr(0, _pattern.size() - 2u);  // includes '/'
            return _topic.size() >= prefix.size() &&
                   _topic.compare(0, prefix.size(), prefix) == 0;
          }
          if (_pattern.size() >= 2u &&
              _pattern.compare(_pattern.size() - 2u, 2u, "/*") == 0)
          {
            const std::string_view prefix =
                _pattern.substr(0, _pattern.size() - 1u);  // includes '/'
            if (_topic.size() >= prefix.size() &&
                _topic.compare(0, prefix.size(), prefix) == 0)
            {
              return _topic.find('/', prefix.size()) == std::string_view::npos;
            }
          }
          return false;
        }

        /// \brief Thread-safe, lock-free-during-callbacks in-process pub/sub,
        /// queryable RPC router, and ref-counted 16 KiB-aligned heap pool
        /// registry backing `gz_inproc_api_t`.
        class InProcBusRegistry
        {
          public: struct SubEntry
          {
            uint64_t id = 0;
            std::string bus;
            std::string topic;
            gz_inproc_sub_cb_t cb = nullptr;
            void *user_data = nullptr;
            std::atomic<bool> active{true};
            std::mutex inflight_mtx;
            std::condition_variable inflight_cv;
            uint32_t inflight_count = 0;
          };

          public: struct QueryableEntry
          {
            uint64_t id = 0;
            std::string bus;
            std::string topic;
            gz_inproc_queryable_cb_t cb = nullptr;
            void *user_data = nullptr;
            std::atomic<bool> active{true};
            std::mutex inflight_mtx;
            std::condition_variable inflight_cv;
            uint32_t inflight_count = 0;
          };

          public: struct PoolEntry
          {
            void *ptr = nullptr;
            size_t bytes = 0;
            uint32_t ref_count = 0;
          };

          public: static std::vector<uint64_t> &ActiveSubStack()
          {
            thread_local std::vector<uint64_t> stack;
            return stack;
          }

          public: static std::vector<uint64_t> &ActiveQueryableStack()
          {
            thread_local std::vector<uint64_t> stack;
            return stack;
          }

          public: ~InProcBusRegistry()
          {
            // Release any leaked pools cleanly at process exit.
            std::vector<void *> toFree;
            {
              std::lock_guard<std::mutex> lk(this->poolMtx_);
              for (auto &[id, entry] : this->pools_)
              {
                if (entry.ptr)
                  toFree.push_back(entry.ptr);
              }
              this->pools_.clear();
            }
            for (void *p : toFree)
              FreeAligned16K(p);
          }

          public: int Publish(
              const char *_bus,
              const char *_topic,
              const uint8_t *_data,
              size_t _len)
          {
            if (!_bus || !_topic || _bus[0] == '\0' || _topic[0] == '\0')
              return 0;
            if (_len > 0u && !_data)
              return 0;

            const std::string_view busView(_bus);
            const std::string_view topicView(_topic);
            std::vector<std::shared_ptr<SubEntry>> matched;
            {
              std::lock_guard<std::mutex> lk(this->busMtx_);
              auto bit = this->subsByBus_.find(std::string(busView));
              if (bit != this->subsByBus_.end())
              {
                matched.reserve(bit->second.size());
                for (const auto &entry : bit->second)
                {
                  if (entry && entry->active.load(std::memory_order_acquire) &&
                      InProcTopicMatches(entry->topic, topicView))
                  {
                    {
                      std::lock_guard<std::mutex> ilk(entry->inflight_mtx);
                      ++entry->inflight_count;
                    }
                    matched.push_back(entry);
                  }
                }
              }
            }

            auto &stack = ActiveSubStack();
            for (const auto &entry : matched)
            {
              if (entry->active.load(std::memory_order_acquire) && entry->cb)
              {
                stack.push_back(entry->id);
                entry->cb(_data, _len, entry->user_data);
                stack.pop_back();
              }
              {
                std::lock_guard<std::mutex> ilk(entry->inflight_mtx);
                if (entry->inflight_count > 0u)
                  --entry->inflight_count;
                if (entry->inflight_count == 0u)
                  entry->inflight_cv.notify_all();
              }
            }
            return 1;
          }

          public: uint64_t Subscribe(
              const char *_bus,
              const char *_topic,
              gz_inproc_sub_cb_t _cb,
              void *_userData)
          {
            if (!_bus || !_topic || _bus[0] == '\0' || _topic[0] == '\0' || !_cb)
              return 0u;
            auto entry = std::make_shared<SubEntry>();
            entry->id = this->nextId_.fetch_add(1u, std::memory_order_relaxed);
            entry->bus = _bus;
            entry->topic = _topic;
            entry->cb = _cb;
            entry->user_data = _userData;

            std::lock_guard<std::mutex> lk(this->busMtx_);
            this->subsByBus_[entry->bus].push_back(entry);
            this->subsById_[entry->id] = entry;
            return entry->id;
          }

          public: void Unsubscribe(uint64_t _subId)
          {
            if (_subId == 0u)
              return;
            std::shared_ptr<SubEntry> entry;
            {
              std::lock_guard<std::mutex> lk(this->busMtx_);
              auto it = this->subsById_.find(_subId);
              if (it == this->subsById_.end())
                return;
              entry = std::move(it->second);
              this->subsById_.erase(it);
              if (entry)
              {
                entry->active.store(false, std::memory_order_release);
                auto bit = this->subsByBus_.find(entry->bus);
                if (bit != this->subsByBus_.end())
                {
                  auto &vec = bit->second;
                  vec.erase(
                      std::remove_if(vec.begin(), vec.end(),
                          [_subId](const std::shared_ptr<SubEntry> &_e)
                          {
                            return !_e || _e->id == _subId;
                          }),
                      vec.end());
                  if (vec.empty())
                    this->subsByBus_.erase(bit);
                }
              }
            }

            if (!entry)
              return;
            // Avoid self-deadlock if called re-entrantly from the same callback.
            const auto &stack = ActiveSubStack();
            const bool isSelf =
                std::find(stack.begin(), stack.end(), _subId) != stack.end();
            if (!isSelf)
            {
              std::unique_lock<std::mutex> ilk(entry->inflight_mtx);
              entry->inflight_cv.wait(ilk, [&entry]()
              {
                return entry->inflight_count == 0u;
              });
            }
          }

          public: uint64_t DeclareQueryable(
              const char *_bus,
              const char *_topic,
              gz_inproc_queryable_cb_t _cb,
              void *_userData)
          {
            if (!_bus || !_topic || _bus[0] == '\0' || _topic[0] == '\0' || !_cb)
              return 0u;
            auto entry = std::make_shared<QueryableEntry>();
            entry->id = this->nextId_.fetch_add(1u, std::memory_order_relaxed);
            entry->bus = _bus;
            entry->topic = _topic;
            entry->cb = _cb;
            entry->user_data = _userData;

            std::lock_guard<std::mutex> lk(this->busMtx_);
            this->queryablesByBus_[entry->bus].push_back(entry);
            this->queryablesById_[entry->id] = entry;
            return entry->id;
          }

          public: void UndeclareQueryable(uint64_t _qId)
          {
            if (_qId == 0u)
              return;
            std::shared_ptr<QueryableEntry> entry;
            {
              std::lock_guard<std::mutex> lk(this->busMtx_);
              auto it = this->queryablesById_.find(_qId);
              if (it == this->queryablesById_.end())
                return;
              entry = std::move(it->second);
              this->queryablesById_.erase(it);
              if (entry)
              {
                entry->active.store(false, std::memory_order_release);
                auto bit = this->queryablesByBus_.find(entry->bus);
                if (bit != this->queryablesByBus_.end())
                {
                  auto &vec = bit->second;
                  vec.erase(
                      std::remove_if(vec.begin(), vec.end(),
                          [_qId](const std::shared_ptr<QueryableEntry> &_e)
                          {
                            return !_e || _e->id == _qId;
                          }),
                      vec.end());
                  if (vec.empty())
                    this->queryablesByBus_.erase(bit);
                }
              }
            }

            if (!entry)
              return;
            const auto &stack = ActiveQueryableStack();
            const bool isSelf =
                std::find(stack.begin(), stack.end(), _qId) != stack.end();
            if (!isSelf)
            {
              std::unique_lock<std::mutex> ilk(entry->inflight_mtx);
              entry->inflight_cv.wait(ilk, [&entry]()
              {
                return entry->inflight_count == 0u;
              });
            }
          }

          public: int Query(
              const char *_bus,
              const char *_topic,
              const uint8_t *_reqData,
              size_t _reqLen,
              uint64_t _timeoutMs,
              gz_inproc_query_reply_cb_t _replyCb,
              void *_userData)
          {
            if (!_bus || !_topic || _bus[0] == '\0' || _topic[0] == '\0' ||
                !_replyCb)
            {
              return 0;
            }
            if (_reqLen > 0u && !_reqData)
              return 0;

            const std::string_view topicView(_topic);
            std::shared_ptr<QueryableEntry> target;
            {
              std::lock_guard<std::mutex> lk(this->busMtx_);
              auto bit = this->queryablesByBus_.find(std::string(_bus));
              if (bit != this->queryablesByBus_.end())
              {
                // Prefer the most recently registered active matching queryable.
                for (auto it = bit->second.rbegin(); it != bit->second.rend();
                     ++it)
                {
                  const auto &entry = *it;
                  if (entry && entry->active.load(std::memory_order_acquire) &&
                      InProcTopicMatches(entry->topic, topicView))
                  {
                    {
                      std::lock_guard<std::mutex> ilk(entry->inflight_mtx);
                      ++entry->inflight_count;
                    }
                    target = entry;
                    break;
                  }
                }
              }
            }

            if (!target)
              return 0;

            struct ReplyBridge
            {
              gz_inproc_query_reply_cb_t reply_cb = nullptr;
              void *user_data = nullptr;
              bool any_ok = false;

              static int Emit(
                  void *_ctx, const uint8_t *_data, size_t _len)
              {
                auto *b = static_cast<ReplyBridge *>(_ctx);
                if (!b || !b->reply_cb)
                  return 0;
                const int rc = b->reply_cb(_data, _len, b->user_data);
                if (rc != 0)
                  b->any_ok = true;
                return rc;
              }
            };

            ReplyBridge bridge{_replyCb, _userData, false};
            if (target->active.load(std::memory_order_acquire) && target->cb)
            {
              auto &stack = ActiveQueryableStack();
              stack.push_back(target->id);
              target->cb(_reqData, _reqLen, _timeoutMs,
                         &bridge, &ReplyBridge::Emit, target->user_data);
              stack.pop_back();
            }

            {
              std::lock_guard<std::mutex> ilk(target->inflight_mtx);
              if (target->inflight_count > 0u)
                --target->inflight_count;
              if (target->inflight_count == 0u)
                target->inflight_cv.notify_all();
            }
            return bridge.any_ok ? 1 : 0;
          }

          public: int AllocInProcPool(
              size_t _bytes, uint64_t *_outPoolId, void **_outPtr)
          {
            if (_bytes == 0u || !_outPoolId || !_outPtr)
              return 0;
            constexpr size_t kAlign = GZ_INPROC_POOL_ALIGNMENT;
            if (_bytes > std::numeric_limits<size_t>::max() - (kAlign - 1u))
              return 0;
            const size_t alignedBytes = (_bytes + (kAlign - 1u)) & ~(kAlign - 1u);
            void *ptr = AllocAligned16K(alignedBytes);
            if (!ptr)
              return 0;
            std::memset(ptr, 0, alignedBytes);

            const uint64_t id =
                this->nextPoolId_.fetch_add(1u, std::memory_order_relaxed);
            {
              std::lock_guard<std::mutex> lk(this->poolMtx_);
              this->pools_.emplace(id, PoolEntry{ptr, alignedBytes, 1u});
            }
            *_outPoolId = id;
            *_outPtr = ptr;
            return 1;
          }

          public: int RetainInProcPool(
              uint64_t _poolId, void **_outPtr, size_t *_outBytes)
          {
            if (_poolId == 0u || !_outPtr || !_outBytes)
              return 0;
            std::lock_guard<std::mutex> lk(this->poolMtx_);
            auto it = this->pools_.find(_poolId);
            if (it == this->pools_.end() || !it->second.ptr ||
                it->second.ref_count == 0u)
            {
              return 0;
            }
            ++it->second.ref_count;
            *_outPtr = it->second.ptr;
            *_outBytes = it->second.bytes;
            return 1;
          }

          public: void ReleaseInProcPool(uint64_t _poolId)
          {
            if (_poolId == 0u)
              return;
            void *ptrToFree = nullptr;
            {
              std::lock_guard<std::mutex> lk(this->poolMtx_);
              auto it = this->pools_.find(_poolId);
              if (it == this->pools_.end())
                return;
              if (it->second.ref_count > 1u)
              {
                --it->second.ref_count;
                return;
              }
              ptrToFree = it->second.ptr;
              this->pools_.erase(it);
            }
            if (ptrToFree)
              FreeAligned16K(ptrToFree);
          }

          public: size_t ActivePoolCount() const
          {
            std::lock_guard<std::mutex> lk(this->poolMtx_);
            return this->pools_.size();
          }

          private: static void *AllocAligned16K(size_t _alignedBytes)
          {
#ifdef _WIN32
            return _aligned_malloc(_alignedBytes, GZ_INPROC_POOL_ALIGNMENT);
#else
            void *ptr = nullptr;
            if (posix_memalign(&ptr, GZ_INPROC_POOL_ALIGNMENT, _alignedBytes) != 0)
              return nullptr;
            return ptr;
#endif
          }

          private: static void FreeAligned16K(void *_ptr)
          {
            if (!_ptr)
              return;
#ifdef _WIN32
            _aligned_free(_ptr);
#else
            std::free(_ptr);
#endif
          }

          private: std::mutex busMtx_;
          private: std::atomic<uint64_t> nextId_{1};
          private: std::unordered_map<std::string,
                       std::vector<std::shared_ptr<SubEntry>>> subsByBus_;
          private: std::unordered_map<uint64_t, std::shared_ptr<SubEntry>>
                       subsById_;
          private: std::unordered_map<std::string,
                       std::vector<std::shared_ptr<QueryableEntry>>>
                       queryablesByBus_;
          private: std::unordered_map<uint64_t, std::shared_ptr<QueryableEntry>>
                       queryablesById_;

          private: mutable std::mutex poolMtx_;
          private: std::atomic<uint64_t> nextPoolId_{1};
          private: std::unordered_map<uint64_t, PoolEntry> pools_;
        };

        /// \brief Build a static `gz_inproc_api_t` vtable bound to a specific
        /// `InProcBusRegistry` singleton template tag.
        template <typename TagT>
        struct InProcApiBinding
        {
          static InProcBusRegistry &Registry()
          {
            static InProcBusRegistry reg;
            return reg;
          }

          static int Publish(
              const char *_bus, const char *_topic,
              const uint8_t *_data, size_t _len)
          {
            return Registry().Publish(_bus, _topic, _data, _len);
          }

          static uint64_t Subscribe(
              const char *_bus, const char *_topic,
              gz_inproc_sub_cb_t _cb, void *_ud)
          {
            return Registry().Subscribe(_bus, _topic, _cb, _ud);
          }

          static void Unsubscribe(uint64_t _id)
          {
            Registry().Unsubscribe(_id);
          }

          static uint64_t DeclareQueryable(
              const char *_bus, const char *_topic,
              gz_inproc_queryable_cb_t _cb, void *_ud)
          {
            return Registry().DeclareQueryable(_bus, _topic, _cb, _ud);
          }

          static void UndeclareQueryable(uint64_t _id)
          {
            Registry().UndeclareQueryable(_id);
          }

          static int Query(
              const char *_bus, const char *_topic,
              const uint8_t *_reqData, size_t _reqLen,
              uint64_t _timeoutMs,
              gz_inproc_query_reply_cb_t _replyCb, void *_ud)
          {
            return Registry().Query(
                _bus, _topic, _reqData, _reqLen, _timeoutMs, _replyCb, _ud);
          }

          static int AllocPool(
              size_t _bytes, uint64_t *_outId, void **_outPtr)
          {
            return Registry().AllocInProcPool(_bytes, _outId, _outPtr);
          }

          static int RetainPool(
              uint64_t _id, void **_outPtr, size_t *_outBytes)
          {
            return Registry().RetainInProcPool(_id, _outPtr, _outBytes);
          }

          static void ReleasePool(uint64_t _id)
          {
            Registry().ReleaseInProcPool(_id);
          }

          static const gz_inproc_api_t *GetApi()
          {
            static const gz_inproc_api_t kApi = {
              GZ_INPROC_API_VERSION,
              sizeof(gz_inproc_api_t),
              &Publish,
              &Subscribe,
              &Unsubscribe,
              &DeclareQueryable,
              &UndeclareQueryable,
              &Query,
              &AllocPool,
              &RetainPool,
              &ReleasePool,
            };
            return &kApi;
          }
        };

        struct FallbackInProcTag {};

        inline std::atomic<const gz_inproc_api_t *> &ProcessInProcApiOverride()
        {
          static std::atomic<const gz_inproc_api_t *> ptr{nullptr};
          return ptr;
        }
      }  // namespace detail

      /// \brief Explicitly bind the active `gz_inproc_api_t` vtable inside an
      /// embedded backend `.dylib`/`.so` (call once in `start()` with the
      /// `_inproc_api` passed by `libgz-rendering-remote`).
      inline void SetProcessInProcApi(const gz_inproc_api_t *_api)
      {
        detail::ProcessInProcApiOverride().store(
            _api, std::memory_order_release);
      }

      /// \brief Resolve the process-wide `gz_inproc_api_t` vtable without
      /// requiring header-only consumers to link `libgz-rendering-remote`.
      inline const gz_inproc_api_t *ResolveInProcApi(
          const gz_inproc_api_t *_explicitApi = nullptr)
      {
        if (_explicitApi)
          return _explicitApi;
        if (const gz_inproc_api_t *ov =
                detail::ProcessInProcApiOverride().load(
                    std::memory_order_acquire))
        {
          return ov;
        }
#if defined(GZ_RENDERING_REMOTE_IN_LIB)
        return ::gz_rendering_inproc_get_api();
#else
  #if !defined(_WIN32) && !defined(__EMSCRIPTEN__)
        static std::atomic<const gz_inproc_api_t *> cached{nullptr};
        if (const gz_inproc_api_t *c = cached.load(std::memory_order_acquire))
          return c;
        using GetApiFn = const gz_inproc_api_t *(*)(void);
        void *sym = dlsym(RTLD_DEFAULT, "gz_rendering_inproc_get_api");
        if (sym)
        {
          GetApiFn fn = nullptr;
          std::memcpy(&fn, &sym, sizeof(fn));
          if (fn)
          {
            if (const gz_inproc_api_t *api = fn())
            {
              cached.store(api, std::memory_order_release);
              return api;
            }
          }
        }
  #endif
        return detail::InProcApiBinding<detail::FallbackInProcTag>::GetApi();
#endif
      }
    }  // namespace remote
    }
  }
}

#endif  // GZ_RENDERING_REMOTE_INPROCBUS_HH_
