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
#ifndef GZ_RENDERING_REMOTE_SENSORBUFFERRING_HH_
#define GZ_RENDERING_REMOTE_SENSORBUFFERRING_HH_

#include <algorithm>
#include <array>
#include <atomic>
#include <cctype>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <iomanip>
#include <limits>
#include <memory>
#include <mutex>
#include <new>
#include <sstream>
#include <string>
#include <string_view>
#include <unordered_map>
#include <vector>

#include "gz/rendering/config.hh"
#include "gz/rendering/remote/InProcBus.hh"
#include "gz/rendering/remote/RemoteProtocol.hh"

#ifdef _WIN32
  #ifndef WIN32_LEAN_AND_MEAN
    #define WIN32_LEAN_AND_MEAN
  #endif
  #include <windows.h>
#elif defined(__EMSCRIPTEN__)
  #include <emscripten.h>
#else
  #include <cerrno>
  #include <fcntl.h>
  #include <sys/mman.h>
  #include <sys/stat.h>
  #include <unistd.h>
  #ifdef __APPLE__
    #include <dlfcn.h>
  #endif
#endif

namespace gz
{
  namespace rendering
  {
    inline namespace GZ_RENDERING_VERSION_NAMESPACE {
    namespace remote
    {
      /// \brief Magic identifier for SensorBufferPoolHeader ("GZSB").
      static constexpr uint32_t kSensorRingMagic = 0x475A5342u;

      /// \brief Binary layout version of SensorBufferPoolHeader.
      static constexpr uint32_t kSensorRingVersion = 1u;

      /// \brief Number of pre-allocated slots per sensor buffer pool.
      /// 4 slots allow concurrent writer + latest + gz-rendering sensor +
      /// downstream rosidl_buffer consumer without overwriting active frames.
      static constexpr uint32_t kSensorRingSlots = 4u;

      /// \brief Sentinel slot index indicating no frame published yet.
      static constexpr uint32_t kSensorRingSlotNone = kSensorRingSlots;

      /// \brief Page-aligned offset granularity for ring slots (16 KiB matches
      /// Apple Silicon VM page size and is a multiple of 4 KiB x86/Linux pages,
      /// enabling zero-copy Metal newBufferWithBytesNoCopy and mmap views).
      static constexpr uint64_t kSensorRingSlotAlign = 16384u;

      /// \brief SIMD/cache-line alignment for sub-planes packed inside a slot
      /// (e.g., RGB + Depth planes inside one RGB-D sensor slot).
      static constexpr uint64_t kSensorRingPlaneAlign = 64u;

      /// \brief Shared lock-free pool header at byte offset 0 of every
      /// PosixShmRing and IosurfaceRing sensor pool (exact 256-byte C ABI
      /// shared byte-for-byte with Rust bevy_renderer/src/sensor_ring.rs).
      struct alignas(64) SensorBufferPoolHeader
      {
        uint32_t magic;                                    // offset   0
        uint32_t version;                                  // offset   4
        uint32_t pool_id;                                  // offset   8
        uint32_t generation;                               // offset  12
        uint32_t buffer_kind;                              // offset  16 (BufferKind)
        uint32_t slot_count;                               // offset  20 (== 4)
        uint64_t slot_size_bytes;                          // offset  24 (16KiB-aligned)
        uint64_t total_bytes;                              // offset  32
        std::atomic<uint32_t> latest_slot;                 // offset  40 (0..3 or 4=none)
        std::atomic<uint32_t> overwrite_count;             // offset  44 (diagnostics)
        uint32_t iosurface_id;                             // offset  48 (macOS IOSurfaceID)
        uint32_t reserved0;                                // offset  52
        uint64_t reserved1;                                // offset  56
        // --- Cache line 1 (offset 64) ---
        std::atomic<uint32_t> slot_pin_count[kSensorRingSlots];  // offset  64..79
        std::atomic<uint32_t> slot_writing[kSensorRingSlots];    // offset  80..95
        std::atomic<uint64_t> slot_frame_seq[kSensorRingSlots];  // offset  96..127
        // --- Cache line 2 (offset 128) ---
        uint64_t slot_offsets[kSensorRingSlots];           // offset 128..159
        uint8_t reserved2[96];                             // offset 160..255
      };

      static_assert(sizeof(SensorBufferPoolHeader) == 256u,
                    "SensorBufferPoolHeader must be exactly 256 bytes");
      static_assert(offsetof(SensorBufferPoolHeader, latest_slot) == 40u,
                    "latest_slot offset mismatch");
      static_assert(offsetof(SensorBufferPoolHeader, iosurface_id) == 48u,
                    "iosurface_id offset mismatch");
      static_assert(offsetof(SensorBufferPoolHeader, slot_pin_count) == 64u,
                    "slot_pin_count offset mismatch");
      static_assert(offsetof(SensorBufferPoolHeader, slot_writing) == 80u,
                    "slot_writing offset mismatch");
      static_assert(offsetof(SensorBufferPoolHeader, slot_frame_seq) == 96u,
                    "slot_frame_seq offset mismatch");
      static_assert(offsetof(SensorBufferPoolHeader, slot_offsets) == 128u,
                    "slot_offsets offset mismatch");
      static_assert(std::atomic<uint32_t>::is_always_lock_free,
                    "SensorBufferPoolHeader requires lock-free 32-bit atomics");
      static_assert(std::atomic<uint64_t>::is_always_lock_free,
                    "SensorBufferPoolHeader requires lock-free 64-bit atomics");

      /// \brief Align a byte offset or size up to a power-of-two boundary.
      inline constexpr uint64_t AlignSensorBytes(uint64_t _val, uint64_t _align)
      {
        return (_val + (_align - 1u)) & ~(_align - 1u);
      }

      /// \brief Align a sub-plane offset inside a slot to 64 bytes.
      inline constexpr uint64_t AlignSensorPlaneOffset(uint64_t _offset)
      {
        return AlignSensorBytes(_offset, kSensorRingPlaneAlign);
      }

      /// \brief Borrowed view of a pinned zero-copy sensor plane in an
      /// external IOSurface or POSIX SHM ring slot.
      struct SensorBufferView
      {
        const uint8_t *data = nullptr;
        uint64_t byte_length = 0;
        uint32_t width = 0;
        uint32_t height = 0;
        uint32_t stride_bytes = 0;
        uint32_t pixel_format = 0;
        uint32_t slot_index = kSensorRingSlotNone;
        uint64_t frame_seq = 0;
        BufferKind kind = BufferKind::InlineCpu;
        uint32_t iosurface_id = 0;
        void *native_handle = nullptr;  // macOS IOSurfaceRef (valid while pinned)
        ExternalBufferDescriptor descriptor;
      };

      namespace detail
      {
        inline uint32_t SensorRingHash32(std::string_view _s)
        {
          uint32_t h = 2166136261u;
          for (unsigned char c : _s)
          {
            h ^= static_cast<uint32_t>(c);
            h *= 16777619u;
          }
          return h;
        }

        inline std::string NormalizeSensorShmName(const std::string &_name)
        {
          std::string out;
          out.reserve(_name.size() + 1);
          out.push_back('/');
          for (char c : _name)
          {
            if (c == '/')
              continue;
            if ((c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') ||
                (c >= '0' && c <= '9') || c == '_' || c == '-')
            {
              out.push_back(c);
            }
            else
            {
              out.push_back('_');
            }
          }
          if (out.size() > 30)
          {
            std::ostringstream oss;
            oss << "/gz_sb_" << std::hex << std::setw(8) << std::setfill('0')
                << SensorRingHash32(_name);
            return oss.str();
          }
          return out;
        }

        inline std::string NormalizeSensorWinShmName(const std::string &_name)
        {
          std::string base = NormalizeSensorShmName(_name);
          if (!base.empty() && base[0] == '/')
            base.erase(base.begin());
          return "Local\\" + base;
        }

#ifdef __APPLE__
        /// \brief Dynamically-loaded macOS IOSurface + CoreFoundation C API.
        /// Uses dlopen so header-only consumers (e.g. gz_blender_bridge,
        /// RemoteOgre2Server, gz-sim, ros_gz) require zero extra link flags.
        struct MacIosurfaceApi
        {
          using CFAllocatorRef = const void *;
          using CFDictionaryRef = const void *;
          using CFMutableDictionaryRef = void *;
          using CFNumberRef = const void *;
          using CFTypeRef = const void *;
          using IOSurfaceRef = void *;

          static constexpr int kCFNumberSInt64Type = 4;
          static constexpr uint32_t kIOSurfaceLockReadOnly = 0x00000001u;
          static constexpr uint32_t kIOSurfaceLockAvoidSync = 0x00000002u;

          bool available = false;

          CFMutableDictionaryRef (*CFDictionaryCreateMutable)(
              CFAllocatorRef, long, const void *, const void *) = nullptr;
          void (*CFDictionarySetValue)(
              CFMutableDictionaryRef, const void *, const void *) = nullptr;
          CFNumberRef (*CFNumberCreate)(
              CFAllocatorRef, int, const void *) = nullptr;
          void (*CFRelease)(CFTypeRef) = nullptr;

          const void *kCFTypeDictionaryKeyCallBacks = nullptr;
          const void *kCFTypeDictionaryValueCallBacks = nullptr;
          const void *kCFBooleanTrue = nullptr;

          IOSurfaceRef (*IOSurfaceCreate)(CFDictionaryRef) = nullptr;
          IOSurfaceRef (*IOSurfaceLookup)(uint32_t) = nullptr;
          uint32_t (*IOSurfaceGetID)(IOSurfaceRef) = nullptr;
          void *(*IOSurfaceGetBaseAddress)(IOSurfaceRef) = nullptr;
          size_t (*IOSurfaceGetAllocSize)(IOSurfaceRef) = nullptr;
          int (*IOSurfaceLock)(IOSurfaceRef, uint32_t, uint32_t *) = nullptr;
          int (*IOSurfaceUnlock)(IOSurfaceRef, uint32_t, uint32_t *) = nullptr;

          const void *kIOSurfaceWidth = nullptr;
          const void *kIOSurfaceHeight = nullptr;
          const void *kIOSurfaceBytesPerElement = nullptr;
          const void *kIOSurfaceBytesPerRow = nullptr;
          const void *kIOSurfaceAllocSize = nullptr;
          const void *kIOSurfaceIsGlobal = nullptr;

          static const MacIosurfaceApi &Get()
          {
            static const MacIosurfaceApi kInst = Load();
            return kInst;
          }

          static MacIosurfaceApi Load()
          {
            MacIosurfaceApi api;
            void *cf = dlopen(
                "/System/Library/Frameworks/CoreFoundation.framework/CoreFoundation",
                RTLD_LAZY | RTLD_LOCAL);
            void *io = dlopen(
                "/System/Library/Frameworks/IOSurface.framework/IOSurface",
                RTLD_LAZY | RTLD_LOCAL);
            if (!cf || !io)
              return api;

            auto loadFn = [](void *_lib, const char *_sym, auto &_out) -> bool
            {
              void *p = dlsym(_lib, _sym);
              if (!p)
                return false;
              std::memcpy(&_out, &p, sizeof(p));
              return true;
            };
            auto loadPtrVal = [](void *_lib, const char *_sym,
                                 const void *&_out) -> bool
            {
              void *p = dlsym(_lib, _sym);
              if (!p)
                return false;
              _out = *reinterpret_cast<const void *const *>(p);
              return _out != nullptr;
            };

            api.kCFTypeDictionaryKeyCallBacks =
                dlsym(cf, "kCFTypeDictionaryKeyCallBacks");
            api.kCFTypeDictionaryValueCallBacks =
                dlsym(cf, "kCFTypeDictionaryValueCallBacks");

            const bool ok =
                api.kCFTypeDictionaryKeyCallBacks != nullptr &&
                api.kCFTypeDictionaryValueCallBacks != nullptr &&
                loadPtrVal(cf, "kCFBooleanTrue", api.kCFBooleanTrue) &&
                loadFn(cf, "CFDictionaryCreateMutable",
                       api.CFDictionaryCreateMutable) &&
                loadFn(cf, "CFDictionarySetValue", api.CFDictionarySetValue) &&
                loadFn(cf, "CFNumberCreate", api.CFNumberCreate) &&
                loadFn(cf, "CFRelease", api.CFRelease) &&
                loadFn(io, "IOSurfaceCreate", api.IOSurfaceCreate) &&
                loadFn(io, "IOSurfaceLookup", api.IOSurfaceLookup) &&
                loadFn(io, "IOSurfaceGetID", api.IOSurfaceGetID) &&
                loadFn(io, "IOSurfaceGetBaseAddress",
                       api.IOSurfaceGetBaseAddress) &&
                loadFn(io, "IOSurfaceGetAllocSize",
                       api.IOSurfaceGetAllocSize) &&
                loadFn(io, "IOSurfaceLock", api.IOSurfaceLock) &&
                loadFn(io, "IOSurfaceUnlock", api.IOSurfaceUnlock) &&
                loadPtrVal(io, "kIOSurfaceWidth", api.kIOSurfaceWidth) &&
                loadPtrVal(io, "kIOSurfaceHeight", api.kIOSurfaceHeight) &&
                loadPtrVal(io, "kIOSurfaceBytesPerElement",
                           api.kIOSurfaceBytesPerElement) &&
                loadPtrVal(io, "kIOSurfaceBytesPerRow",
                           api.kIOSurfaceBytesPerRow) &&
                loadPtrVal(io, "kIOSurfaceAllocSize", api.kIOSurfaceAllocSize) &&
                loadPtrVal(io, "kIOSurfaceIsGlobal", api.kIOSurfaceIsGlobal);

            api.available = ok;
            return api;
          }

          IOSurfaceRef CreateLinearGlobalSurface(
              uint64_t _totalBytes, uint64_t &_outAllocBytes) const
          {
            _outAllocBytes = 0;
            if (!this->available || _totalBytes == 0)
              return nullptr;

            // Tile as 4096-byte rows (up to 64 MiB) or 16384-byte rows (up to
            // 256 MiB) to stay within macOS kIOSurfaceWidth/Height limits.
            const uint64_t width =
                (_totalBytes <= 64ull * 1024ull * 1024ull) ? 4096ull : 16384ull;
            const uint64_t height = (_totalBytes + width - 1ull) / width;
            if (height == 0 || height > 16384ull)
              return nullptr;
            const uint64_t allocBytes = width * height;

            CFMutableDictionaryRef dict = this->CFDictionaryCreateMutable(
                nullptr, 8, this->kCFTypeDictionaryKeyCallBacks,
                this->kCFTypeDictionaryValueCallBacks);
            if (!dict)
              return nullptr;

            auto putI64 = [&](const void *_key, int64_t _val)
            {
              CFNumberRef num =
                  this->CFNumberCreate(nullptr, kCFNumberSInt64Type, &_val);
              if (num)
              {
                this->CFDictionarySetValue(dict, _key, num);
                this->CFRelease(num);
              }
            };

            putI64(this->kIOSurfaceWidth, static_cast<int64_t>(width));
            putI64(this->kIOSurfaceHeight, static_cast<int64_t>(height));
            putI64(this->kIOSurfaceBytesPerElement, 1);
            putI64(this->kIOSurfaceBytesPerRow, static_cast<int64_t>(width));
            putI64(this->kIOSurfaceAllocSize, static_cast<int64_t>(allocBytes));
            this->CFDictionarySetValue(
                dict, this->kIOSurfaceIsGlobal, this->kCFBooleanTrue);

            IOSurfaceRef surf = this->IOSurfaceCreate(dict);
            this->CFRelease(dict);
            if (!surf)
              return nullptr;

            _outAllocBytes = static_cast<uint64_t>(this->IOSurfaceGetAllocSize(surf));
            if (_outAllocBytes < _totalBytes)
            {
              this->CFRelease(surf);
              _outAllocBytes = 0;
              return nullptr;
            }
            return surf;
          }
        };
#endif
      }  // namespace detail

      /// \brief Construct a cross-platform POSIX SHM sensor pool name safe for
      /// macOS (<= 30 bytes including leading '/'), Linux, and Windows.
      inline std::string MakeShmSensorName(
          const std::string &_session,
          uint64_t _sensorId,
          uint32_t _generation)
      {
        std::ostringstream oss;
        oss << "/gz_sb_" << std::hex << std::setw(8) << std::setfill('0')
            << detail::SensorRingHash32(
                   _session.empty() ? std::string_view("default")
                                    : std::string_view(_session))
            << "_" << std::dec << (_sensorId % 100000ull)
            << "_" << (_generation % 10000u);
        return oss.str();
      }

      /// \brief Format an InProcHeap sensor pool_name
      /// ("inproc:<pool_id>:<byte_size>").
      inline std::string MakeInProcPoolName(
          uint64_t _inprocPoolId, uint64_t _byteSize)
      {
        return "inproc:" + std::to_string(_inprocPoolId) + ":" +
               std::to_string(_byteSize);
      }

      /// \brief Strictly parse an InProcHeap sensor pool_name
      /// ("inproc:<pool_id>:<byte_size>"). Validates non-zero pool_id and
      /// minimum header size.
      inline bool ParseInProcPoolName(
          std::string_view _poolName,
          uint64_t &_outPoolId,
          uint64_t &_outSize)
      {
        if (_poolName.size() < 10u || _poolName.substr(0, 7) != "inproc:")
          return false;
        const size_t colon = _poolName.find(':', 7u);
        if (colon == std::string_view::npos || colon == 7u ||
            colon + 1u >= _poolName.size())
        {
          return false;
        }
        auto parseU64 = [](std::string_view _tok, uint64_t &_val) -> bool
        {
          if (_tok.empty())
            return false;
          uint64_t acc = 0;
          constexpr uint64_t kMax = std::numeric_limits<uint64_t>::max();
          for (char c : _tok)
          {
            if (c < '0' || c > '9')
              return false;
            const uint64_t digit = static_cast<uint64_t>(c - '0');
            if (acc > (kMax - digit) / 10ull)
              return false;
            acc = acc * 10ull + digit;
          }
          _val = acc;
          return true;
        };
        uint64_t pid = 0;
        uint64_t sz = 0;
        if (!parseU64(_poolName.substr(7u, colon - 7u), pid) ||
            !parseU64(_poolName.substr(colon + 1u), sz))
        {
          return false;
        }
        if (pid == 0u || sz < sizeof(SensorBufferPoolHeader))
          return false;
        _outPoolId = pid;
        _outSize = sz;
        return true;
      }

      /// \brief Format a SharedArrayBuffer sensor sub-ring pool_name
      /// ("sab:<pool_byte_offset>:<pool_byte_size>").
      inline std::string MakeSabPoolName(
          uint64_t _byteOffset, uint64_t _byteSize)
      {
        return "sab:" + std::to_string(_byteOffset) + ":" +
               std::to_string(_byteSize);
      }

      /// \brief Strictly parse a SharedArrayBuffer sensor sub-ring pool_name
      /// ("sab:<pool_byte_offset>:<pool_byte_size>"). Validates 256-byte offset
      /// alignment and minimum header size.
      inline bool ParseSabPoolName(
          std::string_view _poolName,
          uint64_t &_outOffset,
          uint64_t &_outSize)
      {
        if (_poolName.size() < 7u || _poolName.substr(0, 4) != "sab:")
          return false;
        const size_t colon = _poolName.find(':', 4u);
        if (colon == std::string_view::npos || colon == 4u ||
            colon + 1u >= _poolName.size())
        {
          return false;
        }
        auto parseU64 = [](std::string_view _tok, uint64_t &_val) -> bool
        {
          if (_tok.empty())
            return false;
          uint64_t acc = 0;
          constexpr uint64_t kMax = std::numeric_limits<uint64_t>::max();
          for (char c : _tok)
          {
            if (c < '0' || c > '9')
              return false;
            const uint64_t digit = static_cast<uint64_t>(c - '0');
            if (acc > (kMax - digit) / 10ull)
              return false;
            acc = acc * 10ull + digit;
          }
          _val = acc;
          return true;
        };
        uint64_t off = 0;
        uint64_t sz = 0;
        if (!parseU64(_poolName.substr(4u, colon - 4u), off) ||
            !parseU64(_poolName.substr(colon + 1u), sz))
        {
          return false;
        }
        if ((off & 255ull) != 0ull || sz < sizeof(SensorBufferPoolHeader))
          return false;
        if (off > std::numeric_limits<uint64_t>::max() - sz)
          return false;
        _outOffset = off;
        _outSize = sz;
        return true;
      }

#ifndef __EMSCRIPTEN__
      namespace detail
      {
        struct NativeSabSensorSlab
        {
          std::mutex mtx;
          uint8_t *base = nullptr;
          size_t bytes = 0;
        };

        inline NativeSabSensorSlab &GetNativeSabSensorSlab()
        {
          static NativeSabSensorSlab slab;
          return slab;
        }
      }  // namespace detail

      /// \brief Register a caller-owned in-memory slab simulating browser
      /// `sab_sensor_pool` for native C++ unit/stress tests of
      /// BufferKind::SharedArrayBuffer. Pass (nullptr, 0) to clear.
      inline void SetNativeSabSensorPoolSlab(uint8_t *_base, size_t _bytes)
      {
        auto &slab = detail::GetNativeSabSensorSlab();
        std::lock_guard<std::mutex> lk(slab.mtx);
        slab.base = _base;
        slab.bytes = _bytes;
      }
#endif

      /// \brief Resolve preferred external sensor buffer kind from
      /// GZ_RENDERING_REMOTE_SENSOR_BUFFER ("auto" | "iosurface" | "shm" | "sab" | "inline").
      /// Defaults to SharedArrayBuffer on Emscripten, IosurfaceRing on macOS
      /// (falling back to PosixShmRing if unavailable), and PosixShmRing on
      /// Linux/Windows.
      inline BufferKind PreferredSensorBufferKind()
      {
        if (const char *env = std::getenv("GZ_RENDERING_REMOTE_SENSOR_BUFFER"))
        {
          std::string v(env);
          std::transform(v.begin(), v.end(), v.begin(),
              [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
          if (v == "inline" || v == "off" || v == "0")
            return BufferKind::InlineCpu;
          if (v == "inproc" || v == "inproc_heap")
            return BufferKind::InProcHeap;
          if (v == "sab" || v == "shared_array_buffer")
            return BufferKind::SharedArrayBuffer;
          if (v == "shm" || v == "posix" || v == "posix_shm")
            return BufferKind::PosixShmRing;
          if (v == "iosurface" || v == "metal")
          {
#ifdef __APPLE__
            return detail::MacIosurfaceApi::Get().available
                ? BufferKind::IosurfaceRing
                : BufferKind::PosixShmRing;
#else
            return BufferKind::PosixShmRing;
#endif
          }
        }
#ifdef __EMSCRIPTEN__
        return BufferKind::SharedArrayBuffer;
#elif defined(__APPLE__)
        return detail::MacIosurfaceApi::Get().available
            ? BufferKind::IosurfaceRing
            : BufferKind::PosixShmRing;
#else
        return BufferKind::PosixShmRing;
#endif
      }

      /// \brief Producer side of a pre-allocated 4-slot external sensor buffer
      /// pool (macOS unified GPU+CPU IosurfaceRing or universal PosixShmRing).
      class SensorBufferPoolWriter
      {
        public: SensorBufferPoolWriter() = default;
        public: ~SensorBufferPoolWriter() { this->Close(true); }

        public: SensorBufferPoolWriter(const SensorBufferPoolWriter &) = delete;
        public: SensorBufferPoolWriter &operator=(
                    const SensorBufferPoolWriter &) = delete;

        /// \brief Create a 4-slot sensor pool where each slot holds at least
        /// _minSlotBytes bytes (rounded up to kSensorRingSlotAlign = 16 KiB).
        /// Falls back automatically from IosurfaceRing/DmaBufRing to
        /// PosixShmRing when unavailable.
        public: bool Create(
            uint32_t _poolId,
            uint64_t _minSlotBytes,
            const std::string &_shmName,
            uint32_t _generation = 1u,
            BufferKind _preferredKind = PreferredSensorBufferKind(),
            const gz_inproc_api_t *_inprocApi = nullptr)
        {
          this->Close(true);
          if (_minSlotBytes == 0 || _preferredKind == BufferKind::InlineCpu)
            return false;

          const uint64_t headerRegion = kSensorRingSlotAlign;
          const uint64_t slotBytes =
              AlignSensorBytes(_minSlotBytes, kSensorRingSlotAlign);
          const uint64_t totalBytes =
              headerRegion + slotBytes * static_cast<uint64_t>(kSensorRingSlots);

          BufferKind actualKind = _preferredKind;
          if (actualKind == BufferKind::DmaBufRing ||
              actualKind == BufferKind::CudaIpcRing)
          {
            actualKind = BufferKind::PosixShmRing;
          }

          if (actualKind == BufferKind::InProcHeap)
          {
            const gz_inproc_api_t *ipApi = ResolveInProcApi(_inprocApi);
            if (!ipApi || !ipApi->alloc_inproc_pool ||
                !ipApi->release_inproc_pool)
            {
              return false;
            }
            uint64_t ipPoolId = 0;
            void *ptr = nullptr;
            if (!ipApi->alloc_inproc_pool(
                    static_cast<size_t>(totalBytes), &ipPoolId, &ptr) ||
                !ptr || ipPoolId == 0u)
            {
              return false;
            }
            this->base_ = static_cast<uint8_t *>(ptr);
            this->mappedBytes_ = static_cast<size_t>(totalBytes);
            this->ownsMapping_ = false;
            this->inprocPoolId_ = ipPoolId;
            this->inprocApi_ = ipApi;
            this->kind_ = BufferKind::InProcHeap;
            this->iosurfaceId_ = 0;
            this->poolName_ = MakeInProcPoolName(ipPoolId, totalBytes);
            this->InitHeader(_poolId, _generation, this->kind_,
                             slotBytes, totalBytes, 0u, headerRegion);
            return true;
          }

#ifdef __APPLE__
          if (actualKind == BufferKind::IosurfaceRing)
          {
            const auto &api = detail::MacIosurfaceApi::Get();
            uint64_t allocBytes = 0;
            void *surf = api.CreateLinearGlobalSurface(totalBytes, allocBytes);
            if (surf)
            {
              // Initial lock/unlock ensures virtual mapping is resident.
              api.IOSurfaceLock(surf, 0, nullptr);
              void *basePtr = api.IOSurfaceGetBaseAddress(surf);
              const uint32_t sid = api.IOSurfaceGetID(surf);
              api.IOSurfaceUnlock(surf, 0, nullptr);
              if (basePtr && sid != 0)
              {
                this->iosurface_ = surf;
                this->iosurfaceId_ = sid;
                this->base_ = static_cast<uint8_t *>(basePtr);
                this->mappedBytes_ = static_cast<size_t>(allocBytes);
                this->kind_ = BufferKind::IosurfaceRing;
                this->poolName_.clear();
                this->InitHeader(_poolId, _generation, this->kind_,
                                 slotBytes, totalBytes, sid);
                return true;
              }
              api.CFRelease(surf);
            }
            // Fall back cleanly to PosixShmRing if IOSurface creation failed.
            actualKind = BufferKind::PosixShmRing;
          }
#else
          if (actualKind == BufferKind::IosurfaceRing)
            actualKind = BufferKind::PosixShmRing;
#endif

          if (_shmName.empty())
            return false;

#ifdef __EMSCRIPTEN__
          (void)_poolId;
          (void)_generation;
          (void)headerRegion;
          (void)slotBytes;
          (void)totalBytes;
          return false;
#elif defined(_WIN32)
          const std::string winName =
              detail::NormalizeSensorWinShmName(_shmName);
          HANDLE mapping = CreateFileMappingA(
              INVALID_HANDLE_VALUE, nullptr, PAGE_READWRITE,
              static_cast<DWORD>((totalBytes >> 32) & 0xFFFFFFFFu),
              static_cast<DWORD>(totalBytes & 0xFFFFFFFFu),
              winName.c_str());
          if (!mapping)
            return false;
          void *ptr = MapViewOfFile(
              mapping, FILE_MAP_ALL_ACCESS, 0, 0, static_cast<SIZE_T>(totalBytes));
          if (!ptr)
          {
            CloseHandle(mapping);
            return false;
          }
          this->handle_ = mapping;
          this->poolName_ = detail::NormalizeSensorShmName(_shmName);
#else
          const std::string posixName =
              detail::NormalizeSensorShmName(_shmName);
          shm_unlink(posixName.c_str());
          int fd = shm_open(posixName.c_str(), O_CREAT | O_EXCL | O_RDWR, 0600);
          if (fd < 0 && errno == EEXIST)
          {
            shm_unlink(posixName.c_str());
            fd = shm_open(posixName.c_str(), O_CREAT | O_RDWR, 0600);
          }
          if (fd < 0)
            return false;
          if (ftruncate(fd, static_cast<off_t>(totalBytes)) != 0)
          {
            ::close(fd);
            shm_unlink(posixName.c_str());
            return false;
          }
          void *ptr = mmap(nullptr, static_cast<size_t>(totalBytes),
                           PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
          if (ptr == MAP_FAILED)
          {
            ::close(fd);
            shm_unlink(posixName.c_str());
            return false;
          }
          this->fd_ = fd;
          this->poolName_ = posixName;
#endif
#ifndef __EMSCRIPTEN__
          this->base_ = static_cast<uint8_t *>(ptr);
          this->mappedBytes_ = static_cast<size_t>(totalBytes);
          this->ownsMapping_ = true;
          this->kind_ = BufferKind::PosixShmRing;
          this->iosurfaceId_ = 0;
          this->InitHeader(_poolId, _generation, this->kind_,
                           slotBytes, totalBytes, 0u, headerRegion);
          return true;
#endif
        }

        /// \brief Initialize a 4-slot BufferKind::SharedArrayBuffer sub-ring
        /// inside a caller-owned flat slab at _poolOffset (256-byte aligned),
        /// using the exact 256-byte header + 64-byte aligned slots layout
        /// shared with browser `sab_sensor_pool` (Bevy Wasm producer).
        public: bool CreateInSlab(
            uint8_t *_slabBase,
            size_t _slabBytes,
            uint64_t _poolOffset,
            uint32_t _poolId,
            uint64_t _minSlotBytes,
            uint32_t _generation = 1u)
        {
          this->Close(true);
          if (!_slabBase || _minSlotBytes == 0 || (_poolOffset & 255ull) != 0ull)
            return false;
          const uint64_t headerRegion = sizeof(SensorBufferPoolHeader);
          const uint64_t slotBytes =
              AlignSensorBytes(_minSlotBytes, kSensorRingPlaneAlign);
          const uint64_t totalBytes =
              headerRegion + slotBytes * static_cast<uint64_t>(kSensorRingSlots);
          if (_poolOffset > _slabBytes || totalBytes > _slabBytes - _poolOffset)
            return false;

          this->base_ = _slabBase + _poolOffset;
          this->mappedBytes_ = static_cast<size_t>(totalBytes);
          this->ownsMapping_ = false;
          this->kind_ = BufferKind::SharedArrayBuffer;
          this->iosurfaceId_ = 0;
          this->poolName_ = MakeSabPoolName(_poolOffset, totalBytes);
          this->InitHeader(_poolId, _generation, this->kind_,
                           slotBytes, totalBytes, 0u, headerRegion);
          return true;
        }

        public: void Close(bool _unlink = true)
        {
#ifdef __APPLE__
          if (this->iosurface_)
          {
            const auto &api = detail::MacIosurfaceApi::Get();
            if (this->surfaceLocked_ && api.available)
            {
              api.IOSurfaceUnlock(
                  this->iosurface_,
                  detail::MacIosurfaceApi::kIOSurfaceLockAvoidSync, nullptr);
              this->surfaceLocked_ = false;
            }
            if (api.available)
              api.CFRelease(this->iosurface_);
            this->iosurface_ = nullptr;
            this->iosurfaceId_ = 0;
            this->base_ = nullptr;
            this->mappedBytes_ = 0;
          }
#endif
          if (this->inprocPoolId_ != 0u && this->inprocApi_ &&
              this->inprocApi_->release_inproc_pool)
          {
            this->inprocApi_->release_inproc_pool(this->inprocPoolId_);
            this->inprocPoolId_ = 0u;
            this->inprocApi_ = nullptr;
            this->base_ = nullptr;
            this->mappedBytes_ = 0;
          }
          if (this->base_)
          {
            if (this->ownsMapping_)
            {
#ifdef _WIN32
              UnmapViewOfFile(this->base_);
#elif !defined(__EMSCRIPTEN__)
              munmap(this->base_, this->mappedBytes_);
#endif
            }
            this->base_ = nullptr;
            this->mappedBytes_ = 0;
          }
#ifdef _WIN32
          if (this->handle_)
          {
            CloseHandle(this->handle_);
            this->handle_ = nullptr;
          }
          (void)_unlink;
#elif !defined(__EMSCRIPTEN__)
          if (this->fd_ >= 0)
          {
            ::close(this->fd_);
            this->fd_ = -1;
          }
          if (_unlink && this->ownsMapping_ && !this->poolName_.empty())
            shm_unlink(this->poolName_.c_str());
#else
          (void)_unlink;
#endif
          this->ownsMapping_ = false;
          this->inprocPoolId_ = 0u;
          this->inprocApi_ = nullptr;
          this->poolName_.clear();
          this->kind_ = BufferKind::InlineCpu;
          this->poolId_ = 0;
          this->generation_ = 0;
          this->slotSizeBytes_ = 0;
          this->lastWrittenSlot_ = kSensorRingSlotNone;
          this->nextFrameSeq_ = 0;
        }

        public: bool IsOpen() const { return this->base_ != nullptr; }
        public: BufferKind Kind() const { return this->kind_; }
        public: uint32_t PoolId() const { return this->poolId_; }
        public: uint32_t Generation() const { return this->generation_; }
        public: uint32_t IosurfaceId() const { return this->iosurfaceId_; }
        public: uint64_t InProcPoolId() const { return this->inprocPoolId_; }
        public: size_t MappedBytes() const { return this->mappedBytes_; }
        public: void *IosurfaceRef() const
        {
#ifdef __APPLE__
          return this->iosurface_;
#else
          return nullptr;
#endif
        }
        public: const std::string &PoolName() const { return this->poolName_; }
        public: uint64_t SlotSizeBytes() const { return this->slotSizeBytes_; }
        public: uint8_t *BasePtr() const { return this->base_; }
        public: SensorBufferPoolHeader *Header() const
        {
          return reinterpret_cast<SensorBufferPoolHeader *>(this->base_);
        }

        /// \brief Lock-free acquire of an unpinned, non-latest write slot.
        /// Returns 16 KiB-aligned pointer to slot base, or nullptr if closed.
        public: uint8_t *BeginWrite(uint32_t &_outSlot)
        {
          if (!this->base_)
            return nullptr;

          auto *hdr = this->Header();
          const uint32_t latest =
              hdr->latest_slot.load(std::memory_order_seq_cst);
          const uint32_t start = (this->lastWrittenSlot_ < kSensorRingSlots)
              ? ((this->lastWrittenSlot_ + 1u) % kSensorRingSlots)
              : 0u;

          uint32_t chosen = kSensorRingSlotNone;
          for (uint32_t step = 0; step < kSensorRingSlots; ++step)
          {
            const uint32_t s = (start + step) % kSensorRingSlots;
            if (s == latest)
              continue;
            // Fast pre-check avoids perturbing slot_writing on pinned slots.
            if (hdr->slot_pin_count[s].load(std::memory_order_acquire) != 0u)
              continue;
            // Dekker W1/W2: advertise writing, then re-verify pin count.
            hdr->slot_writing[s].store(1u, std::memory_order_seq_cst);
            if (hdr->slot_pin_count[s].load(std::memory_order_seq_cst) == 0u)
            {
              chosen = s;
              break;
            }
            hdr->slot_writing[s].store(0u, std::memory_order_release);
          }

          if (chosen == kSensorRingSlotNone)
          {
            // All 3 non-latest slots are pinned (e.g. crashed external reader);
            // fall back cleanly so the renderer never deadlocks.
            chosen = (latest < kSensorRingSlots)
                ? ((latest + 1u) % kSensorRingSlots)
                : 0u;
            hdr->slot_writing[chosen].store(1u, std::memory_order_seq_cst);
            hdr->overwrite_count.fetch_add(1u, std::memory_order_relaxed);
          }

#ifdef __APPLE__
          if (this->kind_ == BufferKind::IosurfaceRing && this->iosurface_)
          {
            const auto &api = detail::MacIosurfaceApi::Get();
            if (api.available)
            {
              api.IOSurfaceLock(
                  this->iosurface_,
                  detail::MacIosurfaceApi::kIOSurfaceLockAvoidSync, nullptr);
              this->surfaceLocked_ = true;
            }
          }
#endif
          _outSlot = chosen;
          return this->base_ + hdr->slot_offsets[chosen];
        }

        /// \brief Publish a completed slot and return its monotonic frame_seq.
        public: uint64_t EndWrite(uint32_t _slot, uint64_t _frameSeq = 0)
        {
          if (!this->base_ || _slot >= kSensorRingSlots)
            return 0;

          const uint64_t seq = (_frameSeq > 0) ? _frameSeq : (++this->nextFrameSeq_);
          if (seq > this->nextFrameSeq_)
            this->nextFrameSeq_ = seq;

#ifdef __APPLE__
          if (this->kind_ == BufferKind::IosurfaceRing && this->iosurface_ &&
              this->surfaceLocked_)
          {
            const auto &api = detail::MacIosurfaceApi::Get();
            if (api.available)
            {
              api.IOSurfaceUnlock(
                  this->iosurface_,
                  detail::MacIosurfaceApi::kIOSurfaceLockAvoidSync, nullptr);
            }
            this->surfaceLocked_ = false;
          }
#endif
          auto *hdr = this->Header();
          hdr->slot_frame_seq[_slot].store(seq, std::memory_order_release);
          hdr->slot_writing[_slot].store(0u, std::memory_order_release);
          hdr->latest_slot.store(_slot, std::memory_order_seq_cst);
          this->lastWrittenSlot_ = _slot;
          return seq;
        }

        /// \brief Build an ExternalBufferDescriptor for a plane written at
        /// _planeOffsetInSlot inside _slot.
        public: ExternalBufferDescriptor MakeDescriptor(
            uint32_t _slot,
            uint64_t _frameSeq,
            uint64_t _planeOffsetInSlot,
            uint64_t _byteLength,
            uint32_t _width,
            uint32_t _height,
            uint32_t _strideBytes,
            uint32_t _pixelFormat) const
        {
          ExternalBufferDescriptor d;
          if (!this->base_ || _slot >= kSensorRingSlots || _byteLength == 0)
            return d;
          const auto *hdr = this->Header();
          d.kind = this->kind_;
          d.pool_id = this->poolId_;
          d.slot_index = _slot;
          d.generation = this->generation_;
          d.frame_seq = _frameSeq;
          d.byte_offset = hdr->slot_offsets[_slot] + _planeOffsetInSlot;
          d.byte_length = _byteLength;
          d.width = _width;
          d.height = _height;
          d.stride_bytes = _strideBytes;
          d.pixel_format = _pixelFormat;
          d.iosurface_id = this->iosurfaceId_;
          d.dma_buf_fd = -1;
          d.sync_timeline_val = _frameSeq;
          d.pool_name = this->poolName_;
          return d;
        }

        private: void InitHeader(
            uint32_t _poolId,
            uint32_t _generation,
            BufferKind _kind,
            uint64_t _slotBytes,
            uint64_t _totalBytes,
            uint32_t _iosurfaceId,
            uint64_t _headerRegion = kSensorRingSlotAlign)
        {
          this->poolId_ = _poolId;
          this->generation_ = _generation;
          this->slotSizeBytes_ = _slotBytes;
          this->lastWrittenSlot_ = kSensorRingSlotNone;
          this->nextFrameSeq_ = 0;

          auto *hdr = new (this->base_) SensorBufferPoolHeader();
          std::memset(hdr->reserved2, 0, sizeof(hdr->reserved2));
          hdr->magic = kSensorRingMagic;
          hdr->version = kSensorRingVersion;
          hdr->pool_id = _poolId;
          hdr->generation = _generation;
          hdr->buffer_kind = static_cast<uint32_t>(_kind);
          hdr->slot_count = kSensorRingSlots;
          hdr->slot_size_bytes = _slotBytes;
          hdr->total_bytes = _totalBytes;
          hdr->latest_slot.store(kSensorRingSlotNone, std::memory_order_relaxed);
          hdr->overwrite_count.store(0u, std::memory_order_relaxed);
          hdr->iosurface_id = _iosurfaceId;
          hdr->reserved0 = 0u;
          hdr->reserved1 = 0ull;
          for (uint32_t i = 0; i < kSensorRingSlots; ++i)
          {
            hdr->slot_pin_count[i].store(0u, std::memory_order_relaxed);
            hdr->slot_writing[i].store(0u, std::memory_order_relaxed);
            hdr->slot_frame_seq[i].store(0ull, std::memory_order_relaxed);
            hdr->slot_offsets[i] =
                _headerRegion + static_cast<uint64_t>(i) * _slotBytes;
          }
          std::atomic_thread_fence(std::memory_order_release);
        }

        private: uint8_t *base_ = nullptr;
        private: size_t mappedBytes_ = 0;
        private: bool ownsMapping_ = false;
        private: BufferKind kind_ = BufferKind::InlineCpu;
        private: uint32_t poolId_ = 0;
        private: uint32_t generation_ = 0;
        private: uint32_t iosurfaceId_ = 0;
        private: uint64_t slotSizeBytes_ = 0;
        private: std::string poolName_;
        private: uint32_t lastWrittenSlot_ = kSensorRingSlotNone;
        private: uint64_t nextFrameSeq_ = 0;
        private: uint64_t inprocPoolId_ = 0;
        private: const gz_inproc_api_t *inprocApi_ = nullptr;
#ifdef __APPLE__
        private: void *iosurface_ = nullptr;
        private: bool surfaceLocked_ = false;
#endif
#ifdef _WIN32
        private: HANDLE handle_ = nullptr;
#elif !defined(__EMSCRIPTEN__)
        private: int fd_ = -1;
#endif
      };

      /// \brief Consumer side of a pre-allocated 4-slot external sensor buffer
      /// pool. Mapped once per (pool_id, generation) and supports concurrent
      /// lock-free slot pinning across gz-rendering and rosidl_buffer consumers.
      class SensorBufferPoolReader
      {
        public: SensorBufferPoolReader() = default;
        public: ~SensorBufferPoolReader() { this->Close(); }

        public: SensorBufferPoolReader(const SensorBufferPoolReader &) = delete;
        public: SensorBufferPoolReader &operator=(
                    const SensorBufferPoolReader &) = delete;

        public: bool Open(
            const ExternalBufferDescriptor &_desc,
            const gz_inproc_api_t *_inprocApi = nullptr)
        {
          this->Close();
          if (!_desc.IsExternal())
            return false;

          if (_desc.kind == BufferKind::InProcHeap)
          {
            uint64_t ipPoolId = 0;
            uint64_t expectedSize = 0;
            if (!ParseInProcPoolName(_desc.pool_name, ipPoolId, expectedSize))
              return false;
            const gz_inproc_api_t *ipApi = ResolveInProcApi(_inprocApi);
            if (!ipApi || !ipApi->retain_inproc_pool ||
                !ipApi->release_inproc_pool)
            {
              return false;
            }
            void *ptr = nullptr;
            size_t allocBytes = 0;
            if (!ipApi->retain_inproc_pool(ipPoolId, &ptr, &allocBytes) ||
                !ptr || allocBytes < expectedSize)
            {
              if (ptr)
                ipApi->release_inproc_pool(ipPoolId);
              return false;
            }
            if (!ValidateHeader(ptr, allocBytes))
            {
              ipApi->release_inproc_pool(ipPoolId);
              return false;
            }
            this->base_ = static_cast<uint8_t *>(ptr);
            this->mappedBytes_ = allocBytes;
            this->ownsMapping_ = false;
            this->inprocPoolId_ = ipPoolId;
            this->inprocApi_ = ipApi;
            this->kind_ = BufferKind::InProcHeap;
            this->poolId_ = _desc.pool_id;
            this->generation_ = _desc.generation;
            this->iosurfaceId_ = 0;
            this->poolName_ = _desc.pool_name;
            return true;
          }

          if (_desc.kind == BufferKind::IosurfaceRing)
          {
#ifdef __APPLE__
            const auto &api = detail::MacIosurfaceApi::Get();
            if (!api.available || _desc.iosurface_id == 0)
              return false;
            void *surf = api.IOSurfaceLookup(_desc.iosurface_id);
            if (!surf)
              return false;
            const size_t allocSize = api.IOSurfaceGetAllocSize(surf);
            if (allocSize < sizeof(SensorBufferPoolHeader))
            {
              api.CFRelease(surf);
              return false;
            }
            api.IOSurfaceLock(
                surf, detail::MacIosurfaceApi::kIOSurfaceLockAvoidSync, nullptr);
            void *basePtr = api.IOSurfaceGetBaseAddress(surf);
            api.IOSurfaceUnlock(
                surf, detail::MacIosurfaceApi::kIOSurfaceLockAvoidSync, nullptr);
            if (!basePtr || !ValidateHeader(basePtr, allocSize))
            {
              api.CFRelease(surf);
              return false;
            }
            this->iosurface_ = surf;
            this->iosurfaceId_ = _desc.iosurface_id;
            this->base_ = static_cast<uint8_t *>(basePtr);
            this->mappedBytes_ = allocSize;
            this->kind_ = BufferKind::IosurfaceRing;
            this->poolId_ = _desc.pool_id;
            this->generation_ = _desc.generation;
            this->poolName_ = _desc.pool_name;
            return true;
#else
            return false;
#endif
          }

          if (_desc.kind == BufferKind::SharedArrayBuffer)
          {
            uint64_t sabOffset = 0;
            uint64_t sabSize = 0;
            if (!ParseSabPoolName(_desc.pool_name, sabOffset, sabSize))
              return false;
#ifdef __EMSCRIPTEN__
            if (sabOffset > 0xFFFFFFFFull || sabSize > 0xFFFFFFFFull ||
                sabOffset + sabSize > 0xFFFFFFFFull)
            {
              return false;
            }
            uint32_t outSlotSize = 0u;
            uint32_t outSlotOffsets[kSensorRingSlots] = {0u, 0u, 0u, 0u};
            const int ok = EM_ASM_INT({
              const sab =
                  (typeof globalThis !== 'undefined' && globalThis.__gzSabSensorPool) ||
                  (typeof Module !== 'undefined' && Module.__gzSabSensorPool) || null;
              if (!sab || !(sab instanceof SharedArrayBuffer)) return 0;
              const off = $0 >>> 0;
              const sz = $1 >>> 0;
              const outSlotSizePtr = $2 >>> 0;
              const outOffsetsPtr = $3 >>> 0;
              if ((off & 255) !== 0 || sz < 256 || off + sz > sab.byteLength) {
                return 0;
              }
              let st = globalThis.__gzSabSensorPoolState;
              if (!st || st.sab !== sab) {
                st = ({
                  sab: sab,
                  i32: new Int32Array(sab),
                  u8: new Uint8Array(sab),
                  dv: new DataView(sab)
                });
                globalThis.__gzSabSensorPoolState = st;
              }
              const i32 = st.i32;
              const dv = st.dv;
              const baseI32 = off >>> 2;
              // Acquire fence via Atomics.load on magic.
              const magic = Atomics.load(i32, baseI32) >>> 0;
              if (magic !== 0x475A5342) return 0;
              const version = dv.getUint32(off + 4, true);
              const slotCount = dv.getUint32(off + 20, true);
              const slotSizeLo = dv.getUint32(off + 24, true);
              const slotSizeHi = dv.getUint32(off + 28, true);
              const totalLo = dv.getUint32(off + 32, true);
              const totalHi = dv.getUint32(off + 36, true);
              if (version !== 1 || slotCount !== 4 ||
                  slotSizeHi !== 0 || slotSizeLo === 0 ||
                  totalHi !== 0 || totalLo > sz) {
                return 0;
              }
              for (let i = 0; i < 4; ++i) {
                const soLo = dv.getUint32(off + 128 + i * 8, true);
                const soHi = dv.getUint32(off + 128 + i * 8 + 4, true);
                if (soHi !== 0 || soLo < 256 || soLo > sz || slotSizeLo > sz - soLo) {
                  return 0;
                }
                HEAPU32[(outOffsetsPtr >> 2) + i] = soLo >>> 0;
              }
              HEAPU32[outSlotSizePtr >> 2] = slotSizeLo >>> 0;
              return 1;
            },
            static_cast<int32_t>(sabOffset),
            static_cast<int32_t>(sabSize),
            reinterpret_cast<uintptr_t>(&outSlotSize),
            reinterpret_cast<uintptr_t>(outSlotOffsets));
            if (!ok)
              return false;
            this->sabOpen_ = true;
            this->sabOffset_ = sabOffset;
            this->sabSize_ = sabSize;
            this->sabSlotSize_ = outSlotSize;
            for (uint32_t i = 0; i < kSensorRingSlots; ++i)
              this->sabSlotOffsets_[i] = outSlotOffsets[i];
            this->mappedBytes_ = static_cast<size_t>(sabSize);
            this->kind_ = BufferKind::SharedArrayBuffer;
            this->poolId_ = _desc.pool_id;
            this->generation_ = _desc.generation;
            this->iosurfaceId_ = 0;
            this->poolName_ = _desc.pool_name;
            return true;
#else
            uint8_t *slabBase = nullptr;
            size_t slabBytes = 0;
            {
              auto &slab = detail::GetNativeSabSensorSlab();
              std::lock_guard<std::mutex> lk(slab.mtx);
              slabBase = slab.base;
              slabBytes = slab.bytes;
            }
            if (!slabBase || sabOffset > slabBytes ||
                sabSize > slabBytes - sabOffset)
            {
              return false;
            }
            uint8_t *subPtr = slabBase + sabOffset;
            if (!ValidateHeader(subPtr, static_cast<size_t>(sabSize)))
              return false;
            this->base_ = subPtr;
            this->mappedBytes_ = static_cast<size_t>(sabSize);
            this->ownsMapping_ = false;
            this->kind_ = BufferKind::SharedArrayBuffer;
            this->poolId_ = _desc.pool_id;
            this->generation_ = _desc.generation;
            this->iosurfaceId_ = 0;
            this->poolName_ = _desc.pool_name;
            return true;
#endif
          }

          if (_desc.kind == BufferKind::PosixShmRing)
          {
            if (_desc.pool_name.empty())
              return false;
#ifdef __EMSCRIPTEN__
            return false;
#elif defined(_WIN32)
            const std::string winName =
                detail::NormalizeSensorWinShmName(_desc.pool_name);
            HANDLE mapping = OpenFileMappingA(
                FILE_MAP_ALL_ACCESS, FALSE, winName.c_str());
            if (!mapping)
              return false;
            void *hdrPtr = MapViewOfFile(
                mapping, FILE_MAP_ALL_ACCESS, 0, 0,
                sizeof(SensorBufferPoolHeader));
            if (!hdrPtr)
            {
              CloseHandle(mapping);
              return false;
            }
            const auto *probe =
                reinterpret_cast<const SensorBufferPoolHeader *>(hdrPtr);
            const uint64_t totalBytes = probe->total_bytes;
            const bool hdrOk = (probe->magic == kSensorRingMagic &&
                                probe->version == kSensorRingVersion &&
                                probe->slot_count == kSensorRingSlots &&
                                totalBytes >= sizeof(SensorBufferPoolHeader));
            UnmapViewOfFile(hdrPtr);
            if (!hdrOk)
            {
              CloseHandle(mapping);
              return false;
            }
            void *ptr = MapViewOfFile(
                mapping, FILE_MAP_ALL_ACCESS, 0, 0,
                static_cast<SIZE_T>(totalBytes));
            if (!ptr || !ValidateHeader(ptr, static_cast<size_t>(totalBytes)))
            {
              if (ptr) UnmapViewOfFile(ptr);
              CloseHandle(mapping);
              return false;
            }
            this->handle_ = mapping;
            this->base_ = static_cast<uint8_t *>(ptr);
            this->mappedBytes_ = static_cast<size_t>(totalBytes);
            this->ownsMapping_ = true;
            this->poolName_ = detail::NormalizeSensorShmName(_desc.pool_name);
#else
            const std::string posixName =
                detail::NormalizeSensorShmName(_desc.pool_name);
            int fd = shm_open(posixName.c_str(), O_RDWR, 0600);
            if (fd < 0)
              return false;
            struct stat st{};
            if (fstat(fd, &st) != 0 ||
                static_cast<size_t>(st.st_size) < sizeof(SensorBufferPoolHeader))
            {
              ::close(fd);
              return false;
            }
            const size_t totalBytes = static_cast<size_t>(st.st_size);
            void *ptr = mmap(nullptr, totalBytes, PROT_READ | PROT_WRITE,
                             MAP_SHARED, fd, 0);
            if (ptr == MAP_FAILED)
            {
              ::close(fd);
              return false;
            }
            if (!ValidateHeader(ptr, totalBytes))
            {
              munmap(ptr, totalBytes);
              ::close(fd);
              return false;
            }
            this->fd_ = fd;
            this->base_ = static_cast<uint8_t *>(ptr);
            this->mappedBytes_ = totalBytes;
            this->ownsMapping_ = true;
            this->poolName_ = posixName;
#endif
#ifndef __EMSCRIPTEN__
            this->kind_ = BufferKind::PosixShmRing;
            this->poolId_ = _desc.pool_id;
            this->generation_ = _desc.generation;
            this->iosurfaceId_ = 0;
            return true;
#endif
          }

          return false;
        }

        public: void Close()
        {
#ifdef __APPLE__
          if (this->iosurface_)
          {
            const auto &api = detail::MacIosurfaceApi::Get();
            if (api.available)
              api.CFRelease(this->iosurface_);
            this->iosurface_ = nullptr;
            this->iosurfaceId_ = 0;
            this->base_ = nullptr;
            this->mappedBytes_ = 0;
          }
#endif
          if (this->inprocPoolId_ != 0u && this->inprocApi_ &&
              this->inprocApi_->release_inproc_pool)
          {
            this->inprocApi_->release_inproc_pool(this->inprocPoolId_);
            this->inprocPoolId_ = 0u;
            this->inprocApi_ = nullptr;
            this->base_ = nullptr;
            this->mappedBytes_ = 0;
          }
          if (this->base_)
          {
            if (this->ownsMapping_)
            {
#ifdef _WIN32
              UnmapViewOfFile(this->base_);
#elif !defined(__EMSCRIPTEN__)
              munmap(this->base_, this->mappedBytes_);
#endif
            }
            this->base_ = nullptr;
            this->mappedBytes_ = 0;
          }
#ifdef _WIN32
          if (this->handle_)
          {
            CloseHandle(this->handle_);
            this->handle_ = nullptr;
          }
#elif !defined(__EMSCRIPTEN__)
          if (this->fd_ >= 0)
          {
            ::close(this->fd_);
            this->fd_ = -1;
          }
#endif
#ifdef __EMSCRIPTEN__
          this->sabOpen_ = false;
          this->sabOffset_ = 0;
          this->sabSize_ = 0;
          this->sabSlotSize_ = 0;
          this->sabSlotOffsets_.fill(0);
          {
            std::lock_guard<std::mutex> lk(this->sabStagingMtx_);
            for (auto &v : this->sabSlotStaging_)
              v.clear();
          }
#endif
          this->ownsMapping_ = false;
          this->inprocPoolId_ = 0u;
          this->inprocApi_ = nullptr;
          this->kind_ = BufferKind::InlineCpu;
          this->poolId_ = 0;
          this->generation_ = 0;
          this->poolName_.clear();
        }

        public: bool IsOpen() const
        {
#ifdef __EMSCRIPTEN__
          return this->sabOpen_ || this->base_ != nullptr;
#else
          return this->base_ != nullptr;
#endif
        }
        public: BufferKind Kind() const { return this->kind_; }
        public: uint32_t PoolId() const { return this->poolId_; }
        public: uint32_t Generation() const { return this->generation_; }
        public: uint32_t IosurfaceId() const { return this->iosurfaceId_; }
        public: const std::string &PoolName() const { return this->poolName_; }
        public: void *NativeHandle() const
        {
#ifdef __APPLE__
          return this->iosurface_;
#else
          return nullptr;
#endif
        }

        public: bool Matches(const ExternalBufferDescriptor &_desc) const
        {
          if (!this->IsOpen() || this->kind_ != _desc.kind ||
              this->poolId_ != _desc.pool_id ||
              this->generation_ != _desc.generation)
          {
            return false;
          }
          if (this->kind_ == BufferKind::IosurfaceRing)
            return this->iosurfaceId_ == _desc.iosurface_id;
          if (this->kind_ == BufferKind::PosixShmRing)
          {
            return this->poolName_ ==
                   detail::NormalizeSensorShmName(_desc.pool_name);
          }
          if (this->kind_ == BufferKind::SharedArrayBuffer ||
              this->kind_ == BufferKind::InProcHeap)
          {
            return this->poolName_ == _desc.pool_name;
          }
          return false;
        }

        /// \brief Lock-free pin of the exact slot & frame_seq described by
        /// _desc. Caller MUST pair every true return with ReleaseSlot().
        public: bool AcquireSlot(
            const ExternalBufferDescriptor &_desc,
            SensorBufferView &_outView)
        {
          if (!this->IsOpen() || !_desc.IsExternal() || !this->Matches(_desc))
            return false;
          const uint32_t s = _desc.slot_index;
          if (s >= kSensorRingSlots)
            return false;

#ifdef __EMSCRIPTEN__
          if (this->sabOpen_)
          {
            const uint64_t slotStart = this->sabSlotOffsets_[s];
            const uint64_t slotSize = this->sabSlotSize_;
            if (_desc.byte_offset < slotStart ||
                _desc.byte_offset > slotStart + slotSize ||
                _desc.byte_length > (slotStart + slotSize) - _desc.byte_offset ||
                slotStart + slotSize > this->sabSize_)
            {
              return false;
            }
            uint8_t *dstPtr = nullptr;
            {
              std::lock_guard<std::mutex> lk(this->sabStagingMtx_);
              auto &staging = this->sabSlotStaging_[s];
              if (staging.size() != static_cast<size_t>(slotSize))
                staging.resize(static_cast<size_t>(slotSize));
              dstPtr = staging.data() +
                  static_cast<size_t>(_desc.byte_offset - slotStart);
            }
            const uint32_t absOff =
                static_cast<uint32_t>(this->sabOffset_ + _desc.byte_offset);
            const uint32_t expLo =
                static_cast<uint32_t>(_desc.frame_seq & 0xFFFFFFFFull);
            const uint32_t expHi =
                static_cast<uint32_t>((_desc.frame_seq >> 32) & 0xFFFFFFFFull);
            const int ok = EM_ASM_INT({
              const st = globalThis.__gzSabSensorPoolState;
              if (!st) return 0;
              const subOff = $0 >>> 0;
              const slot = $1 >>> 0;
              const expLo = $2 >>> 0;
              const expHi = $3 >>> 0;
              const absOff = $4 >>> 0;
              const byteLen = $5 >>> 0;
              const dstPtr = $6 >>> 0;

              const i32 = st.i32;
              const u8 = st.u8;
              const baseI32 = subOff >>> 2;
              const pinIdx = baseI32 + 16 + slot;       // offset 64 + 4*slot
              const wrIdx = baseI32 + 20 + slot;        // offset 80 + 4*slot
              const seqIdx = baseI32 + 24 + slot * 2;   // offset 96 + 8*slot

              // Dekker R1/R2: increment pin count before checking writer & seq.
              Atomics.add(i32, pinIdx, 1);
              const writing = Atomics.load(i32, wrIdx);
              const seqLo = Atomics.load(i32, seqIdx) >>> 0;
              const seqHi = Atomics.load(i32, seqIdx + 1) >>> 0;
              if (writing !== 0 || seqLo !== expLo || seqHi !== expHi) {
                let cur = Atomics.load(i32, pinIdx);
                while (cur > 0 &&
                       Atomics.compareExchange(i32, pinIdx, cur, cur - 1) !== cur) {
                  cur = Atomics.load(i32, pinIdx);
                }
                return 0;
              }
              if (byteLen > 0) {
                HEAPU8.set(u8.subarray(absOff, absOff + byteLen), dstPtr);
              }
              return 1;
            },
            static_cast<int32_t>(this->sabOffset_),
            static_cast<int32_t>(s),
            static_cast<int32_t>(expLo),
            static_cast<int32_t>(expHi),
            static_cast<int32_t>(absOff),
            static_cast<int32_t>(_desc.byte_length),
            reinterpret_cast<uintptr_t>(dstPtr));
            if (!ok)
              return false;

            _outView.data = dstPtr;
            _outView.byte_length = _desc.byte_length;
            _outView.width = _desc.width;
            _outView.height = _desc.height;
            _outView.stride_bytes = _desc.stride_bytes;
            _outView.pixel_format = _desc.pixel_format;
            _outView.slot_index = s;
            _outView.frame_seq = _desc.frame_seq;
            _outView.kind = this->kind_;
            _outView.iosurface_id = 0;
            _outView.native_handle = nullptr;
            _outView.descriptor = _desc;
            return true;
          }
#endif
          if (!this->base_)
            return false;

          auto *hdr = reinterpret_cast<SensorBufferPoolHeader *>(this->base_);
          const uint64_t slotStart = hdr->slot_offsets[s];
          const uint64_t slotSize = hdr->slot_size_bytes;
          if (_desc.byte_offset < slotStart ||
              _desc.byte_offset > slotStart + slotSize ||
              _desc.byte_length > (slotStart + slotSize) - _desc.byte_offset ||
              slotStart + slotSize > this->mappedBytes_)
          {
            return false;
          }

          // Dekker R1/R2: increment pin count before checking writer/frame_seq.
          hdr->slot_pin_count[s].fetch_add(1u, std::memory_order_seq_cst);
          if (hdr->slot_writing[s].load(std::memory_order_seq_cst) != 0u ||
              hdr->slot_frame_seq[s].load(std::memory_order_acquire) !=
                  _desc.frame_seq)
          {
            this->ReleaseSlot(s);
            return false;
          }

          _outView.data = this->base_ + _desc.byte_offset;
          _outView.byte_length = _desc.byte_length;
          _outView.width = _desc.width;
          _outView.height = _desc.height;
          _outView.stride_bytes = _desc.stride_bytes;
          _outView.pixel_format = _desc.pixel_format;
          _outView.slot_index = s;
          _outView.frame_seq = _desc.frame_seq;
          _outView.kind = this->kind_;
          _outView.iosurface_id = this->iosurfaceId_;
          _outView.native_handle = this->NativeHandle();
          _outView.descriptor = _desc;
          return true;
        }

        /// \brief Release one pin reference on _slotIndex.
        public: void ReleaseSlot(uint32_t _slotIndex)
        {
          if (_slotIndex >= kSensorRingSlots)
            return;
#ifdef __EMSCRIPTEN__
          if (this->sabOpen_)
          {
            EM_ASM({
              const st = globalThis.__gzSabSensorPoolState;
              if (!st) return;
              const subOff = $0 >>> 0;
              const slot = $1 >>> 0;
              const i32 = st.i32;
              const pinIdx = (subOff >>> 2) + 16 + slot;
              let cur = Atomics.load(i32, pinIdx);
              while (cur > 0 &&
                     Atomics.compareExchange(i32, pinIdx, cur, cur - 1) !== cur) {
                cur = Atomics.load(i32, pinIdx);
              }
            },
            static_cast<int32_t>(this->sabOffset_),
            static_cast<int32_t>(_slotIndex));
            return;
          }
#endif
          if (!this->base_)
            return;
          auto *hdr = reinterpret_cast<SensorBufferPoolHeader *>(this->base_);
          uint32_t cur =
              hdr->slot_pin_count[_slotIndex].load(std::memory_order_relaxed);
          while (cur > 0u &&
                 !hdr->slot_pin_count[_slotIndex].compare_exchange_weak(
                     cur, cur - 1u,
                     std::memory_order_release,
                     std::memory_order_relaxed))
          {
          }
        }

        private: static bool ValidateHeader(const void *_ptr, size_t _mappedLen)
        {
          if (!_ptr || _mappedLen < sizeof(SensorBufferPoolHeader))
            return false;
          std::atomic_thread_fence(std::memory_order_acquire);
          const auto *hdr =
              reinterpret_cast<const SensorBufferPoolHeader *>(_ptr);
          if (hdr->magic != kSensorRingMagic ||
              hdr->version != kSensorRingVersion ||
              hdr->slot_count != kSensorRingSlots ||
              hdr->slot_size_bytes == 0 ||
              hdr->total_bytes > _mappedLen)
          {
            return false;
          }
          for (uint32_t i = 0; i < kSensorRingSlots; ++i)
          {
            if (hdr->slot_offsets[i] < sizeof(SensorBufferPoolHeader) ||
                hdr->slot_offsets[i] > _mappedLen ||
                hdr->slot_size_bytes > _mappedLen - hdr->slot_offsets[i])
            {
              return false;
            }
          }
          return true;
        }

        private: uint8_t *base_ = nullptr;
        private: size_t mappedBytes_ = 0;
        private: bool ownsMapping_ = false;
        private: BufferKind kind_ = BufferKind::InlineCpu;
        private: uint32_t poolId_ = 0;
        private: uint32_t generation_ = 0;
        private: uint32_t iosurfaceId_ = 0;
        private: std::string poolName_;
        private: uint64_t inprocPoolId_ = 0;
        private: const gz_inproc_api_t *inprocApi_ = nullptr;
#ifdef __EMSCRIPTEN__
        private: bool sabOpen_ = false;
        private: uint64_t sabOffset_ = 0;
        private: uint64_t sabSize_ = 0;
        private: uint64_t sabSlotSize_ = 0;
        private: std::array<uint64_t, kSensorRingSlots> sabSlotOffsets_{};
        private: std::mutex sabStagingMtx_;
        private: std::array<std::vector<uint8_t>, kSensorRingSlots>
                     sabSlotStaging_;
#endif
#ifdef __APPLE__
        private: void *iosurface_ = nullptr;
#endif
#ifdef _WIN32
        private: HANDLE handle_ = nullptr;
#elif !defined(__EMSCRIPTEN__)
        private: int fd_ = -1;
#endif
      };

      /// \brief Thread-safe cache of open SensorBufferPoolReaders indexed by
      /// (worker_index, kind, pool_id, generation, iosurface_id / pool_name) so
      /// pools from distinct remote sensor worker processes never collide even
      /// when multiple workers independently allocate pool_id = 1. Re-opens
      /// automatically if generation/handle changes while existing shared_ptr
      /// leases keep prior mappings safely alive.
      class SensorBufferPoolCache
      {
        public: static constexpr uint32_t kDefaultWorkerIndex = 0xFFFFFFFFu;

        private: struct PoolKey
        {
          uint32_t worker_index = kDefaultWorkerIndex;
          uint8_t kind = 0;
          uint32_t pool_id = 0;
          uint32_t generation = 0;
          uint32_t iosurface_id = 0;
          std::string pool_name;

          bool operator==(const PoolKey &_o) const
          {
            return worker_index == _o.worker_index &&
                   kind == _o.kind &&
                   pool_id == _o.pool_id &&
                   generation == _o.generation &&
                   iosurface_id == _o.iosurface_id &&
                   pool_name == _o.pool_name;
          }
        };

        private: struct PoolKeyHash
        {
          size_t operator()(const PoolKey &_k) const noexcept
          {
            size_t h = std::hash<uint32_t>{}(_k.worker_index);
            auto mix = [&h](size_t _v) noexcept
            {
              h ^= _v + static_cast<size_t>(0x9e3779b97f4a7c15ull) +
                   (h << 6) + (h >> 2);
            };
            mix(std::hash<uint8_t>{}(_k.kind));
            mix(std::hash<uint32_t>{}(_k.pool_id));
            mix(std::hash<uint32_t>{}(_k.generation));
            mix(std::hash<uint32_t>{}(_k.iosurface_id));
            mix(std::hash<std::string>{}(_k.pool_name));
            return h;
          }
        };

        private: static PoolKey MakeKey(
            const ExternalBufferDescriptor &_desc,
            uint32_t _workerIndex)
        {
          PoolKey k;
          k.worker_index = _workerIndex;
          k.kind = static_cast<uint8_t>(_desc.kind);
          k.pool_id = _desc.pool_id;
          k.generation = _desc.generation;
          if (_desc.kind == BufferKind::IosurfaceRing)
            k.iosurface_id = _desc.iosurface_id;
          else if (_desc.kind == BufferKind::PosixShmRing)
            k.pool_name = detail::NormalizeSensorShmName(_desc.pool_name);
          else if (_desc.kind == BufferKind::SharedArrayBuffer ||
                   _desc.kind == BufferKind::InProcHeap)
            k.pool_name = _desc.pool_name;
          return k;
        }

        public: std::shared_ptr<SensorBufferPoolReader> GetOrOpen(
            const ExternalBufferDescriptor &_desc,
            uint32_t _workerIndex = kDefaultWorkerIndex)
        {
          if (!_desc.IsExternal())
            return nullptr;
          const PoolKey key = MakeKey(_desc, _workerIndex);
          {
            std::lock_guard<std::mutex> lk(this->mtx_);
            auto it = this->pools_.find(key);
            if (it != this->pools_.end() && it->second &&
                it->second->Matches(_desc))
            {
              return it->second;
            }
          }
          auto reader = std::make_shared<SensorBufferPoolReader>();
          if (!reader->Open(_desc))
            return nullptr;
          std::lock_guard<std::mutex> lk(this->mtx_);
          if (_workerIndex != kDefaultWorkerIndex)
          {
            for (auto it = this->pools_.begin(); it != this->pools_.end(); )
            {
              if (it->first.worker_index == _workerIndex &&
                  it->first.pool_id == _desc.pool_id &&
                  !(it->first == key))
              {
                it = this->pools_.erase(it);
              }
              else
              {
                ++it;
              }
            }
          }
          else if (this->pools_.size() >= 128u)
          {
            for (auto it = this->pools_.begin(); it != this->pools_.end(); )
            {
              if (it->first.worker_index == kDefaultWorkerIndex &&
                  it->first.pool_id == _desc.pool_id &&
                  it->first.generation < _desc.generation &&
                  it->second.use_count() == 1)
              {
                it = this->pools_.erase(it);
              }
              else
              {
                ++it;
              }
            }
          }
          auto [it, inserted] = this->pools_.emplace(key, reader);
          if (!inserted && it->second && it->second->Matches(_desc))
            return it->second;
          it->second = reader;
          return reader;
        }

        public: size_t Size() const
        {
          std::lock_guard<std::mutex> lk(this->mtx_);
          return this->pools_.size();
        }

        public: void Clear()
        {
          std::lock_guard<std::mutex> lk(this->mtx_);
          this->pools_.clear();
        }

        private: mutable std::mutex mtx_;
        private: std::unordered_map<PoolKey,
                     std::shared_ptr<SensorBufferPoolReader>,
                     PoolKeyHash> pools_;
      };
    }  // namespace remote
    }
  }
}

#endif  // GZ_RENDERING_REMOTE_SENSORBUFFERRING_HH_
