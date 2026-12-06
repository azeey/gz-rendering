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
#ifndef GZ_RENDERING_REMOTE_SHMVIEWPORTRING_HH_
#define GZ_RENDERING_REMOTE_SHMVIEWPORTRING_HH_

#include <algorithm>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <iomanip>
#include <sstream>
#include <string>
#include <string_view>

#include "gz/rendering/config.hh"

#ifdef _WIN32
  #ifndef WIN32_LEAN_AND_MEAN
    #define WIN32_LEAN_AND_MEAN
  #endif
  #include <windows.h>
#elif !defined(__EMSCRIPTEN__)
  #include <cerrno>
  #include <fcntl.h>
  #include <sys/mman.h>
  #include <sys/stat.h>
  #include <unistd.h>
#endif

namespace gz
{
  namespace rendering
  {
    inline namespace GZ_RENDERING_VERSION_NAMESPACE {
    namespace remote
    {
      /// \brief Magic identifier for ShmViewportHeader ("GZVP").
      static constexpr uint32_t kShmViewportMagic = 0x475A5650u;

      /// \brief Layout version of ShmViewportHeader.
      static constexpr uint32_t kShmViewportVersion = 1u;

      /// \brief Number of frame buffers in the triple-buffered SHM ring.
      static constexpr uint32_t kShmViewportSlots = 3u;

      /// \brief Sentinel slot index indicating no slot is held/published.
      static constexpr uint32_t kShmReaderNone = 3u;

      /// \brief Byte alignment for frame planes inside the SHM segment.
      static constexpr uint32_t kShmSlotAlignment = 64u;

      /// \brief Pixel formats supported by the universal CPU SHM viewport ring.
      /// All formats use top-down row order (row 0 = top scanline, matching
      /// gz::rendering::Image, QImage, and Qt 6 RHI texture uploads).
      enum class ShmPixelFormat : uint32_t
      {
        RGBA8_SRGB = 0,
        BGRA8_SRGB = 1,
        NV12 = 2,
      };

      /// \brief Lock-free shared-memory header at byte offset 0 of the ring.
      struct alignas(64) ShmViewportHeader
      {
        uint32_t magic;
        uint32_t version;
        std::atomic<uint32_t> generation;
        std::atomic<uint32_t> latest_slot;   // 0..2 or 3=none, writer seq_cst
        std::atomic<uint32_t> reader_slot;   // 0..2 or 3=none, reader seq_cst
        uint32_t _pad0;
        std::atomic<uint64_t> frame_id;
        uint32_t width;
        uint32_t height;
        uint32_t stride_bytes;
        uint32_t pixel_format;               // ShmPixelFormat
        std::atomic<float> render_ms;
        std::atomic<float> fps;
        uint32_t slot_offsets[3];            // 64-byte aligned frame planes
        uint32_t slot_size_bytes;
        uint64_t slot_frame_ids[3];          // per-slot metadata written before publish
        float slot_render_ms[3];
        float slot_fps[3];
      };

      static_assert(std::atomic<uint32_t>::is_always_lock_free,
                    "ShmViewportHeader requires lock-free 32-bit atomics");
      static_assert(std::atomic<uint64_t>::is_always_lock_free,
                    "ShmViewportHeader requires lock-free 64-bit atomics");
      static_assert(std::atomic<float>::is_always_lock_free,
                    "ShmViewportHeader requires lock-free float atomics");

      /// \brief Borrowed view of an acquired frame slot in SHM.
      struct ShmFrameView
      {
        const uint8_t *data = nullptr;
        uint32_t slot = kShmReaderNone;
        uint32_t generation = 0;
        uint64_t frame_id = 0;
        uint32_t width = 0;
        uint32_t height = 0;
        uint32_t stride_bytes = 0;
        uint32_t size_bytes = 0;
        ShmPixelFormat pixel_format = ShmPixelFormat::RGBA8_SRGB;
        float render_ms = 0.0f;
        float fps = 0.0f;
      };

      namespace detail
      {
        inline constexpr uint32_t AlignUp(uint32_t _value, uint32_t _align)
        {
          return (_value + (_align - 1u)) & ~(_align - 1u);
        }

        inline uint32_t ComputeStride(uint32_t _width, ShmPixelFormat _format)
        {
          switch (_format)
          {
            case ShmPixelFormat::NV12:
              return AlignUp(_width, kShmSlotAlignment);
            case ShmPixelFormat::RGBA8_SRGB:
            case ShmPixelFormat::BGRA8_SRGB:
            default:
              return AlignUp(_width * 4u, kShmSlotAlignment);
          }
        }

        inline uint32_t ComputeSlotBytes(
            uint32_t _width, uint32_t _height, ShmPixelFormat _format)
        {
          const uint32_t stride = ComputeStride(_width, _format);
          uint32_t raw = 0;
          if (_format == ShmPixelFormat::NV12)
          {
            raw = stride * (_height + ((_height + 1u) / 2u));
          }
          else
          {
            raw = stride * _height;
          }
          return AlignUp(raw, kShmSlotAlignment);
        }

        inline uint32_t HashFnv1a32(std::string_view _s)
        {
          uint32_t h = 2166136261u;
          for (unsigned char c : _s)
          {
            h ^= static_cast<uint32_t>(c);
            h *= 16777619u;
          }
          return h;
        }

        inline std::string NormalizePosixShmName(const std::string &_name)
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
            oss << "/gz_vp_" << std::hex << std::setw(8) << std::setfill('0')
                << HashFnv1a32(_name);
            return oss.str();
          }
          return out;
        }

        inline std::string NormalizeWinShmName(const std::string &_name)
        {
          std::string base = NormalizePosixShmName(_name);
          if (!base.empty() && base[0] == '/')
            base.erase(base.begin());
          return "Local\\" + base;
        }
      }  // namespace detail

      /// \brief Construct a cross-platform SHM viewport name safe for macOS
      /// (<= 30 bytes including leading '/'), Linux, and Windows.
      inline std::string MakeShmViewportName(
          const std::string &_session,
          uint64_t _cameraId,
          uint32_t _generation)
      {
        std::string sanitized;
        sanitized.reserve(_session.size());
        for (char c : _session)
        {
          if ((c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') ||
              (c >= '0' && c <= '9') || c == '_')
          {
            sanitized.push_back(c);
          }
          else
          {
            sanitized.push_back('_');
          }
        }
        if (sanitized.empty())
          sanitized = "default";

        std::string full = "/gz_ext_vp_" + sanitized + "_" +
            std::to_string(_cameraId) + "_" + std::to_string(_generation);
        if (full.size() <= 30)
          return full;

        // macOS PSHMNAMLEN is 31 bytes (30 chars + NUL); hash long names cleanly
        std::ostringstream oss;
        oss << "/gz_vp_" << std::hex << std::setw(8) << std::setfill('0')
            << detail::HashFnv1a32(sanitized) << "_" << std::dec
            << (_cameraId % 10000ull) << "_" << (_generation % 10000u);
        return oss.str();
      }

      /// \brief Producer side of the triple-buffered CPU SHM viewport ring.
      class ShmViewportWriter
      {
        public: ShmViewportWriter() = default;
        public: ~ShmViewportWriter() { this->Close(true); }

        public: ShmViewportWriter(const ShmViewportWriter &) = delete;
        public: ShmViewportWriter &operator=(const ShmViewportWriter &) = delete;

        public: bool Create(
            const std::string &_shmName,
            uint32_t _width,
            uint32_t _height,
            ShmPixelFormat _format = ShmPixelFormat::RGBA8_SRGB,
            uint32_t _generation = 1u)
        {
          this->Close(true);
          if (_width == 0 || _height == 0 || _shmName.empty())
            return false;

          const uint32_t stride = detail::ComputeStride(_width, _format);
          const uint32_t slotBytes =
              detail::ComputeSlotBytes(_width, _height, _format);
          const uint32_t headerBytes = detail::AlignUp(
              static_cast<uint32_t>(sizeof(ShmViewportHeader)),
              kShmSlotAlignment);
          const size_t totalBytes =
              static_cast<size_t>(headerBytes) +
              static_cast<size_t>(slotBytes) * kShmViewportSlots;

#ifdef __EMSCRIPTEN__
          (void)_generation;
          (void)stride;
          (void)slotBytes;
          (void)headerBytes;
          (void)totalBytes;
          return false;
#elif defined(_WIN32)
          const std::string winName = detail::NormalizeWinShmName(_shmName);
          HANDLE mapping = CreateFileMappingA(
              INVALID_HANDLE_VALUE, nullptr, PAGE_READWRITE,
              static_cast<DWORD>((totalBytes >> 32) & 0xFFFFFFFFu),
              static_cast<DWORD>(totalBytes & 0xFFFFFFFFu),
              winName.c_str());
          if (!mapping)
            return false;
          void *ptr = MapViewOfFile(mapping, FILE_MAP_ALL_ACCESS, 0, 0, totalBytes);
          if (!ptr)
          {
            CloseHandle(mapping);
            return false;
          }
          this->handle_ = mapping;
          this->shmName_ = detail::NormalizePosixShmName(_shmName);
#else
          const std::string posixName = detail::NormalizePosixShmName(_shmName);
          // Unlink stale segment so macOS ftruncate succeeds cleanly.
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

          void *ptr = mmap(nullptr, totalBytes, PROT_READ | PROT_WRITE,
                           MAP_SHARED, fd, 0);
          if (ptr == MAP_FAILED)
          {
            ::close(fd);
            shm_unlink(posixName.c_str());
            return false;
          }
          this->fd_ = fd;
          this->shmName_ = posixName;
#endif
#ifndef __EMSCRIPTEN__
          this->base_ = static_cast<uint8_t *>(ptr);
          this->mappedBytes_ = totalBytes;
          this->lastWrittenSlot_ = kShmReaderNone;

          auto *hdr = new (this->base_) ShmViewportHeader();
          hdr->magic = kShmViewportMagic;
          hdr->version = kShmViewportVersion;
          hdr->generation.store(_generation, std::memory_order_relaxed);
          hdr->latest_slot.store(kShmReaderNone, std::memory_order_relaxed);
          hdr->reader_slot.store(kShmReaderNone, std::memory_order_relaxed);
          hdr->_pad0 = 0;
          hdr->frame_id.store(0, std::memory_order_relaxed);
          hdr->width = _width;
          hdr->height = _height;
          hdr->stride_bytes = stride;
          hdr->pixel_format = static_cast<uint32_t>(_format);
          hdr->render_ms.store(0.0f, std::memory_order_relaxed);
          hdr->fps.store(0.0f, std::memory_order_relaxed);
          for (uint32_t i = 0; i < kShmViewportSlots; ++i)
          {
            hdr->slot_offsets[i] = headerBytes + i * slotBytes;
            hdr->slot_frame_ids[i] = 0;
            hdr->slot_render_ms[i] = 0.0f;
            hdr->slot_fps[i] = 0.0f;
          }
          hdr->slot_size_bytes = slotBytes;
          std::atomic_thread_fence(std::memory_order_release);
          return true;
#endif
        }

        public: void Close(bool _unlink = true)
        {
          if (this->base_)
          {
#ifdef _WIN32
            UnmapViewOfFile(this->base_);
#elif !defined(__EMSCRIPTEN__)
            munmap(this->base_, this->mappedBytes_);
#endif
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
          if (_unlink && !this->shmName_.empty())
          {
            shm_unlink(this->shmName_.c_str());
          }
#else
          (void)_unlink;
#endif
          this->shmName_.clear();
          this->lastWrittenSlot_ = kShmReaderNone;
        }

        public: bool IsOpen() const { return this->base_ != nullptr; }
        public: const std::string &ShmName() const { return this->shmName_; }
        public: ShmViewportHeader *Header() const
        {
          return reinterpret_cast<ShmViewportHeader *>(this->base_);
        }
        public: uint32_t Width() const
        {
          return this->base_ ? this->Header()->width : 0u;
        }
        public: uint32_t Height() const
        {
          return this->base_ ? this->Header()->height : 0u;
        }
        public: uint32_t StrideBytes() const
        {
          return this->base_ ? this->Header()->stride_bytes : 0u;
        }
        public: uint32_t SlotSizeBytes() const
        {
          return this->base_ ? this->Header()->slot_size_bytes : 0u;
        }
        public: uint32_t Generation() const
        {
          return this->base_
              ? this->Header()->generation.load(std::memory_order_relaxed) : 0u;
        }
        public: ShmPixelFormat PixelFormat() const
        {
          return this->base_
              ? static_cast<ShmPixelFormat>(this->Header()->pixel_format)
              : ShmPixelFormat::RGBA8_SRGB;
        }

        /// \brief Lock-free acquire of a free write slot (neither latest_slot
        /// nor reader_slot). Returns pointer to the slot plane.
        public: uint8_t *BeginWrite(uint32_t &_outSlot)
        {
          if (!this->base_)
            return nullptr;
          auto *hdr = this->Header();
          const uint32_t latest =
              hdr->latest_slot.load(std::memory_order_seq_cst);
          const uint32_t reader =
              hdr->reader_slot.load(std::memory_order_seq_cst);

          uint32_t chosen = 0u;
          for (uint32_t s = 0u; s < kShmViewportSlots; ++s)
          {
            if (s != latest && s != reader)
            {
              chosen = s;
              break;
            }
          }
          _outSlot = chosen;
          return this->base_ + hdr->slot_offsets[chosen];
        }

        /// \brief Publish a finished frame slot with release/seq_cst semantics.
        public: void EndWrite(
            uint32_t _slot,
            uint64_t _frameId,
            float _renderMs = 0.0f,
            float _fps = 0.0f)
        {
          if (!this->base_ || _slot >= kShmViewportSlots)
            return;
          auto *hdr = this->Header();
          // Per-slot metadata is written while _slot is exclusively owned by
          // the writer, before publishing latest_slot with seq_cst.
          hdr->slot_frame_ids[_slot] = _frameId;
          hdr->slot_render_ms[_slot] = _renderMs;
          hdr->slot_fps[_slot] = _fps;
          hdr->render_ms.store(_renderMs, std::memory_order_relaxed);
          hdr->fps.store(_fps, std::memory_order_relaxed);
          hdr->frame_id.store(_frameId, std::memory_order_release);
          hdr->latest_slot.store(_slot, std::memory_order_seq_cst);
          this->lastWrittenSlot_ = _slot;
        }

        /// \brief Copy a contiguous frame matching slot layout and publish it.
        public: bool WriteFrame(
            const uint8_t *_pixels,
            size_t _numBytes,
            uint64_t _frameId,
            float _renderMs = 0.0f,
            float _fps = 0.0f)
        {
          if (!this->base_ || !_pixels)
            return false;
          uint32_t slot = 0;
          uint8_t *dst = this->BeginWrite(slot);
          if (!dst)
            return false;
          const size_t copyBytes = std::min<size_t>(_numBytes, this->SlotSizeBytes());
          std::memcpy(dst, _pixels, copyBytes);
          this->EndWrite(slot, _frameId, _renderMs, _fps);
          return true;
        }

        /// \brief Copy row-by-row from a source buffer with arbitrary row stride.
        public: bool WriteFrameStrided(
            const uint8_t *_src,
            uint32_t _srcStrideBytes,
            uint64_t _frameId,
            float _renderMs = 0.0f,
            float _fps = 0.0f)
        {
          if (!this->base_ || !_src)
            return false;
          auto *hdr = this->Header();
          uint32_t slot = 0;
          uint8_t *dst = this->BeginWrite(slot);
          if (!dst)
            return false;
          const uint32_t copyPerRow = std::min(_srcStrideBytes, hdr->stride_bytes);
          for (uint32_t y = 0; y < hdr->height; ++y)
          {
            std::memcpy(dst + static_cast<size_t>(y) * hdr->stride_bytes,
                        _src + static_cast<size_t>(y) * _srcStrideBytes,
                        copyPerRow);
          }
          this->EndWrite(slot, _frameId, _renderMs, _fps);
          return true;
        }

        /// \brief Convenience helper to pack 24-bit RGB8 into an RGBA8_SRGB slot.
        public: bool WriteFrameRgb8ToRgba8(
            const uint8_t *_rgb,
            uint32_t _width,
            uint32_t _height,
            uint64_t _frameId,
            float _renderMs = 0.0f,
            float _fps = 0.0f)
        {
          if (!this->base_ || !_rgb)
            return false;
          auto *hdr = this->Header();
          if (_width != hdr->width || _height != hdr->height ||
              hdr->pixel_format != static_cast<uint32_t>(ShmPixelFormat::RGBA8_SRGB))
          {
            return false;
          }
          uint32_t slot = 0;
          uint8_t *dst = this->BeginWrite(slot);
          if (!dst)
            return false;
          for (uint32_t y = 0; y < _height; ++y)
          {
            const uint8_t *srcRow = _rgb + static_cast<size_t>(y) * _width * 3u;
            uint8_t *dstRow = dst + static_cast<size_t>(y) * hdr->stride_bytes;
            for (uint32_t x = 0; x < _width; ++x)
            {
              dstRow[x * 4u + 0u] = srcRow[x * 3u + 0u];
              dstRow[x * 4u + 1u] = srcRow[x * 3u + 1u];
              dstRow[x * 4u + 2u] = srcRow[x * 3u + 2u];
              dstRow[x * 4u + 3u] = 255u;
            }
          }
          this->EndWrite(slot, _frameId, _renderMs, _fps);
          return true;
        }

        private: uint8_t *base_ = nullptr;
        private: size_t mappedBytes_ = 0;
        private: std::string shmName_;
        private: uint32_t lastWrittenSlot_ = kShmReaderNone;
#ifdef _WIN32
        private: HANDLE handle_ = nullptr;
#elif !defined(__EMSCRIPTEN__)
        private: int fd_ = -1;
#endif
      };

      /// \brief Consumer side of the triple-buffered CPU SHM viewport ring.
      class ShmViewportReader
      {
        public: class ScopedFrame
        {
          public: ScopedFrame() = default;
          public: ScopedFrame(ShmViewportReader *_reader, const ShmFrameView &_view)
            : reader_(_reader), view_(_view), valid_(true) {}
          public: ~ScopedFrame() { this->Reset(); }

          public: ScopedFrame(const ScopedFrame &) = delete;
          public: ScopedFrame &operator=(const ScopedFrame &) = delete;
          public: ScopedFrame(ScopedFrame &&_other) noexcept
            : reader_(_other.reader_), view_(_other.view_), valid_(_other.valid_)
          {
            _other.reader_ = nullptr;
            _other.valid_ = false;
          }
          public: ScopedFrame &operator=(ScopedFrame &&_other) noexcept
          {
            if (this != &_other)
            {
              this->Reset();
              this->reader_ = _other.reader_;
              this->view_ = _other.view_;
              this->valid_ = _other.valid_;
              _other.reader_ = nullptr;
              _other.valid_ = false;
            }
            return *this;
          }

          public: void Reset()
          {
            if (this->valid_ && this->reader_)
              this->reader_->Release();
            this->reader_ = nullptr;
            this->valid_ = false;
          }

          public: explicit operator bool() const { return this->valid_; }
          public: const ShmFrameView &View() const { return this->view_; }

          private: ShmViewportReader *reader_ = nullptr;
          private: ShmFrameView view_{};
          private: bool valid_ = false;
        };

        public: ShmViewportReader() = default;
        public: ~ShmViewportReader() { this->Close(); }

        public: ShmViewportReader(const ShmViewportReader &) = delete;
        public: ShmViewportReader &operator=(const ShmViewportReader &) = delete;

        public: bool Open(const std::string &_shmName)
        {
          this->Close();
          if (_shmName.empty())
            return false;

#ifdef __EMSCRIPTEN__
          return false;
#elif defined(_WIN32)
          const std::string winName = detail::NormalizeWinShmName(_shmName);
          HANDLE mapping = OpenFileMappingA(FILE_MAP_ALL_ACCESS, FALSE, winName.c_str());
          if (!mapping)
            return false;
          void *hdrPtr = MapViewOfFile(mapping, FILE_MAP_ALL_ACCESS, 0, 0,
                                       sizeof(ShmViewportHeader));
          if (!hdrPtr)
          {
            CloseHandle(mapping);
            return false;
          }
          const auto *probe = reinterpret_cast<const ShmViewportHeader *>(hdrPtr);
          if (probe->magic != kShmViewportMagic ||
              probe->version != kShmViewportVersion ||
              probe->width == 0 || probe->height == 0 ||
              probe->slot_size_bytes == 0)
          {
            UnmapViewOfFile(hdrPtr);
            CloseHandle(mapping);
            return false;
          }
          size_t maxEnd = 0;
          for (uint32_t i = 0; i < kShmViewportSlots; ++i)
          {
            const size_t end = static_cast<size_t>(probe->slot_offsets[i]) +
                static_cast<size_t>(probe->slot_size_bytes);
            if (end < static_cast<size_t>(probe->slot_offsets[i]))
            {
              UnmapViewOfFile(hdrPtr);
              CloseHandle(mapping);
              return false;
            }
            maxEnd = std::max(maxEnd, end);
          }
          const size_t totalBytes = maxEnd;
          UnmapViewOfFile(hdrPtr);
          void *ptr = MapViewOfFile(mapping, FILE_MAP_ALL_ACCESS, 0, 0, totalBytes);
          if (!ptr)
          {
            CloseHandle(mapping);
            return false;
          }
          this->handle_ = mapping;
          this->base_ = static_cast<uint8_t *>(ptr);
          this->mappedBytes_ = totalBytes;
          this->shmName_ = detail::NormalizePosixShmName(_shmName);
          return true;
#else
          const std::string posixName = detail::NormalizePosixShmName(_shmName);
          int fd = shm_open(posixName.c_str(), O_RDWR, 0600);
          if (fd < 0)
            return false;

          struct stat st{};
          if (fstat(fd, &st) != 0 ||
              static_cast<size_t>(st.st_size) < sizeof(ShmViewportHeader))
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

          const auto *hdr = reinterpret_cast<const ShmViewportHeader *>(ptr);
          std::atomic_thread_fence(std::memory_order_acquire);
          if (hdr->magic != kShmViewportMagic ||
              hdr->version != kShmViewportVersion ||
              hdr->width == 0 || hdr->height == 0 ||
              hdr->slot_size_bytes == 0)
          {
            munmap(ptr, totalBytes);
            ::close(fd);
            return false;
          }
          for (uint32_t i = 0; i < kShmViewportSlots; ++i)
          {
            if (hdr->slot_offsets[i] > totalBytes ||
                hdr->slot_size_bytes > totalBytes - hdr->slot_offsets[i])
            {
              munmap(ptr, totalBytes);
              ::close(fd);
              return false;
            }
          }

          this->fd_ = fd;
          this->base_ = static_cast<uint8_t *>(ptr);
          this->mappedBytes_ = totalBytes;
          this->shmName_ = posixName;
          return true;
#endif
        }

        public: void Close()
        {
          if (this->holdingSlot_)
            this->Release();
          if (this->base_)
          {
#ifdef _WIN32
            UnmapViewOfFile(this->base_);
#elif !defined(__EMSCRIPTEN__)
            munmap(this->base_, this->mappedBytes_);
#endif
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
          this->shmName_.clear();
        }

        public: bool IsOpen() const { return this->base_ != nullptr; }
        public: const std::string &ShmName() const { return this->shmName_; }
        public: const ShmViewportHeader *Header() const
        {
          return reinterpret_cast<const ShmViewportHeader *>(this->base_);
        }
        public: uint32_t Generation() const
        {
          return this->base_
              ? this->Header()->generation.load(std::memory_order_acquire) : 0u;
        }
        public: uint64_t LatestFrameId() const
        {
          return this->base_
              ? this->Header()->frame_id.load(std::memory_order_acquire) : 0ull;
        }
        public: float LatestRenderMs() const
        {
          return this->base_
              ? this->Header()->render_ms.load(std::memory_order_acquire) : 0.0f;
        }
        public: float LatestFps() const
        {
          return this->base_
              ? this->Header()->fps.load(std::memory_order_acquire) : 0.0f;
        }
        public: uint32_t Width() const
        {
          return this->base_ ? this->Header()->width : 0u;
        }
        public: uint32_t Height() const
        {
          return this->base_ ? this->Header()->height : 0u;
        }
        public: uint32_t StrideBytes() const
        {
          return this->base_ ? this->Header()->stride_bytes : 0u;
        }
        public: ShmPixelFormat PixelFormat() const
        {
          return this->base_
              ? static_cast<ShmPixelFormat>(this->Header()->pixel_format)
              : ShmPixelFormat::RGBA8_SRGB;
        }

        /// \brief Lock-free acquire of the latest published frame slot.
        /// If _minFrameId > 0 and no frame newer than _minFrameId is available,
        /// returns false without holding a slot.
        /// Caller MUST call Release() after consuming _out.data.
        public: bool AcquireLatest(ShmFrameView &_out, uint64_t _minFrameId = 0)
        {
          if (!this->base_)
          {
            this->holdingSlot_ = false;
            return false;
          }
          auto *hdr = reinterpret_cast<ShmViewportHeader *>(this->base_);
          uint32_t slot = hdr->latest_slot.load(std::memory_order_acquire);
          if (slot >= kShmViewportSlots)
          {
            this->holdingSlot_ = false;
            return false;
          }

          // Dekker-verified lock-free pin: confirm latest_slot stayed equal to
          // reader_slot after storing reader_slot with seq_cst so the writer
          // cannot recycle this slot while we read it.
          bool pinned = false;
          for (int attempt = 0; attempt < 4; ++attempt)
          {
            hdr->reader_slot.store(slot, std::memory_order_seq_cst);
            const uint32_t confirm =
                hdr->latest_slot.load(std::memory_order_seq_cst);
            if (confirm == slot)
            {
              pinned = true;
              break;
            }
            slot = confirm;
            if (slot >= kShmViewportSlots)
            {
              hdr->reader_slot.store(kShmReaderNone, std::memory_order_release);
              this->holdingSlot_ = false;
              return false;
            }
          }

          if (!pinned)
          {
            hdr->reader_slot.store(kShmReaderNone, std::memory_order_release);
            this->holdingSlot_ = false;
            return false;
          }

          const uint64_t fid = hdr->slot_frame_ids[slot];
          if (_minFrameId > 0 && fid <= _minFrameId)
          {
            hdr->reader_slot.store(kShmReaderNone, std::memory_order_release);
            this->holdingSlot_ = false;
            return false;
          }

          this->holdingSlot_ = true;
          _out.data = this->base_ + hdr->slot_offsets[slot];
          _out.slot = slot;
          _out.generation = hdr->generation.load(std::memory_order_acquire);
          _out.frame_id = fid;
          _out.width = hdr->width;
          _out.height = hdr->height;
          _out.stride_bytes = hdr->stride_bytes;
          _out.size_bytes = hdr->slot_size_bytes;
          _out.pixel_format = static_cast<ShmPixelFormat>(hdr->pixel_format);
          _out.render_ms = hdr->slot_render_ms[slot];
          _out.fps = hdr->slot_fps[slot];
          return true;
        }

        /// \brief RAII helper around AcquireLatest / Release.
        public: ScopedFrame AcquireScoped(uint64_t _minFrameId = 0)
        {
          ShmFrameView view;
          if (!this->AcquireLatest(view, _minFrameId))
            return ScopedFrame();
          return ScopedFrame(this, view);
        }

        /// \brief Release the currently held reader slot.
        public: void Release()
        {
          if (!this->base_)
          {
            this->holdingSlot_ = false;
            return;
          }
          auto *hdr = reinterpret_cast<ShmViewportHeader *>(this->base_);
          hdr->reader_slot.store(kShmReaderNone, std::memory_order_release);
          this->holdingSlot_ = false;
        }

        private: uint8_t *base_ = nullptr;
        private: size_t mappedBytes_ = 0;
        private: std::string shmName_;
        private: bool holdingSlot_ = false;
#ifdef _WIN32
        private: HANDLE handle_ = nullptr;
#elif !defined(__EMSCRIPTEN__)
        private: int fd_ = -1;
#endif
      };
    }  // namespace remote
    }
  }
}

#endif  // GZ_RENDERING_REMOTE_SHMVIEWPORTRING_HH_
