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
#ifndef GZ_RENDERING_REMOTE_SABCONTROLRING_HH_
#define GZ_RENDERING_REMOTE_SABCONTROLRING_HH_

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <string_view>
#include <vector>

#ifdef __EMSCRIPTEN__
  #include <emscripten.h>
#endif

#include "gz/rendering/config.hh"

namespace gz
{
  namespace rendering
  {
    inline namespace GZ_RENDERING_VERSION_NAMESPACE {
    namespace remote
    {
      namespace sab
      {
        /// \brief Magic identifier for the sab_control 512-byte header ("GZSB").
        static constexpr uint32_t kControlMagic = 0x475A5342u;

        /// \brief Binary layout version of the sab_control header.
        static constexpr uint32_t kControlVersion = 1u;

        /// \brief Cache-line-aligned header size at byte offset 0 of sab_control.
        static constexpr uint32_t kControlHeaderBytes = 512u;

        /// \brief Minimum total sab_control byte size required for two rings.
        static constexpr uint32_t kControlMinBytes = 1024u;

        /// \brief 4-byte length sentinel indicating wrap-to-0 in either SPSC ring.
        static constexpr uint32_t kWrapSentinel = 0xFFFFFFFFu;

        /// \brief Exact 6-byte Wire v2 WS/SAB frame prefix:
        /// [msg_type: u8][rpc_kind: u8][req_id: u32 LE].
        static constexpr uint32_t kWsFrameHeaderBytes = 6u;

        /// \brief Frame message types matching bevy_renderer/src/web_transport.rs.
        enum class WsMsgType : uint8_t
        {
          SceneDelta       = 1,
          ClientDisconnect = 2,
          RpcRequest       = 3,
          RpcReply         = 4,
        };

        /// \brief RPC kinds matching bevy_renderer/src/web_transport.rs.
        enum class WsRpcKind : uint8_t
        {
          None             = 0,
          Handshake        = 1,
          Snapshot         = 2,
          SceneMeta        = 3,
          RayPick          = 4,
          SensorBatch      = 5,
          ViewportConfig   = 6,
          AssetBlob        = 7,
          RendererSettings = 8,
        };

        /// \brief Exact 512-byte cache-line-aligned header at byte offset 0 of
        /// the standalone JS SharedArrayBuffer `sab_control` (shared byte-for-byte
        /// with Bevy `SharedArrayBufferV2Transport` and `gzweb` `ServerlessGazebo`).
        struct alignas(64) SabControlHeader
        {
          // --- Cache line 0 (offset 0..63): static geometry metadata ---
          uint32_t magic;            // offset   0 (0x475A5342 "GZSB")
          uint32_t version;          // offset   4 (1)
          uint32_t sim_to_ren_off;   // offset   8 (512)
          uint32_t sim_to_ren_cap;   // offset  12 (4-byte aligned)
          uint32_t ren_to_sim_off;   // offset  16 (4-byte aligned)
          uint32_t ren_to_sim_cap;   // offset  20 (4-byte aligned)
          uint32_t flags;            // offset  24 (0)
          uint32_t reserved;         // offset  28 (0)
          uint8_t  pad0[32];         // offset  32..63

          // --- Cache line 1 (offset 64..127): sim_to_ren producer head ---
          std::atomic<int32_t> sim_to_ren_write_head;  // offset  64 (i32[16])
          uint8_t              pad1[60];               // offset  68..127

          // --- Cache line 2 (offset 128..191): sim_to_ren consumer tail + notify ---
          std::atomic<int32_t> sim_to_ren_read_tail;   // offset 128 (i32[32])
          std::atomic<int32_t> sim_to_ren_notify_seq;  // offset 132 (i32[33])
          uint8_t              pad2[56];               // offset 136..191

          // --- Cache line 3 (offset 192..255): ren_to_sim producer head ---
          std::atomic<int32_t> ren_to_sim_write_head;  // offset 192 (i32[48])
          uint8_t              pad3[60];               // offset 196..255

          // --- Cache line 4 (offset 256..319): ren_to_sim consumer tail + notify ---
          std::atomic<int32_t> ren_to_sim_read_tail;   // offset 256 (i32[64])
          std::atomic<int32_t> ren_to_sim_notify_seq;  // offset 260 (i32[65])
          uint8_t              pad4[56];               // offset 264..319

          // --- Cache lines 5..7 (offset 320..511): reserved ---
          uint8_t              reserved_tail[192];     // offset 320..511
        };

        static_assert(sizeof(SabControlHeader) == kControlHeaderBytes,
                      "SabControlHeader must be exactly 512 bytes");
        static_assert(offsetof(SabControlHeader, magic) == 0u,
                      "magic offset mismatch");
        static_assert(offsetof(SabControlHeader, version) == 4u,
                      "version offset mismatch");
        static_assert(offsetof(SabControlHeader, sim_to_ren_off) == 8u,
                      "sim_to_ren_off offset mismatch");
        static_assert(offsetof(SabControlHeader, sim_to_ren_cap) == 12u,
                      "sim_to_ren_cap offset mismatch");
        static_assert(offsetof(SabControlHeader, ren_to_sim_off) == 16u,
                      "ren_to_sim_off offset mismatch");
        static_assert(offsetof(SabControlHeader, ren_to_sim_cap) == 20u,
                      "ren_to_sim_cap offset mismatch");
        static_assert(offsetof(SabControlHeader, sim_to_ren_write_head) == 64u,
                      "sim_to_ren_write_head offset mismatch");
        static_assert(offsetof(SabControlHeader, sim_to_ren_read_tail) == 128u,
                      "sim_to_ren_read_tail offset mismatch");
        static_assert(offsetof(SabControlHeader, sim_to_ren_notify_seq) == 132u,
                      "sim_to_ren_notify_seq offset mismatch");
        static_assert(offsetof(SabControlHeader, ren_to_sim_write_head) == 192u,
                      "ren_to_sim_write_head offset mismatch");
        static_assert(offsetof(SabControlHeader, ren_to_sim_read_tail) == 256u,
                      "ren_to_sim_read_tail offset mismatch");
        static_assert(offsetof(SabControlHeader, ren_to_sim_notify_seq) == 260u,
                      "ren_to_sim_notify_seq offset mismatch");
        static_assert(std::atomic<int32_t>::is_always_lock_free,
                      "SabControlHeader requires lock-free 32-bit atomics");

        inline constexpr uint32_t Align4(uint32_t _v)
        {
          return (_v + 3u) & ~3u;
        }

        inline uint32_t ReadU32LE(const uint8_t *_p)
        {
          return static_cast<uint32_t>(_p[0]) |
                 (static_cast<uint32_t>(_p[1]) << 8) |
                 (static_cast<uint32_t>(_p[2]) << 16) |
                 (static_cast<uint32_t>(_p[3]) << 24);
        }

        inline void WriteU32LE(uint8_t *_p, uint32_t _v)
        {
          _p[0] = static_cast<uint8_t>(_v & 0xFFu);
          _p[1] = static_cast<uint8_t>((_v >> 8) & 0xFFu);
          _p[2] = static_cast<uint8_t>((_v >> 16) & 0xFFu);
          _p[3] = static_cast<uint8_t>((_v >> 24) & 0xFFu);
        }

        inline bool EndsWith(std::string_view _s, std::string_view _suffix)
        {
          return _s.size() >= _suffix.size() &&
                 _s.compare(_s.size() - _suffix.size(), _suffix.size(), _suffix) == 0;
        }

        /// \brief Map a Wire Protocol v2 pub keyexpr to its 6-byte WS/SAB msg_type.
        inline WsMsgType KeyExprToWsMsgType(std::string_view _keyExpr)
        {
          if (EndsWith(_keyExpr, "/pub/client_disconnect"))
            return WsMsgType::ClientDisconnect;
          return WsMsgType::SceneDelta;
        }

        /// \brief Map a Wire Protocol v2 RPC keyexpr to its 6-byte WS/SAB rpc_kind.
        inline WsRpcKind KeyExprToWsRpcKind(std::string_view _keyExpr)
        {
          if (EndsWith(_keyExpr, "/rpc/handshake"))
            return WsRpcKind::Handshake;
          if (EndsWith(_keyExpr, "/rpc/snapshot"))
            return WsRpcKind::Snapshot;
          if (EndsWith(_keyExpr, "/rpc/scene_meta"))
            return WsRpcKind::SceneMeta;
          if (EndsWith(_keyExpr, "/rpc/ray_pick"))
            return WsRpcKind::RayPick;
          if (EndsWith(_keyExpr, "/rpc/sensor_batch"))
            return WsRpcKind::SensorBatch;
          if (EndsWith(_keyExpr, "/rpc/viewport_config"))
            return WsRpcKind::ViewportConfig;
          if (EndsWith(_keyExpr, "/rpc/asset_blob"))
            return WsRpcKind::AssetBlob;
          if (EndsWith(_keyExpr, "/rpc/renderer_settings"))
            return WsRpcKind::RendererSettings;
          return WsRpcKind::None;
        }

        /// \brief Decoded 6-byte framed Wire v2 record from sab_control.
        struct SabFrame
        {
          WsMsgType msg_type = WsMsgType::SceneDelta;
          WsRpcKind rpc_kind = WsRpcKind::None;
          uint32_t req_id = 0;
          std::vector<uint8_t> payload;
        };

        enum class PushStatus
        {
          Ok = 0,
          Full = 1,
          InvalidArg = 2,
        };

        enum class PopStatus
        {
          Ok = 0,
          Empty = 1,
          BufferTooSmall = 2,
          Corrupt = 3,
        };

        /// \brief Portable C++ SPSC dual-ring engine operating on a raw memory
        /// region matching the exact 512-byte sab_control binary layout.
        /// Used directly in native C++ unit/stress tests and mirrors the
        /// Emscripten EM_ASM/Atomics implementation line-for-line.
        class SabControlRingView
        {
          public: SabControlRingView() = default;

          /// \brief Initialize a fresh 512-byte sab_control header using the
          /// default equal split:
          ///   half = (totalBytes / 2) & ~3
          ///   sim_to_ren = [512, half), ren_to_sim = [half, totalBytes & ~3).
          public: static bool InitHeader(uint8_t *_base, size_t _totalBytes)
          {
            if (!_base || _totalBytes < kControlMinBytes)
              return false;
            const uint32_t alignedTotal =
                static_cast<uint32_t>(_totalBytes & ~size_t{3u});
            const uint32_t half =
                static_cast<uint32_t>((_totalBytes / 2u) & ~size_t{3u});
            if (half <= kControlHeaderBytes + 64u ||
                alignedTotal <= half + 64u)
            {
              return false;
            }
            std::memset(_base, 0, kControlHeaderBytes);
            auto *hdr = reinterpret_cast<SabControlHeader *>(_base);
            hdr->version = kControlVersion;
            hdr->sim_to_ren_off = kControlHeaderBytes;
            hdr->sim_to_ren_cap = half - kControlHeaderBytes;
            hdr->ren_to_sim_off = half;
            hdr->ren_to_sim_cap = alignedTotal - half;
            hdr->flags = 0u;
            hdr->reserved = 0u;
            hdr->sim_to_ren_write_head.store(0, std::memory_order_relaxed);
            hdr->sim_to_ren_read_tail.store(0, std::memory_order_relaxed);
            hdr->sim_to_ren_notify_seq.store(0, std::memory_order_relaxed);
            hdr->ren_to_sim_write_head.store(0, std::memory_order_relaxed);
            hdr->ren_to_sim_read_tail.store(0, std::memory_order_relaxed);
            hdr->ren_to_sim_notify_seq.store(0, std::memory_order_relaxed);
            std::atomic_thread_fence(std::memory_order_release);
            hdr->magic = kControlMagic;
            std::atomic_thread_fence(std::memory_order_release);
            return true;
          }

          /// \brief Attach to an existing (or uninitialized) sab_control buffer.
          public: bool Attach(
              uint8_t *_base, size_t _totalBytes, bool _initIfUnset = true)
          {
            this->Reset();
            if (!_base || _totalBytes < kControlMinBytes)
              return false;
            std::atomic_thread_fence(std::memory_order_acquire);
            auto *hdr = reinterpret_cast<SabControlHeader *>(_base);
            if (hdr->magic != kControlMagic)
            {
              if (!_initIfUnset || !InitHeader(_base, _totalBytes))
                return false;
            }
            if (!ValidateHeader(hdr, _totalBytes))
              return false;
            this->base_ = _base;
            this->totalBytes_ = _totalBytes;
            this->simToRenOff_ = hdr->sim_to_ren_off;
            this->simToRenCap_ = hdr->sim_to_ren_cap;
            this->renToSimOff_ = hdr->ren_to_sim_off;
            this->renToSimCap_ = hdr->ren_to_sim_cap;
            return true;
          }

          public: void Reset()
          {
            this->base_ = nullptr;
            this->totalBytes_ = 0;
            this->simToRenOff_ = 0;
            this->simToRenCap_ = 0;
            this->renToSimOff_ = 0;
            this->renToSimCap_ = 0;
          }

          public: bool IsAttached() const { return this->base_ != nullptr; }
          public: uint32_t SimToRenOffset() const { return this->simToRenOff_; }
          public: uint32_t SimToRenCapacity() const { return this->simToRenCap_; }
          public: uint32_t RenToSimOffset() const { return this->renToSimOff_; }
          public: uint32_t RenToSimCapacity() const { return this->renToSimCap_; }

          public: SabControlHeader *Header() const
          {
            return reinterpret_cast<SabControlHeader *>(this->base_);
          }

          public: int32_t SimToRenNotifySeq() const
          {
            return this->base_
                ? this->Header()->sim_to_ren_notify_seq.load(
                      std::memory_order_acquire)
                : 0;
          }

          public: int32_t RenToSimNotifySeq() const
          {
            return this->base_
                ? this->Header()->ren_to_sim_notify_seq.load(
                      std::memory_order_acquire)
                : 0;
          }

          public: PushStatus TryPushSimToRen(
              WsMsgType _msgType,
              WsRpcKind _rpcKind,
              uint32_t _reqId,
              const uint8_t *_payload,
              uint32_t _payloadLen)
          {
            if (!this->base_)
              return PushStatus::InvalidArg;
            auto *hdr = this->Header();
            return TryPushRing(
                this->base_ + this->simToRenOff_,
                this->simToRenCap_,
                hdr->sim_to_ren_write_head,
                hdr->sim_to_ren_read_tail,
                hdr->sim_to_ren_notify_seq,
                _msgType, _rpcKind, _reqId, _payload, _payloadLen);
          }

          public: PushStatus TryPushRenToSim(
              WsMsgType _msgType,
              WsRpcKind _rpcKind,
              uint32_t _reqId,
              const uint8_t *_payload,
              uint32_t _payloadLen)
          {
            if (!this->base_)
              return PushStatus::InvalidArg;
            auto *hdr = this->Header();
            return TryPushRing(
                this->base_ + this->renToSimOff_,
                this->renToSimCap_,
                hdr->ren_to_sim_write_head,
                hdr->ren_to_sim_read_tail,
                hdr->ren_to_sim_notify_seq,
                _msgType, _rpcKind, _reqId, _payload, _payloadLen);
          }

          public: PopStatus TryPopSimToRen(SabFrame &_out)
          {
            if (!this->base_)
              return PopStatus::Corrupt;
            auto *hdr = this->Header();
            return TryPopRing(
                this->base_ + this->simToRenOff_,
                this->simToRenCap_,
                hdr->sim_to_ren_write_head,
                hdr->sim_to_ren_read_tail,
                _out);
          }

          public: PopStatus TryPopRenToSim(SabFrame &_out)
          {
            if (!this->base_)
              return PopStatus::Corrupt;
            auto *hdr = this->Header();
            return TryPopRing(
                this->base_ + this->renToSimOff_,
                this->renToSimCap_,
                hdr->ren_to_sim_write_head,
                hdr->ren_to_sim_read_tail,
                _out);
          }

          /// \brief Pop into a caller-supplied fixed buffer. Returns
          /// BufferTooSmall with _outPayloadLen set (without consuming
          /// read_tail) if _dstCap < payload_len.
          public: PopStatus TryPopRenToSimInto(
              WsMsgType &_outMsgType,
              WsRpcKind &_outRpcKind,
              uint32_t &_outReqId,
              uint8_t *_dst,
              uint32_t _dstCap,
              uint32_t &_outPayloadLen)
          {
            if (!this->base_)
              return PopStatus::Corrupt;
            auto *hdr = this->Header();
            return TryPopRingInto(
                this->base_ + this->renToSimOff_,
                this->renToSimCap_,
                hdr->ren_to_sim_write_head,
                hdr->ren_to_sim_read_tail,
                _outMsgType, _outRpcKind, _outReqId,
                _dst, _dstCap, _outPayloadLen);
          }

          private: static bool ValidateHeader(
              const SabControlHeader *_hdr, size_t _totalBytes)
          {
            if (!_hdr || _hdr->magic != kControlMagic ||
                _hdr->version != kControlVersion)
            {
              return false;
            }
            auto okSlice = [_totalBytes](uint32_t _off, uint32_t _cap) -> bool
            {
              if (_off < kControlHeaderBytes || _cap < 64u)
                return false;
              if ((_off & 3u) != 0u || (_cap & 3u) != 0u)
                return false;
              const uint64_t end =
                  static_cast<uint64_t>(_off) + static_cast<uint64_t>(_cap);
              return end <= static_cast<uint64_t>(_totalBytes);
            };
            if (!okSlice(_hdr->sim_to_ren_off, _hdr->sim_to_ren_cap) ||
                !okSlice(_hdr->ren_to_sim_off, _hdr->ren_to_sim_cap))
            {
              return false;
            }
            // Ensure the two rings do not overlap.
            const uint64_t s0 = _hdr->sim_to_ren_off;
            const uint64_t e0 = s0 + _hdr->sim_to_ren_cap;
            const uint64_t s1 = _hdr->ren_to_sim_off;
            const uint64_t e1 = s1 + _hdr->ren_to_sim_cap;
            if (!(e0 <= s1 || e1 <= s0))
              return false;
            return true;
          }

          private: static void WriteRecordAt(
              uint8_t *_ring,
              uint32_t _offset,
              uint32_t _recordLen,
              uint32_t _need,
              WsMsgType _msgType,
              WsRpcKind _rpcKind,
              uint32_t _reqId,
              const uint8_t *_payload,
              uint32_t _payloadLen)
          {
            uint8_t *p = _ring + _offset;
            WriteU32LE(p, _recordLen);
            p[4] = static_cast<uint8_t>(_msgType);
            p[5] = static_cast<uint8_t>(_rpcKind);
            WriteU32LE(p + 6, _reqId);
            if (_payloadLen > 0u && _payload)
              std::memcpy(p + 10, _payload, _payloadLen);
            const uint32_t written = 4u + _recordLen;
            if (_need > written)
              std::memset(p + written, 0, _need - written);
          }

          private: static PushStatus TryPushRing(
              uint8_t *_ring,
              uint32_t _cap,
              std::atomic<int32_t> &_writeHead,
              std::atomic<int32_t> &_readTail,
              std::atomic<int32_t> &_notifySeq,
              WsMsgType _msgType,
              WsRpcKind _rpcKind,
              uint32_t _reqId,
              const uint8_t *_payload,
              uint32_t _payloadLen)
          {
            if (_payloadLen > 0u && !_payload)
              return PushStatus::InvalidArg;
            if (_payloadLen > _cap)
              return PushStatus::InvalidArg;
            const uint64_t recLen64 =
                static_cast<uint64_t>(kWsFrameHeaderBytes) +
                static_cast<uint64_t>(_payloadLen);
            if (recLen64 >= kWrapSentinel)
              return PushStatus::InvalidArg;
            const uint32_t recLen = static_cast<uint32_t>(recLen64);
            const uint64_t need64 = (4ull + recLen64 + 3ull) & ~3ull;
            // Must always leave >= 4 bytes unused so full != empty.
            if (need64 + 4ull > static_cast<uint64_t>(_cap))
              return PushStatus::InvalidArg;
            const uint32_t need = static_cast<uint32_t>(need64);

            const uint32_t w = static_cast<uint32_t>(
                _writeHead.load(std::memory_order_relaxed));
            const uint32_t r = static_cast<uint32_t>(
                _readTail.load(std::memory_order_acquire));
            if (w >= _cap || r >= _cap || (w & 3u) != 0u || (r & 3u) != 0u)
              return PushStatus::InvalidArg;

            uint32_t nextW = 0u;
            if (w >= r)
            {
              if (w + need < _cap)
              {
                WriteRecordAt(_ring, w, recLen, need, _msgType, _rpcKind,
                              _reqId, _payload, _payloadLen);
                nextW = w + need;
              }
              else if (w + need == _cap)
              {
                // Exact fit to end of buffer: wraps to 0, allowed iff r > 0.
                if (r == 0u)
                  return PushStatus::Full;
                WriteRecordAt(_ring, w, recLen, need, _msgType, _rpcKind,
                              _reqId, _payload, _payloadLen);
                nextW = 0u;
              }
              else
              {
                // Tail cannot hold record; wrap to 0 if [0, need) leaves >= 4B before r.
                if (r < need + 4u)
                  return PushStatus::Full;
                // Write record at 0 and wrap sentinel at w before publishing write_head.
                WriteRecordAt(_ring, 0u, recLen, need, _msgType, _rpcKind,
                              _reqId, _payload, _payloadLen);
                WriteU32LE(_ring + w, kWrapSentinel);
                nextW = need;
              }
            }
            else
            {
              // w < r: contiguous space is [w, r), keep >= 4 bytes unused.
              if (w + need + 4u > r)
                return PushStatus::Full;
              WriteRecordAt(_ring, w, recLen, need, _msgType, _rpcKind,
                            _reqId, _payload, _payloadLen);
              nextW = w + need;
            }

            _writeHead.store(static_cast<int32_t>(nextW),
                             std::memory_order_release);
            _notifySeq.fetch_add(1, std::memory_order_acq_rel);
            return PushStatus::Ok;
          }

          private: static PopStatus TryPopRingInto(
              const uint8_t *_ring,
              uint32_t _cap,
              std::atomic<int32_t> &_writeHead,
              std::atomic<int32_t> &_readTail,
              WsMsgType &_outMsgType,
              WsRpcKind &_outRpcKind,
              uint32_t &_outReqId,
              uint8_t *_dst,
              uint32_t _dstCap,
              uint32_t &_outPayloadLen)
          {
            const uint32_t w = static_cast<uint32_t>(
                _writeHead.load(std::memory_order_acquire));
            uint32_t r = static_cast<uint32_t>(
                _readTail.load(std::memory_order_relaxed));
            if (r == w)
              return PopStatus::Empty;
            if (w >= _cap || r >= _cap || (w & 3u) != 0u || (r & 3u) != 0u)
              return PopStatus::Corrupt;

            uint32_t recLen = ReadU32LE(_ring + r);
            if (recLen == kWrapSentinel)
            {
              r = 0u;
              _readTail.store(0, std::memory_order_release);
              if (r == w)
                return PopStatus::Empty;
              recLen = ReadU32LE(_ring + r);
            }
            if (recLen < kWsFrameHeaderBytes || recLen == kWrapSentinel)
              return PopStatus::Corrupt;
            const uint32_t need = Align4(4u + recLen);
            if (r + need > _cap)
              return PopStatus::Corrupt;

            const uint32_t payloadLen = recLen - kWsFrameHeaderBytes;
            _outPayloadLen = payloadLen;
            if (payloadLen > _dstCap)
              return PopStatus::BufferTooSmall;

            const uint8_t *p = _ring + r;
            _outMsgType = static_cast<WsMsgType>(p[4]);
            _outRpcKind = static_cast<WsRpcKind>(p[5]);
            _outReqId = ReadU32LE(p + 6);
            if (payloadLen > 0u && _dst)
              std::memcpy(_dst, p + 10, payloadLen);

            uint32_t nextR = r + need;
            if (nextR == _cap)
              nextR = 0u;
            _readTail.store(static_cast<int32_t>(nextR),
                            std::memory_order_release);
            return PopStatus::Ok;
          }

          private: static PopStatus TryPopRing(
              const uint8_t *_ring,
              uint32_t _cap,
              std::atomic<int32_t> &_writeHead,
              std::atomic<int32_t> &_readTail,
              SabFrame &_out)
          {
            uint32_t needed = 0u;
            WsMsgType mt = WsMsgType::SceneDelta;
            WsRpcKind rk = WsRpcKind::None;
            uint32_t reqId = 0u;
            PopStatus st = TryPopRingInto(
                _ring, _cap, _writeHead, _readTail,
                mt, rk, reqId,
                _out.payload.data(),
                static_cast<uint32_t>(_out.payload.size()),
                needed);
            if (st == PopStatus::BufferTooSmall)
            {
              _out.payload.resize(needed);
              st = TryPopRingInto(
                  _ring, _cap, _writeHead, _readTail,
                  mt, rk, reqId,
                  _out.payload.data(),
                  static_cast<uint32_t>(_out.payload.size()),
                  needed);
            }
            if (st == PopStatus::Ok)
            {
              _out.msg_type = mt;
              _out.rpc_kind = rk;
              _out.req_id = reqId;
              _out.payload.resize(needed);
            }
            return st;
          }

          private: uint8_t *base_ = nullptr;
          private: size_t totalBytes_ = 0;
          private: uint32_t simToRenOff_ = 0;
          private: uint32_t simToRenCap_ = 0;
          private: uint32_t renToSimOff_ = 0;
          private: uint32_t renToSimCap_ = 0;
        };

#ifdef __EMSCRIPTEN__
        /// \brief Initialize or attach to `globalThis.__gzSabControl` (with
        /// `Module.__gzSabControl` fallback) and cache JS typed array views.
        /// Safe to include in multiple translation units (header-only inline).
        inline bool EmSabControlInit()
        {
          return EM_ASM_INT({
            const sab =
                (typeof globalThis !== 'undefined' && globalThis.__gzSabControl) ||
                (typeof Module !== 'undefined' && Module.__gzSabControl) || null;
            if (!sab || !(sab instanceof SharedArrayBuffer) || sab.byteLength < 1024) {
              return 0;
            }
            let st = globalThis.__gzSabControlState;
            if (!st || st.sab !== sab) {
              const i32 = new Int32Array(sab);
              const u8 = new Uint8Array(sab);
              const dv = new DataView(sab);
              const MAGIC = 0x475A5342 | 0;
              if (Atomics.load(i32, 0) !== MAGIC) {
                const total = sab.byteLength & ~3;
                const half = (sab.byteLength >>> 1) & ~3;
                if (half <= 512 + 64 || total <= half + 64) {
                  return 0;
                }
                u8.fill(0, 0, 512);
                dv.setUint32(4, 1, true);
                dv.setUint32(8, 512, true);
                dv.setUint32(12, half - 512, true);
                dv.setUint32(16, half, true);
                dv.setUint32(20, total - half, true);
                dv.setUint32(24, 0, true);
                dv.setUint32(28, 0, true);
                Atomics.store(i32, 16, 0);
                Atomics.store(i32, 32, 0);
                Atomics.store(i32, 33, 0);
                Atomics.store(i32, 48, 0);
                Atomics.store(i32, 64, 0);
                Atomics.store(i32, 65, 0);
                Atomics.store(i32, 0, MAGIC);
              }
              const ver = dv.getUint32(4, true);
              const s2rOff = dv.getUint32(8, true);
              const s2rCap = dv.getUint32(12, true);
              const r2sOff = dv.getUint32(16, true);
              const r2sCap = dv.getUint32(20, true);
              if (ver !== 1 ||
                  s2rOff < 512 || s2rCap < 64 || (s2rOff & 3) !== 0 || (s2rCap & 3) !== 0 ||
                  r2sOff < 512 || r2sCap < 64 || (r2sOff & 3) !== 0 || (r2sCap & 3) !== 0 ||
                  s2rOff + s2rCap > sab.byteLength ||
                  r2sOff + r2sCap > sab.byteLength ||
                  !(s2rOff + s2rCap <= r2sOff || r2sOff + r2sCap <= s2rOff)) {
                return 0;
              }
              st = ({
                sab: sab,
                i32: i32,
                u8: u8,
                dv: dv,
                s2rOff: s2rOff,
                s2rCap: s2rCap,
                r2sOff: r2sOff,
                r2sCap: r2sCap
              });
              globalThis.__gzSabControlState = st;
            }
            return 1;
          }) != 0;
        }

        /// \brief Push a 6-byte framed Wire v2 record into `sab_control`
        /// sim_to_ren, waiting up to _timeoutMs if the ring is temporarily full.
        inline bool EmSabPushSimToRen(
            WsMsgType _msgType,
            WsRpcKind _rpcKind,
            uint32_t _reqId,
            const uint8_t *_payload,
            uint32_t _payloadLen,
            int32_t _timeoutMs = 5000)
        {
          return EM_ASM_INT({
            const st = globalThis.__gzSabControlState;
            if (!st) return 0;
            const msgType = $0 & 0xFF;
            const rpcKind = $1 & 0xFF;
            const reqId = $2 >>> 0;
            const ptr = $3 >>> 0;
            const payloadLen = $4 >>> 0;
            const timeoutMs = $5 | 0;

            const i32 = st.i32;
            const u8 = st.u8;
            const dv = st.dv;
            const base = st.s2rOff;
            const cap = st.s2rCap;

            if (payloadLen > cap) return 0;
            const recLen = 6 + payloadLen;
            const need = ((4 + recLen + 3) & ~3) >>> 0;
            if (need + 4 > cap) return 0;

            const nowFn = (typeof performance !== 'undefined' && performance.now)
                ? () => performance.now()
                : () => Date.now();
            const deadline = timeoutMs > 0 ? nowFn() + timeoutMs : 0;

            const writeAt = (off) => {
              const pos = base + off;
              dv.setUint32(pos, recLen >>> 0, true);
              u8[pos + 4] = msgType;
              u8[pos + 5] = rpcKind;
              dv.setUint32(pos + 6, reqId, true);
              if (payloadLen > 0) {
                u8.set(HEAPU8.subarray(ptr, ptr + payloadLen), pos + 10);
              }
              const padStart = 4 + recLen;
              for (let k = padStart; k < need; ++k) {
                u8[pos + k] = 0;
              }
            };

            for (;;) {
              const w = Atomics.load(i32, 16) >>> 0;
              const r = Atomics.load(i32, 32) >>> 0;
              let nextW = -1;
              if (w >= r) {
                if (w + need < cap) {
                  writeAt(w);
                  nextW = w + need;
                } else if (w + need === cap) {
                  if (r > 0) {
                    writeAt(w);
                    nextW = 0;
                  }
                } else if (r >= need + 4) {
                  writeAt(0);
                  dv.setUint32(base + w, 0xFFFFFFFF, true);
                  nextW = need;
                }
              } else {
                if (w + need + 4 <= r) {
                  writeAt(w);
                  nextW = w + need;
                }
              }

              if (nextW >= 0) {
                Atomics.store(i32, 16, nextW | 0);
                Atomics.add(i32, 33, 1);
                Atomics.notify(i32, 33, 1);
                return 1;
              }

              if (timeoutMs <= 0) return 0;
              const rem = Math.ceil(deadline - nowFn());
              if (rem <= 0) return 0;
              try {
                Atomics.wait(i32, 32, r | 0, Math.min(rem, 2));
              } catch (e) {
                return 0;
              }
            }
          },
          static_cast<int32_t>(_msgType),
          static_cast<int32_t>(_rpcKind),
          static_cast<int32_t>(_reqId),
          reinterpret_cast<uintptr_t>(_payload),
          static_cast<int32_t>(_payloadLen),
          _timeoutMs) != 0;
        }

        /// \brief Wait for and pop one 6-byte framed Wire v2 record from
        /// `sab_control` ren_to_sim using lost-wakeup-free Atomics.wait on
        /// ren_to_sim.notify_seq (Int32Array[65]).
        /// Returns:
        ///   1 = popped record (outputs populated)
        ///   0 = timed out (empty)
        ///  -1 = error / corrupt
        ///  -2 = _dstCap too small (*_outPayloadLen set to required size; ring
        ///       NOT consumed so caller can resize and retry immediately)
        inline int EmSabWaitPopRenToSim(
            uint32_t *_outMsgTypeRpc,
            uint32_t *_outReqId,
            uint8_t *_dst,
            uint32_t _dstCap,
            uint32_t *_outPayloadLen,
            int32_t _timeoutMs)
        {
          return EM_ASM_INT({
            const st = globalThis.__gzSabControlState;
            if (!st) return -1;
            const outMtRkPtr = $0 >>> 0;
            const outReqIdPtr = $1 >>> 0;
            const dstPtr = $2 >>> 0;
            const dstCap = $3 >>> 0;
            const outLenPtr = $4 >>> 0;
            const timeoutMs = $5 | 0;

            const i32 = st.i32;
            const u8 = st.u8;
            const dv = st.dv;
            const base = st.r2sOff;
            const cap = st.r2sCap;

            const nowFn = (typeof performance !== 'undefined' && performance.now)
                ? () => performance.now()
                : () => Date.now();
            const deadline = timeoutMs > 0 ? nowFn() + timeoutMs : 0;

            for (;;) {
              // Sample notify_seq BEFORE checking write_head == read_tail to
              // eliminate lost wakeups.
              const prevSeq = Atomics.load(i32, 65);
              const w = Atomics.load(i32, 48) >>> 0;
              let r = Atomics.load(i32, 64) >>> 0;
              if (r !== w) {
                if (w >= cap || r >= cap || (w & 3) !== 0 || (r & 3) !== 0) {
                  return -1;
                }
                let recLen = dv.getUint32(base + r, true);
                if (recLen === 0xFFFFFFFF) {
                  r = 0;
                  Atomics.store(i32, 64, 0);
                  if (r === w) {
                    continue;
                  }
                  recLen = dv.getUint32(base + r, true);
                }
                if (recLen < 6 || recLen === 0xFFFFFFFF || recLen > cap) {
                  return -1;
                }
                const need = ((4 + recLen + 3) & ~3) >>> 0;
                if (r + need > cap) {
                  return -1;
                }
                const payloadLen = recLen - 6;
                if (payloadLen > dstCap) {
                  HEAPU32[outLenPtr >> 2] = payloadLen >>> 0;
                  return -2;
                }
                const pos = base + r;
                const msgType = u8[pos + 4];
                const rpcKind = u8[pos + 5];
                const reqId = dv.getUint32(pos + 6, true);
                if (payloadLen > 0) {
                  HEAPU8.set(u8.subarray(pos + 10, pos + 10 + payloadLen), dstPtr);
                }
                let nextR = r + need;
                if (nextR === cap) nextR = 0;
                Atomics.store(i32, 64, nextR | 0);
                Atomics.notify(i32, 64, 1);
                HEAPU32[outMtRkPtr >> 2] =
                    ((msgType & 0xFF) | ((rpcKind & 0xFF) << 8)) >>> 0;
                HEAPU32[outReqIdPtr >> 2] = reqId >>> 0;
                HEAPU32[outLenPtr >> 2] = payloadLen >>> 0;
                return 1;
              }

              if (timeoutMs <= 0) return 0;
              const rem = Math.ceil(deadline - nowFn());
              if (rem <= 0) return 0;
              let waitRes = 'timed-out';
              try {
                waitRes = Atomics.wait(i32, 65, prevSeq, rem);
              } catch (e) {
                return 0;
              }
              if (waitRes === 'timed-out') {
                const w2 = Atomics.load(i32, 48) >>> 0;
                const r2 = Atomics.load(i32, 64) >>> 0;
                if (w2 === r2) return 0;
              }
            }
          },
          reinterpret_cast<uintptr_t>(_outMsgTypeRpc),
          reinterpret_cast<uintptr_t>(_outReqId),
          reinterpret_cast<uintptr_t>(_dst),
          static_cast<int32_t>(_dstCap),
          reinterpret_cast<uintptr_t>(_outPayloadLen),
          _timeoutMs);
        }
#endif  // __EMSCRIPTEN__
      }  // namespace sab
    }  // namespace remote
    }
  }
}

#endif  // GZ_RENDERING_REMOTE_SABCONTROLRING_HH_
