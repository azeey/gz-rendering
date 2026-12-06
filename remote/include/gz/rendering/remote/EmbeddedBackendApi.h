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
#ifndef GZ_RENDERING_REMOTE_EMBEDDEDBACKENDAPI_H_
#define GZ_RENDERING_REMOTE_EMBEDDEDBACKENDAPI_H_

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/// \brief C-ABI version for gz_embedded_renderer_v1_t.
#define GZ_EMBEDDED_RENDERER_ABI_VERSION 1u

/// \brief C-ABI version for gz_inproc_api_t.
#define GZ_INPROC_API_VERSION 1u

/// \brief Required alignment (bytes) for allocations returned by
/// gz_inproc_api_t::alloc_inproc_pool (16 KiB matches Apple Silicon VM page
/// size and is a multiple of 4 KiB x86/Linux pages, enabling zero-copy Metal
/// MTLDevice::newBufferWithBytesNoCopy).
#define GZ_INPROC_POOL_ALIGNMENT 16384u

/// \brief C symbol name exported by embedded renderer backend shared libraries
/// (e.g. libgz_embedded_filament.{dylib,so}, libgz_bevy_renderer.{dylib,so}).
#define GZ_EMBEDDED_RENDERER_GET_API_SYMBOL "gz_embedded_renderer_get_api"

#if defined(_WIN32)
  #if defined(GZ_RENDERING_REMOTE_IN_LIB)
    #define GZ_RENDERING_REMOTE_C_API __declspec(dllexport)
  #else
    #define GZ_RENDERING_REMOTE_C_API
  #endif
#elif defined(__GNUC__) || defined(__clang__)
  #define GZ_RENDERING_REMOTE_C_API __attribute__((visibility("default")))
#else
  #define GZ_RENDERING_REMOTE_C_API
#endif

/// \brief Callback invoked for each published message on a subscribed
/// in-process topic. `_data` is valid only for the duration of the callback.
typedef void (*gz_inproc_sub_cb_t)(
    const uint8_t *_data,
    size_t _len,
    void *_user_data);

/// \brief Reply emitter passed into a queryable handler.
/// May be called 0, 1, or multiple times (e.g. chunked Snapshot replies) before
/// the queryable handler returns. Returns 1 if the caller accepted the reply,
/// 0 otherwise.
typedef int (*gz_inproc_reply_fn_t)(
    void *_reply_ctx,
    const uint8_t *_data,
    size_t _len);

/// \brief Queryable handler registered on an in-process bus topic.
/// Invoked on the querying thread; the handler may forward work to its
/// background render thread, wait up to `_timeout_ms`, emit 0..N replies via
/// `_reply_fn(_reply_ctx, data, len)`, and then return.
typedef void (*gz_inproc_queryable_cb_t)(
    const uint8_t *_req_data,
    size_t _req_len,
    uint64_t _timeout_ms,
    void *_reply_ctx,
    gz_inproc_reply_fn_t _reply_fn,
    void *_user_data);

/// \brief Caller-supplied reply callback passed to gz_inproc_api_t::query.
/// Returns non-zero if the reply was accepted.
typedef int (*gz_inproc_query_reply_cb_t)(
    const uint8_t *_reply_data,
    size_t _reply_len,
    void *_user_data);

/// \brief Process-wide InProcBus + ref-counted 16 KiB-aligned InProcHeap pool
/// registry vtable owned by `libgz-rendering-remote` and passed into every
/// embedded backend's `start()` entrypoint so C++ and Rust `.dylib`/`.so`
/// plugins share ONE exact registry with zero duplicate static singletons.
typedef struct gz_inproc_api_t
{
  uint32_t api_version;  ///< Must equal GZ_INPROC_API_VERSION (1).
  uint32_t struct_size;  ///< Must equal sizeof(gz_inproc_api_t).

  /// \brief Publish a binary payload to all matching subscribers on `_bus` /
  /// `_topic`. Returns 1 on success, 0 on invalid arguments.
  int (*publish)(
      const char *_bus,
      const char *_topic,
      const uint8_t *_data,
      size_t _len);

  /// \brief Subscribe to `_topic` on `_bus`. Supports exact matches as well as
  /// Zenoh-style trailing `/*` and `/**` wildcards. Returns a non-zero
  /// subscription ID, or 0 on error.
  uint64_t (*subscribe)(
      const char *_bus,
      const char *_topic,
      gz_inproc_sub_cb_t _cb,
      void *_user_data);

  /// \brief Unsubscribe a previously registered subscription ID. Waits cleanly
  /// for any in-flight callback on another thread to complete before returning
  /// so tearing down `_user_data` afterward is race-free.
  void (*unsubscribe)(uint64_t _sub_id);

  /// \brief Register a queryable handler for `_topic` on `_bus`. Returns a
  /// non-zero queryable ID, or 0 on error.
  uint64_t (*declare_queryable)(
      const char *_bus,
      const char *_topic,
      gz_inproc_queryable_cb_t _cb,
      void *_user_data);

  /// \brief Unregister a previously registered queryable ID. Waits cleanly for
  /// any in-flight query on another thread to complete before returning.
  void (*undeclare_queryable)(uint64_t _queryable_id);

  /// \brief Execute a synchronous request-reply query against the registered
  /// queryable for `_topic` on `_bus`. Returns 1 if a queryable handled the
  /// request and `_reply_cb` accepted at least one reply, 0 otherwise.
  int (*query)(
      const char *_bus,
      const char *_topic,
      const uint8_t *_req_data,
      size_t _req_len,
      uint64_t _timeout_ms,
      gz_inproc_query_reply_cb_t _reply_cb,
      void *_user_data);

  /// \brief Allocate a ref-counted, zero-initialized, 16 KiB-aligned heap pool
  /// (size rounded up to a multiple of 16 KiB) for BufferKind::InProcHeap (= 6)
  /// 4-slot sensor rings. Initial refcount is 1 (caller must pair with
  /// release_inproc_pool). Returns 1 on success, 0 on failure.
  int (*alloc_inproc_pool)(
      size_t _bytes,
      uint64_t *_out_pool_id,
      void **_out_ptr);

  /// \brief Increment the refcount on an existing in-process heap pool and
  /// return its base pointer and allocated byte size. Caller must pair every
  /// successful call with release_inproc_pool. Returns 1 on success, 0 if
  /// `_pool_id` is unknown or already freed.
  int (*retain_inproc_pool)(
      uint64_t _pool_id,
      void **_out_ptr,
      size_t *_out_bytes);

  /// \brief Decrement the refcount on `_pool_id`; frees the 16 KiB-aligned
  /// backing memory when the refcount reaches 0.
  void (*release_inproc_pool)(uint64_t _pool_id);
} gz_inproc_api_t;

/// \brief Embedded headless renderer plugin v1 descriptor exported via
/// `const gz_embedded_renderer_v1_t *gz_embedded_renderer_get_api(void)`.
typedef struct gz_embedded_renderer_v1_t
{
  uint32_t abi_version;      ///< Must equal GZ_EMBEDDED_RENDERER_ABI_VERSION (1).
  uint32_t struct_size;      ///< Must equal sizeof(gz_embedded_renderer_v1_t).
  const char *backend_name;  ///< Short backend name, e.g. "filament" or "bevy".

  /// \brief Start one headless renderer instance on its own background thread.
  /// `_config_json` is a UTF-8 JSON object with keys:
  ///   - "session": string (e.g. "default")
  ///   - "endpoint": string ("inproc://<bus>" or "inproc://<bus>+tcp/...")
  ///   - "quality": string ("low" | "medium" | "high" | "ultra")
  ///   - "is_sensor_worker": bool
  ///   - "worker_index": uint32
  ///   - "env_map": string (optional HDRI path/URI, empty if default)
  ///   - "ibl_intensity": double (optional, omitted if unset)
  ///   - "exposure_ev": double (optional, omitted if unset)
  ///   - "gi": bool
  ///   - "no_default_ibl": bool
  ///   - "materials_dir": string (optional override, empty if compiled default)
  ///   - "viewport_transport": string ("auto" | "shm" | "video" | "gpu_zerocopy")
  ///   - "verbose": bool
  ///
  /// Implementations SHOULD register their InProcBus subscribers & queryables
  /// before returning so an immediate Handshake RPC succeeds without retries.
  /// Returns an opaque instance handle, or NULL on startup failure.
  void *(*start)(
      const char *_config_json,
      const gz_inproc_api_t *_inproc_api);

  /// \brief Signal clean shutdown, unregister all InProcBus handlers, join the
  /// background render thread(s), release all InProcHeap pools / GPU state,
  /// and free `_handle`. Safe to call with NULL.
  void (*stop)(void *_handle);
} gz_embedded_renderer_v1_t;

typedef const gz_embedded_renderer_v1_t *(
    *gz_embedded_renderer_get_api_fn_t)(void);

/// \brief Exported by `libgz-rendering-remote`: returns the single process-wide
/// InProcBus + InProcPoolRegistry vtable.
GZ_RENDERING_REMOTE_C_API const gz_inproc_api_t *
gz_rendering_inproc_get_api(void);

#ifdef __cplusplus
}  // extern "C"
#endif

#endif  // GZ_RENDERING_REMOTE_EMBEDDEDBACKENDAPI_H_
