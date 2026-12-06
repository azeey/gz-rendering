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
#include "gz/rendering/remote/InProcBus.hh"

namespace
{
  struct LibInProcTag {};
}  // namespace

extern "C" GZ_RENDERING_REMOTE_C_API const gz_inproc_api_t *
gz_rendering_inproc_get_api(void)
{
  return gz::rendering::remote::detail::InProcApiBinding<
      LibInProcTag>::GetApi();
}
