/*
 * Copyright (C) 2023 Open Source Robotics Foundation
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

#include <gtest/gtest.h>
#include <gz/rendering/Camera.hh>
#include <gz/rendering/Image.hh>
#include <gz/rendering/Scene.hh>

#include "CommonRenderingTest.hh"

class LoadUnloadTest : public testing::Test
{
  /// \brief A thread that loads and unloads the render engine
  public: void RenderThread(bool _renderFrame = false)
  {
    gz::common::Console::SetVerbosity(4);

    auto [envEngine, envBackend, envHeadless] = GetTestParams();

    if (envEngine.empty())
    {
      GTEST_SKIP() << kEngineToTestEnv << " environment not set";
    }

    auto engineParams = GetEngineParams(envEngine, envBackend, envHeadless);
    gz::rendering::RenderEngine *engine =
        gz::rendering::engine(envEngine, engineParams);
    if (!engine)
    {
      GTEST_SKIP() << "Engine '" << envEngine << "' could not be loaded"
                   << std::endl;
    }

    if (_renderFrame)
    {
      gz::rendering::ScenePtr scene = engine->CreateScene("scene");
      ASSERT_NE(nullptr, scene);

      gz::rendering::CameraPtr camera = scene->CreateCamera("camera");
      ASSERT_NE(nullptr, camera);
      camera->SetImageWidth(64);
      camera->SetImageHeight(64);
      scene->RootVisual()->AddChild(camera);

      gz::rendering::Image image = camera->CreateImage();
      camera->Capture(image);
      EXPECT_EQ(64u, image.Width());
      EXPECT_EQ(64u, image.Height());

      engine->DestroyScene(scene);
    }

    EXPECT_TRUE(gz::rendering::unloadEngine(envEngine));
  }
};

/////////////////////////////////////////////////
TEST_F(LoadUnloadTest, Thread)
{
#ifdef __APPLE__
  auto [envEngine, envBackend, envHeadless] = GetTestParams();
  if (envEngine != "ogre2" || envBackend != "metal")
  {
    GTEST_SKIP() << "Loading render engine in a thread on macOS is only "
                 << "supported with ogre2 Metal backend";
  }
#endif
  // verify that we can load, render, and unload the render engine in a thread
  std::thread renderThread =
      std::thread(&LoadUnloadTest::RenderThread, this, true);
  EXPECT_TRUE(renderThread.joinable());
  EXPECT_NO_THROW(renderThread.join());
  std::this_thread::sleep_for(std::chrono::milliseconds(100));
}


