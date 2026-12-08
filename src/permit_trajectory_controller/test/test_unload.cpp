// SPDX-License-Identifier: Apache-2.0
// The plugin library and a stalled I/O thread (D21).
// This executable does not link the plugin: it loads it through class_loader as pluginlib does,
// finds the test seams by name (dlsym), and stalls the I/O thread with a hook.
// cleanup must then fail (retryable) and succeed once the thread can end; the destructor must
// return after its second, detach the thread and pin the library; the library is then unloaded
// and only afterwards is the thread let go: it must end cleanly, which ASan checks for a
// use-after-free or an unmapped return address.
//
// What this can and cannot show (as arm_hw's ArmHwUnload): in this stack the unload never unmaps
// the library whatever the plugin does (GCC's STB_GNU_UNIQUE symbols, and class_loader keeping
// every library once a non-pure one was opened), so the pin itself is checked by
// library_pinned(), and the rest of the path is exercised end to end.
#include <dlfcn.h>
#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <filesystem>
#include <fstream>
#include <functional>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "class_loader/class_loader.hpp"
#include "controller_interface/controller_interface.hpp"
#include "lifecycle_msgs/msg/state.hpp"
#include "pluginlib/class_loader.hpp"
#include "rclcpp/rclcpp.hpp"

namespace {

using Ms = std::chrono::milliseconds;
using LState = lifecycle_msgs::msg::State;
using Hook = void (*)();

std::atomic<bool> g_hold{false};
std::atomic<int> g_held{0};
void hold_hook() {
  while (g_hold.load()) {
    g_held.store(1);
    std::this_thread::sleep_for(Ms(1));
  }
}

bool eventually(const std::function<bool()>& done, Ms limit) {
  const auto end = std::chrono::steady_clock::now() + limit;
  while (std::chrono::steady_clock::now() < end) {
    if (done()) return true;
    std::this_thread::sleep_for(Ms(2));
  }
  return done();
}

template <class F>
F seam(const char* name) {
  void* self = ::dlopen(PTC_LIBRARY, RTLD_NOW | RTLD_NOLOAD);
  if (self == nullptr) return nullptr;
  auto* f = reinterpret_cast<F>(::dlsym(self, name));
  ::dlclose(self);
  return f;
}

controller_interface::ControllerInterfaceParams params(const std::string& dir) {
  controller_interface::ControllerInterfaceParams p;
  p.controller_name = "ptc_unload";
  p.update_rate = 100;
  p.controller_manager_update_rate = 100;
  p.node_options = rclcpp::NodeOptions().parameter_overrides(
      {rclcpp::Parameter("joints", std::vector<std::string>{"j1", "j2", "j3", "j4", "j5", "j6"}),
       rclcpp::Parameter("ipc_path", dir + "/ipc.sock"),
       rclcpp::Parameter("trace_path", dir + "/controller.jsonl"), rclcpp::Parameter("v_max", 1.0),
       rclcpp::Parameter("a_max", 10.0), rclcpp::Parameter("continuity_tol", 1e-3),
       rclcpp::Parameter("goal_tol", 0.01),
       rclcpp::Parameter("position_min", std::vector<double>(6, -6.28319)),
       rclcpp::Parameter("position_max", std::vector<double>(6, 6.28319))});
  return p;
}

}  // namespace

TEST(PermitTrajectoryController, PluginLoadsByName) {
  // pluginlib finds the class through its plugin description, as the controller manager does.
  pluginlib::ClassLoader<controller_interface::ControllerInterface> loader(
      "controller_interface", "controller_interface::ControllerInterface");
  const std::string name = "permit_trajectory_controller/PermitTrajectoryController";
  ASSERT_TRUE(loader.isClassAvailable(name));
  EXPECT_NE(loader.createSharedInstance(name), nullptr);
}

TEST(PermitTrajectoryController, StalledIoThreadCleanupAndUnload) {
  char pattern[] = "/tmp/ptc-unload-XXXXXX";
  ASSERT_NE(::mkdtemp(pattern), nullptr);
  const std::string dir = pattern;
  {
    auto loader = std::make_unique<class_loader::ClassLoader>(PTC_LIBRARY);
    const auto set_hook = seam<void (*)(Hook)>("permit_trajectory_controller_testing_set_io_hook");
    const auto alive = seam<int (*)()>("permit_trajectory_controller_testing_io_states_alive");
    const auto pinned = seam<bool (*)()>("permit_trajectory_controller_testing_library_pinned");
    ASSERT_NE(set_hook, nullptr) << ::dlerror();
    ASSERT_NE(alive, nullptr);
    ASSERT_NE(pinned, nullptr);
    ASSERT_FALSE(pinned()) << "INCONCLUSIVE: pinned before the test";
    auto c = loader->createUniqueInstance<controller_interface::ControllerInterface>(
        "permit_trajectory_controller::PermitTrajectoryController");
    ASSERT_EQ(c->init(params(dir)), controller_interface::return_type::OK);
    ASSERT_EQ(c->configure().id(), LState::PRIMARY_STATE_INACTIVE);

    // cleanup with a stalled thread: FAILURE after its second, then retryable.
    g_hold.store(true);
    set_hook(&hold_hook);
    ASSERT_TRUE(eventually([] { return g_held.load() == 1; }, Ms(2000)))
        << "INCONCLUSIVE: the I/O thread never stalled";
    const auto begin = std::chrono::steady_clock::now();
    EXPECT_EQ(c->get_node()->cleanup().id(), LState::PRIMARY_STATE_INACTIVE)
        << "cleanup succeeded with a stalled I/O thread";
    EXPECT_LT(std::chrono::steady_clock::now() - begin, Ms(3000)) << "cleanup blocked";
    g_hold.store(false);
    EXPECT_EQ(c->get_node()->cleanup().id(), LState::PRIMARY_STATE_UNCONFIGURED)
        << "cleanup failed once the thread could end";
    EXPECT_TRUE(eventually([&] { return alive() == 0; }, Ms(2000)));

    // The destructor with a stalled thread: it returns, detaches and pins the library.
    ASSERT_EQ(c->configure().id(), LState::PRIMARY_STATE_INACTIVE);
    g_held.store(0);
    g_hold.store(true);
    ASSERT_TRUE(eventually([] { return g_held.load() == 1; }, Ms(2000)))
        << "INCONCLUSIVE: the I/O thread never stalled";
    const auto destroy = std::chrono::steady_clock::now();
    c.reset();
    EXPECT_LT(std::chrono::steady_clock::now() - destroy, Ms(3000)) << "the destructor blocked";
    EXPECT_TRUE(pinned()) << "a detached I/O thread left its library unpinned";
    ASSERT_EQ(alive(), 1) << "INCONCLUSIVE: the I/O thread did not outlive the controller";
    loader.reset();  // class_loader's unload.
    // The detached thread returns into the library's code, writes exit and frees its state.
    g_hold.store(false);
    EXPECT_TRUE(eventually([&] { return alive() == 0; }, Ms(3000)))
        << "the detached I/O thread never ended";
    set_hook(nullptr);
  }
  const std::string trace = dir + "/controller.jsonl";
  std::ifstream in(trace);
  std::string last;
  for (std::string line; std::getline(in, line);) last = line;
  EXPECT_NE(last.find("\"kind\":\"exit\""), std::string::npos) << last;
  EXPECT_FALSE(std::filesystem::exists(dir + "/ipc.sock")) << "the listener left its path";
  std::filesystem::remove_all(dir);
}
