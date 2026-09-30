#include "visualiser/ui/imu_panel.hpp"
#include "visualiser/app/options.hpp"

#include <glad/glad.h>
#include <GLFW/glfw3.h>
#include <imgui.h>
#include <imgui_internal.h>
#include <backends/imgui_impl_glfw.h>
#include <backends/imgui_impl_opengl3.h>

#include <filesystem>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <iterator>
#include <string>
#include <vector>

using visualiser::robot::ImuObservationState;

ImuObservationState Fixture() {
  ImuObservationState state;
  state.valid = state.peer_authenticated = true;
  state.transport_state = "connected";
  state.sensor_id = "recorded-preview";
  state.provenance = "recorded";
  state.source_epoch = 1;
  state.published_ms = 1000;
  state.round_trip_ms = 3;
  state.states.fill("fresh");
  state.ages_ms.fill(25);
  state.values[0] = {0.01f, -0.02f, 9.80f, -0.25f, 0.003f, -0.4f, 22.3f, -45.6f, 11.2f};
  state.values[1] = {0.9983124f, -0.002f, 0.0001f, -0.05f};
  state.values[2] = {0.001f, -0.02f, -1.50f};
  state.values[3] = {0.012f, 24.5f, 101234.5f, 101235.0f};
  return state;
}

bool SaveFramebuffer(const std::filesystem::path& file, int width, int height) {
  if (std::filesystem::exists(file)) return false;  // QA must not overwrite previous evidence.
  std::vector<unsigned char> rgb(static_cast<std::size_t>(width) * height * 3);
  glPixelStorei(GL_PACK_ALIGNMENT, 1);
  glReadPixels(0, 0, width, height, GL_RGB, GL_UNSIGNED_BYTE, rgb.data());
  if (glGetError() != GL_NO_ERROR) return false;
  std::ofstream output(file, std::ios::binary);
  output << "P6\n" << width << ' ' << height << "\n255\n";
  for (int row = height - 1; row >= 0; --row) {
    output.write(reinterpret_cast<const char*>(rgb.data() + row * width * 3), width * 3);
  }
  return output.good();
}

int main(int argc, char** argv) {
  std::filesystem::path output_dir;
  bool packet_stdin = false;
  for (int i = 1; i < argc; ++i) {
    const std::string arg = argv[i];
    if (arg == "--render-dir" && i + 1 < argc) output_dir = argv[++i];
    else if (arg == "--packet-stdin") packet_stdin = true;
    else { std::cerr << "Usage: test_imu_panel [--render-dir EXISTING_DIR] [--packet-stdin]\n"; return 1; }
  }
  if (!output_dir.empty() && !std::filesystem::is_directory(output_dir)) return 1;
  // Check the mirrored modular parser as well as the real CLI's integration screen.
  char arg0[] = "viewer", arg1[] = "--observe-only", arg2[] = "--imu-panel";
  char* arguments[] = {arg0, arg1, arg2};
  const auto options = visualiser::app::ParseArgs(3, arguments);
  if (!options.observe_only || !options.imu_panel) return 1;

  GLFWwindow* window = nullptr;
  if (!output_dir.empty()) {
#if defined(__linux__) && defined(GLFW_PLATFORM) && defined(GLFW_PLATFORM_X11)
    if (std::getenv("DISPLAY")) glfwInitHint(GLFW_PLATFORM, GLFW_PLATFORM_X11);
#endif
    if (!glfwInit()) return 1;
    glfwWindowHint(GLFW_VISIBLE, GLFW_FALSE);
    glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 3);
    glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 3);
    glfwWindowHint(GLFW_OPENGL_PROFILE, GLFW_OPENGL_CORE_PROFILE);
    window = glfwCreateWindow(720, 720, "IMU panel render QA (no control)", nullptr, nullptr);
    if (!window) { glfwTerminate(); return 1; }
    glfwMakeContextCurrent(window);
    if (!gladLoadGL(reinterpret_cast<GLADloadfunc>(glfwGetProcAddress))) {
      glfwDestroyWindow(window); glfwTerminate(); return 1;
    }
  }
  ImGui::CreateContext();
  ImGui::StyleColorsDark();
  auto& io = ImGui::GetIO();
  io.IniFilename = nullptr;  // Never overwrite the user's layout.
  io.DisplaySize = ImVec2(720, 720);
  io.DeltaTime = 1.0f / 60.0f;
  if (window) {
    ImGui_ImplGlfw_InitForOpenGL(window, true);
    ImGui_ImplOpenGL3_Init("#version 330 core");
  } else {
    unsigned char* pixels; int width, height;
    io.Fonts->GetTexDataAsRGBA32(&pixels, &width, &height);
  }
  bool good = true;
  const std::vector<std::string> cases = packet_stdin ? std::vector<std::string>{"transport-packet"}
      : std::vector<std::string>{"waiting", "recorded-fresh", "recorded-stale",
                                "invalid-quaternion", "disconnected", "observer-silent", "narrow"};
  ImuObservationState input;
  double input_now = visualiser::robot::ObservationClockMs();
  if (packet_stdin) {
    const std::string payload{std::istreambuf_iterator<char>(std::cin), {}};
    input_now = visualiser::robot::ObservationClockMs();
    if (!visualiser::robot::ParseImuObservation(payload, input, input_now)) good = false;
  }
  for (const auto& name : cases) {
    auto state = Fixture();
    double now = 1000;
    if (name == "transport-packet") { state = input; now = input_now; }
    if (name == "waiting") state = {};
    if (name == "recorded-stale") now = 1250;
    if (name == "invalid-quaternion") { state.states[1] = "invalid"; state.values[1].clear(); }
    if (name == "disconnected") {
      state.peer_authenticated = false;
      state.transport_state = "disconnected";
      state.source_reason = "recorded_end";
      state.states.fill("disconnected"); state.ages_ms.fill(-1);
      for (auto& values : state.values) values.clear();
    }
    if (name == "observer-silent") now = 2100;
    bool open = true;
    for (int frame = 0; frame < 3; ++frame) {
      if (window) {
        glfwPollEvents();
        ImGui_ImplOpenGL3_NewFrame(); ImGui_ImplGlfw_NewFrame();
      }
      io.DisplaySize = name == "narrow" ? ImVec2(340, 720) : ImVec2(720, 720);
      ImGui::NewFrame();
      ImGui::SetNextWindowPos(ImVec2(10, 10), ImGuiCond_Always);
      ImGui::SetNextWindowSize(ImVec2(name == "narrow" ? 320 : 600, 650), ImGuiCond_Always);
      visualiser::ui::DrawImuPanel(state, open, now);
      ImGui::Render();
      auto* panel = ImGui::FindWindowByName("Physical IMU (observe only)");
      if (frame == 2 && (!panel || panel->ScrollMax.x > 0.5f || !open ||
                        panel->Pos.x < 0 || panel->Pos.x + panel->Size.x > io.DisplaySize.x ||
                        panel->Pos.y < 0 || panel->Pos.y + panel->Size.y > io.DisplaySize.y)) {
        std::cerr << name << ": horizontal scroll " << (panel ? panel->ScrollMax.x : -1) << '\n';
        good = false;
      }
      if (window) {
        int width, height; glfwGetFramebufferSize(window, &width, &height);
        glViewport(0, 0, width, height);
        glClearColor(0.07f, 0.08f, 0.09f, 1); glClear(GL_COLOR_BUFFER_BIT);
        ImGui_ImplOpenGL3_RenderDrawData(ImGui::GetDrawData());
        if (frame == 2 && !SaveFramebuffer(output_dir / (name + ".ppm"), width, height)) good = false;
      }
    }
  }
  if (window) { ImGui_ImplOpenGL3_Shutdown(); ImGui_ImplGlfw_Shutdown(); }
  ImGui::DestroyContext();
  if (window) { glfwDestroyWindow(window); glfwTerminate(); }
  std::cout << (good ? "IMU panel layout PASS\n" : "IMU panel layout FAIL\n");
  return good ? 0 : 1;
}
