#include "torque_plot.hpp"

#include <algorithm>
#include <atomic>
#include <future>
#include <thread>
#include <utility>

#include <GLFW/glfw3.h>
#include <imgui.h>
#include <implot.h>
#include <backends/imgui_impl_glfw.h>
#include <backends/imgui_impl_opengl3.h>

namespace motor_control::examples {

struct TorquePlotWindow::Impl {
    // Keep all samples so the X axis always represents the whole run.
    TorqueSampleBuffer samples{0.0};
    std::atomic<bool> stop_requested{false};
    std::atomic<bool> close_requested{false};
    std::thread thread;

    void run(std::promise<bool> initialized) {
        if (glfwInit() == GLFW_FALSE) {
            initialized.set_value(false);
            return;
        }

        GLFWwindow* window =
            glfwCreateWindow(900, 500, "Motor Feedback Torque", nullptr, nullptr);
        if (window == nullptr) {
            glfwTerminate();
            initialized.set_value(false);
            return;
        }

        glfwMakeContextCurrent(window);
        glfwSwapInterval(1);

        IMGUI_CHECKVERSION();
        ImGui::CreateContext();
        ImPlot::CreateContext();
        ImGui::StyleColorsDark();

        const bool glfw_backend_ready =
            ImGui_ImplGlfw_InitForOpenGL(window, true);
        const bool opengl_backend_ready =
            ImGui_ImplOpenGL3_Init("#version 130");
        if (!glfw_backend_ready || !opengl_backend_ready) {
            if (opengl_backend_ready) {
                ImGui_ImplOpenGL3_Shutdown();
            }
            if (glfw_backend_ready) {
                ImGui_ImplGlfw_Shutdown();
            }
            ImPlot::DestroyContext();
            ImGui::DestroyContext();
            glfwDestroyWindow(window);
            glfwTerminate();
            initialized.set_value(false);
            return;
        }

        initialized.set_value(true);

        while (!stop_requested.load(std::memory_order_relaxed) &&
               glfwWindowShouldClose(window) == GLFW_FALSE) {
            glfwPollEvents();
            ImGui_ImplOpenGL3_NewFrame();
            ImGui_ImplGlfw_NewFrame();
            ImGui::NewFrame();

            const ImGuiViewport* viewport = ImGui::GetMainViewport();
            ImGui::SetNextWindowPos(viewport->WorkPos);
            ImGui::SetNextWindowSize(viewport->WorkSize);
            bool plot_open = true;
            ImGui::Begin(
                "Motor Feedback Torque", &plot_open,
                ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoResize |
                    ImGuiWindowFlags_NoCollapse);

            const auto snapshot = samples.snapshot();
            if (ImPlot::BeginPlot(
                    "##feedback_torque", ImVec2(-1.0F, -1.0F))) {
                ImPlot::SetupAxes("Time (s)", "Torque (Nm)");
                const double latest_time =
                    snapshot.empty() ? 0.0 : snapshot.back().time_s;
                // Always show the full program run: X = [0, latest feedback time].
                const double axis_max = std::max(0.001, latest_time);
                ImPlot::SetupAxisLimits(
                    ImAxis_X1, 0.0, axis_max, ImGuiCond_Always);
                if (!snapshot.empty()) {
                    ImPlot::PlotLine(
                        "Feedback torque", &snapshot.front().time_s,
                        &snapshot.front().torque_nm,
                        static_cast<int>(snapshot.size()),
                        {ImPlotProp_Stride,
                         static_cast<int>(sizeof(TorqueSample))});
                }
                ImPlot::EndPlot();
            }
            ImGui::End();

            if (!plot_open) {
                close_requested.store(true, std::memory_order_relaxed);
                glfwSetWindowShouldClose(window, GLFW_TRUE);
            }

            ImGui::Render();
            int width = 0;
            int height = 0;
            glfwGetFramebufferSize(window, &width, &height);
            glViewport(0, 0, width, height);
            glClearColor(0.10F, 0.10F, 0.10F, 1.00F);
            glClear(GL_COLOR_BUFFER_BIT);
            ImGui_ImplOpenGL3_RenderDrawData(ImGui::GetDrawData());
            glfwSwapBuffers(window);
        }

        if (glfwWindowShouldClose(window) != GLFW_FALSE) {
            close_requested.store(true, std::memory_order_relaxed);
        }
        ImGui_ImplOpenGL3_Shutdown();
        ImGui_ImplGlfw_Shutdown();
        ImPlot::DestroyContext();
        ImGui::DestroyContext();
        glfwDestroyWindow(window);
        glfwTerminate();
    }
};

TorquePlotWindow::TorquePlotWindow() : impl_(std::make_unique<Impl>()) {}

TorquePlotWindow::~TorquePlotWindow() {
    stop();
}

bool TorquePlotWindow::start() {
    if (impl_->thread.joinable()) {
        return false;
    }
    impl_->stop_requested.store(false, std::memory_order_relaxed);
    impl_->close_requested.store(false, std::memory_order_relaxed);

    std::promise<bool> initialized;
    auto result = initialized.get_future();
    impl_->thread = std::thread(
        [this, signal = std::move(initialized)]() mutable {
            impl_->run(std::move(signal));
        });
    const bool started = result.get();
    if (!started) {
        impl_->thread.join();
    }
    return started;
}

void TorquePlotWindow::append(double time_s, double torque_nm) {
    impl_->samples.append(time_s, torque_nm);
}

bool TorquePlotWindow::closeRequested() const {
    return impl_->close_requested.load(std::memory_order_relaxed);
}

void TorquePlotWindow::stop() {
    impl_->stop_requested.store(true, std::memory_order_relaxed);
    if (impl_->thread.joinable()) {
        impl_->thread.join();
    }
}

}  // namespace motor_control::examples
