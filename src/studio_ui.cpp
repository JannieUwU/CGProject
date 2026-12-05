#include "planet_sandbox/studio_ui.h"
#include "planet_sandbox/studio_render_pipeline.h"
#include "planet_sandbox/solar_system.h"
#include "planet_sandbox/planet_visual.h"
#include "planet_sandbox/celestial_dynamics.h"
#include "planet_sandbox/studio_theme.h"
#include "planet_sandbox/studio_orbit_guides.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cctype>
#include <cstring>
#include <fstream>
#include <stdexcept>
#include <utility>

namespace planet_sandbox {
namespace {

constexpr double pi = 3.14159265358979323846;
constexpr double design_zoom = 1.15;

const BodyState* simulation_follow_body(const StudioState& state, const SceneSnapshot& snapshot) {
    if (state.session.mode() != SessionMode::Simulate || state.simulation_follow_id.empty()) return nullptr;
    const auto found = std::find_if(snapshot.bodies.begin(), snapshot.bodies.end(),
        [&](const BodyState& body) { return body.id == state.simulation_follow_id; });
    return found == snapshot.bodies.end() ? nullptr : &*found;
}

double display_scale(const StudioState& state) {
    const auto& project = state.session.project();
    return project.solar_system && state.protect_display_sizes && state.demos.active() == DemoPreset::None
        ? std::min(project.display_scale, 1.0) : project.display_scale;
}

double detail_extent(const StudioState& state, const BodySpec& body, bool normal_scene = false) {
    const double framing = body.kind == BodyKind::Saturn ? 2.0 :
                           body.kind == BodyKind::Uranus ? 1.4 : 0.95;
    const double scale = normal_scene && state.protect_display_sizes
        ? std::min(state.session.project().display_scale, 1.0) : display_scale(state);
    return visible_body_radius(state.session.project(),body,body.radius,state.render.true_scale)
        * (state.render.true_scale?1.0:scale/state.session.project().display_scale) * framing;
}

RenderCamera world_camera(const StudioState& state) {
    RenderCamera camera = state.render.camera;
    if (!state.camera_transition && !state.simulation_follow_id.empty()) {
        const auto snapshot = state.session.snapshot();
        if (const auto* body = simulation_follow_body(state, snapshot)) camera.target = body->position;
    }
    if (state.local_extent > 0 && !state.design_view)
        camera.zoom *= state.local_extent / state.session.project().view_extent;
    if (state.design_view && state.session.project().solar_system) {
        const Project& project = state.session.project();
        const BodySpec& body = project.bodies[state.selected];
        camera.target = body.position;
        // Flights leave isolated demos into the normal scene's effective scale.
        camera.zoom *= detail_extent(state, body, true) / project.view_extent;
    }
    return camera;
}

bool inner_overview(const StudioState& state) {
    return state.session.project().solar_system && state.demos.active() == DemoPreset::None &&
           state.overview == StudioOverview::InnerSystem;
}

RenderCamera overview_camera(const StudioState& state, bool initial_positions = false) {
    RenderCamera camera;
    camera.zoom = state.session.project().solar_system ? 0.55 : 1.0;
    if (inner_overview(state)) {
        SceneSnapshot snapshot;
        if (initial_positions) {
            for (const auto& body : state.session.project().bodies)
                snapshot.bodies.push_back({body.id, body.position, body.velocity, body.mass, body.radius});
        } else {
            snapshot = state.session.snapshot();
        }
        const auto sun = std::find_if(snapshot.bodies.begin(), snapshot.bodies.end(),
            [](const BodyState& body) { return body.id == "sun"; });
        if (sun != snapshot.bodies.end()) camera.target = sun->position;
        double extent = 6.0;
        for (const auto& body : snapshot.bodies) {
            const auto spec = std::find_if(state.session.project().bodies.begin(),
                state.session.project().bodies.end(), [&](const BodySpec& candidate) { return candidate.id == body.id; });
            if (spec == state.session.project().bodies.end() ||
                spec->kind < BodyKind::Mercury || spec->kind > BodyKind::Mars) continue;
            extent = std::max(extent, std::hypot(body.position.x - camera.target.x,
                body.position.y - camera.target.y, body.position.z - camera.target.z) + 1.5 * spec->display_radius * display_scale(state));
        }
        const double aspect = std::min(1.0, double(state.render.width) / std::max(1, state.render.height));
        camera.zoom = extent * 1.12 / (1.35 * state.session.project().view_extent * std::max(.1, aspect));
    }
    return camera;
}

void update_simulation_follow(StudioState& state) {
    if(state.collision_replay) return;
    if (state.follow_selected && state.session.mode() == SessionMode::Simulate) {
        const auto snapshot = state.session.snapshot();
        const auto& id = state.session.project().bodies[state.selected].id;
        const auto found = std::find_if(snapshot.bodies.begin(), snapshot.bodies.end(),
            [&](const BodyState& body) { return body.id == id; });
        if (found != snapshot.bodies.end()) {
            state.render.camera.target = found->position;
            return;
        }
        state.follow_selected = false;
        state.local_extent = 0;
        state.render.camera = overview_camera(state);
    }
    if (state.simulation_follow_id.empty()) {
        if (inner_overview(state) && !state.design_view && state.session.mode() == SessionMode::Simulate)
            state.render.camera.target = overview_camera(state).target;
        return;
    }
    if (state.session.mode() != SessionMode::Simulate) {
        state.simulation_follow_id.clear();
        return;
    }
    const auto snapshot = state.session.snapshot();
    if (const auto* body = simulation_follow_body(state, snapshot)) {
        state.render.camera.target = body->position;
    } else {
        state.simulation_follow_id.clear();
        state.render.camera = overview_camera(state);
        state.notice = "Followed planet is no longer active. Returned to system view.";
    }
}

double smooth_fraction(double fraction) {
    return fraction * fraction * fraction *
           (fraction * (fraction * 6.0 - 15.0) + 10.0);
}

RenderCamera interpolate_camera(const RenderCamera& from, const RenderCamera& to,
                                const std::optional<WorldVector>& anchor, double fraction) {
    const double t = smooth_fraction(fraction);
    RenderCamera camera;
    camera.yaw = from.yaw + std::remainder(to.yaw - from.yaw, 2.0 * pi) * t;
    camera.pitch = from.pitch + (to.pitch - from.pitch) * t;
    camera.roll=from.roll+(to.roll-from.roll)*t;
    camera.target = {from.target.x + (to.target.x - from.target.x) * t,
                     from.target.y + (to.target.y - from.target.y) * t,
                     from.target.z + (to.target.z - from.target.z) * t};
    camera.zoom = std::exp(std::log(from.zoom) +
                           (std::log(to.zoom) - std::log(from.zoom)) * t);
    if (anchor && from.target.z==0 && to.target.z==0) {
        const double start_x = (anchor->x - from.target.x) / from.zoom;
        const double start_y = (anchor->y - from.target.y) / from.zoom;
        const double start_z = (anchor->z - from.target.z) / from.zoom;
        const double end_x = (anchor->x - to.target.x) / to.zoom;
        const double end_y = (anchor->y - to.target.y) / to.zoom;
        const double end_z = (anchor->z - to.target.z) / to.zoom;
        camera.target = {anchor->x - camera.zoom * (start_x + (end_x - start_x) * t),
                         anchor->y - camera.zoom * (start_y + (end_y - start_y) * t),
                         anchor->z - camera.zoom * (start_z + (end_z - start_z) * t)};
    }
    if (fraction >= 1.0) return to;
    return camera;
}

RenderCamera camera_between(const StudioCameraTransition& flight, double fraction) {
    if (flight.via) {
        if (fraction < 0.5) {
            return interpolate_camera(flight.from, *flight.via,
                                      flight.departure_anchor, fraction * 2.0);
        }
        return interpolate_camera(*flight.via, flight.to,
                                  flight.screen_anchor, (fraction - 0.5) * 2.0);
    }
    return interpolate_camera(flight.from, flight.to, flight.screen_anchor, fraction);
}

void start_camera_transition(StudioState& state, RenderCamera from, RenderCamera to,
                             StudioCameraDestination destination,
                             RenderCamera detail = {}, bool resume = false,
                             std::optional<WorldVector> anchor = std::nullopt) {
    state.local_extent = 0;
    state.follow_selected = false;
    state.sculpt_stroke.end();
    state.selected_pixel_x = state.selected_pixel_y = -1;
    state.compare_modes = false;
    state.inspect_pixel = false;
    state.render.camera = from;
    state.camera_transition = StudioCameraTransition{from, to, detail, anchor,
                                                      std::nullopt, std::nullopt, 0.0, 0.9,
                                                      destination, resume};
}

void select_body(StudioState& state, int index) {
    const int selected = std::clamp(index, 0, static_cast<int>(state.session.project().bodies.size()) - 1);
    if (selected != state.selected) {
        finish_studio_storm_drag(state);
        state.canvas_tool=StudioCanvasTool::Sculpt;
        if (state.design_view && state.session.project().solar_system) state.render.camera.zoom = 0.55;
        state.design_view = false;
        state.compare_baseline = false;
        state.compare_design = false;
        state.sculpt_stroke.end();
        state.sculpt_layer = SolarShapeLayer::Visible;
    }
    state.selected = selected;
    std::snprintf(state.name.data(), state.name.size(), "%s",
                  state.session.project().bodies[state.selected].name.c_str());
}

void replace_project(StudioState& state, Project project, const std::string& label = "Edit planet") {
    const auto body = state.session.project().bodies[state.selected].id;
    const auto group = ImGui::IsAnyItemActive() ? std::to_string(ImGui::GetItemID()) : std::string{};
    apply_studio_edit(state, std::move(project), label, body, group);
}

void save_project(StudioState& state) {
    save_studio_document(state);
}

void load_project(StudioState& state) {
    load_studio_document(state, std::filesystem::u8path(state.path.data()));
}

float hex_channel(const std::string& hex, int offset) {
    return static_cast<float>(std::stoi(hex.substr(offset, 2), nullptr, 16)) / 255.0f;
}

std::string to_hex(const float color[3]) {
    const int r = static_cast<int>(std::round(std::clamp(color[0], 0.0f, 1.0f) * 255.0f));
    const int g = static_cast<int>(std::round(std::clamp(color[1], 0.0f, 1.0f) * 255.0f));
    const int b = static_cast<int>(std::round(std::clamp(color[2], 0.0f, 1.0f) * 255.0f));
    char text[8]{};
    std::snprintf(text, sizeof(text), "#%02x%02x%02x", r, g, b);
    return text;
}

const char* sampling_name(SamplingMode mode) {
    switch (mode) {
    case SamplingMode::Single: return "1x";
    case SamplingMode::SSAA4: return "4x SSAA";
    case SamplingMode::MSAA4: return "4x MSAA";
    case SamplingMode::SSAA16: return "16x SSAA";
    }
    return "Unknown";
}

const char* trace_surface_name(TraceSurface surface) {
    switch (surface) {
    case TraceSurface::Background: return "Background";
    case TraceSurface::Body: return "Surface";
    case TraceSurface::Ring: return "Ring";
    case TraceSurface::Cloud: return "Cloud";
    case TraceSurface::Atmosphere: return "Atmosphere";
    case TraceSurface::Impact: return "Impact glow";
    case TraceSurface::Trail: return "Trail";
    case TraceSurface::ReferenceTrail: return "Reference orbit";
    }
    return "Unknown";
}

void sampling_combo(const char* label, SamplingMode& selected) {
    ImGui::SetNextItemWidth(120.0f);
    if (!ImGui::BeginCombo(label, sampling_name(selected))) return;
    for (SamplingMode mode : {SamplingMode::Single, SamplingMode::SSAA4, SamplingMode::MSAA4}) {
        if (ImGui::Selectable(sampling_name(mode), selected == mode)) selected = mode;
    }
    ImGui::EndCombo();
}

bool playback_button(bool playing, bool comparing) {
    ImGui::BeginDisabled(comparing);
    const bool pressed = ImGui::Button(playing ? "Pause" : "Play");
    ImGui::EndDisabled();
    if (comparing && ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled)) {
        ImGui::SetTooltip("Compare pauses playback. Uncheck Compare to play.\n"
                          "Step and Reset can still change the snapshot.");
    }
    return pressed;
}

ImVec4 display_color(const std::array<double, 3>& linear) {
    const auto channel = [](double value) {
        return static_cast<float>(std::pow(std::clamp(value, 0.0, 1.0), 1.0 / 2.2));
    };
    return {channel(linear[0]), channel(linear[1]), channel(linear[2]), 1.0f};
}

bool trace_matches_selection(const StudioState& state, const RenderFrame& frame) {
    if (!frame.trace || frame.trace->x != state.selected_pixel_x ||
        frame.trace->y != state.selected_pixel_y) return false;
    if (!state.compare_modes) return true;
    return frame.panel_count == 2 && frame.panel_sampling[0] == state.compare_left &&
        frame.panel_sampling[1] == state.compare_right &&
        (!state.frame_cache.asynchronous ||
         state.frame_cache.comparison_key == state.measurement.input_key);
}

void draw_pixel_inspector(StudioState& state, const RenderFrame& frame) {
    ImGui::SeparatorText("Pixel zoom");
    ImGui::SetNextItemWidth(100.0f);
    const char* region_label = state.pixel_region_size == 9 ? "9 x 9" :
                               state.pixel_region_size == 17 ? "17 x 17" : "25 x 25";
    if (ImGui::BeginCombo("Region", region_label)) {
        for (int cells : {9, 17, 25}) {
            const std::string label = std::to_string(cells) + " x " + std::to_string(cells);
            if (ImGui::Selectable(label.c_str(), state.pixel_region_size == cells)) {
                state.pixel_region_size = cells;
            }
        }
        ImGui::EndCombo();
    }
    ImGui::SetItemTooltip("Number of source pixels. Both views use nearest-neighbor magnification.");
    const int panels = frame.panel_count;
    const int panel_width = frame.image.width / panels;
    const bool current_trace = trace_matches_selection(state, frame);
    const auto region = current_trace
        ? studio_pixel_region(frame, frame.trace->x, frame.trace->y, state.pixel_region_size)
        : StudioPixelRegion{};
    ImDrawList* draw = ImGui::GetWindowDrawList();
    if (region.size > 0) {
        const float gap = ImGui::GetStyle().ItemSpacing.x;
        const float cell_size = std::max(1.0f, std::floor(
            (ImGui::GetContentRegionAvail().x - gap * (panels - 1)) / panels / region.size));
        const int local_x = frame.trace->x % panel_width;
        for (int panel = 0; panel < panels; ++panel) {
            if (panel > 0) ImGui::SameLine(0, gap);
            ImGui::BeginGroup();
            ImGui::Text("%s%s", panels == 2 ? (panel == 0 ? "L " : "R ") : "",
                        sampling_name(frame.panel_sampling[panel]));
            const ImVec2 origin = ImGui::GetCursorScreenPos();
            ImGui::Dummy(ImVec2(region.size * cell_size, region.size * cell_size));
            for (int row = 0; row < region.size; ++row) {
                for (int col = 0; col < region.size; ++col) {
                    const int x = panel * panel_width + region.x + col;
                    const int y = region.y + row;
                    const std::size_t pixel = (static_cast<std::size_t>(y) * frame.image.width + x) * 3;
                    const ImU32 color = IM_COL32(frame.image.rgb[pixel], frame.image.rgb[pixel + 1],
                                                 frame.image.rgb[pixel + 2], 255);
                    const ImVec2 a(origin.x + col * cell_size, origin.y + row * cell_size);
                    draw->AddRectFilled(a, {a.x + cell_size, a.y + cell_size}, color);
                }
            }
            const ImVec2 center(origin.x + (local_x - region.x) * cell_size,
                                 origin.y + (frame.trace->y - region.y) * cell_size);
            draw->AddRect(center, {center.x + cell_size, center.y + cell_size},
                          IM_COL32(255, 255, 255, 255), 0.0f, 0, 1.0f);
            ImGui::EndGroup();
        }
    } else if (state.inspect_pixel && state.selected_pixel_x >= 0) {
        ImGui::TextDisabled("Updating pixel...");
    } else {
        ImGui::TextWrapped("%s", state.inspect_pixel
            ? "Click the scene to inspect a pixel."
            : "Enable Inspect to select a pixel.");
    }

    ImGui::Spacing();
    ImGui::SeparatorText("Frame cost");
    if (ImGui::BeginTable("##frame-cost", 3, ImGuiTableFlags_BordersInnerH |
                                               ImGuiTableFlags_SizingStretchProp)) {
        ImGui::TableSetupColumn("Method", ImGuiTableColumnFlags_WidthStretch, 1.2f);
        ImGui::TableSetupColumn("Shades", ImGuiTableColumnFlags_WidthStretch, 1.0f);
        ImGui::TableSetupColumn("Time (ms)", ImGuiTableColumnFlags_WidthStretch, 1.1f);
        ImGui::TableHeadersRow();
        for (int panel = 0; panel < panels; ++panel) {
            ImGui::TableNextRow();
            ImGui::TableNextColumn();
            ImGui::Text("%s%s", panels == 2 ? (panel == 0 ? "L " : "R ") : "",
                        sampling_name(frame.panel_sampling[panel]));
            ImGui::TableNextColumn();
            ImGui::Text("%llu", static_cast<unsigned long long>(panels == 2
                ? frame.panel_shade_evaluations[panel] : frame.shade_evaluations));
            ImGui::TableNextColumn();
            if (state.measurement.ready) ImGui::Text("%.2f", state.measurement.median_ms[panel]);
            else ImGui::TextDisabled("--");
        }
        ImGui::EndTable();
    }
    const auto& measurement = state.measurement;
    if (measurement.running) {
        ImGui::TextDisabled("Measuring... %d/%d", std::max(0, measurement.completed_runs -
            StudioRenderMeasurement::warmup_runs), StudioRenderMeasurement::sample_runs);
    } else if (measurement.waiting) {
        ImGui::TextDisabled("Waiting for a steady view...");
    } else if (!measurement.ready) {
        ImGui::TextDisabled("Pause to measure automatically.");
    }
    ImGui::PushTextWrapPos(0.0f);
    ImGui::TextDisabled("Time (ms): median of %d renders (CPU only)", StudioRenderMeasurement::sample_runs);
    ImGui::PopTextWrapPos();
    ImGui::SetItemTooltip("Automatically measures a stationary view: 3 warm-up renders, then 11 timed renders. "
                         "The median stays fixed until the scene, view or sampling method changes. "
                         "Detailed process recording is disabled during measurement. "
                         "Excludes final trace extraction, image upload, comparison stitching and UI. "
                         "Moving the pixel selection or changing Region keeps the timing result.");
    ImGui::TextDisabled("%d x %d per view", panel_width, frame.image.height);
    ImGui::Spacing();
    auto& disclosure = state.pixel_disclosure;
    ImGui::SetNextItemOpen(disclosure.details, ImGuiCond_Always);
    disclosure.details = ImGui::CollapsingHeader("Details");
    if (!disclosure.details) {
        disclosure.close_details();
        return;
    }
    if (!current_trace) return;
    const PixelTrace& trace = *frame.trace;
    ImGui::Text("Pixel (%d, %d)", trace.x % panel_width, trace.y);
    for (int panel = 0; panel < panels; ++panel) {
        const std::size_t pixel = (static_cast<std::size_t>(trace.y) * frame.image.width +
                                   panel * panel_width + trace.x % panel_width) * 3;
        ImGui::Text("%sRGB %u, %u, %u", panels == 2 ? (panel == 0 ? "Left " : "Right ") : "",
                    frame.image.rgb[pixel], frame.image.rgb[pixel + 1], frame.image.rgb[pixel + 2]);
    }
    ImGui::TextDisabled("Filter: Nearest neighbor");
    if (panels == 2) ImGui::TextDisabled("Samples: %s view (clicked side)",
                                        trace.x < panel_width ? "left" : "right");
    draw_pixel_process(state, trace);
    ImGui::SeparatorText("Samples");
    const ImVec2 diagram = ImGui::GetCursorScreenPos();
    ImGui::Dummy(ImVec2(112.0f, 112.0f));
    draw->AddRectFilled(diagram, {diagram.x + 112.0f, diagram.y + 112.0f},
                        IM_COL32(27, 32, 40, 255));
    for (std::size_t index = 0; index < trace.samples.size(); ++index) {
        const auto& sample = trace.samples[index];
        const ImVec4 color = display_color(sample.linear_rgb);
        const ImVec2 center(diagram.x + static_cast<float>(sample.position.x) * 112.0f,
                            diagram.y + static_cast<float>(sample.position.y) * 112.0f);
        const float radius = trace.samples.size() > 4 ? 9.0f : 14.0f;
        draw->AddCircleFilled(center, radius, ImGui::ColorConvertFloat4ToU32(color));
        draw->AddCircle(center, radius, IM_COL32(240, 245, 250, 255), 0, 2.0f);
        draw->AddText({center.x - 4.0f, center.y - 7.0f}, IM_COL32(0, 0, 0, 255),
                      std::to_string(index + 1).c_str());
    }
    for (std::size_t index = 0; index < trace.samples.size(); ++index) {
        const auto& sample = trace.samples[index];
        const char* body = sample.body_index >= 0 &&
                           sample.body_index < static_cast<int>(state.session.project().bodies.size())
            ? state.session.project().bodies[sample.body_index].name.c_str() : "Background";
        ImGui::Text("%zu  %s / %s", index + 1, body,
                    trace_surface_name(sample.surface));
        ImGui::SameLine(0, 8);
        if (sample.body_index < 0) ImGui::TextDisabled("depth -");
        else ImGui::TextDisabled("depth %.3f", sample.depth);
        ImGui::TextDisabled("    linear %.3f  %.3f  %.3f", sample.linear_rgb[0],
                            sample.linear_rgb[1], sample.linear_rgb[2]);
    }
}

void edit_appearance(StudioState& state) {
    const Appearance current = state.session.project().bodies[state.selected].appearance;
    auto update = [&](auto edit) {
        Project next = state.session.project();
        edit(next.bodies[state.selected].appearance);
        replace_project(state, std::move(next), "Appearance");
    };

    float primary[3] = {hex_channel(current.primary, 1), hex_channel(current.primary, 3),
                        hex_channel(current.primary, 5)};
    if (ImGui::ColorEdit3("Primary", primary)) update([&](Appearance& a) { a.primary = to_hex(primary); });
    float secondary[3] = {hex_channel(current.secondary, 1), hex_channel(current.secondary, 3),
                          hex_channel(current.secondary, 5)};
    if (ImGui::ColorEdit3("Secondary", secondary)) update([&](Appearance& a) { a.secondary = to_hex(secondary); });
    std::uint32_t seed = current.seed;
    if (ImGui::InputScalar("Seed", ImGuiDataType_U32, &seed)) {
        update([&](Appearance& a) { a.seed = seed; });
    }
    float bands = static_cast<float>(current.bands);
    if (ImGui::SliderFloat("Bands", &bands, 0.0f, 40.0f)) update([&](Appearance& a) { a.bands = bands; });
    float terrain = static_cast<float>(current.terrain);
    if (ImGui::SliderFloat("Terrain", &terrain, 0.0f, 1.0f)) update([&](Appearance& a) { a.terrain = terrain; });
    float clouds = static_cast<float>(current.clouds);
    if (ImGui::SliderFloat("Clouds", &clouds, 0.0f, 1.0f)) update([&](Appearance& a) { a.clouds = clouds; });
    float ring = static_cast<float>(current.ring_width);
    if (ImGui::SliderFloat("Ring width", &ring, 0.0f, 2.0f)) update([&](Appearance& a) { a.ring_width = ring; });
}

void edit_solar_design(StudioState& state) {
    // Editing replaces the project's bodies; keep values, not a reference into them.
    const BodyKind kind = state.session.project().bodies[state.selected].kind;
    const DesignOverrides current = state.session.project().bodies[state.selected].design;
    const auto update = [&](const char* label, auto edit) {
        Project next = state.session.project();
        edit(next.bodies[state.selected].design);
        replace_project(state, std::move(next), label);
    };
    auto slider = [&](const char* label, double value, float low, float high, auto edit) {
        ImGui::TextUnformatted(label);
        ImGui::PushID(label);
        ImGui::SetNextItemWidth(-1.0f);
        float candidate = static_cast<float>(value);
        if (ImGui::SliderFloat("##value", &candidate, low, high)) {
            update(label, [&](DesignOverrides& d) { edit(d, candidate); });
        }
        ImGui::PopID();
    };
    switch (kind) {
    case BodyKind::Sun:
        ImGui::SeparatorText("Photosphere");
        slider("Artistic photosphere relief", current.relief, 0.0f, 4.0f,
               [](DesignOverrides& d, float v) { d.relief = v; });
        slider("Color temperature", current.color_shift, -1.0f, 1.0f,
               [](DesignOverrides& d, float v) { d.color_shift = v; });
        slider("Granulation", current.granulation, 0.0f, 3.0f,
               [](DesignOverrides& d, float v) { d.granulation = v; });
        slider("Granule scale", current.granule_scale, 0.2f, 3.0f,
               [](DesignOverrides& d, float v) { d.granule_scale = v; });
        slider("Sunspot intensity", current.sunspot_strength, 0.0f, 3.0f,
               [](DesignOverrides& d, float v) { d.sunspot_strength = v; });
        break;
    case BodyKind::Mercury:
        ImGui::SeparatorText("Cratered surface");
        slider("Image-derived crater relief", current.relief, 0.0f, 4.0f,
               [](DesignOverrides& d, float v) { d.relief = v; });
        slider("Crater depth", current.crater_depth, 0.0f, 3.0f,
               [](DesignOverrides& d, float v) { d.crater_depth = v; });
        slider("Crater contrast", current.band_contrast, 0.0f, 3.0f,
               [](DesignOverrides& d, float v) { d.band_contrast = v; });
        slider("Surface tone", current.color_shift, -1.0f, 1.0f,
               [](DesignOverrides& d, float v) { d.color_shift = v; });
        break;
    case BodyKind::Venus:
        ImGui::SeparatorText("Cloud deck");
        slider("Artistic cloud-top relief", current.relief, 0.0f, 4.0f,
               [](DesignOverrides& d, float v) { d.relief = v; });
        slider("Cloud opacity", current.cloud_opacity, 0.0f, 1.0f,
               [](DesignOverrides& d, float v) { d.cloud_opacity = v; });
        slider("Warmth", current.color_shift, -1.0f, 1.0f,
               [](DesignOverrides& d, float v) { d.color_shift = v; });
        ImGui::SeparatorText("Radar surface");
        slider("Surface relief", current.radar_relief, 0.0f, 4.0f,
               [](DesignOverrides& d, float v) { d.radar_relief = v; });
        if (current.cloud_opacity < 0.99) ImGui::TextDisabled("Exposed surface is radar-derived");
        break;
    case BodyKind::Earth:
        ImGui::SeparatorText("Surface");
        slider("Relative terrain relief", current.relief, 0.0f, 4.0f,
               [](DesignOverrides& d, float v) { d.relief = v; });
        slider("Land / ocean tone", current.color_shift, -1.0f, 1.0f,
               [](DesignOverrides& d, float v) { d.color_shift = v; });
        slider("Polar ice", current.ice_extent, 0.0f, 1.0f,
               [](DesignOverrides& d, float v) { d.ice_extent = v; });
        ImGui::SeparatorText("Clouds");
        slider("Cloud cover", current.cloud_opacity, 0.0f, 1.0f,
               [](DesignOverrides& d, float v) { d.cloud_opacity = v; });
        slider("Cloud drift", current.cloud_motion, 0.0f, 3.0f,
               [](DesignOverrides& d, float v) { d.cloud_motion = v; });
        break;
    case BodyKind::Mars:
        ImGui::SeparatorText("Terrain");
        slider("Relative elevation relief", current.relief, 0.0f, 4.0f,
               [](DesignOverrides& d, float v) { d.relief = v; });
        slider("Rust tone", current.color_shift, -1.0f, 1.0f,
               [](DesignOverrides& d, float v) { d.color_shift = v; });
        slider("Dust", current.dust_opacity, 0.0f, 1.0f,
               [](DesignOverrides& d, float v) { d.dust_opacity = v; });
        break;
    case BodyKind::Saturn:
        ImGui::SeparatorText("Cloud belts");
        slider("Artistic cloud-top relief", current.relief, 0.0f, 4.0f,
               [](DesignOverrides& d, float v) { d.relief = v; });
        slider("Cloud tone", current.color_shift, -1.0f, 1.0f,
               [](DesignOverrides& d, float v) { d.color_shift = v; });
        slider("Band contrast", current.band_contrast, 0.0f, 3.0f,
               [](DesignOverrides& d, float v) { d.band_contrast = v; });
        slider("Ring density", current.ring_width, 0.0f, 1.0f,
               [](DesignOverrides& d, float v) { d.ring_width = v; });
        slider("Cassini gap", current.cassini_gap, 0.0f, 3.0f,
               [](DesignOverrides& d, float v) { d.cassini_gap = v; });
        slider("Ring tilt offset", current.ring_tilt_offset, -30.0f, 30.0f,
               [](DesignOverrides& d, float v) { d.ring_tilt_offset = v; });
        break;
    case BodyKind::Jupiter:
        ImGui::SeparatorText("Cloud belts");
        slider("Artistic cloud-top relief", current.relief, 0.0f, 4.0f,
               [](DesignOverrides& d, float v) { d.relief = v; });
        slider("Cloud-belt relief", current.belt_relief, 0.0f, 3.0f,
               [](DesignOverrides& d, float v) { d.belt_relief = v; });
        slider("Band contrast", current.band_contrast, 0.0f, 3.0f,
               [](DesignOverrides& d, float v) { d.band_contrast = v; });
        slider("Great Red Spot size", current.storm_scale, 0.0f, 3.0f,
               [](DesignOverrides& d, float v) { d.storm_scale = v; });
        slider("Spot relief", current.storm_relief, 0.0f, 3.0f,
               [](DesignOverrides& d, float v) { d.storm_relief = v; });
        slider("Cloud tone", current.color_shift, -1.0f, 1.0f,
               [](DesignOverrides& d, float v) { d.color_shift = v; });
        break;
    case BodyKind::Uranus:
        ImGui::SeparatorText("Ice giant");
        slider("Artistic cloud-top relief", current.relief, 0.0f, 4.0f,
               [](DesignOverrides& d, float v) { d.relief = v; });
        slider("Cyan tone", current.color_shift, -1.0f, 1.0f,
               [](DesignOverrides& d, float v) { d.color_shift = v; });
        slider("Cloud contrast", current.band_contrast, 0.0f, 3.0f,
               [](DesignOverrides& d, float v) { d.band_contrast = v; });
        slider("Axis tilt offset", current.axis_tilt_offset, -30.0f, 30.0f,
               [](DesignOverrides& d, float v) { d.axis_tilt_offset = v; });
        slider("Faint rings", current.ring_width, 0.0f, 1.0f,
               [](DesignOverrides& d, float v) { d.ring_width = v; });
        break;
    case BodyKind::Neptune:
        ImGui::SeparatorText("Cloud deck");
        slider("Artistic cloud-top relief", current.relief, 0.0f, 4.0f,
               [](DesignOverrides& d, float v) { d.relief = v; });
        slider("Blue tone", current.color_shift, -1.0f, 1.0f,
               [](DesignOverrides& d, float v) { d.color_shift = v; });
        slider("Cloud contrast", current.band_contrast, 0.0f, 3.0f,
               [](DesignOverrides& d, float v) { d.band_contrast = v; });
        slider("Storm size", current.storm_scale, 0.0f, 3.0f,
               [](DesignOverrides& d, float v) { d.storm_scale = v; });
        break;
    default:
        break;
    }
    if (kind != BodyKind::Sun && ImGui::CollapsingHeader("Light and atmosphere")) {
        slider("Fine surface detail", current.surface_detail, 0.0f, 2.0f,
               [](DesignOverrides& d, float v) { d.surface_detail = v; });
        if(kind==BodyKind::Mercury || kind==BodyKind::Venus || kind==BodyKind::Earth || kind==BodyKind::Mars) {
            slider(kind==BodyKind::Venus?"Radar surface roughness":"Surface roughness",
                current.surface_roughness,0.0f,1.0f,[](DesignOverrides& d,float v){d.surface_roughness=v;});
            ImGui::TextWrapped(kind==BodyKind::Venus?"Surface finish is visible when clouds are transparent.":
                "Lower values give smoother highlights; higher values give a dry, matte surface.");
        }
        if (kind != BodyKind::Mercury) {
            slider("Atmosphere density", current.atmosphere_density, 0.0f, 2.0f,
                   [](DesignOverrides& d, float v) { d.atmosphere_density = v; });
        }
        if (kind == BodyKind::Earth) {
            slider("Cloud altitude", current.cloud_altitude, 0.005f, 0.06f,
                   [](DesignOverrides& d, float v) { d.cloud_altitude = std::clamp(double(v), 0.005, 0.06); });
            slider("Cloud shadow", current.cloud_shadow, 0.0f, 1.0f,
                   [](DesignOverrides& d, float v) { d.cloud_shadow = v; });
        }
        ImGui::TextWrapped("Sunlight follows the Sun in simulation. Close-ups use photographic lighting.");
    }
    if ((kind == BodyKind::Jupiter || kind == BodyKind::Saturn || kind == BodyKind::Uranus ||
         kind == BodyKind::Neptune) && ImGui::CollapsingHeader("Cloud flow and storms")) {
        slider("Cloud-band warp", current.band_warp, 0.0f, 1.0f,
               [](DesignOverrides& d, float v) { d.band_warp = v; });
        if (kind == BodyKind::Jupiter || kind == BodyKind::Neptune) {
            slider("Storm longitude (degrees)", current.storm_longitude * 360.0, 0.0f, 360.0f,
                   [](DesignOverrides& d, float v) { d.storm_longitude = v / 360.0; });
            slider("Storm latitude (north positive)", 90.0 - current.storm_latitude * 180.0, -75.6f, 75.6f,
                   [](DesignOverrides& d, float v) { d.storm_latitude = std::clamp((90.0 - v) / 180.0, 0.08, 0.92); });
            slider("Storm aspect", current.storm_aspect, 0.5f, 2.0f,
                   [](DesignOverrides& d, float v) { d.storm_aspect = v; });
            if (current.storm_influence==0) {
                if (ImGui::Button("Enable local storm editing"))
                    update("Local storm editing",[](DesignOverrides& d){d.storm_influence=.1;});
            } else {
                slider("Influence padding",current.storm_influence,.02f,.25f,
                       [](DesignOverrides& d,float v){d.storm_influence=std::clamp(double(v),.02,.25);});
            }
            ImGui::SeparatorText("Canvas tool");
            if (ImGui::RadioButton("Sculpt",state.canvas_tool==StudioCanvasTool::Sculpt)) {
                finish_studio_storm_drag(state);state.canvas_tool=StudioCanvasTool::Sculpt;
            }
            ImGui::SameLine();
            if (ImGui::RadioButton("Move storm",state.canvas_tool==StudioCanvasTool::MoveStorm)) {
                state.sculpt_stroke.end();state.canvas_tool=StudioCanvasTool::MoveStorm;
                if(current.storm_influence==0)update("Local storm editing",[](DesignOverrides& d){d.storm_influence=.1;});
            }
            if (kind == BodyKind::Neptune) {
                slider("Storm relief", current.storm_relief, 0.0f, 3.0f,
                       [](DesignOverrides& d, float v) { d.storm_relief = v; });
            }
            ImGui::TextWrapped("Drag the storm handle. Guides bound the affected latitudes; padding controls their edges. Near a half-turn move, longitude influence expands across the globe to keep the flow continuous.");
        }
    }
    if (state.design_view && ImGui::CollapsingHeader("Sculpt brush", ImGuiTreeNodeFlags_DefaultOpen)) {
        if (ImGui::RadioButton("Raise", state.sculpt_mode == SculptMode::Raise)) {
            state.sculpt_mode = SculptMode::Raise;
        }
        ImGui::SameLine();
        if (ImGui::RadioButton("Lower", state.sculpt_mode == SculptMode::Lower)) {
            state.sculpt_mode = SculptMode::Lower;
        }
        ImGui::SameLine();
        if (ImGui::RadioButton("Smooth", state.sculpt_mode == SculptMode::Smooth)) {
            state.sculpt_mode = SculptMode::Smooth;
        }
        if (kind == BodyKind::Venus) {
            if (ImGui::RadioButton("Cloud top", state.sculpt_layer == SolarShapeLayer::Visible)) {
                state.sculpt_layer = SolarShapeLayer::Visible;
            }
            ImGui::SameLine();
            if (ImGui::RadioButton("Radar surface",
                                   state.sculpt_layer == SolarShapeLayer::VenusRadar)) {
                state.sculpt_layer = SolarShapeLayer::VenusRadar;
            }
        }
        ImGui::SliderFloat("Brush size", &state.sculpt_radius, 0.12f, 0.8f);
        ImGui::SliderFloat("Strength", &state.sculpt_strength, 0.1f, 1.0f);
        ImGui::TextWrapped("Paint with the left mouse button. Rotate with the right. Ctrl/Cmd+Z undoes a stroke.");
    }
}

void draw_reset_body(StudioState& state) {
    const auto kind=state.session.project().bodies[state.selected].kind;
    if (ImGui::Button("Reset this body", ImVec2(-1, 0))) {
        try {
            Project next = state.session.project();
            next.bodies[state.selected].design = baseline_design(kind);
            state.history.finish();
            apply_studio_edit(state, std::move(next), "Reset body",
                              state.session.project().bodies[state.selected].id);
            state.sculpt_history.clear_body(kind);
            state.sculpt_stroke.end();
            state.notice = "Body reset";
        }
        catch (const std::exception& error) { state.notice = error.what(); }
    }
}

void edit_motion(StudioState& state) {
    const BodySpec current = state.session.project().bodies[state.selected];
    auto update = [&](auto edit) {
        Project next = state.session.project();
        edit(next.bodies[state.selected]);
        replace_project(state, std::move(next));
    };
    double mass = current.mass;
    if (ImGui::InputDouble("Mass", &mass,
                           state.session.project().solar_system ? 0.0 : 0.1,
                           state.session.project().solar_system ? 0.0 : 1.0,
                           state.session.project().solar_system ? "%.8g" : "%.4f")) {
        update([&](BodySpec& b) { b.mass = mass; });
    }
    double radius = current.radius;
    if (ImGui::InputDouble(state.session.project().solar_system ? "Collision radius" : "Radius",
                           &radius, state.session.project().solar_system ? 0.0 : 0.01,
                           state.session.project().solar_system ? 0.0 : 0.1,
                           state.session.project().solar_system ? "%.8g" : "%.4f")) {
        update([&](BodySpec& b) { b.radius = radius; });
    }
    ImGui::SeparatorText("Initial position");
    double x = current.position.x, y = current.position.y;
    if (ImGui::InputDouble("X##position", &x, 0.1, 1.0, "%.3f")) update([&](BodySpec& b) { b.position.x = x; });
    if (ImGui::InputDouble("Y##position", &y, 0.1, 1.0, "%.3f")) update([&](BodySpec& b) { b.position.y = y; });
    double z=current.position.z;
    if(ImGui::InputDouble("Z##position",&z,.0001,.01,"%.7f"))update([&](BodySpec& b){b.position.z=z;});
    ImGui::SeparatorText("Initial velocity");
    double vx = current.velocity.x, vy = current.velocity.y;
    if (ImGui::InputDouble("X##velocity", &vx, 0.1, 1.0, "%.3f")) update([&](BodySpec& b) { b.velocity.x = vx; });
    if (ImGui::InputDouble("Y##velocity", &vy, 0.1, 1.0, "%.3f")) update([&](BodySpec& b) { b.velocity.y = vy; });
    double vz=current.velocity.z;
    if(ImGui::InputDouble("Z##velocity",&vz,.0001,.01,"%.7f"))update([&](BodySpec& b){b.velocity.z=vz;});
    draw_studio_orbital_editor(state);
}

std::string scene_body_label(const BodySpec& body) { return body.name; }
bool body_matches_search(const BodySpec& body,const char* filter) {
    const auto contains=[&](const std::string& value) {
        return std::search(value.begin(),value.end(),filter,filter+std::strlen(filter),
            [](unsigned char a,unsigned char b){return std::tolower(a)==std::tolower(b);})!=value.end();
    };
    return !*filter || contains(body.name) || contains(body.id);
}
void draw_featured_story(StudioState& state,const char* id,const char* title,const char* subtitle,int illustration) {
    const auto a=ImGui::GetCursorScreenPos();
    const float width=ImGui::GetContentRegionAvail().x;
    const bool clicked=ImGui::InvisibleButton(id,{width,132});
    auto* draw=ImGui::GetWindowDrawList();
    draw->AddRectFilled(a,{a.x+width,a.y+132},ImGui::IsItemHovered()?IM_COL32(39,39,39,235):IM_COL32(24,24,24,225),2);
    auto* heading=studio_heading_font();if(!heading)heading=ImGui::GetFont();
    draw->AddText(heading,heading->FontSize,{a.x+16,a.y+15},IM_COL32(242,242,242,255),title,nullptr,width-75);
    draw->AddText({a.x+16,a.y+106},IM_COL32(196,157,88,255),subtitle);
    const ImVec2 center{a.x+width-42,a.y+74};
    if(illustration==0) {
        draw->AddCircleFilled(center,24,IM_COL32(43,94,122,255),40);
        draw->AddEllipse(center,{23,8},IM_COL32(122,170,151,210),.6f,40,3);
        draw->AddCircle(center,26,IM_COL32(110,174,206,75),40,1);
    }else if(illustration==1) {
        draw->AddCircleFilled(center,20,IM_COL32(23,23,25,255),40);
        draw->AddCircle(center,23,IM_COL32(213,178,107,220),48,2);
        draw->AddCircle(center,27,IM_COL32(213,178,107,55),48,3);
    }else {
        draw->AddLine({center.x-28,center.y+20},{center.x+29,center.y-26},IM_COL32(89,164,183,200),1);
        draw->AddRectFilled({center.x-8,center.y-7},{center.x+7,center.y+8},IM_COL32(209,181,119,255));
        draw->AddRectFilled({center.x-31,center.y-5},{center.x-11,center.y+6},IM_COL32(47,74,102,255));
        draw->AddRectFilled({center.x+11,center.y-5},{center.x+31,center.y+6},IM_COL32(47,74,102,255));
    }
    if(!clicked)return;
    if(illustration==0) {
        if(!state.session.project().flexible_catalog)activate_studio_preset(state,DemoPreset::EarthTerrain);
        else {
            const auto& bodies=state.session.project().bodies;
            const auto earth=std::find_if(bodies.begin(),bodies.end(),[](const auto& body){return body.id=="earth";});
            if(earth!=bodies.end())begin_studio_design_focus(state,int(earth-bodies.begin()));
            else state.notice="Earth is not present in this scene. Choose a body from Bodies.";
        }
    }
    else if(illustration==1)apply_studio_celestial_preset(state,3);
    else {select_studio_workspace(state,StudioWorkspace::Experiment);start_studio_mission(state,"orbit-change");}
}
void draw_sidebar(StudioState& state,float width) {
    const bool compact=width<100;
    const auto screen=ImGui::GetIO().DisplaySize;
    const auto layout=studio_layout(screen.x,screen.y,state.navigation_open,studio_inspector_visible(state));
    ImGui::BeginChild("##sidebar",ImVec2(width,layout.body_height),ImGuiChildFlags_Borders);
    ImGui::BeginDisabled(state.camera_transition.has_value());
    if(ImGui::Button(compact?">":"SOLAR SYSTEM   <###Navigation",ImVec2(-1,0)))state.navigation_open=!state.navigation_open;
    const bool featured=!compact && effective_studio_workspace(state)==StudioWorkspace::Explore &&
        !state.design_view && state.session.mode()==SessionMode::Design && state.session.project().solar_system;
    if(featured) {
        if(ImGui::Button("Featured"))state.show_featured=true;
        ImGui::SameLine();if(ImGui::Button("Bodies"))state.show_featured=false;
    }
    const bool show_stories=featured&&state.show_featured;
    if(!compact && !show_stories) {
        ImGui::Spacing();
        ImGui::SetNextItemWidth(-1);
        ImGui::InputTextWithHint("##body-search","Find a body",state.body_filter.data(),state.body_filter.size());
        ImGui::Spacing();
    }
    const float footer=compact?90:100;
    ImGui::BeginChild("##objects",ImVec2(0,std::max(60.f,ImGui::GetContentRegionAvail().y-footer)));
    if(show_stories) {
        ImGui::BeginDisabled(state.session.playing()||state.demos.active()!=DemoPreset::None);
        draw_featured_story(state,"earth-story","A closer\nlook at Earth","SURFACE  /  ATMOSPHERE",0);
        ImGui::Spacing();
        draw_featured_story(state,"eclipse-story","Into the\nMoon's shadow","LIGHT  /  ECLIPSE",1);
        ImGui::Spacing();
        draw_featured_story(state,"mission-story","Shape a\nnew orbit","PROBE  /  EXPERIMENT",2);
        ImGui::EndDisabled();
    }else {
    for(std::size_t i=0;i<state.session.project().bodies.size();++i) {
        const auto& body=state.session.project().bodies[i];const auto name=scene_body_label(body);
        if(!body_matches_search(body,state.body_filter.data()))continue;
        std::string visible=compact?body.name.substr(0,2):name;
        if(!compact)std::transform(visible.begin(),visible.end(),visible.begin(),[](unsigned char c){return char(std::toupper(c));});
        const std::string label=visible+"###"+body.name+"##"+body.id;
        if(ImGui::Selectable(label.c_str(),state.selected==int(i),ImGuiSelectableFlags_None,ImVec2(0,compact?34:36)))select_studio_body(state,int(i));
        ImGui::SetItemTooltip("%s / %s",name.c_str(),body.id.c_str());
    }
    }
    ImGui::EndChild();
    ImGui::Separator();
    if(!compact) {
        ImGui::TextDisabled("%s",state.history.dirty()?"Unsaved changes":"Project saved");
        if(ImGui::Button("Save",ImVec2((width-32)*.5f,0)))save_project(state);
        ImGui::SameLine();
    } else if(ImGui::Button("S###Save",ImVec2(-1,0)))save_project(state);
    ImGui::BeginDisabled(state.session.playing()||state.demos.active()==DemoPreset::Collision);
    if(ImGui::Button(compact?"L###Load":"Load",ImVec2(-1,0)))load_project(state);
    ImGui::EndDisabled();
    ImGui::SetItemTooltip("%s","Open the project path; edit its location in the File menu.");
    ImGui::EndDisabled();ImGui::EndChild();
}
void draw_scene_settings(StudioState& state) {
    if(!state.settings_open)return;
    ImGui::SetNextWindowSize({560,600},ImGuiCond_FirstUseEver);
    ImGui::Begin("Scene and display###scene-settings",&state.settings_open);
    const bool can_edit=state.session.mode()==SessionMode::Design&&state.demos.active()!=DemoPreset::Collision;
    ImGui::BeginDisabled(state.camera_transition.has_value());
    ImGui::SeparatorText("View");
    if(state.session.project().solar_system && state.demos.active()==DemoPreset::None) {
        const bool dated=state.session.project().duration_days>0;
        ImGui::SetNextItemWidth(-1);
        if(ImGui::BeginCombo("Simulation mode",dated?"Dated trajectory / Horizons":"Theoretical simulation")) {
            if(ImGui::Selectable("Theoretical simulation",!dated))start_studio_simulation_mode(state,StudioSimulationMode::Theoretical);
            if(ImGui::Selectable("Dated trajectory / Horizons",dated))start_studio_simulation_mode(state,StudioSimulationMode::Real2026);
            ImGui::EndCombo();
        }
    }
    ImGui::TextWrapped(state.render.true_scale?"Physical sizes. Orbital distances use the project's units.":"Illustrative sizes. Display scale changes appearance; gravity uses physical initial states.");
    ImGui::BeginDisabled(!can_edit);
    float extent = static_cast<float>(state.session.project().view_extent);
    if (ImGui::SliderFloat("Extent", &extent, 1.0f, 20.0f)) {
        Project next = state.session.project();
        next.view_extent = extent;
        replace_project(state, std::move(next));
    }
    float scale = static_cast<float>(state.session.project().display_scale);
    if (ImGui::SliderFloat("Scale", &scale, 0.5f, 8.0f)) {
        Project next = state.session.project();
        next.display_scale = scale;
        replace_project(state, std::move(next));
    }
    ImGui::EndDisabled();
    if (state.session.project().solar_system && !state.session.project().flexible_catalog) {
        ImGui::Spacing();
        ImGui::SeparatorText("Demo presets");
        ImGui::BeginDisabled(state.session.mode() != SessionMode::Design);
        const DemoPreset active = state.demos.active();
        const char* label = active == DemoPreset::EarthTerrain ? "Earth terrain" :
                            active == DemoPreset::SaturnRing ? "Saturn ring edge" :
                            active == DemoPreset::Collision ? "Planet collision" : "Choose preset...";
        ImGui::SetNextItemWidth(-1);
        if (ImGui::BeginCombo("##demo-presets", label)) {
            ImGui::SeparatorText("Appearance & AA");
            if (ImGui::Selectable("Earth terrain", active == DemoPreset::EarthTerrain)) {
                activate_studio_preset(state, DemoPreset::EarthTerrain);
            }
            if (ImGui::Selectable("Saturn ring edge", active == DemoPreset::SaturnRing)) {
                activate_studio_preset(state, DemoPreset::SaturnRing);
            }
            ImGui::SeparatorText("Motion & collisions");
            if (ImGui::Selectable("Planet collision", active == DemoPreset::Collision)) {
                activate_studio_preset(state, DemoPreset::Collision);
            }
            if (active != DemoPreset::None) {
                ImGui::Separator();
                if (ImGui::Selectable("Exit demo")) exit_studio_preset(state);
            }
            ImGui::EndCombo();
        }
        ImGui::EndDisabled();
    }
    ImGui::Spacing();
    ImGui::SeparatorText("Rendering");
    int workers=state.render.workers;
    if(ImGui::SliderInt("CPU workers",&workers,0,16,workers==0?"Auto":"%d"))state.render.workers=workers;
    ImGui::SetItemTooltip("Auto selects a bounded worker count; 1 keeps the serial reference renderer.");
    draw_studio_celestial_controls(state);

    ImGui::Spacing();ImGui::SeparatorText("Experiments and methods");
    draw_studio_experiment_controls(state);
    if(!state.session.project().solar_system) {
        ImGui::BeginDisabled(!can_edit);
        ImGui::BeginDisabled(state.session.project().bodies.size()>=32);
        if(ImGui::Button("Add planet")) {
            try{state.session.add_planet();select_body(state,int(state.session.project().bodies.size()-1));}catch(const std::exception& e){state.notice=e.what();}
        }
        ImGui::EndDisabled();
        ImGui::SameLine();ImGui::BeginDisabled(state.selected==0);
        if(ImGui::Button("Remove")) {
            auto p=state.session.project();p.bodies.erase(p.bodies.begin()+state.selected);replace_project(state,std::move(p));
        }
        ImGui::EndDisabled();ImGui::EndDisabled();
    }
    ImGui::EndDisabled();ImGui::End();
}

std::string body_name(const Project& project, const std::string& id) {
    const auto found = std::find_if(project.bodies.begin(), project.bodies.end(),
                                   [&](const auto& body) { return body.id == id; });
    return found == project.bodies.end() ? id : found->name;
}

void draw_initial_motion(const BodySpec& body) {
    ImGui::TextWrapped("Initial conditions used to start this run. Return to Design to change them.");
    ImGui::SeparatorText("Initial state");
    ImGui::Text("Mass: %.8g", body.mass);
    ImGui::Text("Collision radius: %.8g", body.radius);
    if (body.position.z != 0)
        ImGui::Text("Position: %.5f, %.5f, %.5f", body.position.x, body.position.y, body.position.z);
    else ImGui::Text("Position: %.3f, %.3f", body.position.x, body.position.y);
    if (body.velocity.z != 0)
        ImGui::Text("Velocity: %.5f, %.5f, %.5f", body.velocity.x, body.velocity.y, body.velocity.z);
    else ImGui::Text("Velocity: %.3f, %.3f", body.velocity.x, body.velocity.y);
    ImGui::TextDisabled("Values use simulation units.");
}

void draw_simulation_inspector(StudioState& state) {
    draw_studio_confidence(state);
    if (state.session.project().duration_days > 0) {
        const auto date = simulation_calendar_date(state.session.project(), state.session.snapshot().time);
        ImGui::Text("Date: %s TDB", date.c_str());
        ImGui::TextWrapped("2025-11-28 - 2026-11-28. Newtonian approximation from Horizons initial states. Editing initial conditions creates a DIY variant.");
    }
    ImGui::Checkbox("Impact effects", &state.render.impact_effects);
    ImGui::SetItemTooltip("Artistic flash, ejecta and afterglow. These visuals do not simulate fragmentation.");
    if(state.collision_replay) {
        ImGui::TextColored({.95f,.65f,.32f,1},"Collision replay / 0.25x");
        if(ImGui::Button("Stop replay")) cancel_studio_collision_replay(state);
    }
    const auto snapshot = state.demos.snapshot(state.session.snapshot());
    const auto& project = state.session.project();
    const auto& selected = project.bodies[state.selected];
    const bool collision_demo = state.demos.active() == DemoPreset::Collision;
    ImGui::SeparatorText(collision_demo ? "Demo orbit" : "Live orbit");
    ImGui::Text("t = %.3f   /   %zu active bodies", snapshot.time, snapshot.bodies.size());
    const auto live = std::find_if(snapshot.bodies.begin(), snapshot.bodies.end(),
                                  [&](const auto& body) { return body.id == selected.id; });
    if (live != snapshot.bodies.end()) {
        ImGui::Text("Position: %.6f, %.6f, %.6f", live->position.x, live->position.y,live->position.z);
        ImGui::Text("Speed: %.4f", std::hypot(live->velocity.x, live->velocity.y,live->velocity.z));
        if(project.units==SimulationUnits::Astronomical) {
            ImGui::Text("Speed: %.3f km/s",velocity_in_km_s(project,std::hypot(live->velocity.x,live->velocity.y,live->velocity.z)));
            ImGui::Text("Julian day: %.5f",project.epoch_jd+snapshot.time);
        }
        const auto sun = std::find_if(snapshot.bodies.begin(), snapshot.bodies.end(),
                                      [](const auto& body) { return body.id == "sun"; });
        if (sun != snapshot.bodies.end() && sun != live) {
            ImGui::Text("Distance to Sun: %.4f", std::hypot(live->position.x - sun->position.x,
                                                           live->position.y - sun->position.y,live->position.z-sun->position.z));
        }
    } else {
        const auto impact = std::find_if(snapshot.events.rbegin(), snapshot.events.rend(),
                                        [&](const auto& event) { return event.absorbed == selected.id; });
        if (impact != snapshot.events.rend()) {
            ImGui::TextWrapped("Merged into %s at t = %.3f.",
                              body_name(project, impact->survivor).c_str(), impact->time);
        } else {
            ImGui::TextWrapped("This planet is not active in the current snapshot.");
        }
        ImGui::TextWrapped("Select an active planet to follow it. Return to Design to edit the original.");
    }
    ImGui::PushStyleColor(ImGuiCol_Text, {0.60f, 0.65f, 0.70f, 1.0f});
    ImGui::TextWrapped(project.units==SimulationUnits::Astronomical?"Positions AU; velocities AU/day. Physical sizes available.":"Simulation units. Display sizes are enlarged.");
    ImGui::PopStyleColor();
    if (collision_demo) {
        ImGui::TextWrapped("Temporary Earth and Mars demo. Your DIY project is preserved.");
    } else if ((project.solar_system || project.experiment) && state.session.reference_snapshot()) {
        ImGui::Spacing();
        ImGui::Checkbox("Reference orbit", &state.show_reference_orbit);
        ImGui::SetItemTooltip("Compare this planet's path with the original solar-system catalog at the same time.");
        if (state.show_reference_orbit) {
            ImGui::TextColored({0.95f, 0.64f, 0.24f, 1.0f}, project.experiment ? "Original branch" : "Catalog orbit");
            ImGui::SameLine();
            ImGui::TextColored({0.43f, 0.75f, 0.75f, 1.0f}, "DIY orbit");
        }
    }
    const auto& events = collision_demo ? snapshot.events : state.session.observed_events();
    ImGui::Spacing();
    ImGui::SeparatorText("Collisions");
    if (state.compare_modes) {
        ImGui::TextWrapped("Exit Compare to browse collision events.");
        return;
    }
    if (events.empty()) {
        ImGui::TextWrapped("No collisions yet. Change an initial orbit in Design or try the collision demo.");
        return;
    }
    ImGui::TextWrapped(collision_demo ? "Reset the demo to watch it again, including its fading aftermath." :
                                      "Select an event to watch its approach, impact and aftermath at 0.25x.");
    std::optional<CollisionEvent> replay;
    ImGui::BeginChild("##collision-list", {0, std::max(85.0f, ImGui::GetContentRegionAvail().y)},
                       ImGuiChildFlags_Borders);
    for (auto it = events.rbegin(); it != events.rend(); ++it) {
        ImGui::PushID(static_cast<int>(it - events.rbegin()));
        const bool later = it->time > snapshot.time;
        char label[512]{};
        std::snprintf(label, sizeof(label), "t = %.3f%s\n%s + %s", it->time,
                      later ? "  / later in this run" : "", body_name(project, it->survivor).c_str(),
                      body_name(project, it->absorbed).c_str());
        if (ImGui::Selectable(label, false, ImGuiSelectableFlags_None,
                              {0, ImGui::GetTextLineHeight() * 2 + 8}) && !collision_demo) replay = *it;
        ImGui::SetItemTooltip("%s absorbed %s.%s", body_name(project, it->survivor).c_str(),
                              body_name(project, it->absorbed).c_str(),
                              collision_demo ? "" : " Click for slow replay.");
        ImGui::PopID();
    }
    ImGui::EndChild();
    if (replay) replay_studio_collision(state, *replay);
}

void draw_inspector(StudioState& state, const RenderFrame& frame, float width) {
    // Check the requested selection even while the Pixel tab is hidden. Using
    // the displayed trace here could reopen/reset against an older async frame.
    const std::array<int, 8> target = {state.selected, state.selected_pixel_x,
        state.selected_pixel_y, state.inspect_pixel, state.compare_modes,
        static_cast<int>(state.render.sampling), static_cast<int>(state.compare_left),
        static_cast<int>(state.compare_right)};
    if (target != state.pixel_inspector_target) {
        state.pixel_inspector_target = target;
        state.pixel_disclosure.close_details();
        state.trace_event_index = 0;
    }
    const auto screen=ImGui::GetIO().DisplaySize;
    const auto layout=studio_layout(screen.x,screen.y,state.navigation_open,true);
    ImGui::BeginChild("##inspector", ImVec2(width,layout.body_height), ImGuiChildFlags_Borders);
    ImGui::BeginDisabled(state.camera_transition.has_value());
    const bool simulating = state.session.mode() == SessionMode::Simulate ||
                            state.demos.active() == DemoPreset::Collision;
    const bool switched_stage = simulating != state.inspector_was_simulating;
    if(switched_stage && state.inspector_tab_request<0 && !state.select_pixel_tab)
        state.inspector_tab_request=state.workspace==StudioWorkspace::Experiment?1:0;
    state.inspector_was_simulating = simulating;
    ImGui::TextUnformatted(simulating ? "SIMULATION" : "PLANET DESIGN");
    ImGui::Separator();
    const auto& body = state.session.project().bodies[state.selected];
    ImGui::TextColored({0.50f, 0.88f, 0.83f, 1.0f}, "%s", scene_body_label(body).c_str());
    if (!state.session.project().solar_system) {
      ImGui::BeginDisabled(state.session.mode() != SessionMode::Design);
      ImGui::InputText("Name", state.name.data(), state.name.size());
      if (ImGui::IsItemDeactivatedAfterEdit()) {
        Project next = state.session.project();
        next.bodies[state.selected].name = state.name.data();
        replace_project(state, std::move(next));
      }
      ImGui::EndDisabled();
    }
    if (state.session.project().solar_system && state.design_view && !simulating) {
        ImGui::Checkbox("Show baseline", &state.compare_baseline);
        ImGui::SetItemTooltip("Preview this planet's default appearance without undoing your edits.\n"
                              "Uncheck to return to your design. Unedited planets look identical.");
        if (state.compare_baseline) ImGui::TextDisabled("Baseline preview - uncheck to edit");
    }
    const bool was_pixel_tab_active = state.pixel_tab_active;
    state.pixel_tab_active = false;
    state.design_tab_active = false;
    if (ImGui::BeginTabBar("##inspector-tabs")) {
        const auto stage_tab_flags = (((switched_stage && !state.select_pixel_tab)&&state.inspector_tab_request!=1&&state.inspector_tab_request!=2)||state.inspector_tab_request==0) ? ImGuiTabItemFlags_SetSelected : 0;
        if (ImGui::BeginTabItem(simulating ? "Simulation" :
                               state.session.project().solar_system ? "Design" : "Appearance",
                               nullptr, stage_tab_flags)) {
          if (simulating) {
            draw_simulation_inspector(state);
          } else {
            state.design_tab_active = true;
            ImGui::BeginDisabled(state.session.mode() != SessionMode::Design ||
                                 state.demos.active() == DemoPreset::Collision ||
                                 (state.design_view && (state.compare_baseline || state.compare_design)));
            if (state.session.project().solar_system && !state.design_view) {
                ImGui::Spacing();
                ImGui::TextWrapped("Shape %s using its original surface, atmosphere and features.", body.name.c_str());
                ImGui::PushStyleColor(ImGuiCol_Button, {0.12f, 0.38f, 0.39f, 1.0f});
                if (ImGui::Button(("Design "+body.name).c_str(), {-1, 0})) {
                    begin_studio_design_focus(state, state.selected);
                }
                ImGui::PopStyleColor();
                ImGui::Spacing();
                ImGui::TextWrapped("1. Select a planet.\n2. Adjust parameters or sculpt in close-up.\n3. Run simulation to explore orbits and collisions.");
            } else if (state.session.project().solar_system) edit_solar_design(state);
            else edit_appearance(state);
            ImGui::EndDisabled();
            if(state.session.project().solar_system && state.design_view && ImGui::CollapsingHeader("Design preview")) {
                ImGui::BeginDisabled(state.compare_baseline || state.compare_modes);
                if(ImGui::Button("Capture reference")) capture_studio_design_reference(state);
                ImGui::BeginDisabled(!state.design_reference || state.design_reference_id!=body.id);
                ImGui::Checkbox("Compare reference",&state.compare_design);
                ImGui::EndDisabled();ImGui::EndDisabled();
                if(state.compare_design) ImGui::TextWrapped("Reference / current design. Uncheck to sculpt.");
                ImGui::Separator();
                ImGui::Checkbox("Rotate preview light",&state.render.preview_light);
                ImGui::BeginDisabled(!state.render.preview_light);
                float azimuth=static_cast<float>(state.render.light_azimuth),elevation=static_cast<float>(state.render.light_elevation);
                if(ImGui::SliderAngle("Light direction",&azimuth,-180,180)) state.render.light_azimuth=azimuth;
                if(ImGui::SliderAngle("Light height",&elevation,-80,80)) state.render.light_elevation=elevation;
                ImGui::EndDisabled();
                ImGui::TextWrapped("Preview lighting only. Simulation follows the Sun.");
            }
            if(state.session.project().solar_system && state.design_view) {
                ImGui::BeginDisabled(state.compare_baseline || state.compare_design);
                draw_reset_body(state);ImGui::EndDisabled();
            }
          }
            ImGui::EndTabItem();
        }
        if (ImGui::BeginTabItem(simulating && state.demos.active()!=DemoPreset::Collision ? "Experiment" : simulating ? "Initial state" : "Orbit / Physics",nullptr,state.inspector_tab_request==1?ImGuiTabItemFlags_SetSelected:0)) {
          if (simulating) {
            if(state.workspace==StudioWorkspace::Experiment)draw_studio_experiment_controls(state);
            draw_studio_orbit_controls(state);
            if(state.demos.active()==DemoPreset::Collision || ImGui::CollapsingHeader("Initial conditions"))
                draw_initial_motion(state.demos.project(state.session.project()).bodies[state.selected]);
          }
          else {
            ImGui::BeginDisabled(state.session.mode() != SessionMode::Design ||
                                 state.demos.active() == DemoPreset::Collision);
            if(state.workspace==StudioWorkspace::Experiment)draw_studio_experiment_controls(state);
            edit_motion(state);
            ImGui::EndDisabled();
          }
            ImGui::EndTabItem();
        }
        if (ImGui::BeginTabItem("Pixel", nullptr,
                                (state.select_pixel_tab||state.inspector_tab_request==2) ? ImGuiTabItemFlags_SetSelected : 0)) {
          // SetSelected takes effect on the next tab-bar layout. The old Pixel
          // tab can still be submitted while a workspace requests another tab.
          if(state.inspector_tab_request!=0 && state.inspector_tab_request!=1) {
            state.pixel_tab_active = true;
            // Entering Pixel selects the tool its instructions describe. Do this only
            // on entry, so disabling Inspect or resetting the view remains effective.
            if (!was_pixel_tab_active && !state.camera_transition && !state.inspect_pixel) {
                state.inspect_pixel = true;
                state.selected_pixel_x = state.selected_pixel_y = -1;
                state.sculpt_stroke.end();
            }
            draw_pixel_inspector(state, frame);
          }
            ImGui::EndTabItem();
        }
        ImGui::EndTabBar();
    }
    state.select_pixel_tab = false;state.inspector_tab_request=-1;
    ImGui::EndDisabled();
    ImGui::EndChild();
}

struct SceneNameTag {
    int body_index;
    ImVec2 min, max;
};

std::vector<SceneNameTag> draw_scene_names(StudioState& state, const StudioRenderInput& input, const RenderFrame& frame,
                                         ImVec2 origin, ImVec2 size, bool flip_y) {
    std::vector<SceneNameTag> tags;
    if (!studio_scene_annotations_visible(state) || frame.panel_count != 1) return tags;
    const auto& current = state.session.project().bodies;
    const auto& rendered = state.frame_cache.displayed_input
        ? state.frame_cache.displayed_input->project.bodies : input.project.bodies;
    if (current.size() != rendered.size() ||
        !std::equal(current.begin(), current.end(), rendered.begin(),
                     [](const auto& a, const auto& b) { return a.id == b.id; })) {
        // Loading/removing/reordering bodies can precede publication of the new image.
        state.body_markers.clear();
        state.marker_render_count = static_cast<std::uint64_t>(-1);
        state.marker_pixels = nullptr;
        return tags;
    }
    if (state.marker_render_count != state.frame_cache.render_count ||
        state.marker_pixels != frame.body_index.data()) {
        state.body_markers = studio_body_markers(frame, static_cast<int>(state.session.project().bodies.size()));
        state.marker_render_count = state.frame_cache.render_count;
        state.marker_pixels = frame.body_index.data();
    }
    auto markers = state.body_markers;
    std::stable_sort(markers.begin(), markers.end(), [&](const auto& a, const auto& b) {
        return a.body_index == state.selected && b.body_index != state.selected;
    });
    ImDrawList* draw = ImGui::GetWindowDrawList();
    draw->PushClipRect(origin, {origin.x + size.x, origin.y + size.y}, true);
    const float sx = size.x / frame.image.width, sy = size.y / frame.image.height;
    for (const auto& marker : markers) {
        if (marker.body_index < 0 || marker.body_index >= static_cast<int>(current.size())) continue;
        const bool selected = marker.body_index == state.selected;
        const int min_y = flip_y ? frame.image.height - 1 - marker.max_y : marker.min_y;
        const int max_y = flip_y ? frame.image.height - 1 - marker.min_y : marker.max_y;
        const ImVec2 a{origin.x + marker.min_x * sx, origin.y + min_y * sy};
        const ImVec2 b{origin.x + (marker.max_x + 1) * sx, origin.y + (max_y + 1) * sy};
        const ImU32 accent = selected ? IM_COL32(106, 220, 210, 255) : IM_COL32(190, 205, 220, 225);
        if (selected) {
            const float corner = std::min(12.0f, std::max(5.0f, (b.x - a.x) * 0.15f));
            for (int x_side : {-1, 1}) {
                for (int y_side : {-1, 1}) {
                    const ImVec2 p{x_side < 0 ? a.x - 4 : b.x + 4, y_side < 0 ? a.y - 4 : b.y + 4};
                    draw->AddLine(p, {p.x - x_side * corner, p.y}, accent, 1.5f);
                    draw->AddLine(p, {p.x, p.y - y_side * corner}, accent, 1.5f);
                }
            }
        }
        auto name = state.session.project().bodies[marker.body_index].name;
        std::transform(name.begin(),name.end(),name.begin(),[](unsigned char c){return char(std::toupper(c));});
        const char* end = name.c_str() + name.size();
        const float max_text_width = std::max(20.0f, std::min(150.0f, size.x - 24.0f));
        while (end > name.c_str() && ImGui::CalcTextSize(name.c_str(), end).x > max_text_width) {
            --end;
            while (end > name.c_str() && (static_cast<unsigned char>(*end) & 0xc0) == 0x80) --end;
        }
        const ImVec2 text_size = ImGui::CalcTextSize(name.c_str(), end);
        const ImVec2 tag_size{text_size.x + 14.0f, text_size.y + 8.0f};
        const float center = (a.x + b.x) * 0.5f;
        for (int attempt = 0; attempt < 10; ++attempt) {
            const float candidate_y = attempt % 2 == 0
                ? a.y - tag_size.y - 10.0f - (attempt / 2) * (tag_size.y + 3.0f)
                : b.y + 10.0f + (attempt / 2) * (tag_size.y + 3.0f);
            const ImVec2 p{std::clamp(center + 8.0f, origin.x + 4.0f,
                                      origin.x + size.x - tag_size.x - 4.0f),
                           std::clamp(candidate_y, origin.y + 4.0f,
                                      origin.y + size.y - tag_size.y - 4.0f)};
            const ImVec2 q{p.x + tag_size.x, p.y + tag_size.y};
            const bool overlap = std::any_of(tags.begin(), tags.end(), [&](const auto& tag) {
                return p.x < tag.max.x + 3 && q.x + 3 > tag.min.x &&
                       p.y < tag.max.y + 3 && q.y + 3 > tag.min.y;
            });
            if (overlap) continue;
            const ImVec2 leader{center, p.y + tag_size.y <= a.y ? a.y : b.y};
            draw->AddLine(leader, {p.x, p.y + tag_size.y * 0.5f},
                          selected ? IM_COL32(106, 220, 210, 130) : IM_COL32(160, 180, 200, 75));
            if (selected)draw->AddCircle({center,(a.y+b.y)*.5f},std::max(8.f,(b.x-a.x)*.6f),accent,32,1);
            draw->AddText({p.x + 7, p.y + 4}, accent, name.c_str(), end);
            tags.push_back({marker.body_index, p, q});
            break;
        }
    }
    draw->PopClipRect();
    return tags;
}

void draw_scene(StudioState& state, ImTextureID texture, const StudioRenderInput& input,
                const RenderFrame& frame,
                bool flip_image_y, float width) {
    const auto display=ImGui::GetIO().DisplaySize;
    const auto layout=studio_layout(display.x,display.y,state.navigation_open,studio_inspector_visible(state));
    ImGui::PushStyleColor(ImGuiCol_ChildBg,{0,0,0,0});
    ImGui::BeginChild("##scene", display,ImGuiChildFlags_None,ImGuiWindowFlags_NoScrollbar|ImGuiWindowFlags_NoScrollWithMouse);
    ImGui::PopStyleColor();
    float image_fit=std::min(display.x/frame.image.width,display.y/frame.image.height);
    ImVec2 texture_size(frame.image.width*image_fit,frame.image.height*image_fit);
    ImVec2 texture_origin={(display.x-texture_size.x)*.5f,(display.y-texture_size.y)*.5f};
    const float toolbar_left=layout.navigation_width+40;
    const float toolbar_right=display.x-layout.inspector_width-36;
    ImGui::SetCursorScreenPos({toolbar_left,84});
    const float toolbar_indent=toolbar_left-ImGui::GetWindowPos().x-ImGui::GetStyle().WindowPadding.x;
    ImGui::Indent(toolbar_indent);
    ImGui::BeginGroup();ImGui::PushItemWidth(std::max(100.f,layout.scene_width*.5f));
    const auto continue_row=[&](float item_width) {
        if(ImGui::GetItemRectMax().x+ImGui::GetStyle().ItemSpacing.x+item_width<=toolbar_right)
            ImGui::SameLine();
    };
    const auto button_width=[](const char* label) {
        return ImGui::CalcTextSize(label).x+2*ImGui::GetStyle().FramePadding.x;
    };
    const SceneSnapshot& snapshot = input.snapshot;
    ImGui::BeginDisabled(state.camera_transition.has_value());
    if (ImGui::Button("Reset view")) {
        reset_studio_view(state);
    }
    if (state.session.project().solar_system && state.session.project().bodies[state.selected].kind!=BodyKind::Custom && state.session.mode() == SessionMode::Design &&
        state.demos.active() != DemoPreset::Collision) {
        const bool leaving = state.design_view || state.demos.active() != DemoPreset::None;
        continue_row(button_width(leaving?"Back to system":"Design selected"));
        if (ImGui::Button(leaving ? "Back to system" : "Design selected")) {
            if (leaving) {
                return_studio_overview(state);
            } else {
                begin_studio_design_focus(state, state.selected);
            }
        }
    } else {
        const auto& selected_id = state.session.project().bodies[state.selected].id;
        const bool present = std::any_of(snapshot.bodies.begin(), snapshot.bodies.end(),
                                         [&](const auto& body) { return body.id == selected_id; });
        ImGui::BeginDisabled(!present);
        const bool simulation = state.session.mode() == SessionMode::Simulate;
        continue_row(button_width(simulation?"Follow selected":"Focus selected"));
        if (ImGui::Button(simulation ? "Follow selected" : "Focus selected")) focus_studio_selected(state);
        if (!present) ImGui::SetItemTooltip("Select a planet that is active in this snapshot.");
        ImGui::EndDisabled();
        if (!state.simulation_follow_id.empty() || state.local_extent>0 ||
            !state.session.project().mission_id.empty()) {
            continue_row(button_width("Back to system"));
            if (ImGui::Button("Back to system")) return_studio_overview(state);
        }
    }
    if(state.suspended_experiment && state.session.project().mission_id.empty()) {
        continue_row(button_width("Resume experiment"));
        if(ImGui::Button("Resume experiment"))resume_studio_mission(state);
    }
    if(state.workspace==StudioWorkspace::Explore && !state.design_view &&
       effective_studio_workspace(state)!=StudioWorkspace::Analyze) {
        continue_row(button_width("Details"));
        if(ImGui::Button("Details"))state.inspector_open=!state.inspector_open;
    }
    if(effective_studio_workspace(state)==StudioWorkspace::Analyze) {
    if (ImGui::Checkbox("Compare", &state.compare_modes)) {
        state.differences = {};
        state.selected_pixel_x = state.selected_pixel_y = -1;
        state.sculpt_stroke.end();
        if (state.compare_modes) {
            state.inspect_pixel = true;
            state.select_pixel_tab = true;
            state.selected_pixel_x = std::max(1, state.render.width / 2) / 2;
            state.selected_pixel_y = state.render.height / 2;
            if (state.session.mode() == SessionMode::Simulate) state.session.set_playing(false);
            if(state.collision_replay) state.collision_replay->playing=false;
            if (state.demos.active() == DemoPreset::Collision) state.demos.set_playing(false);
        }
    }
    if (!state.compare_modes) {
        continue_row(ImGui::GetFrameHeight()+ImGui::GetStyle().ItemInnerSpacing.x+ImGui::CalcTextSize("Inspect").x);
        if (ImGui::Checkbox("Inspect", &state.inspect_pixel)) {
            state.selected_pixel_x = state.selected_pixel_y = -1;
            state.sculpt_stroke.end();
            if (state.inspect_pixel) state.select_pixel_tab = true;
        }
    }
    if (state.compare_modes) {
        const auto previous_left = state.compare_left;
        const auto previous_right = state.compare_right;
        sampling_combo("Left", state.compare_left);
        continue_row(120 + ImGui::CalcTextSize("Right").x + ImGui::GetStyle().ItemInnerSpacing.x);
        sampling_combo("Right", state.compare_right);
        if (state.compare_left != previous_left || state.compare_right != previous_right)
            state.differences = {};
        auto& diff = state.differences;
        const char* label = diff.index >= 0 && diff.candidates->size() > 1
            ? "Next difference" : "Find difference";
        continue_row(ImGui::CalcTextSize(label).x + 2 * ImGui::GetStyle().FramePadding.x);
        if (ImGui::Button(label)) request_studio_difference(state);
        if (diff.is_open()) {
            constexpr const char* exit_label = "Exit";
            continue_row(ImGui::CalcTextSize(exit_label).x + 2 * ImGui::GetStyle().FramePadding.x);
            if (ImGui::Button(exit_label)) diff.dismiss();
            ImGui::SetItemTooltip("Exit difference navigation and keep the selected pixel.");
        }
        if (diff.pending) {
            ImGui::TextDisabled("Waiting for comparison...");
        } else if (diff.index >= 0) {
            continue_row(ImGui::CalcTextSize("5 / 5").x);
            ImGui::Text("%d / %d", diff.index + 1, static_cast<int>(diff.candidates->size()));
        } else if (diff.showing_empty_result) {
            ImGui::TextWrapped("No noticeable difference in this view");
        }
        if (state.session.mode() == SessionMode::Simulate ||
            state.demos.active() == DemoPreset::Collision) {
            ImGui::TextDisabled("Playback paused for comparison");
        }
    } else {
        for (SamplingMode mode : {SamplingMode::Single, SamplingMode::SSAA4,
                                  SamplingMode::MSAA4}) {
            if (mode != SamplingMode::Single)
                continue_row(ImGui::GetFrameHeight()+ImGui::GetStyle().ItemInnerSpacing.x+ImGui::CalcTextSize(sampling_name(mode)).x);
            if (ImGui::RadioButton(sampling_name(mode), state.render.sampling == mode)) {
                state.render.sampling = mode;
            }
        }
    }
    }
    continue_row(button_width("View"));
    if(ImGui::Button("View"))ImGui::OpenPopup("##view-options");
    if(ImGui::BeginPopup("##view-options")) {
    ImGui::SetNextItemWidth(180);
    ImGui::Combo("Playback detail", &state.playback_detail,
                 "Full (100%)\0Balanced (80%)\0Smooth (67%)\0");
    ImGui::SetItemTooltip("Fixed playback quality: Balanced is the default. Full favors sharpness; Smooth favors frame rate. Paused and analysis views keep configured quality.");
    ImGui::Checkbox("Orbit guides",&state.show_orbit_guides);
    ImGui::SetItemTooltip("Instantaneous two-body ellipses, derived from current position and velocity. Not future trajectories.");
    if (state.session.project().solar_system && state.demos.active() == DemoPreset::None) {
        const auto scope_button = [&](const char* label, StudioOverview overview) {
            const bool active = !state.design_view && !state.collision_replay &&
                state.simulation_follow_id.empty() && state.overview == overview;
            if (active) ImGui::PushStyleColor(ImGuiCol_Button, {0.12f, 0.38f, 0.39f, 1.0f});
            if (ImGui::Button(label)) select_studio_overview(state, overview);
            if (active) ImGui::PopStyleColor();
        };
        scope_button("Full system", StudioOverview::FullSystem);
        ImGui::SameLine();
        scope_button("Inner system", StudioOverview::InnerSystem);
        ImGui::SameLine();
        bool protect = state.protect_display_sizes;
        if (ImGui::Checkbox("Protect sizes", &protect)) set_studio_size_protection(state, protect);
        ImGui::SetItemTooltip("Limit display scale to the baseline size so enlarged bodies do not hide the inner planets.\n"
                              "Switch off to restore your exaggerated sizes. Physics and saved parameters are unchanged.");
    }    ImGui::EndPopup();
    }
    ImGui::EndDisabled();
    ImGui::PopItemWidth();ImGui::EndGroup();ImGui::Unindent(toolbar_indent);
    if(frame.panel_count>1 || state.inspect_pixel || state.pixel_tab_active) {
        const float left=layout.navigation_width+40;
        const float right=display.x-layout.inspector_width-36;
        const float top=ImGui::GetItemRectMax().y+16;
        const float bottom=display.y-layout.timeline_height-36;
        image_fit=std::max(.01f,std::min(std::max(1.f,right-left)/frame.image.width,
            std::max(1.f,bottom-top)/frame.image.height));
        texture_size={frame.image.width*image_fit,frame.image.height*image_fit};
        texture_origin={left+(right-left-texture_size.x)*.5f,top+std::max(0.f,(bottom-top-texture_size.y)*.5f)};
    }
    ImGui::GetBackgroundDrawList()->AddImage(texture,texture_origin,{texture_origin.x+texture_size.x,texture_origin.y+texture_size.y},
        flip_image_y?ImVec2(0,1):ImVec2(0,0),flip_image_y?ImVec2(1,0):ImVec2(1,1));
    const int image_width = frame.image.width;
    const int image_height = frame.image.height;
    const float fit=texture_size.x/image_width;
    const ImVec2 size=texture_size,top_left=texture_origin;
    if(state.show_orbit_guides && studio_scene_annotations_visible(state) && !state.design_view &&
       state.simulation_follow_id.empty() && state.local_extent==0 && state.demos.active()==DemoPreset::None && frame.panel_count==1) {
        const auto& shown=state.frame_cache.displayed_input?*state.frame_cache.displayed_input:input;
        const ImU32 colors[]={IM_COL32(174,151,187,100),IM_COL32(185,157,74,120),IM_COL32(63,164,190,160),
            IM_COL32(186,110,68,130),IM_COL32(166,146,111,110),IM_COL32(186,169,131,100),IM_COL32(88,157,166,90),IM_COL32(82,116,174,90)};
        auto* draw=ImGui::GetWindowDrawList();
        for(const auto& orbit:studio_osculating_orbits(shown.project,shown.snapshot)) {
            const auto body=std::find_if(shown.project.bodies.begin(),shown.project.bodies.end(),[&](const auto& b){return b.id==orbit.id;});
            const int index=body==shown.project.bodies.end()?0:std::max(0,int(body->kind)-int(BodyKind::Mercury));
            const auto color=colors[index%8];
            for(std::size_t i=1;i<orbit.points.size();++i) {
                const auto a=studio_orbit_project(shown,frame,orbit.points[i-1]),b=studio_orbit_project(shown,frame,orbit.points[i]);
                if(a&&b)draw->AddLine({top_left.x+float(a->x)*fit,top_left.y+float(flip_image_y?image_height-a->y:a->y)*fit},
                    {top_left.x+float(b->x)*fit,top_left.y+float(flip_image_y?image_height-b->y:b->y)*fit},color,.8f);
            }
        }
    }
    const auto name_tags = draw_scene_names(state, input, frame, top_left, size, flip_image_y);
    if (frame.panel_count == 2) {
        ImDrawList* draw = ImGui::GetWindowDrawList();
        const float middle = top_left.x + size.x * 0.5f;
        draw->AddLine({middle, top_left.y}, {middle, top_left.y + size.y},
                      IM_COL32(245, 245, 245, 220), 1.0f);
        draw->AddText({top_left.x + 8.0f, top_left.y + 8.0f}, IM_COL32(230, 235, 240, 255),
                      input.reference_project?"Reference":sampling_name(frame.panel_sampling[0]));
        draw->AddText({middle + 8.0f, top_left.y + 8.0f}, IM_COL32(230, 235, 240, 255),
                      input.reference_project?"Current design":sampling_name(frame.panel_sampling[1]));
    }
    if (state.inspect_pixel && trace_matches_selection(state, frame)) {
        const auto region = studio_pixel_region(frame, frame.trace->x, frame.trace->y,
                                                  state.pixel_region_size);
        const int panel_width = image_width / frame.panel_count;
        for (int panel = 0; panel < frame.panel_count && region.size > 0; ++panel) {
            const int y = flip_image_y ? image_height - region.y - region.size : region.y;
            const ImVec2 a(top_left.x + (panel * panel_width + region.x) * fit,
                            top_left.y + y * fit);
            ImGui::GetWindowDrawList()->AddRect(a,
                {a.x + region.size * fit, a.y + region.size * fit},
                IM_COL32(255, 255, 255, 255), 0.0f, 0, 1.5f);
        }
    }
    ImGui::SetCursorScreenPos(top_left);
    ImGui::InvisibleButton("##scene-interaction", size, ImGuiButtonFlags_EnableNav);
    // Keyboard focus is useful for pixel nudging, but must not count as mouse hover.
    const bool mouse_over_scene = ImGui::IsItemHovered(ImGuiHoveredFlags_NoNavOverride);
    if (state.inspect_pixel && ImGui::IsItemFocused()) {
        // Keep arrow keys on the sampled pixel instead of navigating to another control.
        for (ImGuiKey key : {ImGuiKey_LeftArrow, ImGuiKey_RightArrow,
                             ImGuiKey_UpArrow, ImGuiKey_DownArrow}) {
            ImGui::SetItemKeyOwner(key);
        }
    }
    const bool brush_canvas = state.design_view && state.design_tab_active &&
        state.session.mode()==SessionMode::Design && !state.inspect_pixel && !state.compare_modes &&
        !state.pixel_tab_active && !state.compare_baseline && state.canvas_tool==StudioCanvasTool::Sculpt;
    if (!state.camera_transition && mouse_over_scene && !state.storm_drag && !state.velocity_drag) {
        const float wheel = ImGui::GetIO().MouseWheel;
        if (wheel != 0.0f) {
            if (brush_canvas && ImGui::GetIO().KeyShift) {
                state.sculpt_radius=std::clamp(state.sculpt_radius*std::pow(1.12f,wheel),.12f,.8f);
            } else if (brush_canvas && ImGui::GetIO().KeyCtrl) {
                state.sculpt_strength=std::clamp(state.sculpt_strength+wheel*.05f,.02f,1.0f);
            } else {
            double minimum_zoom = state.design_view && state.session.project().solar_system
                ? 0.4 : 0.08;
            if (!state.design_view && state.session.project().units==SimulationUnits::Astronomical)
                minimum_zoom=1e-9;
            double maximum_zoom = 3.0;
            if (inner_overview(state) && !state.design_view && state.simulation_follow_id.empty()) {
                const double zoom = overview_camera(state).zoom;
                minimum_zoom = std::min(minimum_zoom, .1 * zoom);
                maximum_zoom = std::max(maximum_zoom, 3.0 * zoom);
            }
            if (!state.simulation_follow_id.empty() && state.session.mode() == SessionMode::Simulate) {
                const auto& project = state.session.project();
                const auto snapshot = state.session.snapshot();
                if (const auto* body = simulation_follow_body(state, snapshot)) {
                    const auto& selected = project.bodies[state.selected];
                    const double extent = project.solar_system ? detail_extent(state, selected)
                        : body->radius * project.display_scale;
                    const double follow_scale = extent / project.view_extent;
                    minimum_zoom = 0.4 * follow_scale;
                    if (project.duration_days > 0) {
                        const double radius = body->radius * display_scale(state) *
                            (project.solar_system ? selected.display_radius / selected.radius : 1.0);
                        minimum_zoom = std::max(minimum_zoom, (radius + 0.055) * 0.41421356237309503 /
                                                           (1.35 * project.view_extent));
                    }
                    // Keep the overview range while allowing large close-ups to zoom out smoothly.
                    maximum_zoom = std::max(maximum_zoom, 3.0 * follow_scale);
                }
            }
            state.render.camera.zoom = std::clamp(
                state.render.camera.zoom * std::pow(0.88, wheel), state.local_extent>0?.015:minimum_zoom, maximum_zoom);
            }
        }
    }
    const bool design_canvas = state.design_view && state.session.project().solar_system &&
                               state.session.mode() == SessionMode::Design;
    const bool sculpting = design_canvas && state.design_tab_active && !state.inspect_pixel && !state.compare_modes &&
                           !state.compare_design &&
                           !state.pixel_tab_active &&
                           !state.camera_transition && state.canvas_tool==StudioCanvasTool::Sculpt;
    const bool simulation_closeup = state.session.mode() == SessionMode::Simulate &&
                                    !state.simulation_follow_id.empty();
    const ImGuiMouseButton rotate_button = design_canvas || simulation_closeup || (state.velocity_tool && state.session.mode()==SessionMode::Simulate) || state.inspect_pixel || state.pixel_tab_active
        ? ImGuiMouseButton_Right : ImGuiMouseButton_Left;
    if (!state.camera_transition && !state.storm_drag && !state.velocity_drag && mouse_over_scene &&
        ImGui::IsMouseDragging(rotate_button, 2.0f)) {
        const ImVec2 delta = ImGui::GetIO().MouseDelta;
        state.render.camera.yaw += delta.x * 0.006;
        state.render.camera.pitch = std::clamp(state.render.camera.pitch + delta.y * 0.006,
                                               -1.3, 1.3);
    }
    const bool frame_interactive = studio_frame_can_interact(state);
    if (!frame_interactive) {
        ImGui::GetWindowDrawList()->AddText({top_left.x + 8.0f, top_left.y + 28.0f},
            IM_COL32(210, 220, 235, 255),
            state.frame_cache.displayed_input ? "Updating view..." : "Loading view...");
    }
    if (!ImGui::IsMouseDown(ImGuiMouseButton_Left) || !frame_interactive) state.sculpt_stroke.end();
    const auto& shown=state.frame_cache.displayed_input ? *state.frame_cache.displayed_input : input;
    const auto pixel_mouse=[&]() {
        if(!mouse_over_scene)return std::pair<int,int>{-1,-1};
        const auto mouse=ImGui::GetMousePos();
        int x=int((mouse.x-top_left.x)/size.x*image_width);
        int y=int((mouse.y-top_left.y)/size.y*image_height);
        if(flip_image_y)y=image_height-1-y;
        return std::pair<int,int>{x,y};
    };
    const auto screen=[&](Vec2 p) {
        return ImVec2(top_left.x+float(p.x)*fit,
            top_left.y+float(flip_image_y?image_height-p.y:p.y)*fit);
    };
    const bool orbit_canvas=state.session.mode()==SessionMode::Simulate &&
        !state.session.playing() && !state.inspect_pixel && !state.pixel_tab_active && !state.compare_modes &&
        !state.camera_transition && state.demos.active()!=DemoPreset::Collision;
    const bool orbit_tool=orbit_canvas && state.velocity_tool;
    if(state.velocity_drag && ImGui::IsKeyPressed(ImGuiKey_Escape))finish_studio_velocity_drag(state,false);
    if(state.velocity_drag && (!frame_interactive||!orbit_tool))finish_studio_velocity_drag(state,false);
    if(state.velocity_drag && !ImGui::IsMouseDown(ImGuiMouseButton_Left))finish_studio_velocity_drag(state,true);
    if(orbit_canvas && frame_interactive) {
        auto* draw=ImGui::GetWindowDrawList();
        draw->PushClipRect(top_left,{top_left.x+size.x,top_left.y+size.y},true);
        if(state.prediction) {
            const auto& id=state.session.project().bodies[state.selected].id;
            for(const auto& trail:state.prediction->trails)if(trail.id==id)
                for(std::size_t i=1;i<trail.points.size();++i) {
                    const auto a=studio_orbit_project(shown,frame,trail.points[i-1]);
                    const auto b=studio_orbit_project(shown,frame,trail.points[i]);
                    if(a&&b)draw->AddLine(screen(*a),screen(*b),IM_COL32(87,227,238,220),1.8f);
                }
        }
        if(const auto handle=studio_velocity_handle(state,shown,frame)) {
            const auto a=screen(handle->origin),b=screen(handle->tip);
            draw->AddLine(a,b,IM_COL32(255,210,115,255),2);
            draw->AddCircleFilled(b,6,IM_COL32(255,210,115,255));
            draw->AddText({b.x+10,b.y-10},IM_COL32(255,225,170,255),"Drag velocity");
            if(mouse_over_scene && ImGui::IsMouseClicked(ImGuiMouseButton_Left)) {
                const auto p=pixel_mouse();begin_studio_velocity_drag(state,shown,frame,{double(p.first),double(p.second)});
            }
        }
        if(state.velocity_drag && mouse_over_scene && ImGui::IsMouseDown(ImGuiMouseButton_Left)) {
            const auto p=pixel_mouse();move_studio_velocity_drag(state,shown,frame,{double(p.first),double(p.second)});
        }
        draw->PopClipRect();
    }
    const auto outline=[&](Vec2 uv,double radius,ImU32 color) {
        const auto points=studio_surface_outline(shown,frame,state.selected,uv,radius);
        for(std::size_t i=1;i<points.size();++i) if(points[i-1]&&points[i])
            ImGui::GetWindowDrawList()->AddLine(screen(*points[i-1]),screen(*points[i]),color,1.6f);
    };
    if (!ImGui::IsMouseDown(ImGuiMouseButton_Left)) finish_studio_storm_drag(state);
    const bool storm_tool=design_canvas && state.design_tab_active && !state.compare_baseline &&
        !state.compare_modes && !state.inspect_pixel && !state.pixel_tab_active && !state.camera_transition &&
        state.canvas_tool==StudioCanvasTool::MoveStorm &&
        (state.session.project().bodies[state.selected].kind==BodyKind::Jupiter ||
         state.session.project().bodies[state.selected].kind==BodyKind::Neptune);
    if(storm_tool && frame_interactive) {
        const auto& d=shown.project.bodies[state.selected].design;
        const Vec2 center{d.storm_longitude,d.storm_latitude};
        if(const auto p=studio_surface_position(shown,frame,state.selected,center)) {
            const auto at=screen(*p);auto* draw=ImGui::GetWindowDrawList();
            outline(center,.08*std::max(.15,d.storm_scale),IM_COL32(247,195,102,230));
            draw->AddCircle(at,8,IM_COL32(255,207,121,255),0,2);
            draw->AddLine({at.x-12,at.y},{at.x+12,at.y},IM_COL32(255,207,121,255));
            draw->AddLine({at.x,at.y-12},{at.x,at.y+12},IM_COL32(255,207,121,255));
            draw->AddText({at.x+13,at.y-8},IM_COL32(255,222,168,255),"Drag storm");
        } else ImGui::GetWindowDrawList()->AddText({top_left.x+10,top_left.y+48},
            IM_COL32(255,222,168,255),"Storm is on the far side. Right drag to rotate.");
        // Show the latitude corridor's boundaries, rather than suggesting that
        // a moved photographed feature affects only a destination circle.
        const auto kind=shown.project.bodies[state.selected].kind;
        const auto support=solar_storm_support(kind,d);
        const double low=support.lower_latitude,high=support.upper_latitude;
        for(double v:{low,high}) {
            std::optional<Vec2> previous;
            for(int i=0;i<=96;++i) {
                const auto p=studio_surface_position(shown,frame,state.selected,{i/96.0,v});
                if(previous&&p) ImGui::GetWindowDrawList()->AddLine(screen(*previous),screen(*p),IM_COL32(245,188,94,100));
                previous=p;
            }
        }
        const auto [x,y]=pixel_mouse();
        if(mouse_over_scene && ImGui::IsMouseClicked(ImGuiMouseButton_Left))
            begin_studio_storm_drag(state,shown,frame,x,y);
        if(state.storm_drag && mouse_over_scene && ImGui::IsMouseDragging(ImGuiMouseButton_Left,1))
            move_studio_storm_drag(state,shown,frame,x,y);
    } else if(state.storm_drag) finish_studio_storm_drag(state);
    if(frame_interactive && sculpting && !state.compare_baseline && mouse_over_scene) {
        const auto [x,y]=pixel_mouse();
        if(x>=0&&y>=0&&x<image_width&&y<image_height) {
            const auto at=std::size_t(y)*image_width+x;
            if(at<frame.body_index.size() && frame.body_index[at]==state.selected && frame.surface_uv[at].x>=0) {
                const auto color=state.sculpt_mode==SculptMode::Raise?IM_COL32(105,238,193,240):
                    state.sculpt_mode==SculptMode::Lower?IM_COL32(255,169,117,240):IM_COL32(153,193,255,240);
                for (const auto& segment : studio_brush_outline(shown, frame, state.selected, x, y, state.sculpt_radius, state.sculpt_layer))
                    ImGui::GetWindowDrawList()->AddLine(screen(segment.first), screen(segment.second), color, 1.6f);
                const auto mouse=ImGui::GetMousePos();
                ImGui::GetWindowDrawList()->AddCircleFilled(mouse,2.5f,color);
                char hint[64];std::snprintf(hint,sizeof(hint),"%s  %.0f%%",state.sculpt_mode==SculptMode::Raise?"Raise":
                    state.sculpt_mode==SculptMode::Lower?"Lower":"Smooth",state.sculpt_strength*100);
                ImGui::GetWindowDrawList()->AddText({mouse.x+12,mouse.y+12},color,hint);
            }
        }
    }
    if (frame_interactive && sculpting && !state.compare_baseline && mouse_over_scene &&
        ImGui::IsMouseDown(ImGuiMouseButton_Left)) {
        const ImVec2 mouse = ImGui::GetMousePos();
        const int x = std::clamp(static_cast<int>((mouse.x - top_left.x) / size.x * image_width),
                                 0, image_width - 1);
        int y = std::clamp(static_cast<int>((mouse.y - top_left.y) / size.y * image_height),
                           0, image_height - 1);
        if (flip_image_y) y = image_height - 1 - y;
        const BodyKind kind = state.session.project().bodies[state.selected].kind;
        std::vector<Vec2> dabs;
        if (ImGui::IsMouseClicked(ImGuiMouseButton_Left) &&
            state.sculpt_stroke.begin(frame, state.selected, x, y)) {
            state.history.finish();
            dabs.push_back(frame.surface_uv[static_cast<std::size_t>(y) * image_width + x]);
        } else {
            dabs = state.sculpt_stroke.move(frame, state.selected, x, y);
        }
        if (!dabs.empty()) {
            Project next = state.session.project();
            for (const Vec2 uv : dabs) {
                apply_sculpt_brush(next.bodies[state.selected].design, kind, state.sculpt_layer,
                                   state.sculpt_mode, uv.x, uv.y, state.sculpt_radius,
                                   state.sculpt_strength);
            }
            replace_project(state, std::move(next), "Sculpt");
        }
    }
    if (frame_interactive && !state.camera_transition && mouse_over_scene &&
        ImGui::IsMouseClicked(ImGuiMouseButton_Left) && !state.velocity_drag) {
        const ImVec2 mouse = ImGui::GetMousePos();
        const int x = std::clamp(static_cast<int>((mouse.x - top_left.x) / size.x * image_width),
                                 0, image_width - 1);
        int y = std::clamp(static_cast<int>((mouse.y - top_left.y) / size.y * image_height),
                           0, image_height - 1);
        if (flip_image_y) y = image_height - 1 - y;
        if (state.inspect_pixel) {
            select_studio_pixel(state, x, y);
        } else if (!state.pixel_tab_active) {
            int body = frame.body_index[static_cast<std::size_t>(y) * image_width + x];
            for (const auto& tag : name_tags) {
                if (mouse.x >= tag.min.x && mouse.x <= tag.max.x &&
                    mouse.y >= tag.min.y && mouse.y <= tag.max.y) {
                    body = tag.body_index;
                    break;
                }
            }
            if (body >= 0 && !state.design_view) select_studio_scene_body(state, body);
        }
    }
    if (frame_interactive && !state.camera_transition && state.inspect_pixel && ImGui::IsItemFocused() &&
        state.selected_pixel_x >= 0 && state.selected_pixel_y >= 0) {
        const int panel_width = image_width / frame.panel_count;
        const int panel = std::min(state.selected_pixel_x / panel_width, frame.panel_count - 1);
        int x = state.selected_pixel_x % panel_width;
        int y = state.selected_pixel_y;
        if (ImGui::IsKeyPressed(ImGuiKey_LeftArrow)) --x;
        if (ImGui::IsKeyPressed(ImGuiKey_RightArrow)) ++x;
        if (ImGui::IsKeyPressed(ImGuiKey_UpArrow)) y += flip_image_y ? 1 : -1;
        if (ImGui::IsKeyPressed(ImGuiKey_DownArrow)) y += flip_image_y ? -1 : 1;
        x = panel * panel_width + std::clamp(x, 0, panel_width - 1);
        y = std::clamp(y, 0, image_height - 1);
        if (x != state.selected_pixel_x || y != state.selected_pixel_y)
            select_studio_pixel(state, x, y);
    }
    ImGui::EndChild();
}

void draw_workspace_header(StudioState& state) {
    ImGui::AlignTextToFramePadding();ImGui::TextUnformatted(ImGui::GetIO().DisplaySize.x>=1160?"PLANET STUDIO  /  SOLAR SYSTEM":"PLANET STUDIO");
    ImGui::SameLine(0,28);
    const auto active=effective_studio_workspace(state);
    const auto tab=[&](const char* text,StudioWorkspace workspace) {
        if(active==workspace)ImGui::PushStyleColor(ImGuiCol_Button,{.18f,.18f,.18f,.65f});
        if(ImGui::Button(text,{82,0}))select_studio_workspace(state,workspace);
        if(active==workspace) {
            const auto a=ImGui::GetItemRectMin(),b=ImGui::GetItemRectMax();
            ImGui::GetWindowDrawList()->AddLine({a.x,b.y},{b.x,b.y},IM_COL32(88,183,208,220),1);
            ImGui::PopStyleColor();
        }
    };
    tab("Explore",StudioWorkspace::Explore);ImGui::SameLine();
    tab("Experiment",StudioWorkspace::Experiment);ImGui::SameLine();
    tab("Analyze",StudioWorkspace::Analyze);
    ImGui::SameLine();
    ImGui::SetCursorPosX(std::max(ImGui::GetCursorPosX(),ImGui::GetWindowWidth()-198.f));
    if(ImGui::Button("File",{72,0}))ImGui::OpenPopup("##file");
    ImGui::SameLine();if(ImGui::Button("Settings",{96,0}))state.settings_open=!state.settings_open;
    if(ImGui::BeginPopup("##file")) {
        ImGui::TextDisabled("%s","Current project");ImGui::SetNextItemWidth(360);
        ImGui::InputText("##project-path",state.path.data(),state.path.size());
        if(ImGui::MenuItem("Save","Ctrl+S"))save_project(state);
        ImGui::BeginDisabled(state.session.playing()||state.demos.active()==DemoPreset::Collision);
        if(ImGui::MenuItem("Load","Ctrl+O"))load_project(state);
        ImGui::EndDisabled();ImGui::Separator();
        const bool editable=state.session.mode()==SessionMode::Design&&!state.camera_transition&&!state.compare_baseline&&
            !(state.design_view&&state.compare_design)&&state.demos.active()!=DemoPreset::Collision;
        if(ImGui::MenuItem("Undo","Ctrl+Z",false,editable&&state.history.can_undo()))undo_studio_edit(state);
        if(ImGui::MenuItem("Redo","Ctrl+Shift+Z",false,editable&&state.history.can_redo()))redo_studio_edit(state);
        if(!state.recovery_error.empty()) {
            ImGui::Separator();ImGui::TextWrapped("%s",state.recovery_error.c_str());
            if(state.recovery_blocked && ImGui::Button("Discard unreadable draft"))discard_studio_draft(state);
        }
        ImGui::EndPopup();
    }
    ImGui::Separator();
}
void draw_transport(StudioState& state,float width,float height) {
    ImGui::BeginChild("##transport",{width,height},ImGuiChildFlags_None,ImGuiWindowFlags_NoScrollbar);
    ImGui::BeginDisabled(state.camera_transition.has_value());
    const bool demo=state.demos.active()==DemoPreset::Collision;
    const bool simulation=state.session.mode()==SessionMode::Simulate;
    const auto snapshot=state.demos.snapshot(state.session.snapshot());
    if(!demo&&!simulation) {
        if(ImGui::Button("Run simulation",{140,0}))ImGui::OpenPopup("##start-simulation");
        if(ImGui::BeginPopup("##start-simulation")) {
            if(ImGui::Selectable("Theoretical Simulation"))start_studio_simulation_mode(state,StudioSimulationMode::Theoretical);
            ImGui::BeginDisabled(!state.session.project().solar_system);
            if(ImGui::Selectable("2026 Real Trajectory"))start_studio_simulation_mode(state,StudioSimulationMode::Real2026);
            ImGui::EndDisabled();ImGui::EndPopup();
        }
        ImGui::SameLine();ImGui::TextDisabled("%s","Select a body, or open Experiment to start a task.");
    }else {
        const bool playing=demo?state.demos.playing():state.collision_replay?state.collision_replay->playing:state.session.playing();
        if(playback_button(playing,state.compare_modes)) {
            if(demo)state.demos.set_playing(!playing);
            else if(state.collision_replay) {
                if(snapshot.time>=state.collision_replay->end_time)replay_studio_collision(state,state.collision_replay->event);
                else state.collision_replay->playing=!playing;
            } else state.session.set_playing(!playing);
        }
        ImGui::SameLine();
        if(ImGui::Button("Step")) {
            if(demo)state.demos.step(.025);
            else{cancel_studio_collision_replay(state);state.session.step(.025);}
            ++state.scene_generation;
        }
        ImGui::SameLine();if(ImGui::Button("Reset")) {
            if(demo)state.demos.reset();else{cancel_studio_collision_replay(state);state.session.reset_simulation();}
            ++state.scene_generation;
        }
        ImGui::SameLine();float speed=float(state.session.speed());ImGui::SetNextItemWidth(130);
        ImGui::BeginDisabled(state.collision_replay.has_value());
        if(ImGui::SliderFloat("Speed",&speed,.1f,20.f,"%.1fx"))state.session.set_speed(speed);
        ImGui::EndDisabled();ImGui::SameLine();
        if(state.session.project().duration_days>0)ImGui::Text("%s TDB",simulation_calendar_date(state.session.project(),snapshot.time).c_str());
        else ImGui::Text("%s %.2f","Time",snapshot.time);
        ImGui::SameLine();
        if(ImGui::Button(demo?"Exit demo":"Design")) {
            if(demo)exit_studio_preset(state);else return_studio_design(state);
        }
    }
    const double maximum=studio_timeline_limit(state),zero=0;
    double time=snapshot.time;
    ImGui::BeginDisabled(!simulation||demo);
    ImGui::SetNextItemWidth(-1);
    if(ImGui::SliderScalar("##timeline",ImGuiDataType_Double,&time,&zero,&maximum,"%.2f",ImGuiSliderFlags_AlwaysClamp))seek_studio_time(state,time);
    const auto a=ImGui::GetItemRectMin(),b=ImGui::GetItemRectMax();
    ImGui::EndDisabled();
    const float x0=a.x+8,x1=b.x-8,y=b.y+4;
    std::optional<CollisionEvent> requested_replay;
    std::optional<double> requested_time;
    const auto event_marker=[&](double event_time,const char* label,ImU32 color,int id,const CollisionEvent* collision) {
        if(event_time<0||event_time>maximum||maximum<=0)return;
        const float x=x0+float(event_time/maximum)*(x1-x0);
        auto* draw=ImGui::GetWindowDrawList();draw->AddCircleFilled({x,y},4,color);
        ImGui::SetCursorScreenPos({x-6,y-5});ImGui::PushID(id);ImGui::InvisibleButton("##event",{12,12});
        if(ImGui::IsItemHovered())ImGui::SetTooltip("%s / t=%.3f",label,event_time);
        if(ImGui::IsItemClicked()&&!state.camera_transition&&simulation&&!demo) {
            if(collision)requested_replay=*collision;else requested_time=event_time;
        }
        ImGui::PopID();
    };
    if(state.session.project().experiment) {
        int index=0;for(const auto& burn:state.session.project().experiment->impulses)
            event_marker(burn.time,"Velocity intervention",IM_COL32(99,210,200,255),index++,nullptr);
    }
    int index=2000;for(const auto& collision:state.session.observed_events())
        event_marker(collision.time,"Collision / replay",IM_COL32(239,167,88,255),index++,&collision);
    if(requested_replay)replay_studio_collision(state,*requested_replay);
    else if(requested_time)seek_studio_time(state,*requested_time);
    ImGui::SetCursorScreenPos({a.x,b.y+15});
    if(!state.notice.empty()) {
        ImGui::TextDisabled("%s",state.notice.c_str());
        ImGui::SetItemTooltip("%s",state.notice.c_str());
    }
    else ImGui::TextDisabled("%s","Drag to orbit  /  Scroll to zoom  /  Pause to change velocity");
    ImGui::EndDisabled();ImGui::EndChild();
}

} // namespace

StudioPixelRegion studio_pixel_region(const RenderFrame& frame, int pixel_x, int pixel_y,
                                      int cells) {
    if (frame.panel_count < 1 || frame.panel_count > 2 || frame.image.width <= 0 ||
        frame.image.height <= 0 || pixel_x < 0 || pixel_x >= frame.image.width ||
        pixel_y < 0 || pixel_y >= frame.image.height || cells <= 0) return {};
    const int width = frame.image.width / frame.panel_count;
    const int size = std::min({cells, width, frame.image.height});
    if (size <= 0) return {};
    return {std::clamp(pixel_x % width - size / 2, 0, width - size),
            std::clamp(pixel_y - size / 2, 0, frame.image.height - size), size};
}

StudioState::StudioState(Project project, const std::string& project_path)
    : session(std::move(project)), history(session.project()),
      document_path(std::filesystem::u8path(project_path)) {
    std::snprintf(path.data(), path.size(), "%s", project_path.c_str());
    if (session.project().solar_system) render.camera.zoom = 0.55;
    if(session.project().units==SimulationUnits::Astronomical && session.project().duration_days<=0)render.true_scale=render.eclipses=render.celestial_sky=render.tone_mapping=true;
    select_body(*this, session.project().bodies.size() > 1 ? 1 : 0);
    configure_studio_mission_view(*this);
}

void begin_studio_design_focus(StudioState& state, int body_index) {
    if (!state.session.project().solar_system || state.session.mode() != SessionMode::Design ||
        state.demos.active() == DemoPreset::Collision) return;
    if (body_index < 0 || body_index >= static_cast<int>(state.session.project().bodies.size())) return;
    if(state.session.project().bodies[body_index].kind==BodyKind::Custom) {
        select_body(state,body_index);state.design_view=false;focus_studio_selected(state);return;
    }
    const bool transferring = state.design_view && state.selected != body_index;
    const WorldVector departing = state.session.project().bodies[state.selected].position;
    const RenderCamera from = world_camera(state);
    if (state.demos.active() != DemoPreset::None) {
        exit_studio_preset(state);
        state.design_view = false;
        state.render.camera = from;
    }
    select_body(state, body_index);
    state.design_view = false;
    state.compare_baseline = false;
    const Project& project = state.session.project();
    const BodySpec& body = project.bodies[body_index];
    RenderCamera detail;
    detail.yaw = from.yaw;
    detail.pitch = from.pitch;
    detail.zoom = design_zoom;
    RenderCamera to = detail;
    to.target = body.position;
    to.zoom *= detail_extent(state, body) / project.view_extent;
    start_camera_transition(state, from, to, StudioCameraDestination::Design,
                            detail, false, body.position);
    if (transferring) {
        RenderCamera via = overview_camera(state);
        via.yaw = from.yaw;
        via.pitch = from.pitch;
        state.camera_transition->via = via;
        state.camera_transition->departure_anchor = departing;
        state.camera_transition->duration = 1.5;
    }
}

void select_studio_body(StudioState& state, int body_index) {
    if(body_index<0||body_index>=int(state.session.project().bodies.size()))return;
    cancel_studio_collision_replay(state);
    if (state.session.mode() == SessionMode::Design && state.session.project().solar_system &&
        state.session.project().bodies[body_index].kind!=BodyKind::Custom &&
        state.demos.active() != DemoPreset::Collision) {
        // Reselecting the open closeup must not restart its camera flight or
        // discard the current pixel analysis. Explicit Reset view still works.
        if (state.design_view && state.selected == body_index && !state.camera_transition) return;
        begin_studio_design_focus(state, body_index);
    } else {
        if (state.demos.active() != DemoPreset::None) exit_studio_preset(state);
        const bool already_following = state.session.mode() == SessionMode::Simulate &&
            body_index >= 0 && body_index < static_cast<int>(state.session.project().bodies.size()) &&
            state.simulation_follow_id == state.session.project().bodies[body_index].id;
        select_body(state, body_index);
        if (state.session.mode() == SessionMode::Simulate && !already_following) {
            focus_studio_selected(state);
        }
    }
}

void select_studio_scene_body(StudioState& state, int body_index) {
    if (state.demos.active() == DemoPreset::Collision) {
        select_body(state, body_index);
    } else {
        select_studio_body(state, body_index);
    }
}

void return_studio_overview(StudioState& state) {
    if(!state.session.project().mission_id.empty()) {leave_studio_mission(state);return;}
    state.compare_design=false;
    cancel_studio_collision_replay(state);
    if (state.session.mode() == SessionMode::Simulate) {
        reset_studio_view(state);
        return;
    }
    RenderCamera from = world_camera(state);
    std::optional<WorldVector> anchor = state.session.project().solar_system
        ? std::optional<WorldVector>(state.session.project().bodies[state.selected].position)
        : std::nullopt;
    const DemoPreset preset = state.demos.active();
    if (preset != DemoPreset::None) {
        exit_studio_preset(state);
        if (preset == DemoPreset::Collision) {
            from = world_camera(state);
            anchor = state.session.project().bodies[state.selected].position;
        }
    }
    state.design_view = false;
    state.compare_baseline = false;
    start_camera_transition(state, from, overview_camera(state),
                            StudioCameraDestination::Overview, {}, false, anchor);
}

void select_studio_overview(StudioState& state, StudioOverview overview) {
    if (!state.session.project().solar_system || state.demos.active() != DemoPreset::None || state.camera_transition) return;
    if (!state.session.project().mission_id.empty()) {
        if (!leave_studio_mission(state)) return;
        select_studio_overview(state, overview);
        return;
    }
    const bool already_open = state.overview == overview && !state.design_view &&
        !state.collision_replay && state.simulation_follow_id.empty();
    if (already_open) return;
    const auto from = world_camera(state);
    state.overview = overview;
    ++state.scene_generation;
    return_studio_overview(state);
    state.camera_transition->to.yaw = from.yaw;
    state.camera_transition->to.pitch = from.pitch;
}

void set_studio_size_protection(StudioState& state, bool enabled) {
    if (!state.session.project().solar_system || state.demos.active() != DemoPreset::None ||
        state.camera_transition || state.protect_display_sizes == enabled) return;
    const double previous_scale = display_scale(state);
    state.protect_display_sizes = enabled;
    if (!state.simulation_follow_id.empty()) state.render.camera.zoom *= display_scale(state) / previous_scale;
    state.selected_pixel_x = state.selected_pixel_y = -1;
    ++state.scene_generation;
}

void begin_studio_simulation(StudioState& state) {
    if (state.session.mode() != SessionMode::Design) return;
    state.compare_design=false;
    state.simulation_follow_id.clear();
    const DemoPreset preset = state.demos.active();
    const int focused = state.selected;
    RenderCamera from = world_camera(state);
    std::optional<WorldVector> anchor = state.session.project().solar_system
        ? std::optional<WorldVector>(state.session.project().bodies[state.selected].position)
        : std::nullopt;
    if (preset != DemoPreset::None) {
        exit_studio_preset(state);
        if (preset != DemoPreset::Collision) select_body(state, focused);
        else {
            from = world_camera(state);
            anchor = state.session.project().bodies[state.selected].position;
        }
    }
    state.session.begin_simulation();
    state.session.set_playing(false);
    state.design_view = false;
    state.compare_baseline = false;
    state.timeline_horizon = 80.0;
    if(state.local_extent>0) {
        state.follow_selected=true;state.render.camera=from;state.session.set_playing(true);return;
    }
    start_camera_transition(state, from, overview_camera(state),
                            StudioCameraDestination::Simulation, {}, true, anchor);
}

void start_studio_simulation_mode(StudioState& state, StudioSimulationMode mode) {
    if (state.camera_transition) return;
    const bool real = mode == StudioSimulationMode::Real2026;
    if (real && !state.session.project().solar_system) return;
    const bool was_real = state.session.project().duration_days > 0;
    if (state.session.mode() == SessionMode::Simulate && real == was_real) return;
    if (state.demos.active() != DemoPreset::None) exit_studio_preset(state);
    cancel_studio_collision_replay(state);
    if (state.session.mode() == SessionMode::Simulate) state.session.return_to_design();
    state.compare_baseline = state.compare_design = state.compare_modes = state.inspect_pixel = false;
    state.design_view = false;
    // Starting the current mode must preserve loaded and edited initial conditions.
    if (real != was_real) {
        const auto current = state.session.project();
        if (!was_real) state.theoretical_project = current;
        auto next = real ? make_observed_year_project()
                         : state.theoretical_project.value_or(make_solar_system_project());
        // Appearance edits remain available in both modes; physics has separate inputs.
        for (auto& body : next.bodies) {
            const auto found = std::find_if(current.bodies.begin(), current.bodies.end(),
                [&](const auto& source) { return source.id == body.id; });
            if (found != current.bodies.end()) body.design = found->design;
        }
        if (!apply_studio_edit(state, std::move(next), "Change simulation mode") &&
            (state.session.project().duration_days > 0) != real) return;
        // The target mode has its own size and optics defaults, even when both
        // source and destination express their positions in astronomical units.
        const auto& project = state.session.project();
        const bool physical = project.units == SimulationUnits::Astronomical && project.duration_days <= 0;
        state.local_extent = 0;
        state.follow_selected = false;
        state.simulation_follow_id.clear();
        state.overview = StudioOverview::FullSystem;
        state.velocity_tool = false;
        state.pending_delta = {};
        state.velocity_drag.reset();
        state.prediction.reset();
        state.prediction_key.clear();
        state.prediction_running_key.clear();
        state.orbit_context.clear();
        state.storm_drag.reset();
        state.pixel_tab_active = false;
        state.render.true_scale = state.render.eclipses = state.render.celestial_sky =
            state.render.tone_mapping = physical;
        state.render.photographic = false;
        state.render.exposure_ev = 0;
        state.render.bloom = 0;
        state.render.temporal_view = false;
        state.render.camera = overview_camera(state);
    }
    ++state.scene_generation;
    begin_studio_simulation(state);
}

void return_studio_design(StudioState& state) {
    if (state.session.mode() != SessionMode::Simulate) return;
    cancel_studio_collision_replay(state);
    const RenderCamera from = world_camera(state);
    state.simulation_follow_id.clear();
    state.session.set_playing(false);
    const std::optional<WorldVector> anchor = state.session.project().solar_system
        ? std::optional<WorldVector>(state.session.project().bodies[state.selected].position)
        : std::nullopt;
    state.design_view = false;
    state.timeline_horizon = 80.0;
    start_camera_transition(state, from, overview_camera(state, true),
                            StudioCameraDestination::DesignOverview, {}, false, anchor);
}

void focus_studio_selected(StudioState& state) {
    cancel_studio_collision_replay(state);
    const Project& project = state.session.project();
    const BodySpec& selected = project.bodies[state.selected];
    const SceneSnapshot snapshot = state.demos.snapshot(state.session.snapshot());
    const auto found = std::find_if(snapshot.bodies.begin(), snapshot.bodies.end(),
                                    [&](const BodyState& body) { return body.id == selected.id; });
    if (state.session.mode() == SessionMode::Simulate && found == snapshot.bodies.end()) {
        state.notice = "Select a planet that is active in this snapshot.";
        return;
    }
    const WorldVector position = found == snapshot.bodies.end() ? selected.position : found->position;
    const double radius = found == snapshot.bodies.end() ? selected.radius : found->radius;
    const double visible_radius = visible_body_radius(project,selected,radius,state.render.true_scale);
    if(project.units==SimulationUnits::Astronomical && project.duration_days<=0) {
        state.simulation_follow_id.clear();
        state.local_extent=visible_radius*2;state.follow_selected=state.session.mode()==SessionMode::Simulate;
        state.render.camera.target=position;state.render.camera.zoom=1;state.render.camera.yaw=-1.5707963267948966;state.render.camera.roll=-1.5707963267948966;return;
    }
    const RenderCamera from = world_camera(state);
    RenderCamera to = from;
    to.target = position;
    const bool following = state.session.mode() == SessionMode::Simulate &&
                           state.demos.active() == DemoPreset::None;
    to.zoom = following
        ? design_zoom * (project.solar_system ? detail_extent(state, selected)
                                             : visible_radius * project.display_scale) / project.view_extent
        : std::clamp(visible_radius * project.display_scale /
                         (project.view_extent * 0.55), 0.08, 1.0);
    if (following) state.simulation_follow_id = selected.id;
    const bool resume = state.session.mode() == SessionMode::Simulate && state.session.playing();
    if (resume) state.session.set_playing(false);
    start_camera_transition(state, from, to, StudioCameraDestination::Camera, {}, resume, position);
}

void reset_studio_view(StudioState& state) {
    cancel_studio_collision_replay(state);
    const RenderCamera from = world_camera(state);
    state.simulation_follow_id.clear();
    RenderCamera to = overview_camera(state);
    if (state.demos.active() == DemoPreset::Collision) {
        to.target = {4.6, 0.0};
        to.zoom = 0.45;
    } else if (state.demos.active() == DemoPreset::EarthTerrain) {
        to.yaw = -0.5;
        to.pitch = 0.23;
        to.zoom = 0.62;
    } else if (state.demos.active() == DemoPreset::SaturnRing) {
        to.pitch = 0.36;
        to.zoom = 0.72;
    } else if (state.design_view && state.session.project().solar_system) {
        to.zoom = design_zoom;
    }
    const bool resume = state.session.mode() == SessionMode::Simulate && state.session.playing();
    if (resume) state.session.set_playing(false);
    start_camera_transition(state, from, to, StudioCameraDestination::Camera, {}, resume);
}

void activate_studio_preset(StudioState& state, DemoPreset preset) {
    if (preset == DemoPreset::None) { exit_studio_preset(state); return; }
    if (state.session.mode() != SessionMode::Design) {
        throw std::logic_error("Return to Design before starting a demo");
    }
    state.demos.activate(preset, state.session.project());
    state.inspector_open = true;
    state.camera_transition.reset();
    if (!state.saved_view) {
        state.saved_view = StudioState::SavedView{state.selected, state.render.camera,
            state.design_view, state.compare_baseline, state.compare_modes,
            state.inspect_pixel, state.selected_pixel_x, state.selected_pixel_y};
    }
    state.sculpt_stroke.end();
    state.compare_baseline = false;
    state.compare_design = false;
    state.compare_modes = state.compare_modes && preset != DemoPreset::Collision;
    state.inspect_pixel = state.compare_modes;
    state.selected_pixel_x = state.selected_pixel_y = -1;
    if (state.compare_modes) {
        state.selected_pixel_x = std::max(1, state.render.width / 2) / 2;
        state.selected_pixel_y = state.render.height / 2;
        state.select_pixel_tab = true;
    }
    select_body(state, preset == DemoPreset::SaturnRing ? 6 : 3);
    state.render.camera = {};
    if (preset == DemoPreset::Collision) {
        state.design_view = false;
        state.render.camera.target = {4.6, 0.0};
        state.render.camera.zoom = 0.45;
    } else {
        state.design_view = true;
        state.render.camera.zoom = preset == DemoPreset::EarthTerrain ? 0.62 : 0.72;
        state.render.camera.yaw = preset == DemoPreset::EarthTerrain ? -0.5 : 0.0;
        state.render.camera.pitch = preset == DemoPreset::EarthTerrain ? 0.23 : 0.36;
    }
}

void exit_studio_preset(StudioState& state) {
    state.camera_transition.reset();
    state.demos.clear();
    if (!state.saved_view) return;
    const StudioState::SavedView saved = *state.saved_view;
    state.saved_view.reset();
    select_body(state, saved.selected);
    state.render.camera = saved.camera;
    state.design_view = saved.design_view;
    state.compare_baseline = saved.compare_baseline;
    state.compare_modes = saved.compare_modes;
    state.inspect_pixel = saved.inspect_pixel;
    state.selected_pixel_x = saved.pixel_x;
    state.selected_pixel_y = saved.pixel_y;
}

void advance_studio(StudioState& state, double real_seconds) {
    update_studio_experiment_assessment(state);
    update_studio_prediction(state);
    if (state.camera_transition) {
        StudioCameraTransition& flight = *state.camera_transition;
        if (std::isfinite(real_seconds) && real_seconds > 0.0) {
            flight.elapsed = std::min(flight.duration, flight.elapsed + std::min(real_seconds, 0.75));
        }
        const double fraction = flight.elapsed / flight.duration;
        state.render.camera = camera_between(flight, fraction);
        if (fraction >= 1.0) {
            if (flight.destination == StudioCameraDestination::Design) {
                state.design_view = true;
                state.render.camera = flight.detail_camera;
            } else if (flight.destination == StudioCameraDestination::DesignOverview) {
                state.session.return_to_design();
            } else if (flight.destination == StudioCameraDestination::Simulation &&
                       flight.resume_playback) {
                state.session.set_playing(true);
            } else if (flight.destination == StudioCameraDestination::Camera &&
                       flight.resume_playback && state.session.mode() == SessionMode::Simulate) {
                state.session.set_playing(true);
            }
            state.camera_transition.reset();
            update_simulation_follow(state);
        }
        return;
    }
    if (state.compare_modes) {
        update_simulation_follow(state);
        return;
    }
    if(advance_studio_collision_replay(state,real_seconds)) return;
    if (state.demos.active() == DemoPreset::Collision) {
        state.demos.advance(real_seconds, state.session.speed());
    } else {
        state.session.advance(real_seconds);
        if (state.session.mode() == SessionMode::Simulate) {
            state.timeline_horizon = std::max(state.timeline_horizon,
                                               std::ceil(state.session.snapshot().time));
        }
    }
    update_simulation_follow(state);
}

double studio_timeline_limit(const StudioState& state) {
    return std::min(simulation_time_limit(state.session.project()), std::max({80.0, state.timeline_horizon,
                                        std::ceil(state.session.snapshot().time), state.session.project().duration_days}));
}

void seek_studio_time(StudioState& state, double time) {
    if (state.session.mode() != SessionMode::Simulate ||
        !std::isfinite(time) || time > simulation_time_limit(state.session.project())) return;
    const double target = std::max(0.0, time);
    cancel_studio_collision_replay(state);
    state.session.seek(target);
    update_simulation_follow(state);
    ++state.scene_generation;
    state.timeline_horizon = std::max(state.timeline_horizon, std::ceil(target));
}

StudioRenderInput make_studio_render_input(const StudioState& state) {
    StudioRenderInput result{state.demos.project(state.session.project()),
                             state.demos.snapshot(state.session.snapshot()), state.render};
    result.config.preview_light=state.render.preview_light && state.design_view &&
        state.session.mode()==SessionMode::Design && !state.camera_transition && state.demos.active()==DemoPreset::None;
    if (state.demos.active() == DemoPreset::None) result.project.display_scale = display_scale(state);
    if (!state.camera_transition && !state.design_view && !state.collision_replay &&
        state.simulation_follow_id.empty() && inner_overview(state))
        result.config.camera.target = overview_camera(state).target;
    if (!state.camera_transition && !state.simulation_follow_id.empty() &&
        state.session.mode() == SessionMode::Simulate) {
        if (const auto* body = simulation_follow_body(state, result.snapshot)) {
            result.config.camera.target = body->position;
        } else {
            result.config.camera = overview_camera(state);
        }
    }
    if(state.local_extent>0 && !state.design_view)result.project.view_extent=state.local_extent;
    if(result.project.units==SimulationUnits::Astronomical)result.config.near_clip=std::max(1e-12,result.project.view_extent*result.config.camera.zoom*.0001);
    if(state.compare_modes||state.inspect_pixel||state.pixel_tab_active) {
        result.config.temporal_view=false;result.config.bloom=0;
    }
    if (state.show_reference_orbit && state.session.mode() == SessionMode::Simulate &&
        (state.session.project().solar_system || state.session.project().experiment)) {
        const std::string& id = state.session.project().bodies[state.selected].id;
        const auto reference = state.session.reference_snapshot();
        if (reference) {
            for (const BodyTrail& trail : reference->trails) {
                if (trail.id == id) result.snapshot.reference_trails.push_back(trail);
            }
        }
        result.snapshot.trails.erase(
            std::remove_if(result.snapshot.trails.begin(), result.snapshot.trails.end(),
                           [&](const BodyTrail& trail) { return trail.id != id; }),
            result.snapshot.trails.end());
    }
    if (state.design_view && result.project.solar_system &&
        state.session.mode() == SessionMode::Design) {
        const BodySpec& selected = result.project.bodies[state.selected];
        if (state.compare_baseline) {
            result.project.bodies[state.selected].design = baseline_design(selected.kind);
        }
        result.snapshot.bodies = {{selected.id, {0, 0}, {}, selected.mass, selected.radius}};
        result.snapshot.trails.clear();
        result.snapshot.events.clear();
        const double framing = selected.kind == BodyKind::Saturn ? 2.0 :
                               selected.kind == BodyKind::Uranus ? 1.4 : 0.95;
        result.project.view_extent = visible_body_radius(result.project,selected,selected.radius,result.config.true_scale)*framing;
        result.config.camera.target = {};
        if(state.compare_design && !state.compare_baseline && !state.compare_modes && state.design_reference &&
           state.design_reference_id==selected.id) {
            result.reference_project=result.project;
            result.reference_project->bodies[state.selected].design=*state.design_reference;
        }
    }
    if(result.project.units==SimulationUnits::Astronomical)result.config.near_clip=std::max(1e-12,result.project.view_extent*result.config.camera.zoom*.0001);
    if (state.compare_modes || result.reference_project) {
        result.config.width = std::max(1, result.config.width / 2);
        result.config.camera.zoom *= 2.0;
    }
    const int panels = state.compare_modes || result.reference_project ? 2 : 1;
    if (state.inspect_pixel && state.selected_pixel_x >= 0 && state.selected_pixel_y >= 0 &&
        result.config.width > 0 && state.selected_pixel_x / result.config.width < panels &&
        state.selected_pixel_y < result.config.height) {
        result.config.trace_x = state.selected_pixel_x;
        result.config.trace_y = state.selected_pixel_y;
    }
    if (state.camera_transition && !state.compare_modes && !state.inspect_pixel &&
        !state.pixel_tab_active) result.config.sampling = SamplingMode::Single;
    return result;
}

RenderFrame render_studio_frame(const StudioState& state, const StudioRenderInput& input) {
    if(input.reference_project) return render_comparison_scene(*input.reference_project,input.snapshot,input.config,
        input.config.sampling,input.config.sampling,false,&input.project);
    if (state.compare_modes) {
        return render_comparison_scene(input.project, input.snapshot, input.config,
                                       state.compare_left, state.compare_right);
    }
    return render_scene(input.project, input.snapshot, input.config);
}

void draw_studio(StudioState& state, ImTextureID texture, const StudioRenderInput& input,
                 const RenderFrame& frame,
                 bool flip_image_y) {
    const ImGuiIO& io = ImGui::GetIO();
    update_studio_document(state, 0.0);
    ImGui::SetNextWindowPos(ImVec2(0, 0));
    ImGui::SetNextWindowSize(io.DisplaySize);
    ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding,{0,0});
    ImGui::Begin("Planet Studio", nullptr, ImGuiWindowFlags_NoTitleBar | ImGuiWindowFlags_NoResize |
        ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoCollapse | ImGuiWindowFlags_NoBackground |
        ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoScrollWithMouse);
    ImGui::PopStyleVar();
    const auto layout=studio_layout(io.DisplaySize.x,io.DisplaySize.y,state.navigation_open,studio_inspector_visible(state));
    ImGui::SetCursorScreenPos({0,0});draw_scene(state,texture,input,frame,flip_image_y,io.DisplaySize.x);
    ImGui::SetCursorScreenPos({20,80});draw_sidebar(state,layout.navigation_width);
    if(layout.inspector_width>0) {
        ImGui::SetCursorScreenPos({io.DisplaySize.x-layout.inspector_width-20,80});
        draw_inspector(state,frame,layout.inspector_width);
    } else {state.design_tab_active=false;state.pixel_tab_active=false;}
    const float transport_x=std::max(20.f,layout.navigation_width+40);
    ImGui::SetCursorScreenPos({transport_x,io.DisplaySize.y-layout.timeline_height-20});
    ImGui::PushItemWidth(std::max(80.f,io.DisplaySize.x-transport_x-20));
    draw_transport(state,io.DisplaySize.x-transport_x-20,layout.timeline_height);
    ImGui::PopItemWidth();
    ImGui::SetCursorScreenPos({0,0});
    ImGui::PushStyleColor(ImGuiCol_ChildBg,{.02f,.02f,.02f,.35f});
    ImGui::BeginChild("##header",{io.DisplaySize.x,64},ImGuiChildFlags_None,ImGuiWindowFlags_NoScrollbar);
    ImGui::PopStyleColor();draw_workspace_header(state);ImGui::EndChild();
    draw_scene_settings(state);
    if (!io.WantTextInput && !ImGui::IsPopupOpen(nullptr, ImGuiPopupFlags_AnyPopupId) &&
        (io.KeyCtrl || io.KeySuper)) {
        if(ImGui::IsKeyPressed(ImGuiKey_S,false))save_project(state);
        else if(ImGui::IsKeyPressed(ImGuiKey_O,false)&&!state.session.playing()&&state.demos.active()!=DemoPreset::Collision)load_project(state);
        else if (ImGui::IsKeyPressed(ImGuiKey_Z, false)) {
            if (io.KeyShift) redo_studio_edit(state); else undo_studio_edit(state);
        } else if (ImGui::IsKeyPressed(ImGuiKey_Y, false)) redo_studio_edit(state);
    }
    if (!ImGui::IsAnyItemActive() && !ImGui::IsMouseDown(ImGuiMouseButton_Left)) state.history.finish();
    update_studio_document(state, 0.0);
    if (state.recovery_offer && !ImGui::IsPopupOpen("Recover unsaved design")) {
        ImGui::OpenPopup("Recover unsaved design");
    }
    if (ImGui::BeginPopupModal("Recover unsaved design", nullptr, ImGuiWindowFlags_AlwaysAutoResize)) {
        ImGui::TextUnformatted("An unsaved design is available from your last session.");
        if (state.recovery_offer && state.recovery_offer->source_changed) {
            ImGui::TextUnformatted("The saved project has changed since this draft was created.");
            ImGui::TextUnformatted("Restoring loads the draft for review; Save updates the project.");
        }
        if (ImGui::Button("Restore draft") && restore_studio_draft(state)) ImGui::CloseCurrentPopup();
        ImGui::SameLine();
        if (ImGui::Button("Discard draft")) { discard_studio_draft(state); ImGui::CloseCurrentPopup(); }
        ImGui::EndPopup();
    }
    if (state.pending_load && !ImGui::IsPopupOpen("Unsaved changes")) ImGui::OpenPopup("Unsaved changes");
    if (ImGui::BeginPopupModal("Unsaved changes", nullptr, ImGuiWindowFlags_AlwaysAutoResize)) {
        ImGui::TextUnformatted("Loading will replace the edits in this view.");
        ImGui::TextUnformatted("Cancel to save your design first.");
        if (ImGui::Button("Load and discard edits")) {
            const auto target = *state.pending_load;
            state.pending_load.reset();
            load_studio_document(state, target, true);
            ImGui::CloseCurrentPopup();
        }
        ImGui::SameLine();
        if (ImGui::Button("Cancel")) { state.pending_load.reset(); ImGui::CloseCurrentPopup(); }
        ImGui::EndPopup();
    }
    ImGui::End();
}

} // namespace planet_sandbox
