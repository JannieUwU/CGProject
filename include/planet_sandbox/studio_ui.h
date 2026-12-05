#pragma once

#include "planet_sandbox/renderer.h"
#include "planet_sandbox/demo_presets.h"
#include "planet_sandbox/sculpt.h"
#include "planet_sandbox/session.h"
#include "planet_sandbox/project_history.h"
#include "planet_sandbox/project_recovery.h"
#include "planet_sandbox/experiment_missions.h"
#include "planet_sandbox/reference_validation.h"
#include "planet_sandbox/studio_workspace.h"

#include <imgui.h>

#include <array>
#include <optional>
#include <string>
#include <vector>
#include <future>
#include <utility>

namespace planet_sandbox {

enum class StudioCameraDestination { Design, Overview, Simulation, DesignOverview, Camera };
enum class StudioSimulationMode { Theoretical, Real2026 };

enum class StudioWorkflowStage { Overview, Design, Simulation, Collision, Transition };
enum class StudioCanvasTool { Sculpt, MoveStorm };
enum class StudioOverview { FullSystem, InnerSystem };

struct StudioWorkflow {
    StudioWorkflowStage stage = StudioWorkflowStage::Overview;
    std::string title;
    std::string hint;
};

struct StudioBodyMarker {
    int body_index = -1;
    int min_x = 0, min_y = 0, max_x = 0, max_y = 0;
};

struct StudioCameraTransition {
    RenderCamera from;
    RenderCamera to;
    RenderCamera detail_camera;
    std::optional<WorldVector> screen_anchor;
    std::optional<RenderCamera> via;
    std::optional<WorldVector> departure_anchor;
    double elapsed = 0.0;
    double duration = 0.9;
    StudioCameraDestination destination = StudioCameraDestination::Camera;
    bool resume_playback = false;
};

struct StudioRenderMeasurement {
    static constexpr int warmup_runs = 3;
    static constexpr int sample_runs = 11;
    static constexpr double settle_seconds = 0.25;
    bool waiting = false;
    bool running = false;
    bool started = false; // Includes a timed run paused by pointer interaction.
    bool ready = false;
    int completed_runs = 0;
    double stable_since = 0.0;
    std::string input_key;
    std::array<std::vector<double>, 2> samples;
    std::array<double, 2> median_ms{};
};

struct StudioRenderInput {
    Project project;
    SceneSnapshot snapshot;
    RenderConfig config;
    std::optional<Project> reference_project;
};

struct StudioFrameCache {
    std::optional<RenderFrame> frame;
    std::string input_key;
    int trace_x = -1;
    int trace_y = -1;
    // Also used by frontends to upload only newly rendered images.
    std::uint64_t render_count = 0;
    std::optional<StudioRenderInput> displayed_input;
    std::string context_key;
    // Image identity of the published full-quality sampling comparison.
    std::string comparison_key;
    bool asynchronous = false;
    bool preview = false;
    double request_to_display_ms = 0;
};

// Disclosure state follows the visible hierarchy: closing a parent also
// clears every descendant, including sample rows that are not currently drawn.
struct StudioPixelDisclosure {
    bool details = false;
    bool history = false;
    bool background = false;
    bool shading = false;
    bool resolve = false;
    std::vector<bool> samples;

    void close_shading() { shading = false; samples.clear(); }
    void close_history() {
        history = background = resolve = false;
        close_shading();
    }
    void close_details() { details = false; close_history(); }
};

struct StudioDifferencePixel {
    int x, y; // Panel-local source coordinates.
    double score;
};

struct StudioDifferences {
    std::string key;
    std::optional<std::vector<StudioDifferencePixel>> candidates;
    int index = -1;
    bool pending = false;
    bool showing_empty_result = false;

    bool is_open() const { return pending || index >= 0 || showing_empty_result; }
    void dismiss() {
        pending = false;
        index = -1;
        showing_empty_result = false;
    }
};

struct StudioState {
    StudioState(Project project, const std::string& project_path);

    SandboxSession session;
    ProjectHistory history;
    std::unique_ptr<RecoveryWriter> recovery_writer;
    std::filesystem::path document_path;
    std::optional<RecoveryDraft> recovery_offer;
    std::optional<std::filesystem::path> pending_load;
    std::string recovery_error;
    bool recovery_blocked = false;
    bool source_unavailable = false;
    std::string checkpoint_document;
    std::string protected_document;
    std::uint64_t document_revision = 0;
    double document_clock = 0.0, last_document_edit = 0.0, last_checkpoint = 0.0;
    DemoPresets demos;
    RenderConfig render;
    std::array<char, 512> path{};
    std::array<char, 96> name{};
    std::string notice;
    StudioWorkspace workspace=StudioWorkspace::Explore;
    bool navigation_open=true, inspector_open=false;
    bool settings_open=false;
    // Fixed playback resolution preference; never changes analysis settings.
    int playback_detail=1; // 0: Full, 1: Balanced (80%), 2: Smooth (2/3).
    bool show_featured=true;
    bool show_orbit_guides=true;
    std::array<char,96> body_filter{};
    int inspector_tab_request=-1;
    std::optional<MissionAssessment> mission_assessment;
    std::future<MissionAssessment> mission_assessment_job;
    std::string mission_assessment_document, mission_assessment_running;
    std::optional<ReferenceValidation> reference_validation;
    std::future<ReferenceValidation> reference_validation_job;
    std::string reference_validation_document;
    IntegratorSettings integrator_draft;
    bool integrator_draft_open=false;
    int selected = 0;
    bool design_view = false;
    // Retain this session's DIY initial conditions while viewing dated trajectories.
    std::optional<Project> theoretical_project;
    // Presentation preferences never change saved scale or physical collision radii.
    bool protect_display_sizes = true;
    StudioOverview overview = StudioOverview::FullSystem;
    // Simulation camera follows a stable body ID without altering the scene.
    std::string simulation_follow_id;
    struct CollisionReplay {
        CollisionEvent event;
        double end_time=0;
        bool playing=true;
    };
    std::optional<CollisionReplay> collision_replay;
    bool compare_baseline = false;
    bool compare_design = false;
    std::optional<DesignOverrides> design_reference;
    std::string design_reference_id;
    bool show_reference_orbit = true;
    double timeline_horizon = 80.0;
    bool compare_modes = false;
    bool inspect_pixel = false;
    SamplingMode compare_left = SamplingMode::Single;
    SamplingMode compare_right = SamplingMode::MSAA4;
    int selected_pixel_x = -1;
    int selected_pixel_y = -1;
    int pixel_region_size = 9;
    StudioPixelDisclosure pixel_disclosure;
    StudioDifferences differences;
    std::uint64_t difference_scan_count = 0;
    // Body, requested pixel, Inspect/Compare, and sampling modes. Render refreshes
    // do not change this target, so timing and animation cannot close the panel.
    std::array<int, 8> pixel_inspector_target{};
    int trace_event_index = 0;
    int trace_event_x = -1, trace_event_y = -1;
    SamplingMode trace_event_sampling = SamplingMode::Single;
    bool select_pixel_tab = false;
    bool pixel_tab_active = false;
    bool design_tab_active = true;
    StudioRenderMeasurement measurement;
    StudioFrameCache frame_cache;
    std::vector<StudioBodyMarker> body_markers;
    std::uint64_t marker_render_count = static_cast<std::uint64_t>(-1);
    const int* marker_pixels = nullptr;
    bool inspector_was_simulating = false;
    // Explicit scene changes invalidate old jobs without interrupting sculpt revisions.
    std::uint64_t scene_generation = 0;
    bool preview_interacting = false;
    bool request_close = false;
    std::optional<StudioCameraTransition> camera_transition;
    SculptMode sculpt_mode = SculptMode::Raise;
    SolarShapeLayer sculpt_layer = SolarShapeLayer::Visible;
    float sculpt_radius = 0.3f;
    float sculpt_strength = 0.6f;
    SculptStroke sculpt_stroke;
    SculptHistory sculpt_history;
    StudioCanvasTool canvas_tool = StudioCanvasTool::Sculpt;
    struct StormDrag {
        int body = -1;
        std::uint64_t generation = 0, expected_revision = 0;
        std::string group;
        RenderCamera camera;
    };
    std::optional<StormDrag> storm_drag;
    bool velocity_tool=false;
    bool follow_selected=false;
    double local_extent=0;
    WorldVec3 pending_delta;
    double prediction_horizon=8;
    std::optional<OrbitPrediction> prediction;
    std::future<OrbitPrediction> prediction_job;
    std::string prediction_key,prediction_running_key;
    std::string orbit_context;
    struct VelocityDrag {
        int body=-1;
        std::uint64_t generation=0;
        double time=0,scale=1;
        WorldVec3 position,velocity;
        WorldVec3 tip;
        RenderCamera camera;
    };
    std::optional<VelocityDrag> velocity_drag;
    struct SavedView {
        int selected = 0;
        RenderCamera camera;
        bool design_view = false;
        bool compare_baseline = false;
        bool compare_modes = false;
        bool inspect_pixel = false;
        int pixel_x = -1;
        int pixel_y = -1;
    };
    std::optional<SavedView> saved_view;
    struct SceneSession {
        SandboxSession session;
        RenderConfig render;
        int selected=0;
        std::optional<Project> theoretical_project;
        double local_extent=0;
        bool follow_selected=false;
        std::string simulation_follow_id;
        StudioOverview overview=StudioOverview::FullSystem;
    };
    std::optional<SceneSession> experiment_system, suspended_experiment;
};

// A crop in panel-local coordinates; it never crosses a comparison divider.
struct StudioPixelRegion {
    int x = 0;
    int y = 0;
    int size = 0;
};
StudioPixelRegion studio_pixel_region(const RenderFrame& frame, int pixel_x, int pixel_y,
                                      int cells);
bool studio_has_comparison_pixels(const RenderFrame& frame);
std::vector<StudioDifferencePixel> studio_difference_candidates(const RenderFrame& frame,
                                                               double threshold = 0.01);
void request_studio_difference(StudioState& state);
void select_studio_pixel(StudioState& state, int x, int y);
void draw_pixel_process(StudioState& state, const PixelTrace& trace);
bool start_studio_mission(StudioState& state,const std::string& id,bool example_solution=false);
bool leave_studio_mission(StudioState& state);
bool resume_studio_mission(StudioState& state);
void configure_studio_mission_view(StudioState& state);
bool set_studio_integrator(StudioState& state,IntegratorSettings settings);
void update_studio_experiment_assessment(StudioState& state);
void draw_studio_experiment_controls(StudioState& state);
void draw_studio_confidence(StudioState& state);
std::optional<Vec2> studio_surface_position(const StudioRenderInput& input, const RenderFrame& frame,
                                            int body, Vec2 uv);
std::vector<std::optional<Vec2>> studio_surface_outline(const StudioRenderInput& input,
    const RenderFrame& frame, int body, Vec2 center, double radius);
bool begin_studio_storm_drag(StudioState& state, const StudioRenderInput& displayed,
                              const RenderFrame& frame, int x, int y);
bool move_studio_storm_drag(StudioState& state, const StudioRenderInput& displayed,
                             const RenderFrame& frame, int x, int y);
void finish_studio_storm_drag(StudioState& state);
struct StudioVelocityHandle {Vec2 origin,tip;double scale=1;};
std::optional<Vec2> studio_orbit_project(const StudioRenderInput& input,const RenderFrame& frame,WorldVec3 world);
std::optional<WorldVec3> studio_orbit_world(const StudioRenderInput& input,const RenderFrame& frame,Vec2 pixel);
std::optional<StudioVelocityHandle> studio_velocity_handle(const StudioState& state,const StudioRenderInput& input,const RenderFrame& frame);
bool begin_studio_velocity_drag(StudioState& state,const StudioRenderInput& input,const RenderFrame& frame,Vec2 pixel);
bool move_studio_velocity_drag(StudioState& state,const StudioRenderInput& input,const RenderFrame& frame,Vec2 pixel);
void finish_studio_velocity_drag(StudioState& state,bool commit);
bool commit_studio_impulse(StudioState& state);
void update_studio_prediction(StudioState& state);
void draw_studio_orbit_controls(StudioState& state);
bool apply_studio_celestial_preset(StudioState& state,int preset);
void draw_studio_celestial_controls(StudioState& state);
void draw_studio_orbital_editor(StudioState& state);

StudioWorkflow studio_workflow(const StudioState& state);
std::vector<StudioBodyMarker> studio_body_markers(const RenderFrame& frame, int body_count);
bool studio_scene_annotations_visible(const StudioState& state);

StudioRenderInput make_studio_render_input(const StudioState& state);
void capture_studio_design_reference(StudioState& state);
std::vector<std::pair<Vec2,Vec2>> studio_brush_outline(const StudioRenderInput& input,const RenderFrame& frame,
                                                     int selected,int x,int y,double radius,SolarShapeLayer layer);
RenderFrame render_studio_frame(const StudioState& state, const StudioRenderInput& input);
// Uses displayed renders for timing (process recording off), then restores the
// selected pixel's detailed history with one untimed render and caches it.
const RenderFrame& update_studio_frame(StudioState& state, const StudioRenderInput& input,
                                       double now_seconds);
void activate_studio_preset(StudioState& state, DemoPreset preset);
void exit_studio_preset(StudioState& state);
void advance_studio(StudioState& state, double real_seconds);
void select_studio_body(StudioState& state, int body_index);
void select_studio_scene_body(StudioState& state, int body_index);
void begin_studio_design_focus(StudioState& state, int body_index);
void return_studio_overview(StudioState& state);
void select_studio_overview(StudioState& state, StudioOverview overview);
void set_studio_size_protection(StudioState& state, bool enabled);
void begin_studio_simulation(StudioState& state);
void start_studio_simulation_mode(StudioState& state, StudioSimulationMode mode);
void return_studio_design(StudioState& state);
void focus_studio_selected(StudioState& state);
void reset_studio_view(StudioState& state);
double studio_timeline_limit(const StudioState& state);
void seek_studio_time(StudioState& state, double time);
bool replay_studio_collision(StudioState& state, const CollisionEvent& event);
bool advance_studio_collision_replay(StudioState& state, double seconds);
void cancel_studio_collision_replay(StudioState& state);
bool apply_studio_edit(StudioState& state, Project project, const std::string& label,
                       const std::string& body_id = {}, const std::string& group = {});
Project open_studio_project(const std::filesystem::path& path, bool create_if_missing);
StudioState make_studio_startup(const std::filesystem::path& path, bool load_saved);
bool undo_studio_edit(StudioState& state);
bool redo_studio_edit(StudioState& state);
bool save_studio_document(StudioState& state);
bool load_studio_document(StudioState& state, const std::filesystem::path& path,
                          bool discard_edits = false);
void initialize_studio_document(StudioState& state);
void update_studio_document(StudioState& state, double elapsed_seconds);
void shutdown_studio_document(StudioState& state);
bool restore_studio_draft(StudioState& state);
void discard_studio_draft(StudioState& state);

void draw_studio(StudioState& state, ImTextureID texture, const StudioRenderInput& input,
                 const RenderFrame& frame,
                 bool flip_image_y);

} // namespace planet_sandbox
