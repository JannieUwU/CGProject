#include "planet_sandbox/studio_render_pipeline.h"
#include "planet_sandbox/solar_system.h"

#ifdef NDEBUG
#error Render worker tests require enabled assertions
#endif

#include <algorithm>
#include <cassert>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <future>
#include <mutex>
#include <stdexcept>
#include <thread>
#include <vector>
#include <iostream>

using namespace planet_sandbox;
using namespace std::chrono_literals;

struct RenderGate {
    std::mutex mutex;
    std::condition_variable condition;
    bool entered = false;
    bool released = false;

    void block() {
        std::unique_lock<std::mutex> lock(mutex);
        entered = true;
        condition.notify_all();
        condition.wait(lock, [&] { return released; });
    }
    void wait_until_entered() {
        std::unique_lock<std::mutex> lock(mutex);
        assert(condition.wait_for(lock, 5s, [&] { return entered; }));
    }
    void release() {
        std::lock_guard<std::mutex> lock(mutex);
        released = true;
        condition.notify_all();
    }
};

static StudioRenderResult wait_for_result(StudioRenderWorker& worker, std::uint64_t serial) {
    const auto deadline = std::chrono::steady_clock::now() + 5s;
    while (std::chrono::steady_clock::now() < deadline) {
        if (auto result = worker.poll()) {
            if (result->request.serial == serial) return std::move(*result);
        }
        std::this_thread::sleep_for(1ms);
    }
    throw std::runtime_error("Render worker did not publish its result");
}

static void test_worker_keeps_ui_free_and_replaces_pending_work() {
    RenderGate gate;
    std::vector<int> rendered;
    StudioRenderWorker worker([&](const StudioRenderRequest& request) {
        if (request.input.config.width == 1) gate.block();
        rendered.push_back(request.input.config.width);
        RenderFrame frame;
        frame.image.width = request.input.config.width;
        frame.image.height = static_cast<int>(request.input.project.bodies.front().mass);
        return frame;
    });
    StudioRenderRequest request;
    request.input.project = make_solar_system_project();
    request.input.project.bodies.front().mass = 7;
    request.input.config.width = 1;
    worker.submit(request);
    gate.wait_until_entered();
    auto submit = std::async(std::launch::async, [&] {
        request.input.config.width = 2;
        worker.submit(request);
        request.input.config.width = 3;
        return worker.submit(request);
    });
    assert(submit.wait_for(500ms) == std::future_status::ready);
    const auto last = submit.get();
    request.input.project.bodies.front().mass = 99;
    gate.release();
    const auto result = wait_for_result(worker, last);
    assert(!result.error && result.frame);
    assert(result.frame->image.width == 3 && result.frame->image.height == 7);
    assert((rendered == std::vector<int>{1, 3}));
}

static void test_worker_reports_exceptions_and_continues() {
    StudioRenderWorker worker([](const StudioRenderRequest& request) {
        if (request.input.config.width == 1) throw std::runtime_error("test render failure");
        RenderFrame frame;
        frame.image.width = request.input.config.width;
        return frame;
    });
    StudioRenderRequest request;
    request.input.config.width = 1;
    const auto failed = wait_for_result(worker, worker.submit(request));
    assert(failed.error && !failed.frame);
    try {
        std::rethrow_exception(failed.error);
        assert(false);
    } catch (const std::runtime_error& error) {
        assert(std::string(error.what()) == "test render failure");
    }
    request.input.config.width = 2;
    const auto recovered = wait_for_result(worker, worker.submit(request));
    assert(recovered.frame && recovered.frame->image.width == 2 && !recovered.error);
}

static void test_worker_shutdown_finishes_active_render() {
    RenderGate gate;
    auto worker = std::make_unique<StudioRenderWorker>([&](const StudioRenderRequest&) {
        gate.block();
        return RenderFrame{};
    });
    worker->submit({});
    gate.wait_until_entered();
    auto shutdown = std::async(std::launch::async, [&] { worker.reset(); });
    assert(shutdown.wait_for(20ms) == std::future_status::timeout);
    gate.release();
    assert(shutdown.wait_for(5s) == std::future_status::ready);
    shutdown.get();
}

template <class Predicate>
static void pump_until(StudioRenderPipeline& pipeline, StudioState& state,
                       double now, Predicate complete) {
    const auto deadline = std::chrono::steady_clock::now() + 8s;
    do {
        pipeline.update(state, make_studio_render_input(state), now);
        if (complete()) return;
        std::this_thread::sleep_for(1ms);
    } while (std::chrono::steady_clock::now() < deadline);
    throw std::runtime_error("Preview pipeline did not reach the expected state");
}

static StudioState detail_state() {
    StudioState state(make_solar_system_project(), "responsive-preview.json");
    state.render.width = 64;
    state.render.height = 48;
    activate_studio_preset(state, DemoPreset::EarthTerrain);
    return state;
}

static void test_preview_refines_and_picking_matches_displayed_view() {
    auto state = detail_state();
    state.render.sampling = SamplingMode::SSAA4;
    StudioRenderPipeline pipeline;
    pipeline.update(state, make_studio_render_input(state), 0.0);
    assert(!studio_frame_can_interact(state));
    pump_until(pipeline, state, 0.0, [&] { return studio_frame_can_interact(state); });
    assert(!state.frame_cache.preview && state.frame_cache.frame->image.width == 64);
    state.preview_interacting = true;
    state.render.camera.yaw += 0.2;
    assert(!studio_frame_can_interact(state));
    pump_until(pipeline, state, 0.01, [&] {
        return state.frame_cache.preview && studio_frame_can_interact(state);
    });
    assert(state.frame_cache.frame->image.width == 32);
    assert(state.frame_cache.frame->panel_sampling[0] == SamplingMode::Single);
    assert(state.render.width == 64 && state.render.sampling == SamplingMode::SSAA4);
    state.preview_interacting = false;
    pump_until(pipeline, state, 0.3, [&] {
        return !state.frame_cache.preview && studio_frame_can_interact(state);
    });
    assert(state.frame_cache.frame->image.width == 64);
    assert(state.frame_cache.frame->panel_sampling[0] == SamplingMode::SSAA4);

    state.preview_interacting = true;
    pump_until(pipeline, state, 1.0, [&] { return state.frame_cache.preview; });
    pipeline.update(state, make_studio_render_input(state), 2.0);
    state.preview_interacting = false;
    pump_until(pipeline, state, 2.01, [&] { return state.frame_cache.preview; });
    assert(state.frame_cache.preview);
    // A held pointer ends later than the last camera change.
    for (int i = 0; i < 10; ++i) {
        pipeline.update(state, make_studio_render_input(state), 2.1);
        std::this_thread::sleep_for(1ms);
    }
    assert(state.frame_cache.preview);
    pump_until(pipeline, state, 2.3, [&] { return !state.frame_cache.preview; });

    // A sidebar change happens after the rendered frame is already on screen.
    state.selected = 6;
    assert(!studio_frame_can_interact(state));
    pump_until(pipeline, state, 0.31, [&] { return studio_frame_can_interact(state); });
    assert(state.frame_cache.displayed_input->snapshot.bodies.front().id == "saturn");
    state.compare_baseline = true;
    assert(!studio_frame_can_interact(state));
}

static void test_camera_motion_publishes_completed_frames_without_starving() {
    auto state = detail_state();
    RenderGate first, second;
    StudioRenderPipeline pipeline([&](const StudioRenderRequest& request) {
        if (request.input.config.camera.yaw == 0.1) first.block();
        if (request.input.config.camera.yaw == 0.2) second.block();
        return render_scene(request.input.project, request.input.snapshot, request.input.config);
    });
    state.preview_interacting = true;
    state.render.camera.yaw = 0.1;
    pipeline.update(state, make_studio_render_input(state), 0.0);
    first.wait_until_entered();
    state.render.camera.yaw = 0.2;
    pipeline.update(state, make_studio_render_input(state), 0.01);
    first.release();
    second.wait_until_entered();
    pipeline.update(state, make_studio_render_input(state), 0.02);
    assert(state.frame_cache.displayed_input);
    assert(state.frame_cache.displayed_input->config.camera.yaw == 0.1);
    assert(!studio_frame_can_interact(state));
    second.release();
    pump_until(pipeline, state, 0.03, [&] { return studio_frame_can_interact(state); });
}

static void test_async_measurement_has_fixed_quality_and_exact_sample_count() {
    auto state = detail_state();
    state.compare_modes = state.inspect_pixel = true;
    state.selected_pixel_x = 16;
    state.selected_pixel_y = 24;
    std::atomic<int> renders{0};
    StudioRenderPipeline pipeline([&](const StudioRenderRequest& request) {
        assert(!request.preview && request.input.config.width == 32);
        if (request.measuring) assert(!request.input.config.trace_process);
        ++renders;
        return render_comparison_scene(request.input.project, request.input.snapshot,
            request.input.config, request.left, request.right, request.right_first);
    });
    pump_until(pipeline, state, 0.0, [&] { return studio_frame_can_interact(state); });
    assert(state.measurement.waiting && renders == 1);
    pump_until(pipeline, state, 0.3, [&] { return state.measurement.ready; });
    assert(renders >= 15 && renders <= 16); // Untimed history restore may already be in flight.
    assert(state.measurement.completed_runs == 14);
    assert(state.measurement.samples[0].size() == 11 && state.measurement.samples[1].size() == 11);
    assert(state.frame_cache.frame->panel_count == 2);
    const auto median = state.measurement.median_ms;
    pump_until(pipeline, state, 0.4, [&] {
        return state.frame_cache.frame->trace && state.frame_cache.frame->trace->process_recorded;
    });
    assert(renders == 16);
    for (int i = 0; i < 20; ++i) pipeline.update(state, make_studio_render_input(state), 0.4);
    assert(renders == 16);
    state.preview_interacting = true;
    state.selected_pixel_x = 40;
    pump_until(pipeline, state, 0.41, [&] {
        return state.frame_cache.frame->trace && state.frame_cache.frame->trace->x == 40;
    });
    assert(state.measurement.ready && state.measurement.median_ms == median && renders == 17);
    state.preview_interacting = false;
    state.render.camera.yaw += 0.1;
    pipeline.update(state, make_studio_render_input(state), 0.42);
    assert(!state.measurement.ready && state.measurement.waiting);
}

static void test_analysis_keeps_configured_sampling_during_camera_flight() {
    auto state = detail_state();
    state.render.sampling = SamplingMode::MSAA4;
    return_studio_overview(state);
    state.pixel_tab_active = true;
    assert(state.camera_transition);
    assert(make_studio_render_input(state).config.sampling == SamplingMode::MSAA4);
}

static void test_scene_seek_blocks_old_image_and_old_inflight_result() {
    StudioState state(make_solar_system_project(), "scene-freshness.json");
    state.render.width = 64;
    state.render.height = 48;
    state.session.begin_simulation();
    state.session.set_playing(false);
    RenderGate first, second;
    StudioRenderPipeline pipeline([&](const StudioRenderRequest& request) {
        if (request.input.snapshot.time == 0.25) first.block();
        if (request.input.snapshot.time == 0.5) second.block();
        return render_scene(request.input.project, request.input.snapshot, request.input.config);
    });
    pump_until(pipeline, state, 0.0, [&] { return studio_frame_can_interact(state); });
    seek_studio_time(state, 0.25);
    assert(!studio_frame_can_interact(state));
    pipeline.update(state, make_studio_render_input(state), 0.01);
    first.wait_until_entered();
    seek_studio_time(state, 0.5);
    pipeline.update(state, make_studio_render_input(state), 0.02);
    first.release();
    second.wait_until_entered();
    pipeline.update(state, make_studio_render_input(state), 0.03);
    assert(state.frame_cache.displayed_input->snapshot.time == 0.0);
    assert(!studio_frame_can_interact(state));
    second.release();
    pump_until(pipeline, state, 0.04, [&] { return studio_frame_can_interact(state); });
    state.session.reset_simulation();
    assert(!studio_frame_can_interact(state));
}

static void test_async_failure_keeps_ui_alive_and_retries_changed_input() {
    auto state = detail_state();
    std::atomic<int> renders{0};
    StudioRenderPipeline pipeline([&](const StudioRenderRequest& request) {
        if (++renders == 1) throw std::runtime_error("test preview failure");
        return render_scene(request.input.project, request.input.snapshot, request.input.config);
    });
    pump_until(pipeline, state, 0.0, [&] { return !state.notice.empty(); });
    assert(state.notice.find("test preview failure") != std::string::npos);
    assert(!studio_frame_can_interact(state));
    for (int i = 0; i < 20; ++i) pipeline.update(state, make_studio_render_input(state), 0.5);
    assert(renders == 1);
    state.render.camera.yaw += 0.1;
    pump_until(pipeline, state, 0.6, [&] { return studio_frame_can_interact(state); });
    assert(state.notice.empty() && renders == 2);
    state.render.camera.yaw -= 0.1;
    pump_until(pipeline, state, 0.7, [&] { return studio_frame_can_interact(state); });
    pump_until(pipeline, state, 1.0, [&] {
        return studio_frame_can_interact(state) && !state.frame_cache.preview;
    });
    assert(state.notice.empty()); // Returning to a previously failed input must be retryable.
}

static void test_sculpt_stroke_reprojects_when_preview_dimensions_change() {
    auto frame = [](int width, int height) {
        RenderFrame result;
        result.image.width = width;
        result.image.height = height;
        result.body_index.assign(width * height, 3);
        result.surface_uv.resize(width * height);
        for (int y = 0; y < height; ++y) {
            for (int x = 0; x < width; ++x) {
                result.surface_uv[y * width + x] = {double(x) / width, double(y) / height};
            }
        }
        return result;
    };
    const auto full = frame(64, 48), preview = frame(32, 24);
    SculptStroke stroke;
    assert(stroke.begin(full, 3, 16, 24));
    assert(stroke.move(preview, 3, 8, 12).empty());
    const auto dabs = stroke.move(preview, 3, 14, 12);
    assert(dabs.size() == 1 && dabs.front().x > 0.4 && dabs.front().y == 0.5);
}

static void test_playback_preserves_resolution_without_sky_jitter() {
    StudioState state(make_solar_system_project(), "stable-preview.json");
    state.playback_detail = 0;
    state.render.width = 128;
    state.render.height = 96;
    state.session.begin_simulation();
    StudioRenderPipeline pipeline([](const StudioRenderRequest& request) {
        // Isolate the sky: moving atmospheric halos can color pixels that have
        // no opaque body ID, so those are not stable background test pixels.
        SceneSnapshot sky;
        sky.time = request.input.snapshot.time;
        auto frame = render_scene(request.input.project, sky, request.input.config);
        // A slow render must not force playback into a blurry reduced grid.
        frame.render_ms = request.input.config.width >= 48 ? 64 : 4;
        return frame;
    });
    std::vector<std::uint8_t> settled_pixels;
    std::vector<int> settled_ids;
    for (int tick = 0; tick < 8; ++tick) {
        state.session.step(.025);
        const double time = state.session.snapshot().time;
        pump_until(pipeline, state, tick*.1, [&] {
            return state.frame_cache.displayed_input &&
                   state.frame_cache.displayed_input->snapshot.time == time;
        });
        const auto& input = *state.frame_cache.displayed_input;
        assert(state.frame_cache.preview && input.config.width == 128);
        assert(input.config.height == 96);
        if (tick >= 3) {
            assert(input.config.width == 128 && input.config.height == 96);
            const auto& frame = *state.frame_cache.frame;
            // Background locations are identical across consecutive moving frames.
            if (!settled_pixels.empty()) {
                for (std::size_t pixel = 0; pixel < frame.body_index.size(); ++pixel) {
                    if (frame.body_index[pixel] >= 0 || settled_ids[pixel] >= 0) continue;
                    for (int channel = 0; channel < 3; ++channel)
                        assert(frame.image.rgb[pixel*3+channel] == settled_pixels[pixel*3+channel]);
                }
            }
            settled_pixels = frame.image.rgb;
            settled_ids = frame.body_index;
        }
    }
    state.session.set_playing(false);
    pump_until(pipeline, state, 2, [&] { return !state.frame_cache.preview; });
    assert(state.frame_cache.displayed_input->config.width == 128);
}

static void test_fixed_playback_quality_levels_leave_analysis_unchanged() {
    StudioState state(make_solar_system_project(), "playback-detail.json");
    assert(state.playback_detail == 1);
    state.render.width = 128; state.render.height = 96;
    state.render.sampling = SamplingMode::MSAA4;
    state.session.begin_simulation();
    StudioRenderPipeline pipeline;
    const int widths[] = {128, 102, 85};
    for (int detail : {1, 2, 0}) {
        state.playback_detail = detail;
        state.session.step(.025);
        const double time = state.session.snapshot().time;
        pump_until(pipeline, state, 0, [&] {
            return state.frame_cache.displayed_input &&
                state.frame_cache.displayed_input->snapshot.time == time &&
                state.frame_cache.displayed_input->config.width == widths[detail];
        });
        assert(state.frame_cache.preview);
        assert(state.frame_cache.displayed_input->config.sampling == SamplingMode::Single);
    }
    state.playback_detail = 2;
    state.inspect_pixel = true;
    pump_until(pipeline, state, 1, [&] { return !state.frame_cache.preview; });
    assert(state.frame_cache.displayed_input->config.width == 128);
    assert(state.frame_cache.displayed_input->config.sampling == SamplingMode::MSAA4);
}

static void test_mouse_preview_has_fixed_size_and_analysis_keeps_resolution() {
    StudioState state(make_solar_system_project(), "adaptive.json");
    state.render.width=128;state.render.height=96;state.preview_interacting=true;
    StudioRenderPipeline pipeline([](const StudioRenderRequest& request) {
        auto frame=render_scene(request.input.project,request.input.snapshot,request.input.config);
        frame.render_ms=180;return frame;
    });
    pump_until(pipeline,state,0.0,[&]{return state.frame_cache.displayed_input.has_value();});
    state.render.camera.yaw += .1;
    pump_until(pipeline,state,.1,[&]{return state.frame_cache.displayed_input &&
        state.frame_cache.displayed_input->config.camera.yaw==state.render.camera.yaw;});
    assert(state.frame_cache.displayed_input->config.width == 64);
    assert(state.frame_cache.displayed_input->config.preview_mesh);
    state.preview_interacting=false;
    pump_until(pipeline,state,1,[&]{return !state.frame_cache.preview;});
    assert(state.frame_cache.displayed_input->config.width==128);
    state.inspect_pixel=true;
    pump_until(pipeline,state,1.1,[&]{return state.frame_cache.displayed_input &&
        !state.frame_cache.displayed_input->config.preview_mesh;});
    assert(state.frame_cache.displayed_input->config.width==128);
}

static void test_difference_waits_for_the_published_camera() {
    auto state = detail_state();
    state.compare_modes = state.inspect_pixel = true;
    RenderGate first, second;
    StudioRenderPipeline pipeline([&](const StudioRenderRequest& r) {
        if (r.input.config.camera.yaw == 0.1) first.block();
        else second.block();
        return render_comparison_scene(r.input.project, r.input.snapshot, r.input.config, r.left, r.right);
    });
    state.render.camera.yaw = 0.1;
    request_studio_difference(state);
    pipeline.update(state, make_studio_render_input(state), 0);
    first.wait_until_entered();
    assert(state.differences.pending && state.difference_scan_count == 0);
    state.render.camera.yaw = 0.2;
    pipeline.update(state, make_studio_render_input(state), 0);
    assert(!state.differences.pending);
    request_studio_difference(state);
    first.release();
    second.wait_until_entered();
    pipeline.update(state, make_studio_render_input(state), 0);
    assert(state.frame_cache.displayed_input->config.camera.yaw == 0.1);
    assert(state.difference_scan_count == 0 && state.differences.pending);
    second.release();
    pump_until(pipeline, state, 0, [&] { return state.differences.index == 0; });
    assert(state.frame_cache.displayed_input->config.camera.yaw == 0.2);
    assert(state.difference_scan_count == 1 && state.selected_pixel_x < 32);
}

static void test_difference_and_manual_inspection_share_the_same_trace() {
    for (int panel : {0, 1}) {
        auto state = detail_state();
        state.compare_modes = state.inspect_pixel = true;
        const int width = state.render.width / 2;
        state.selected_pixel_x = panel ? width : -1;
        state.selected_pixel_y = panel ? 0 : -1;
        auto tick = [&](double now) -> const RenderFrame& {
            return update_studio_frame(state, make_studio_render_input(state), now);
        };
        tick(0);
        assert(state.difference_scan_count == 0);
        request_studio_difference(state);
        request_studio_difference(state);
        const auto automatic = tick(0);
        const auto hit = state.differences.candidates->front();
        const int x = hit.x + panel * width;
        assert(state.differences.index == 0 && state.difference_scan_count == 1);
        assert(automatic.trace && automatic.trace->x == x && automatic.trace->y == hit.y);
        assert(automatic.trace->sampling == automatic.panel_sampling[panel]);
        // Leave the candidate, then inspect its exact global pixel via the manual path.
        select_studio_pixel(state, panel * width, (hit.y + 1) % state.render.height);
        tick(0);
        assert(state.differences.index == -1);
        select_studio_pixel(state, x, hit.y);
        const auto& manual = tick(0);
        const auto& a = *automatic.trace;
        const auto& b = *manual.trace;
        assert(manual.image.rgb == automatic.image.rgb && manual.body_index == automatic.body_index);
        assert(manual.panel_shade_evaluations == automatic.panel_shade_evaluations);
        const auto region_a = studio_pixel_region(automatic, a.x, a.y, 9);
        const auto region_b = studio_pixel_region(manual, b.x, b.y, 9);
        assert(region_a.x == region_b.x && region_a.y == region_b.y && region_a.size == region_b.size);
        assert(b.process_recorded && a.process_recorded && b.x == x && b.y == hit.y);
        assert(b.display_rgb == a.display_rgb && b.sampling == a.sampling &&
               b.resolved_linear_rgb == a.resolved_linear_rgb && b.events.size() == a.events.size());
        for (std::size_t i = 0; i < a.events.size(); ++i) {
            assert(a.events[i].primitive_id == b.events[i].primitive_id &&
                   a.events[i].samples.size() == b.events[i].samples.size());
        }
        request_studio_difference(state);
        tick(0);
        assert(state.differences.index == 0);
        state.pixel_region_size = 25;
        tick(1); // A timed frame for the same image must retain the candidates.
        request_studio_difference(state);
        tick(1);
        assert(state.measurement.running && state.differences.pending);
        while (!state.measurement.ready) tick(1);
        const auto medians = state.measurement.median_ms;
        tick(1);
        assert(state.differences.index == 1 && state.difference_scan_count == 1);
        assert(state.measurement.ready && state.measurement.median_ms == medians);
        for (std::size_t i = 1; i < state.differences.candidates->size(); ++i) {
            request_studio_difference(state);
            tick(1);
        }
        assert(state.differences.index == 0 && state.difference_scan_count == 1);
        const auto before_next = state.frame_cache.render_count;
        request_studio_difference(state);
        tick(1);
        const auto next_count = state.frame_cache.render_count - before_next;
        const int next_x = state.selected_pixel_x, next_y = state.selected_pixel_y;
        select_studio_pixel(state, x, hit.y);
        tick(1);
        const auto before_manual = state.frame_cache.render_count;
        select_studio_pixel(state, next_x, next_y);
        tick(1);
        assert(next_count == 1 && state.frame_cache.render_count - before_manual == next_count);
    }
}

static void test_pending_difference_respects_later_intent_and_caches_empty_results() {
    auto state = detail_state();
    state.compare_modes = state.inspect_pixel = true;
    state.selected_pixel_x = 3;
    state.selected_pixel_y = 1;
    auto tick = [&](double now) { update_studio_frame(state, make_studio_render_input(state), now); };
    tick(0); tick(1);
    request_studio_difference(state);
    tick(1);
    assert(state.differences.pending && state.difference_scan_count == 0);
    select_studio_pixel(state, 7, 1);
    while (!state.measurement.ready) tick(1);
    assert(state.selected_pixel_x == 7 && !state.differences.pending && !state.difference_scan_count);
    request_studio_difference(state);
    state.compare_modes = false;
    tick(1);
    state.compare_modes = true;
    state.compare_left = state.compare_right;
    tick(1);
    assert(state.differences.key.empty() && !state.difference_scan_count);
    request_studio_difference(state);
    tick(1);
    const auto renders = state.frame_cache.render_count;
    assert(state.differences.candidates && state.differences.candidates->empty());
    request_studio_difference(state);
    tick(1);
    assert(state.selected_pixel_x == 7 && state.frame_cache.render_count == renders &&
           state.difference_scan_count == 1);
    // Shrinking the source can leave the old global trace outside the image.
    state.selected_pixel_x = 60;
    state.render.width = 32;
    tick(1);
    assert(state.differences.key.empty() && !state.frame_cache.frame->trace);
    state.compare_left = SamplingMode::Single;
    request_studio_difference(state);
    tick(1); tick(1);
    assert(state.differences.index == 0 && state.selected_pixel_x < 16);

    tick(2); // A new request must remain cancelable throughout the timed runs.
    request_studio_difference(state);
    tick(2);
    assert(state.differences.pending);
    const int x = state.selected_pixel_x, y = state.selected_pixel_y;
    const auto scans = state.difference_scan_count;
    state.differences.dismiss();
    while (!state.measurement.ready) tick(2);
    tick(2);
    assert(!state.differences.is_open() && state.difference_scan_count == scans);
    assert(state.selected_pixel_x == x && state.selected_pixel_y == y);
}

static void test_one_difference_reuses_trace() {
    auto state = detail_state();
    state.compare_modes = state.inspect_pixel = true;
    StudioRenderPipeline pipeline([](const StudioRenderRequest& r) {
        auto frame = render_comparison_scene(r.input.project, r.input.snapshot, r.input.config,
                                             r.left, r.right);
        std::fill(frame.image.rgb.begin(), frame.image.rgb.end(), 0);
        frame.image.rgb.back() = 255;
        return frame;
    });
    request_studio_difference(state);
    pump_until(pipeline, state, 0, [&] {
        const auto& t = state.frame_cache.frame->trace;
        return state.differences.index == 0 && t && t->x == 31 && t->y == 47;
    });
    assert(state.differences.candidates->size() == 1);
    const auto count = state.frame_cache.render_count;
    request_studio_difference(state);
    for (int i = 0; i < 3; ++i) pipeline.update(state, make_studio_render_input(state), 0);
    assert(state.difference_scan_count == 1 && state.frame_cache.render_count == count);
}


int main() {
    {
        StudioState state(make_physical_solar_system_project(true),"flight.json");
        state.render.width=64;state.render.height=48;
        begin_studio_design_focus(state,3);advance_studio(state,.1);
        RenderGate gate,next;
        int renders=0;
        StudioRenderPipeline pipeline([&](const StudioRenderRequest& request) {
            if(++renders==1)gate.block();else next.block();
            return render_scene(request.input.project,request.input.snapshot,request.input.config);
        });
        pipeline.update(state,make_studio_render_input(state),0);
        gate.wait_until_entered();
        advance_studio(state,.1);
        gate.release();
        pipeline.update(state,make_studio_render_input(state),.1);
        next.wait_until_entered();
        const auto until=std::chrono::steady_clock::now()+2s;
        while(!state.frame_cache.displayed_input && std::chrono::steady_clock::now()<until) {
            pipeline.update(state,make_studio_render_input(state),.1);std::this_thread::sleep_for(1ms);
        }
        const bool published=state.frame_cache.displayed_input.has_value();
        next.release();
        assert(published && "Moving 3D camera must publish completed frames");
        assert(!studio_frame_can_interact(state));
    }
    std::cerr<<"Adaptive previews\n";
    test_fixed_playback_quality_levels_leave_analysis_unchanged();
    test_playback_preserves_resolution_without_sky_jitter();
    test_mouse_preview_has_fixed_size_and_analysis_keeps_resolution();
    std::cerr<<"Seek and analysis\n";
    test_difference_waits_for_the_published_camera();
    test_difference_and_manual_inspection_share_the_same_trace();
    test_pending_difference_respects_later_intent_and_caches_empty_results();
    test_one_difference_reuses_trace();
    test_scene_seek_blocks_old_image_and_old_inflight_result();
    test_analysis_keeps_configured_sampling_during_camera_flight();
    test_worker_keeps_ui_free_and_replaces_pending_work();
    test_worker_reports_exceptions_and_continues();
    test_worker_shutdown_finishes_active_render();
    std::cerr<<"Preview refinement\n";
    test_preview_refines_and_picking_matches_displayed_view();
    std::cerr<<"Camera motion and timing\n";
    test_camera_motion_publishes_completed_frames_without_starving();
    test_async_measurement_has_fixed_quality_and_exact_sample_count();
    test_async_failure_keeps_ui_alive_and_retries_changed_input();
    test_sculpt_stroke_reprojects_when_preview_dimensions_change();
}
