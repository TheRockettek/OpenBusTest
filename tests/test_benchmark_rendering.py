import csv
import json
import sys
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import benchmark_rendering


class TraceSummaryTests(unittest.TestCase):
    def make_event(self, name, category, start, duration, thread=1):
        return {
            "name": name,
            "cat": category,
            "ph": "X",
            "ts": start,
            "dur": duration,
            "tid": thread,
        }

    def test_trace_metadata_does_not_change_scope_summary(self):
        events = [
            self.make_event("Benchmark.measure", "benchmark", 0, 600),
            self.make_event("Benchmark.phase.baseline", "benchmark", 10, 100),
            self.make_event("Parent", "test", 20, 60),
            self.make_event("ChildA", "test", 25, 30),
            self.make_event("ChildB", "test", 40, 25),
            self.make_event("main", "frame", 85, 3),
            self.make_event("Benchmark.phase.cameraCycle", "benchmark", 110, 100),
            self.make_event("Benchmark.phase.thirdPersonZoom", "benchmark", 210, 100),
            self.make_event("Benchmark.phase.drivingControls", "benchmark", 310, 100),
            self.make_event("Benchmark.phase.dashboardInteraction", "benchmark", 410, 100),
        ]
        with tempfile.TemporaryDirectory() as directory:
            trace_path = Path(directory) / "trace.json"
            trace_path.write_text(
                json.dumps(
                    {
                        "traceEvents": events,
                        "openbusTraceConfig": {
                            "mainThreadFrameStride": 5,
                            "minimumScopeDurationUs": 1,
                            "maxEvents": 10000000,
                        },
                    }
                ),
                encoding="utf-8",
            )
            summary = benchmark_rendering.summarize_trace(
                trace_path, "1920x1080", "1920x1080", 1
            )

        parent = next(
            row
            for row in summary.rows
            if row["Phase"] == "baseline" and row["Scope"] == "Parent"
        )
        self.assertEqual(parent["Count"], 1)
        self.assertEqual(parent["WallMs"], 0.06)
        self.assertEqual(parent["SelfMs"], 0.02)
        self.assertEqual(summary.frame_count, 1)
        self.assertEqual(summary.frame_times_ms, [0.003])

    def test_per_run_frame_time_summary_uses_interpolated_percentiles(self):
        summary = benchmark_rendering.summarize_frame_times([10.0, 20.0, 30.0, 40.0])
        self.assertEqual(
            summary,
            {
                "AverageFrameTimeMs": 25.0,
                "P50FrameTimeMs": 25.0,
                "P90FrameTimeMs": 37.0,
                "P95FrameTimeMs": 38.5,
            },
        )

    def test_percentile_rejects_empty_samples(self):
        with self.assertRaisesRegex(ValueError, "without frame timings"):
            benchmark_rendering.percentile([], 0.95)

    def test_reflection_settings_must_match_renderer(self):
        log = (
            "BENCHMARK_REFLECTION_INPUTS size=1024 interval=1 "
            "max_fps=0.000000 adaptive=true adaptive_available=true\n"
            "BENCHMARK_REFLECTION_QUALITY frame=1 size=1024 interval=1 staggered=false reduced=false\n"
            "BENCHMARK_REFLECTION_QUALITY frame=80 size=512 interval=2 staggered=true reduced=true"
        )
        quality = benchmark_rendering.verify_reflection_settings(log, 1024, 1, 0.0, True)
        self.assertIn("frame=1 size=1024", quality)
        self.assertIn("frame=80 size=512", quality)
        with self.assertRaisesRegex(RuntimeError, "do not match"):
            benchmark_rendering.verify_reflection_settings(log, 512, 1, 0.0, True)
        with self.assertRaisesRegex(RuntimeError, "do not match"):
            benchmark_rendering.verify_reflection_settings(
                log.replace("adaptive_available=true", "adaptive_available=false"),
                1024, 1, 0.0, True,
            )
        with self.assertRaisesRegex(RuntimeError, "did not report"):
            benchmark_rendering.verify_reflection_settings("", 512, 3, 25.0, True)

    def test_reflection_frame_timings_include_frames_without_updates(self):
        events = [
            self.make_event("Benchmark.measure", "benchmark", 0, 600),
            self.make_event("Benchmark.phase.baseline", "benchmark", 10, 100),
            self.make_event("main", "frame", 20, 35),
            self.make_event("RenderLoop::drawDiligentScene.reflections", "render", 25, 20),
            self.make_event("RenderLoop::drawDiligentScene.reflections.target", "render", 27, 15),
            self.make_event("main", "frame", 60, 35),
        ]
        events.extend(
            self.make_event(f"Benchmark.phase.{phase}", "benchmark", 110 + index * 100, 80)
            for index, phase in enumerate(benchmark_rendering.PHASES[1:])
        )
        with tempfile.TemporaryDirectory() as directory:
            trace = Path(directory) / "trace.json"
            trace.write_text(json.dumps({"traceEvents": events}), encoding="utf-8")
            summary = benchmark_rendering.summarize_trace(trace, "1280x720", "1280x720", 1)
        self.assertEqual(summary.reflection_frame_times_ms, [0.02, 0.0])
        self.assertEqual(summary.reflection_update_count, 1)

    def test_measurement_frame_range_excludes_capture_and_gpu_frames(self):
        log = "BENCHMARK_MEASUREMENT_FRAMES first=307 last=906\n"
        self.assertEqual(benchmark_rendering.measurement_frame_range(log, 600), "307-906")
        with self.assertRaisesRegex(RuntimeError, "not contiguous"):
            benchmark_rendering.measurement_frame_range(log, 601)
        with self.assertRaisesRegex(RuntimeError, "boundaries"):
            benchmark_rendering.measurement_frame_range("", 600)

    def test_reflection_publications_are_separate_from_quality_decisions(self):
        log = (
            "BENCHMARK_REFLECTION_QUALITY frame=80 size=512 interval=1 staggered=false reduced=true\n"
            "BENCHMARK_REFLECTION_PUBLISHED frame=82 index=0 size=512\n"
            "BENCHMARK_REFLECTION_PUBLISHED frame=85 index=1 size=512\n"
        )
        self.assertEqual(
            benchmark_rendering.reflection_target_publications(log),
            "frame=82 index=0 size=512; frame=85 index=1 size=512",
        )

    def test_vehicle_buffer_setting_requires_a_multi_batch_asset(self):
        benchmark_rendering.verify_vehicle_buffer_settings(
            "BENCHMARK_VEHICLE_BUFFERS shared=true batches=2\n", True
        )
        with self.assertRaisesRegex(RuntimeError, "multi-batch"):
            benchmark_rendering.verify_vehicle_buffer_settings(
                "BENCHMARK_VEHICLE_BUFFERS shared=true batches=1\n", True
            )
        with self.assertRaisesRegex(RuntimeError, "do not match"):
            benchmark_rendering.verify_vehicle_buffer_settings(
                "BENCHMARK_VEHICLE_BUFFERS shared=false batches=2\n", True
            )

    def test_resolution_mismatch_is_skipped_without_timing_data(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            build = root / "build"
            build.mkdir()
            executable = build / "OpenBus.exe"
            executable.touch()
            cache = build / "CMakeCache.txt"
            cache.write_text("OPENBUS_ENABLE_PERF_TRACE:BOOL=ON\n", encoding="utf-8")
            output = root / "results"
            args = benchmark_rendering.build_parser().parse_args(
                [
                    "--resolutions",
                    "1920x1080",
                    "--runs",
                    "1",
                    "--warmup-frames",
                    "0",
                    "--phase-frames",
                    "1",
                    "--phase-repeats",
                    "1",
                    "--reflection-size",
                    "512",
                    "--reflection-interval",
                    "3",
                    "--reflection-max-fps",
                    "25",
                    "--adaptive-reflections",
                    "--texture-scale",
                    "0.5",
                    "--no-material-batching",
                    "--force-vehicle-spotlights",
                    "--trace-min-duration-us",
                    "10",
                    "--ai-bus-config",
                    "Vehicles/test/ai.bus",
                    "--ai-model-config",
                    "Vehicles/test/model.cfg",
                    "--ai-count",
                    "2",
                    "--output-directory",
                    str(output),
                ]
            )

            def fake_run(command, **kwargs):
                self.assertEqual(
                    kwargs["env"]["OPENBUS_BENCHMARK_REQUIRE_EXACT_RESOLUTION"], "1"
                )
                self.assertEqual(kwargs["env"]["OPENBUS_REFLECTION_SIZE"], "512")
                self.assertEqual(kwargs["env"]["OPENBUS_REFLECTION_INTERVAL"], "3")
                self.assertEqual(kwargs["env"]["OPENBUS_REFLECTION_MAX_FPS"], "25.0")
                self.assertEqual(kwargs["env"]["OPENBUS_REFLECTION_ADAPTIVE"], "1")
                self.assertEqual(kwargs["env"]["OPENBUS_TEXTURE_SCALE"], "0.5")
                self.assertEqual(kwargs["env"]["OPENBUS_MATERIAL_BATCHING"], "0")
                self.assertEqual(kwargs["env"]["OPENBUS_TRACE_SAMPLE_EVERY_N_FRAMES"], "1")
                self.assertEqual(kwargs["env"]["OPENBUS_TRACE_MIN_US"], "10")
                self.assertEqual(
                    kwargs["env"]["OPENBUS_BENCHMARK_FORCE_VEHICLE_SPOTLIGHTS"], "1"
                )
                self.assertEqual(kwargs["env"]["OPENBUS_AI_BUS_CONFIG"], "Vehicles/test/ai.bus")
                self.assertEqual(
                    kwargs["env"]["OPENBUS_AI_MODEL_CONFIG"], "Vehicles/test/model.cfg"
                )
                self.assertEqual(kwargs["env"]["OPENBUS_AI_COUNT"], "2")
                self.assertEqual(kwargs["env"]["OPENBUS_AI_SPOTLIGHT_NEAR_METERS"], "75")
                self.assertEqual(kwargs["env"]["OPENBUS_AI_SPOTLIGHT_FAR_FRAMES"], "24")
                kwargs["stdout"].write(
                    "BENCHMARK_COMPLETE=1\n"
                    "BENCHMARK_WINDOW=1280x720\n"
                    "BENCHMARK_FRAMEBUFFER=1280x720\n"
                    "BENCHMARK_PHASE_REPEATS=1\n"
                    "BENCHMARK_READINESS_FRAMES=0\n"
                    "BENCHMARK_SKIPPED=resolution_mismatch\n"
                )
                return benchmark_rendering.subprocess.CompletedProcess(command, 0)

            with patch.object(benchmark_rendering, "EXECUTABLE", executable), patch.object(
                benchmark_rendering, "CACHE_FILE", cache
            ), patch.object(benchmark_rendering, "BUILD_DIR", build), patch.object(
                benchmark_rendering.subprocess, "run", side_effect=fake_run
            ), patch.dict(
                benchmark_rendering.os.environ,
                {
                    "OPENBUS_REFLECTION_MAX_FPS": "30",
                    "OPENBUS_AI_SPOTLIGHT_NEAR_METERS": "75",
                    "OPENBUS_AI_SPOTLIGHT_FAR_FRAMES": "24",
                },
            ):
                self.assertEqual(benchmark_rendering.run_benchmark(args), 0)

            with (output / "render_benchmark_frametimes.csv").open(
                newline="", encoding="utf-8-sig"
            ) as result_file:
                timing_rows = list(csv.DictReader(result_file))
            self.assertEqual(len(timing_rows), 1)
            self.assertEqual(timing_rows[0]["Status"], "Skipped")
            self.assertEqual(timing_rows[0]["SkipReason"], "framebuffer mismatch")
            self.assertEqual(timing_rows[0]["FrameCount"], "0")
            self.assertEqual(timing_rows[0]["AverageFrameTimeMs"], "")
            self.assertEqual(timing_rows[0]["P50FrameTimeMs"], "")
            self.assertEqual(timing_rows[0]["P90FrameTimeMs"], "")
            self.assertEqual(timing_rows[0]["P95FrameTimeMs"], "")
            self.assertEqual(timing_rows[0]["ReflectionMaxFps"], "25.0")
            self.assertEqual(timing_rows[0]["AdaptiveReflections"], "True")
            self.assertEqual(timing_rows[0]["TextureScale"], "0.5")
            self.assertEqual(timing_rows[0]["MaterialBatching"], "False")
            self.assertEqual(timing_rows[0]["ForceVehicleSpotlights"], "True")
            self.assertEqual(timing_rows[0]["TraceMinDurationUs"], "10")
            self.assertEqual(timing_rows[0]["ConfiguredAiVehicleCount"], "2")
            self.assertEqual(timing_rows[0]["AiBusConfig"], "Vehicles/test/ai.bus")
            self.assertEqual(timing_rows[0]["AiSpotlightNearMeters"], "75")
            self.assertEqual(timing_rows[0]["AiSpotlightFarFrames"], "24")
            with (output / "render_benchmark_runs.csv").open(
                newline="", encoding="utf-8-sig"
            ) as result_file:
                run_rows = list(csv.DictReader(result_file))
            self.assertEqual(run_rows[0]["TextureScale"], "0.5")
            self.assertEqual(run_rows[0]["MaterialBatching"], "False")
            self.assertEqual(run_rows[0]["ForceVehicleSpotlights"], "True")
            self.assertEqual(run_rows[0]["TraceMinDurationUs"], "10")
            self.assertEqual(run_rows[0]["ConfiguredAiVehicleCount"], "2")
            self.assertEqual(run_rows[0]["AiModelConfig"], "Vehicles/test/model.cfg")
            self.assertEqual(run_rows[0]["AiSpotlightNearMeters"], "75")

    def test_missing_phase_marker_is_reported(self):
        events = [self.make_event("Benchmark.measure", "benchmark", 0, 600)]
        events.extend(
            self.make_event(f"Benchmark.phase.{phase}", "benchmark", index * 100 + 10, 80)
            for index, phase in enumerate(benchmark_rendering.PHASES[:-1])
        )
        with tempfile.TemporaryDirectory() as directory:
            trace_path = Path(directory) / "trace.json"
            trace_path.write_text(json.dumps({"traceEvents": events}), encoding="utf-8")
            with self.assertRaisesRegex(RuntimeError, "dashboardInteraction"):
                benchmark_rendering.summarize_trace(
                    trace_path, "1920x1080", "1920x1080", 1
                )

    def test_frame_rows_correlate_scope_timings_and_resolution_match(self):
        events = [
            self.make_event("Benchmark.measure", "benchmark", 0, 500),
            self.make_event("Benchmark.phase.baseline", "benchmark", 10, 100),
            self.make_event("main", "frame", 20, 80),
            self.make_event("RenderLoop::draw", "frame", 25, 50),
            self.make_event(
                "RenderLoop::drawDiligentScene.opaquePasses", "render", 30, 15
            ),
        ]
        events.extend(
            self.make_event(f"Benchmark.phase.{phase}", "benchmark", 110 + index * 80, 70)
            for index, phase in enumerate(benchmark_rendering.PHASES[1:])
        )
        with tempfile.TemporaryDirectory() as directory:
            trace_path = Path(directory) / "trace.json"
            trace_path.write_text(json.dumps({"traceEvents": events}), encoding="utf-8")
            summary = benchmark_rendering.summarize_trace(
                trace_path, "1280x720", "1280x720", 1, "1280x720"
            )

        draw = next(
            row
            for row in summary.frame_rows
            if row["Phase"] == "baseline" and row["Scope"] == "RenderLoop::draw"
        )
        self.assertEqual(draw["Frame"], 1)
        self.assertEqual(draw["WallMs"], 0.05)
        self.assertTrue(draw["FramebufferMatchesRequested"])
        opaque = next(
            row
            for row in summary.frame_rows
            if row["Phase"] == "baseline"
            and row["Scope"] == "RenderLoop::drawDiligentScene.opaquePasses"
        )
        self.assertEqual(opaque["WallMs"], 0.015)

    def test_mismatched_framebuffer_is_flagged(self):
        events = [
            self.make_event("Benchmark.measure", "benchmark", 0, 500),
            self.make_event("Benchmark.phase.baseline", "benchmark", 10, 80),
        ]
        events.extend(
            self.make_event(f"Benchmark.phase.{phase}", "benchmark", 100 + index * 80, 70)
            for index, phase in enumerate(benchmark_rendering.PHASES[1:])
        )
        with tempfile.TemporaryDirectory() as directory:
            trace_path = Path(directory) / "trace.json"
            trace_path.write_text(json.dumps({"traceEvents": events}), encoding="utf-8")
            summary = benchmark_rendering.summarize_trace(
                trace_path, "3840x2160", "2564x1421", 1, "2564x1421"
            )

        self.assertFalse(summary.rows[0]["FramebufferMatchesRequested"])

    def test_phase_repeats_are_numbered_independently(self):
        events = [self.make_event("Benchmark.measure", "benchmark", 0, 1200)]
        events.extend(
            self.make_event("main", "frame", start, 20)
            for start in (20, 520)
        )
        events.extend(
            self.make_event(
                f"Benchmark.phase.{phase}",
                "benchmark",
                10 + (repeat * len(benchmark_rendering.PHASES) + index) * 100,
                60,
            )
            for repeat in range(2)
            for index, phase in enumerate(benchmark_rendering.PHASES)
        )
        with tempfile.TemporaryDirectory() as directory:
            trace_path = Path(directory) / "trace.json"
            trace_path.write_text(json.dumps({"traceEvents": events}), encoding="utf-8")
            summary = benchmark_rendering.summarize_trace(
                trace_path, "1920x1080", "1920x1080", 1
            )

        baseline_markers = [
            row
            for row in summary.rows
            if row["Phase"] == "baseline" and row["Scope"] == "Benchmark.phase.baseline"
        ]
        self.assertEqual(summary.phase_repeat_count, 2)
        self.assertEqual([row["PhaseRepeat"] for row in baseline_markers], [1, 2])
        baseline_frames = [row for row in summary.frame_rows if row["Phase"] == "baseline"]
        self.assertEqual([row["PhaseRepeat"] for row in baseline_frames], [1, 2])

    def test_repeated_run_default_is_five(self):
        args = benchmark_rendering.build_parser().parse_args([])
        self.assertEqual(args.runs, 5)
        self.assertEqual(args.phase_frames, 120)
        self.assertEqual(args.phase_repeats, 2)
        self.assertEqual(args.reflection_size, 1024)
        self.assertEqual(args.reflection_interval, 1)
        self.assertEqual(args.texture_scale, 1.0)
        self.assertTrue(args.material_batching)
        self.assertFalse(args.force_vehicle_spotlights)
        self.assertEqual(args.trace_min_duration_us, 1)

    def test_vehicle_spotlight_and_trace_size_options(self):
        args = benchmark_rendering.build_parser().parse_args(
            ["--force-vehicle-spotlights", "--trace-min-duration-us", "10"]
        )
        self.assertTrue(args.force_vehicle_spotlights)
        self.assertEqual(args.trace_min_duration_us, 10)
        with self.assertRaises(SystemExit):
            benchmark_rendering.build_parser().parse_args(["--trace-min-duration-us", "0"])

    def test_explicit_ai_vehicle_configuration_requires_both_paths_and_valid_count(self):
        args = benchmark_rendering.build_parser().parse_args(["--ai-bus-config", "Vehicles/test/ai.bus"])
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            build = root / "build"
            build.mkdir()
            (build / "OpenBus.exe").touch()
            (build / "CMakeCache.txt").write_text(
                "OPENBUS_ENABLE_PERF_TRACE:BOOL=ON\n", encoding="utf-8"
            )
            with patch.object(benchmark_rendering, "EXECUTABLE", build / "OpenBus.exe"), patch.object(
                benchmark_rendering, "CACHE_FILE", build / "CMakeCache.txt"
            ), patch.object(benchmark_rendering, "BUILD_DIR", build):
                with self.assertRaisesRegex(ValueError, "must be provided together"):
                    benchmark_rendering.run_benchmark(args)
                invalid_count_args = benchmark_rendering.build_parser().parse_args(
                    [
                        "--ai-bus-config",
                        "Vehicles/test/ai.bus",
                        "--ai-model-config",
                        "Vehicles/test/model.cfg",
                        "--ai-count",
                        "201",
                    ]
                )
                with self.assertRaisesRegex(ValueError, "between 1 and 200"):
                    benchmark_rendering.run_benchmark(invalid_count_args)

if __name__ == "__main__":
    unittest.main()
