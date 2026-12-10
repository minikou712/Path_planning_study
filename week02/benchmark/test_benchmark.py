import unittest

from week02.benchmark.compare_planners import format_report, run_benchmark
from week02.benchmark_map import BENCHMARK_GRID, segment_is_free


class BenchmarkTests(unittest.TestCase):
    def test_run_benchmark_compares_all_three_planners(self):
        report = run_benchmark(seeds=(0, 1, 2), rrt_max_iter=900)
        names = [summary.name for summary in report.summaries]
        self.assertEqual(names, ["A*", "Theta*", "RRT*"])

        by_name = {s.name: s for s in report.summaries}
        self.assertEqual(by_name["A*"].success_rate, 1.0)
        self.assertEqual(by_name["Theta*"].success_rate, 1.0)
        self.assertGreater(by_name["RRT*"].success_rate, 0.0)
        self.assertLess(by_name["Theta*"].mean_length_m, by_name["A*"].mean_length_m)

        for summary in report.summaries:
            self.assertIsNotNone(summary.best_path)
            for a, b in zip(summary.best_path, summary.best_path[1:]):
                self.assertTrue(segment_is_free(a, b, BENCHMARK_GRID, clearance_margin=0.0))

    def test_format_report_includes_required_acceptance_metadata(self):
        report = run_benchmark(seeds=(0, 1), rrt_max_iter=600)
        text = format_report(report)
        self.assertIn("20x20", text)
        self.assertIn("1.0 m", text)
        self.assertIn("(0, 1)", text)
        self.assertIn("perf_counter", text)
        self.assertIn("A*", text)
        self.assertIn("Theta*", text)
        self.assertIn("RRT*", text)
