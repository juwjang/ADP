"""L01–L11 and F01–F06 exercise the offline contract with synthetic clock ticks."""
import csv
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

import timing_analyze as timing
from timing import summarize as step5_summary

MIXED = Path(__file__).resolve().parent/"fixtures"/"mixed"
DOMAIN = "steady:test/boot"
PERIOD = 200_000_000


def callback(i, elapsed=1, published=True):
    start = PERIOD*i
    return dict(run_id="test", callback_id=i, cb_start_ns=start,
                publish_begin_ns=start if published else "",
                publish_end_ns=start+elapsed if published else "",
                cb_end_ns=start+elapsed, published=int(published),
                outcome="published_normal" if published else "unknown_skip", reason="test")


def write_csv(path, fields, rows):
    with path.open("w", newline="") as file:
        writer = csv.DictWriter(file, fieldnames=fields)
        writer.writeheader()
        writer.writerows(rows)


class TimingTest(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)

    def native(self, rows, events=(), folder="run", **metadata):
        path = self.root/folder
        path.mkdir(exist_ok=True)
        meta = dict(schema_version=1, run_id="test", clock_domain=DOMAIN, config_id="fixture",
                    callback_count=len(rows), log_dropped_count=0, writer_status="finalized", termination="completed",
                    input_counts={k: sum(e["kind"] == k for e in events) for k in timing.INPUTS})
        meta.update(metadata)
        (path/"run_metadata.json").write_text(json.dumps(meta))
        fields = dict.fromkeys(callback(1))
        for row in rows:
            fields.update(dict.fromkeys(row))
        write_csv(path/"callback_timing.csv", fields, rows)
        fields = dict.fromkeys(("run_id", "kind", "received_seq", "ingress_ns", "clock_domain", "accepted"))
        for event in events:
            fields.update(dict.fromkeys(event))
        write_csv(path/"input_events.csv", fields, events)
        return timing.analyze(path)

    def scopes(self, result):
        self.assertEqual(result["errors"], [])
        return result["scopes"]

    def test_L01_zero_one_many(self):
        empty = self.scopes(self.native([]))["all"]
        self.assertIsNone(empty["unpublished_pct"])
        for count in (0, 1, 3):
            rows = [callback(i, published=(i <= count)) for i in range(1, 5)]
            out = self.scopes(self.native(rows))["all"]
            self.assertEqual(out["unpublished"], 4-count)
            self.assertEqual(out["publish_hz"], 5 if count == 3 else None)
            self.assertEqual(out["metrics"]["publish_interval"]["n"], max(0, count-1))

    def test_L02_strict_deadline(self):
        data = [24_999_999, 25_000_000, 25_000_001]
        rows = [callback(i, ns) for i, ns in enumerate(data, 1)]
        stat = self.scopes(self.native(rows))["all"]["metrics"]["callback_to_publish"]
        self.assertEqual((stat["over_25ms"], stat["longest_over_25"], stat["over_25_pct"]), (1, 1, 33.333333))

    def test_L03_nearest_rank(self):
        rows = [callback(i, i*1_000_000) for i in range(1, 101)]
        stat = self.scopes(self.native(rows))["all"]["metrics"]["publish_call"]
        self.assertEqual([stat[key] for key in ("n", "mean_ms", "p50_ms", "p95_ms", "p99_ms", "max_ms")],
                         [100, 50.5, 50, 95, 99, 100])

    def test_L04_outcomes_and_denominators(self):
        out = self.scopes(timing.analyze(MIXED))["all"]
        self.assertEqual((out["callbacks"], out["published"], out["unpublished_pct"]), (6, 3, 50))
        self.assertEqual(out["outcomes"], dict(skipped_not_ready=1, published_normal=2, published_stop=1,
                                               publish_error=1, exception=1))
        self.assertEqual(out["reasons"]["stale_pose"], 1)
        metrics = out["metrics"]
        self.assertEqual([metrics[key]["n"] for key in ("callback", "publish_call", "core", "step",
                          "timer_interval", "publish_interval", "pose_age", "pose_ingress_to_publish")],
                         [6, 3, 5, 2, 5, 2, 4, 3])
        self.assertEqual(metrics["callback_to_publish"]["longest_over_25"], 2)
        self.assertEqual(metrics["publish_interval"]["longest_over_25"], 2)
        after_publish = callback(1) | dict(outcome="exception", reason="observer", publish_error=0)
        self.assertEqual(self.scopes(self.native([after_publish]))["all"]["published"], 1)

    def test_L05_blank_optional(self):
        rows = [callback(1, published=False), callback(2, published=False)]
        rows[1]["cb_end_ns"] = ""
        out = self.scopes(self.native(rows))["all"]
        self.assertEqual(out["metrics"]["publish_call"], {"n": 0, "status": "unavailable"})
        self.assertEqual(out["metrics"]["callback"]["n"], 1)
        self.assertEqual(out["unpublished"], 2)

    def test_L06_invalid_timestamps_ids_and_references(self):
        bad = [dict(cb_start_ns="NaN"), dict(cb_end_ns=0), dict(cb_start_ns=-1), dict(callback_id=0),
               dict(core_start_ns=200000000), dict(pose_seq=9), dict(publish_end_ns=""),
               dict(step_start_ns=200000003, step_end_ns=200000002)]
        for change in bad:
            with self.subTest(change=change):
                result = self.native([callback(1) | change])
                self.assertEqual(result["integrity"], "incomplete")
                self.assertNotIn("scopes", result)
        for ids in ([2, 1], [1, 1]):
            self.assertTrue(self.native([callback(i) for i in ids])["errors"])
        event = dict(run_id="test", kind="pose", received_seq=1, ingress_ns=0, accepted=0, clock_domain=DOMAIN)
        self.assertTrue(self.native([callback(1) | dict(pose_seq=1)], [event])["errors"])
        self.assertTrue(self.native([], [event, event])["errors"])

    def test_L07_multi_run_cli(self):
        for name, age in (("a", 20), ("b", 70)):
            event = dict(run_id=name, kind="pose", received_seq=1, ingress_ns=PERIOD-age,
                         clock_domain=DOMAIN, accepted=1)
            self.native([callback(1, 30_000_000) | dict(run_id=name, pose_seq=1)], [event], folder=name, run_id=name)
        command = [sys.executable, "-B", timing.__file__, str(self.root/"a"), str(self.root/"b"),
                   "--out", str(self.root/"out")]
        subprocess.run(command, check=True)
        report = json.loads((self.root/"out"/"summary.json").read_text())
        self.assertEqual(len(report), 2)
        for result in report:
            out = self.scopes(result)["all"]
            age = {"a": 20, "b": 70}[result["run_id"]]
            self.assertEqual(out["metrics"]["pose_age"]["mean_ms"], age/1e6)
            self.assertEqual(out["metrics"]["timer_interval"]["n"], 0)
            self.assertIsNone(out["publish_hz"])
            self.assertEqual(out["metrics"]["publish_interval"]["n"], 0)
            self.assertEqual(out["metrics"]["callback"]["longest_over_25"], 1)
        with (self.root/"out"/"summary.csv").open() as file:
            rows = list(csv.DictReader(file))
        self.assertEqual([r["value"] for r in rows if r["scope"] == "all" and
                          r["field"] == "metrics.callback.n"], ["1", "1"])
        self.assertNotEqual(subprocess.run(command, capture_output=True).returncode, 0)

    def test_L08_warmup_counts_successes(self):
        rows = [callback(1, published=False)] + [callback(i) for i in range(2, 102)]
        rows += [callback(102, published=False), callback(103)]
        for last, warm, steady in [(100, 100, 0), (101, 101, 0), (102, 101, 1), (103, 101, 2)]:
            result = self.scopes(self.native(rows[:last]))
            self.assertEqual((result["warmup"]["callbacks"], result["steady"]["callbacks"]), (warm, steady))
        self.assertEqual(result["steady"]["unpublished"], 1)
        self.assertEqual(result["steady"]["metrics"]["publish_interval"]["n"], 0)

    def test_L09_integrity_gap_overflow_truncation(self):
        result = self.native([callback(2), callback(4)], callback_count=5, log_dropped_count=3)
        self.assertEqual((result["observed_rows"], result["missing_callbacks"], result["log_dropped_count"]),
                         (2, 3, 3))
        self.assertNotIn("scopes", result)
        self.assertTrue(self.native([callback(1)], callback_count=2)["errors"])
        self.assertTrue(self.native([callback(1)], log_dropped_count=1)["errors"])
        self.assertEqual(result["missing_id_ranges"], [[1, 1], [3, 3], [5, 5]])
        self.assertTrue(self.native([], termination="writer_error")["errors"])
        self.assertTrue(self.native([], input_counts=dict.fromkeys(timing.INPUTS, 1))["errors"])
        path = self.root/"run"
        (path/"input_events.csv").unlink()
        self.assertTrue(timing.analyze(path)["errors"])
        empty = self.scopes(self.native([], termination="setup_error"))
        self.assertEqual(empty["all"]["callbacks"], 0)

    def test_L10_legacy_trace_and_recorder(self):
        for name, raw in [("trace", "t,steer,speed,stop,callback_ms\n0,0,1,0,26\n1,0,0,1,25\n"),
                          ("events", "event,receive_monotonic_ns\nodom,2\ndrive,3\ndrive,25000003\n")]:
            path = self.root/(name+".csv")
            path.write_text(raw)
            result = timing.analyze(path)
            self.assertEqual(result["legacy"], step5_summary(path, 100))
            self.assertEqual(result["integrity"], "legacy_partial")
        self.assertEqual(result["legacy"]["all"]["drive_receive_ns_hz"], 40)
        path.write_text("event,receive_monotonic_ns\n")
        self.assertEqual(timing.analyze(path)["legacy"], {"drive_receipts": 0})
        path.write_text("cb_start_ns,drive_publish_ns,ready_ns\n2,4,1\n12,14,11\n")
        self.assertTrue(timing.analyze(path)["errors"])
        self.assertEqual(timing.analyze(path, DOMAIN)["legacy"], step5_summary(path, 100))
        path.write_text("cb_start_ns,drive_publish_ns,ready_clock_domain,ready_ns\n2,4,ros:sim,1\n")
        self.assertTrue(timing.analyze(path, DOMAIN)["errors"])
        path.write_text("event,receive_monotonic_ns,clock_domain\ndrive,1,host1\ndrive,2,host2\n")
        self.assertTrue(timing.analyze(path)["errors"])

    def test_L11_clock_domain(self):
        row = callback(1) | dict(pose_seq=1)
        event = dict(run_id="test", kind="pose", received_seq=1, ingress_ns=1, accepted=1,
                     clock_domain="steady:another-boot", header_clock_domain="ros:sim", header_stamp_ns=10)
        result = self.native([row], [event])
        metrics = self.scopes(result)["all"]["metrics"]
        self.assertEqual([metrics[k]["n"] for k in ("pose_age", "pose_ingress_to_publish",
                                                     "pose_header_to_publish")], [0, 0, 0])
        self.assertEqual(len(result["warnings"]), 2)
        event.update(clock_domain=DOMAIN, header_clock_domain=DOMAIN, header_stamp_ns=0)
        metrics = self.scopes(self.native([row], [event]))["all"]["metrics"]
        self.assertEqual((metrics["pose_age"]["n"], metrics["pose_header_to_publish"]["n"]), (1, 0))
        event.update(header_stamp_ns=1)
        stat = self.scopes(self.native([row], [event]))["all"]["metrics"]["pose_header_to_publish"]
        self.assertEqual(stat["mean_ms"], 200)
        self.assertTrue(self.native([row | dict(clock_domain="ros:sim")], [event])["errors"])

    def assert_incomplete(self, report, count):
        self.assertEqual(report["integrity"], "incomplete")
        self.assertEqual(report["observed_rows"], count)
        self.assertTrue(report["errors"])
        self.assertNotIn("scopes", report)
        self.assertNotIn("legacy", report)

    def test_F01_legacy_run_identity(self):
        path = self.root/"legacy.csv"
        for fields, base in [
            (("event", "receive_monotonic_ns"), [("drive", 100), ("drive", 25_000_100)]),
            (("callback_ms", "cb_start_ns"), [(26, 100), (25, 25_000_100)]),
        ]:
            for ids in (("a", "b"), ("a", ""), (" ", "b"), ("a", "a"), ("", "")):
                with self.subTest(fields=fields, ids=ids):
                    rows = [dict(zip(fields, data), run_id=rid) for data, rid in zip(base, ids)]
                    write_csv(path, ("run_id", *fields), rows)
                    report = timing.analyze(path)
                    if ids[0] != ids[1]:
                        self.assert_incomplete(report, 2)
                    else:
                        self.assertEqual(report["run_id"], ids[0] or "legacy")
                        self.assertEqual(report["legacy"]["all"]["rows"], 2)

    def test_F02_writer_and_execution_states(self):
        for status in ("in_progress", "unfinalized", "writer_error", "other"):
            with self.subTest(writer_status=status):
                report = self.native([callback(1)], writer_status=status)
                self.assert_incomplete(report, 1)
                self.assertEqual(report["writer_status"], status)
        for termination in ("in_progress", "unfinalized", "writer_error", "other"):
            with self.subTest(termination=termination):
                self.assert_incomplete(self.native([callback(1)], termination=termination), 1)
        for termination, rows in (("setup_error", []), ("completed", []), ("run_error", [callback(1)])):
            with self.subTest(termination=termination):
                report = self.native(rows, termination=termination)
                self.assertEqual(report["integrity"], "ok")
                self.assertEqual(report["writer_status"], "finalized")
                self.assertEqual(report["termination"], termination)
                self.assertEqual(self.scopes(report)["all"]["callbacks"], len(rows))
        corrupt = self.native([callback(1)], callback_count=2)
        self.assert_incomplete(corrupt, 1)
        self.assertEqual(corrupt["missing_callbacks"], 1)

    def test_F02_missing_final_metadata(self):
        self.native([callback(1)])
        folder = self.root/"run"
        path = folder/"run_metadata.json"
        original = json.loads(path.read_text())
        for key in ("writer_status", "termination", "callback_count", "input_counts", "log_dropped_count"):
            with self.subTest(missing=key):
                path.write_text(json.dumps({k: v for k, v in original.items() if k != key}))
                self.assert_incomplete(timing.analyze(folder), 1)
        path.unlink()
        self.assert_incomplete(timing.analyze(folder), 1)
        path.write_text(json.dumps(original | {"writer_status": "in_progress"}))
        with (folder/"callback_timing.csv").open("a") as file:
            file.write("test,2,")
        report = timing.analyze(folder)
        self.assert_incomplete(report, 1)
        self.assertEqual(report["writer_status"], "in_progress")
        self.assertEqual((report["callback_count"], report["log_dropped_count"]), (1, 0))
        self.assertIn("row width", " ".join(report["errors"]))

    def test_F03_snapshot_causality(self):
        row = callback(1) | dict(cb_start_ns=100, publish_begin_ns=105, publish_end_ns=110,
                                 cb_end_ns=111, pose_seq=1)
        event = dict(run_id="test", kind="pose", received_seq=1, ingress_ns=90, accepted=1,
                     clock_domain="steady:other", header_clock_domain=DOMAIN, header_stamp_ns=109)
        self.assert_incomplete(self.native([row], [event]), 1)
        skipped = row | dict(published=0, outcome="unknown_skip", publish_begin_ns="", publish_end_ns="")
        self.assert_incomplete(self.native([skipped], [event]), 1)
        for ingress_domain, header, expected in ((DOMAIN, 91, None), (DOMAIN, 90, 20),
                                                  ("steady:other", 100, 10)):
            with self.subTest(domain=ingress_domain, header=header):
                result = self.native([row], [event | dict(clock_domain=ingress_domain, header_stamp_ns=header)])
                if expected is None:
                    self.assert_incomplete(result, 1)
                else:
                    stat = self.scopes(result)["all"]["metrics"]["pose_header_to_publish"]
                    self.assertEqual((stat["n"], stat["mean_ms"]), (1, expected/1e6))

    def test_F03_unobservable_header(self):
        row = callback(1) | dict(pose_seq=1)
        for stamp, clock in (("", DOMAIN), (0, DOMAIN), ("NaN", DOMAIN), (-1, DOMAIN),
                             (2**63, DOMAIN), (23, ""), (23, "ros:sim")):
            with self.subTest(stamp=stamp, clock=clock):
                event = dict(run_id="test", kind="pose", received_seq=1, ingress_ns=40, accepted=1,
                             clock_domain=DOMAIN, header_clock_domain=clock, header_stamp_ns=stamp)
                result = self.native([row], [event])
                metrics = self.scopes(result)["all"]["metrics"]
                self.assertEqual(metrics["pose_header_to_publish"], {"n": 0, "status": "unavailable"})
                self.assertEqual(metrics["pose_ingress_to_publish"]["n"], 1)

    def test_F04_bom_metrics(self):
        for name, raw in (("events", "event,receive_monotonic_ns\ndrive,100\nodom,200\ndrive,25000100\n"),
                          ("profile", "callback_ms,t\n26,1\n25,2\n")):
            path = self.root/(name+".csv")
            path.write_text(raw, encoding="utf-8")
            expected = step5_summary(path, 100)
            for enc in ("utf-8-sig", "utf-8"):
                with self.subTest(file=name, encoding=enc):
                    path.write_text(raw, encoding=enc)
                    report = timing.analyze(path)
                    self.assertEqual(report["integrity"], "legacy_partial")
                    data = report["legacy"]["all"]
                    self.assertEqual(data["rows"], 2)
                    if name == "events":
                        stat = data.get("drive_receive_ns_interval", {})
                        self.assertEqual((stat.get("n"), stat.get("mean_ms"), data.get("drive_receive_ns_hz")),
                                         (1, 25.0, 40.0))
                    else:
                        stat = data.get("callback_through_bookkeeping", {})
                        self.assertEqual([stat.get(k) for k in ("n", "mean_ms", "p50_ms", "p99_ms", "over_25ms")],
                                         [2, 25.5, 25.0, 26.0, 1])
                    self.assertEqual(report["legacy"], expected)

    def test_F05_duplicate_run_id_cli(self):
        for folder in ("a", "b"):
            self.native([callback(1)], folder=folder)
        self.native([callback(1) | dict(run_id="unique")], folder="c", run_id="unique")
        output = self.root/"batch"
        command = [sys.executable, "-B", timing.__file__, *(self.root/k for k in ("a", "b", "c")), "--out", output]
        result = subprocess.run(command)
        self.assertEqual(result.returncode, 1)
        first, second, unique = json.loads((output/"summary.json").read_text())
        for report in (first, second):
            self.assert_incomplete(report, 1)
            self.assertIn("duplicate run_id", " ".join(report["errors"]))
        self.assertEqual(self.scopes(unique)["all"]["callbacks"], 1)
        with (output/"summary.csv").open() as file:
            for row in csv.DictReader(file):
                if row["run_id"] == "test":
                    self.assertEqual((row["scope"], row["integrity"]), ("run", "incomplete"))

    def test_F06_publish_failure_and_post_return_exception(self):
        failure = callback(1, published=False) | dict(outcome="exception", publish_error=1)
        self.assert_incomplete(self.native([failure]), 1)
        attempted = failure | dict(publish_begin_ns=PERIOD)
        for outcome in ("exception", "publish_error"):
            row = attempted | dict(outcome=outcome)
            out = self.scopes(self.native([row]))["all"]
            self.assertEqual((out["published"], out["metrics"]["publish_call"]["n"]), (0, 0))
            for change in (dict(publish_end_ns=PERIOD), dict(published=1), dict(publish_error=0),
                           dict(bookkeeping_end_ns=PERIOD)):
                with self.subTest(outcome=outcome, change=change):
                    self.assert_incomplete(self.native([row | change]), 1)
        post = callback(1) | dict(outcome="exception", reason="bookkeeping", publish_error=0)
        out = self.scopes(self.native([post]))["all"]
        self.assertEqual((out["published"], out["metrics"]["publish_call"]["n"]), (1, 1))
        self.assert_incomplete(self.native([post | dict(publish_error=1)]), 1)


if __name__ == "__main__":
    unittest.main()
