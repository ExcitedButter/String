import copy
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

from harness.event_log import (materialize_events, prepare_model_input, validate_observation,
                           validate_proposal, validate_pure_event)
from harness.io import digest, encoded, file_record


class EventLogTests(unittest.TestCase):
    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory(prefix="h4d-new-object-")
        self.root = Path(self.temporary.name)
        self.source = self.root / "sensor.bin"
        self.source.write_bytes(b"synthetic folded cup observation, not an old object answer")
        people = {
            "cup_wall": {"description": "foldable cup wall", "native_name": "sheet_9"},
            "paddle": {"description": "moving contact tool", "native_name": "tool_q"},
            "bench": {"description": "support surface", "native_name": "surface_2"},
        }

        def channel(values, members, unit="N", clock="force"):
            return {"definition": {"unit": unit, "participants": members,
                                    "meaning": "synthetic test quantity", "scope": members,
                                    "frame": "world", "clock": clock}, "values": values}

        self.packet = {
            "object_id": "folded-cup-β", "run_id": "trial-new-7", "participants": people,
            "action": {"tool_translation_m": [0.0, 0.1, 0.0]},
            "physics": {"sample_indices_inclusive": [10, 14],
                        "force_time_s": [7.0, 7.1, 7.2, 7.3, 7.4],
                        "state_time_s": [7.002, 7.102, 7.202, 7.302, 7.402],
                        "channels": {
                            "tool_load": channel([0, 1.5, None, 2.0, 0], ["cup_wall", "paddle"]),
                            "bench_load": channel([1, 1, 1, 1, 1], ["cup_wall", "bench"]),
                            "bench_duplicate": channel([1, 1, 1, 1, 1], ["bench"]),
                            "angle": channel([0.0, 0.1, 0.1, 0.2, 0.2], ["cup_wall"], "rad", "state"),
                            "unknown": channel([None] * 5, ["cup_wall"], None, None),
                        }},
            "provenance": {"data_kind": "synthetic_test", "epistemic": "model_predicted",
                           "sources": [file_record(self.source, "native_observation")]},
            "missing_data": ["Direct wall strain unavailable."],
            "coverage": {"sampled_only": True, "note": "No continuous-time claim."},
        }
        self.proposal = {"events": [self.selection(11, 13)],
                         "coverage_note": "One informative contact window.",
                         "omitted": [{"start_index": 10, "end_index": 10, "reason": "No change."}]}

    def tearDown(self):
        self.temporary.cleanup()

    @staticmethod
    def selection(start, end):
        return {"title": "candidate label", "observation": "tentative description",
                "why_record": "new relation to inspect", "why_window": "bounded transition",
                "start_index": start, "end_index": end, "participants": ["cup_wall", "paddle"],
                "evidence": [{"channel": "tool_load", "start_index": start, "end_index": end}]}

    def test_zero_events_is_valid_and_does_not_fabricate_a_log(self):
        proposal = {"events": [], "coverage_note": "No informative new relation.",
                    "omitted": [{"start_index": 10, "end_index": 14, "reason": "Redundant run."}]}
        report = validate_proposal(self.packet, proposal)
        self.assertEqual(report["event_count"], 0)
        self.assertFalse(report["semantic_validation"])
        self.assertEqual(materialize_events(self.packet, proposal), [])

    def test_materialization_retains_all_channels_and_independent_clocks(self):
        before = copy.deepcopy(self.packet)
        event = materialize_events(self.packet, self.proposal)[0]
        self.assertEqual(self.packet, before)
        self.assertEqual(event["physics"]["sample_indices_inclusive"], [11, 13])
        self.assertEqual(event["time_window_s"], [7.1, 7.3])
        self.assertEqual(event["relative_time_window_s"], [7.1 - 7.0, 7.3 - 7.0])
        self.assertEqual(event["physics"]["state_time_s"], [7.102, 7.202, 7.302])
        self.assertNotEqual(event["physics"]["force_time_s"], event["physics"]["state_time_s"])
        for name, channel in self.packet["physics"]["channels"].items():
            self.assertEqual(event["physics"]["channels"][name]["values"], channel["values"][1:4])
            self.assertEqual(event["physics"]["channels"][name]["definition"], channel["definition"])
        self.assertNotIn("bench", event["participants"])
        self.assertIn("bench", event["provenance"]["observation_participants"])
        self.assertEqual(event["provenance"]["observation_sha256"], digest(self.packet))
        self.assertEqual(event["provenance"]["selection"]["proposal_sha256"], digest(self.proposal))
        self.assertFalse(validate_pure_event(event)["semantic_validation"])
        event["action"]["tool_translation_m"][0] = 9
        self.assertEqual(self.packet, before)

    def test_overlap_is_allowed_but_duplicate_selection_is_not(self):
        self.proposal["events"].append(self.selection(12, 14))
        self.assertEqual(len(materialize_events(self.packet, self.proposal)), 2)
        duplicate = copy.deepcopy(self.proposal["events"][0])
        duplicate["participants"].reverse()
        duplicate["title"] = "a different title does not create a distinct event"
        self.proposal["events"].append(duplicate)
        with self.assertRaisesRegex(ValueError, "Duplicate event"):
            validate_proposal(self.packet, self.proposal)

    def test_event_identity_binds_complete_log_and_selection_provenance(self):
        first = materialize_events(self.packet, self.proposal)[0]
        self.assertEqual(first, materialize_events(self.packet, self.proposal)[0])
        self.proposal["events"][0]["observation"] = "a different proposed interpretation"
        second = materialize_events(self.packet, self.proposal)[0]
        self.assertNotEqual(first["id"], second["id"])
        self.assertNotEqual(first["provenance"]["selection"], second["provenance"]["selection"])
        self.packet["physics"]["channels"]["tool_load"]["values"][1] = 1.6
        self.assertNotEqual(first["id"], materialize_events(self.packet, self.proposal)[0]["id"])

    def test_stale_event_identity_rejects_sample_type_action_and_source_changes(self):
        event = materialize_events(self.packet, self.proposal)[0]
        mutations = [
            lambda e: e["physics"]["channels"]["tool_load"]["values"].__setitem__(0, 999.0),
            lambda e: e["physics"]["channels"]["bench_load"]["values"].__setitem__(0, 1.0),
            lambda e: e["action"]["tool_translation_m"].__setitem__(0, 0.5),
            lambda e: e["provenance"]["sources"][0].__setitem__("role", "different_source_description"),
            lambda e: e["provenance"].__setitem__("data_kind", "different_observation_description"),
        ]
        for mutate in mutations:
            with self.subTest(mutate=mutate):
                changed = copy.deepcopy(event)
                mutate(changed)
                with self.assertRaisesRegex(ValueError, "complete canonical content"):
                    validate_pure_event(changed)

    def test_unknown_times_and_units_remain_unknown(self):
        self.packet["physics"]["force_time_s"] = None
        self.packet["physics"]["channels"]["angle"]["definition"]["unit"] = None
        event = materialize_events(self.packet, self.proposal)[0]
        self.assertEqual(event["time_window_s"], [None, None])
        self.assertEqual(event["relative_time_window_s"], [None, None])
        self.assertIsNone(event["physics"]["force_time_s"])
        validate_pure_event(event)
        self.packet["physics"]["force_time_s"] = [None, 7.1, None, 7.3, 7.4]
        event = materialize_events(self.packet, self.proposal)[0]
        self.assertEqual(event["time_window_s"], [7.1, 7.3])
        self.assertEqual(event["relative_time_window_s"], [None, None])

    def test_model_packet_is_lossless_deduplicated_and_excludes_prior_prose_paths(self):
        self.packet["prior_schemas"] = [{"secret_old_answer": "not model input"}]
        self.packet["observation"] = "old Event explanation"
        prepared = prepare_model_input(self.packet)
        self.assertNotIn(str(self.root), str(prepared))
        self.assertNotIn("prior_schemas", prepared)
        self.assertNotIn("old Event explanation", str(prepared))
        pool = prepared["sequence_pool"]

        def decode(ref):
            if ref is None:
                return None
            value = pool[ref["series_ref"]]
            return [value["value"]] * value["count"] if value["encoding"] == "constant" else value["values"]

        for key in ("force_time_s", "state_time_s"):
            self.assertEqual(encoded(decode(prepared["physics"][key])), encoded(self.packet["physics"][key]))
        for name, channel in prepared["physics"]["channels"].items():
            self.assertEqual(encoded(decode(channel["values"])), encoded(self.packet["physics"]["channels"][name]["values"]))
            self.assertEqual(channel["definition"], self.packet["physics"]["channels"][name]["definition"])
        channels = prepared["physics"]["channels"]
        self.assertEqual(channels["bench_load"]["values"], channels["bench_duplicate"]["values"])
        self.assertEqual(prepared["action"], self.packet["action"])
        self.assertEqual(prepared["missing_data"], self.packet["missing_data"])

    def test_numeric_representation_is_not_silently_normalized(self):
        self.packet["physics"]["channels"]["bench_duplicate"]["values"] = [1.0] * 5
        prepared = prepare_model_input(self.packet)
        channels = prepared["physics"]["channels"]
        self.assertNotEqual(channels["bench_load"]["values"], channels["bench_duplicate"]["values"])

    def test_optional_physical_source_and_entity_metadata_are_preserved(self):
        self.packet["participants"]["cup_wall"]["entity"] = "folded_cup"
        self.packet["physics"]["channels"]["angle"]["definition"]["source"] = "saved configuration and matching geometry"
        prepared = prepare_model_input(self.packet)
        event = materialize_events(self.packet, self.proposal)[0]
        self.assertEqual(prepared["participants"], self.packet["participants"])
        self.assertEqual(event["provenance"]["observation_participants"], self.packet["participants"])
        self.assertEqual(event["physics"]["channels"]["angle"]["definition"],
                         self.packet["physics"]["channels"]["angle"]["definition"])
        validate_pure_event(event)
        self.packet["participants"]["cup_wall"]["entity"] = []
        with self.assertRaises(ValueError):
            validate_observation(self.packet)

    def test_bad_observation_shapes_and_nonfinite_data_are_rejected(self):
        mutations = [
            lambda p: p["physics"]["channels"]["angle"]["values"].pop(),
            lambda p: p["physics"]["channels"]["angle"]["values"].__setitem__(0, float("nan")),
            lambda p: p["physics"]["channels"]["angle"]["values"].__setitem__(0, float("inf")),
            lambda p: p["physics"]["channels"]["angle"]["values"].__setitem__(0, True),
            lambda p: p["physics"]["channels"]["angle"]["definition"].pop("unit"),
            lambda p: p["physics"]["channels"]["angle"]["definition"].__setitem__("clock", "guessed"),
            lambda p: p["physics"]["channels"]["angle"]["definition"].__setitem__("participants", ["unknown"]),
            lambda p: p["physics"]["state_time_s"].__setitem__(1, 7.0),
            lambda p: p["physics"]["sample_indices_inclusive"].__setitem__(0, True),
            lambda p: p.__setitem__("new_unclassified_data", [1, 2]),
        ]
        for mutate in mutations:
            with self.subTest(mutate=mutate):
                packet = copy.deepcopy(self.packet)
                mutate(packet)
                with self.assertRaises(ValueError):
                    validate_observation(packet)

    def test_invalid_proposal_references_are_rejected(self):
        mutations = [
            lambda p: p["events"][0].__setitem__("start_index", 9),
            lambda p: p["events"][0].__setitem__("participants", ["not-in-catalog"]),
            lambda p: p["events"][0]["evidence"][0].__setitem__("channel", "unknown"),
            lambda p: p["events"][0]["evidence"][0].__setitem__("start_index", 10),
            lambda p: p["events"][0]["evidence"].__setitem__(0, {"channel": "tool_load", "start_index": 12, "end_index": 12}),
            lambda p: p["events"][0].__setitem__("evidence", []),
            lambda p: p["events"][0]["evidence"].append(copy.deepcopy(p["events"][0]["evidence"][0])),
        ]
        for mutate in mutations:
            with self.subTest(mutate=mutate):
                proposal = copy.deepcopy(self.proposal)
                mutate(proposal)
                with self.assertRaises(ValueError):
                    validate_proposal(self.packet, proposal)

    def test_bad_provenance_cannot_bypass_validation(self):
        mutations = [
            lambda p: p["provenance"].__setitem__("sources", {}),
            lambda p: p["provenance"].__setitem__("sources", []),
            lambda p: p["provenance"].__setitem__("epistemic", []),
            lambda p: p["provenance"]["sources"][0].__setitem__("bytes", True),
            lambda p: p["provenance"]["sources"][0].__setitem__("sha256", "fabricated"),
            lambda p: p["provenance"]["sources"][0].__setitem__("sha256", "0" * 64),
            lambda p: p["provenance"]["sources"][0].__setitem__("path", str(self.root / "missing")),
        ]
        for mutate in mutations:
            with self.subTest(mutate=mutate):
                packet = copy.deepcopy(self.packet)
                mutate(packet)
                with self.assertRaises(ValueError):
                    validate_observation(packet)
        self.source.write_bytes(b"changed raw observation")
        with self.assertRaisesRegex(ValueError, "identity changed"):
            materialize_events(self.packet, self.proposal)

    def test_pure_event_rejects_interpretations_bad_times_and_bad_hashes(self):
        event = materialize_events(self.packet, self.proposal)[0]
        self.assertNotIn("tentative description", str(event))
        mutations = [
            lambda e: e.__setitem__("claim", "success"),
            lambda e: e["coverage"].__setitem__("pass", True),
            lambda e: e["provenance"]["selection"].__setitem__("why_record", "not a log fact"),
            lambda e: e["time_window_s"].__setitem__(0, 7.102),
            lambda e: e["relative_time_window_s"].__setitem__(0, 0),
            lambda e: e["physics"]["state_time_s"].pop(),
            lambda e: e.__setitem__("id", "forged"),
            lambda e: e["provenance"].__setitem__("observation_sha256", "bad"),
            lambda e: e["provenance"]["sources"][0].__setitem__("bytes", 999),
        ]
        for mutate in mutations:
            with self.subTest(mutate=mutate):
                changed = copy.deepcopy(event)
                mutate(changed)
                with self.assertRaises(ValueError):
                    validate_pure_event(changed)

    def test_source_cache_reuses_hash_and_rechecks_changed_files(self):
        event = materialize_events(self.packet, self.proposal)[0]
        cache = {}
        with patch("harness.event_log.file_record", wraps=file_record) as hasher:
            validate_pure_event(event, verified=cache)
            validate_pure_event(event, verified=cache)
            self.assertEqual(hasher.call_count, 1)
            original = self.source.read_bytes()
            self.source.write_bytes(b"x" * len(original))
            with self.assertRaises(ValueError):
                validate_pure_event(event, verified=cache)
            self.assertEqual(hasher.call_count, 2)

    def test_untrusted_cache_entry_does_not_skip_hash_check(self):
        event = materialize_events(self.packet, self.proposal)[0]
        record = event["provenance"]["sources"][0]
        cache = {(record["path"], record["sha256"], record["bytes"]): True}
        self.source.write_bytes(b"changed")
        with self.assertRaises(ValueError):
            validate_pure_event(event, verified=cache)

    def test_workspace_set_cache_avoids_repeated_source_hashing(self):
        event = materialize_events(self.packet, self.proposal)[0]
        cache = set()
        with patch("harness.event_log.file_record", wraps=file_record) as hasher:
            validate_pure_event(event, verified=cache)
            validate_pure_event(event, verified=cache)
            self.assertEqual(hasher.call_count, 1)


if __name__ == "__main__":
    unittest.main()
