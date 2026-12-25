"""Object-independent observation checks and pure physical Event materialization.

These functions neither call a model nor write files. Structural/source checks do
not establish the truth of proposal prose or validate a physical interpretation.
Relative Event time is measured from the input observation's first force sample;
an unknown time or unit stays null. Relative source paths use the caller's cwd.
"""
import copy
import math
from pathlib import Path
import re

from .io import digest, encoded, file_record


LOG_VERSION = "pure_physical_event/v1"
_CORE = {"object_id", "run_id", "participants", "action", "physics", "provenance",
         "missing_data", "coverage"}
# Only explicitly identified old explanatory fields may be omitted from a model
# packet. Unknown fields are rejected, rather than guessed to be expendable data.
_OLD_EXPLANATIONS = {"title", "label", "statement", "observation", "why_record",
                     "why_window", "segmentation_reason", "numerical_evidence",
                     "evidence", "claims", "prior_events", "prior_schemas", "schemas"}
_FORBIDDEN = {"claim", "claims", "pass", "passed", "verdict", "title", "label",
              "observation", "why_record", "why_window", "evidence",
              "segmentation_reason", "numerical_evidence"}
_PROVENANCE = {"data_kind", "epistemic", "sources"}
_EVENT_PROVENANCE = {"observation_sha256", "observation_participants", "selection",
                     "observation_sample_indices_inclusive", "force_time_origin_s"}
_HASH = re.compile(r"[0-9a-f]{64}\Z")
_VERIFIED = object()


def _keys(value, required, where, optional=()):
    if not isinstance(value, dict):
        raise ValueError(where + " must be an object")
    missing = set(required) - value.keys()
    extra = value.keys() - set(required) - set(optional)
    if missing or extra:
        raise ValueError(f"{where}: missing {sorted(missing)}, unsupported {sorted(extra)}")


def _text(value, where, nullable=False):
    if nullable and value is None:
        return
    if not isinstance(value, str) or not value.strip():
        raise ValueError(where + " must be a nonempty string")


def _number(value, where, nullable=False):
    if nullable and value is None:
        return
    if (isinstance(value, bool) or not isinstance(value, (int, float)) or
            isinstance(value, float) and not math.isfinite(value)):
        raise ValueError(where + " must be a finite number" + (" or null" if nullable else ""))


def _index(value, where):
    if isinstance(value, bool) or not isinstance(value, int) or value < 0:
        raise ValueError(where + " must be a nonnegative integer")


def _window(value, where, containing=None):
    if not isinstance(value, list) or len(value) != 2:
        raise ValueError(where + " must be [start, end]")
    for item in value:
        _index(item, where)
    a, b = value
    if a > b or containing is not None and not (containing[0] <= a <= b <= containing[1]):
        raise ValueError(where + " is outside its containing window")
    return a, b


def _strings(value, where):
    if not isinstance(value, list):
        raise ValueError(where + " must be a list")
    for item in value:
        _text(item, where)


def _members(value, catalog, where, nonempty=False):
    _strings(value, where)
    if len(set(value)) != len(value) or any(item not in catalog for item in value):
        raise ValueError(where + " contains duplicate or unknown participants")
    if nonempty and not value:
        raise ValueError(where + " cannot be empty")


def _catalog(value):
    if not isinstance(value, dict) or not value:
        raise ValueError("participants must be a nonempty catalog")
    for key, item in value.items():
        _text(key, "participant ID")
        _keys(item, {"description", "native_name"}, "participant " + key, optional={"entity"})
        _text(item["description"], "participant description", nullable=True)
        _text(item["native_name"], "participant native_name", nullable=True)
        if "entity" in item:
            _text(item["entity"], "participant entity", nullable=True)


def _no_claims(value, where):
    if isinstance(value, dict):
        for key, item in value.items():
            if key.lower() in _FORBIDDEN:
                raise ValueError(where + " contains explanatory/acceptance field " + key)
            _no_claims(item, where + "." + key)
    elif isinstance(value, list):
        for item in value:
            _no_claims(item, where)


def _series(value, count, where, clock=False):
    if clock and value is None:
        return
    if not isinstance(value, list) or len(value) != count:
        raise ValueError(where + " has the wrong sample length")
    previous = None
    for item in value:
        _number(item, where, nullable=True)
        if clock and item is not None:
            if previous is not None and item <= previous:
                raise ValueError(where + " must increase at known samples")
            previous = item


def _physics(value, catalog):
    _keys(value, {"sample_indices_inclusive", "force_time_s", "state_time_s", "channels"}, "physics")
    a, b = _window(value["sample_indices_inclusive"], "physics indices")
    count = b - a + 1
    for clock in ("force_time_s", "state_time_s"):
        _series(value[clock], count, clock, clock=True)
    channels = value["channels"]
    if not isinstance(channels, dict) or not channels:
        raise ValueError("physics.channels must be a nonempty object")
    for name, channel in channels.items():
        _text(name, "channel name")
        _keys(channel, {"definition", "values"}, "channel " + name)
        definition = channel["definition"]
        _keys(definition, {"unit", "participants", "meaning", "scope", "frame", "clock"},
              "definition " + name, optional={"source"})
        _text(definition["unit"], "channel unit", nullable=True)
        _text(definition["meaning"], "channel meaning")
        if "source" in definition:
            _text(definition["source"], "channel source", nullable=True)
        _members(definition["participants"], catalog, "channel participants")
        for key in ("scope", "frame"):
            if definition[key] is not None and not isinstance(definition[key], (str, dict, list)):
                raise ValueError("channel " + key + " must be descriptive data or null")
        if definition["clock"] not in ("force", "state", None):
            raise ValueError("channel clock must be force, state or null")
        _series(channel["values"], count, name)
    return count


def _stat_signature(path):
    value = path.stat()
    return (value.st_dev, value.st_ino, value.st_size, value.st_mtime_ns, value.st_ctime_ns)


def _sources(records, verify, verified=None):
    if not isinstance(records, list) or not records:
        raise ValueError("provenance.sources must be a nonempty list")
    if verified is not None and not isinstance(verified, (dict, set)):
        raise ValueError("verified must be a caller-owned dictionary or set")
    cache = {} if verified is None else verified
    for record in records:
        _keys(record, {"path", "bytes", "sha256", "role"}, "source record")
        _text(record["path"], "source path")
        _text(record["role"], "source role")
        _index(record["bytes"], "source bytes")
        if not isinstance(record["sha256"], str) or not _HASH.fullmatch(record["sha256"]):
            raise ValueError("source sha256 must be a lowercase SHA-256 digest")
        if not verify:
            continue
        try:
            path = Path(record["path"]).resolve(strict=True)
            signature = _stat_signature(path)
            key = (str(path), record["sha256"], record["bytes"])
            token = (key, _VERIFIED, signature)
            cached = token in cache if isinstance(cache, set) else cache.get(key) == (_VERIFIED, signature)
            if cached:
                continue
            current = file_record(path, record["role"])
            if current["bytes"] != record["bytes"] or current["sha256"] != record["sha256"]:
                raise ValueError("Source identity changed: " + record["path"])
            after = _stat_signature(path)
            if after != signature:
                raise ValueError("Source changed during verification: " + record["path"])
            if isinstance(cache, set):
                cache.add((key, _VERIFIED, after))
            else:
                cache[key] = (_VERIFIED, after)
        except (OSError, RuntimeError) as exc:
            raise ValueError("Cannot verify source: " + record["path"]) from exc


def _provenance(value, verify, verified=None, event=False):
    _keys(value, _PROVENANCE | (_EVENT_PROVENANCE if event else set()), "provenance")
    _text(value["data_kind"], "data_kind")
    if not isinstance(value["epistemic"], str) or value["epistemic"] not in {
            "observed", "user_confirmed", "inferred", "model_predicted"}:
        raise ValueError("Invalid provenance epistemic status")
    _sources(value["sources"], verify, verified)


def _metadata(packet):
    _text(packet["object_id"], "object_id")
    _text(packet["run_id"], "run_id")
    for key in ("action", "coverage"):
        if not isinstance(packet[key], dict):
            raise ValueError(key + " must be an object")
        _no_claims(packet[key], key)
    _strings(packet["missing_data"], "missing_data")


def validate_observation(packet, verify_sources=True):
    """Check a normalized observation and bound source files, without interpretation.

    ``verify_sources=False`` skips file access, not source-record shape checks.
    A valid source digest does not prove that the supplied channels were correctly
    derived from that source; that remains the observation adapter's responsibility.
    """
    encoded(packet)
    _keys(packet, _CORE, "observation", optional=_OLD_EXPLANATIONS)
    _metadata(packet)
    _catalog(packet["participants"])
    count = _physics(packet["physics"], packet["participants"])
    _provenance(packet["provenance"], verify_sources)
    return {"observation_sha256": digest(packet), "sample_count": count,
            "channel_count": len(packet["physics"]["channels"]),
            "sources_verified": bool(verify_sources), "semantic_validation": False}


def prepare_model_input(packet):
    """Return a path-free, lossless model packet; never read source-file contents.

    Every ``series_ref`` selects a sequence in ``sequence_pool``. Constant entries
    repeat ``value`` exactly ``count`` times; values entries retain every sample.
    Equality uses canonical JSON bytes, preserving int/float and signed-zero data.
    """
    report = validate_observation(packet)
    result = {key: copy.deepcopy(packet[key]) for key in _CORE}
    result["input_format"] = "physical_observation_model_input/v1"
    result["observation_sha256"] = report["observation_sha256"]
    result["provenance"]["sources"] = [
        {key: record[key] for key in ("sha256", "bytes", "role")}
        for record in packet["provenance"]["sources"]]
    pool, known = {}, {}

    def reference(values):
        if values is None:
            return None
        identity = encoded(values)
        if identity not in known:
            key = "series_" + str(len(pool) + 1)
            known[identity] = key
            first = encoded(values[0])
            if all(encoded(value) == first for value in values):
                pool[key] = {"encoding": "constant", "count": len(values),
                             "value": copy.deepcopy(values[0])}
            else:
                pool[key] = {"encoding": "values", "values": copy.deepcopy(values)}
        return {"series_ref": known[identity]}

    physics = result["physics"]
    for clock in ("force_time_s", "state_time_s"):
        physics[clock] = reference(physics[clock])
    for channel in physics["channels"].values():
        channel["values"] = reference(channel["values"])
    result["sequence_pool"] = pool
    return result


def _proposal(packet, proposal):
    encoded(proposal)
    _keys(proposal, {"events", "coverage_note", "omitted"}, "proposal")
    _text(proposal["coverage_note"], "coverage_note")
    if not isinstance(proposal["events"], list) or not isinstance(proposal["omitted"], list):
        raise ValueError("proposal events and omitted must be lists")
    original = packet["physics"]["sample_indices_inclusive"]
    channels = packet["physics"]["channels"]
    seen, checks = set(), []
    for index, event in enumerate(proposal["events"]):
        _keys(event, {"title", "observation", "why_record", "why_window", "start_index",
                      "end_index", "participants", "evidence"}, "proposed event")
        for key in ("title", "observation", "why_record", "why_window"):
            _text(event[key], key)
        a, b = _window([event["start_index"], event["end_index"]], "event window", original)
        _members(event["participants"], packet["participants"], "event participants", nonempty=True)
        identity = (a, b, tuple(sorted(event["participants"])))
        if identity in seen:
            raise ValueError("Duplicate event window and participants")
        seen.add(identity)
        if not isinstance(event["evidence"], list) or not event["evidence"]:
            raise ValueError("A proposed event needs at least one nonempty evidence reference")
        references = set()
        for reference in event["evidence"]:
            _keys(reference, {"channel", "start_index", "end_index"}, "evidence reference")
            name = reference["channel"]
            if not isinstance(name, str) or name not in channels:
                raise ValueError("Unknown evidence channel")
            start, end = _window([reference["start_index"], reference["end_index"]],
                                 "evidence window", (a, b))
            key = (name, start, end)
            if key in references:
                raise ValueError("Duplicate evidence reference")
            references.add(key)
            values = channels[name]["values"][start - original[0]:end - original[0] + 1]
            if all(value is None for value in values):
                raise ValueError("Evidence reference is entirely null")
        checks.append({"event_index": index, "sample_indices_inclusive": [a, b],
                       "evidence_reference_count": len(references)})
    omitted_seen = set()
    for omitted in proposal["omitted"]:
        _keys(omitted, {"start_index", "end_index", "reason"}, "omitted window")
        window = _window([omitted["start_index"], omitted["end_index"]], "omitted window", original)
        _text(omitted["reason"], "omission reason")
        if window in omitted_seen:
            raise ValueError("Duplicate omitted window")
        omitted_seen.add(window)
    return {"proposal_sha256": digest(proposal), "event_count": len(checks),
            "events": checks, "semantic_validation": False}


def validate_proposal(packet, proposal):
    """Validate selection boundaries/references; zero Events and overlap are valid."""
    validate_observation(packet)
    return _proposal(packet, proposal)


def _event_id(event):
    # Bind the full materialized log, including exact numeric representations,
    # action and source metadata. This protects content integrity; it does not
    # prove that the observation adapter derived the supplied values correctly.
    return "event_" + digest({key: value for key, value in event.items() if key != "id"})


def _time_window(times):
    return [None, None] if times is None else [times[0], times[-1]]


def _relative(window, origin):
    return [value - origin if value is not None and origin is not None else None for value in window]


def materialize_events(packet, proposal):
    """Return pure logs for selected windows, retaining every input channel."""
    report = validate_observation(packet)
    selection = _proposal(packet, proposal)
    observation_hash = report["observation_sha256"]
    original = packet["physics"]["sample_indices_inclusive"]
    force = packet["physics"]["force_time_s"]
    origin = None if force is None else force[0]
    result = []
    for index, proposed in enumerate(proposal["events"]):
        window = [proposed["start_index"], proposed["end_index"]]
        start, stop = window[0] - original[0], window[1] - original[0] + 1
        physics = {"sample_indices_inclusive": window, "channels": {}}
        for key in ("force_time_s", "state_time_s"):
            values = packet["physics"][key]
            physics[key] = None if values is None else values[start:stop]
        for name, channel in packet["physics"]["channels"].items():
            physics["channels"][name] = {"definition": copy.deepcopy(channel["definition"]),
                                         "values": channel["values"][start:stop]}
        provenance = copy.deepcopy(packet["provenance"])
        provenance.update(observation_sha256=observation_hash,
                          observation_participants=copy.deepcopy(packet["participants"]),
                          observation_sample_indices_inclusive=copy.deepcopy(original),
                          force_time_origin_s=origin,
                          selection={"proposal_sha256": selection["proposal_sha256"], "event_index": index})
        time_window = _time_window(physics["force_time_s"])
        members = sorted(proposed["participants"])
        event = {"object_id": packet["object_id"], "run_id": packet["run_id"], "log_version": LOG_VERSION,
                 "time_window_s": time_window, "relative_time_window_s": _relative(time_window, origin),
                 "participants": members, "action": copy.deepcopy(packet["action"]), "physics": physics,
                 "provenance": provenance, "missing_data": copy.deepcopy(packet["missing_data"]),
                 "coverage": copy.deepcopy(packet["coverage"])}
        event["id"] = _event_id(event)
        # Files were just checked as a batch; this check still validates the full
        # pure-log structure and never turns proposal text into an Event fact.
        validate_pure_event(event, verify_sources=False)
        result.append(event)
    return result


def validate_pure_event(event, verify_sources=True, verified=None):
    """Check a pure log and source identities, optionally sharing a stat-aware cache.

    The caller-owned cache only recognizes entries created by this module after a
    successful hash check. Changed file metadata invalidates them. It is an I/O
    optimization, not a persistent proof or a substitute for source verification.
    """
    encoded(event)
    _keys(event, _CORE | {"id", "log_version", "time_window_s", "relative_time_window_s"}, "pure Event")
    _no_claims(event, "pure Event")
    _metadata(event)
    if event["log_version"] != LOG_VERSION:
        raise ValueError("Unsupported pure Event log_version")
    provenance = event["provenance"]
    _provenance(provenance, verify_sources, verified, event=True)
    catalog = provenance["observation_participants"]
    _catalog(catalog)
    _members(event["participants"], catalog, "event participants", nonempty=True)
    count = _physics(event["physics"], catalog)
    original = _window(provenance["observation_sample_indices_inclusive"], "observation indices")
    window = event["physics"]["sample_indices_inclusive"]
    _window(window, "Event indices", original)
    for name in ("observation_sha256",):
        if not isinstance(provenance[name], str) or not _HASH.fullmatch(provenance[name]):
            raise ValueError("Invalid " + name)
    _keys(provenance["selection"], {"proposal_sha256", "event_index"}, "selection provenance")
    selection = provenance["selection"]
    if not isinstance(selection["proposal_sha256"], str) or not _HASH.fullmatch(selection["proposal_sha256"]):
        raise ValueError("Invalid proposal_sha256")
    _index(selection["event_index"], "selection event_index")
    origin = provenance["force_time_origin_s"]
    _number(origin, "force time origin", nullable=True)
    expected_time = _time_window(event["physics"]["force_time_s"])
    for key, expected in (("time_window_s", expected_time),
                          ("relative_time_window_s", _relative(expected_time, origin))):
        _series(event[key], 2, key)
        if event[key] != expected:
            raise ValueError(key + " disagrees with the force clock/origin")
    if origin is not None and expected_time[0] is not None and expected_time[0] < origin:
        raise ValueError("Event precedes its observation time origin")
    expected_id = _event_id(event)
    if event["id"] != expected_id:
        raise ValueError("Event ID does not match its complete canonical content")
    return {"event_id": event["id"], "sample_count": count,
            "channel_count": len(event["physics"]["channels"]),
            "sources_verified": bool(verify_sources), "semantic_validation": False}
