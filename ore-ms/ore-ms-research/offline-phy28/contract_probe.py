"""Synthetic-only contract probe for the proposed M12 comparison."""

from collections import Counter
from dataclasses import asdict, dataclass
import hashlib
import json
import math
import random
from statistics import fmean


HORIZON_NS = 2_000_000_000
ALIGNMENT_NS = 20_000_000
ARMS = ("joint", "RGB", "persistence")
SYNTHETIC_PATH = "analytic-10m"
SYNTHETIC_ENDPOINT = "rgb_t550"


def is_time(value):
    return type(value) is int and value >= 0


@dataclass(frozen=True)
class Slot:
    episode: str
    session: str
    issue_ns: int
    target_ns: int
    clock: str
    path: str
    endpoint: str

    def validate(self):
        if (not all((self.episode, self.session, self.clock))
                or not is_time(self.issue_ns) or not is_time(self.target_ns)
                or self.target_ns - self.issue_ns != HORIZON_NS):
            raise ValueError("invalid slot or two-second target")
        if self.path != SYNTHETIC_PATH or self.endpoint != SYNTHETIC_ENDPOINT:
            raise ValueError("unsupported path or endpoint for the synthetic probe")


@dataclass(frozen=True)
class Exposure:
    clock: str
    path: str
    midpoint_ns: int
    end_ns: int
    available_ns: int
    codes: tuple[int, ...]


def issue_row(slot, rgb, lwir):
    """Project one pre-bound synthetic pair to the frozen M08 CSV order."""
    slot.validate()
    if len(rgb) != 1 or len(lwir) != 1:
        raise ValueError("missing or ambiguous issue exposure")
    rgb, lwir = rgb[0], lwir[0]
    for exposure, channels in ((rgb, 3), (lwir, 1)):
        times = (exposure.midpoint_ns, exposure.end_ns, exposure.available_ns)
        if (exposure.clock != slot.clock or exposure.path != slot.path
                or not all(map(is_time, times))
                or not exposure.midpoint_ns <= exposure.end_ns <= exposure.available_ns <= slot.issue_ns):
            raise ValueError("inconsistent or post-issue exposure")
        if len(exposure.codes) != channels or any(type(code) is not int for code in exposure.codes):
            raise ValueError("invalid synthetic channel codes")
    if abs(rgb.midpoint_ns - lwir.midpoint_ns) > ALIGNMENT_NS:
        raise ValueError("camera pair outside alignment budget")
    return ("matched", slot.episode, "holdout", *rgb.codes, *lwir.codes)


@dataclass(frozen=True)
class Forecast:
    slot: Slot
    arm: str
    draws: tuple[float, ...]
    status: str
    reason: str = ""
    # Explicit fixture disposition. Frozen M08 status alone does not define this count.
    native_joint: bool | None = None


@dataclass(frozen=True)
class Reference:
    slot: Slot
    observed_ns: int
    low: float
    nominal: float
    high: float
    expanded_uncertainty: float
    qualified: bool = True


def seal(records):
    payload = json.dumps([asdict(record) for record in records], sort_keys=True, allow_nan=False)
    return hashlib.sha256(payload.encode()).hexdigest()


def indexed(records, key):
    result = {}
    for record in records:
        identity = key(record)
        if identity in result:
            raise ValueError("duplicate or ambiguous record")
        result[identity] = record
    return result


def empirical_crps(draws, reference):
    """Direct pairwise definition, independent of M08's sorted-gap scorer."""
    count = len(draws)
    separation = math.fsum(abs(left - right) for left in draws for right in draws)
    return fmean(abs(draw - reference) for draw in draws) - separation / (2 * count**2)


def transmission(values):
    return all(math.isfinite(value) and 0 <= value <= 1 for value in values)


def paired_intervals(session_pairs):
    rng = random.Random(12026)
    bootstrap = [[], []]
    for _ in range(10_000):
        sample = [pair for pairs in session_pairs for pair in rng.choices(pairs, k=len(pairs))]
        for distribution, differences in zip(bootstrap, zip(*sample), strict=True):
            distribution.append(fmean(differences))

    def percentile(sorted_values, probability):
        index = (len(sorted_values) - 1) * probability
        low = int(index)
        return sorted_values[low] + (index - low) * (sorted_values[low + 1] - sorted_values[low])

    for distribution in bootstrap:
        distribution.sort()
    return tuple(tuple(percentile(distribution, p) for p in (0.0125, 0.9875)) for distribution in bootstrap)


def preflight(schedule, forecasts, references, forecast_seal, reference_seal, fallback):
    if seal(forecasts) != forecast_seal or seal(references) != reference_seal:
        raise ValueError("evidence seal mismatch")
    episodes = indexed(schedule, lambda slot: slot.episode)
    output = indexed(forecasts, lambda forecast: (forecast.slot.episode, forecast.arm))
    labels = indexed(references, lambda reference: reference.slot.episode)
    if sorted(Counter(slot.session for slot in schedule).values()) != [8, 8, 8]:
        raise ValueError("incomplete three-session schedule")
    if set(labels) != set(episodes) or set(output) != {(e, arm) for e in episodes for arm in ARMS}:
        raise ValueError("missing or unexpected labeled episode or arm record")
    if not fallback or not transmission(fallback):
        raise ValueError("missing or invalid development fallback")

    for slot in schedule:
        slot.validate()
        ref = labels[slot.episode]
        bounds = (ref.low, ref.nominal, ref.high)
        if (ref.slot != slot or not ref.qualified or not is_time(ref.observed_ns)
                or abs(ref.observed_ns - slot.target_ns) > ALIGNMENT_NS
                or not transmission(bounds) or not ref.low <= ref.nominal <= ref.high
                or not 0 <= ref.expanded_uncertainty <= 0.02):
            raise ValueError("unqualified reference or inconsistent target association")
        for arm in ARMS:
            item = output[slot.episode, arm]
            if item.slot != slot or item.status not in {"issued", "unavailable"}:
                raise ValueError("inconsistent forecast association or status")
            if item.status == "issued" and (not item.draws or not transmission(item.draws)):
                raise ValueError("invalid issued distribution")
            if item.status == "unavailable" and (item.draws or not item.reason):
                raise ValueError("missing disposition for unavailable output")
            if arm == "joint" and (type(item.native_joint) is not bool
                                   or item.native_joint and item.status != "issued"):
                raise ValueError("unresolved or inconsistent native joint disposition")
    return output, labels


def evaluate(schedule, forecasts, references, forecast_seal, reference_seal, fallback):
    """Declare a fixture outcome without silently dropping any scheduled episode."""
    try:
        output, labels = preflight(schedule, forecasts, references, forecast_seal, reference_seal, fallback)
    except ValueError as error:
        return {"verdict": "INCONCLUSIVE", "reason": str(error)}

    native = sum(output[slot.episode, "joint"].native_joint for slot in schedule)
    unavailable = Counter(record.arm for record in forecasts if record.status == "unavailable")
    scores = {}
    joint_differences = {}
    for bound in ("low", "nominal", "high"):
        for slot in schedule:
            target = getattr(labels[slot.episode], bound)
            arm_scores = tuple(empirical_crps(output[slot.episode, arm].draws or fallback, target)
                               for arm in ARMS)
            scores[bound, slot.episode] = arm_scores
            joint_differences[bound, slot.episode] = tuple(value - arm_scores[0] for value in arm_scores[1:])

    sessions = sorted({slot.session for slot in schedule})
    pairs = [[joint_differences["nominal", slot.episode] for slot in schedule if slot.session == session]
             for session in sessions]
    intervals = paired_intervals(pairs)
    means = tuple(map(fmean, zip(*(scores["nominal", slot.episode] for slot in schedule))))
    gain = tuple((value - means[0]) / value if value else None for value in means[1:])
    sensitivity = {bound: tuple(map(fmean, zip(*(joint_differences[bound, slot.episode] for slot in schedule))))
                   for bound in ("low", "high")}
    session_gains = {session: tuple(map(fmean, zip(*pair))) for session, pair in zip(sessions, pairs, strict=True)}
    passed = (native >= 22 and all(value is not None and value >= 0.10 for value in gain)
              and all(low > 0 for low, _ in intervals)
              and all(value > 0 for differences in sensitivity.values() for value in differences))
    return {"verdict": "PASS" if passed else "FAIL", "native_joint": native,
            "unavailable": dict(unavailable), "mean_crps": means, "relative_gain": gain,
            "paired_intervals": intervals, "sensitivity": sensitivity, "session_gains": session_gains}
