"""Score measured world-NED flight from the first search instant."""

import json
import math


def distance(pos, targets):
    return min(math.dist(pos, goal) for goal in targets)


def result(task, trace, stopped):
    end = trace[-1]
    collision = end["is_collision"]
    success = stopped and end["distance_to_end"] <= 20 and not collision
    oracle = (
        any(row.get("closest_distance", row["distance_to_end"]) <= 20 for row in trace)
        and not collision
    )
    length = end["move_distance"]
    shortest = task["info"]["geodesic_distance"]
    return {
        "elapsed_s": end.get("elapsed_s"),
        "scan_degrees": end.get("scan_degrees"),
        "episode": task["episode_id"],
        "query": task["query"],
        "success": success,
        "oracle": oracle,
        "stop": stopped,
        "collision": collision,
        "score_updates": end["frame"],
        "global_plan_publications": end.get("plans", 0),
        "termination": "collision"
        if collision
        else "raven_stop"
        if stopped
        else "budget",
        "path_length": length,
        "final_distance": end["distance_to_end"],
        "spl": shortest / max(shortest, length, 1e-9) if success else 0.0,
    }


def save(folder, task, trace, stopped):
    summary = result(task, trace, stopped)
    prefix = (
        "success_" if summary["success"] else "oracle_" if summary["oracle"] else ""
    )
    out = (
        folder / (prefix + folder.name + ".json") / ("task_" + str(task["episode_id"]))
    )
    (out / "log").mkdir(parents=True, exist_ok=True)
    (out / "object_description.json").write_text(json.dumps(task))
    (out / "log/trajectory.jsonl").write_text(
        "".join(json.dumps(t) + "\n" for t in trace)
    )
    (out / "result.json").write_text(json.dumps(summary, indent=2))
    print("RESULT", json.dumps(summary), flush=True)


def budget_reached(length, plans):
    """Count measured 3D travel and nonempty global plan publications."""
    return length >= 900.0 and plans >= 300
