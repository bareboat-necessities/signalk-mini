"""Measure one push or PR event, given its GitHub Actions run IDs."""
import datetime
import json
import subprocess
import sys


def seconds(value):
    return datetime.datetime.fromisoformat(value.replace("Z", "+00:00")).timestamp()


def main(runs):
    jobs = []
    start = []
    revisions = set()
    for run in runs:
        data = json.loads(subprocess.check_output(
            ["gh", "run", "view", run, "--json", "createdAt,headSha,jobs,conclusion"]))
        if data["conclusion"] != "success":
            sys.exit(f"Run {run} did not succeed")
        revisions.add(data["headSha"])
        start.append(seconds(data["createdAt"]))
        jobs.extend(j for j in data["jobs"] if j["conclusion"] == "success")
    if len(revisions) != 1 or not jobs:
        sys.exit("Use successful runs from one revision")
    end = [seconds(j["completedAt"]) - min(start) for j in jobs]
    durations = [seconds(j["completedAt"]) - seconds(j["startedAt"]) for j in jobs]
    slowest = jobs[durations.index(max(durations))]
    print(f"{min(end):.0f}s | {max(end):.0f}s | {slowest['name']} {max(durations):.0f}s | {sum(durations)/60:.2f}")


if __name__ == "__main__":
    main(sys.argv[1:])
