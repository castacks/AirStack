#!/usr/bin/env python3
"""Build or verify the offline ORE-MS engineering dashboard."""
import argparse
import base64
import csv
from collections import defaultdict
from datetime import datetime, timezone
from hashlib import sha256
from html import escape
from html.parser import HTMLParser
import json
from math import isfinite
import os
from pathlib import Path
import re
import subprocess
from urllib.parse import quote, unquote, urlsplit

HERE = Path(__file__).resolve().parent
RESEARCH = HERE.parent
ROOT = RESEARCH.parents[1]
INDEX = HERE / "index.html"
STATUSES = {
    "PASS": "The stated check met its criteria within the stated scope.",
    "FAIL": "The stated check missed a required criterion.",
    "INCONCLUSIVE": "The evidence does not resolve the claim.",
    "BLOCKED": "A dependency or authorization is outstanding.",
    "DEVELOPMENT ONLY": "Exploratory or engineering evidence with a limited claim.",
    "NOT EVALUATED": "The stated check has no result in this snapshot.",
}
PHASES = ["I", "I", "I", "I", "II", "II", "III", "III", "III", "III", "IV", "IV", "V"]
MANDATE = "RESEARCH_ROADMAP_MANDATE.md"
WBS = "14_WORK_BREAKDOWN_STRUCTURE.csv"
DEPENDENCIES = "17_TASK_DEPENDENCIES.csv"
CATALOG_ROOTS = ("ore-ms/ore-ms-research", "ore-ms/docs/research/INDEX.md",
                 "ore-ms/MS_RESEARCH_HANDOFF.md")
GITHUB_PREFIX = "https://github.com/castacks/AirStack/blob/ore-ms-orb-development/"
EXTERNAL_HOSTS = {"app.box.com", "airlab-share-01.andrew.cmu.edu"}


def git(*args):
    return subprocess.check_output(["git", *args], cwd=ROOT, text=True)


def require(condition, message):
    if not condition:
        raise ValueError(message)


def local_path(name):
    path = (RESEARCH / name).resolve()
    require(path.is_relative_to(ROOT) and path.is_file(), f"Missing or invalid source: {name}")
    return path


def label(name):
    if name.startswith("https://"):
        url = urlsplit(name)
        return ("Box folder " if url.hostname == "app.box.com" else "OSMO workflow ") + url.path.split("/")[-1]
    parts = Path(name).parts
    return str(Path(*parts[-2:])) if len(parts) > 1 else name


def github_link(name):
    path = local_path(name).relative_to(ROOT).as_posix()
    return GITHUB_PREFIX + quote(path)


def links(sources):
    rendered = []
    for name in dict.fromkeys(sources):
        if name.startswith("https://"):
            url = urlsplit(name)
            require(url.netloc in EXTERNAL_HOSTS and bool(re.fullmatch(
                r"/(?:folder/\d+|workflows/[\w-]+)", url.path
            )) and not (url.query or url.fragment), f"Unexpected external link: {name}")
            href = name
        else:
            href = github_link(name)
        rendered.append(f'<a href="{escape(href, quote=True)}">{escape(label(name))}</a>')
    return '<div class="sources">' + " ".join(rendered) + "</div>" if rendered else ""


def read_csv(name):
    with local_path(name).open(newline="", encoding="utf-8") as handle:
        return list(csv.DictReader(handle))


def slug(status):
    return status.lower().replace(" ", "-")


def badge(status):
    return f'<span class="badge {slug(status)}">{escape(status)}</span>' if status else ""


def comparison(table):
    if not table:
        return ""
    columns, rows = table["columns"], table["rows"]
    header = "".join(f'<th scope="col">{escape(col)}</th>' for col in [*columns, "Unit"])
    body = []
    for name, *values, unit in rows:
        require(len(values) == len(columns) - 1 and all(
            type(value) in (int, float) and isfinite(value) for value in values
        ), f"Invalid comparison row: {name}")
        precision = max(len(str(value).partition(".")[2]) for value in values)
        cells = "".join(f'<td class="numeric">{value:.{precision}f}</td>' for value in values)
        body.append(f'<tr><th scope="row">{escape(name)}</th>{cells}<td>{escape(unit)}</td></tr>')
    return (f'<div class="table-scroll" tabindex="0" role="region" aria-label="Quantitative comparison">'
            f"<table><thead><tr>{header}</tr></thead><tbody>{''.join(body)}</tbody></table></div>")


def card(record):
    status = record.get("status", "")
    milestones = " ".join(record.get("milestones", []))
    require(not status or status in STATUSES, f"Invalid qualification: {status}")
    tags = " · ".join(filter(None, [record.get("id"), milestones, record.get("meta")]))
    digest = record.get("sha256")
    if digest:
        require(bool(re.fullmatch(r"[a-f0-9]{64}", digest)), "Malformed SHA-256")
        require(any(digest in local_path(source).read_text() for source in record["sources"]
                    if not source.startswith("https://")), f"Missing provenance for {digest}")
    secondary = "".join(f'<li>{escape(name)} {badge(value)}</li>' for name, value in record.get("checks", []))
    figure = ""
    if record.get("figure"):
        image_path = local_path(record["figure"])
        encoded = base64.b64encode(image_path.read_bytes()).decode()
        figure = f'<details class="figure"><summary>Preview T73 comparison figure</summary><img src="data:image/png;base64,{encoded}" alt="T73 spatial and temporal comparison"></details>'
    lines = f'''<article class="record" data-record data-status="{status}" data-milestones="{milestones}">
    <div class="record-head"><p class="record-meta">{escape(tags)}</p>{badge(status)}</div>
    <h3>{escape(record["title"])}</h3><p>{escape(record.get("detail", ""))}</p>
    {f'<ul class="checks">{secondary}</ul>' if secondary else ""}
    {comparison(record.get("comparison"))}
    {figure}
    {f'<p class="digest">Index SHA-256 <code>{digest}</code></p>' if digest else ""}
    {links(record.get("sources", []))}
    </article>'''
    return "\n".join(line for line in lines.splitlines() if line.strip())


def source_model(records):
    revision = records["source_revision"]
    require(bool(re.fullmatch(r"[a-f0-9]{40}", revision)), "Expected a full Git revision")
    git("merge-base", "--is-ancestor", revision, "HEAD")
    mandate = local_path(MANDATE).read_text()
    titles = dict(re.findall(r"^\| (M\d\d) \| ([^|]+?) \|", mandate.split(
        "### 3. Research execution phases", 1
    )[0], re.M))
    ids = [f"M{number:02}" for number in range(1, 14)]
    require(list(titles) == ids == [row[0] for row in records["milestones"]],
            "Milestone sequence differs from the mandate")
    parsed = {"roadmap": [], "timeline": [], "work": [], "documents": []}
    for phase, (mid, status, decision, detail, report) in zip(PHASES, records["milestones"]):
        parsed["roadmap"].append(dict(milestones=[mid], status=status, title=titles[mid],
                                      meta=f"Phase {phase} · {decision}", detail=detail,
                                      sources=[report, MANDATE]))
    task_keys = set()
    for tid, mid, status, title, detail, commit, report in records["tasks"]:
        require(tid not in task_keys, f"Duplicate task {tid}")
        task_keys.add(tid)
        if commit:
            resolved = git("rev-parse", "--verify", f"{commit}^{{commit}}").strip()
            git("merge-base", "--is-ancestor", resolved, revision)
            git("cat-file", "-e", f"{resolved}:{local_path(report).relative_to(ROOT)}")
            stamp = git("show", "-s", "--format=%cI", resolved).strip()
            provenance = f"{stamp[:10]} · {commit}"
        else:
            require(tid == records["through"], "Only the current task may cite same-commit evidence")
            provenance = records["current_task_date"]
            datetime.strptime(provenance, "%Y-%m-%d")
        parsed["timeline"].append(dict(id=tid, milestones=[mid], status=status, title=title,
                                        detail=detail, meta=provenance, sources=[report],
                                        checks=records.get("task_checks", {}).get(tid, [])))
    require(records["through"] in task_keys, "Latest task lacks a timeline entry")
    parsed["timeline"].reverse()
    wbs = read_csv(WBS)
    work_ids = {row["ID"] for row in wbs}
    require(len(work_ids) == len(wbs), "Duplicate WBS IDs")
    predecessors = defaultdict(list)
    for edge in read_csv(DEPENDENCIES):
        task, predecessor = edge["Task"], edge["Depends on"]
        require({task, predecessor} <= work_ids, f"Invalid WBS dependency: {edge}")
        predecessors[task].append(predecessor)
    for row in wbs:
        task = row["ID"]
        detail = (f'{row["Verification methodology"]}. {row["Acceptance evidence"]}. '
                  f'Predecessors: {", ".join(predecessors[task]) or "none listed"}.')
        parsed["work"].append(dict(id=task, milestones=[row["Milestone"]], title=row["Task"],
                                   meta=f'Planning register · {row["Disposition"]}', detail=detail,
                                   sources=[WBS, DEPENDENCIES]))
    for path in git("ls-files", "-z", "--", *CATALOG_ROOTS).strip("\0").split("\0"):
        file = ROOT / path
        if file.suffix != ".md" or file.is_relative_to(HERE):
            continue
        title = next((line[2:].strip() for line in file.read_text(encoding="utf-8").splitlines()
                      if line.startswith("# ")), file.name)
        mid = re.fullmatch(r"m(\d\d)(?:-.*)?", file.parent.name, re.I)
        parsed["documents"].append(dict(title=title, detail=path, milestones=[mid[0][:3].upper()]
                                        if mid else [], sources=[os.path.relpath(file, RESEARCH)]))
    for finding in records["findings"]:
        if finding["id"] == "T71-stationarity":
            finding["checks"] = records.get("task_checks", {}).get("T71", [])
        if finding["id"] == "T73-space":
            finding["figure"] = "physics-sil/tide-t73/comparison.png"
    log = git("log", "--format=%H%x09%cI%x09%s", revision, "--",
              "ore-ms/ore-ms-research", ":(exclude)ore-ms/ore-ms-research/dashboard")
    for line in log.splitlines():
        commit, timestamp, title = line.split("\t", 2)
        parsed["timeline"].append(dict(id=commit[:9], meta=timestamp, title=title,
                                        detail=commit, milestones=re.findall(r"\bM(?:0[1-9]|1[0-3])\b", title)))
    parsed.update({key: records[key] for key in ("findings", "decisions", "infrastructure", "archives")})
    pinned = {MANDATE, WBS, DEPENDENCIES}
    for group in parsed.values():
        for row in group:
            require(set(row.get("milestones", [])) <= set(ids), f"Invalid milestone: {row}")
            pinned.update(src for src in row.get("sources", []) if not src.startswith("https://"))
    for key in ("findings", "decisions", "infrastructure", "archives"):
        require(all(row.get("sources") for row in parsed[key]), f"Missing evidence in {key}")
    source_hash = sha256()
    for path in sorted(pinned):
        source_hash.update(path.encode() + b"\0" + sha256(local_path(path).read_bytes()).digest())
    return parsed, source_hash.hexdigest()


def render(records, timestamp):
    model, digest = source_model(records)
    status_options = "".join(f"<option>{status}</option>" for status in STATUSES)
    milestone_options = "".join(f"<option>{row[0]}</option>" for row in records["milestones"])
    legend = "".join(f"<li>{badge(status)} {meaning}</li>" for status, meaning in STATUSES.items())
    groups = [
        ("roadmap", "Milestone roadmap", "M01–M13 · Five research phases"),
        ("timeline", "Task and commit history", "Selected task dispositions followed by the research Git history"),
        ("findings", "Scientific findings", "Quantitative comparisons and the limits of each claim"),
        ("decisions", "Work and decision gates", "Proposed scope, prerequisites and unresolved decisions"),
        ("infrastructure", "Infrastructure", "Dated OSMO, NVIDIA and Docker observations · " + escape(records["infrastructure_observed"])),
        ("archives", "Evidence archives", "Preservation receipts, protocols, figures and source files"),
        ("work", "Work breakdown", "Source register dispositions and predecessors"),
        ("documents", "Source documents", "Research document inventory from tracked files"),
    ]
    navigation = ['<a href="#overview">Overview</a>']
    sections = []
    def document_group(path):
        if path.startswith("ore-ms/docs/") or path.endswith("MS_RESEARCH_HANDOFF.md"):
            return 5
        relative = path.removeprefix("ore-ms/ore-ms-research/")
        name = Path(relative).name.upper()
        if relative.startswith("physics-sil/") and not any(word in relative for word in
            ("geometry", "kit-", "isaac", "render-", "witness", "acquisition", "dual-product")):
            return 1
        if re.match(r"m(?:0[1-9]|1[01])(?:/|-review/)", relative) and any(
            word in name for word in ("ACCEPTANCE", "VERIFICATION", "REVIEW")):
            return 2
        if name == "M01_ACCEPTANCE_REPORT.MD":
            return 2
        if relative.startswith(("isaac-readiness/", "static-isaac-", "physics-sil/")) or "ISAAC" in name or "GEOMETRY" in name:
            return 4
        if re.match(r"(?:m(?:0[2-9]|10)/|\d\d_)", relative):
            return 3
        return 0

    document_groups = [[] for _ in range(6)]
    for document in model["documents"]:
        document_groups[document_group(document["detail"])].append(document)
    # Git's latest change date at the selected source revision gives a stable ordering.
    dates = {}
    for line in git("log", "--format=%cI", "--name-only", records["source_revision"], "--", "ore-ms/ore-ms-research/physics-sil").splitlines():
        if re.match(r"^\d{4}-\d\d-\d\dT", line):
            current_date = line
        elif line and line not in dates:
            dates[line] = current_date
    document_groups[1].sort(key=lambda row: (dates.get(row["detail"], ""), row["detail"]), reverse=True)
    document_names = ["Active Program Governance & Status", "Active Physics / DNS & Stochastic Track",
                      "Milestone Acceptance & Review Reports", "Frozen Baseline Specifications",
                      "Isaac Sim & Geometry Diagnostics", "Pre-Pivot Origin"]
    catalog = []
    for index, (name, documents) in enumerate(zip(document_names, document_groups)):
        rows = []
        for doc in documents:
            href = github_link(doc["sources"][0])
            mids = " ".join(doc["milestones"])
            rows.append(f'<a class="document-row" data-record data-status="" data-milestones="{mids}" href="{escape(href, quote=True)}"><strong>{escape(doc["title"])}</strong><span>{escape(doc["detail"])}</span></a>')
        opened = " open" if index in (0, 1, 2, 5) else ""
        pre = ' <span class="pre-pivot">PRE-PIVOT</span>' if index == 5 else ""
        catalog.append(f'<details class="document-group"{opened}><summary>{escape(name)}{pre} <span class="group-count">{len(documents)} documents</span></summary><div>{"".join(rows)}</div></details>')
    findings_sections = []
    spectral = [row for row in model["findings"] if row["id"].startswith(("T71-", "T73-", "T74-", "T75-", "T75A-"))]
    verification = [row for row in model["findings"] if row not in spectral]
    for heading, findings in (("DNS & Stochastic Discrepancy", spectral),
                              ("M11 Verification & Isaac Sim", verification)):
        findings_sections.append(f'<h3 class="findings-heading">{escape(heading)}</h3><div class="records">{"".join(card(row) for row in findings)}</div>')
    for key, title, description in groups:
        navigation.append(f'<a href="#{key}">{title}</a>')
        content = ("".join(catalog) if key == "documents" else
                   "".join(findings_sections) if key == "findings" else
                   '<div class="records">' + "".join(card(record) for record in model[key]) + '</div>')
        sections.append(f'''<section id="{key}" data-view aria-labelledby="{key}-title">
        <div class="section-head"><p>{description}</p><h2 id="{key}-title">{title}</h2></div>
        {content}</section>''')
    revision = records["source_revision"]

    resources = links([MANDATE, "18_RESEARCH_ROADMAP.md", "M11_SCIENTIFIC_STATUS.md",
                       "ACCEPTANCE_CONDITIONS_REGISTER.md", "dashboard/RECONCILIATION.md",
                       "dashboard/README.md"])
    css = (HERE / "style.css").read_text()
    script = (HERE / "dashboard.js").read_text()
    return f'''<!doctype html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<meta name="dashboard-generated" content="{timestamp}">
<meta name="source-revision" content="{revision}">
<meta name="source-digest" content="{digest}">
<title>ORE-MS Research | Engineering Dashboard</title>
<style>{css}</style>
</head>
<body>
<a class="skip" href="#main">Skip to main content</a>
<header class="masthead">
  <div class="brand"><span class="mark" aria-hidden="true">◈</span>
    <div><strong>ORE-MS Research</strong><small>Engineering dashboard</small></div>
  </div>
  <div class="snapshot"><strong>Static snapshot · Through {escape(records["through"])}</strong>
    <small>Generated <time datetime="{timestamp}">{timestamp.replace("T", " ").replace("Z", " UTC")}</time></small>
  </div>
</header>
<div class="layout">
<aside><nav aria-label="Dashboard views">{''.join(navigation)}</nav>
  <div class="revision"><strong>Source revision</strong><code title="{revision}">{revision[:12]}</code>
  <small>{escape(records["branch"])}</small></div></aside>
<main id="main" tabindex="-1">
  <div class="filters" hidden>
    <label>Search records<input type="search" id="search" placeholder="Task, finding or source"></label>
    <label>Milestone<select id="milestone"><option value="">All milestones</option>{milestone_options}</select></label>
    <label>Qualification<select id="qualification"><option value="">All qualifications</option>{status_options}</select></label>
    <button type="button" id="clear">Clear</button>
  </div>
  <p class="result" id="result" role="status" hidden></p>
  <section id="overview" data-view aria-labelledby="overview-title">
    <div class="hero"><p class="eyebrow">{escape(records["program"])} · Phase {escape(records["phase"])}</p>
    <h1 id="overview-title">Predictive multispectral perception</h1>
    <p>{escape(records["goal"])}</p></div>
    <div class="summary-tiles">
      <a href="#roadmap"><span>Current research phase</span><strong>Phase {escape(records["phase"])}</strong><small>Verification and physical validation</small></a>
      <a href="#findings"><span>Latest completed scientific result</span><strong>{escape(records.get("latest_scientific_result", records["through"]))}</strong><small>{escape(records["latest_result_label"])}</small></a>
      <a href="#decisions"><span>Next proposed scientific decision</span><strong>{escape(records["next_decision_label"])}</strong><small>{escape(records["next_decision_detail"])}</small></a>
      <a href="#infrastructure"><span>Last observed runtime</span><strong>{escape(records["runtime_name"])}</strong><small>{escape(records["runtime_label"])}</small></a>
    </div>
    <div class="overview-bottom"><h2>Qualification guide</h2><ul class="legend">{legend}</ul>
    <h2>{escape(records["sources_heading"])}</h2>{resources}</div>
  </section>
  {''.join(sections)}
</main>
</div>
<script>{script}</script>
</body>
</html>
'''


class LinkCheck(HTMLParser):
    def __init__(self):
        super().__init__()
        self.targets = set()
        self.links = set()

    def handle_starttag(self, tag, attrs):
        values = dict(attrs)
        if "id" in values:
            require(values["id"] not in self.targets, f'Duplicate HTML id: {values["id"]}')
            self.targets.add(values["id"])
        if tag == "a":
            require("href" in values, "Anchor missing link")
            self.links.add(values["href"])
        if "src" in values:
            require(tag == "img" and values["src"].startswith("data:image/png;base64,"),
                    "Dashboard assets must be embedded")

    def validate(self):
        for link in self.links:
            url = urlsplit(link)
            if link.startswith(GITHUB_PREFIX):
                path = (ROOT / unquote(link[len(GITHUB_PREFIX):])).resolve()
                require(path.is_relative_to(ROOT) and path.is_file() and
                        not (url.query or url.fragment), f"Invalid GitHub source link: {link}")
            elif url.scheme:
                require(url.scheme == "https" and url.netloc in EXTERNAL_HOSTS, f"Unsafe link: {link}")
            elif url.path:
                require((HERE / unquote(url.path)).resolve().is_file(), f"Broken link: {link}")
            else:
                require(url.fragment in self.targets, f"Broken navigation: {link}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    group = parser.add_mutually_exclusive_group()
    group.add_argument("--check", action="store_true", help="Verify the committed HTML against its inputs")
    group.add_argument("--at", help="Generate with the given UTC timestamp for byte-identical reproduction")
    args = parser.parse_args()
    previous = INDEX.read_text() if args.check else ""
    timestamp = args.at or datetime.now(timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ")
    if args.check:
        match = re.search(r'<meta name="dashboard-generated" content="([^"]+)">', previous)
        require(match, "Dashboard generation timestamp is missing")
        timestamp = match[1]
    datetime.strptime(timestamp, "%Y-%m-%dT%H:%M:%SZ")
    records = json.loads((HERE / "records.json").read_text())
    verify_science(records)
    output = render(records, timestamp)
    checker = LinkCheck()
    checker.feed(output)
    checker.close()
    checker.validate()
    if args.check:
        require(previous == output, "Dashboard differs from its inputs. Regenerate index.html.")
    else:
        INDEX.write_text(output, encoding="utf-8")
    print(f'{len(records["milestones"])} milestones, {len(checker.links)} unique links, '
          f'{len(records["findings"])} scientific findings · through {records["through"]}')


def verify_science(records):
    """Check dashboard claims against the retained machine-readable evidence."""
    findings = {record["id"]: record for record in records["findings"]}
    statuses = {task[0]: task[2] for task in records["tasks"]}
    for tid, expected in (("T69", "FAIL"), ("T71", "FAIL"),
                          ("T72", "DEVELOPMENT ONLY"), ("T73", "DEVELOPMENT ONLY")):
        require(statuses.get(tid) == expected, f"Changed historical qualification for {tid}")

    t71 = local_path("physics-sil/tide-t71/README.md").read_text()
    require("NUMERICALLY INVALID UNDER THE LOCKED T71 CRITERIA" in t71 and
            findings["T71-stationarity"]["status"] == "FAIL", "T71 disposition mismatch")
    for name, observed, limit, unit in findings["T71-stationarity"]["comparison"]["rows"]:
        line = next(line for line in t71.splitlines() if line.startswith(f"| {name} stationarity |"))
        deviations = re.findall(r"([+−][0-9.]+)%", line)
        worst = max(abs(float(value.replace("−", "-"))) for value in deviations)
        require(line.split("|")[2].strip().startswith("Fail.") and observed == worst and
                f"The limit is {limit}{unit}" in line, f"T71 stationarity value mismatch: {name}")

    receipt = json.loads(local_path("physics-sil/tide-t73/results.json").read_text())
    require(receipt["input_ledger_sha256"] in t71, "T73 input ledger differs from T71 receipt")
    spatial = receipt["spatial"]["chronological_holdout"]
    temporal = {row["lag"]: row for row in receipt["temporal"]["chronological_holdout"]["lags"]}
    expected_space = [
        [round(100 * spatial["forbidden_x_energy_fraction"], 1), 0],
        [round(spatial["segment_variance_ratio"], 3),
         round(receipt["segment_to_point_variance_m05"], 3)],
        [round(spatial["spatial_corr_x_y_z"][0][1], 3), round(receipt["spatial_m05"][1], 3)],
        [round(temporal[5][key], 4) for key in ("delta_dns", "delta_m05")],
    ]
    expected_scores = [
        [round(score, 4) for score in observable["crps_m05_persistence_single"]]
        for lag in (5, 40) for observable in temporal[lag]["observables"]
    ]
    for key, expected in (("T73-space", expected_space), ("T73-crps", expected_scores)):
        finding = findings[key]
        require(finding["status"] == "DEVELOPMENT ONLY" and
                [row[1:-1] for row in finding["comparison"]["rows"]] == expected,
                f"T73 display differs from numerical receipt: {key}")


    if "T74" in statuses:
        receipt_path = local_path("physics-sil/tide-t74/results.json")
        t74 = json.loads(receipt_path.read_text())
        finding = findings["T74-relaxation"]
        require(finding["title"] == t74["disposition"] and
                statuses["T74"] == finding["status"] == "DEVELOPMENT ONLY",
                "T74 disposition mismatch")
        require(t74["input_ledger_sha256"] == receipt["input_ledger_sha256"] and
                t74["protocol_sha256"] == sha256(
                    local_path("physics-sil/tide-t74/PROTOCOL.md").read_bytes()
                ).hexdigest(), "T74 input or protocol provenance mismatch")
        summary = t74["summaries"]["holdout"]
        expected = [[round(summary[name][i], 4) for name in ("S", "ST")] for i in range(3)]
        require([row[1:-1] for row in finding["comparison"]["rows"]] == expected,
                "T74 dashboard scores differ from numerical receipt")

    if "T75" in statuses:
        replication = json.loads(local_path("physics-sil/tide-t75/receipt.json").read_text())
        require(replication["t74_receipt_sha256"] == sha256(receipt_path.read_bytes()).hexdigest()
                and replication["frames"] == 182 and replication["bit_exact_all_cells"]
                and replication["exact_receipt_match"], "T75 scalar parity evidence mismatch")
        require(statuses["T75"] == findings["T75-replication"]["status"] == "BLOCKED",
                "T75 replication disposition mismatch")

    if "T75A" in statuses:
        fixture = json.loads(local_path("physics-sil/tide-t75a/receipt.json").read_text())
        full = fixture["full_grid"]
        require(findings["T75A-release"]["title"] == fixture["disposition"]
                and statuses["T75A"] == "BLOCKED", "T75A release disposition mismatch")
        require(full["grid"] == 256 and full["exact_resume"] and full["legacy_theta_parity"],
                "T75A bounded CPU evidence mismatch")
        require(fixture["box_transport"]["verified_all_objects"] and
                fixture["scratch_reservation"]["allocated_bytes"] >= 110_000_000_000,
                "T75A transport or reservation evidence mismatch")


    if "T75B" in statuses:
        base = "physics-sil/tide-t75b/"
        cuda = json.loads(local_path(base+"fixture.json").read_text())
        audit = json.loads(local_path(base+"audit.json").read_text())
        require(statuses["T75B"] == "BLOCKED" and cuda["grid"] == 256 and
                cuda["steps"] == 5 and cuda["exact_resume"] and cuda["legacy_theta_parity"]
                and audit["cells_equal"] == 3*256**3 and audit["files_equal"] == 12
                and audit["fixture_A4_upticks"] == 17, "T75B fixture evidence mismatch")
        for line in local_path(base+"baseline.sha256").read_text().splitlines():
            digest, name = line.split()
            require(sha256(local_path("physics-sil/"+name).read_bytes()).hexdigest() == digest,
                    "T75B baseline changed: " + name)
        pins = dict(line.split()[::-1] for line in local_path(base+"box.sha256").read_text().splitlines())
        require(len(pins) == 12 and pins["checkpoint0005.pt"] == cuda["final_checkpoint_sha256"]
                and all(pins[k] == v for k, v in cuda["frame_hashes"].items()),
                "T75B Box manifest mismatch")

    if "T75E" in statuses:
        base = "physics-sil/tide-t75e/"
        fixture = json.loads(local_path(base+"fixture.json").read_text())
        plan = json.loads(local_path(base+"production-plan.json").read_text())
        archive = json.loads(local_path(base+"archive.json").read_text())
        require(statuses["T75E"] == "BLOCKED" and fixture["steps"] == 5
                and fixture["frames"] == 3 and len(fixture["equal_files"]) == 10,
                "T75E checkpoint replay mismatch")
        require(plan["frame_paths"] == [f"frame{i:04d}.pt" for i in range(1201)]
                and plan["checkpoint_indices"] == list(range(0,1201,200)),
                "T76 planned archive roster mismatch")
        require(sum(group["objects"] for group in archive["groups"].values()) == 1208
                and archive["groups"]["bulk"]["injected_retry"],
                "T75E transport probe roster mismatch")

    if "T75F" in statuses:
        base = "physics-sil/tide-t75f/"
        telemetry = json.loads(local_path(base+"telemetry.json").read_text())
        repeat = telemetry["repeat"]
        workflow = json.loads(local_path(base+"workflow.json").read_text())
        fixture = json.loads(local_path(base+"repeat.json").read_text())
        require(statuses["T75F"] == "PASS" and repeat["max_cgroup_full_psi_avg10"] <= 1
                and repeat["events"]["oom"] == repeat["events"]["oom_kill"] == 0
                and repeat["min_raw_headroom_bytes"] > repeat["peak_anon_bytes"]
                and workflow["status"] == "RUNNING" and workflow["seconds_remaining"] >= 54000
                and fixture["steps"] == 5 and fixture["frames"] == 3
                and len(fixture["equal_files"]) == 10, "T75F memory release evidence mismatch")

    if "T76" in statuses:
        base = "physics-sil/tide-t76/"
        release_path = local_path(base+"release.json")
        release = json.loads(release_path.read_text())
        live = json.loads(local_path(base+"live-preflight.json").read_text())
        scheduler = json.loads(local_path(base+"evidence/scheduler.json").read_text())
        scoring = json.loads(local_path(base+"evidence/scoring.json").read_text())
        require(live["blocking_gate"] is None
                and sha256(release_path.read_bytes()).hexdigest() == live["release_sha256"]
                and live["seconds_remaining"] >= 54000 and live["device_idle"]
                and live["private_scratch_allocated_bytes"] >= 110_000_000_000
                and release["workflow_uuid"] == live["workflow_uuid"] == scheduler["workflow_uuid"]
                and scheduler["disposition"] == "PD_EXCEPTION" and not scheduler["exclusive"]
                and scheduler["api_status"] == 403 and scoring["disposition"] == "PASS"
                and scoring["frozen"], "T76 live preflight or frozen scoring mismatch")
        initial = json.loads(local_path(base+"initial.json").read_text())
        require(set(initial["initial"]) == {"velocity","scalar","forcing"}
                and initial["config"]["velocity"]["N"] == 256
                and initial["config"]["velocity"]["dtype"] == "fp64",
                "T76 initial spectral provenance mismatch")

        audit_path = RESEARCH/base/"independent-spinup.json"
        if audit_path.is_file():
            audit = json.loads(local_path(base+"independent-spinup.json").read_text())
            terminal = json.loads(local_path(base+"outcome.json").read_text())
            monitor = json.loads(local_path(base+"monitor-summary.json").read_text())
            verified = json.loads(local_path(base+"verification-archive.json").read_text())
            require(statuses["T76"] == "FAIL" and audit["gate_pass"] == [False,False]
                    and terminal["stop_diagnostics"]["reason"] == "spin-up stationarity"
                    and audit["last_committed_step"] == monitor["native_journal_byte_comparison_steps"]
                    and terminal["verified_archive"]["failure/batch-000/native-journal.tar.gz"]
                        == monitor["native_journal_sha256"]
                    and verified["verified"]["independent-spinup.json"] == sha256(audit_path.read_bytes()).hexdigest()
                    and audit["frames"] == audit["checkpoints"] == 0,
                    "T76 stationarity stop or preservation evidence mismatch")

    if "T77" in statuses:
        base = "physics-sil/"
        histories = json.loads(local_path(base+"tide-t77/results.json").read_text())
        freeze = json.loads(local_path(base+"tide-t78/freeze.json").read_text())
        require(statuses["T77"] == "PASS" and set(histories) == {"T69","T71","T76"}
                and histories["T76"]["reference_proxy"] and not freeze["execution_authorized"],
                "T77 offline comparison or T78 prospective scope mismatch")
        for name,digest in freeze["sha256"].items():
            require(sha256(local_path(base+name).read_bytes()).hexdigest() == digest,
                    "T78 frozen input changed: " + name)

    if "T95" in statuses:
        base = "physics-sil/tide-t95/"
        report = json.loads(local_path(base+"results.json").read_text())
        protocol = local_path(base+"PROTOCOL.md")
        require((records["through"] != "T95" or records["latest_scientific_result"] == "T95")
                and statuses["T95"] == "DEVELOPMENT ONLY"
                and report["histories"] == sum(report["joint"]["all"]["counts_neither_lwir_rgb_both"])
                == 192 and report["horizon_s"] == 2
                and report["protocol_sha256"] == sha256(protocol.read_bytes()).hexdigest()
                and f"Disposition {report['disposition']}." in findings["T95-independent-replication"]["detail"],
                "T95 dashboard claims differ from the frozen replication receipt")

    if "T96" in statuses:
        base = "physics-sil/tide-t96/"
        report = json.loads(local_path(base+"results.json").read_text())
        paired = [json.loads(line) for line in local_path(base+"paired-results.jsonl").read_text().splitlines()]
        protocol = local_path(base+"PROTOCOL.md")
        require((records["through"] != "T96" or records["latest_scientific_result"] == "T96")
                and statuses["T96"] == "DEVELOPMENT ONLY"
                and report["histories"] == len(paired) == 32 and report["horizon_s"] == 2
                and report["protocol_sha256"] == sha256(protocol.read_bytes()).hexdigest()
                and report["max_spectral_tau"] <= .30
                and all(row["conditions"][case][mode]["consistent"] == 0 for row in paired
                        for mode in ("RGB","LWIR") for case in ("clear","fog"))
                and all(report["forecast"][mode]["spearman_r2_minus_r1_interval"] is None
                        for mode in ("RGB","LWIR"))
                and f"Disposition {report['disposition']}." in findings["T96-classical-geometry"]["detail"],
                "T96 dashboard claims differ from the frozen geometry receipt")

    if "T97" in statuses:
        base = "physics-sil/tide-t97/"
        report = json.loads(local_path(base+"results.json").read_text())
        diagnostics = json.loads(local_path(base+"diagnostics.json").read_text())
        require((records["through"] != "T97" or records["latest_scientific_result"] == "T97")
                and statuses["T97"] == "DEVELOPMENT ONLY"
                and report["disposition"] == "D" and report["atmospheric_histories"] == 0
                and all(sum(report["qualification"][mode]["passed_by_sign"]) == 6
                        and not report["qualification"][mode]["qualified"]
                        and diagnostics[mode]["min_correct_fraction"] > .96 for mode in ("RGB", "LWIR"))
                and report["protocol_sha256"] == sha256(local_path(base+"PROTOCOL.md").read_bytes()).hexdigest()
                and "Disposition D." in findings["T97-clear-qualification"]["detail"],
                "T97 dashboard claims differ from the qualification receipt")

    if "T98" in statuses:
        report = json.loads(local_path("physics-sil/tide-t98/results.json").read_text())
        require((records["through"] != "T98" or records["latest_scientific_result"] == "T98")
                and statuses["T98"] == "BLOCKED"
                and report["disposition"] == "D"
                and report["blocker"] == "recorded_segment_unavailable"
                and report["local_observations"]["recorded_segments_verified"] == 0
                and report["local_observations"]["selected_segment"] is None
                and report["execution"]["rgb_pairs"] == report["execution"]["lwir_pairs"] == 0
                and "Disposition D." in findings["T98-ms2-availability"]["detail"],
                "T98 dashboard claims differ from the data availability receipt")

    if "T98-R" in statuses:
        base = "physics-sil/tide-t98/"
        report = json.loads(local_path(base+"recovery-receipt.json").read_text())
        pilot = json.loads(local_path(base+"pilot-results.json").read_text())
        require((records["through"] != "T98-R" or records["latest_scientific_result"] == "T98-R")
                and statuses["T98-R"] == "DEVELOPMENT ONLY"
                and report["outcome"] == "B"
                and report["historical_inventory"]["images_per_stream"] == 20
                and report["current_access"]["archive_hash_verified"]
                and pilot["protocol_sha256"] == sha256(local_path(base+"PILOT_PROTOCOL.md").read_bytes()).hexdigest()
                and all(report["execution"][mode+"_pairs"] ==
                        sum(row["status"] == "estimated" for row in pilot["modes"][key]["intervals"])
                        for mode, key in (("rgb","rgb"),("lwir","thr")))
                and "Outcome B." in findings["T98-R-targeted-recovery"]["detail"],
                "T98-R dashboard claims differ from the recovered pilot receipt")

    if "T99" in statuses:
        base = "physics-sil/tide-t99/"
        geometry = json.loads(local_path(base+"results.json").read_text())
        acquisition = json.loads(local_path(base+"acquisition.json").read_text())
        require((records["through"] != "T99" or records["latest_scientific_result"] == "T99")
                and statuses["T99"] == "DEVELOPMENT ONLY"
                and acquisition["disposition"] == "B"
                and acquisition["selected_longer_segment"] is None
                and geometry["protocol_sha256"] == sha256(local_path(base+"PROTOCOL.md").read_bytes()).hexdigest()
                and geometry["tau_upper_bound"] <= .30 and len(geometry["subset"]) == 3
                and all(value.startswith("withheld_") for value in geometry["recorded_operators"].values())
                and "Disposition B." in findings["T99-observation-feasibility"]["detail"],
                "T99 dashboard claims differ from the path and acquisition receipts")

    if "T100" in statuses:
        base = "physics-sil/tide-t100/"
        report = json.loads(local_path(base+"results.json").read_text())
        require((records["through"] != "T100" or records["latest_scientific_result"] == "T100")
                and statuses["T100"] == "DEVELOPMENT ONLY"
                and report["disposition"] == "A"
                and report["protocol_sha256"] == sha256(local_path(base+"PROTOCOL.md").read_bytes()).hexdigest()
                and all(row["accepted"] == (row["max_spectral_tau"] <= .30) for row in report["domain"])
                and all(comparison["interval"][1] <= -.05
                        for mode in ("RGB-E0","RGB-E1") for horizon in ("short","long")
                        for comparison in report["forecast"]["upper"][mode][horizon]
                        ["gradient_energy"]["p2_relative_to_p0_p1"])
                and not report["decision_run"] and report["joint_recorded_stems"] == 3
                and "Disposition A" in findings["T100-pilot-predictive-geometry"]["detail"],
                "T100 dashboard claims differ from the predictive evaluation receipt")

    if "T101" in statuses:
        base = "physics-sil/tide-t101/"
        report = json.loads(local_path(base+"results.json").read_text())
        issues = [json.loads(line) for line in local_path(base+"posterior-issues.jsonl").read_text().splitlines()]
        require((records["through"] != "T101" or records["latest_scientific_result"] == "T101")
                and statuses["T101"] == "DEVELOPMENT ONLY"
                and report["disposition"] == "B"
                and report["protocol_sha256"] == sha256(local_path(base+"PROTOCOL.md").read_bytes()).hexdigest()
                and report["issue_rows"] == len(issues) == 384
                and all(i["posterior"]["status"] == "conditioned" for i in issues)
                and all(report["forecast"][noise][encoding][horizon]["scores"]["gradient_energy"]
                        ["P2_comparisons"][control]["relative_ci"][1] <= -.05
                        for noise in ("nominal","higher") for encoding in ("RGB-E0","RGB-E1")
                        for horizon in ("short","intermediate") for control in ("P0","P1"))
                and not report["multispectral_decision"]
                and "Disposition B." in findings["T101-measurement-conditioned"]["detail"],
                "T101 dashboard claims differ from measurement-conditioned evidence")

    if "T102" in statuses:
        base = "physics-sil/tide-t102/"
        report = json.loads(local_path(base+"results.json").read_text())
        rgb = [row for row in report["tables"] if row["encoding"].startswith("RGB")]
        comparisons = [comp for row in rgb for comp in row["changing_geometry"]["G2_comparisons"]]
        skill = len(comparisons) == 16 and all(
            comp["relative_ci"] is not None and comp["relative_ci"][1] <= -.05
            for comp in comparisons
        )
        require((records["through"] != "T102" or records["latest_scientific_result"] == "T102")
                and statuses["T102"] == "DEVELOPMENT ONLY"
                and report["protocol_sha256"] == sha256(local_path(base+"PROTOCOL.md").read_bytes()).hexdigest()
                and report["pair_rows"] == sum(row["pairs"] for row in report["tables"])
                and report["material_pose_information_skill"] == skill
                and report["prospective_selection_evaluated"] == report["pose_estimator_executed"] == skill
                and report["disposition"] == ("A1" if skill and report["decision"]["benefit"] else
                                             "A2" if skill else "B")
                and not report["empirical_covariance_calibrated"] and not report["multispectral_decision"]
                and ("Disposition " + report["disposition"] + ".") in findings["T102-pose-information"]["detail"],
                "T102 dashboard claims differ from the pose-information evaluation")

    if "T103" in statuses:
        base = "physics-sil/tide-t103/"
        report = json.loads(local_path(base+"results.json").read_text())
        predecessor = json.loads(local_path("physics-sil/tide-t102/results.json").read_text())
        comparisons = report["primary_rgb_utility"]["comparisons"]
        membership = report["rgb_membership"]
        material = all(comparisons[a]["relative_ci"] is not None
                       and comparisons[a]["relative_ci"][0] >= .05 for a in ("G0", "G1"))
        equivalent = all(membership[a]["rows_changed"] < .05*report["rgb_rows"]
                         and membership[a]["slots_changed"] < .01*membership[a]["slots"]
                         for a in ("G0_G2", "G1_G2"))
        expected = ("C" if not report["changed_rows_any_arms"] else
                    "D" if not report["changed_rows_supported_subset"] else
                    "A" if material else "C" if equivalent else "B")
        require((records["through"] != "T103" or records["latest_scientific_result"] == "T103")
                and statuses["T103"] == "DEVELOPMENT ONLY"
                and report["protocol_sha256"] == sha256(local_path(base+"PROTOCOL.md").read_bytes()).hexdigest()
                and report["t102_paired_sha256"] == predecessor["paired_scores_sha256"]
                and report["rows"] == predecessor["pair_rows"] == sum(row["rows"] for row in report["strata"])
                and report["disposition"] == expected
                and predecessor["disposition"] == "B" and not predecessor["prospective_selection_evaluated"]
                and not report["empirical_covariance_calibrated"] and report["m12_hil"] == "deferred"
                and ("Disposition " + expected + ".") in findings["T103-decision-transfer"]["detail"],
                "T103 dashboard claims differ from the frozen decision transfer")

    if "T104" in statuses:
        base = "physics-sil/tide-t104/"
        review = json.loads(local_path(base+"review.json").read_text())
        matrix = read_csv(local_path(base+"requirements.csv"))
        t102 = json.loads(local_path("physics-sil/tide-t102/results.json").read_text())
        t103 = json.loads(local_path("physics-sil/tide-t103/results.json").read_text())
        require((records["through"] != "T104" or records["latest_scientific_result"] == "T103")
                and statuses["T104"] == "DEVELOPMENT ONLY"
                and review["disposition"] == "B" and review["new_experiments"] == 0
                and len({row["id"] for row in matrix}) == len(matrix) == review["traceability"]["rows"]
                and review["m11_full_acceptance"] == "open" and review["int17"] == "OPEN / HOLD"
                and review["m12_physical_execution"] == "deferred"
                and t102["disposition"] == review["t102"]["disposition"] == "B"
                and not t102["material_pose_information_skill"]
                and t103["disposition"] == review["t103"]["disposition"] == "B"
                and t103["rows"] == t102["pair_rows"] == review["t103"]["rows"]
                and review["pilot_landmark_selection"] == "closed at evaluated scope"
                and "Disposition B." in findings["T104-evidence-review"]["detail"],
                "T104 dashboard claims differ from the consolidated evidence receipt")

    if "T105" in statuses:
        base = "physics-sil/tide-t105/"
        manifest = json.loads(local_path(base+"TRAJECTORY_MANIFEST.json").read_text())
        data_path = local_path(base+"results.json")
        verification = json.loads(data_path.read_text())
        require((records["through"] != "T105" or records["latest_scientific_result"] == "T105")
                and statuses["T105"] == "PASS" and manifest["disposition"] == "A"
                and manifest["verification_sha256"] == sha256(data_path.read_bytes()).hexdigest()
                and manifest["protocol_sha256"] == sha256(local_path(base+"TRAJECTORY_PROTOCOL.md").read_bytes()).hexdigest()
                and manifest["duration_s"] == verification["duration_s"]
                and manifest["frames"] == verification["frames"]
                and verification["usable"] and all(verification["checks"].values())
                and manifest["archive"]["readback_verified"]
                and manifest["archive"]["sha256"] == manifest["archive"]["box_readback_sha256"]
                and manifest["int17"] == "OPEN / HOLD" and manifest["m12_hil"] == "deferred"
                and "Disposition A." in findings["T105-trajectory"]["detail"],
                "T105 dashboard claims differ from the trajectory and archive verification")

    if "T106" in statuses:
        base = "physics-sil/tide-t106/"
        result_path = local_path(base+"results.json")
        report = json.loads(result_path.read_text())
        evidence = json.loads(local_path(base+"evidence.json").read_text())
        material = all(r["availability_gate"] and r["gain_ci"][0] >= .10
                       for r in report["effects"].values())
        expected = ("A" if material else "B") if report["mechanism_verified"] else "C"
        require((records["through"] != "T106" or records["latest_scientific_result"] == "T106")
                and statuses["T106"] == "DEVELOPMENT ONLY"
                and report["disposition"] == expected
                and report["protocol_sha256"] == sha256(local_path(base+"PROTOCOL.md").read_bytes()).hexdigest()
                and evidence["results_sha256"] == sha256(result_path.read_bytes()).hexdigest()
                and report["clean_admitted"] and report["budget"] == 4
                and all(x["max_resident"] <= 4 and x["peak_processing"] <= 5
                        and x["max_descriptor_bytes"] <= 4*400*32
                        for h in report["histories"] for x in h["operations"].values())
                and all(report["spectral_tau"][str(seed)] <= .30 for seed in report["admitted_seeds"])
                and evidence["archive"]["sha256"] == evidence["archive"]["box_readback_sha256"]
                and evidence["int17"] == "OPEN / HOLD" and evidence["m12_hil"] == "deferred"
                and ("Disposition " + expected + ".") in findings["T106-temporal-graph"]["detail"],
                "T106 dashboard claims differ from the pose-graph and evidence receipts")

    if "T107" in statuses:
        base = "physics-sil/tide-t107/"
        report_path = local_path(base+"results.json")
        report = json.loads(report_path.read_text())
        evidence = json.loads(local_path(base+"evidence.json").read_text())
        changed = any(h["comparison"]["N2"]["different_acquisition_schedule"] for h in report["histories"])
        require((records["through"] != "T107" or records["latest_scientific_result"] == "T107")
                and statuses["T107"] == "DEVELOPMENT ONLY"
                and report["disposition"] == "C" and not changed
                and report["admitted_positive_strides"] == [1, 2, 3]
                and report["budget"] == 4 and len(report["histories"]) == 8
                and all(h["metrics"]["N0"]["action_counts"]["2"] == 60 for h in report["histories"])
                and report["protocol_sha256"] == sha256(local_path(base+"PROTOCOL.md").read_bytes()).hexdigest()
                and evidence["results_sha256"] == sha256(report_path.read_bytes()).hexdigest()
                and evidence["archive"]["sha256"] == evidence["archive"]["box_readback_sha256"]
                and evidence["int17"] == "OPEN / HOLD" and evidence["m12_hil"] == "deferred"
                and "Disposition C." in findings["T107-route-stride"]["detail"],
                "T107 dashboard claims differ from the route-stride evaluation")

    if "T108" in statuses:
        base = "physics-sil/tide-t108/"
        report = json.loads(local_path(base+"results.json").read_text())
        predecessor = json.loads(local_path("physics-sil/tide-t107/results.json").read_text())
        require((records["through"] != "T108" or records["latest_scientific_result"] == "T107")
                and statuses["T108"] == "DEVELOPMENT ONLY"
                and report["disposition"] == report["T107_disposition"] == predecessor["disposition"] == "C"
                and report["protocol_sha256"] == sha256(local_path(base+"PROTOCOL.md").read_bytes()).hexdigest()
                and report["sensitivity"]["incorrect_capped_progress_corners"] == 0
                and report["evidence"]["t107_utility_effects"] == predecessor["effects"]
                and not report["evidence"]["route_support_forecast_mapping_admitted"]
                and not report["evidence"]["comparison_executed"]
                and report["int17"] == "OPEN / HOLD" and report["m12_hil"] == "deferred"
                and "Disposition C." in findings["T108-decision-sensitivity"]["detail"],
                "T108 dashboard claims differ from the decision sensitivity audit")

    if "T109" in statuses:
        base = "physics-sil/tide-t109/"
        review = json.loads(local_path(base+"review.json").read_text())
        delta = local_path(base+"requirements.csv")
        baseline = read_csv(local_path("physics-sil/tide-t104/requirements.csv"))
        changed = read_csv(delta)
        require((records["through"] != "T109" or records["latest_scientific_result"] == "T107")
                and statuses["T109"] == "DEVELOPMENT ONLY"
                and review["disposition"] == "B" and review["new_experiments"] == 0
                and len(baseline) == review["canonical_requirements"] == 221
                and len(changed) == review["delta_requirements"]
                and {r["id"] for r in changed} <= {r["id"] for r in baseline}
                and review["requirements_sha256"] == sha256(delta.read_bytes()).hexdigest()
                and all(sha256(local_path(f"physics-sil/tide-{task.lower()}/results.json").read_bytes()).hexdigest() == digest
                        for task, digest in review["frozen_results_sha256"].items())
                and review["T105_route_navigation"] == "closed at evaluated scope"
                and review["full_m11_acceptance"] == "open" and review["int17"] == "OPEN / HOLD"
                and review["m12_hil"] == "deferred" and review["m13"] == "unauthorized"
                and not review["phy28_requires_int17"] and review["math24_and_int18_require_int17"]
                and "Disposition B." in findings["T109-scientific-convergence"]["detail"],
                "T109 dashboard claims differ from the convergence and requirement receipt")

    if "T110" in statuses:
        base = "physics-sil/tide-t110/"
        path = local_path(base+"results.json")
        report = json.loads(path.read_text())
        pin = json.loads(local_path(base+"evidence.json").read_text())
        require((records["through"] != "T110" or records["latest_scientific_result"] == "T110")
                and statuses["T110"] == "DEVELOPMENT ONLY"
                and pin["disposition"] == "B" and pin["full_m11_acceptance"] == "open"
                and pin["results_sha256"] == sha256(path.read_bytes()).hexdigest()
                and pin["requirements_sha256"] == sha256(local_path(base+"requirements.csv").read_bytes()).hexdigest()
                and len(report["cpu"]["exact_output_matches"]) == 11
                and all(report["cpu"]["exact_output_matches"].values())
                and sum(r["interior"] for r in report["wp03"]) == 2379
                and not any(r.get("interior_id_mismatch") for r in report["wp03"])
                and report["native_witness"]["accumulator_matches"] == 34
                and report["retained_wire"]["historical_r4_tick_11_ns"]
                    - report["retained_wire"]["historical_r4_tick_10_ns"] == 100000001
                and pin["int17"] == "OPEN / HOLD" and pin["frozen_exact_cadence"] == "FAIL"
                and not pin["tolerance_authorized"]
                and pin["archive"]["sha256"] == pin["archive"]["box_readback_sha256"]
                and "Disposition B." in findings["T110-native-qualification"]["detail"],
                "T110 dashboard claims differ from the qualification and timing receipts")

    if "OSMO-370-PRESERVATION" in statuses:
        preservation = json.loads(local_path("dashboard/preservation-20261214.json").read_text())
        prefix, tail = preservation["prefix"], preservation["tail"]
        require(preservation["prefix_box"] == {
                    "bytes": prefix["prefix_bytes"], "sha256": prefix["sha256"], "verified": True
                } and preservation["tail_box"] == {
                    "bytes": tail["bytes"], "sha256": tail["sha256"], "verified": True
                }, "OSMO 370 ULog Box read-back mismatch")
        require(prefix["prefix_bytes"] == tail["start_offset"]
                and tail["end_offset_exclusive"] == tail["start_offset"] + tail["bytes"]
                and tail["prefix_sha256"] == prefix["sha256"],
                "OSMO 370 ULog snapshot offsets or provenance mismatch")
        require(prefix["disposition"] == "PROVISIONAL LIVE PREFIX"
                and tail["disposition"] == "PROVISIONAL LIVE PREFIX EXTENSION",
                "OSMO 370 active recording must retain provisional status")


if __name__ == "__main__":
    main()
