"""The report (./run report, step 6): one HTML page with the whole survey patrol.

    ./run report [RUN_FOLDER]     (default: the last run, ~/survey_logs/latest)

Reads what the run wrote (nothing is computed again):
  <run>/dispatch/dispatch.yaml   the rover's dispatch: order, stops, results, paths
  <survey>/assets.yaml           the screening's asset list (the survey is the run's own, or the
                                 one the dispatch names); its pictures in <survey>/assets/
  <survey>/map.yaml + map.pgm    the saved map
  <survey>/screening.txt         the detector's score against the true warehouse
Writes <run>/report.html. Every picture is inside the page (base64), so the one file can be
copied or mailed alone.

The results (confirmed / cleared) come from THE FAULT TABLE of scenario.yaml: the page says so.
"""

import argparse
import base64
import html
import os
import sys
import time

import yaml

if __package__ in (None, ""):
    sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from screening import common  # noqa: E402

HONESTY = ("Gazebo has no heat, leak or gauge needle. The fault table of scenario.yaml decides "
           "which assets the screening suspects and what the rover's close-up shows (confirmed "
           "or cleared). Everything else is real processing of the simulated sensors: the map "
           "(slam_toolbox), the assets and their positions (YOLO, depth, camera pose), the "
           "rover's position (AMCL), its paths (Nav2) and the visit order (Google OR-Tools).")
REAL_SITE = ("A real site: the assets to visit come from the site's inspection requests "
             "(sites/<site>/site.yaml), and each close-up is \"to review\": a person judges it. "
             "The map, the assets, the rover's position, its paths and the visit order are the "
             "system's own processing of the real sensors.")
RESULT_COLOUR = {"confirmed": "#c62828", "cleared": "#2e7d32", "to review": "#f9a825",
                 "not reached": "#6d6d6d"}


def load(path, default=None):
    if not os.path.isfile(path):
        return default
    with open(path) as handle:
        return yaml.safe_load(handle) or default


def find_survey(run, dispatch):
    """The survey folder: the one whose asset list the dispatch used, else the run's own."""
    if dispatch and dispatch.get("assets"):
        return os.path.dirname(dispatch["assets"])
    return os.path.join(run, "survey")


def data_uri(path, max_width=640):
    """A picture file as a data: URI (JPEG, at most max_width wide), or None."""
    if not path or not os.path.isfile(path):
        return None
    try:
        import cv2
    except ImportError:
        with open(path, "rb") as handle:
            return "data:image/jpeg;base64," + base64.b64encode(handle.read()).decode()
    image = cv2.imread(path)
    if image is None:
        return None
    if image.shape[1] > max_width:
        scale = max_width / image.shape[1]
        image = cv2.resize(image, (max_width, int(image.shape[0] * scale)))
    ok, buf = cv2.imencode(".jpg", image, [cv2.IMWRITE_JPEG_QUALITY, 85])
    return "data:image/jpeg;base64," + base64.b64encode(buf.tobytes()).decode() if ok else None


def map_picture(survey, assets, dispatch, max_side=1100):
    """The saved map as a PNG data URI, with every asset (red: suspected) and the rover's route
    (blue) drawn on it; None without the map or OpenCV."""
    meta = load(os.path.join(survey, "map.yaml"))
    if not meta:
        return None
    try:
        import cv2
    except ImportError:
        return None
    image_path = meta["image"]
    if not os.path.isabs(image_path):
        image_path = os.path.join(survey, image_path)
    grey = cv2.imread(image_path, cv2.IMREAD_GRAYSCALE)
    if grey is None:
        return None
    res, ox, oy = float(meta["resolution"]), float(meta["origin"][0]), float(meta["origin"][1])
    h, w = grey.shape
    scale = min(1.0, max_side / max(h, w)) * max(1.0, 600 / max(h, w))
    picture = cv2.cvtColor(cv2.resize(grey, (int(w * scale), int(h * scale)),
                                      interpolation=cv2.INTER_NEAREST), cv2.COLOR_GRAY2BGR)

    def px(x, y):
        return (int(round((x - ox) / res * scale)), int(round((h - (y - oy) / res) * scale)))

    route = []
    if dispatch:
        for stop in dispatch.get("stops", []):
            route += stop.get("path") or []
        route += dispatch.get("home_path") or []
    for a, b in zip(route, route[1:]):
        cv2.line(picture, px(*a), px(*b), (200, 90, 20), 2)
    if dispatch and dispatch.get("start"):
        cv2.drawMarker(picture, px(*dispatch["start"][:2]), (200, 90, 20), cv2.MARKER_SQUARE,
                       14, 2)
    for asset in assets:
        colour = (40, 40, 200) if asset.get("suspect") else (60, 140, 60)
        at = px(*asset["at_map"][:2])
        cv2.circle(picture, at, 6, colour, -1)
        cv2.putText(picture, asset["id"], (at[0] + 7, at[1] - 5), cv2.FONT_HERSHEY_SIMPLEX, 0.4,
                    colour, 1)
    ok, buf = cv2.imencode(".png", picture)
    return "data:image/png;base64," + base64.b64encode(buf.tobytes()).decode() if ok else None


def summary(assets, dispatch):
    """The numbers at the top of the page."""
    stops = (dispatch or {}).get("stops", [])
    count = {r: sum(1 for s in stops if s.get("result") == r)
             for r in ("confirmed", "cleared", "to review", "not reached")}
    return {"assets": len(assets), "suspected": sum(1 for a in assets if a.get("suspect")),
            "confirmed": count["confirmed"], "cleared": count["cleared"],
            "to_review": count["to review"],
            "not_checked": count["not reached"] + len((dispatch or {}).get("unreachable", [])),
            "order": (dispatch or {}).get("order", []),
            "planned_m": (dispatch or {}).get("planned_m"),
            "driven_s": (dispatch or {}).get("driven_s"),
            "back_on_dock": (dispatch or {}).get("back_on_dock")}


def page(title, numbers, map_uri, assets, views, stops, closeups, unreachable, score_text,
         note=HONESTY):
    """The HTML page (text). views / closeups: {asset id: data URI}."""
    e = html.escape
    out = [f"<!DOCTYPE html><html lang='en'><head><meta charset='utf-8'><title>{e(title)}"
           "</title><style>body{font-family:sans-serif;margin:2em;max-width:1200px;color:#222}"
           "table{border-collapse:collapse;margin:1em 0}td,th{border:1px solid #ccc;padding:4px "
           "8px;text-align:left;vertical-align:top}th{background:#f2f2f2}.n{font-size:1.6em;"
           "font-weight:bold}.box{display:inline-block;margin:0 2em 1em 0}.note{background:"
           "#fff8e1;border-left:4px solid #f9a825;padding:.6em 1em}img{max-width:100%}"
           ".pair{display:flex;gap:1em;flex-wrap:wrap}.pair figure{margin:0;flex:1 1 300px}"
           "pre{background:#f7f7f7;padding:1em;overflow:auto}</style></head><body>",
           f"<h1>{e(title)}</h1>"]
    boxes = [("assets found", numbers["assets"]), ("suspected", numbers["suspected"]),
             ("confirmed", numbers["confirmed"]), ("cleared", numbers["cleared"]),
             ("not checked", numbers["not_checked"])]
    if numbers.get("to_review"):
        boxes.insert(4, ("to review", numbers["to_review"]))
    out += [f"<div class='box'><div class='n'>{v}</div>{e(k)}</div>" for k, v in boxes]
    if numbers["order"]:
        line = " &rarr; ".join(e(i) for i in numbers["order"]) + " &rarr; dock"
        if numbers["planned_m"] is not None:
            line += f"; planned {numbers['planned_m']:.0f} m"
        if numbers["driven_s"] is not None:
            line += f", driven in {numbers['driven_s'] / 60:.1f} min"
        if numbers["back_on_dock"] is not None:
            line += "; back on its dock" if numbers["back_on_dock"] else "; NOT back on its dock"
        out.append(f"<p><b>Rover's visit order</b> (OR-Tools on Nav2's path lengths): {line}</p>")
    out.append(f"<p class='note'>{e(note)}</p>")

    out.append("<h2>Suspicious assets: the rover's close-ups</h2>")
    if not stops and not unreachable:
        out.append("<p>No dispatch in this run.</p>")
    for stop in stops:
        result = stop.get("result", "")
        colour = RESULT_COLOUR.get(result, "#222")
        out.append(f"<h3>{e(stop['id'])} ({e(stop['class'])}): <span style='color:{colour}'>"
                   f"{e(result)}</span></h3><p>Suspected: {e(stop.get('suspect', ''))}. "
                   f"Map position ({stop['at_map'][0]:.2f}, {stop['at_map'][1]:.2f}) m.</p>")
        figures = []
        if views.get(stop["id"]):
            figures.append(("the drone's picture (survey)", views[stop["id"]]))
        if closeups.get(stop["id"]):
            figures.append(("the rover's close-up", closeups[stop["id"]]))
        elif result == "not reached":
            figures.append((f"not reached: {stop.get('why', '')}", None))
        out.append("<div class='pair'>" + "".join(
            f"<figure>{f'<img src={chr(39)}{uri}{chr(39)}>' if uri else ''}"
            f"<figcaption>{e(cap)}</figcaption></figure>" for cap, uri in figures) + "</div>")
    for asset_id in unreachable:
        out.append(f"<h3>{e(asset_id)}: <span style='color:#6d6d6d'>not checked</span></h3>"
                   "<p>No free place to see it from that Nav2 could reach.</p>")

    out.append("<h2>The map</h2>")
    if map_uri:
        out.append(f"<img src='{map_uri}' alt='the saved map'><p>Red: suspected assets; green: "
                   "the others; blue: the rover's route from its dock (square).</p>")
    else:
        out.append("<p>No saved map found.</p>")

    out.append("<h2>Every asset found</h2><table><tr><th>id</th><th>class</th><th>map x, y "
               "(m)</th><th>warehouse x, y (m)</th><th>views</th><th>confidence</th>"
               "<th>suspected</th><th>picture</th></tr>")
    for a in assets:
        uri = views.get(a["id"])
        img = f"<img src='{uri}' style='width:200px'>" if uri else ""
        out.append(f"<tr><td>{e(a['id'])}</td><td>{e(a['class'])}</td>"
                   f"<td>{a['at_map'][0]:.2f}, {a['at_map'][1]:.2f}</td>"
                   f"<td>{a['at'][0]:.1f}, {a['at'][1]:.1f}</td><td>{a.get('views', '')}</td>"
                   f"<td>{a.get('confidence', '')}</td><td>{e(a.get('suspect', ''))}</td>"
                   f"<td>{img}</td></tr>")
    out.append("</table>")
    if score_text:
        out.append("<h2>The detector against the true warehouse</h2><p>Only for this "
                   "simulation: the true asset positions grade the list; they never made it.</p>"
                   f"<pre>{e(score_text)}</pre>")
    out.append(f"<p><small>Written {e(time.strftime('%Y-%m-%d %H:%M'))} by ./run report."
               "</small></p></body></html>")
    return "\n".join(out)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("run", nargs="?", default=os.path.join(common.LOGS, "latest"),
                        help="the run's folder (default: ~/survey_logs/latest)")
    args = parser.parse_args(argv)
    run = os.path.realpath(args.run)
    dispatch_dir = os.path.join(run, "dispatch")
    dispatch = load(os.path.join(dispatch_dir, "dispatch.yaml"))
    survey = find_survey(run, dispatch)
    asset_list = load(os.path.join(survey, "assets.yaml"))
    if asset_list is None:
        print(f"report: no asset list in {survey} (./run screen makes it)", file=sys.stderr)
        return 1
    assets = asset_list.get("assets", [])
    views = {a["id"]: data_uri(os.path.join(survey, a["view"])) for a in assets if a.get("view")}
    stops = (dispatch or {}).get("stops", [])
    closeups = {s["id"]: data_uri(os.path.join(dispatch_dir, s["close_up"]))
                for s in stops if s.get("close_up")}
    score = None
    if os.path.isfile(os.path.join(survey, "screening.txt")):
        with open(os.path.join(survey, "screening.txt")) as handle:
            score = handle.read()
    title = f"Survey patrol report: run {os.path.basename(run)}"
    place = os.path.join(run, "warehouse.txt")
    real = os.path.isfile(place) and open(place).read().startswith("site:")
    text = page(title, summary(assets, dispatch), map_picture(survey, assets, dispatch), assets,
                views, stops, closeups, (dispatch or {}).get("unreachable", []), score,
                REAL_SITE if real else HONESTY)
    out = os.path.join(run, "report.html")
    with open(out, "w") as handle:
        handle.write(text)
    print(f"report: {out} ({len(text) // 1024} KiB)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
