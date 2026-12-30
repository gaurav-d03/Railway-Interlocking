#!/usr/bin/env python3
"""Generate an interlocking and its safety properties from a station layout.

    python3 tools/gen_station.py layouts/three_line.json

writes  rtl/gen/<name>.v              the interlocking
        formal/gen/<name>_props.vh    the properties it must satisfy

A station has any number of parallel lines between a west end and an east end.
Each end has an approach track, one point zone, an arrival signal, and one
departure signal per line. The layout says how the points must lie to reach
each line; the routes, conflicts and overlaps are worked out here.

The state machines are the same hand-written modules used by interlocking_top.
"""
import json
import sys
from itertools import combinations
from pathlib import Path


class LayoutError(Exception):
    pass


class Route:
    def __init__(self, st, kind, end, line):
        here, there = st[end], st["east" if end == "west" else "west"]
        track = st["tracks"][line]
        self.kind, self.end, self.line = kind, end, line
        self.zone = here["zone"]
        self.points = dict(here["points"][line])
        if kind == "arrive":
            self.signal, self.start, self.dest = here["home"], here["approach"], track
            self.overlap = there["zone"]
            self.points.update(there["points"][line])     # overlap points too
            self.text = f"{end} to {line}"
        else:
            self.signal, self.start, self.dest = here["departures"][line], track, here["approach"]
            self.overlap = None
            self.text = f"{line} to {end}"
        self.need = {self.zone, self.dest} | ({self.overlap} if self.overlap else set())

    def continues(self, other):
        """True if `other` is the onward departure after this arrival."""
        return (self.kind == "arrive" and other.kind == "depart"
                and self.line == other.line and self.end != other.end)


def check(st):
    for key in ("name", "lines", "through_line", "tracks", "west", "east"):
        if key not in st:
            raise LayoutError(f"missing '{key}'")
    if st["through_line"] not in st["lines"]:
        raise LayoutError("through_line is not one of the lines")
    seen, names = {}, []
    for end in ("west", "east"):
        e = st[end]
        names += [e["home"]] + [e["departures"][l] for l in st["lines"]]
        for line in st["lines"]:
            for p, pos in e["points"][line].items():
                if pos not in ("N", "R"):
                    raise LayoutError(f"points {p}: position must be N or R")
                if seen.setdefault(p, end) != end:
                    raise LayoutError(f"points {p} appear at both ends")
        for a, b in combinations(st["lines"], 2):
            pa, pb = e["points"][a], e["points"][b]
            if not any(pa[p] != pb[p] for p in pa.keys() & pb.keys()):
                raise LayoutError(f"{end}: points do not separate '{a}' from '{b}'")
    tracks = list(st["tracks"].values()) + [st[e][k] for e in ("west", "east") for k in ("approach", "zone")]
    for what, items in (("signal", names), ("track", tracks)):
        if len(set(items)) != len(items):
            raise LayoutError(f"{what} names are not unique")


def build(st):
    lines = st["lines"]
    routes = ([Route(st, "arrive", "west", l) for l in lines]
              + [Route(st, "arrive", "east", l) for l in lines]
              + [Route(st, "depart", "east", l) for l in lines]
              + [Route(st, "depart", "west", l) for l in lines])
    tracks = ([st["west"]["approach"], st["west"]["zone"]] + [st["tracks"][l] for l in lines]
              + [st["east"]["zone"], st["east"]["approach"]])
    points = {}                                           # name -> zone
    for end in ("west", "east"):
        for line in lines:
            for p in st[end]["points"][line]:
                points.setdefault(p, st[end]["zone"])
    return routes, tracks, points


def conflict(a, b):
    """Two routes conflict if they share any track, unless one continues the other."""
    if a is b:
        return True
    if a.continues(b) or b.continues(a):
        return False
    return bool((a.need | {a.start}) & (b.need | {b.start}))


def holds_out(a, b):
    """True if the overlap of arrival `a`, held after it, keeps route `b` out."""
    return (a.overlap is not None and not a.continues(b)
            and a.overlap in b.need | {b.start})


def mask(bits, width):
    s = "".join("1" if i in bits else "0" for i in reversed(range(width)))
    groups = [s[max(0, i - 4):i] for i in range(width, 0, -4)]
    return f"{width}'b" + "_".join(reversed(groups))


def verilog(st, routes, tracks, points):
    name, n, nt = st["name"], len(routes), len(tracks)
    homes = [st["west"]["home"], st["east"]["home"]]
    other = [l for l in st["lines"] if l != st["through_line"]]
    departs = [r.signal for r in routes if r.kind == "depart"]
    ends = {st["west"]["home"]: "west", st["east"]["home"]: "east"}
    idx = lambda sig, line=None: [i for i, r in enumerate(routes) if r.signal == sig and line in (None, r.line)]
    any_of = lambda terms: " | ".join(terms) or "1'b0"
    vec = lambda f: "{" + ", ".join(f(r) for r in reversed(routes)) + "}"
    pl = [p.lower() for p in points]
    o = []
    w = o.append

    w(f"// GENERATED by tools/gen_station.py from the '{name}' layout. Do not edit.")
    w("//")
    w("//  Route  Signal  Movement          Points                 Must be clear")
    for i, r in enumerate(routes):
        pts = " ".join(f"{p}={v}" for p, v in r.points.items())
        need = " ".join(t for t in tracks if t in r.need and t != r.overlap)
        w(f"//  {i:>4}   {r.signal:<6}  {r.text:<16}  {pts:<21}  {need}" + (f" + overlap {r.overlap}" if r.overlap else ""))
    w(f"module {name} #(")
    w("    parameter POINT_TIMEOUT = 64,    // in ticks")
    w("    parameter RELEASE_TIME  = 120    // in ticks")
    w(") (")
    w("    input  wire       clk, rst_n, tick,")
    w(f"    input  wire [{n-1}:0] route_req, route_cancel,")
    w(f"    input  wire [{nt-1}:0] track_clear,   // {{{', '.join(reversed(tracks))}}}")
    for p in pl:
        w(f"    input  wire       {p}_det_n, {p}_det_r,")
    for p in pl:
        w(f"    output wire       {p}_motor_n, {p}_motor_r,")
    for s in homes + departs:
        w(f"    output wire [1:0] {s.lower()},")
    for h in homes:
        for l in other:
            w(f"    output wire       {h.lower()}_{l},")
    w(f"    output wire [{n-1}:0] route_locked,")
    w(f"    output reg  [{n-1}:0] route_rejected,")
    for p in pl:
        w(f"    output wire       {p}_fault,")
    w(f"    output wire [{3*n-1}:0] route_state")
    w(");")
    w("    localparam [1:0] RED = 2'b00, YELLOW = 2'b01, GREEN = 2'b10;")
    w("    localparam " + ", ".join(f"{t} = {i}" for i, t in enumerate(tracks)) + ";")
    w("")
    w(f"    wire [{nt-1}:0] tc;")
    if pl:
        w("    wire " + ", ".join(f"{p}_raw_n, {p}_raw_r" for p in pl) + ";")
    nb = nt + 2 * len(pl)
    w(f"    sync_2ff #(.WIDTH({nb})) u_sync (")
    w("        .clk(clk), .rst_n(rst_n),")
    w("        .d({" + ", ".join(["track_clear"] + [f"{p}_det_n, {p}_det_r" for p in pl]) + "}),")
    w("        .q({" + ", ".join(["tc"] + [f"{p}_raw_n, {p}_raw_r" for p in pl]) + "})")
    w("    );")
    w("")
    w("    // Tracks each route needs clear, and the routes it conflicts with.")
    w(f"    function [{nt-1}:0] need_clear(input integer r);")
    w("        case (r)")
    for i, r in enumerate(routes):
        w(f"            {i}: need_clear = {mask([tracks.index(t) for t in r.need], nt)};")
    w(f"            default: need_clear = {{{nt}{{1'b1}}}};")
    w("        endcase")
    w("    endfunction")
    w(f"    function [{n-1}:0] conflicts(input integer r);")
    w("        case (r)")
    for i, r in enumerate(routes):
        w(f"            {i}: conflicts = {mask([j for j, q in enumerate(routes) if conflict(r, q)], n)};")
    w(f"            default: conflicts = {{{n}{{1'b1}}}};")
    w("        endcase")
    w("    endfunction")
    w("    // Overlaps, held after an arrival, that keep each route out.")
    w(f"    function [{n-1}:0] overlap_conflicts(input integer r);")
    w("        case (r)")
    for i, r in enumerate(routes):
        w(f"            {i}: overlap_conflicts = {mask([j for j, q in enumerate(routes) if holds_out(q, r)], n)};")
    w(f"            default: overlap_conflicts = {{{n}{{1'b1}}}};")
    w("        endcase")
    w("    endfunction")
    w("")
    w(f"    wire [{n-1}:0] first = route_req & (~route_req + 1'b1);")
    w(f"    wire [{n-1}:0] grant, path_clear, proceed, overlap;")
    w("    always @(posedge clk or negedge rst_n)")
    w(f"        if (!rst_n) route_rejected <= {n}'d0;")
    w("        else        route_rejected <= route_req & ~grant;")
    w("")
    if pl:
        w("    wire " + ", ".join(f"{p}_n, {p}_r" for p in pl) + ";")
    w(f"    wire [{n-1}:0] points_ok = " + vec(lambda r: " & ".join(f"{p.lower()}_{v.lower()}" for p, v in r.points.items()) or "1'b1") + ";")
    w(f"    wire [{n-1}:0] entry     = " + vec(lambda r: f"tc[{r.zone}]") + ";")
    w(f"    wire [{n-1}:0] dest      = " + vec(lambda r: f"tc[{r.dest}]") + ";")
    w("")
    w("    // A train relies on a departure signal from the moment it is signalled in.")
    w(f"    wire [{n-1}:0] approach;")
    for i, r in enumerate(routes):
        if r.kind == "arrive":
            w(f"    assign approach[{i}] = tc[{r.start}];")
        else:
            j, a = next((j, a) for j, a in enumerate(routes) if a.continues(r))
            w(f"    assign approach[{i}] = tc[{r.start}] & ((tc[{a.start}] & tc[{a.zone}]) | ~route_locked[{j}]);")
    w("")
    w("    genvar i;")
    w("    generate")
    w(f"        for (i = 0; i < {n}; i = i + 1) begin : g_route")
    w(f"            localparam [{nt-1}:0] NEED = need_clear(i);")
    w(f"            localparam [{n-1}:0] CONF = conflicts(i);")
    w(f"            localparam [{n-1}:0] OVER = overlap_conflicts(i);")
    w("            assign path_clear[i] = &(tc | ~NEED);")
    w("            assign grant[i]      = first[i] & path_clear[i] & ~|(CONF & route_locked) & ~|(OVER & overlap);")
    arrivals = sum(r.kind == "arrive" for r in routes)    # these come first
    w(f"            route_ctrl #(.RELEASE_TIME(RELEASE_TIME), .HAS_OVERLAP(i < {arrivals})) u_route (")
    w("                .clk(clk), .rst_n(rst_n), .tick(tick),")
    w("                .grant(grant[i]), .cancel(route_cancel[i]),")
    w("                .approach_clear(approach[i]), .entry_clear(entry[i]),")
    w("                .dest_clear(dest[i]), .path_clear(path_clear[i]),")
    w("                .points_ok(points_ok[i]), .locked(route_locked[i]),")
    w("                .proceed(proceed[i]), .overlap(overlap[i]), .state(route_state[3*i +: 3])")
    w("            );")
    w("        end")
    w("    endgenerate")
    for P, zone in points.items():
        p = P.lower()
        by = {v: [i for i, r in enumerate(routes) if r.points.get(P) == v] for v in "NR"}
        w("")
        held = [i for i, r in enumerate(routes) if r.overlap == zone]
        w(f"    wire {p}_free = ~|(route_locked & {mask(by['N'] + by['R'], n)}) & ~|(overlap & {mask(held, n)});")
        w(f"    point_ctrl #(.TIMEOUT(POINT_TIMEOUT)) u_points_{p} (")
        w("        .clk(clk), .rst_n(rst_n), .tick(tick),")
        for v in "NR":
            w(f"        .call_{v.lower()}({p}_free & (" + any_of(f"grant[{i}]" for i in by[v]) + ")),")
        w(f"        .zone_clear(tc[{zone}]), .raw_n({p}_raw_n), .raw_r({p}_raw_r),")
        w(f"        .motor_n({p}_motor_n), .motor_r({p}_motor_r),")
        w(f"        .det_n({p}_n), .det_r({p}_r), .fault({p}_fault)")
        w("    );")
    w("")
    for h in homes:
        a = idx(h, st["through_line"])[0]
        d = next(j for j, q in enumerate(routes) if routes[a].continues(q))
        anyp = " | ".join(f"proceed[{i}]" for i in idx(h))
        w(f"    assign {h.lower()} = (proceed[{a}] & proceed[{d}]) ? GREEN : ({anyp}) ? YELLOW : RED;")
        for l in other:
            w(f"    assign {h.lower()}_{l} = proceed[{idx(h, l)[0]}];")
    for s in departs:
        w(f"    assign {s.lower()} = proceed[{idx(s)[0]}] ? GREEN : RED;")
    w("")
    w("`ifdef FORMAL")
    w(f'    `include "{name}_props.vh"')
    w("`endif")
    w("endmodule")
    return "\n".join(o) + "\n"


def properties(st, routes, tracks, points):
    """Safety rules stated track by track and signal by signal.

    They never use the conflict table: they say that no piece of track may be
    promised to two trains, which is what the table is there to achieve.
    """
    n = len(routes)
    other = [l for l in st["lines"] if l != st["through_line"]]
    zones = {st[e]["zone"]: [i for i, r in enumerate(routes) if st[e]["zone"] in r.need] for e in ("west", "east")}
    o = []
    w = o.append
    w(f"// GENERATED by tools/gen_station.py from the '{st['name']}' layout. Do not edit.")
    w("")
    w("// Which movements the signals are authorising, read from the aspects.")
    for i, r in enumerate(routes):
        s = r.signal.lower()
        if r.kind == "depart":
            w(f"wire off{i} = ({s} != RED);")
        elif r.line == st["through_line"]:
            w(f"wire off{i} = ({s} != RED)" + "".join(f" & !{s}_{l}" for l in other) + ";")
        else:
            w(f"wire off{i} = ({s} != RED) & {s}_{r.line};")
    w("")
    w("reg f_valid = 1'b0;")
    for p in points:
        w(f"reg f_{p.lower()}_n, f_{p.lower()}_r;")
    for z in zones:
        w(f"reg f_{z.lower()}_clear, f_{z.lower()}_locked;")
    w("always @(posedge clk) begin")
    w("    f_valid <= rst_n;")
    for p in points:
        w(f"    f_{p.lower()}_n <= {p.lower()}_motor_n; f_{p.lower()}_r <= {p.lower()}_motor_r;")
    for z, rs in zones.items():
        held = [f"overlap[{i}]" for i, r in enumerate(routes) if r.overlap == z]
        w(f"    f_{z.lower()}_clear <= tc[{z}]; f_{z.lower()}_locked <= " + " | ".join([f"route_locked[{i}]" for i in rs] + held) + ";")
    w("end")
    w("initial assume (!rst_n);")
    w("")
    w("always @(*) if (rst_n) begin")
    w("    // No track is promised to two trains, by a locked route or by a signal.")
    w("    // An arrival and the onward departure on one line are the same train.")
    for i, j in combinations(range(n), 2):
        a, b = routes[i], routes[j]
        if a.kind != b.kind and a.line == b.line and a.end != b.end:
            continue
        for t in tracks:
            if (t in a.need or t == a.start) and (t in b.need or t == b.start):
                w(f"    g0_{t}_{i}_{j}: assert (!(route_locked[{i}] & route_locked[{j}]));")
                w(f"    g1_{t}_{i}_{j}: assert (!(off{i} & off{j}));")
    w("    // Each signal needs its tracks clear and its points proven and at rest.")
    for i, r in enumerate(routes):
        w(f"    g2_{i}: assert (!off{i} | (" + " & ".join(f"tc[{t}]" for t in tracks if t in r.need) + "));")
        for p, v in r.points.items():
            q, a, b = p.lower(), v.lower(), "nr"[v == "N"]
            w(f"    g3_{i}_{q}: assert (!off{i} | ({q}_raw_{a} & !{q}_raw_{b} & !{q}_motor_n & !{q}_motor_r));")
    w("    // A held overlap is not promised to any route but the onward departure.")
    for i, a in enumerate(routes):
        for j, b in enumerate(routes):
            if a.overlap and i != j and not (b.kind == "depart" and b.line == a.line and b.end != a.end):
                if a.overlap in b.need:
                    w(f"    g7_{i}_{j}: assert (!(overlap[{i}] & route_locked[{j}]));")
    w("    // Points: never driven both ways, never started under a train, a route or")
    w("    // a held overlap.")
    for p, z in points.items():
        q, y = p.lower(), z.lower()
        w(f"    g4_{q}: assert (!({q}_motor_n & {q}_motor_r));")
        w(f"    g5_{q}: assert (!f_valid | !(({q}_motor_n & !f_{q}_n) | ({q}_motor_r & !f_{q}_r)) | (f_{y}_clear & !f_{y}_locked));")
    w("    // A green arrival signal means the next signal is green as well.")
    for end in ("west", "east"):
        a = next(i for i, r in enumerate(routes) if r.kind == "arrive" and r.end == end and r.line == st["through_line"])
        d = next(i for i, r in enumerate(routes) if routes[a].continues(r))
        h, s = routes[a].signal.lower(), routes[d].signal.lower()
        w(f"    g6_{end}: assert ({h} != GREEN | (off{a} & {s} == GREEN));")
        w(f"    c_{end}_through: cover ({h} == GREEN);")
    for i in range(n):
        w(f"    c_{i}: cover (off{i});")
    w("end")
    return "\n".join(o) + "\n"


def main():
    if len(sys.argv) < 2:
        sys.exit(__doc__)
    root = Path(__file__).resolve().parent.parent
    for path in sys.argv[1:]:
        st = json.loads(Path(path).read_text())
        try:
            check(st)
        except (LayoutError, KeyError) as e:
            sys.exit(f"{path}: {'missing ' if isinstance(e, KeyError) else ''}{e}")
        parts = build(st)
        (root / "rtl/gen").mkdir(exist_ok=True)
        (root / "formal/gen").mkdir(exist_ok=True)
        (root / f"rtl/gen/{st['name']}.v").write_text(verilog(st, *parts))
        (root / f"formal/gen/{st['name']}_props.vh").write_text(properties(st, *parts))
        routes, tracks, points = parts
        ok = sum(not conflict(a, b) for a, b in combinations(routes, 2))
        print(f"{st['name']}: {len(routes)} routes, {len(tracks)} tracks, {len(points)} points, "
              f"{ok} compatible route pairs")


if __name__ == "__main__":
    main()
