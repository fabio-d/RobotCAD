// RobotCAD HTML export: a route's path at any pose [CAB-3, CAB-4, CAB-7], and its wires' display mesh [CAB-5, CAB-8].
// No DOM: the WebGL test (tests/sandbox) runs this file in QJSEngine against the C++ code. Uses kinematics.js.
//
// Keep in sync with geom::routePath and the quick meshes of geom::routeBodies (src/geom/Cables.cpp): this is a
// copy of their geometry (stations, corners, Bezier spans, parallel transport, twist easing, rings). The checks
// (folds, bend and twist limits, kinks, length) are not copied: the page shows the cable, the app checks it.

function v3add(a, b) { return [a[0] + b[0], a[1] + b[1], a[2] + b[2]]; }
function v3sub(a, b) { return [a[0] - b[0], a[1] - b[1], a[2] - b[2]]; }
function v3scale(a, s) { return [a[0] * s, a[1] * s, a[2] * s]; }
function v3dot(a, b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }
function v3cross(a, b) { return [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]; }
function v3norm(a) { return Math.sqrt(v3dot(a, a)); }
function v3unit(a) { var n = v3norm(a); return n > 0 ? v3scale(a, 1 / n) : [0, 0, 0]; }
function v3isZero(a) { return a[0] === 0 && a[1] === 0 && a[2] === 0; }
function clamp(x, lo, hi) { return Math.min(hi, Math.max(lo, x)); }

// v without its component along unit u, normalised; zero if v is (nearly) along u.
function normalPart(v, u) {
    var w = v3sub(v, v3scale(u, v3dot(v, u)));
    var n = v3norm(w);
    return n < 1e-9 ? [0, 0, 0] : v3scale(w, 1 / n);
}

function signedAngle(a, b, n) { return Math.atan2(v3dot(v3cross(a, b), n), v3dot(a, b)); }

// Eigen's unitOrthogonal() for 3-vectors.
function unitOrthogonal(v) {
    var eps = 1e-12;
    if (!(Math.abs(v[0]) <= Math.abs(v[2]) * eps) || !(Math.abs(v[1]) <= Math.abs(v[2]) * eps)) {
        var k = 1 / Math.sqrt(v[0] * v[0] + v[1] * v[1]);
        return [-v[1] * k, v[0] * k, 0];
    }
    var k2 = 1 / Math.sqrt(v[2] * v[2] + v[1] * v[1]);
    return [0, -v[2] * k2, v[1] * k2];
}

// Rotation of v about unit axis by angle (Rodrigues).
function rotateAbout(v, axis, angle) {
    var c = Math.cos(angle), s = Math.sin(angle);
    return v3add(v3add(v3scale(v, c), v3scale(v3cross(axis, v), s)), v3scale(axis, v3dot(axis, v) * (1 - c)));
}

// Eigen's Quaterniond::FromTwoVectors(a, b) * v: the smallest rotation taking a's direction to b's.
function rotateFromTo(a, b, v) {
    a = v3unit(a);
    b = v3unit(b);
    var c = v3dot(a, b);
    if (c < -1 + 1e-12) {   // opposite: half a turn about any axis normal to a
        var axis = unitOrthogonal(a);
        return rotateAbout(v, axis, Math.PI);
    }
    var ax = v3cross(a, b), s = v3norm(ax);
    if (s < 1e-300) return v.slice();
    return rotateAbout(v, v3scale(ax, 1 / s), Math.atan2(s, c));
}

function remainder2pi(x) { var t = 2 * Math.PI; return x - t * Math.round(x / t); }

// The path of a route in its owner's frame, from its stations' frames there ({o, x, y, z} and kind "end", "corner"
// or "through" with r for a corner). null when it cannot be laid (the app says why).
function layPath(st) {
    var n = st.length;
    var curve = [];
    for (var i = 0; i + 1 < n; ++i)
        curve.push(st[i].kind !== "corner" && st[i + 1].kind !== "corner" && (st[i].kind === "through" || st[i + 1].kind === "through"));
    var d = [], L = [];
    for (i = 0; i + 1 < n; ++i) {
        var v = v3sub(st[i + 1].o, st[i].o);
        L.push(v3norm(v));
        if (L[i] < 1e-6) return null;
        d.push(v3scale(v, 1 / L[i]));
    }
    var theta = [], tl = [];
    for (i = 0; i < n; ++i) { theta.push(0); tl.push(0); }
    for (i = 1; i + 1 < n; ++i) {
        if (st[i].kind !== "corner") continue;
        theta[i] = Math.acos(clamp(v3dot(d[i - 1], d[i]), -1, 1));
        if (theta[i] > Math.PI - 1e-3 || st[i].r <= 0) return null;
        tl[i] = theta[i] < 1e-9 ? 0 : st[i].r * Math.tan(theta[i] / 2);
    }
    for (i = 0; i + 1 < n; ++i)
        if (!curve[i] && tl[i] + tl[i + 1] > L[i] + 1e-9) return null;

    var dir0 = curve[0] ? v3unit(st[0].x) : d[0];
    var y0 = normalPart(st[0].y, dir0);
    if (v3isZero(y0)) y0 = normalPart(st[0].z, dir0);
    if (v3isZero(y0)) y0 = unitOrthogonal(dir0);
    var P = [], X = [], Y0 = [], S = [], targets = [];
    var s = 0;
    function push(p, x, y) {
        if (P.length) s += v3norm(v3sub(p, P[P.length - 1]));
        P.push(p); X.push(x); Y0.push(y); S.push(s);
    }
    var yCur = y0;
    push(st[0].o, dir0, yCur);
    targets.push({sample: 0, wanted: st[0].y, station: 0});
    for (i = 0; i + 1 < n; ++i) {
        var j = i + 1;
        if (curve[i]) {
            var p0 = st[i].o, p3 = st[j].o, h = L[i] / 3;
            var p1 = v3add(p0, v3scale(v3unit(st[i].x), h)), p2 = v3sub(p3, v3scale(v3unit(st[j].x), h));
            var at = function (t) {
                var u = 1 - t;
                return v3add(v3add(v3scale(p0, u * u * u), v3scale(p1, 3 * u * u * t)), v3add(v3scale(p2, 3 * u * t * t), v3scale(p3, t * t * t)));
            };
            var d1 = function (t) {
                var u = 1 - t;
                return v3add(v3add(v3scale(v3sub(p1, p0), 3 * u * u), v3scale(v3sub(p2, p1), 6 * u * t)), v3scale(v3sub(p3, p2), 3 * t * t));
            };
            var approx = v3norm(v3sub(p1, p0)) + v3norm(v3sub(p2, p1)) + v3norm(v3sub(p3, p2));
            var m = Math.max(16, Math.ceil(approx / 0.25));
            for (var k = 1; k <= m; ++k) {
                var t = k / m;
                var x = d1(t);
                x = v3norm(x) < 1e-12 ? X[X.length - 1] : v3unit(x);
                yCur = rotateFromTo(X[X.length - 1], x, yCur);
                yCur = normalPart(yCur, x);
                push(at(t), x, yCur);
            }
        } else {
            var a = v3add(st[i].o, v3scale(d[i], tl[i])), b = v3sub(st[j].o, v3scale(d[i], tl[j]));
            if (X.length && v3norm(v3sub(X[X.length - 1], d[i])) > 1e-9) {
                yCur = normalPart(rotateFromTo(X[X.length - 1], d[i], yCur), d[i]);
                X[X.length - 1] = d[i];
                Y0[Y0.length - 1] = yCur;
            }
            var len = v3norm(v3sub(b, a));
            var ms = Math.max(1, Math.ceil(len / 0.5));
            for (k = 1; k <= ms; ++k) push(v3add(a, v3scale(v3sub(b, a), k / ms)), d[i], yCur);
        }
        if (j + 1 === n) break;
        if (st[j].kind !== "corner" || tl[j] === 0) {
            targets.push({sample: P.length - 1, wanted: st[j].y, station: j});
            continue;
        }
        var din = d[i], dout = d[j];
        var nIn = normalPart(dout, din);
        var axis = v3cross(din, nIn);
        var r = st[j].r, th = theta[j];
        var C = v3add(P[P.length - 1], v3scale(nIn, r));
        var steps = Math.max(2, Math.ceil(Math.max(th / (5 * Math.PI / 180), r * th / 0.5)));
        var yStart = yCur;
        targets.push({sample: P.length - 1, wanted: st[j].y, station: j});
        for (k = 1; k <= steps; ++k) {
            var phi = th * k / steps;
            var pa = v3add(v3sub(C, v3scale(nIn, r * Math.cos(phi))), v3scale(din, r * Math.sin(phi)));
            var xa = v3add(v3scale(din, Math.cos(phi)), v3scale(nIn, Math.sin(phi)));
            yCur = rotateAbout(yStart, axis, phi);
            push(pa, xa, yCur);
        }
        targets.push({sample: P.length - 1, wanted: st[j].y, station: j});
    }
    targets.push({sample: P.length - 1, wanted: st[n - 1].y, station: n - 1});

    var alpha = [];
    for (k = 0; k < targets.length; ++k) {
        var si = targets[k].sample;
        var want = normalPart(targets[k].wanted, X[si]);
        var raw = v3isZero(want) ? (k ? alpha[k - 1] : 0) : signedAngle(Y0[si], want, X[si]);
        alpha.push(k === 0 ? raw : alpha[k - 1] + remainder2pi(raw - alpha[k - 1]));
    }
    var Y = [];
    var seg = 0;
    for (i = 0; i < P.length; ++i) {
        while (seg + 1 < targets.length - 1 && targets[seg + 1].sample <= i) ++seg;
        var last = Math.min(seg + 1, targets.length - 1);
        var i0 = targets[seg].sample, i1 = targets[last].sample;
        var al = alpha[seg];
        if (i1 > i0 && S[i1] > S[i0]) {
            var uu = clamp((S[i] - S[i0]) / (S[i1] - S[i0]), 0, 1);
            uu = uu * uu * (3 - 2 * uu);
            al = alpha[seg] + uu * (alpha[last] - alpha[seg]);
        }
        Y.push(rotateAbout(Y0[i], X[i], al));
    }
    return {p: P, x: X, y: Y, length: s};
}

// A route at link moves D (from linkMotions): its path in the owner's frame, and the owner's frame in the world.
// route: {owner: {link, m}, stations: [{kind, r, link, f: 4x4 world frame where exported}], wires: [...]}.
function routeAtPose(route, D) {
    var W = m4mul(D[route.owner.link], route.owner.m), Wi = m4inverse(W);
    var st = [];
    for (var i = 0; i < route.stations.length; ++i) {
        var s = route.stations[i], F = m4mul(Wi, m4mul(D[s.link], s.f));
        st.push({kind: s.kind, r: s.r, o: [F[12], F[13], F[14]], x: [F[0], F[1], F[2]], y: [F[4], F[5], F[6]], z: [F[8], F[9], F[10]]});
    }
    var path = layPath(st);
    if (path) path.owner = W;
    return path;
}

// One wire's display mesh in the world: rings of its outline (a circle of 12 sides, or [CAB-8] its loop's ring)
// at the path's samples, joined by quads, flat caps. {positions, normals, indices} as plain arrays.
function wireMesh(path, w) {
    var A = path.owner, ring = [], normal = [], k;
    if (!w.ring || !w.ring.length)
        for (k = 0; k < 12; ++k) {
            var a = 2 * Math.PI * k / 12;
            normal.push([Math.cos(a), Math.sin(a)]);
            ring.push([w.r * Math.cos(a), w.r * Math.sin(a)]);
        }
    else {
        ring = w.ring;
        for (k = 0; k < ring.length; ++k) {
            var p = ring[(k + 1) % ring.length], q = ring[(k + ring.length - 1) % ring.length];
            var dy = p[0] - q[0], dz = p[1] - q[1], l = Math.sqrt(dy * dy + dz * dz) || 1;
            normal.push([dz / l, -dy / l]);
        }
    }
    var sides = ring.length, n = path.p.length;
    var pos = [], nrm = [], idx = [];
    function vertex(p, nn) {
        var wp = m4point(A, p), wn = m4vector(A, nn);
        pos.push(wp[0], wp[1], wp[2]);
        nrm.push(wn[0], wn[1], wn[2]);
    }
    function frameAt(i) {
        var y = path.y[i], z = v3cross(path.x[i], y);
        return {y: y, z: z, c: v3add(path.p[i], v3add(v3scale(y, w.y), v3scale(z, w.z)))};
    }
    for (var i = 0; i < n; ++i) {
        var f = frameAt(i);
        for (k = 0; k < sides; ++k)
            vertex(v3add(f.c, v3add(v3scale(f.y, ring[k][0]), v3scale(f.z, ring[k][1]))),
                   v3add(v3scale(f.y, normal[k][0]), v3scale(f.z, normal[k][1])));
    }
    for (i = 0; i + 1 < n; ++i)
        for (k = 0; k < sides; ++k) {
            var a0 = i * sides + k, b0 = i * sides + (k + 1) % sides;
            idx.push(a0, b0, a0 + sides, b0, b0 + sides, a0 + sides);
        }
    for (var end = 0; end < 2; ++end) {
        var ie = end ? n - 1 : 0, fe = frameAt(ie), cn = end ? path.x[ie] : v3scale(path.x[ie], -1);
        var centre = pos.length / 3;
        vertex(fe.c, cn);
        for (k = 0; k < sides; ++k) vertex(v3add(fe.c, v3add(v3scale(fe.y, ring[k][0]), v3scale(fe.z, ring[k][1]))), cn);
        for (k = 0; k < sides; ++k) {
            var ca = centre + 1 + k, cb = centre + 1 + (k + 1) % sides;
            if (end) idx.push(centre, ca, cb); else idx.push(centre, cb, ca);
        }
    }
    return {positions: pos, normals: nrm, indices: idx};
}
