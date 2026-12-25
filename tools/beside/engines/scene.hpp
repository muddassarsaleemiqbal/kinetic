// What every C++ runner shares: reading a scene file, the command line, the clock, and writing what came out.
// The format is described in ../README.md.
#pragma once
#include <algorithm>
#include <array>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <map>
#include <sstream>
#include <string>
#include <vector>

struct Body {
    bool dynamic = false;
    int group = 0; // Bodies of one group above zero pass through one another.
    double density = 1000, friction = 0.6;
    double p[3], q[4]; // q is x y z w
    double v[3], w[3];
    char shape = 'b';                       // b box, s sphere, h hull
    double size[3] = {0, 0, 0};             // a box's half sizes, a sphere's radius
    std::vector<std::array<double, 3>> pts; // a hull's corners
};

struct Joint {
    bool hinge = false;
    int a = 0, b = 0;
    double at[3], axis[3];
};

struct Scene {
    double g[3] = {0, -9.80665, 0};
    int frames = 0;
    int every = 0; // Keep every so many frames; 0 keeps the first and the last only.
    std::vector<Body> bodies;
    std::vector<Joint> joints;
};

struct Options {
    std::string scene, out;
    int threads = 1, hz = 60, substeps = 0, iters = 0, sleep = 1;
    double cap = 0; // Give up after this many seconds of stepping; 0 never does.
    std::map<std::string, std::string> more;
    double num(const std::string& key, double own) const {
        auto it = more.find(key);
        return it == more.end() ? own : std::atof(it->second.c_str());
    }
};

inline Scene read_scene(const std::string& path) {
    Scene s;
    std::ifstream f(path);
    std::string line;
    while (std::getline(f, line)) {
        std::istringstream in(line);
        std::string word;
        if (!(in >> word) || word[0] == '#') continue;
        if (word == "gravity") in >> s.g[0] >> s.g[1] >> s.g[2];
        else if (word == "frames") in >> s.frames;
        else if (word == "every") in >> s.every;
        else if (word == "body") {
            Body b;
            std::string kind, shape;
            in >> kind >> b.group >> b.density >> b.friction;
            b.dynamic = kind == "dynamic";
            for (double& x : b.p) in >> x;
            for (double& x : b.q) in >> x;
            for (double& x : b.v) in >> x;
            for (double& x : b.w) in >> x;
            in >> shape;
            if (shape == "box") {
                for (double& x : b.size) in >> x;
            } else if (shape == "sphere") {
                b.shape = 's';
                in >> b.size[0];
            } else if (shape == "wedge") {
                // Half width at the wide -y face, half height, half depth, taper; about its centre of mass.
                double hx, hy, hz, t;
                in >> hx >> hy >> hz >> t;
                double wide = 2 * hx, narrow = 2 * (hx - t);
                double rise = 2 * hy * (wide + 2 * narrow) / (3 * (wide + narrow)) - hy;
                b.shape = 'h';
                for (double z : {-hz, hz})
                    for (double x : {-1.0, 1.0}) {
                        b.pts.push_back({x * hx, -hy - rise, z});
                        b.pts.push_back({x * (hx - t), hy - rise, z});
                    }
            } else if (shape == "hull") {
                b.shape = 'h';
                int n;
                in >> n;
                b.pts.resize(n);
                for (auto& p : b.pts) in >> p[0] >> p[1] >> p[2];
            }
            if (!in) { std::cerr << "cannot read: " << line << "\n"; std::exit(2); }
            s.bodies.push_back(b);
        } else if (word == "joint") {
            Joint j;
            std::string kind;
            in >> kind >> j.a >> j.b;
            j.hinge = kind == "hinge";
            for (double& x : j.at) in >> x;
            for (double& x : j.axis) in >> x;
            if (!in) { std::cerr << "cannot read: " << line << "\n"; std::exit(2); }
            s.joints.push_back(j);
        }
    }
    return s;
}

inline Options read_options(int argc, char** argv) {
    Options o;
    for (int i = 1; i < argc; ++i) {
        std::string a = argv[i];
        auto eq = a.find('=');
        std::string k = a.substr(0, eq), v = eq == std::string::npos ? "" : a.substr(eq + 1);
        if (k == "scene") o.scene = v;
        else if (k == "out") o.out = v;
        else if (k == "threads") o.threads = std::atoi(v.c_str());
        else if (k == "hz") o.hz = std::atoi(v.c_str());
        else if (k == "substeps") o.substeps = std::atoi(v.c_str());
        else if (k == "iters") o.iters = std::atoi(v.c_str());
        else if (k == "sleep") o.sleep = std::atoi(v.c_str());
        else if (k == "cap") o.cap = std::atof(v.c_str());
        else o.more[k] = v;
    }
    return o;
}

// Joint frame helpers: a unit quaternion (x y z w) that turns `from` onto `to`, both unit.
inline std::array<double, 4> arc(const double from[3], const double to[3]) {
    double d = from[0] * to[0] + from[1] * to[1] + from[2] * to[2];
    std::array<double, 4> q{from[1] * to[2] - from[2] * to[1], from[2] * to[0] - from[0] * to[2],
                            from[0] * to[1] - from[1] * to[0], 1 + d};
    if (q[3] < 1e-12) {
        bool flat = std::abs(from[0]) < 0.9;
        q = flat ? std::array<double, 4>{0, from[2], -from[1], 0} : std::array<double, 4>{-from[2], 0, from[0], 0};
    }
    double n = std::sqrt(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]);
    for (double& x : q) x /= n;
    return q;
}

// A point or a direction from the world into a body's own axes.
inline std::array<double, 3> unturn(const double q[4], double x, double y, double z) {
    double a = -q[0], b = -q[1], c = -q[2], w = q[3];
    double tx = 2 * (b * z - c * y), ty = 2 * (c * x - a * z), tz = 2 * (a * y - b * x);
    return {x + w * tx + b * tz - c * ty, y + w * ty + c * tx - a * tz, z + w * tz + a * ty - b * tx};
}
inline std::array<double, 3> local_point(const Body& b, const double at[3]) {
    return unturn(b.q, at[0] - b.p[0], at[1] - b.p[1], at[2] - b.p[2]);
}

// Steps the scene frame by frame, timing each frame, and writes the kept frames.
// `step` advances one sixtieth of a second; `state(i, out)` gives body i's place, turn, velocity and spin.
template <class Step, class State>
int run(const Scene& s, const Options& o, Step step, State state) {
    std::vector<double> ms;
    std::ofstream out(o.out, std::ios::binary);
    std::vector<double> row(13 * s.bodies.size());
    auto keep = [&] {
        for (size_t i = 0; i < s.bodies.size(); ++i) state(static_cast<int>(i), row.data() + 13 * i);
        out.write(reinterpret_cast<const char*>(row.data()), static_cast<std::streamsize>(row.size() * 8));
    };
    keep();
    double spent = 0;
    bool whole = true;
    for (int f = 1; f <= s.frames; ++f) {
        auto t = std::chrono::steady_clock::now();
        step();
        ms.push_back(std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t).count());
        spent += ms.back() / 1000;
        bool stop = o.cap > 0 && spent > o.cap;
        if ((s.every > 0 && f % s.every == 0) || f == s.frames || stop) keep();
        if (stop && f < s.frames) { whole = false; break; }
    }
    std::cout << "{\"whole\": " << (whole ? "true" : "false") << ", \"ms\": [";
    for (size_t i = 0; i < ms.size(); ++i) std::cout << (i ? "," : "") << ms[i];
    std::cout << "]}\n";
    return 0;
}
