// MuJoCo (Apache-2.0). As it comes: its own Newton solver, elliptic or pyramidal cone as `mj_defaultOption` sets it,
// at 480 steps a second, the whole number of steps a frame nearest its default of 500. It has no way for loose bodies
// to rest in groups of their own but its islands, and one step runs on one thread unless a pool is given it.
#include <cmath>
#include "scene.hpp"
#include <mujoco/mujoco.h>

int main(int argc, char** argv) {
    Options o = read_options(argc, argv);
    Scene s = read_scene(o.scene);
    mjSpec* spec = mj_makeSpec();
    const bool sleeps = o.sleep != 0;
    spec->option.timestep = 1.0 / o.hz;
    for (int i = 0; i < 3; ++i) spec->option.gravity[i] = s.g[i];
    if (o.iters) spec->option.iterations = o.iters;
    spec->option.integrator = (int)o.num("integrator", spec->option.integrator);
    spec->option.cone = (int)o.num("cone", spec->option.cone);
    spec->option.impratio = o.num("impratio", spec->option.impratio);
    spec->option.noslip_iterations = (int)o.num("noslip", spec->option.noslip_iterations);
    if (sleeps && o.num("sleeping", 0)) spec->option.enableflags |= mjENBL_SLEEP;
    spec->memory = (mjtSize)(o.num("memory", 4.0) * 1024 * 1024 * 1024);
    // Tree 0: joints that close loops are equality constraints, the others make the tree.
    const int n = (int)s.bodies.size();
    std::vector<int> parent(n, -1), root(n);
    std::vector<const Joint*> by(n, nullptr);
    std::vector<const Joint*> loops;
    for (int i = 0; i < n; ++i) root[i] = i;
    auto find = [&](int i) { while (root[i] != i) i = root[i] = root[root[i]]; return i; };
    // Fixed bodies are all one: the world.
    int still = -1;
    for (int i = 0; i < n; ++i)
        if (!s.bodies[i].dynamic) { if (still < 0) still = i; else root[i] = still; }
    std::vector<std::vector<std::pair<int, const Joint*>>> beside(n);
    for (const Joint& j : s.joints) {
        int a = find(j.a), b = find(j.b);
        if (a == b) { loops.push_back(&j); continue; }
        root[a] = b;
        beside[j.a].push_back({j.b, &j});
        beside[j.b].push_back({j.a, &j});
    }
    std::vector<mjsBody*> made(n, nullptr);
    std::map<std::vector<std::array<double, 3>>, std::string> hulls;
    auto name = [](const char* what, int i) { return std::string(what) + std::to_string(i); };
    // q as w x y z; everything is placed in its parent's axes.
    auto place = [&](int i, int up) {
        mjsBody* under = up < 0 ? mjs_findBody(spec, "world") : made[up];
        const Body& b = s.bodies[i];
        mjsBody* m = mjs_addBody(under, nullptr);
        mjs_setName(m->element, name("b", i).c_str());
        double q[4] = {b.q[3], b.q[0], b.q[1], b.q[2]};
        if (up < 0) {
            mju_copy3(m->pos, b.p);
            mju_copy4(m->quat, q);
        } else {
            const Body& u = s.bodies[up];
            auto p = local_point(u, b.p);
            mju_copy3(m->pos, p.data());
            double uq[4] = {u.q[3], u.q[0], u.q[1], u.q[2]}, back[4];
            mju_negQuat(back, uq);
            mju_mulQuat(m->quat, back, q);
        }
        mjsGeom* g = mjs_addGeom(m, nullptr);
        g->density = b.density;
        g->friction[0] = b.friction;
        if (o.num("condim", 0)) g->condim = (int)o.num("condim", 3);
        if (b.group > 0) { g->contype = 1 << (b.group % 30 + 1); g->conaffinity = 1; }
        else { g->contype = 1; g->conaffinity = 0x7fffffff; }
        if (b.shape == 'b') {
            g->type = mjGEOM_BOX;
            mju_copy3(g->size, b.size);
        } else if (b.shape == 's') {
            g->type = mjGEOM_SPHERE;
            g->size[0] = b.size[0];
        } else {
            std::string& mesh = hulls[b.pts];
            if (mesh.empty()) {
                mesh = name("m", (int)hulls.size());
                mjsMesh* made_mesh = mjs_addMesh(spec, nullptr);
                mjs_setName(made_mesh->element, mesh.c_str());
                std::vector<float> v;
                for (auto& p : b.pts) for (double x : p) v.push_back((float)x);
                mjs_setFloat(made_mesh->uservert, v.data(), (int)v.size());
            }
            g->type = mjGEOM_MESH;
            mjs_setString(g->meshname, mesh.c_str());
        }
        made[i] = m;
        if (b.dynamic) {
            mjsJoint* k = mjs_addJoint(m, nullptr);
            mjs_setName(k->element, name("j", i).c_str());
            if (const Joint* j = by[i]) {
                k->type = j->hinge ? mjJNT_HINGE : mjJNT_BALL;
                auto at = local_point(b, j->at);
                auto axis = unturn(b.q, j->axis[0], j->axis[1], j->axis[2]);
                mju_copy3(k->pos, at.data());
                mju_copy3(k->axis, axis.data());
            } else {
                k->type = mjJNT_FREE;
            }
        }
    };
    // Trees grow from the world first, then from the first body of whatever is left.
    std::vector<char> seen(n, 0);
    auto grow = [&](int from) {
        std::vector<std::pair<int, int>> line{{from, -1}};
        seen[from] = 1;
        for (size_t k = 0; k < line.size(); ++k) {
            auto [i, up] = line[k];
            place(i, up);
            for (auto [other, j] : beside[i])
                if (!seen[other] && s.bodies[other].dynamic) {
                    seen[other] = 1;
                    by[other] = j;
                    line.push_back({other, i});
                }
        }
    };
    for (int i = 0; i < n; ++i) if (!s.bodies[i].dynamic && !seen[i]) grow(i);
    for (int i = 0; i < n; ++i) if (!seen[i]) grow(i);
    for (const Joint* j : loops) {
        // A loop is closed by holding the point, as its guide has it; a hinge by holding two points of its axis.
        for (int k = 0; k < (j->hinge ? 2 : 1); ++k) {
            double at[3];
            for (int c = 0; c < 3; ++c) at[c] = j->at[c] + (j->hinge ? (k ? 0.05 : -0.05) * j->axis[c] : 0);
            mjsEquality* e = mjs_addEquality(spec, nullptr);
            e->type = mjEQ_CONNECT;
            e->objtype = mjOBJ_BODY;
            mjs_setString(e->name1, name("b", j->a).c_str());
            mjs_setString(e->name2, name("b", j->b).c_str());
            auto p = local_point(s.bodies[j->a], at);
            mju_copy3(e->data, p.data());
        }
    }
    mjModel* m = mj_compile(spec, nullptr);
    if (!m) { std::cerr << mjs_getError(spec) << "\n"; return 1; }
    mjData* d = mj_makeData(m);
    std::vector<int> id(n);
    for (int i = 0; i < n; ++i) id[i] = mj_name2id(m, mjOBJ_BODY, name("b", i).c_str());
    if (o.threads > 1) mju_threadpool(d, o.threads);
    // Starting speeds: a free body's are its own; a joint's rate is the difference of the two spins along its axes.
    for (int i = 0; i < n; ++i) {
        const Body& b = s.bodies[i];
        if (!b.dynamic) continue;
        int k = m->body_jntadr[id[i]], v = m->jnt_dofadr[k];
        auto spin = unturn(b.q, b.w[0], b.w[1], b.w[2]);
        if (m->jnt_type[k] == mjJNT_FREE) {
            mju_copy3(d->qvel + v, b.v);
            mju_copy3(d->qvel + v + 3, spin.data());
        } else {
            int up = m->body_parentid[id[i]];
            double w[3] = {b.w[0], b.w[1], b.w[2]};
            for (int c = 0; c < n; ++c) if (id[c] == up && up) { for (int x = 0; x < 3; ++x) w[x] -= s.bodies[c].w[x]; break; }
            auto own = unturn(b.q, w[0], w[1], w[2]);
            if (m->jnt_type[k] == mjJNT_HINGE) d->qvel[v] = mju_dot3(own.data(), m->jnt_axis + 3 * k);
            else mju_copy3(d->qvel + v, own.data());
        }
    }
    mj_forward(m, d);
    int steps = o.hz / 60 * (o.substeps ? o.substeps : 1);
    m->opt.timestep = 1.0 / (60.0 * steps);
    int code = run(
        s, o, [&] { for (int i = 0; i < steps; ++i) mj_step(m, d); },
        [&](int i, double* r) {
            int b = id[i];
            // A mesh's body keeps the axes it was given, so its place is the scene's own origin.
            mjtNum vel[6];
            mj_objectVelocity(m, d, mjOBJ_XBODY, b, vel, 0);
            const mjtNum *p = d->xpos + 3 * b, *q = d->xquat + 4 * b;
            double x[13] = {p[0], p[1], p[2], q[1], q[2], q[3], q[0], vel[3], vel[4], vel[5], vel[0], vel[1], vel[2]};
            std::copy(x, x + 13, r);
        });
    for (int i = 0; i < mjNWARNING; ++i)
        if (d->warning[i].number) std::cerr << mju_warningText(i, d->warning[i].lastinfo) << " x" << d->warning[i].number << "\n";
    return code;
}
