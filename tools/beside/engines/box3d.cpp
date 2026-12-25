// Box3D (MIT). As it comes: 60 steps a second of 4 substeps, as its own benchmark program runs it.
#include <cmath>
#include "scene.hpp"
#include "box3d/box3d.h"

int main(int argc, char** argv) {
    Options o = read_options(argc, argv);
    Scene s = read_scene(o.scene);
    b3WorldDef def = b3DefaultWorldDef();
    def.workerCount = o.threads;
    def.gravity = {(float)s.g[0], (float)s.g[1], (float)s.g[2]};
    def.enableSleep = o.sleep != 0;
    def.contactHertz = (float)o.num("stiff", def.contactHertz);
    b3WorldId world = b3CreateWorld(&def);
    std::vector<b3BodyId> ids;
    std::map<std::vector<std::array<double, 3>>, b3HullData*> hulls;
    for (const Body& b : s.bodies) {
        b3BodyDef d = b3DefaultBodyDef();
        d.type = b.dynamic ? b3_dynamicBody : b3_staticBody;
        d.position = {(float)b.p[0], (float)b.p[1], (float)b.p[2]};
        d.rotation = {{(float)b.q[0], (float)b.q[1], (float)b.q[2]}, (float)b.q[3]};
        d.linearVelocity = {(float)b.v[0], (float)b.v[1], (float)b.v[2]};
        d.angularVelocity = {(float)b.w[0], (float)b.w[1], (float)b.w[2]};
        b3BodyId id = b3CreateBody(world, &d);
        b3ShapeDef sd = b3DefaultShapeDef();
        sd.density = (float)b.density;
        sd.baseMaterial.friction = (float)b.friction;
        if (b.group > 0) sd.filter.groupIndex = -b.group;
        if (b.shape == 'b') {
            b3BoxHull box = b3MakeBoxHull((float)b.size[0], (float)b.size[1], (float)b.size[2]);
            b3CreateHullShape(id, &sd, &box.base);
        } else if (b.shape == 's') {
            b3Sphere ball = {{0, 0, 0}, (float)b.size[0]};
            b3CreateSphereShape(id, &sd, &ball);
        } else {
            b3HullData*& hull = hulls[b.pts];
            if (!hull) {
                std::vector<b3Vec3> pts;
                for (auto& p : b.pts) pts.push_back({(float)p[0], (float)p[1], (float)p[2]});
                hull = b3CreateHull(pts.data(), (int)pts.size(), (int)pts.size());
            }
            b3CreateHullShape(id, &sd, hull);
        }
        ids.push_back(id);
    }
    for (const Joint& j : s.joints) {
        auto base = [&](b3JointDef& d) {
            d.bodyIdA = ids[j.a];
            d.bodyIdB = ids[j.b];
            const double z[3] = {0, 0, 1}; // Its hinge turns about its frame's z.
            auto put = [&](b3Transform& f, const Body& b) {
                auto p = local_point(b, j.at);
                auto a = unturn(b.q, j.axis[0], j.axis[1], j.axis[2]);
                auto q = arc(z, a.data());
                f.p = {(float)p[0], (float)p[1], (float)p[2]};
                f.q = {{(float)q[0], (float)q[1], (float)q[2]}, (float)q[3]};
            };
            d.constraintHertz = (float)o.num("stiff", d.constraintHertz);
            put(d.localFrameA, s.bodies[j.a]);
            put(d.localFrameB, s.bodies[j.b]);
        };
        if (j.hinge) {
            b3RevoluteJointDef d = b3DefaultRevoluteJointDef();
            base(d.base);
            b3CreateRevoluteJoint(world, &d);
        } else {
            b3SphericalJointDef d = b3DefaultSphericalJointDef();
            base(d.base);
            b3CreateSphericalJoint(world, &d);
        }
    }
    int steps = o.hz / 60, sub = o.substeps ? o.substeps : 4;
    return run(
        s, o,
        [&] {
            for (int i = 0; i < steps; ++i) b3World_Step(world, 1.0f / (float)o.hz, sub);
        },
        [&](int i, double* r) {
            b3BodyId id = ids[i];
            auto p = b3Body_GetPosition(id);
            b3Quat q = b3Body_GetRotation(id);
            b3Vec3 v = b3Body_GetLinearVelocity(id), w = b3Body_GetAngularVelocity(id);
            double x[13] = {p.x, p.y, p.z, q.v.x, q.v.y, q.v.z, q.s, v.x, v.y, v.z, w.x, w.y, w.z};
            std::copy(x, x + 13, r);
        });
}
