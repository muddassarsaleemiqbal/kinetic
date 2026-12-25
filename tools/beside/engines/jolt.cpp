// Jolt (MIT). As it comes: 60 steps a second of one collision step, with PhysicsSettings' own 10 velocity and 2
// position rounds; only its damping of 5 % a second is turned off, since no other engine here takes speed away unasked.
#include <Jolt/Jolt.h>

#include <Jolt/Core/Factory.h>
#include <Jolt/Core/JobSystemThreadPool.h>
#include <Jolt/Core/TempAllocator.h>
#include <Jolt/Physics/Body/BodyCreationSettings.h>
#include <Jolt/Physics/Collision/GroupFilter.h>
#include <Jolt/Physics/Collision/Shape/BoxShape.h>
#include <Jolt/Physics/Collision/Shape/ConvexHullShape.h>
#include <Jolt/Physics/Collision/Shape/SphereShape.h>
#include <Jolt/Physics/Constraints/HingeConstraint.h>
#include <Jolt/Physics/Constraints/PointConstraint.h>
#include <Jolt/Physics/PhysicsSettings.h>
#include <Jolt/Physics/PhysicsSystem.h>
#include <Jolt/RegisterTypes.h>

#include <cmath>
#include "scene.hpp"

using namespace JPH;

namespace {
constexpr ObjectLayer STILL = 0, MOVING = 1;

struct Broad final : BroadPhaseLayerInterface {
    uint GetNumBroadPhaseLayers() const override { return 2; }
    BroadPhaseLayer GetBroadPhaseLayer(ObjectLayer l) const override { return BroadPhaseLayer((uint8)l); }
#if defined(JPH_EXTERNAL_PROFILE) || defined(JPH_PROFILE_ENABLED)
    const char* GetBroadPhaseLayerName(BroadPhaseLayer) const override { return "layer"; }
#endif
};
struct BroadPairs final : ObjectVsBroadPhaseLayerFilter {
    bool ShouldCollide(ObjectLayer a, BroadPhaseLayer b) const override { return a == MOVING || b == BroadPhaseLayer(MOVING); }
};
struct Pairs final : ObjectLayerPairFilter {
    bool ShouldCollide(ObjectLayer a, ObjectLayer b) const override { return a == MOVING || b == MOVING; }
};
// Bodies of one group pass through one another.
struct OwnGroup final : GroupFilter {
    bool CanCollide(const CollisionGroup& a, const CollisionGroup& b) const override {
        return a.GetGroupID() != b.GetGroupID();
    }
};
} // namespace

int main(int argc, char** argv) {
    Options o = read_options(argc, argv);
    ::Scene s = read_scene(o.scene);
    RegisterDefaultAllocator();
    Factory::sInstance = new Factory();
    RegisterTypes();
    TempAllocatorImplWithMallocFallback temp(256 * 1024 * 1024);
    JobSystemThreadPool jobs(cMaxPhysicsJobs, cMaxPhysicsBarriers, o.threads - 1);
    Broad broad;
    BroadPairs broad_pairs;
    Pairs pairs;
    PhysicsSystem world;
    const uint most = (uint)s.bodies.size() + 16;
    world.Init(most, 0, most * 32, most * 16, broad, broad_pairs, pairs);
    world.SetGravity(Vec3((float)s.g[0], (float)s.g[1], (float)s.g[2]));
    PhysicsSettings settings = world.GetPhysicsSettings();
    settings.mAllowSleeping = o.sleep != 0;
    if (o.iters) settings.mNumVelocitySteps = (uint)o.iters;
    settings.mNumPositionSteps = (uint)o.num("position", settings.mNumPositionSteps);
    settings.mPenetrationSlop = (float)o.num("slop", settings.mPenetrationSlop);
    world.SetPhysicsSettings(settings);
    BodyInterface& all = world.GetBodyInterfaceNoLock();
    Ref<OwnGroup> own = new OwnGroup;
    std::vector<BodyID> ids;
    std::vector<JPH::Body*> bodies;
    std::map<std::vector<double>, ShapeRefC> shapes;
    for (const ::Body& b : s.bodies) {
        std::vector<double> key{(double)b.shape, b.size[0], b.size[1], b.size[2], b.density};
        for (auto& p : b.pts) key.insert(key.end(), p.begin(), p.end());
        ShapeRefC& shape = shapes[key];
        if (!shape) {
            Ref<ConvexShapeSettings> made;
            if (b.shape == 'b') {
                // Its boxes are rounded by 5 cm; one thinner than that has to be rounded by less.
                float r = std::min(cDefaultConvexRadius, 0.2f * (float)*std::min_element(b.size, b.size + 3));
                made = new BoxShapeSettings(Vec3((float)b.size[0], (float)b.size[1], (float)b.size[2]), r);
            } else if (b.shape == 's') {
                made = new SphereShapeSettings((float)b.size[0]);
            } else {
                Array<Vec3> pts;
                for (auto& p : b.pts) pts.push_back(Vec3((float)p[0], (float)p[1], (float)p[2]));
                made = new ConvexHullShapeSettings(pts);
            }
            made->mDensity = (float)b.density;
            auto result = made->Create();
            if (result.HasError()) { std::cerr << result.GetError() << "\n"; return 1; }
            shape = result.Get();
        }
        // Jolt places a body by its shape's origin and turns it about its centre of mass, which are one here.
        BodyCreationSettings d(shape, RVec3((float)b.p[0], (float)b.p[1], (float)b.p[2]),
                               Quat((float)b.q[0], (float)b.q[1], (float)b.q[2], (float)b.q[3]).Normalized(),
                               b.dynamic ? EMotionType::Dynamic : EMotionType::Static, b.dynamic ? MOVING : STILL);
        d.mFriction = (float)b.friction;
        d.mLinearDamping = d.mAngularDamping = 0;
        d.mLinearVelocity = Vec3((float)b.v[0], (float)b.v[1], (float)b.v[2]);
        d.mAngularVelocity = Vec3((float)b.w[0], (float)b.w[1], (float)b.w[2]);
        d.mApplyGyroscopicForce = o.num("gyroscopic", 0) != 0; // Off as it comes.
        if (b.group > 0) d.mCollisionGroup = CollisionGroup(own, (uint32)b.group, 0);
        JPH::Body* body = all.CreateBody(d);
        if (!body) { std::cerr << "no room for a body\n"; return 1; }
        ids.push_back(body->GetID());
        bodies.push_back(body);
    }
    if (!ids.empty()) {
        std::vector<BodyID> still, moving;
        for (size_t i = 0; i < ids.size(); ++i) (s.bodies[i].dynamic ? moving : still).push_back(ids[i]);
        if (!still.empty())
            all.AddBodiesFinalize(still.data(), (int)still.size(), all.AddBodiesPrepare(still.data(), (int)still.size()),
                                  EActivation::DontActivate);
        if (!moving.empty())
            all.AddBodiesFinalize(moving.data(), (int)moving.size(),
                                  all.AddBodiesPrepare(moving.data(), (int)moving.size()), EActivation::Activate);
    }
    for (const ::Joint& j : s.joints) {
        RVec3 at((float)j.at[0], (float)j.at[1], (float)j.at[2]);
        TwoBodyConstraintSettings* made;
        if (j.hinge) {
            auto* h = new HingeConstraintSettings;
            h->mPoint1 = h->mPoint2 = at;
            h->mHingeAxis1 = h->mHingeAxis2 = Vec3((float)j.axis[0], (float)j.axis[1], (float)j.axis[2]);
            h->mNormalAxis1 = h->mNormalAxis2 = h->mHingeAxis1.GetNormalizedPerpendicular();
            made = h;
        } else {
            auto* p = new PointConstraintSettings;
            p->mPoint1 = p->mPoint2 = at;
            made = p;
        }
        Ref<TwoBodyConstraintSettings> hold = made;
        world.AddConstraint(made->Create(*bodies[j.a], *bodies[j.b]));
    }
    world.OptimizeBroadPhase();
    int steps = o.hz / 60, sub = o.substeps ? o.substeps : 1;
    EPhysicsUpdateError worst = EPhysicsUpdateError::None;
    int code = run(
        s, o,
        [&] {
            for (int i = 0; i < steps; ++i) worst |= world.Update(1.0f / (float)o.hz, sub, &temp, &jobs);
        },
        [&](int i, double* r) {
            RVec3 p = all.GetPosition(ids[i]);
            Quat q = all.GetRotation(ids[i]);
            Vec3 v = all.GetLinearVelocity(ids[i]), w = all.GetAngularVelocity(ids[i]);
            double x[13] = {p.GetX(), p.GetY(), p.GetZ(), q.GetX(), q.GetY(), q.GetZ(), q.GetW(),
                            v.GetX(), v.GetY(), v.GetZ(), w.GetX(), w.GetY(), w.GetZ()};
            std::copy(x, x + 13, r);
        });
    if (worst != EPhysicsUpdateError::None) std::cerr << "a buffer was full: " << (uint32)worst << "\n";
    return code;
}
