// Project Chrono (BSD-3), its rigid contact without give (NSC). As it comes: `ChSystemNSC`'s own time stepper and its
// PSOR solver of 50 rounds. It leaves the step to its user; its demos take 1 to 20 ms, and 240 a second lies among them.
#include <cmath>
#include "chrono/collision/ChCollisionModel.h"
#include "chrono/physics/ChBodyEasy.h"
#include "chrono/physics/ChLinkLock.h"
#include "chrono/physics/ChLinkMate.h"
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/solver/ChDirectSolverLS.h"
#include "chrono/solver/ChIterativeSolverVI.h"
#include "chrono/solver/ChSolverADMM.h"
// Its headers bring std::chrono's name into play, so the shared file comes after them.
#include "scene.hpp"

using namespace chrono;

int main(int argc, char** argv) {
    Options o = read_options(argc, argv);
    Scene s = read_scene(o.scene);
    // Its envelope is 3 cm and its margin 1 cm unless told otherwise; a scene of thinner things needs less.
    double least = 1e9;
    for (const Body& b : s.bodies)
        if (b.shape == 'b' && b.dynamic) least = std::min(least, *std::min_element(b.size, b.size + 3));
    ChCollisionModel::SetDefaultSuggestedEnvelope(o.num("envelope", std::min(0.03, 0.3 * least)));
    ChCollisionModel::SetDefaultSuggestedMargin(o.num("margin", std::min(0.01, 0.1 * least)));
    ChSystemNSC world;
    world.SetGravitationalAcceleration(ChVector3d(s.g[0], s.g[1], s.g[2]));
    world.SetCollisionSystemType(ChCollisionSystem::Type::BULLET);
    world.SetNumThreads(o.threads, o.threads, o.threads);
    world.SetSleepingAllowed(o.num("sleeping", 0) != 0);
    int solver = (int)o.num("solver", 0);
    if (solver == 1) world.SetSolverType(ChSolver::Type::BARZILAIBORWEIN);
    if (solver == 2) world.SetSolverType(ChSolver::Type::APGD);
    if (solver == 3) world.SetSolver(chrono_types::make_shared<ChSolverADMM>());
    if (solver == 4) world.SetSolverType(ChSolver::Type::SPARSE_QR);
    if (solver == 5) world.SetSolverType(ChSolver::Type::SPARSE_LU);
    if (o.num("stepper", 0) == 1) world.SetTimestepperType(ChTimestepper::Type::EULER_IMPLICIT_PROJECTED);
    if (o.num("stepper", 0) == 2) world.SetTimestepperType(ChTimestepper::Type::HHT);
    if (o.num("stepper", 0) == 3) world.SetTimestepperType(ChTimestepper::Type::TRAPEZOIDAL);
    if (auto vi = std::dynamic_pointer_cast<ChIterativeSolver>(world.GetSolver())) {
        if (o.iters) vi->SetMaxIterations(o.iters);
        if (o.num("warm", 0) != 0) vi->EnableWarmStart(true);
    }
    if (o.num("recovery", 0) > 0) world.SetMaxPenetrationRecoverySpeed(o.num("recovery", 0.6));
    std::vector<std::shared_ptr<ChBody>> bodies;
    for (const Body& b : s.bodies) {
        auto of = chrono_types::make_shared<ChContactMaterialNSC>();
        of->SetFriction((float)b.friction);
        std::shared_ptr<ChBody> body;
        ChQuaterniond turn(b.q[3], b.q[0], b.q[1], b.q[2]);
        if (b.shape == 'b') {
            body = chrono_types::make_shared<ChBodyEasyBox>(2 * b.size[0], 2 * b.size[1], 2 * b.size[2], b.density,
                                                            false, true, of);
        } else if (b.shape == 's') {
            body = chrono_types::make_shared<ChBodyEasySphere>(b.size[0], b.density, false, true, of);
        } else {
            std::vector<ChVector3d> pts;
            for (auto& p : b.pts) pts.emplace_back(p[0], p[1], p[2]);
            body = chrono_types::make_shared<ChBodyEasyConvexHull>(pts, b.density, false, true, of);
        }
        body->SetPos(ChVector3d(b.p[0], b.p[1], b.p[2]));
        body->SetRot(turn);
        body->SetPosDt(ChVector3d(b.v[0], b.v[1], b.v[2]));
        body->SetAngVelParent(ChVector3d(b.w[0], b.w[1], b.w[2]));
        body->SetFixed(!b.dynamic);
        body->EnableCollision(true);
        if (b.group > 0) {
            int family = b.group % 14 + 1;
            body->GetCollisionModel()->SetFamily(family);
            body->GetCollisionModel()->DisallowCollisionsWith(family);
        }
        world.AddBody(body);
        bodies.push_back(body);
    }
    for (const Joint& j : s.joints) {
        const double z[3] = {0, 0, 1};
        auto q = arc(z, j.axis);
        ChFramed at(ChVector3d(j.at[0], j.at[1], j.at[2]), ChQuaterniond(q[3], q[0], q[1], q[2]));
        std::shared_ptr<ChLinkBase> link;
        if (j.hinge) {
            auto mate = chrono_types::make_shared<ChLinkMateRevolute>();
            mate->Initialize(bodies[j.b], bodies[j.a], at);
            link = mate;
        } else {
            auto mate = chrono_types::make_shared<ChLinkMateSpherical>();
            mate->Initialize(bodies[j.b], bodies[j.a], false, at.GetPos(), at.GetPos());
            link = mate;
        }
        world.AddLink(std::dynamic_pointer_cast<ChLink>(link));
    }
    int steps = o.hz / 60 * (o.substeps ? o.substeps : 1);
    return run(
        s, o,
        [&] {
            for (int i = 0; i < steps; ++i) world.DoStepDynamics(1.0 / (60.0 * steps));
        },
        [&](int i, double* r) {
            auto &p = bodies[i]->GetPos(), &v = bodies[i]->GetPosDt();
            auto& q = bodies[i]->GetRot();
            auto w = bodies[i]->GetAngVelParent();
            double x[13] = {p.x(), p.y(), p.z(), q.e1(), q.e2(), q.e3(), q.e0(), v.x(), v.y(), v.z(), w.x(), w.y(), w.z()};
            std::copy(x, x + 13, r);
        });
}
