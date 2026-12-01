#include "demo/matrix_lidar_sim.hpp"
#include <cmath>
#include <iostream>
#include <stdexcept>
using namespace minphys3d;
using namespace minphys3d::demo;
void check(bool okay, const char* label = "sonar terrain geometry") { if (!okay) throw std::runtime_error(label); }
int main() {
    World world({0, 0, 0});
    HexapodSceneObjects scene;
    Body chassis; chassis.isStatic = true; chassis.shape = ShapeType::Box;
    chassis.position = {0, 1.5, 0}; chassis.halfExtents = {.1, .1, .1};
    scene.body = world.CreateBody(chassis);
    Body plane; plane.isStatic = true; plane.shape = ShapeType::Plane;
    scene.plane = world.CreateBody(plane);
    TerrainPatch patch; patch.initialize(world, {0, 0, 0}, 0);
    const Vec3 origin{0, 1, 0}, down{0, -1, 0};
    const auto flat = CastSimSonarRay(world, scene, patch, origin, down);
    check(std::abs(flat - 1) < .001);
    check(std::abs(CastMountedSimSonar(world, scene, patch, {0, 0, .2f}, {0, 0, -1}) - 1.7) < .001, "vertical mount");
    const Real half_angle = 3.14159265358979323846 / 8;
    world.GetBody(scene.body).orientation = {std::cos(half_angle), std::sin(half_angle), 0, 0};
    const Real expected = (1.5 + .2 * std::sin(2 * half_angle)) / std::cos(2 * half_angle);
    check(std::abs(CastMountedSimSonar(world, scene, patch, {.2f, 0, 0}, {0, 0, -1}) - expected) < .001, "tilted chassis mount");
    world.GetBody(scene.body).orientation = {};
    patch.update(world, {0, 0, 0}, 0, {0, 1, 0},
        {TerrainSample{{0, 0, 0}, .18, 1}}, 0);
    const auto height = patch.SampleHeightWorld(0, 0);
    const auto bumped = CastSimSonarRay(world, scene, patch, origin, down);
    check(height > .03 && bumped < flat && std::abs(bumped - (1 - height)) < .003);
    Body obstacle; obstacle.isStatic = true; obstacle.shape = ShapeType::Box;
    obstacle.position = {0, .6, 0}; obstacle.halfExtents = {.05, .05, .05};
    world.CreateBody(obstacle);
    world.Step(.001, 1);
    const auto hit = CastSimSonarRay(world, scene, patch, origin, down);
    check(std::abs(hit - .35) < .001);
    check(CastSimSonarRay(world, scene, patch, origin, {0, 1, 0}) < 0);
    std::cout << "sonar flat/bumped terrain, nearest obstacle and chassis exclusion passed\n";
}
