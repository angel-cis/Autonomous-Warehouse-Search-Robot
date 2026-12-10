#include <search/core.hpp>

#include <cassert>
#include <cmath>
#include <vector>

/**
 * Checks core.hpp with plain assert(), so it needs no test framework and no
 * ROS. A build that defines NDEBUG (Release, RelWithDebInfo) compiles every
 * check out, and the test then passes without testing anything.
 */
int main() {
    search_core::Grid grid;
    grid.width = 2;
    grid.height = 2;
    grid.resolution = 1.0;
    grid.origin_x = 10.0;
    grid.origin_y = 20.0;
    grid.origin_yaw = search_core::PI / 2.0;
    grid.data = {0, -1, 100, 0};

    assert(search_core::isCellFree(grid, 0, 0));
    assert(!search_core::isCellFree(grid, 1, 0));
    assert(!search_core::isCellFree(grid, 0, 1));
    assert(!search_core::isCellFree(grid, -1, 0));

    double world_x = 0.0;
    double world_y = 0.0;
    assert(search_core::cellToWorld(grid, 0, 0, world_x, world_y));
    assert(std::abs(world_x - 9.5) < 1e-9);
    assert(std::abs(world_y - 20.5) < 1e-9);

    const auto depth = search_core::summarizeDepth(
        {1.0, 1.01, 0.99, 1.02, 4.0}, 4, 0.75, 0.1);
    assert(depth);
    assert(std::abs(depth->median_m - 1.01) < 1e-9);
    assert(!search_core::summarizeDepth({1.0, 1.1, 2.0}, 3, 0.8, 0.1));

    double point_x = 0.0;
    double point_y = 0.0;
    double point_z = 0.0;
    search_core::projectPixel(12.0, 8.0, 2.0, 2.0, 4.0, 10.0, 4.0,
                              point_x, point_y, point_z);
    assert(point_x == 2.0 && point_y == 2.0 && point_z == 2.0);

    std::vector<search_core::Person> people;
    int next_id = 1;
    int updated_id = 0;
    assert(search_core::addObservation(people, 1.0, 2.0, 1.0, 0.0, 0.6, 0.2,
                                       next_id, updated_id));
    assert(!search_core::addObservation(people, 1.1, 2.0, 1.1, 0.0, 0.6, 0.2,
                                        next_id, updated_id));
    assert(search_core::addObservation(people, 1.1, 2.0, 1.3, 0.0, 0.6, 0.2,
                                       next_id, updated_id));
    assert(people.size() == 1);
    assert(people.front().hits == 2);
    assert(updated_id == people.front().id);
    assert(search_core::positionScatter(people.front()) > 0.0);
    return 0;
}
