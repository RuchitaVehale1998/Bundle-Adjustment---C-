#pragma once
#include "ba/types.hpp"
#include <string>

namespace ba {

// Load a scene from a JSON file in the assignment's format.
Scene loadScene(const std::string& path);

// Write a scene to JSON in the same format (this is the answer.json deliverable).
void saveScene(const Scene& scene, const std::string& path);

}  // namespace ba
