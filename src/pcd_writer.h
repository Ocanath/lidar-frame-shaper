#pragma once
#include <Eigen/Dense>
#include <vector>
#include <string>
#include <cstdio>

// Saves a single LiDAR frame (list of XYZ points) to an ASCII .pcd file.
// Returns true on success.
inline bool saveToPCD(const std::vector<Eigen::Vector3f>& frame, const std::string& filepath)
{
    if (frame.empty()) return false;

    FILE* f = fopen(filepath.c_str(), "w");
    if (!f) return false;

    fprintf(f, "# .PCD v0.7 - Point Cloud Data file format\n");
    fprintf(f, "VERSION 0.7\n");
    fprintf(f, "FIELDS x y z\n");
    fprintf(f, "SIZE 4 4 4\n");
    fprintf(f, "TYPE F F F\n");
    fprintf(f, "COUNT 1 1 1\n");
    fprintf(f, "WIDTH %zu\n", frame.size());
    fprintf(f, "HEIGHT 1\n");
    fprintf(f, "VIEWPOINT 0 0 0 1 0 0 0\n");
    fprintf(f, "POINTS %zu\n", frame.size());
    fprintf(f, "DATA ascii\n");

    for (const auto& pt : frame)
        fprintf(f, "%.6f %.6f %.6f\n", pt.x(), pt.y(), pt.z());

    fclose(f);
    return true;
}
