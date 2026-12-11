#pragma once
#include <Eigen/Dense>
#include <vector>
#include <string>
#include <cstdio>
#include <cstdint>
#include <cstring>
#include <cmath>
#include <algorithm>

// Saves XYZ points to a binary LAS 1.2 file (.las).
// Supported by CloudCompare, Leica Cyclone CloudStation, PDAL, and most LiDAR viewers.
// LAS and LAZ hold identical data — LAZ is just LAS compressed by LASzip.
// Returns true on success.
inline bool saveToLAS(const std::vector<Eigen::Vector3f>& points, const std::string& filepath)
{
    if (points.empty()) return false;

    // Compute bounding box
    float xmin = points[0].x(), xmax = xmin;
    float ymin = points[0].y(), ymax = ymin;
    float zmin = points[0].z(), zmax = zmin;
    for (const auto& p : points) {
        if (p.x() < xmin) xmin = p.x(); if (p.x() > xmax) xmax = p.x();
        if (p.y() < ymin) ymin = p.y(); if (p.y() > ymax) ymax = p.y();
        if (p.z() < zmin) zmin = p.z(); if (p.z() > zmax) zmax = p.z();
    }

    // 1 mm precision; floor offset keeps all scaled integers non-negative
    const double scale = 0.001;
    const double offX  = std::floor((double)xmin);
    const double offY  = std::floor((double)ymin);
    const double offZ  = std::floor((double)zmin);

    FILE* f = fopen(filepath.c_str(), "wb");
    if (!f) return false;

#pragma pack(push, 1)
    struct LasHeader {                      // ASPRS LAS 1.2 public header block — 227 bytes
        char     fileSig[4];               // "LASF"
        uint16_t fileSourceID;
        uint16_t globalEncoding;
        uint32_t guidData1;
        uint16_t guidData2;
        uint16_t guidData3;
        uint8_t  guidData4[8];
        uint8_t  versionMajor;             // 1
        uint8_t  versionMinor;             // 2
        char     systemIdentifier[32];
        char     generatingSoftware[32];
        uint16_t fileCreationDOY;
        uint16_t fileCreationYear;
        uint16_t headerSize;               // 227
        uint32_t offsetToPointData;        // 227 — no VLRs
        uint32_t numVLRs;                  // 0
        uint8_t  pointDataFormatID;        // 0 — X Y Z + intensity + flags
        uint16_t pointDataRecordLen;       // 20
        uint32_t numPointRecords;
        uint32_t numPointsByReturn[5];
        double   xScale, yScale, zScale;
        double   xOffset, yOffset, zOffset;
        double   maxX, minX;
        double   maxY, minY;
        double   maxZ, minZ;
    };

    struct LasPoint0 {                     // Point Data Record Format 0 — 20 bytes
        int32_t  x, y, z;                 // X = (metres - offset) / scale
        uint16_t intensity;
        uint8_t  returnBits;              // bits 0-2: return#, 3-5: num returns, 6: scan dir, 7: edge
        uint8_t  classification;
        int8_t   scanAngleRank;
        uint8_t  userData;
        uint16_t pointSourceID;
    };
#pragma pack(pop)

    static_assert(sizeof(LasHeader) == 227, "LAS 1.2 header must be 227 bytes");
    static_assert(sizeof(LasPoint0) ==  20, "LAS Point Format 0 must be 20 bytes");

    LasHeader hdr = {};
    memcpy(hdr.fileSig, "LASF", 4);
    hdr.versionMajor         = 1;
    hdr.versionMinor         = 2;
    strncpy(hdr.generatingSoftware, "lidar-frame-shaper", 32);
    hdr.headerSize           = 227;
    hdr.offsetToPointData    = 227;
    hdr.numVLRs              = 0;
    hdr.pointDataFormatID    = 0;
    hdr.pointDataRecordLen   = 20;
    hdr.numPointRecords      = (uint32_t)points.size();
    hdr.numPointsByReturn[0] = (uint32_t)points.size();
    hdr.xScale = hdr.yScale = hdr.zScale = scale;
    hdr.xOffset = offX;  hdr.yOffset = offY;  hdr.zOffset = offZ;
    hdr.maxX = xmax;  hdr.minX = xmin;
    hdr.maxY = ymax;  hdr.minY = ymin;
    hdr.maxZ = zmax;  hdr.minZ = zmin;

    fwrite(&hdr, sizeof(LasHeader), 1, f);

    for (const auto& pt : points) {
        LasPoint0 p        = {};
        p.x                = (int32_t)std::round(((double)pt.x() - offX) / scale);
        p.y                = (int32_t)std::round(((double)pt.y() - offY) / scale);
        p.z                = (int32_t)std::round(((double)pt.z() - offZ) / scale);
        p.returnBits       = (1) | (1 << 3);  // return 1 of 1, single-return pulse
        fwrite(&p, sizeof(LasPoint0), 1, f);
    }

    fclose(f);
    return true;
}
