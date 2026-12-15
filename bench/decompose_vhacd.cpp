// The reference's convex decomposition, V-HACD 2.3 as Blast ships it, on a
// mesh: what bench/decompose.ae measures aephysics.decompose against.
//
//   decompose_vhacd MESH.obj OUT.bin [HULLS=8] [RESOLUTION=100000] [RUNS=3]
//
// Reads the OBJ's vertices and faces (polygons fanned), runs V-HACD with
// its own defaults (Parameters::Init) but for the hull count, OpenCL off,
// single threaded as Blast builds it, and writes OUT.bin: the mesh, the
// fastest run's time and the hulls' points, for bench/decompose.ae
// (MESH_FILE=OUT.bin) to measure both sets of hulls the same way.
//
// Layout, little-endian: int magic 0x44434D50, int vertex count, int
// triangle count, double xyz per vertex, int abc per triangle, double
// milliseconds, int hull count, then per hull int point count and double
// xyz per point.
//
// Built by scripts/build_physx.sh from reference/physx/blast's VHACD.
#include "VHACD.h"

#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>

static bool read_obj(const char* path, std::vector<double>& points, std::vector<uint32_t>& triangles)
{
	FILE* f = fopen(path, "rb");
	if (!f) return false;
	char line[4096];
	std::vector<long> corners;
	while (fgets(line, sizeof line, f))
	{
		if (line[0] == 'v' && line[1] == ' ')
		{
			double x, y, z;
			if (sscanf(line + 2, "%lf %lf %lf", &x, &y, &z) == 3)
			{
				points.push_back(x);
				points.push_back(y);
				points.push_back(z);
			}
		}
		else if (line[0] == 'f' && line[1] == ' ')
		{
			corners.clear();
			char* p = line + 2;
			while (*p)
			{
				while (*p == ' ' || *p == '\t') ++p;
				if (*p == '\0' || *p == '\n' || *p == '\r') break;
				long index = strtol(p, &p, 10);
				long count = (long)(points.size() / 3);
				corners.push_back(index < 0 ? count + index : index - 1);
				while (*p && *p != ' ' && *p != '\t') ++p;
			}
			for (size_t i = 1; i + 1 < corners.size(); ++i)
			{
				triangles.push_back((uint32_t)corners[0]);
				triangles.push_back((uint32_t)corners[i]);
				triangles.push_back((uint32_t)corners[i + 1]);
			}
		}
	}
	fclose(f);
	return !points.empty() && !triangles.empty();
}

int main(int argc, char** argv)
{
	if (argc < 3)
	{
		fprintf(stderr, "usage: decompose_vhacd MESH.obj OUT.bin [HULLS] [RESOLUTION] [RUNS]\n");
		return 2;
	}
	std::vector<double> points;
	std::vector<uint32_t> triangles;
	if (!read_obj(argv[1], points, triangles))
	{
		fprintf(stderr, "decompose_vhacd: cannot read %s\n", argv[1]);
		return 1;
	}
	VHACD::IVHACD::Parameters params;
	params.m_maxConvexHulls = argc > 3 ? (uint32_t)atoi(argv[3]) : 8;
	params.m_resolution = argc > 4 ? (uint32_t)atoi(argv[4]) : 100000;
	params.m_oclAcceleration = false;
	int runs = argc > 5 ? atoi(argv[5]) : 3;
	if (runs < 1) runs = 1;

	uint32_t vertex_count = (uint32_t)(points.size() / 3);
	uint32_t triangle_count = (uint32_t)(triangles.size() / 3);
	double best = 1.0e30;
	VHACD::IVHACD* vhacd = VHACD::CreateVHACD();
	for (int r = 0; r < runs; ++r)
	{
		vhacd->Clean();
		auto t0 = std::chrono::steady_clock::now();
		vhacd->Compute(points.data(), vertex_count, triangles.data(), triangle_count, params);
		auto t1 = std::chrono::steady_clock::now();
		double ms = std::chrono::duration<double, std::milli>(t1 - t0).count();
		if (ms < best) best = ms;
	}

	FILE* out = fopen(argv[2], "wb");
	if (!out)
	{
		fprintf(stderr, "decompose_vhacd: cannot write %s\n", argv[2]);
		return 1;
	}
	int32_t header[3] = { 0x44434D50, (int32_t)vertex_count, (int32_t)triangle_count };
	fwrite(header, sizeof header, 1, out);
	fwrite(points.data(), sizeof(double), points.size(), out);
	fwrite(triangles.data(), sizeof(uint32_t), triangles.size(), out);
	fwrite(&best, sizeof best, 1, out);
	int32_t hull_count = (int32_t)vhacd->GetNConvexHulls();
	fwrite(&hull_count, sizeof hull_count, 1, out);
	size_t point_total = 0;
	for (int32_t h = 0; h < hull_count; ++h)
	{
		VHACD::IVHACD::ConvexHull ch;
		vhacd->GetConvexHull((uint32_t)h, ch);
		int32_t n = (int32_t)ch.m_nPoints;
		fwrite(&n, sizeof n, 1, out);
		fwrite(ch.m_points, sizeof(double), 3 * (size_t)n, out);
		point_total += (size_t)n;
	}
	fclose(out);
	printf("vhacd: %s: %u vertices, %u triangles, %d hulls, %zu points, %.3f ms (fastest of %d)\n", argv[1], vertex_count,
	       triangle_count, hull_count, point_total, best, runs);
	vhacd->Clean();
	vhacd->Release();
	return 0;
}
