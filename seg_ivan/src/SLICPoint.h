#pragma once
#include "stdafx.h"

struct SLICPoint {
	float l, a, b, x, y, z, nx, ny, nz, x2d, y2d;
#ifdef SLICWEIGHTS
	static float labcost, xyzcost, flowcost, normalcost;
	static int count;
#endif
	SLICPoint() : l(0), a(0), b(0), x(0), y(0), z(0), nx(0), ny(0), nz(0), x2d(0), y2d(0) {}
	SLICPoint(float _x, float _y, float _z, float _x2d, float _y2d)
		:x(_x), y(_y), z(_z), x2d(_x2d), y2d(_y2d) {}
	float Distance(const SLICPoint &p) {
		float lab = (p.l - l) * (p.l - l) + (p.a - a) * (p.a - a) + (p.b - b) * (p.b - b);
		float xyz = (p.x - x) * (p.x - x) + (p.y - y) * (p.y - y) + (p.z - z) * (p.z - z);
		float n = 1 - p.nx * nx - p.ny * ny - p.nz * nz;   // a distance
#ifdef SLICWEIGHTS
		labcost += lab;
		xyzcost += xyz;
		flowcost += f;
		normalcost += n;
		count++;
#endif
		if (lab * labWeight > xyz * xyzWeight) return lab*labWeight;
		else return xyz*xyzWeight;
		//return labWeight * lab + xyzWeight * xyz + nWeight * n;
	}
	static float labWeight, xyzWeight, nWeight;
};