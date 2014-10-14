#include "SLICPoint.h"

float SLICPoint::labWeight = 1.0 / 1.0;
float SLICPoint::xyzWeight = 1.0 / 1.0;
float SLICPoint::nWeight = 0.0;

#ifdef SLICWEIGHTS
float SLICPoint::labcost = 0.0f;
float SLICPoint::xyzcost = 0.0f;
float SLICPoint::flowcost = 0.0f;
float SLICPoint::normalcost = 0.0f;
int SLICPoint::count = 0;
#endif