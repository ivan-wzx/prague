#include "stdafx.h"
#include "Utilities.h"

#ifdef HALFRES
float Util::XF = 1.0f / 367.195 * 2;
float Util::YF = 1.0f / 367.195 * 2;
float Util::ZF = 1.0f; // / 1000;
#else
float Util::XF = 1.0f / 570.3; //367.195;
float Util::YF = 1.0f / 570.3; //367.195;
float Util::ZF = 1.0f; // / 1000;
#endif
float Util::TimeScale = 50;