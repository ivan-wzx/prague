
/* Original code from Yan Wang, modified by ivan
 * To support openMP, please compile with:
 * mex im2colmex.cpp CXXFLAGS="\$CXXFLAGS -fopenmp" LDFLAGS="\$LDFLAGS -fopenmp"
 */

#include "mex.h"
#include "omp.h"
//#include <ppl.h>

using namespace std;

// patches = im2col2(img, patch_size)
// The usage is the same as im2col, but this is the c++ implementation. 
void mexFunction(int nlhs, mxArray *plhs[], int nrhs, const mxArray *prhs[])
{
	if (nrhs != 2 || nlhs > 1)
		mexErrMsgTxt("Wrong number of parameters. patches = im2col2(img, patch_size);");

	//const int patchSize = 8;
	const int patchZoomFactor = 1;

	// get basic parameters
	#define IMG_IN prhs[0]
	#define P_SIZE prhs[1]
	#define PATCHES_OUT plhs[0]

	// memory allocation
	const double *pImg = mxGetPr(IMG_IN);
	int m = mxGetM(IMG_IN);
	int n = mxGetN(IMG_IN);
	int patchSize = mxGetScalar(P_SIZE);
	PATCHES_OUT = mxCreateNumericMatrix(patchSize * patchSize, (m - patchSize + 1) / patchZoomFactor * (n - patchSize + 1) / patchZoomFactor, mxSINGLE_CLASS, mxREAL);
	float *pPatches= (float*)mxGetData(PATCHES_OUT);

#pragma omp parallel for 
	for (int col = 0; col < n - patchSize + 1; col += patchZoomFactor)
	{
    	for (int row = 0; row < m - patchSize + 1; row += patchZoomFactor)
    	{
        	for (int x = 0; x < patchSize; x++)
        	{
            	for (int y = 0; y < patchSize; y++)
            	{
                	int globalX = col + x;
                	int globalY = row + y;
                	pPatches[(col / patchZoomFactor * (m - patchSize + 1) / patchZoomFactor + row / patchZoomFactor) * patchSize * patchSize + (x * patchSize + y)] = pImg[globalX * m + globalY];
            	}
        	}
    	}
	}
	return;
}

