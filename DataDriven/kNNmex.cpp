/* 
 * To support openMP, please compile with:
 * mex kNNmex.cpp CXXFLAGS="\$CXXFLAGS -fopenmp" LDFLAGS="\$LDFLAGS -fopenmp"
 */

#include "mex.h"
#include "omp.h"
#include <vector>
#include <utility>
#include <algorithm>
#include <cmath>

using namespace std;

bool myFunction(const std::pair<float, int> &p1, const std::pair<float, int> &p2) {
	return p1.first < p2.first;
}

// [v,i] = kNNmex(db, query)
void mexFunction(int nlhs, mxArray *plhs[], int nrhs, const mxArray *prhs[])
{
	if (nrhs != 2 || nlhs != 2)
		mexErrMsgTxt("Wrong number of parameters.");

	// get basic parameters
	#define DB_IN prhs[0]
	#define Q_IN prhs[1]
	//#define K_IN prhs[2]
	#define V_OUT plhs[0]
	#define IND_OUT plhs[1]

	// memory allocation
	const float *db = (float*)mxGetPr(DB_IN);
	int m = mxGetM(DB_IN);
	int n = mxGetN(DB_IN);
	const float *query = (float*)mxGetPr(Q_IN);
	if (mxGetM(Q_IN) != m) {
		mexErrMsgTxt("Query dimension not the same as database!\n");
		return;
	}
	//int k = mxGetScalar(K_IN);
	V_OUT = mxCreateNumericMatrix(1, n, mxSINGLE_CLASS, mxREAL);
	IND_OUT = mxCreateNumericMatrix(1, n, mxINT32_CLASS, mxREAL);
	float *s_dists = (float*)mxGetData(V_OUT);
	int *s_ind = (int*)mxGetData(IND_OUT);

	vector<pair<float,int> > dists(n);
#pragma omp parallel for 
	for (int i = 0; i < n; i++)
	{
		float dist = 0;
    	for (int j = 0; j < m; j++)
			dist += (query[j] - db[i*m+j]) * (query[j] - db[i*m+j]);
		dists[i].first = sqrt(dist);
        dists[i].second = i;
	}
	sort(dists.begin(), dists.end(), myFunction);

#pragma omp parallel for
	for (int i=0; i<n; i++) {
		s_dists[i] = dists[i].first;
		s_ind[i] = dists[i].second + 1;
	}
	return;
}

