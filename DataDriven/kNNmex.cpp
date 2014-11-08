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

struct Pred {
	Pred(std::pair<float, int> &p) : nth(p) {};
	bool operator()(std::pair<float, int> &p) {return p.first < nth.first;}
	std::pair<float, int> nth;
};

struct Pred2 {
	Pred2(float p) : nth(p) {};
	bool operator()(float p) {return p < nth;}
	float nth;
};

// [v,i] = kNNmex(db, query, k)
void mexFunction(int nlhs, mxArray *plhs[], int nrhs, const mxArray *prhs[])
{
	if (nrhs != 3 || nlhs >2)
		mexErrMsgTxt("Wrong number of parameters.");

	// get basic parameters
	#define DB_IN prhs[0]
	#define Q_IN prhs[1]
	#define K_IN prhs[2]
	#define V_OUT plhs[0]
	#define IND_OUT plhs[1]

	if (nlhs = 2) {
		// memory allocation
		const float *db = (float*)mxGetPr(DB_IN);
		int m = mxGetM(DB_IN);
		int n = mxGetN(DB_IN);
		const float *query = (float*)mxGetPr(Q_IN);
		if (mxGetM(Q_IN) != m) {
			mexErrMsgTxt("Query dimension not the same as database!\n");
			return;
		}
		int q_n = mxGetN(Q_IN);
		int k = mxGetScalar(K_IN);
		V_OUT = mxCreateNumericMatrix(q_n, k, mxSINGLE_CLASS, mxREAL);
		IND_OUT = mxCreateNumericMatrix(q_n, k, mxINT32_CLASS, mxREAL);
		float *s_dists = (float*)mxGetData(V_OUT);
		int *s_ind = (int*)mxGetData(IND_OUT);

		vector<pair<float,int> > dists(n);
		for (int q = 0; q < q_n; q++) {
			for (int i = 0; i < n; i++)
			{
				float dist = 0;
    			for (int j = 0; j < m; j++)
					dist += (query[q*m+j] - db[i*m+j]) * (query[q*m+j] - db[i*m+j]);
				dists[i].first = sqrt(dist);
    	    	dists[i].second = i;
			}
			//sort(dists.begin(), dists.end(), myFunction);
			nth_element(dists.begin(), dists.begin() + k, dists.end(), myFunction);
			partition(dists.begin(), dists.end(), Pred(*(dists.begin()+k)));

			for (int i=0; i<k; i++) {
				s_dists[q*k+i] = dists[i].first;
				s_ind[q*k+i] = dists[i].second + 1;
			}
		}
	} // end for 2 output parameters

	else {
		// memory allocation
		const float *db = (float*)mxGetPr(DB_IN);
		int m = mxGetM(DB_IN);
		int n = mxGetN(DB_IN);
		const float *query = (float*)mxGetPr(Q_IN);
		if (mxGetM(Q_IN) != m) {
			mexErrMsgTxt("Query dimension not the same as database!\n");
			return;
		}
		int k = mxGetScalar(K_IN);
		V_OUT = mxCreateNumericMatrix(1, k, mxSINGLE_CLASS, mxREAL);
		float *s_dists = (float*)mxGetData(V_OUT);

		vector<float> dists(n);
//#pragma omp parallel for 
		for (int i = 0; i < n; i++)
		{
			float dist = 0;
    		for (int j = 0; j < m; j++)
				dist += (query[j] - db[i*m+j]) * (query[j] - db[i*m+j]);
			dists[i] = sqrt(dist);
		}
		//sort(dists.begin(), dists.end(), myFunction);
		nth_element(dists.begin(), dists.begin() + k, dists.end());
		partition(dists.begin(), dists.end(), Pred2(*(dists.begin()+k)));

		for (int i=0; i<k; i++) {
			s_dists[i] = dists[i];
		}
	}

	return;
}

