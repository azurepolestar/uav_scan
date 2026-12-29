#include <iostream>
#include <vector>
#include <cmath>
#include <limits>
#include <random>
#include <algorithm>
#include "parameters.h"


class ScanPlanning
{
public:
    vector<point> scan_path;
    vector<double> scan_knots;

    void initBSpline();
    void updateBSpline(double);
};