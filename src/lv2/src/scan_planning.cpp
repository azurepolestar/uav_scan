#include "scan_planning.h"

using namespace std;

void ScanPlanning::initBSpline()
{
    double scan_low = SCAN_LOW;
    double scan_height = SCAN_HEIGHT;
    double scan_gap = SCAN_GAP;
    int scan_times = SCAN_TIMES;

    vector<point> scan_path_templete;

    // Create Templete
    for (double h = scan_low; h <= scan_height; h+=0.3) {
        scan_path_templete.push_back(point(0, 0, h));
    }
    for (double w = 0; w <= scan_gap; w+=0.3) {
        scan_path_templete.push_back(point(w, 0, scan_height));
    }
    for (double h = scan_height; h >= scan_low; h-=0.3) {
        scan_path_templete.push_back(point(scan_gap, 0, h));
    }
    for (double w = scan_gap; w <= scan_gap*2; w+=0.3) {
        scan_path_templete.push_back(point(w, 0, scan_low));
    }

    // Create Scan Path
    for (int i = 0; i < scan_times; i++) {
        for (auto& p : scan_path_templete) {
            scan_path.push_back(p + point(2.0 * scan_gap * i, 0, 0));
        }
    }

    while (scan_path[scan_path.size()-1].z == scan_path[scan_path.size()-2].z) {
        scan_path.pop_back();
    }

    // Create Knots
    for (int i = 0; i < 4; i++) {
        scan_knots.push_back(0.0);
    }
    for (int i = 1; i < scan_path.size()-2; i++) {
        scan_knots.push_back((1.0/EXP_V)*0.3 * i);
    }
    for (int i = 0; i < 3; i++) {
        scan_knots.push_back(scan_knots.back());
    }

    // Print
    cout << "Init SCAN PATH SIZE: " << scan_path.size() << endl;
    for (auto& p : scan_path) {
        p.print();
    }
    cout << "Init SCAN KNOT SIZE: " << scan_knots.size() << endl;
    for (auto& t : scan_knots) {
        cout << t << " ";
    }
    cout << endl;
}

void ScanPlanning::updateBSpline(double min_dist_to_obj)
{
    static double modified_y = 0;

    double objective_modified_y = min_dist_to_obj - DIST2WALL + T_wi[1];
    if (objective_modified_y - modified_y > 0.05)
        modified_y = modified_y + 0.05;
    else if (objective_modified_y - modified_y < -0.05)
        modified_y = modified_y - 0.05;
    else
        modified_y = objective_modified_y;

    int nearest_index = -1;
    double min_dist = 99999;
    for (int i = 0; i < scan_path.size(); i++) {
        double dist = scan_path[i] - point(T_wi[0], T_wi[1], T_wi[2]);
        if (dist < min_dist) {
            nearest_index = i;
            min_dist = dist;
        }
    }

    for (int i = 0; i < scan_path.size(); i++) {
        if (abs(i - nearest_index) > 4)
            scan_path[i].y = modified_y;
    }

    // Print
    cout << "MODIFIED Y: " << modified_y << endl;
    cout << "SCAN PATH SIZE: " << scan_path.size() << endl;
    for (auto& p : scan_path) {
        p.print();
    }
    cout << "SCAN KNOT SIZE: " << scan_knots.size() << endl;
    for (auto& t : scan_knots) {
        cout << t << " ";
    }
    cout << endl;
}