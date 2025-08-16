#include <iostream>
#include <vector>
#include <string>
#include <iomanip>
#include <sstream>
#include <fstream>
#include <thread>
#include <mutex>
#include <cmath> // for ceil
#include <atomic>

std::mutex results_mutex;
using namespace std;

struct Point3D {
    float coord[3];

    Point3D() { coord[0] = coord[1] = coord[2] = 0.0f; }
    Point3D(float x, float y, float z) { coord[0] = x; coord[1] = y; coord[2] = z; }

    Point3D clone() const { return Point3D(coord[0], coord[1], coord[2]); }

    Point3D sub(const Point3D& other) const {
        return Point3D(
            coord[0] - other.coord[0],
            coord[1] - other.coord[1],
            coord[2] - other.coord[2]
        );
    }

    // Exact equality (matches Java)
    bool compare(const Point3D& other) const {
        return coord[0] == other.coord[0] && coord[1] == other.coord[1] && coord[2] == other.coord[2];
    }
};

struct Triangle {
    Point3D verts[3];
    Point3D edgeVectors[2];
    float quotient = 0.0f;
    bool valid = false;

    Triangle() {
        // verts and edgeVectors already zeroed by default
    }

    // (x0,z0,x1,z1,x2,z2), y=0
    void setVerts(int x0, int z0, int x1, int z1, int x2, int z2) {
        float coords[9] = {
            static_cast<float>(x0), 0.0f, static_cast<float>(z0),
            static_cast<float>(x1), 0.0f, static_cast<float>(z1),
            static_cast<float>(x2), 0.0f, static_cast<float>(z2)
        };
        setVertsFromFloats(coords);
    }

    // 6 (XZ only) or 9 (full XYZ) ints
    void setVerts(const vector<int>& a) {
        if (a.size() == 6) {
            float coords[9] = {
                static_cast<float>(a[0]), 0.0f, static_cast<float>(a[1]),
                static_cast<float>(a[2]), 0.0f, static_cast<float>(a[3]),
                static_cast<float>(a[4]), 0.0f, static_cast<float>(a[5])
            };
            setVertsFromFloats(coords);
        }
        else if (a.size() == 9) {
            float coords[9] = {
                static_cast<float>(a[0]), static_cast<float>(a[1]), static_cast<float>(a[2]),
                static_cast<float>(a[3]), static_cast<float>(a[4]), static_cast<float>(a[5]),
                static_cast<float>(a[6]), static_cast<float>(a[7]), static_cast<float>(a[8])
            };
            setVertsFromFloats(coords);
        }
        else {
            cerr << "Triangle.setVerts() received malformed vertex values.\n";
            valid = false;
        }
    }

    Triangle cloneXZ() const {
        Triangle t;
        t.setVerts(
            static_cast<int>(verts[0].coord[0]), static_cast<int>(verts[0].coord[2]),
            static_cast<int>(verts[1].coord[0]), static_cast<int>(verts[1].coord[2]),
            static_cast<int>(verts[2].coord[0]), static_cast<int>(verts[2].coord[2])
        );
        return t;
    }

    bool planeEquationTest_xzCast(float x, float z) const {
        return pointInsideXZ(x, z);
    }
    bool planeEquationTest(float x, float y, float z) const {
        (void)y; // y is ignored (matches Java)
        return pointInsideXZ(x, z);
    }

    void refresh() {
        edgeVectors[0] = verts[1].sub(verts[0]);
        edgeVectors[1] = verts[2].sub(verts[0]);
        // cross (in XZ) => e0.z * e1.x - e1.z * e0.x
        quotient = edgeVectors[0].coord[2] * edgeVectors[1].coord[0]
            - edgeVectors[1].coord[2] * edgeVectors[0].coord[0];
    }

    // Add these to Triangle (public section, near pointInsideXZ):
    bool pointInsideYZ(float y, float z) const {
        float dy = y - verts[0].coord[1];
        float dz = z - verts[0].coord[2];

        // Use the edge vectors projected into YZ
        float denom = edgeVectors[0].coord[2] * edgeVectors[1].coord[1] - edgeVectors[1].coord[2] * edgeVectors[0].coord[1];
        if (fabsf(denom) < 1e-12f) return false;

        float f1 = (dz * edgeVectors[1].coord[1] - dy * edgeVectors[1].coord[2]) / denom;
        if (f1 < 0.0f || f1 > 1.0f) return false;

        float f2 = (dy * edgeVectors[0].coord[2] - dz * edgeVectors[0].coord[1]) / denom;
        if (f2 < 0.0f || (f1 + f2) > 1.0f) return false;

        return true;
    }

    bool pointInsideXY(float x, float y) const {
        float dx = x - verts[0].coord[0];
        float dy = y - verts[0].coord[1];

        // Use the edge vectors projected into XY
        float denom = edgeVectors[0].coord[1] * edgeVectors[1].coord[0] - edgeVectors[1].coord[1] * edgeVectors[0].coord[0];
        if (fabsf(denom) < 1e-12f) return false;

        float f1 = (dy * edgeVectors[1].coord[0] - dx * edgeVectors[1].coord[1]) / denom;
        if (f1 < 0.0f || f1 > 1.0f) return false;

        float f2 = (dx * edgeVectors[0].coord[1] - dy * edgeVectors[0].coord[0]) / denom;
        if (f2 < 0.0f || (f1 + f2) > 1.0f) return false;

        return true;
    }

private:
    void setVertsFromFloats(const float coords[9]) {
        for (int i = 0; i < 3; i++) {
            verts[i].coord[0] = coords[i * 3 + 0];
            verts[i].coord[1] = coords[i * 3 + 1];
            verts[i].coord[2] = coords[i * 3 + 2];
        }
        refresh();
        valid = true;
    }

    bool pointInsideXZ(float x, float z) const {
        float dx = x - verts[0].coord[0];
        float dz = z - verts[0].coord[2];

        float f1 = (dz * edgeVectors[1].coord[0] - dx * edgeVectors[1].coord[2]) / quotient;
        if (f1 < 0.0f || f1 > 1.0f) return false;

        float f2 = (dx * edgeVectors[0].coord[2] - dz * edgeVectors[0].coord[0]) / quotient;
        if (f2 < 0.0f || (f1 + f2) > 1.0f) return false;

        return true;
    }
};

struct Seam {
    bool valid = false;
    int alignment = 0;      // axis we parametrize along (0=X,1=Y,2=Z)
    int co_alignment = 2;   // kept for floor code compatibility (XZ partner)
    int third_axis = 1;     // the remaining axis
    double slope[3] = { 0.0, 0.0, 0.0 }; // slope[axis] = d[axis]/d[alignment]; slope[alignment]=1

    Point3D verts[2];       // the two shared vertices, ordered so d[alignment] >= 0

    void construct(const Triangle& t1, const Triangle& t2) {
        int found = 0;
        for (int i = 0; i < 3; i++) {
            if (t1.verts[i].compare(t2.verts[0])) { verts[found++] = t1.verts[i].clone(); }
            else if (t1.verts[i].compare(t2.verts[1])) { verts[found++] = t1.verts[i].clone(); }
            else if (t1.verts[i].compare(t2.verts[2])) { verts[found++] = t1.verts[i].clone(); }
        }

        if (found != 2) {
            valid = false;
            cerr << "The Tris need to share exactly 2 vertices! found=" << found << "\n";
            return;
        }

        // direction from verts[0] to verts[1]
        Point3D d = verts[1].sub(verts[0]);

        // choose axis with largest magnitude
        alignment = 0;
        if (fabs(d.coord[1]) > fabs(d.coord[alignment])) alignment = 1;
        if (fabs(d.coord[2]) > fabs(d.coord[alignment])) alignment = 2;

        // Keep the original convention for co_alignment to avoid touching floor code:
        // if aligned to X -> partner is Z; else partner is X
        co_alignment = (alignment == 0) ? 2 : 0;
        third_axis = 3 - (alignment + co_alignment);

        // ensure forward direction along the alignment axis
        if (d.coord[alignment] < 0.0f) {
            Point3D tmp = verts[0].clone();
            verts[0] = verts[1].clone();
            verts[1] = tmp.clone();
            d = verts[1].sub(verts[0]);
        }

        // general slopes: coordinate is linear in the alignment coordinate
        double denom = static_cast<double>(d.coord[alignment]);
        if (fabs(denom) < 1e-20) {
            valid = false; // degenerate seam (two identical points along alignment)
            cerr << "Seam degenerate: zero length along alignment axis.\n";
            return;
        }
        for (int a = 0; a < 3; ++a) {
            slope[a] = (a == alignment) ? 1.0 : static_cast<double>(d.coord[a]) / denom;
        }

        valid = true;
    }

    // General solver: give me coord[axis] as a function of "alongAlign"
    float solveSLE_axis(int axis, float alongAlign) const {
        return static_cast<float>(
            static_cast<double>(verts[0].coord[axis]) +
            slope[axis] * (static_cast<double>(alongAlign) - static_cast<double>(verts[0].coord[alignment]))
            );
    }

    // Backward-compatible helpers used elsewhere in your code:
    float solveSLE_xz(float alongAlign) const {
        int j = co_alignment;
        return solveSLE_axis(j, alongAlign);
    }
    float solveSLE_aliy(float alongAlign) const {
        return solveSLE_axis(1, alongAlign); // Y
    }
};

struct BKGap {
    Triangle tri1, tri2;
    Seam seam;

    bool valid = false;

    Point3D testPosition;
    Point3D startPosition;

    int test_counter = 0;
    int gap_counter = 0;

    float zero_threshold = 0.008f;
    float result_granularity = 0.0f;
    int   max_gaps = 10000;

    float t0 = 0.0f;
    float t1 = 1.0f;

    Point3D t0_position;
    Point3D t1_position;

    vector<string> results; // collects "Game.setPosition(...)" lines

    static int floored_log2(float x) {
        x = fabsf(x);
        int b = 0;
        if (x >= 2.0f) {
            while (x >= 2.0f) { x /= 2.0f; b++; }
        }
        else if (x < 1.0f) {
            if (x < 1.19e-7f) return -23;
            while (x < 1.0f) { x *= 2.0f; b--; }
        }
        return b;
    }

    static float getThreshold(float x, bool isNeg) {
        float f1 = (x < 1.0f) ? -1.0f : 1.0f;
        int i = floored_log2(x);
        float f2 = f1 * static_cast<float>(pow(2.0, (i + 0)));
        return isNeg ? f2 : (f2 * 2.0f);
    }

    static float getGranularity(float x) {
        int i = floored_log2(x);
        return static_cast<float>(pow(2.0, (i - 23)));
    }

    void setTri1(const Triangle& t) { tri1 = t; update_data(tri1, tri2); }
    void setTri2(const Triangle& t) { tri2 = t; update_data(tri1, tri2); }

    void update_data(const Triangle& t1_, const Triangle& t2_) {
        if (!t1_.valid || !t2_.valid) { valid = false; return; }

        tri1 = t1_;
        tri2 = t2_;

        seam.construct(tri1, tri2);
        if (!seam.valid) { valid = false; return; }

        if (t0 < 0.0f || t1 < t0 || t1 > 1.0f) { valid = false; return; }

        int i = seam.alignment;
        int j = seam.co_alignment;
        int k = seam.third_axis;

        for (int idx = 0; idx <= 1; ++idx) {
            float t = (idx == 0) ? t0 : t1;
            Point3D& pos = (idx == 0) ? t0_position : t1_position;

            // Along the seam on the chosen axis:
            pos.coord[i] = seam.verts[0].coord[i] + (seam.verts[1].coord[i] - seam.verts[0].coord[i]) * t;

            // Handle the zero threshold on the alignment axis for the first point
            if (idx == 0 && fabsf(pos.coord[i]) < zero_threshold) {
                pos.coord[i] = zero_threshold;
            }

            // Fill the other two axes from the general linear relation
            pos.coord[j] = seam.solveSLE_axis(j, pos.coord[i]);
            pos.coord[k] = seam.solveSLE_axis(k, pos.coord[i]);
            // Y is covered automatically because one of {j,k} is 1, or i==1
        }

        testPosition = t0_position.clone();
        startPosition = testPosition.clone();
        valid = true;
    }

    void update_data() {
        if (!tri1.valid || !tri2.valid) { valid = false; return; }
        update_data(tri1, tri2);
    }

    void search_floor() {
        if (!valid) return;
        int i = seam.alignment;
        int j = seam.co_alignment;

        float f1 = getGranularity(startPosition.coord[i]);
        float f2 = getThreshold(startPosition.coord[i], (startPosition.coord[i] < 0.0f));
        float f3 = t1_position.coord[1];

        test_counter = 0;
        gap_counter = 0;
        results.clear();

        while (testPosition.coord[i] <= t1_position.coord[i]) {
            bool inside1 = tri1.planeEquationTest_xzCast(testPosition.coord[0], testPosition.coord[2]);
            bool inside2 = tri2.planeEquationTest_xzCast(testPosition.coord[0], testPosition.coord[2]);

            if (!inside1 && !inside2) {
                if (gap_counter < max_gaps) {
                    ostringstream oss;
                    oss.setf(std::ios::fixed);
                    oss << "Game.setPosition("
                        << setprecision(16) << static_cast<double>(testPosition.coord[0]) << ", "
                        << setprecision(16) << static_cast<double>(f3) << ", "
                        << setprecision(16) << static_cast<double>(testPosition.coord[2]) << ")\n";
                    results.push_back(oss.str());
                }
                gap_counter++;
                testPosition.coord[i] += result_granularity;
            }

            test_counter++;
            testPosition.coord[i] += f1;
            testPosition.coord[j] = seam.solveSLE_xz(testPosition.coord[i]);

            if (testPosition.coord[i] >= f2) {
                if (fabsf(testPosition.coord[i]) <= zero_threshold) {
                    testPosition.coord[i] = zero_threshold;
                    testPosition.coord[j] = seam.solveSLE_xz(testPosition.coord[i]);
                    f2 *= -2.0f;
                    continue;
                }
                if (testPosition.coord[i] < 0.0f) {
                    f1 /= 2.0f;
                    f2 /= 2.0f;
                    continue;
                }
                f1 *= 2.0f;
                f2 *= 2.0f;
            }
        }

        cout << "Tests: " << test_counter << "\n";
        cout << "Gaps:  " << gap_counter << "\n";
        testPosition = startPosition.clone();
    }

    void search_floor_mt(int num_threads) {
        if (!valid) return;

        int i = seam.alignment;
        int j = seam.co_alignment;

        float f3 = t1_position.coord[1]; // fixed Y

        test_counter = 0;
        gap_counter = 0;
        results.clear();

        float start = startPosition.coord[i];
        float end = t1_position.coord[i];

        float step = (end - start) / num_threads;

        std::atomic<int> total_tests{ 0 };
        std::atomic<int> total_gaps{ 0 };

        auto worker = [&](float local_start, float local_end) {
            float f1 = getGranularity(local_start);
            float f2 = getThreshold(local_start, (local_start < 0.0f));

            Point3D pos = startPosition.clone();
            pos.coord[i] = local_start;
            pos.coord[j] = seam.solveSLE_xz(pos.coord[i]);

            std::vector<std::string> local_results;
            int local_tests = 0;
            int local_gaps = 0;

            while (pos.coord[i] <= local_end) {
                bool inside1 = tri1.planeEquationTest_xzCast(pos.coord[0], pos.coord[2]);
                bool inside2 = tri2.planeEquationTest_xzCast(pos.coord[0], pos.coord[2]);

                if (!inside1 && !inside2) {
                    if (local_gaps < max_gaps) {
                        std::ostringstream oss;
                        oss.setf(std::ios::fixed);
                        oss << "Game.setPosition("
                            << std::setprecision(16) << static_cast<double>(pos.coord[0]) << ", "
                            << std::setprecision(16) << static_cast<double>(f3) << ", "
                            << std::setprecision(16) << static_cast<double>(pos.coord[2]) << ")\n";
                        local_results.push_back(oss.str());
                    }
                    local_gaps++;
                    pos.coord[i] += result_granularity;
                }

                local_tests++;
                pos.coord[i] += f1;
                pos.coord[j] = seam.solveSLE_xz(pos.coord[i]);

                if (pos.coord[i] >= f2) {
                    if (std::fabs(pos.coord[i]) <= zero_threshold) {
                        pos.coord[i] = zero_threshold;
                        pos.coord[j] = seam.solveSLE_xz(pos.coord[i]);
                        f2 *= -2.0f;
                        continue;
                    }
                    if (pos.coord[i] < 0.0f) {
                        f1 /= 2.0f;
                        f2 /= 2.0f;
                        continue;
                    }
                    f1 *= 2.0f;
                    f2 *= 2.0f;
                }
            }

            // Merge thread results
            {
                std::lock_guard<std::mutex> lock(results_mutex);
                results.insert(results.end(), local_results.begin(), local_results.end());
                total_tests += local_tests;
                total_gaps += local_gaps;
            }
        };

        std::vector<std::thread> threads;
        for (int t = 0; t < num_threads; t++) {
            float chunk_start = start + t * step;
            float chunk_end = (t == num_threads - 1) ? end : (start + (t + 1) * step);
            threads.emplace_back(worker, chunk_start, chunk_end);
        }

        for (auto& th : threads) th.join();

        test_counter = total_tests.load();
        gap_counter = total_gaps.load();

        std::cout << "Tests: " << test_counter << "\n";
        std::cout << "Gaps:  " << gap_counter << "\n";
    }

    void search_wall() {
        if (!valid) return;

        results.clear();
        test_counter = 0;
        gap_counter = 0;

        int i = seam.alignment;      // axis we're stepping along
        int j = seam.co_alignment;   // 2nd axis
        int k = seam.third_axis;     // 3rd axis

        // Determine "fixed axis" = smallest delta along seam
        Point3D d = seam.verts[1].sub(seam.verts[0]);
        int fixed_axis = 0;
        if (fabsf(d.coord[1]) < fabsf(d.coord[fixed_axis])) fixed_axis = 1;
        if (fabsf(d.coord[2]) < fabsf(d.coord[fixed_axis])) fixed_axis = 2;

        // The projection axes (axes to test for point-inside)
        int axisA = (fixed_axis + 1) % 3;
        int axisB = (fixed_axis + 2) % 3;

        auto pointInside2D = [&](const Triangle& tri, float a, float b) {
            if (axisA == 0 && axisB == 1) return tri.pointInsideXY(a, b);
            if (axisA == 1 && axisB == 2) return tri.pointInsideYZ(a, b);
            if (axisA == 0 && axisB == 2) return tri.planeEquationTest_xzCast(a, b);
            return false; // should never hit here
        };

        float f1 = getGranularity(startPosition.coord[i]);
        float f2 = getThreshold(startPosition.coord[i], (startPosition.coord[i] < 0.0f));

        testPosition = t0_position.clone();

        while (testPosition.coord[i] <= t1_position.coord[i]) {
            bool inside1 = pointInside2D(tri1, testPosition.coord[axisA], testPosition.coord[axisB]);
            bool inside2 = pointInside2D(tri2, testPosition.coord[axisA], testPosition.coord[axisB]);

            if (!inside1 && !inside2) {
                if (gap_counter < max_gaps) {
                    ostringstream oss;
                    oss.setf(std::ios::fixed);
                    oss << "Game.setPosition("
                        << setprecision(16) << static_cast<double>(testPosition.coord[0]) << ", "
                        << setprecision(16) << static_cast<double>(testPosition.coord[1]) << ", "
                        << setprecision(16) << static_cast<double>(testPosition.coord[2]) << ")\n";
                    results.push_back(oss.str());
                }
                gap_counter++;
                testPosition.coord[i] += result_granularity;
            }

            test_counter++;
            testPosition.coord[i] += f1;

            // Stay on seam
            testPosition.coord[j] = seam.solveSLE_axis(j, testPosition.coord[i]);
            testPosition.coord[k] = seam.solveSLE_axis(k, testPosition.coord[i]);

            if (testPosition.coord[i] >= f2) {
                if (fabsf(testPosition.coord[i]) <= zero_threshold) {
                    testPosition.coord[i] = zero_threshold;
                    testPosition.coord[j] = seam.solveSLE_axis(j, testPosition.coord[i]);
                    testPosition.coord[k] = seam.solveSLE_axis(k, testPosition.coord[i]);
                    f2 *= -2.0f;
                    continue;
                }
                if (testPosition.coord[i] < 0.0f) {
                    f1 /= 2.0f;
                    f2 /= 2.0f;
                    continue;
                }
                f1 *= 2.0f;
                f2 *= 2.0f;
            }
        }

        cout << "Tests: " << test_counter << "\n";
        cout << "Gaps:  " << gap_counter << "\n";
    }
};

// --- Simple console front-end ---
// Input format (mirrors your Java textfields):
//   line for tri1: 6 or 9 integers: "x1 z1 x2 z2 x3 z3"  OR  "x1 y1 z1 x2 y2 z2 x3 y3 z3"
//   line for tri2: same as above
//   line for t0 t1: two floats in [0,1] (e.g., "0.00 1.00")
// Optional (env-ish): zero_threshold, result_granularity, max_gaps can be changed in code or you can add prompts.
int main() {
    ios::sync_with_stdio(false);
    cin.tie(nullptr);

    auto readInts = [](const string& s)->vector<int> {
        stringstream ss(s);
        vector<int> out; long long v;
        while (ss >> v) out.push_back(static_cast<int>(v));
        return out;
    };

    cout << "Enter tri1 (6 or 9 ints):\n";
    string line;
    if (!std::getline(cin, line)) return 0;
    vector<int> tri1v = readInts(line);
    if (!(tri1v.size() == 6 || tri1v.size() == 9)) {
        cerr << "Malformed tri1 input.\n"; return 1;
    }

    cout << "Enter tri2 (6 or 9 ints):\n";
    if (!std::getline(cin, line)) return 0;
    vector<int> tri2v = readInts(line);
    if (!(tri2v.size() == 6 || tri2v.size() == 9)) {
        cerr << "Malformed tri2 input.\n"; return 1;
    }

    /*cout << "Enter t0 t1 (floats in [0,1]):\n";
    if (!std::getline(cin, line)) return 0;
    stringstream ts(line);*/
    float t0 = 0.0f, t1 = 1.0f;
    //ts >> t0 >> t1;

    BKGap searcher;
    Triangle a, b;
    a.setVerts(tri1v);
    b.setVerts(tri2v);
    searcher.setTri1(a);
    searcher.setTri2(b);
    searcher.t0 = t0;
    searcher.t1 = t1;
    searcher.update_data();

    if (!searcher.valid) {
        cerr << "Data invalid (triangles or seam). Exiting.\n";
        return 1;
    }

    // You can tweak these defaults here if desired:
    // searcher.zero_threshold = 0.008f;
    // searcher.result_granularity = 0.0f;
    // searcher.max_gaps = 10000;

    /*std::ofstream outfile("gap_results.txt");
    if (!outfile) {
        std::cerr << "Error: Could not open gap_results.txt for writing.\n";
        return 1;
    }

    cout << "\n--- Search Seam (Floor) ---\n";
    searcher.search_floor_mt(std::thread::hardware_concurrency());
    for (const auto& s : searcher.results) {
        outfile << s;
    }

    outfile.close();
    cout << "Output written to 'gap_results.txt'\n\n";*/

    cout << "--- Search Seam (Wall) ---\n";
    searcher.search_wall();
    for (const auto& s : searcher.results) cout << s;

    system("pause");

    return 0;
}
