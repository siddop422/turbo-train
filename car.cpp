// car.cpp — procedural 3D sedan generator. Zero dependencies, single file.
// Build: g++ -O2 -std=c++17 car.cpp -o cargen     (Linux/macOS)
//        cl /O2 /EHsc /std:c++17 car.cpp          (Windows MSVC)
// Run:   ./cargen   ->  writes car.obj + car.mtl (open in any 3D viewer)
#include <cmath>
#include <vector>
#include <string>
#include <fstream>
#include <iostream>
#include <algorithm>

static const double PI = 3.14159265358979323846;

struct V3 {
    double x, y, z;
    V3(double x=0, double y=0, double z=0) : x(x), y(y), z(z) {}
    V3 operator+(const V3& o) const { return V3(x+o.x, y+o.y, z+o.z); }
    V3 operator-(const V3& o) const { return V3(x-o.x, y-o.y, z-o.z); }
    V3 operator*(double s)    const { return V3(x*s, y*s, z*s); }
};
static double dot(const V3& a, const V3& b) { return a.x*b.x + a.y*b.y + a.z*b.z; }
static V3 cross(const V3& a, const V3& b) {
    return V3(a.y*b.z - a.z*b.y, a.z*b.x - a.x*b.z, a.x*b.y - a.y*b.x);
}
static V3 unit(const V3& a) {
    double l = std::sqrt(dot(a, a));
    return l > 1e-12 ? a * (1.0/l) : V3(0, 1, 0);
}

// ---------- mesh: flat-shaded polygons with auto-corrected winding ----------
struct Mesh {
    std::vector<V3> pos, nrm;
    struct Face { std::vector<int> idx; int n; std::string mat; };
    std::vector<Face> faces;

    void poly(const std::vector<V3>& pts, const std::string& mat, const V3& hint) {
        if (pts.size() < 3) return;
        std::vector<V3> p = pts;
        V3 n = unit(cross(p[1]-p[0], p[2]-p[0]));
        if (dot(n, hint) < 0) { std::reverse(p.begin(), p.end()); n = n * -1.0; }
        nrm.push_back(n);
        Face f; f.n = (int)nrm.size(); f.mat = mat;
        for (const V3& v : p) { pos.push_back(v); f.idx.push_back((int)pos.size()); }
        faces.push_back(f);
    }
};

// ---------- primitives ----------
static void hex(Mesh& m, const V3 p[8], const std::string& mat) {
    V3 c = (p[0]+p[1]+p[2]+p[3]+p[4]+p[5]+p[6]+p[7]) * (1.0/8.0);
    auto face = [&](int a, int b, int d, int e) {
        V3 ctr = (p[a]+p[b]+p[d]+p[e]) * 0.25;
        m.poly({p[a], p[b], p[d], p[e]}, mat, ctr - c);
    };
    face(0,1,2,3); face(4,5,6,7);
    face(0,4,5,1); face(1,5,6,2); face(2,6,7,3); face(3,7,4,0);
}

static void box(Mesh& m, const V3& c, const V3& s, const std::string& mat) {
    double hx=s.x/2, hy=s.y/2, hz=s.z/2;
    V3 p[8] = {
        c+V3(-hx,-hy,-hz), c+V3(hx,-hy,-hz), c+V3(hx,hy,-hz), c+V3(-hx,hy,-hz),
        c+V3(-hx,-hy, hz), c+V3(hx,-hy, hz), c+V3(hx,hy, hz), c+V3(-hx,hy, hz)
    };
    hex(m, p, mat);
}

static void beam(Mesh& m, const V3& a, const V3& b, double t, const std::string& mat) {
    V3 d = unit(b - a);
    V3 u = unit(cross(d, std::fabs(d.y) < 0.9 ? V3(0,1,0) : V3(1,0,0)));
    V3 v = cross(d, u);
    double h = t/2;
    V3 p[8] = { a-u*h-v*h, a+u*h-v*h, a+u*h+v*h, a-u*h+v*h,
                b-u*h-v*h, b+u*h-v*h, b+u*h+v*h, b-u*h+v*h };
    hex(m, p, mat);
}

static void cylinder(Mesh& m, const V3& c, const V3& axis, double r, double hl,
                     int seg, const std::string& mat) {
    V3 a = unit(axis);
    V3 u = unit(cross(a, std::fabs(a.y) < 0.9 ? V3(0,1,0) : V3(1,0,0)));
    V3 v = cross(a, u);
    V3 ca = c - a*hl, cb = c + a*hl;
    std::vector<V3> ra, rb;
    for (int i = 0; i < seg; i++) {
        double t = 2*PI*i/seg;
        V3 off = u*(r*std::cos(t)) + v*(r*std::sin(t));
        ra.push_back(ca + off); rb.push_back(cb + off);
    }
    for (int i = 0; i < seg; i++) {
        int j = (i+1) % seg;
        m.poly({ra[i], ra[j], rb[j], rb[i]}, mat, unit(ra[i]+ra[j]-ca-ca));
    }
    m.poly(ra, mat, a * -1.0);
    m.poly(rb, mat, a);
}

// Extrude a CCW side profile (x,y) along z, with width tapering by height.
static void extrude(Mesh& m, const std::vector<V3>& prof, double wBot, double wTop,
                    const std::string& mat) {
    double y0 = 1e9, y1 = -1e9;
    for (const V3& p : prof) { y0 = std::min(y0, p.y); y1 = std::max(y1, p.y); }
    auto W = [&](double y) {
        return wBot + (wTop - wBot) * ((y - y0) / std::max(1e-9, y1 - y0));
    };
    std::vector<V3> A, B;
    for (const V3& p : prof) {
        A.push_back(V3(p.x, p.y,  W(p.y)));
        B.push_back(V3(p.x, p.y, -W(p.y)));
    }
    m.poly(A, mat, V3(0,0, 1));
    m.poly(B, mat, V3(0,0,-1));
    int n = (int)prof.size();
    for (int i = 0; i < n; i++) {
        int j = (i+1) % n;
        V3 e = prof[j] - prof[i];
        m.poly({A[i], A[j], B[j], B[i]}, mat, V3(e.y, -e.x, 0));
    }
}

// Solid upper-half annulus tube (fender flare).
static void arch(Mesh& m, const V3& c, double r0, double r1, double hl,
                 int seg, const std::string& mat) {
    std::vector<V3> O0, O1, I0, I1;
    for (int i = 0; i <= seg; i++) {
        double t = PI*i/seg;
        double ox = r1*std::cos(t), oy = r1*std::sin(t);
        double ix = r0*std::cos(t), iy = r0*std::sin(t);
        O0.push_back(V3(c.x+ox, c.y+oy, c.z-hl));
        O1.push_back(V3(c.x+ox, c.y+oy, c.z+hl));
        I0.push_back(V3(c.x+ix, c.y+iy, c.z-hl));
        I1.push_back(V3(c.x+ix, c.y+iy, c.z+hl));
    }
    for (int i = 0; i < seg; i++) {
        double t = PI*(i+0.5)/seg;
        V3 rad(std::cos(t), std::sin(t), 0);
        m.poly({O0[i], O0[i+1], O1[i+1], O1[i]}, mat, rad);
        m.poly({I0[i], I0[i+1], I1[i+1], I1[i]}, mat, rad * -1.0);
        m.poly({O1[i], O1[i+1], I1[i+1], I1[i]}, mat, V3(0,0, 1));
        m.poly({O0[i], O0[i+1], I0[i+1], I0[i]}, mat, V3(0,0,-1));
    }
    m.poly({O0[0],   I0[0],   I1[0],   O1[0]},   mat, V3(0,-1,0));
    m.poly({O0[seg], I0[seg], I1[seg], O1[seg]}, mat, V3(0,-1,0));
}

static void halfDisc(Mesh& m, const V3& c, double r, int seg,
                     const std::string& mat, double z) {
    std::vector<V3> p;
    for (int i = 0; i <= seg; i++) {
        double t = PI*i/seg;
        p.push_back(V3(c.x + r*std::cos(t), c.y + r*std::sin(t), z));
    }
    m.poly(p, mat, V3(0, 0, z > 0 ? 1 : -1));
}

// ---------- car parts ----------
static void wheel(Mesh& m, double x, double z) {
    V3 c(x, 0.36, z);
    double s = z > 0 ? 1 : -1;
    cylinder(m, c, V3(0,0,1), 0.36, 0.120, 32, "tire");
    cylinder(m, c, V3(0,0,1), 0.21, 0.125, 24, "rim");
    cylinder(m, c, V3(0,0,1), 0.05, 0.135, 12, "black");
    double zf = z + s*0.128;
    for (int k = 0; k < 5; k++) {
        double t = 2*PI*k/5 + 0.3;
        beam(m, V3(x, 0.36, zf),
                V3(x + 0.175*std::cos(t), 0.36 + 0.175*std::sin(t), zf), 0.04, "rim");
    }
    arch(m, c, 0.40, 0.47, 0.145, 16, "paint");
    halfDisc(m, c, 0.47, 16, "black", z - s*0.16); // dark inner-arch shadow
}

static void buildCar(Mesh& m) {
    // Lower body: side profile extruded across width (front = +x, up = +y).
    std::vector<V3> body = {
        {-2.25,0.45,0}, {2.25,0.45,0}, {2.30,0.64,0}, {2.15,0.82,0},
        {0.60,0.90,0}, {-1.00,0.92,0}, {-2.15,0.88,0}, {-2.30,0.68,0}
    };
    extrude(m, body, 0.90, 0.90, "paint");

    // Greenhouse: tapered glass cabin + roof panel + pillars.
    std::vector<V3> cab = { {-1.05,0.88,0}, {0.62,0.86,0}, {0.18,1.40,0}, {-0.72,1.42,0} };
    extrude(m, cab, 0.82, 0.62, "glass");
    box(m, V3(-0.27, 1.425, 0), V3(0.98, 0.05, 1.28), "paint"); // roof

    for (double s : {-1.0, 1.0}) {
        beam(m, V3( 0.62, 0.87, s*0.815), V3( 0.18, 1.41, s*0.625), 0.060, "paint"); // A-pillar
        beam(m, V3(-1.05, 0.87, s*0.815), V3(-0.72, 1.43, s*0.625), 0.060, "paint"); // C-pillar
        beam(m, V3(-0.22, 0.88, s*0.810), V3(-0.22, 1.41, s*0.628), 0.055, "paint"); // B-pillar
        beam(m, V3(0.52, 0.88, s*0.88), V3(0.52, 0.99, s*0.99), 0.03, "black");      // mirror stalk
        box(m, V3(0.52, 1.01, s*1.03), V3(0.12, 0.09, 0.10), "paint");               // mirror
        box(m, V3( 0.10, 0.80, s*0.905), V3(0.16, 0.03, 0.02), "chrome");            // handles
        box(m, V3(-0.80, 0.80, s*0.905), V3(0.16, 0.03, 0.02), "chrome");
        box(m, V3( 2.24, 0.78, s*0.60), V3(0.20, 0.09, 0.36), "headlight");
        box(m, V3(-2.26, 0.78, s*0.58), V3(0.14, 0.09, 0.38), "taillight");
        cylinder(m, V3(-2.22, 0.36, s*0.45), V3(1,0,0), 0.045, 0.15, 12, "chrome");  // exhaust
    }

    box(m, V3( 0.00, 0.40, 0), V3(4.30, 0.14, 1.70), "black");  // chassis
    box(m, V3( 2.27, 0.55, 0), V3(0.14, 0.16, 1.78), "paint");  // front bumper
    box(m, V3(-2.27, 0.55, 0), V3(0.14, 0.16, 1.78), "paint");  // rear bumper
    box(m, V3( 2.28, 0.70, 0), V3(0.14, 0.12, 0.85), "black");  // grille
    box(m, V3( 2.33, 0.52, 0), V3(0.05, 0.08, 1.00), "black");  // lower intake
    box(m, V3( 2.35, 0.56, 0), V3(0.02, 0.12, 0.36), "plate");
    box(m, V3(-2.35, 0.56, 0), V3(0.02, 0.12, 0.36), "plate");
    box(m, V3(-0.55, 1.47, 0), V3(0.12, 0.06, 0.04), "paint");  // antenna fin

    for (double x : {-1.45, 1.45})
        for (double z : {-0.78, 0.78})
            wheel(m, x, z);
}

// ---------- exporters ----------
struct Mat { const char* name; double kd[3], ks[3], ke[3]; double ns; };
static const Mat MATS[] = {
    {"paint",     {0.72,0.07,0.10}, {0.65,0.65,0.65}, {0,0,0},               90},
    {"glass",     {0.07,0.11,0.16}, {0.90,0.95,1.00}, {0,0,0},              140},
    {"tire",      {0.05,0.05,0.05}, {0.08,0.08,0.08}, {0,0,0},               10},
    {"rim",       {0.70,0.71,0.73}, {0.95,0.95,0.95}, {0,0,0},              160},
    {"chrome",    {0.55,0.56,0.58}, {1.00,1.00,1.00}, {0,0,0},              220},
    {"black",     {0.07,0.07,0.08}, {0.12,0.12,0.12}, {0,0,0},               20},
    {"headlight", {0.95,0.92,0.70}, {1.00,1.00,1.00}, {0.45,0.42,0.25},     200},
    {"taillight", {0.75,0.04,0.05}, {0.80,0.20,0.20}, {0.35,0.02,0.02},     120},
    {"plate",     {0.90,0.90,0.86}, {0.20,0.20,0.20}, {0,0,0},               30},
};

static void writeMTL(const char* path) {
    std::ofstream f(path);
    for (const Mat& mt : MATS) {
        f << "newmtl " << mt.name << "\nKa 0 0 0\n"
          << "Kd " << mt.kd[0] << " " << mt.kd[1] << " " << mt.kd[2] << "\n"
          << "Ks " << mt.ks[0] << " " << mt.ks[1] << " " << mt.ks[2] << "\n"
          << "Ke " << mt.ke[0] << " " << mt.ke[1] << " " << mt.ke[2] << "\n"
          << "Ns " << mt.ns << "\nillum 2\n\n";
    }
}

static void writeOBJ(Mesh& m, const char* path) {
    std::stable_sort(m.faces.begin(), m.faces.end(),
        [](const Mesh::Face& a, const Mesh::Face& b){ return a.mat < b.mat; });
    std::ofstream f(path);
    f << "# Procedural sedan - generated by car.cpp\nmtllib car.mtl\no Sedan\n";
    for (const V3& p : m.pos) f << "v "  << p.x << " " << p.y << " " << p.z << "\n";
    for (const V3& n : m.nrm) f << "vn " << n.x << " " << n.y << " " << n.z << "\n";
    f << "s off\n";
    std::string cur;
    for (const Mesh::Face& fc : m.faces) {
        if (fc.mat != cur) { f << "usemtl " << fc.mat << "\n"; cur = fc.mat; }
        f << "f";
        for (int i : fc.idx) f << " " << i << "//" << fc.n;
        f << "\n";
    }
}

int main() {
    Mesh m;
    buildCar(m);
    writeMTL("car.mtl");
    writeOBJ(m, "car.obj");
    std::cout << "car.obj + car.mtl written (" << m.pos.size()
              << " verts, " << m.faces.size() << " faces)\n"
              << "Open car.obj in Blender, Windows 3D Viewer, or https://3dviewer.net\n";
    return 0;
}
